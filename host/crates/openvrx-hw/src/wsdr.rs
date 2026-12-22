// SPDX-License-Identifier: GPL-3.0-or-later
//! A Realtek RTL8812BU / CU / EU Wi-Fi adapter (TP-Link Archer T3U, T3U
//! Plus, T4U v3, ...) as a two-antenna raw I/Q receiver.
//!
//! The adapter is driven by `openvrx-wsdr` (host/wsdr), a separate
//! GPL-2.0-only program, because the code it links (wifi-sdr, devourer)
//! cannot be combined with this GPL-3.0-or-later crate. It is started as a
//! child process: commands go to its stdin as text lines, frames come back
//! on its stdout (format in host/wsdr/src/openvrx_wsdr.cpp), log lines on
//! its stderr. Closing its stdin (dropping [`WsdrReceiver`]) stops it and
//! frees the adapter.
//!
//! Each bank is the chip's logic-analyser words, 8 bytes per sample, with
//! both antennas (paths A and B) in every word, sampled by one clock and one
//! LO: the paths are coherent, ideal for pre-detection combining.
//! [`unpack_bank`] splits a bank into the two paths in 10-bit ADC units
//! (the adapter's ADC has 12 bits; full scale +-2048 becomes +-512).

use crossbeam_channel::{bounded, Receiver, Sender, TrySendError};
use openvrx_core::clock::now_ns;
use openvrx_core::Complex32;
use serde::Deserialize;
use std::io::{BufRead, BufReader, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// Frame magic, "OVWS" little-endian.
pub const MAGIC: u32 = 0x5357_564f;
pub const VERSION: u16 = 1;
pub const HEADER_BYTES: usize = 64;
const KIND_BANK: u16 = 1;
const KIND_STATUS: u16 = 2;
/// Largest payload accepted (a bank is 64 KiB).
const MAX_PAYLOAD: usize = 1 << 22;
/// Banks queued for the consumer: 128 x 64 KiB, 0.4 s at 20 MS/s.
const BANK_QUEUE: usize = 128;

/// Bank flags.
pub const FLAG_GAPPED: u32 = 1;
/// Path B sits where the 8822C/E puts it (Q at bit 32, I at bit 44).
pub const FLAG_CU: u32 = 2;
pub const FLAG_TWO_PATHS: u32 = 4;

/// How far below the wanted channel the adapter's centre is tuned (Hz).
///
/// The 8822B is a zero-IF receiver: its RX keeps a DC-cancellation loop
/// running (a notch about 40 kHz wide at 0 Hz, measured on the T3U) and
/// leaves some LO leakage there. With the FM carrier on 0 Hz, every
/// excursion of the carrier through 0 Hz (saturated colours swing it
/// most) is partly cancelled, and the loop's error then beats against the
/// carrier for a few microseconds: stripes beside saturated colours, and
/// fainter stripes on flat areas whose pitch follows the brightness.
/// Tuned this far off (the hardware tunes in 5 MHz steps), the carrier
/// never comes near 0 Hz; the samples are shifted back in software
/// ([`WsdrBank::shift_hz`] includes the offset). At 40 MS/s the 0 Hz
/// artefacts then sit 10 MHz from the channel, outside the DSP's channel
/// filter. Below 20 MS/s (USB 2) there is no room, so no offset.
pub fn lo_offset_hz(rate_msps: u32) -> f64 {
    match rate_msps {
        r if r >= 40 => 10e6,
        r if r >= 20 => 5e6,
        _ => 0.0,
    }
}

/// How to start the bridge.
#[derive(Clone, Debug, PartialEq)]
pub struct WsdrConfig {
    pub exe: PathBuf,
    pub mhz: f64,
    /// 20 or 40 MS/s (both need USB 3).
    pub rate_msps: u32,
    /// None: the chip's AGC.
    pub gain_db: Option<f32>,
}

/// One bank of samples as the adapter delivered it.
#[derive(Clone, Debug, Default)]
pub struct WsdrBank {
    /// Stream run: changes on every restart of the adapter's stream.
    pub gen: u32,
    /// Bank number within the run (a gap is banks lost in the bridge).
    pub seq: u64,
    pub fs: f64,
    pub centre_hz: f64,
    /// Wanted frequency minus the hardware centre (Hz): shifting the
    /// samples by -shift_hz brings the wanted channel to 0 Hz. Includes
    /// the tuning offset ([`lo_offset_hz`]).
    pub shift_hz: f64,
    /// Fixed gain of this bank; negative: AGC or a change under way.
    pub gain_db: f32,
    pub flags: u32,
    /// Banks the bridge dropped so far (its writer fell behind).
    pub bridge_dropped: u64,
    /// Host time the frame was read (`clock::now_ns`).
    pub host_ns: u64,
    /// Raw words, 8 bytes per sample.
    pub data: Vec<u8>,
}

impl WsdrBank {
    pub fn samples(&self) -> usize {
        self.data.len() / 8
    }
}

/// The bridge's once-a-second status (fields as it writes them).
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
#[serde(default)]
pub struct WsdrStatus {
    pub state: String,
    pub chip: String,
    pub usb3: bool,
    pub paths: u32,
    pub fs: f64,
    pub centre_hz: f64,
    pub freq_hz: f64,
    pub agc: bool,
    pub gain_db: f64,
    pub gain_max: f64,
    pub banks: u64,
    pub restarts: u64,
    pub reopens: u64,
    pub dropped: u64,
    /// Banks lost before the bridge queue, separate from queue overflow.
    pub late_drops: u64,
    pub stale: u64,
    pub rxdma_pulses: u64,
    pub gain_retries: u64,
    /// Empty for older bridges, "none" while the receiver keeps trying.
    pub gave_up: String,
    pub error: String,
    pub last_fault: String,
    /// A standing problem to show ("USB 2 link ...").
    pub note: String,
}

/// Header fields of one frame.
#[derive(Clone, Debug, PartialEq)]
pub struct FrameHeader {
    pub kind: u16,
    pub payload: usize,
    pub gen: u32,
    pub seq: u64,
    pub fs: f64,
    pub centre_hz: f64,
    pub shift_hz: f64,
    pub gain_db: f32,
    pub flags: u32,
    pub dropped: u64,
}

fn le<const N: usize>(h: &[u8], at: usize) -> [u8; N] {
    h[at..at + N].try_into().expect("header slice")
}

/// Parses a 64-byte frame header.
pub fn parse_header(h: &[u8; HEADER_BYTES]) -> Result<FrameHeader, String> {
    let magic = u32::from_le_bytes(le(h, 0));
    if magic != MAGIC {
        return Err(format!("bad frame magic {magic:#010x} (bridge out of step)"));
    }
    let version = u16::from_le_bytes(le(h, 4));
    if version != VERSION {
        return Err(format!("bridge frame version {version}, this build reads {VERSION}: rebuild host/wsdr"));
    }
    let payload = u32::from_le_bytes(le(h, 8)) as usize;
    if payload > MAX_PAYLOAD {
        return Err(format!("frame payload {payload} bytes is too large"));
    }
    Ok(FrameHeader {
        kind: u16::from_le_bytes(le(h, 6)),
        payload,
        gen: u32::from_le_bytes(le(h, 12)),
        seq: u64::from_le_bytes(le(h, 16)),
        fs: f64::from_le_bytes(le(h, 24)),
        centre_hz: f64::from_le_bytes(le(h, 32)),
        shift_hz: f64::from_le_bytes(le(h, 40)),
        gain_db: f32::from_le_bytes(le(h, 48)),
        flags: u32::from_le_bytes(le(h, 52)),
        dropped: u64::from_le_bytes(le(h, 56)),
    })
}

/// Builds a frame header (tests and simulated bridges).
pub fn write_header(h: &FrameHeader) -> [u8; HEADER_BYTES] {
    let mut o = [0u8; HEADER_BYTES];
    o[0..4].copy_from_slice(&MAGIC.to_le_bytes());
    o[4..6].copy_from_slice(&VERSION.to_le_bytes());
    o[6..8].copy_from_slice(&h.kind.to_le_bytes());
    o[8..12].copy_from_slice(&(h.payload as u32).to_le_bytes());
    o[12..16].copy_from_slice(&h.gen.to_le_bytes());
    o[16..24].copy_from_slice(&h.seq.to_le_bytes());
    o[24..32].copy_from_slice(&h.fs.to_le_bytes());
    o[32..40].copy_from_slice(&h.centre_hz.to_le_bytes());
    o[40..48].copy_from_slice(&h.shift_hz.to_le_bytes());
    o[48..52].copy_from_slice(&h.gain_db.to_le_bytes());
    o[52..56].copy_from_slice(&h.flags.to_le_bytes());
    o[56..64].copy_from_slice(&h.dropped.to_le_bytes());
    o
}

/// Sign-extends the 12-bit field at `lsb` of `x`.
#[inline]
fn s12(x: u64, lsb: u32) -> f32 {
    ((((x >> lsb) as u32) << 20) as i32 >> 20) as f32
}

/// 12-bit ADC units to OpenVRX's 10-bit units.
const SCALE: f32 = 0.25;

/// Splits a bank into path A and path B (cleared first), 10-bit units.
/// Path B is left empty when the bank has only path A.
pub fn unpack_bank(data: &[u8], flags: u32, a: &mut Vec<Complex32>, b: &mut Vec<Complex32>) {
    a.clear();
    b.clear();
    let n = data.len() / 8;
    a.reserve(n);
    let words = data.chunks_exact(8).map(|c| u64::from_le_bytes(c.try_into().expect("8 bytes")));
    for w in words.clone() {
        a.push(Complex32::new(s12(w, 0) * SCALE, s12(w, 12) * SCALE));
    }
    if flags & FLAG_TWO_PATHS == 0 {
        return;
    }
    b.reserve(n);
    if flags & FLAG_CU != 0 {
        for w in words {
            b.push(Complex32::new(s12(w, 44) * SCALE, s12(w, 32) * SCALE));
        }
    } else {
        for w in words {
            b.push(Complex32::new(s12(w, 24) * SCALE, s12(w, 36) * SCALE));
        }
    }
}

/// Packs path A and B samples (12-bit units) into 8822B words (tests and
/// simulated bridges).
pub fn pack_words(a: &[(i16, i16)], b: &[(i16, i16)]) -> Vec<u8> {
    let f = |v: i16| (v as u64) & 0xfff;
    let mut out = Vec::with_capacity(a.len() * 8);
    for (k, &(ai, aq)) in a.iter().enumerate() {
        let (bi, bq) = b.get(k).copied().unwrap_or((0, 0));
        let w = f(ai) | f(aq) << 12 | f(bi) << 24 | f(bq) << 36;
        out.extend_from_slice(&w.to_le_bytes());
    }
    out
}

/// Finds the bridge: `OPENVRX_WSDR`, next to this program, in the source
/// tree's build folder, then on PATH.
pub fn find_bridge() -> Option<PathBuf> {
    let name = if cfg!(windows) { "openvrx-wsdr.exe" } else { "openvrx-wsdr" };
    if let Some(p) = std::env::var_os("OPENVRX_WSDR") {
        return Some(PathBuf::from(p));
    }
    let mut candidates = Vec::new();
    if let Ok(exe) = std::env::current_exe() {
        if let Some(dir) = exe.parent() {
            candidates.push(dir.join(name));
        }
    }
    // host/crates/openvrx-hw -> host/wsdr/build
    candidates.push(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../wsdr/build").join(name));
    if let Some(path) = std::env::var_os("PATH") {
        candidates.extend(std::env::split_paths(&path).map(|d| d.join(name)));
    }
    candidates.into_iter().find(|p| p.is_file())
}

/// What the reader thread saw last, for the app.
#[derive(Default)]
struct Shared {
    status: Mutex<Option<WsdrStatus>>,
    /// Why the bridge stopped (set once it has).
    ended: Mutex<Option<String>>,
    /// Banks dropped here because the consumer was slow.
    dropped: AtomicU64,
    bytes: AtomicU64,
    /// Last lines the bridge logged (for error reports).
    log_tail: Mutex<Vec<String>>,
}

/// A running bridge. Dropping it stops the bridge.
pub struct WsdrReceiver {
    config: WsdrConfig,
    child: Child,
    stdin: Mutex<Option<ChildStdin>>,
    banks: Receiver<WsdrBank>,
    shared: Arc<Shared>,
    threads: Vec<JoinHandle<()>>,
    started: Instant,
}

impl WsdrReceiver {
    /// Starts the bridge. It needs a few seconds to bring the adapter up
    /// (more on the first start after plugging, which switches it to USB
    /// 3); banks follow on [`WsdrReceiver::banks`].
    pub fn start(config: WsdrConfig) -> Result<WsdrReceiver, String> {
        let gain = config.gain_db.map_or_else(|| "auto".to_string(), |g| format!("{g:.1}"));
        let offset = lo_offset_hz(config.rate_msps);
        let mut child = Command::new(&config.exe)
            .arg("--mhz")
            .arg(format!("{}", config.mhz - offset / 1e6))
            .arg("--rate")
            .arg(config.rate_msps.to_string())
            .arg("--gain")
            .arg(gain)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .map_err(|e| format!("starting {}: {e}", config.exe.display()))?;
        let stdout = child.stdout.take().ok_or("bridge stdout")?;
        let stderr = child.stderr.take().ok_or("bridge stderr")?;
        let stdin = child.stdin.take();
        let shared = Arc::new(Shared::default());
        let (tx, rx) = bounded(BANK_QUEUE);
        let mut threads = Vec::new();
        {
            let shared = Arc::clone(&shared);
            threads.push(
                std::thread::Builder::new()
                    .name("openvrx-wsdr-read".into())
                    .spawn(move || read_frames(stdout, tx, &shared, offset))
                    .map_err(|e| e.to_string())?,
            );
        }
        {
            let shared = Arc::clone(&shared);
            threads.push(
                std::thread::Builder::new()
                    .name("openvrx-wsdr-log".into())
                    .spawn(move || {
                        for line in BufReader::new(stderr).lines().map_while(Result::ok) {
                            log::info!("{line}");
                            let mut t = shared.log_tail.lock().unwrap_or_else(|e| e.into_inner());
                            if t.len() >= 20 {
                                t.remove(0);
                            }
                            t.push(line);
                        }
                    })
                    .map_err(|e| e.to_string())?,
            );
        }
        Ok(WsdrReceiver {
            config,
            child,
            stdin: Mutex::new(stdin),
            banks: rx,
            shared,
            threads,
            started: Instant::now(),
        })
    }

    pub fn config(&self) -> &WsdrConfig {
        &self.config
    }

    pub fn banks(&self) -> &Receiver<WsdrBank> {
        &self.banks
    }

    /// The latest status, if one came yet.
    pub fn status(&self) -> Option<WsdrStatus> {
        self.shared.status.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    /// Why the bridge stopped, once it has.
    pub fn ended(&self) -> Option<String> {
        self.shared.ended.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    /// Banks dropped on this side (consumer too slow).
    pub fn dropped(&self) -> u64 {
        self.shared.dropped.load(Ordering::Relaxed)
    }

    /// Bytes of samples received so far, and the seconds since start.
    pub fn bytes(&self) -> (u64, f64) {
        (self.shared.bytes.load(Ordering::Relaxed), self.started.elapsed().as_secs_f64())
    }

    /// The bridge's last log lines.
    pub fn log_tail(&self) -> Vec<String> {
        self.shared.log_tail.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    fn send(&self, line: &str) -> Result<(), String> {
        let mut g = self.stdin.lock().unwrap_or_else(|e| e.into_inner());
        let w = g.as_mut().ok_or("bridge stopped")?;
        writeln!(w, "{line}").and_then(|_| w.flush()).map_err(|e| format!("bridge: {e}"))
    }

    /// Retunes (the bridge keeps streaming; a new run starts if the
    /// synthesizer moves).
    pub fn tune(&mut self, mhz: f64) -> Result<(), String> {
        self.send(&format!("tune {}", mhz - lo_offset_hz(self.config.rate_msps) / 1e6))?;
        self.config.mhz = mhz;
        Ok(())
    }

    /// None: the chip's AGC; else a fixed gain in dB.
    pub fn set_gain(&mut self, gain_db: Option<f32>) -> Result<(), String> {
        match gain_db {
            Some(g) => self.send(&format!("gain {g:.1}"))?,
            None => self.send("gain auto")?,
        }
        self.config.gain_db = gain_db;
        Ok(())
    }
}

impl Drop for WsdrReceiver {
    fn drop(&mut self) {
        // "quit", then end of stdin: the bridge stops its stream and frees
        // the adapter. Kill it if it does not exit on its own.
        let _ = self.send("quit");
        self.stdin.lock().unwrap_or_else(|e| e.into_inner()).take();
        let deadline = Instant::now() + Duration::from_secs(3);
        loop {
            match self.child.try_wait() {
                Ok(Some(_)) => break,
                Ok(None) if Instant::now() < deadline => std::thread::sleep(Duration::from_millis(20)),
                _ => {
                    let _ = self.child.kill();
                    let _ = self.child.wait();
                    break;
                }
            }
        }
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

/// `offset`: the tuning offset ([`lo_offset_hz`]); the bridge was asked
/// for the wanted frequency minus it, so it is added back to each bank's
/// shift and to the status frequency.
fn read_frames(stdout: impl Read, tx: Sender<WsdrBank>, shared: &Shared, offset: f64) {
    let mut r = BufReader::with_capacity(1 << 20, stdout);
    let end = |why: String| {
        *shared.ended.lock().unwrap_or_else(|e| e.into_inner()) = Some(why);
    };
    let mut h = [0u8; HEADER_BYTES];
    loop {
        if let Err(e) = r.read_exact(&mut h) {
            end(if e.kind() == std::io::ErrorKind::UnexpectedEof {
                "the bridge exited".into()
            } else {
                format!("reading the bridge: {e}")
            });
            return;
        }
        let head = match parse_header(&h) {
            Ok(x) => x,
            Err(e) => {
                end(e);
                return;
            }
        };
        let mut data = vec![0u8; head.payload];
        if let Err(e) = r.read_exact(&mut data) {
            end(format!("reading the bridge: {e}"));
            return;
        }
        match head.kind {
            KIND_BANK => {
                shared.bytes.fetch_add(data.len() as u64, Ordering::Relaxed);
                let bank = WsdrBank {
                    gen: head.gen,
                    seq: head.seq,
                    fs: head.fs,
                    centre_hz: head.centre_hz,
                    shift_hz: head.shift_hz + offset,
                    gain_db: head.gain_db,
                    flags: head.flags,
                    bridge_dropped: head.dropped,
                    host_ns: now_ns(),
                    data,
                };
                match tx.try_send(bank) {
                    Ok(()) => {}
                    Err(TrySendError::Full(_)) => {
                        shared.dropped.fetch_add(1, Ordering::Relaxed);
                    }
                    Err(TrySendError::Disconnected(_)) => return,
                }
            }
            KIND_STATUS => match serde_json::from_slice::<WsdrStatus>(&data) {
                Ok(mut s) => {
                    s.freq_hz += offset;
                    *shared.status.lock().unwrap_or_else(|e| e.into_inner()) = Some(s)
                }
                Err(e) => log::warn!("bridge status: {e}"),
            },
            k => log::warn!("bridge frame kind {k} ignored"),
        }
    }
}

/// Raw recordings of the adapter, in the OpenVRX recording format.
///
/// Antenna A is receiver 0 and antenna B receiver 1, each a stream of 8x8
/// lane words (2 bytes per sample: I in the high byte, Q in the low byte,
/// two's complement, read as 10-bit units 4 t + 2 like a C5 recording), at
/// the adapter's rate (divider 12 = 20 MS/s, 6 = 40 MS/s). Any tool that
/// reads one receiver of a recording reads one antenna; tools that know
/// these boards (`BOARD`) combine the two.
///
/// The samples are recorded after the DC removal and before the combiner,
/// so a replay can combine them again with any later combiner. 8 bits is
/// plenty for FM (the C5 recordings carry 6 or 7), as long as the level
/// fills them: the adapter's 12-bit samples are scaled per antenna by a
/// power of two that keeps the RMS near a quarter of full scale. Each
/// change of that gain is an event (`SCALE_EVENT`, field `gain`) at the
/// file byte where the new gain starts; a reader divides by it, so the
/// level a replay sees is the adapter's own. The two antennas' blocks are
/// always written together, so both files have the same gaps at the same
/// offsets.
pub mod rec {
    use openvrx_core::Complex32;

    /// `ReceiverInfo::board` of the two antennas.
    pub const BOARD: [&str; 2] = ["wifi-adapter-a", "wifi-adapter-b"];
    /// Event kind of a change of the 8-bit scale (fields: `gain`, linear).
    pub const SCALE_EVENT: &str = "wifi_scale";
    /// Event kind (receiver 0) of the residual shift the samples carry:
    /// the channel sits `hz` above the adapter's centre (fields `hz`,
    /// `centre_hz`). The recording is taken before the shift; a replay
    /// shifts by -hz after combining, as live does.
    pub const SHIFT_EVENT: &str = "wifi_shift";
    /// Event kind (receiver 0, for both antennas) of the adapter's own gain
    /// from this byte on (field `db`; null: a change was under way in this
    /// bank). For information: the samples are recorded after that gain, so
    /// a decoder has nothing to undo and may ignore it.
    pub const GAIN_EVENT: &str = "wifi_gain";
    /// Wanted complex RMS, in 8-bit steps (full scale 127).
    const TARGET_RMS: f32 = 32.0;
    /// The gain changes when the RMS leaves this band (a factor of 4:
    /// one power-of-two step either way stays inside it).
    const RMS_BAND: (f32, f32) = (14.0, 70.0);
    /// Banks in a row out of the band before the gain moves (except at the
    /// first bank, and when it clips).
    const SETTLE_BANKS: u32 = 8;
    const GAIN_LOG2: (i32, i32) = (-4, 12);

    /// One antenna's encoder.
    #[derive(Debug, Default)]
    pub struct Quantizer {
        log2: Option<i32>,
        out_of_band: u32,
    }

    impl Quantizer {
        /// Gain in use (linear), once the first block set it.
        pub fn gain(&self) -> Option<f32> {
            self.log2.map(|l| (l as f32).exp2())
        }

        /// Starts over: the next block sets the gain (and reports it).
        pub fn reset(&mut self) {
            *self = Quantizer::default();
        }

        /// Appends `x` (10-bit units, DC removed) to `out` as 8x8 words.
        /// Returns the gain when it changes, which applies from this block.
        pub fn push(&mut self, x: &[Complex32], out: &mut Vec<u8>) -> Option<f32> {
            let p = x.iter().map(|z| z.norm_sqr() as f64).sum::<f64>() / x.len().max(1) as f64;
            let rms10 = (p as f32).sqrt().max(1e-3);
            let want = || {
                // 8-bit steps are 4 units: rms8 = rms10 * g / 4.
                ((TARGET_RMS * 4.0 / rms10).log2().round() as i32).clamp(GAIN_LOG2.0, GAIN_LOG2.1)
            };
            let mut changed = None;
            match self.log2 {
                None => {
                    let l = want();
                    self.log2 = Some(l);
                    changed = Some(l);
                }
                Some(l) => {
                    let rms8 = rms10 * (l as f32).exp2() / 4.0;
                    if rms8 < RMS_BAND.0 || rms8 > RMS_BAND.1 {
                        self.out_of_band += 1;
                        // Far over the top clips now: no waiting.
                        if self.out_of_band >= SETTLE_BANKS || rms8 > 2.0 * RMS_BAND.1 {
                            let n = want();
                            if n != l {
                                self.log2 = Some(n);
                                changed = Some(n);
                            }
                            self.out_of_band = 0;
                        }
                    } else {
                        self.out_of_band = 0;
                    }
                }
            }
            let g = self.gain().unwrap_or(1.0) * 0.25;
            // Into a sized slice, no push per byte: this runs on 80 M values
            // a second at 40 MS/s and the loop vectorises this way.
            let start = out.len();
            out.resize(start + 2 * x.len(), 0);
            let q = |v: f32| (v * g).floor().clamp(-128.0, 127.0) as i8 as u8;
            for (w, z) in out[start..].chunks_exact_mut(2).zip(x) {
                w[0] = q(z.im);
                w[1] = q(z.re);
            }
            changed.map(|l| (l as f32).exp2())
        }
    }

    /// Decodes 8x8 words recorded with `gain` back to 10-bit units of the
    /// adapter (appended to `out`).
    pub fn decode(bytes: &[u8], gain: f32, out: &mut Vec<Complex32>) {
        let k = 4.0 / gain;
        out.extend(bytes.chunks_exact(2).map(|w| {
            let v = |b: u8| (b as i8 as f32 + 0.5) * k;
            Complex32::new(v(w[1]), v(w[0]))
        }));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recording_words_read_back_and_match_the_8x8_lane_format() {
        let fmt = openvrx_core::LanePreset::I8Q8.format();
        let openvrx_core::lanes::LaneEncoding::Iq { i, q } = &fmt.encoding else { panic!() };
        // A weak antenna (RMS ~6 units, as the adapter idles) and a strong one.
        for amp in [6.0f32, 300.0] {
            let x: Vec<Complex32> =
                (0..4096).map(|k| Complex32::from_polar(amp, k as f32 * 0.37)).collect();
            let mut qz = rec::Quantizer::default();
            let mut bytes = Vec::new();
            let g = qz.push(&x, &mut bytes).expect("first block sets the gain");
            assert_eq!(bytes.len(), 2 * x.len());
            let rms8 = amp * g / 4.0;
            assert!((22.0..46.0).contains(&rms8), "amp {amp}: rms8 {rms8}");
            let mut back = Vec::new();
            rec::decode(&bytes, g, &mut back);
            let err = x.iter().zip(&back).map(|(a, b)| (a - b).norm()).fold(0f32, f32::max);
            assert!(err <= 4.0 / g * 0.75, "amp {amp}: error {err}");
            // What a C5-format reader makes of the words, over the gain.
            for (w, b) in bytes.chunks_exact(2).zip(&back) {
                let word = u16::from_le_bytes([w[0], w[1]]) as u32;
                assert!((i.decode(word) / g - b.re).abs() < 1e-3);
                assert!((q.decode(word) / g - b.im).abs() < 1e-3);
            }
        }
    }

    #[test]
    fn recording_gain_follows_the_level_with_hysteresis() {
        let block = |amp: f32| -> Vec<Complex32> { (0..2048).map(|k| Complex32::from_polar(amp, k as f32)).collect() };
        let mut qz = rec::Quantizer::default();
        let mut out = Vec::new();
        let g0 = qz.push(&block(100.0), &mut out).unwrap();
        // 1.5x louder stays in the band: no change.
        for _ in 0..20 {
            assert_eq!(qz.push(&block(150.0), &mut out), None);
        }
        // 8x quieter: a new gain after the settling banks.
        let changes: Vec<f32> = (0..20).filter_map(|_| qz.push(&block(12.5), &mut out)).collect();
        assert_eq!(changes, vec![g0 * 8.0]);
        // Far too loud for the gain: changes at once.
        assert!(qz.push(&block(400.0), &mut out).is_some());
    }

    #[test]
    fn header_roundtrip() {
        let h = FrameHeader {
            kind: KIND_BANK,
            payload: 65536,
            gen: 3,
            seq: 1234,
            fs: 20e6,
            centre_hz: 5_800e6,
            shift_hz: -1.25e6,
            gain_db: 31.5,
            flags: FLAG_TWO_PATHS,
            dropped: 7,
        };
        assert_eq!(parse_header(&write_header(&h)).unwrap(), h);
        let mut bad = write_header(&h);
        bad[0] ^= 1;
        assert!(parse_header(&bad).is_err());
    }

    /// The bridge was tuned below the wanted channel: the reader adds the
    /// offset back, so banks and status describe the wanted channel.
    #[test]
    fn reader_adds_the_tuning_offset_back() {
        assert_eq!((lo_offset_hz(5), lo_offset_hz(20), lo_offset_hz(40)), (0.0, 5e6, 10e6));
        let h = FrameHeader {
            kind: KIND_BANK,
            payload: 8,
            gen: 1,
            seq: 0,
            fs: 20e6,
            centre_hz: 5_875e6,
            shift_hz: 0.0,
            gain_db: 30.0,
            flags: FLAG_TWO_PATHS,
            dropped: 0,
        };
        let status = br#"{"state":"streaming","centre_hz":5875e6,"freq_hz":5875e6}"#;
        let mut stream = write_header(&h).to_vec();
        stream.extend_from_slice(&[0u8; 8]);
        stream.extend_from_slice(&write_header(&FrameHeader { kind: KIND_STATUS, payload: status.len(), ..h }));
        stream.extend_from_slice(status);
        let (tx, rx) = bounded(4);
        let shared = Shared::default();
        read_frames(&stream[..], tx, &shared, lo_offset_hz(20));
        let bank = rx.try_recv().unwrap();
        assert_eq!(bank.centre_hz + bank.shift_hz, 5_880e6);
        let st = shared.status.lock().unwrap().clone().unwrap();
        assert_eq!(st.freq_hz, 5_880e6);
    }

    #[test]
    fn unpack_both_paths_with_sign() {
        let a = [(2047i16, -2048i16), (-1, 1), (100, -100)];
        let b = [(-5i16, 7i16), (0, -1), (-2048, 2047)];
        let words = pack_words(&a, &b);
        let (mut pa, mut pb) = (Vec::new(), Vec::new());
        unpack_bank(&words, FLAG_TWO_PATHS, &mut pa, &mut pb);
        for k in 0..3 {
            assert_eq!(pa[k], Complex32::new(a[k].0 as f32 / 4.0, a[k].1 as f32 / 4.0));
            assert_eq!(pb[k], Complex32::new(b[k].0 as f32 / 4.0, b[k].1 as f32 / 4.0));
        }
        unpack_bank(&words, 0, &mut pa, &mut pb);
        assert_eq!(pa.len(), 3);
        assert!(pb.is_empty());
    }

    #[test]
    fn unpack_cu_layout() {
        // 8822C/E: path B Q at bit 32, I at bit 44.
        let w: u64 = (0x123u64) | (0x456u64 << 12) | (0x7ffu64 << 32) | (0x800u64 << 44);
        let (mut pa, mut pb) = (Vec::new(), Vec::new());
        unpack_bank(&w.to_le_bytes(), FLAG_TWO_PATHS | FLAG_CU, &mut pa, &mut pb);
        assert_eq!(pa[0], Complex32::new(0x123 as f32 / 4.0, 0x456 as f32 / 4.0));
        assert_eq!(pb[0], Complex32::new(-2048.0 / 4.0, 2047.0 / 4.0));
    }

    #[test]
    fn status_parses_with_missing_fields() {
        let s: WsdrStatus = serde_json::from_str(r#"{"state":"Streaming","usb3":true,"paths":2,"fs":2e7}"#).unwrap();
        assert_eq!(s.state, "Streaming");
        assert!(s.usb3);
        assert_eq!(s.fs, 20e6);
        assert!(s.error.is_empty());
        assert_eq!((s.late_drops, s.stale), (0, 0));
        assert!(s.gave_up.is_empty());
    }

    #[test]
    fn status_distinguishes_bank_loss_from_recovery_attempts() {
        let s: WsdrStatus = serde_json::from_str(
            r#"{"dropped":1,"late_drops":2,"stale":3,"rxdma_pulses":4,"gain_retries":5,"gave_up":"adapter_lost"}"#,
        )
        .unwrap();
        assert_eq!((s.dropped, s.late_drops, s.stale), (1, 2, 3));
        assert_eq!((s.rxdma_pulses, s.gain_retries), (4, 5));
        assert_eq!(s.gave_up, "adapter_lost");
    }
}
