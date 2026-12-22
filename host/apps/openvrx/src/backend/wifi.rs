// SPDX-License-Identifier: GPL-3.0-or-later
//! The Wi-Fi adapter as the live backend's receiver (signal source
//! "Wi-Fi adapter").
//!
//! ```text
//! [openvrx-wsdr bridge process]  adapter banks, paths A + B per sample
//!        | pipe, openvrx_hw::wsdr::WsdrReceiver (reader thread)
//! [DSP thread]  unpack -> DC removal per antenna -> two-antenna combiner
//!               (maximal ratio, openvrx_dsp::twopath) -> shift by the
//!               bridge's residual -> RxDsp::push_iq -> lines -> views
//! ```
//!
//! The adapter is one receiver (rx0) with two antennas. Both antennas are
//! sampled by one clock and one LO, so they differ only by a fixed skew
//! (measured by the combiner) and by each antenna's gain, phase and noise.
//! Combining before the FM discriminator gains up to 3 dB of C/N on average
//! over one antenna, and much more in a fade of one antenna, which is where
//! analog FM breaks up.
//!
//! Antennas A or B alone skip the combiner (Settings). Raw recording keeps
//! both antennas, 8 bits each, after the DC removal (`openvrx_hw::wsdr::rec`),
//! so a replay combines them again (`openvrx-cli` does).

use super::wifi_gain::{gain_step_db, BankLevel, GainLoop, LevelMeter, AGC_START_DB};
use super::live::{route_lines, DspCmd, DspShared, DspThread, RecMsg, RecTap, Routes, STATUS_NS};
use openvrx_format::{Event, EventKind, ReceiverInfo};
use openvrx_hw::wsdr::rec;
use crate::settings::{ReceiverSettings, WifiDiversity, WifiSettings};
use crate::source::RxStatus;
use openvrx_core::clock::now_ns;
use openvrx_core::{Complex32, LanePreset, LineRecord, RawBlock, RxId, SampleFormat};
use openvrx_dsp::twopath::{Shift, TwoPath, TwoPathConfig, TwoPathStats};
use openvrx_dsp::{RxDsp, RxDspConfig, RxEvent, RxStats};
use openvrx_hw::wsdr::{find_bridge, unpack_bank, WsdrBank, WsdrConfig, WsdrReceiver, WsdrStatus};
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::mpsc::{self, Receiver as MpscReceiver};
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// The adapter's receiver id (it is the only receiver).
pub const WIFI_RX: RxId = 0;
/// DC tracking time constant, as the DSP's own (`DcConfig`).
const DC_TC_S: f64 = 0.020;

/// State the DSP thread shares with the backend thread.
#[derive(Default)]
pub struct WifiLive {
    /// `WifiDiversity` as u8 (read per bank, so a change applies at once).
    diversity: AtomicU8,
    /// The combiner's view of the antennas while combining.
    pub paths: Mutex<Option<TwoPathStats>>,
    /// Mean power per antenna over the last bank, dB re 1 ADC unit^2.
    pub path_db: Mutex<[f32; 2]>,
    /// Gain of the last bank whose gain is known (< 0: none yet). Banks a
    /// change was under way in keep the one before.
    pub gain_db: Mutex<f32>,
    /// Raw sample levels for the gain loop, since it last looked.
    level: Mutex<LevelMeter>,
}

fn diversity_code(d: WifiDiversity) -> u8 {
    match d {
        WifiDiversity::Combine => 0,
        WifiDiversity::PathA => 1,
        WifiDiversity::PathB => 2,
    }
}

fn diversity_of(code: u8) -> WifiDiversity {
    match code {
        1 => WifiDiversity::PathA,
        2 => WifiDiversity::PathB,
        _ => WifiDiversity::Combine,
    }
}

/// The adapter as the live backend holds it.
pub struct WifiRadio {
    pub bridge: WsdrReceiver,
    pub settings: WifiSettings,
    pub live: Arc<WifiLive>,
    /// Whether an end of the bridge was already reported.
    pub end_reported: bool,
    /// Drives the gain when the settings ask for AGC.
    pub agc: GainLoop,
}

impl WifiRadio {
    /// Applies settings that do not need a restart (antennas, gain).
    pub fn apply(&mut self, s: &WifiSettings) -> Result<(), String> {
        self.live.diversity.store(diversity_code(s.diversity), Ordering::Relaxed);
        if s.gain_db != self.settings.gain_db {
            match s.gain_db {
                Some(g) => self.bridge.set_gain(Some(g))?,
                // The loop goes on from the gain in use (its nearest own).
                None => self.agc = GainLoop::new(self.bridge.config().gain_db.unwrap_or(AGC_START_DB)),
            }
        }
        self.settings = s.clone();
        Ok(())
    }

    /// One look of the gain loop (called often; it waits for a whole field
    /// at one gain itself).
    pub fn gain_tick(&mut self) -> Result<(), String> {
        if self.settings.gain_db.is_some() {
            return Ok(());
        }
        let Some(st) = self.bridge.status() else { return Ok(()) };
        self.agc.set_step_db(gain_step_db(st.gain_max));
        let Some(look) = self.live.level.lock().unwrap_or_else(|e| e.into_inner()).take() else {
            return Ok(());
        };
        // A field at another gain: the first look, back from a manual gain,
        // or banks from before the last change (asking again is harmless).
        if !self.agc.is_at(look.gain_db) || self.agc.look(look.t, look.rms, look.rail) {
            self.bridge.set_gain(Some(self.agc.gain_db()))?;
        }
        Ok(())
    }

    pub fn tune(&mut self, mhz: u32) -> Result<(), String> {
        self.bridge.tune(mhz as f64)
    }

    /// The antennas as the receivers of a raw recording
    /// (`openvrx_hw::wsdr::rec`).
    pub fn recording_infos(&self, mhz: u32, now: u64) -> Vec<ReceiverInfo> {
        let divider = (240.0 / self.settings.rate_msps as f64).round() as u32;
        let paths = self.bridge.status().map_or(2, |s| s.paths).clamp(1, 2) as usize;
        (0..paths)
            .map(|k| {
                let mut i = ReceiverInfo::new(k as RxId, SampleFormat::from_preset(LanePreset::I8Q8, divider));
                i.channel_mhz = mhz;
                i.board = rec::BOARD[k].to_string();
                i.start_host_ns = now;
                i
            })
            .collect()
    }

    /// The sidecar's `wifi_adapter` context: what a replay needs to
    /// process the antennas as live did.
    pub fn recording_context(&self) -> serde_json::Value {
        let st = self.bridge.status();
        let paths = *self.live.paths.lock().unwrap_or_else(|e| e.into_inner());
        serde_json::json!({
            "chip": st.as_ref().map(|s| s.chip.clone()),
            "usb3": st.as_ref().map(|s| s.usb3),
            "rate_msps": self.settings.rate_msps,
            "lo_offset_hz": openvrx_hw::wsdr::lo_offset_hz(self.settings.rate_msps),
            "invert": self.settings.invert,
            "antennas": self.settings.diversity.name(),
            "gain_db": self.settings.gain_db,
            "skew_samples": paths.map(|p| p.skew),
            "samples": "after DC removal, before combining; 8-bit, scaled per antenna (wifi_scale events); \
                        the adapter's own gain is in wifi_gain events",
        })
    }

    /// One line for the device list.
    pub fn description(&self) -> String {
        let st = self.bridge.status();
        match st {
            Some(s) if !s.chip.is_empty() => format!(
                "rx{WIFI_RX}: Wi-Fi adapter {} (USB {}, {} antennas, {:.0} MS/s)",
                s.chip,
                if s.usb3 { 3 } else { 2 },
                s.paths,
                s.fs / 1e6
            ),
            _ => format!("rx{WIFI_RX}: Wi-Fi adapter (starting)"),
        }
    }

    /// Warnings for the OSD: the bridge's standing note, its last error,
    /// and its end.
    pub fn warnings(&self) -> Vec<String> {
        let mut w = Vec::new();
        if let Some(s) = self.bridge.status() {
            if !s.note.is_empty() {
                w.push(format!("Wi-Fi adapter: {}", s.note));
            }
            if !s.error.is_empty() {
                w.push(format!("Wi-Fi adapter: {}", s.error));
            }
        }
        if let Some(e) = self.bridge.ended() {
            w.push(format!("Wi-Fi adapter stopped: {}", self.end_reason(&e)));
        }
        w
    }

    /// Why the bridge ended, from its last status or log lines.
    pub fn end_reason(&self, ended: &str) -> String {
        if let Some(s) = self.bridge.status().filter(|s| !s.error.is_empty()) {
            return s.error;
        }
        self.bridge
            .log_tail()
            .into_iter()
            .rev()
            .find(|l| !l.trim().is_empty())
            .unwrap_or_else(|| ended.to_string())
    }

    /// The OSD line of the receiver.
    pub fn rx_status(&self, r: &ReceiverSettings, stats: Option<&RxStats>, lines_dropped: u64) -> RxStatus {
        let st = self.bridge.status().unwrap_or_default();
        let (bytes, secs) = self.bridge.bytes();
        let gain = *self.live.gain_db.lock().unwrap_or_else(|e| e.into_inner());
        let gain_text = if self.settings.gain_db.is_none() {
            if gain >= 0.0 { format!("AGC {gain:.0}dB") } else { "AGC".to_string() }
        } else if gain >= 0.0 {
            format!("{gain:.0}dB")
        } else {
            "..".to_string()
        };
        RxStatus {
            rx: WIFI_RX,
            cn_db: stats.map_or(f32::NAN, |s| s.cn_db),
            power_db: stats.map_or(f32::NAN, |s| s.power_db),
            gain: gain.clamp(0.0, 255.0) as u8,
            gain_on_c5: false,
            gain_text,
            note: self.antenna_note(),
            sync_locked: stats.is_some_and(|s| s.lock == openvrx_dsp::LockState::Locked),
            freq_mhz: r.freq_mhz,
            sample_rate_hz: stats.map_or(st.fs, |s| s.sample_rate_hz),
            usb_bytes_per_s: if secs > 0.5 { bytes as f64 / secs } else { 0.0 },
            dropped_samples: stats.map_or(0, |s| s.lost_samples) + lines_dropped,
            dropped_transfers: st.dropped + st.late_drops + st.stale + self.bridge.dropped() + st.restarts,
            share: 0.0,
        }
    }

    /// "ant A+B 0.7/0.3", "ant A", or the per-antenna power before the
    /// combiner has the second antenna.
    fn antenna_note(&self) -> String {
        let d = diversity_of(self.live.diversity.load(Ordering::Relaxed));
        let p = *self.live.path_db.lock().unwrap_or_else(|e| e.into_inner());
        match d {
            WifiDiversity::PathA => format!("ant A {:.0}dB", p[0]),
            WifiDiversity::PathB => format!("ant B {:.0}dB", p[1]),
            WifiDiversity::Combine => {
                match *self.live.paths.lock().unwrap_or_else(|e| e.into_inner()) {
                    Some(s) if s.skew_settled => format!(
                        "ant A+B {:.0}/{:.0}dB w {:.2}/{:.2} skew {:+.1}{}",
                        s.snr_db[0],
                        s.snr_db[1],
                        s.weight[0],
                        s.weight[1],
                        s.skew,
                        // Noise-null weights in use, and the noise share both antennas have in common.
                        if s.nulling { format!(" null {:.2}", s.noise_coherence) } else { String::new() }
                    ),
                    Some(s) => format!("ant A+B {:.0}/{:.0}dB (measuring skew)", s.snr_db[0], s.snr_db[1]),
                    None => format!("ant A+B {:.0}/{:.0}dB", p[0], p[1]),
                }
            }
        }
    }
}

/// Bridge path from the settings, or found.
fn bridge_path(s: &WifiSettings) -> Result<PathBuf, String> {
    if let Some(p) = &s.bridge {
        return Ok(p.clone());
    }
    find_bridge().ok_or_else(|| {
        if cfg!(target_os = "windows") {
            "The Wi-Fi adapter bridge is available on Linux only. On Windows, select FX2 + C5 or use the test source.".into()
        } else {
            "The Wi-Fi adapter bridge (openvrx-wsdr) is not built. Build it with: cmake -S host/wsdr -B host/wsdr/build && cmake --build host/wsdr/build -j 4".into()
        }
    })
}

/// Lists the adapters the bridge sees (fast: no bring-up).
fn adapters(exe: &PathBuf) -> Result<Vec<String>, String> {
    let out = Command::new(exe)
        .arg("--list")
        .output()
        .map_err(|e| format!("running {}: {e}", exe.display()))?;
    Ok(String::from_utf8_lossy(&out.stdout)
        .lines()
        .filter(|l| !l.trim().is_empty())
        .map(str::to_string)
        .collect())
}

// The bridge scans again on startup. With a mixed list its first
// device can change, so keep generic settings unless every ID matches.
fn only_t3u(found: &[String]) -> bool {
    !found.is_empty() && found.iter().all(|line| {
        serde_json::from_str::<serde_json::Value>(line).is_ok_and(|v| {
            v["vid"] == "2357" && v["pid"].as_str().is_some_and(|s| s.eq_ignore_ascii_case("012d"))
        })
    })
}

/// DSP configuration for the adapter at `fs`: the receiver's own settings
/// with a sample format at that rate. The 8x8 lane format gives the right
/// full scale (+-512 in 10-bit units, the adapter's 12-bit +-2048 / 4);
/// its divider sets the rate (240 MHz / 12 = 20 MS/s, / 6 = 40 MS/s).
fn dsp_config(base: &RxDspConfig, fs: f64, invert: bool, t3u: bool) -> RxDspConfig {
    let mut cfg = openvrx_dsp::twopath::adapter_dsp_config(base, fs, invert);
    if t3u && fs == 40e6 && std::env::var("OPENVRX_SPLIT_CHROMA").as_deref() == Ok("1") {
        cfg.split_chroma = true;
    }
    if t3u && fs == 40e6 && cfg.channel_filter == openvrx_dsp::ChannelFilterConfig::default() {
        cfg.channel_filter.min_cutoff_hz = 3.25e6;
        cfg.channel_filter.cn_lo_db = 7.0;
    }
    cfg
}

/// Starts the bridge and the DSP thread.
pub(super) fn open(
    s: &WifiSettings,
    r: &ReceiverSettings,
    base_cfg: RxDspConfig,
    routes: Arc<Routes>,
    tap: Arc<RecTap>,
) -> Result<(WifiRadio, DspThread), String> {
    let exe = bridge_path(s)?;
    let found = adapters(&exe)?;
    if found.is_empty() {
        return Err("no Wi-Fi adapter found (RTL8812BU/CU/EU such as the TP-Link Archer T3U); \
                    if it is plugged in, see host/wsdr/README.md (udev rule, rtw88 driver)"
            .into());
    }
    log::info!("Wi-Fi adapters: {}", found.join(", "));
    let bridge = WsdrReceiver::start(WsdrConfig {
        exe,
        mhz: r.freq_mhz as f64,
        rate_msps: s.rate_msps,
        // Never the chip's AGC (Wi-Fi's; see wifi_gain): a fixed gain the
        // loop then moves.
        gain_db: Some(s.gain_db.unwrap_or(AGC_START_DB)),
    })?;
    let live = Arc::new(WifiLive::default());
    live.diversity.store(diversity_code(s.diversity), Ordering::Relaxed);
    *live.gain_db.lock().unwrap_or_else(|e| e.into_inner()) = -1.0;
    let (cmd_tx, cmd_rx) = mpsc::channel();
    let shared = Arc::new(DspShared::default());
    let stop = Arc::new(AtomicBool::new(false));
    let ctx = WifiDspCtx {
        banks: bridge.banks().clone(),
        cmds: cmd_rx,
        routes,
        shared: Arc::clone(&shared),
        live: Arc::clone(&live),
        stop: Arc::clone(&stop),
        invert: s.invert,
        t3u: only_t3u(&found),
        tap,
    };
    let thread = std::thread::Builder::new()
        .name("openvrx-dsp-wifi".into())
        .spawn(move || dsp_loop(ctx, base_cfg))
        .map_err(|e| e.to_string())?;
    let dsp = DspThread {
        cmd: cmd_tx,
        shared,
        stop,
        thread: Some(thread),
    };
    Ok((
        WifiRadio {
            bridge,
            settings: s.clone(),
            live,
            end_reported: false,
            agc: GainLoop::new(s.gain_db.unwrap_or(AGC_START_DB)),
        },
        dsp,
    ))
}

struct WifiDspCtx {
    banks: crossbeam_channel::Receiver<WsdrBank>,
    cmds: MpscReceiver<DspCmd>,
    routes: Arc<Routes>,
    shared: Arc<DspShared>,
    live: Arc<WifiLive>,
    stop: Arc<AtomicBool>,
    invert: bool,
    t3u: bool,
    /// Raw recording input (open while recording).
    tap: Arc<RecTap>,
}

/// Per-antenna DC tracker: the mean of each bank, smoothed with the DSP's
/// time constant, subtracted before the combiner (the adapter's LO leakage
/// would otherwise land inside the channel once shifted).
#[derive(Default)]
struct Dc {
    est: Complex32,
    primed: bool,
}

impl Dc {
    /// `level`: of `x` as it is now. Returns the mean power of what is
    /// left, dB re 1 ADC unit^2 (NaN: no samples).
    fn run(&mut self, x: &mut [Complex32], fs: f64, level: &BankLevel) -> f32 {
        if x.is_empty() {
            return f32::NAN;
        }
        let mean = level.mean;
        if self.primed {
            let alpha = ((x.len() as f64 / fs) / DC_TC_S).min(1.0) as f32;
            self.est += (mean - self.est) * alpha;
        } else {
            self.est = mean;
            self.primed = true;
        }
        let d = self.est;
        for z in x.iter_mut() {
            *z -= d;
        }
        let left = level.var + (mean - d).norm_sqr() as f64;
        (10.0 * left.max(1e-12).log10()) as f32
    }
}


/// One stream run's state on the front end's thread (a restart of the
/// adapter's stream, a new rate, or a change of antennas starts over).
struct Run {
    gen: u32,
    fs: f64,
    mode: WifiDiversity,
    next_seq: u64,
    dc: [Dc; 2],
}

impl Run {
    fn new(bank: &WsdrBank, mode: WifiDiversity) -> Run {
        Run {
            gen: bank.gen,
            fs: bank.fs,
            mode,
            next_seq: bank.seq,
            dc: [Dc::default(), Dc::default()],
        }
    }
}

/// The front end's side of a raw recording: each bank's two antennas as
/// 8x8 words (rx0 = A, rx1 = B), sent to the recorder together.
#[derive(Default)]
struct Recorder {
    /// The tap was open at the last bank.
    on: bool,
    /// Stream byte of the next bank (per antenna; the same for both).
    next_byte: u64,
    qz: [rec::Quantizer; 2],
    /// Residual shift last stated in the recording.
    shift_hz: Option<f64>,
    /// Adapter gain last stated in the recording.
    gain_db: Option<f32>,
}

impl Recorder {
    /// `banks` banks of `n` samples that will not come: the recording
    /// shows a gap there (the writer logs it from the byte jump).
    fn skip(&mut self, banks: u64, n: u64) {
        self.next_byte += banks * n * 2;
    }

    fn bank(&mut self, tap: &RecTap, bank: &BankMeta, a: &[Complex32], b: &[Complex32]) {
        let n = a.len() as u64;
        let first_byte = self.next_byte;
        self.next_byte += 2 * n;
        let tx = tap.tx.lock().unwrap_or_else(|e| e.into_inner()).clone();
        let Some(tx) = tx else {
            self.on = false;
            return;
        };
        if !self.on {
            // A new recording: each antenna's first block states its scale,
            // and the first bank the shift and the adapter's gain.
            self.on = true;
            self.shift_hz = None;
            self.gain_db = None;
        }
        let mut events = Vec::new();
        if self.shift_hz != Some(bank.shift_hz) {
            let mut fields = serde_json::Map::new();
            fields.insert("hz".into(), serde_json::json!(bank.shift_hz));
            fields.insert("centre_hz".into(), serde_json::json!(bank.centre_hz));
            events.push(Event::new(
                Some(0),
                bank.host_ns,
                None,
                EventKind::Other { kind: rec::SHIFT_EVENT.into(), fields },
            ));
            self.shift_hz = Some(bank.shift_hz);
        }
        if self.gain_db != Some(bank.gain_db) {
            let mut fields = serde_json::Map::new();
            // Two decimals: the header's f32 would print its rounding error.
            let db = (bank.gain_db >= 0.0).then(|| (bank.gain_db as f64 * 100.0).round() / 100.0);
            fields.insert("db".into(), serde_json::json!(db));
            events.push(Event::new(
                Some(0),
                bank.host_ns,
                None,
                EventKind::Other { kind: rec::GAIN_EVENT.into(), fields },
            ));
            self.gain_db = Some(bank.gain_db);
            // The level steps here: fit the 8 bits to it from this bank on,
            // not after the scale's own settling time.
            self.qz.iter_mut().for_each(rec::Quantizer::reset);
        }
        let mut blocks = Vec::with_capacity(2);
        for (k, x) in [a, b].into_iter().enumerate() {
            if x.is_empty() {
                continue;
            }
            let mut data = Vec::with_capacity(2 * x.len());
            if let Some(g) = self.qz[k].push(x, &mut data) {
                let mut fields = serde_json::Map::new();
                fields.insert("gain".into(), serde_json::json!(g));
                events.push(Event::new(
                    Some(k as RxId),
                    bank.host_ns,
                    None,
                    EventKind::Other { kind: rec::SCALE_EVENT.into(), fields },
                ));
            }
            blocks.push(RawBlock {
                rx: k as RxId,
                seq: bank.seq,
                first_byte,
                host_ns: bank.host_ns,
                data,
            });
        }
        if tx.try_send(RecMsg::Blocks(events, blocks)).is_err() {
            tap.dropped.fetch_add(1, Ordering::Relaxed);
            // Its events went with it: state the gain, scales and shift again.
            self.shift_hz = None;
            self.gain_db = None;
        }
    }
}

/// What a recording needs of a bank besides its samples.
#[derive(Clone, Copy, Debug)]
struct BankMeta {
    seq: u64,
    host_ns: u64,
    shift_hz: f64,
    centre_hz: f64,
    gain_db: f32,
}

impl BankMeta {
    fn of(b: &WsdrBank) -> BankMeta {
        BankMeta { seq: b.seq, host_ns: b.host_ns, shift_hz: b.shift_hz, centre_hz: b.centre_hz, gain_db: b.gain_db }
    }
}

/// One bank's antennas after the DC removal (B empty: one antenna). The
/// combiner and the recording read the same copy.
struct Pair {
    a: Vec<Complex32>,
    b: Vec<Complex32>,
}

/// What the front end hands the recording thread, in stream order.
enum RecIn {
    /// `skip` banks of `n` samples left out first (stream gaps, restarts,
    /// or banks this queue had no room for), then this bank's antennas.
    Bank { meta: BankMeta, skip: u64, pair: Arc<Pair> },
    /// The recording ended (the next bank starts a new one).
    Off,
}

/// Banks in flight to the recording thread (8192 samples each, so about
/// 0.1 s at 40 MS/s, 64 MB when full). Full: the bank is left out of the
/// recording (a gap in the file), the live picture never waits for the
/// recording.
const REC_QUEUE: usize = 512;

/// The recording's packing (8 bits per I and Q, both antennas: 80 M values
/// a second at 40 MS/s) on its own thread: on the front end's thread it
/// pushed that thread past real time and the reader dropped banks (red
/// bands on screen while recording).
fn rec_loop(rx: crossbeam_channel::Receiver<RecIn>, tap: Arc<RecTap>) {
    let mut rec = Recorder::default();
    while let Ok(m) = rx.recv() {
        match m {
            RecIn::Bank { meta, skip, pair } => {
                if skip > 0 {
                    rec.skip(skip, pair.a.len() as u64);
                }
                rec.bank(&tap, &meta, &pair.a, &pair.b);
            }
            RecIn::Off => rec.on = false,
        }
    }
}

/// The front end's side of the recording thread.
struct RecFeed {
    tx: Option<crossbeam_channel::Sender<RecIn>>,
    thread: Option<std::thread::JoinHandle<()>>,
    /// A recording was open at the last bank.
    open: bool,
    /// Banks to leave out before the next one sent.
    skip: u64,
}

impl RecFeed {
    fn new(tap: Arc<RecTap>) -> RecFeed {
        let (tx, rx) = crossbeam_channel::bounded(REC_QUEUE);
        let thread = std::thread::Builder::new()
            .name("openvrx-wifi-rec".into())
            .spawn(move || rec_loop(rx, tap))
            .map_err(|e| log::error!("Wi-Fi recording thread: {e}"))
            .ok();
        RecFeed { tx: thread.is_some().then_some(tx), thread, open: false, skip: 0 }
    }

    /// `banks` banks that will not come (only counted while recording).
    fn skip(&mut self, banks: u64) {
        if self.open {
            self.skip += banks;
        }
    }

    fn bank(&mut self, tap: &RecTap, bank: &WsdrBank, pair: &Arc<Pair>) {
        let Some(tx) = &self.tx else { return };
        let open = tap.tx.lock().unwrap_or_else(|e| e.into_inner()).is_some();
        if !open {
            if self.open {
                self.open = false;
                self.skip = 0;
                let _ = tx.send(RecIn::Off);
            }
            return;
        }
        self.open = true;
        let m = RecIn::Bank { meta: BankMeta::of(bank), skip: self.skip, pair: Arc::clone(pair) };
        match tx.try_send(m) {
            Ok(()) => self.skip = 0,
            Err(_) => {
                self.skip += 1;
                tap.dropped.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

impl Drop for RecFeed {
    fn drop(&mut self) {
        self.tx = None;
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// What the front end hands the combiner's thread, in stream order.
enum Mid {
    /// As [`Front::Start`], and the antennas to use from here on.
    Start { fs: f64, rebuild: bool, mode: WifiDiversity },
    /// Samples lost on the way (both antennas).
    Gap(u64),
    Bank { pair: Arc<Pair>, shift_hz: f64, host_ns: u64 },
}

/// Banks in flight to the combiner's thread (about 6 ms at 40 MS/s). Small:
/// a queue that fills when a thread falls behind is delay on the screen,
/// and the queues on either side already absorb a stall.
const MID_QUEUE: usize = 32;

/// What the combiner's thread hands the DSP thread, in stream order.
enum Front {
    /// A new stream run: `rebuild` for a new rate (a new RxDsp), else the
    /// DSP's tracking is reset (new run of the adapter, other antennas).
    Start { fs: f64, rebuild: bool },
    /// Samples lost on the way (both antennas).
    Gap(u64),
    /// One bank as a single complex stream at the channel.
    Samples { iq: Vec<Complex32>, host_ns: u64 },
}

/// Banks in flight between the two threads (about 40 ms at 20 MS/s). When
/// the DSP falls behind, the front end waits on this queue, the bridge
/// reader's queue fills, and the reader drops whole banks: gaps, never a
/// growing delay.
const FRONT_QUEUE: usize = 96;

/// The DSP (the heaviest part) on this thread, the front end on two more:
/// unpack, level, DC and the recording's feed (`front_loop`), then combine
/// and shift (`mix_loop`). As one thread, the front end came so close to a
/// full core at 40 MS/s that a lower CPU clock with a recording on top made
/// it lose samples (black lines on screen).
fn dsp_loop(c: WifiDspCtx, base: RxDspConfig) {
    let (tx, rx) = crossbeam_channel::bounded::<Front>(FRONT_QUEUE);
    let (mid_tx, mid_rx) = crossbeam_channel::bounded::<Mid>(MID_QUEUE);
    let mix = {
        let live = Arc::clone(&c.live);
        std::thread::Builder::new().name("openvrx-wifi-mix".into()).spawn(move || mix_loop(mid_rx, live, tx))
    };
    let mix = match mix {
        Ok(t) => t,
        Err(e) => {
            log::error!("Wi-Fi combiner thread: {e}");
            return;
        }
    };
    let front = {
        let (banks, live, stop, tap) = (c.banks.clone(), Arc::clone(&c.live), Arc::clone(&c.stop), Arc::clone(&c.tap));
        std::thread::Builder::new()
            .name("openvrx-wifi-front".into())
            .spawn(move || front_loop(banks, live, stop, tap, mid_tx))
    };
    let front = match front {
        Ok(t) => t,
        Err(e) => {
            // Its end of the queue went with it, so the combiner ends too.
            log::error!("Wi-Fi front-end thread: {e}");
            let _ = mix.join();
            return;
        }
    };
    let mut base = base;
    let mut dsp: Option<RxDsp> = None;
    let mut fs = 0.0;
    let mut lines: Vec<LineRecord> = Vec::with_capacity(256);
    let mut last_stats = 0u64;
    while !c.stop.load(Ordering::Relaxed) {
        while let Ok(cmd) = c.cmds.try_recv() {
            match cmd {
                DspCmd::Config(cfg) => {
                    base = *cfg;
                    if let Some(d) = dsp.as_mut() {
                        d.set_config(dsp_config(&base, fs, c.invert, c.t3u));
                    }
                }
                DspCmd::Event(e) => {
                    if let Some(d) = dsp.as_mut() {
                        d.note_event(e);
                    }
                }
            }
        }
        let msg = match rx.recv_timeout(Duration::from_millis(100)) {
            Ok(m) => m,
            Err(crossbeam_channel::RecvTimeoutError::Timeout) => continue,
            Err(crossbeam_channel::RecvTimeoutError::Disconnected) => break,
        };
        match msg {
            Front::Start { fs: f, rebuild } => {
                match dsp.as_mut() {
                    Some(d) if !rebuild => d.note_event(RxEvent::Reset),
                    _ => dsp = Some(RxDsp::new(WIFI_RX, dsp_config(&base, f, c.invert, c.t3u))),
                }
                fs = f;
            }
            Front::Gap(n) => {
                if let Some(d) = dsp.as_mut() {
                    d.mark_gap(n);
                }
            }
            Front::Samples { iq, host_ns } => {
                let Some(d) = dsp.as_mut() else { continue };
                lines.clear();
                d.push_iq(&iq, host_ns, &mut lines);
                if !lines.is_empty() {
                    route_lines(WIFI_RX, &mut lines, &c.routes, &c.shared);
                }
                let now = now_ns();
                if now - last_stats >= STATUS_NS {
                    *c.shared.stats.lock().unwrap_or_else(|e| e.into_inner()) = Some(d.stats());
                    last_stats = now;
                }
            }
        }
    }
    // A thread blocked on a queue sees it closed and ends, back to front.
    drop(rx);
    let _ = mix.join();
    let _ = front.join();
    if let Some(d) = dsp.as_ref() {
        *c.shared.stats.lock().unwrap_or_else(|e| e.into_inner()) = Some(d.stats());
    }
}

/// Banks -> both antennas' samples without their DC (see `dsp_loop`).
fn front_loop(
    banks: crossbeam_channel::Receiver<WsdrBank>,
    live: Arc<WifiLive>,
    stop: Arc<AtomicBool>,
    tap: Arc<RecTap>,
    tx: crossbeam_channel::Sender<Mid>,
) {
    let mut run: Option<Run> = None;
    let mut rec = RecFeed::new(Arc::clone(&tap));
    while !stop.load(Ordering::Relaxed) {
        let bank = match banks.recv_timeout(Duration::from_millis(100)) {
            Ok(b) => b,
            Err(crossbeam_channel::RecvTimeoutError::Timeout) => continue,
            Err(crossbeam_channel::RecvTimeoutError::Disconnected) => return,
        };
        if bank.fs <= 0.0 || bank.flags & openvrx_hw::wsdr::FLAG_GAPPED != 0 {
            continue;
        }
        let (mut a, mut b) = (Vec::new(), Vec::new());
        unpack_bank(&bank.data, bank.flags, &mut a, &mut b);
        let levels = [BankLevel::of(&a), BankLevel::of(&b)];
        live.level.lock().unwrap_or_else(|e| e.into_inner()).add(bank.gain_db, bank.fs, a.len(), &levels);
        let mut mode = diversity_of(live.diversity.load(Ordering::Relaxed));
        if b.is_empty() && mode != WifiDiversity::PathA {
            mode = WifiDiversity::PathA;
        }

        // A new rate rebuilds the DSP; a new stream run or antenna mode
        // restarts the combiner and resets the DSP's tracking.
        let n = bank.samples() as u64;
        let rebuild = run.as_ref().is_none_or(|r| r.fs != bank.fs);
        if rebuild || run.as_ref().is_some_and(|r| r.gen != bank.gen || r.mode != mode) {
            // A new run of the stream: a break in the recording too.
            if run.is_some() {
                rec.skip(1);
            }
            run = Some(Run::new(&bank, mode));
            if tx.send(Mid::Start { fs: bank.fs, rebuild, mode }).is_err() {
                return;
            }
        }
        let Some(r) = run.as_mut() else { continue };

        // Banks the bridge or the reader dropped: a gap on both antennas.
        if bank.seq > r.next_seq {
            let lost = bank.seq - r.next_seq;
            rec.skip(lost);
            if tx.send(Mid::Gap(lost * n)).is_err() {
                return;
            }
        }
        r.next_seq = bank.seq + 1;

        let path_db = [r.dc[0].run(&mut a, r.fs, &levels[0]), r.dc[1].run(&mut b, r.fs, &levels[1])];
        *live.path_db.lock().unwrap_or_else(|e| e.into_inner()) = path_db;
        let pair = Arc::new(Pair { a, b });
        rec.bank(&tap, &bank, &pair);
        if bank.gain_db >= 0.0 {
            *live.gain_db.lock().unwrap_or_else(|e| e.into_inner()) = bank.gain_db;
        }
        if tx.send(Mid::Bank { pair, shift_hz: bank.shift_hz, host_ns: bank.host_ns }).is_err() {
            return;
        }
    }
}

/// Both antennas -> one complex stream at the channel (see `dsp_loop`).
/// Ends when the front end does, or when the DSP thread stops listening.
fn mix_loop(
    rx: crossbeam_channel::Receiver<Mid>,
    live: Arc<WifiLive>,
    tx: crossbeam_channel::Sender<Front>,
) {
    /// The combiner's half of a stream run (`Run` has the front end's).
    struct Mix {
        fs: f64,
        mode: WifiDiversity,
        comb: TwoPath,
        shift: Shift,
    }
    let mut mix: Option<Mix> = None;
    let mut last_stats = 0u64;
    for m in rx.iter() {
        let out = match (m, mix.as_mut()) {
            (Mid::Start { fs, rebuild, mode }, _) => {
                let comb = TwoPath::new(fs, TwoPathConfig::default());
                mix = Some(Mix { fs, mode, comb, shift: Shift::default() });
                Front::Start { fs, rebuild }
            }
            // Never: a run starts with `Start`.
            (_, None) => continue,
            (Mid::Gap(n), Some(x)) => {
                x.comb.gap();
                Front::Gap(n)
            }
            (Mid::Bank { pair, shift_hz, host_ns }, Some(x)) => {
                // One antenna alone goes on as it is, and is copied only
                // while the recording still reads it.
                let mut iq = match x.mode {
                    WifiDiversity::Combine => {
                        let mut out = Vec::with_capacity(pair.a.len());
                        x.comb.set_channel_hz(shift_hz);
                        x.comb.process(&pair.a, &pair.b, &mut out);
                        out
                    }
                    WifiDiversity::PathA => Arc::try_unwrap(pair).map_or_else(|p| p.a.clone(), |p| p.a),
                    WifiDiversity::PathB => Arc::try_unwrap(pair).map_or_else(|p| p.b.clone(), |p| p.b),
                };
                x.shift.run(&mut iq, shift_hz, x.fs);
                let now = now_ns();
                if now - last_stats >= STATUS_NS {
                    *live.paths.lock().unwrap_or_else(|e| e.into_inner()) =
                        (x.mode == WifiDiversity::Combine).then(|| x.comb.stats());
                    last_stats = now;
                }
                Front::Samples { iq, host_ns }
            }
        };
        if tx.send(out).is_err() {
            return;
        }
    }
}

/// Status of the bridge for `rx_snapshot` (recording context, logs).
pub fn status_json(s: &Option<WsdrStatus>) -> serde_json::Value {
    match s {
        Some(s) => serde_json::json!({
            "state": s.state, "chip": s.chip, "usb3": s.usb3, "paths": s.paths, "fs": s.fs,
            "centre_hz": s.centre_hz, "freq_hz": s.freq_hz, "agc": s.agc, "gain_db": s.gain_db,
            "banks": s.banks, "restarts": s.restarts, "reopens": s.reopens, "dropped": s.dropped,
            "late_drops": s.late_drops, "stale": s.stale, "rxdma_pulses": s.rxdma_pulses,
            "gain_retries": s.gain_retries, "gave_up": s.gave_up,
        }),
        None => serde_json::Value::Null,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rates_map_to_exact_dividers() {
        let base = RxDspConfig::default();
        assert_eq!(dsp_config(&base, 20e6, false, true).sample_rate_hz(), 20e6);
        assert_eq!(dsp_config(&base, 40e6, true, true).sample_rate_hz(), 40e6);
        assert!(dsp_config(&base, 40e6, true, true).invert);
        assert!(!dsp_config(&base, 20e6, false, true).glitch.enabled);
    }

    #[test]
    fn channel_defaults_are_specific_to_the_40_msps_t3u() {
        let id = r#"{"vid":"2357","pid":"012d","chip_pid":"b812"}"#.to_string();
        assert!(only_t3u(std::slice::from_ref(&id)));
        assert!(!only_t3u(&[]));
        assert!(!only_t3u(&["invalid".into()]));
        assert!(!only_t3u(&[id, r#"{"vid":"2357","pid":"0001"}"#.into()]));
        let mut base = RxDspConfig::default();
        let cfg = dsp_config(&base, 40e6, false, true);
        assert_eq!(cfg.channel_filter.min_cutoff_hz, 3.25e6);
        assert_eq!(cfg.channel_filter.cn_lo_db, 7.0);
        assert_eq!(cfg.channel_filter.cn_hi_db, 10.0);
        assert_eq!(cfg.channel_filter.cutoff_hz, 8e6);
        assert_eq!(dsp_config(&base, 20e6, false, true).channel_filter, base.channel_filter);
        assert_eq!(dsp_config(&base, 40e6, false, false).channel_filter, base.channel_filter);
        base.channel_filter.min_cutoff_hz = 4e6;
        assert_eq!(dsp_config(&base, 40e6, false, true).channel_filter, base.channel_filter);
    }

    /// Two antennas of one FM video signal (same LO and clock, B three
    /// samples late, independent noise and DC), as 8822B banks with a
    /// 1.25 MHz residual shift, through the real DSP thread. Returns the
    /// final DSP statistics and the number of lines routed.
    fn run_chain(mode: WifiDiversity, snr_db: f64, seconds: f64) -> (RxStats, usize) {
        let (stats, lines, _) = run_chain_fs(mode, snr_db, seconds, 20e6, Arc::default());
        (stats, lines)
    }

    /// As `run_chain` at any adapter rate; also returns the DSP thread's
    /// wall time (the banks are generated before it starts).
    fn run_chain_fs(
        mode: WifiDiversity,
        snr_db: f64,
        seconds: f64,
        fs: f64,
        tap: Arc<RecTap>,
    ) -> (RxStats, usize, f64) {
        use openvrx_dsp::testsig::{Rng, SigGen, SigSpec};
        let shift = 1.25e6;
        // Generated at 2 fs, so B can lead A by half samples (the 8812BU
        // shows about 2.9 samples at 20 MS/s).
        let mut gen = SigGen::new(SigSpec {
            sample_format: SampleFormat::from_preset(LanePreset::I8Q8, (120e6 / fs).round() as u32),
            // The carrier sits at +shift in the adapter's band; blanking
            // 1 MHz below the carrier as the generator's default.
            blank_hz: shift - 1.0e6,
            ..SigSpec::default()
        });
        let (bank_tx, bank_rx) = crossbeam_channel::bounded(64);
        let (line_tx, line_rx) = crossbeam_channel::unbounded();
        let routes: Arc<Routes> = Arc::new(Mutex::new(vec![(0, line_tx, vec![WIFI_RX])]));
        let shared = Arc::new(DspShared::default());
        let live = Arc::new(WifiLive::default());
        live.diversity.store(diversity_code(mode), Ordering::Relaxed);
        let (_cmd_tx, cmd_rx) = mpsc::channel();
        let ctx = WifiDspCtx {
            banks: bank_rx,
            cmds: cmd_rx,
            routes,
            shared: Arc::clone(&shared),
            live,
            stop: Arc::new(AtomicBool::new(false)),
            invert: false,
            t3u: true,
            tap,
        };
        let amp = 600.0; // 12-bit units
        let sigma = amp / 10f64.powf(snr_db / 20.0) / std::f64::consts::SQRT_2;
        let mut rng = [Rng::new(11), Rng::new(22)];
        let lead2 = 5; // half samples: B leads A by 2.5 samples
        let n_bank = 8192;
        let mut x2: Vec<(f32, f32)> = Vec::new();
        let c = gen.next(64);
        x2.extend(c.clean_re.iter().zip(&c.clean_im).map(|(&r, &i)| (r, i)));
        let banks = (seconds * fs / n_bank as f64) as u64;
        let mut all = Vec::with_capacity(banks as usize);
        for seq in 0..banks {
            let c = gen.next(2 * n_bank);
            x2.extend(c.clean_re.iter().zip(&c.clean_im).map(|(&r, &i)| (r, i)));
            let mut a = Vec::with_capacity(n_bank);
            let mut b = Vec::with_capacity(n_bank);
            for k in 0..n_bank {
                let s = x2[2 * k + 32];
                let sb = x2[2 * k + 32 + lead2];
                let q = |x: f64| x.round().clamp(-2048.0, 2047.0) as i16;
                let na = (rng[0].gauss() * sigma, rng[0].gauss() * sigma);
                let nb = (rng[1].gauss() * sigma, rng[1].gauss() * sigma);
                a.push((q(s.0 as f64 * amp + na.0 + 40.0), q(s.1 as f64 * amp + na.1 - 25.0)));
                // B: another antenna, 4 dB weaker and turned by 1 rad.
                let (bre, bim) = (sb.0 as f64 * 0.63, sb.1 as f64 * 0.63);
                let (cs, sn) = (1f64.cos(), 1f64.sin());
                b.push((
                    q((bre * cs - bim * sn) * amp + nb.0 - 30.0),
                    q((bre * sn + bim * cs) * amp + nb.1 + 15.0),
                ));
            }
            let bank = WsdrBank {
                gen: 1,
                seq,
                fs,
                centre_hz: 5_800e6 - shift,
                shift_hz: shift,
                // A gain change half way, with one mixed bank.
                gain_db: match seq.cmp(&(banks / 2)) {
                    std::cmp::Ordering::Less => 30.4,
                    std::cmp::Ordering::Equal => -1.0,
                    std::cmp::Ordering::Greater => 26.6,
                },
                flags: openvrx_hw::wsdr::FLAG_TWO_PATHS,
                bridge_dropped: 0,
                host_ns: now_ns(),
                data: openvrx_hw::wsdr::pack_words(&a, &b),
            };
            all.push(bank);
            x2.drain(..2 * n_bank);
        }
        let t0 = std::time::Instant::now();
        let t = std::thread::spawn(move || dsp_loop(ctx, RxDspConfig::default()));
        for bank in all {
            bank_tx.send(bank).unwrap();
        }
        drop(bank_tx);
        t.join().unwrap();
        let wall = t0.elapsed().as_secs_f64();
        let stats = shared.stats.lock().unwrap().clone().expect("stats");
        (stats, line_rx.try_iter().count(), wall)
    }

    /// Real-time margin of the DSP thread (release build only):
    /// `cargo test --release -p openvrx wifi_dsp_speed -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn wifi_dsp_speed() {
        for mode in [WifiDiversity::PathA, WifiDiversity::Combine] {
            for fs in [20e6, 40e6] {
                let secs = 1.0;
                let (st, lines, wall) = run_chain_fs(mode, 15.0, secs, fs, Arc::default());
                eprintln!(
                    "{mode:?} {} MS/s: DSP {wall:.2} s for {secs} s of signal, lock {:?}, C/N {:.1}, lines {lines}",
                    fs / 1e6,
                    st.lock,
                    st.cn_db
                );
            }
        }
    }

    /// Front-end stages one by one at 40 MS/s, s per s of signal (cargo
    /// test --release -p openvrx -- --ignored --nocapture front_stage_costs).
    #[test]
    #[ignore]
    fn front_stage_costs() {
        let fs = 40e6;
        let n = 65_536; // samples per bank
        let banks = 610; // ~1 s
        let mut rng = 1u64;
        let mut r = || {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            ((rng >> 40) as i32 % 600 - 300) as i16
        };
        let words: Vec<(i16, i16)> = (0..n).map(|_| (r(), r())).collect();
        let wb: Vec<(i16, i16)> = (0..n).map(|_| (r(), r())).collect();
        let data = openvrx_hw::wsdr::pack_words(&words, &wb);
        let flags = openvrx_hw::wsdr::FLAG_TWO_PATHS;
        let mut lv = LevelMeter::default();
        let mut dc = [Dc::default(), Dc::default()];
        let mut comb = TwoPath::new(fs, TwoPathConfig::default());
        let mut shift = Shift::default();
        let mut out = Vec::new();
        let mut t = [0f64; 6];
        for _ in 0..banks {
            let mut c = std::time::Instant::now();
            let mut lap = |k: usize, t: &mut [f64; 6]| {
                t[k] += c.elapsed().as_secs_f64();
                c = std::time::Instant::now();
            };
            let (mut a, mut b) = (Vec::new(), Vec::new());
            unpack_bank(&data, flags, &mut a, &mut b);
            lap(0, &mut t);
            let levels = [BankLevel::of(&a), BankLevel::of(&b)];
            lv.add(30.0, fs, a.len(), &levels);
            lap(1, &mut t);
            dc[0].run(&mut a, fs, &levels[0]);
            dc[1].run(&mut b, fs, &levels[1]);
            lap(2, &mut t);
            let pair = Arc::new(Pair { a, b });
            let _rec = Arc::clone(&pair);
            lap(3, &mut t);
            comb.process(&pair.a, &pair.b, &mut out);
            lap(4, &mut t);
            shift.run(&mut out, 0.25 * fs, fs);
            lap(5, &mut t);
        }
        let secs = (banks * n) as f64 / fs;
        let names = ["unpack", "level", "DC", "share", "combine", "shift"];
        for (k, name) in names.iter().enumerate() {
            eprintln!("{name:12} {:.3} s/s", t[k] / secs);
        }
        // Each on its own thread.
        eprintln!("{:12} {:.3} s/s", "front_loop", t[..4].iter().sum::<f64>() / secs);
        eprintln!("{:12} {:.3} s/s", "mix_loop", t[4..].iter().sum::<f64>() / secs);
    }

    /// What the recorder gets while recording: both antennas of every bank
    /// in one message, back to back in the stream, each antenna's gain
    /// stated before its first block, at a level that fills 8 bits.
    #[test]
    fn recording_sends_both_antennas_together_with_their_gains() {
        let (tx, rx) = mpsc::sync_channel(10_000);
        let tap = Arc::new(RecTap::default());
        *tap.tx.lock().unwrap() = Some(tx);
        run_chain_fs(WifiDiversity::Combine, 10.0, 0.1, 20e6, Arc::clone(&tap));
        *tap.tx.lock().unwrap() = None;
        let msgs: Vec<RecMsg> = rx.try_iter().collect();
        assert!(msgs.len() >= 240, "{} banks", msgs.len());
        assert_eq!(tap.dropped.load(Ordering::Relaxed), 0);
        let mut next = None;
        let mut gains = [None, None];
        let mut shift = None;
        let mut adapter_gain = Vec::new();
        for (n, m) in msgs.iter().enumerate() {
            let RecMsg::Blocks(events, blocks) = m else { panic!("not a block pair") };
            for e in events {
                let EventKind::Other { kind, fields } = &e.kind else { panic!() };
                match kind.as_str() {
                    rec::SCALE_EVENT => gains[e.rx.unwrap() as usize] = fields["gain"].as_f64(),
                    rec::SHIFT_EVENT => shift = fields["hz"].as_f64(),
                    rec::GAIN_EVENT => adapter_gain.push((n, fields["db"].as_f64())),
                    k => panic!("event {k}"),
                }
            }
            assert_eq!(shift, Some(1.25e6));
            assert_eq!(blocks.len(), 2);
            assert_eq!((blocks[0].rx, blocks[1].rx), (0, 1));
            assert_eq!(blocks[0].first_byte, blocks[1].first_byte);
            assert_eq!(blocks[0].data.len(), 2 * 8192);
            if let Some(n) = next {
                assert_eq!(blocks[0].first_byte, n);
            }
            next = Some(blocks[0].first_byte + blocks[0].data.len() as u64);
            assert!(gains.iter().all(Option::is_some), "a block before its gain");
        }
        // The adapter's gain, stated with the first bank at each.
        let half = msgs.len() / 2;
        assert_eq!(adapter_gain, [(0, Some(30.4)), (half, None), (half + 1, Some(26.6))]);
        // Antenna A (amplitude 600 of 2048, so 150 units): about 32 steps of 127.
        let RecMsg::Blocks(_, blocks) = &msgs[100] else { panic!() };
        let mut back = Vec::new();
        rec::decode(&blocks[0].data, gains[0].unwrap() as f32, &mut back);
        let rms = (back.iter().map(|z| z.norm_sqr()).sum::<f32>() / back.len() as f32).sqrt();
        let rms8 = rms * gains[0].unwrap() as f32 / 4.0;
        assert!((20.0..50.0).contains(&rms8), "rms in 8-bit steps {rms8}");
    }

    #[test]
    fn two_antennas_lock_and_combining_raises_cn() {
        let (a, lines_a) = run_chain(WifiDiversity::PathA, 6.0, 0.4);
        let (comb, lines_c) = run_chain(WifiDiversity::Combine, 6.0, 0.4);
        eprintln!(
            "antenna A: lock {:?} C/N {:.1} dB lines {lines_a}; combined: lock {:?} C/N {:.1} dB lines {lines_c}",
            a.lock, a.cn_db, comb.lock, comb.cn_db
        );
        assert_eq!(comb.lock, openvrx_dsp::LockState::Locked);
        assert_eq!(a.lock, openvrx_dsp::LockState::Locked);
        assert!(lines_c > 4000, "{lines_c} lines");
        // B is 4 dB weaker: maximal ratio adds about 1.5 dB over A alone.
        assert!(comb.cn_db > a.cn_db + 1.0, "combined {} vs A {}", comb.cn_db, a.cn_db);
        // The residual shift was taken out before the DSP's AFC.
        assert!(comb.nco_shift_hz.abs() < 600e3, "AFC shift {}", comb.nco_shift_hz);
    }

    /// The loop, the meter and the commands together, on a running bridge
    /// (OPENVRX_GAIN_BRIDGE: a stand-in program with the bridge's options,
    /// frames and commands). The gain settles with the level in the band, a
    /// manual gain stops the loop, and ticking AGC again resumes it.
    /// `cargo test -p openvrx gain_on_a_bridge -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn gain_on_a_bridge() {
        let mut s = WifiSettings {
            rate_msps: 20,
            bridge: Some(std::env::var_os("OPENVRX_GAIN_BRIDGE").expect("OPENVRX_GAIN_BRIDGE").into()),
            ..WifiSettings::default()
        };
        let r = ReceiverSettings::default();
        let (mut w, dsp) = open(&s, &r, RxDspConfig::default(), Arc::default(), Arc::default()).unwrap();
        // Ticks for `secs`; the gains the banks came with, repeats left out.
        let run = |w: &mut WifiRadio, secs: f64| {
            let (t0, mut seen) = (std::time::Instant::now(), Vec::new());
            while t0.elapsed().as_secs_f64() < secs {
                w.gain_tick().unwrap();
                let g = *w.live.gain_db.lock().unwrap();
                if g >= 0.0 && seen.last() != Some(&g) {
                    seen.push(g);
                }
                std::thread::sleep(Duration::from_millis(20));
            }
            seen
        };
        let level = |w: &WifiRadio| {
            std::thread::sleep(Duration::from_millis(100));
            w.live.level.lock().unwrap().take().expect("a field at one gain")
        };
        let auto = run(&mut w, 5.0);
        let l = level(&w);
        eprintln!("auto: gains {auto:.1?} dB, ends at {l:.4?}");
        assert!(!auto.is_empty() && auto.len() <= 6, "{auto:?}");
        assert!(w.agc.is_at(l.gain_db));
        let mut held = w.agc.clone();
        assert!(!held.look(l.t, l.rms, l.rail), "not settled");

        s.gain_db = Some(20.0);
        w.apply(&s).unwrap();
        let manual = run(&mut w, 1.5);
        eprintln!("manual 20 dB: gains {manual:.1?} dB");
        assert!((manual.last().unwrap() - 20.0).abs() < 0.5 && manual.len() <= 2, "{manual:?}");

        s.gain_db = None;
        w.apply(&s).unwrap();
        let again = run(&mut w, 3.0);
        let l = level(&w);
        eprintln!("auto again: gains {again:.1?} dB, ends at {l:.4?}");
        assert!(w.agc.is_at(l.gain_db) && again.len() <= 6, "{again:?}");
        assert!(!w.agc.clone().look(l.t, l.rms, l.rail), "not settled");
        dsp.stop.store(true, Ordering::Relaxed);
    }

    #[test]
    fn dc_and_shift() {
        // A tone at +2 MHz on a DC offset: DC goes, the tone lands at 0 Hz.
        let fs = 20e6;
        let n = 8192;
        let tone: Vec<Complex32> = (0..n)
            .map(|k| {
                let ph = std::f64::consts::TAU * 2e6 * k as f64 / fs;
                Complex32::new(100.0 * ph.cos() as f32 + 30.0, 100.0 * ph.sin() as f32 - 20.0)
            })
            .collect();
        let mut x = tone.clone();
        let mut dc = Dc::default();
        let level = BankLevel::of(&x);
        let left = dc.run(&mut x, fs, &level);
        assert!((left - 40.0).abs() < 0.05, "{left} dB left of a tone of 100");
        let mut sh = Shift::default();
        sh.run(&mut x, 2e6, fs);
        // After the shift the tone is a constant phasor of magnitude 100.
        let mean = x.iter().fold(Complex32::new(0.0, 0.0), |a, &z| a + z) / n as f32;
        assert!((mean.norm() - 100.0).abs() < 1.0, "{mean}");
        let spread = x.iter().map(|z| (z - mean).norm()).fold(0.0f32, f32::max);
        assert!(spread < 2.0, "{spread}");
    }
}
