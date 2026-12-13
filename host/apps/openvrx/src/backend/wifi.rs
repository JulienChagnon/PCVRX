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
    /// Gain the adapter reported for the last bank (< 0: AGC).
    pub gain_db: Mutex<f32>,
    /// Raw sample levels for the gain loop, since it last looked.
    level: Mutex<LevelMeter>,
}

/// Raw level of the banks captured at one gain (10-bit units, full scale
/// +-512 per component).
#[derive(Clone, Debug, Default)]
struct LevelMeter {
    gain_db: f32,
    /// Samples per antenna.
    samples: u64,
    /// Samples with I or Q at the ADC's rails (either antenna).
    rail: u64,
    /// Sum of |x|^2 per antenna.
    power: [f64; 2],
}

/// |I| or |Q| at or past this is at the ADC's rail (12-bit +-2048 is
/// +-512 in these units).
const RAIL: f32 = 496.0;

impl LevelMeter {
    fn add(&mut self, gain_db: f32, a: &[Complex32], b: &[Complex32]) {
        if gain_db != self.gain_db {
            *self = LevelMeter { gain_db, ..LevelMeter::default() };
        }
        self.samples += a.len() as u64;
        for (k, x) in [a, b].into_iter().enumerate() {
            let mut p = 0.0f64;
            let mut rail = 0u64;
            for z in x {
                p += z.norm_sqr() as f64;
                rail += u64::from(z.re.abs() >= RAIL || z.im.abs() >= RAIL);
            }
            self.power[k] += p;
            self.rail += rail;
        }
    }
}

/// The gain loop the adapter needs: the chip's own AGC is Wi-Fi's (it acts
/// on packets) and leaves an analog FPV signal at its starting gain, so a
/// VTX within a metre or two drives the ADC into its rails (FM clicks:
/// speckles all over the picture) and a far one sits a few ADC steps
/// above zero. This keeps the stronger antenna's RMS in a band below full
/// scale with fixed gains, which the 8812BU applies without restarting
/// the stream; clipping takes the gain down at once.
///
/// A real FPV signal has a large crest factor (fades, multipath, Wi-Fi
/// bursts in the 20/40 MHz capture), so the RMS that is "weak" and the gain
/// at which the odd peak reaches the rails can be only a few dB apart. A
/// plain band loop then cycles between them several times a second, and
/// every change is a level step in the picture. So clipping also sets a
/// ceiling just under the gain that clipped; the loop does not climb past
/// it, and the ceiling relaxes slowly (the quad may have moved away).
#[derive(Clone, Debug)]
pub struct GainLoop {
    /// Gain asked for last.
    pub gain_db: f32,
    pub max_db: f32,
    /// Highest gain allowed to climb to (lowered by clipping).
    ceiling_db: f32,
    /// Signal time seen by the loop (s), from the meters' sample counts.
    t: f64,
    /// When the gain last went up (s, on `t`).
    last_up: f64,
}

/// Gain the bridge starts at under the gain loop.
pub const AGC_START_DB: f32 = 30.0;

impl GainLoop {
    /// Complex RMS kept between these (10-bit units): an FM carrier's I and
    /// Q peak at its RMS, so HI leaves room for noise and fades upward.
    const LO: f64 = 80.0;
    const HI: f64 = 300.0;
    const TARGET: f64 = 160.0;
    /// Data needed at one gain before deciding (s).
    const WINDOW_S: f64 = 0.04;
    /// Share of samples at the rails that takes the gain down: a few
    /// isolated peaks cost a click or two, not worth a level step.
    const RAIL_SOME: f64 = 1e-3;
    const RAIL_MANY: f64 = 0.01;
    /// The ceiling sits this far under a gain that clipped, and relaxes
    /// upward at this rate.
    const CEILING_MARGIN_DB: f32 = 2.0;
    const CEILING_RELAX_DB_PER_S: f64 = 0.5;
    /// Upward steps: at most this big, at most this often.
    const UP_MAX_DB: f64 = 3.0;
    const UP_EVERY_S: f64 = 0.25;

    pub fn new(gain_db: f32, max_db: f32) -> GainLoop {
        GainLoop { gain_db, max_db, ceiling_db: max_db, t: 0.0, last_up: f64::NEG_INFINITY }
    }

    /// The next gain for what `m` saw, or None to keep it. `m` must hold
    /// banks captured at the gain last asked for.
    fn step(&mut self, m: &LevelMeter, fs: f64, paths: usize) -> Option<f32> {
        // Banks still at an older gain, or a change under way (< 0).
        if (m.gain_db - self.gain_db).abs() > 0.6 || (m.samples as f64) < Self::WINDOW_S * fs {
            return None;
        }
        let dt = m.samples as f64 / fs;
        self.t += dt;
        self.ceiling_db = (self.ceiling_db as f64 + Self::CEILING_RELAX_DB_PER_S * dt).min(self.max_db as f64) as f32;
        let rail = m.rail as f64 / (m.samples as f64 * paths.max(1) as f64);
        let rms = (0..paths.clamp(1, 2))
            .map(|k| (m.power[k] / m.samples as f64).sqrt())
            .fold(0.0, f64::max)
            .max(1e-3);
        let clipped = rail > Self::RAIL_SOME;
        if clipped {
            self.ceiling_db = (self.gain_db - Self::CEILING_MARGIN_DB).max(0.0);
        }
        let delta = if rail > Self::RAIL_MANY {
            -10.0
        } else if clipped {
            -3.0
        } else if rms > Self::HI {
            -(20.0 * (rms / Self::TARGET).log10()).max(1.0)
        } else if rms < Self::LO {
            if self.t - self.last_up < Self::UP_EVERY_S {
                return None;
            }
            let room = (self.ceiling_db - self.gain_db) as f64;
            (20.0 * (Self::TARGET / rms).log10()).min(Self::UP_MAX_DB).min(room)
        } else {
            return None;
        };
        let next = (self.gain_db as f64 + delta).clamp(0.0, self.max_db as f64) as f32;
        if (next - self.gain_db).abs() < 0.9 {
            return None;
        }
        if next > self.gain_db {
            self.last_up = self.t;
        }
        self.gain_db = next;
        Some(next)
    }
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
                // The loop goes on from the gain in use.
                None => self.agc.gain_db = self.bridge.config().gain_db.unwrap_or(AGC_START_DB),
            }
        }
        self.settings = s.clone();
        Ok(())
    }

    /// One look of the gain loop (called often; it waits for enough data
    /// at the current gain itself).
    pub fn gain_tick(&mut self) -> Result<(), String> {
        if self.settings.gain_db.is_some() {
            return Ok(());
        }
        let Some(st) = self.bridge.status() else { return Ok(()) };
        if st.fs <= 0.0 {
            return Ok(());
        }
        self.agc.max_db = if st.gain_max > 0.0 { st.gain_max as f32 } else { self.agc.max_db };
        // Each look takes a fresh window, so new clipping is not diluted
        // by a long quiet stretch before it.
        let m = {
            let mut lv = self.live.level.lock().unwrap_or_else(|e| e.into_inner());
            if (lv.samples as f64) < GainLoop::WINDOW_S * st.fs {
                return Ok(());
            }
            let m = lv.clone();
            *lv = LevelMeter { gain_db: lv.gain_db, ..LevelMeter::default() };
            m
        };
        if let Some(g) = self.agc.step(&m, st.fs, st.paths.clamp(1, 2) as usize) {
            self.bridge.set_gain(Some(g))?;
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
            "samples": "after DC removal, before combining; 8-bit, scaled per antenna (wifi_scale events)",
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
        // Never the chip's AGC (Wi-Fi's; see GainLoop): a fixed gain the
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
            agc: GainLoop::new(s.gain_db.unwrap_or(AGC_START_DB), 49.0),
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
    fn run(&mut self, x: &mut [Complex32], fs: f64) {
        if x.is_empty() {
            return;
        }
        let mean = x.iter().fold(Complex32::new(0.0, 0.0), |a, &z| a + z) / x.len() as f32;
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
    }
}


fn power_db(x: &[Complex32]) -> f32 {
    if x.is_empty() {
        return f32::NAN;
    }
    let p = x.iter().map(|z| z.norm_sqr() as f64).sum::<f64>() / x.len() as f64;
    (10.0 * p.max(1e-12).log10()) as f32
}

/// One stream run's state (a restart of the adapter's stream, a new rate,
/// or a change of antennas starts over).
struct Run {
    gen: u32,
    fs: f64,
    mode: WifiDiversity,
    next_seq: u64,
    comb: TwoPath,
    dc: [Dc; 2],
    shift: Shift,
}

impl Run {
    fn new(bank: &WsdrBank, mode: WifiDiversity) -> Run {
        Run {
            gen: bank.gen,
            fs: bank.fs,
            mode,
            next_seq: bank.seq,
            comb: TwoPath::new(bank.fs, TwoPathConfig::default()),
            dc: [Dc::default(), Dc::default()],
            shift: Shift::default(),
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
            // A new recording: each antenna's first block states its gain,
            // and the first bank the shift.
            self.on = true;
            self.qz.iter_mut().for_each(rec::Quantizer::reset);
            self.shift_hz = None;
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
            // Its events went with it: state the gains and shift again.
            self.qz.iter_mut().for_each(rec::Quantizer::reset);
            self.shift_hz = None;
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
}

impl BankMeta {
    fn of(b: &WsdrBank) -> BankMeta {
        BankMeta { seq: b.seq, host_ns: b.host_ns, shift_hz: b.shift_hz, centre_hz: b.centre_hz }
    }
}

/// What the front end hands the recording thread, in stream order.
enum RecIn {
    /// `skip` banks of `n` samples left out first (stream gaps, restarts,
    /// or banks this queue had no room for), then this bank's antennas.
    Bank { meta: BankMeta, skip: u64, a: Vec<Complex32>, b: Vec<Complex32> },
    /// The recording ended (the next bank starts a new one).
    Off,
}

/// Banks in flight to the recording thread (about 0.1 s at 40 MS/s). Full:
/// the bank is left out of the recording (a gap in the file), the live
/// picture never waits for the recording.
const REC_QUEUE: usize = 64;

/// The recording's packing (8 bits per I and Q, both antennas: 80 M values
/// a second at 40 MS/s) on its own thread: on the front end's thread it
/// pushed that thread past real time and the reader dropped banks (red
/// bands on screen while recording).
fn rec_loop(rx: crossbeam_channel::Receiver<RecIn>, tap: Arc<RecTap>) {
    let mut rec = Recorder::default();
    while let Ok(m) = rx.recv() {
        match m {
            RecIn::Bank { meta, skip, a, b } => {
                if skip > 0 {
                    rec.skip(skip, a.len() as u64);
                }
                rec.bank(&tap, &meta, &a, &b);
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

    fn bank(&mut self, tap: &RecTap, bank: &WsdrBank, a: &[Complex32], b: &[Complex32]) {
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
        let m = RecIn::Bank { meta: BankMeta::of(bank), skip: self.skip, a: a.to_vec(), b: b.to_vec() };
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

/// What the front-end thread hands the DSP thread, in stream order.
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

/// The DSP half (the heavier one) on this thread; the front end (unpack,
/// DC, combine, shift) on its own, so 40 MS/s fits in real time: measured
/// 0.80 s of DSP per second of signal at 40 MS/s, against 1.11 s for both
/// halves on one thread.
fn dsp_loop(c: WifiDspCtx, base: RxDspConfig) {
    let (tx, rx) = crossbeam_channel::bounded::<Front>(FRONT_QUEUE);
    let front = {
        let (banks, live, stop, tap) = (c.banks.clone(), Arc::clone(&c.live), Arc::clone(&c.stop), Arc::clone(&c.tap));
        std::thread::Builder::new()
            .name("openvrx-wifi-front".into())
            .spawn(move || front_loop(banks, live, stop, tap, tx))
    };
    let front = match front {
        Ok(t) => t,
        Err(e) => {
            log::error!("Wi-Fi front-end thread: {e}");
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
    // A front end blocked on the queue sees it closed and ends.
    drop(rx);
    let _ = front.join();
    if let Some(d) = dsp.as_ref() {
        *c.shared.stats.lock().unwrap_or_else(|e| e.into_inner()) = Some(d.stats());
    }
}

/// Banks -> one complex stream per bank (see `dsp_loop`).
fn front_loop(
    banks: crossbeam_channel::Receiver<WsdrBank>,
    live: Arc<WifiLive>,
    stop: Arc<AtomicBool>,
    tap: Arc<RecTap>,
    tx: crossbeam_channel::Sender<Front>,
) {
    let mut run: Option<Run> = None;
    let (mut a, mut b) = (Vec::new(), Vec::new());
    let mut last_stats = 0u64;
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
        unpack_bank(&bank.data, bank.flags, &mut a, &mut b);
        live.level.lock().unwrap_or_else(|e| e.into_inner()).add(bank.gain_db, &a, &b);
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
            if tx.send(Front::Start { fs: bank.fs, rebuild }).is_err() {
                return;
            }
        }
        let Some(r) = run.as_mut() else { continue };

        // Banks the bridge or the reader dropped: a gap on both antennas.
        if bank.seq > r.next_seq {
            let lost = bank.seq - r.next_seq;
            r.comb.gap();
            rec.skip(lost);
            if tx.send(Front::Gap(lost * n)).is_err() {
                return;
            }
        }
        r.next_seq = bank.seq + 1;

        r.dc[0].run(&mut a, r.fs);
        if !b.is_empty() {
            r.dc[1].run(&mut b, r.fs);
        }
        rec.bank(&tap, &bank, &a, &b);
        *live.path_db.lock().unwrap_or_else(|e| e.into_inner()) = [power_db(&a), power_db(&b)];
        *live.gain_db.lock().unwrap_or_else(|e| e.into_inner()) = bank.gain_db;

        let mut iq = match mode {
            WifiDiversity::Combine => {
                let mut out = Vec::with_capacity(a.len());
                r.comb.set_channel_hz(bank.shift_hz);
                r.comb.process(&a, &b, &mut out);
                out
            }
            WifiDiversity::PathA => std::mem::take(&mut a),
            WifiDiversity::PathB => std::mem::take(&mut b),
        };
        r.shift.run(&mut iq, bank.shift_hz, r.fs);
        let now = now_ns();
        if now - last_stats >= STATUS_NS {
            *live.paths.lock().unwrap_or_else(|e| e.into_inner()) =
                (mode == WifiDiversity::Combine).then(|| r.comb.stats());
            last_stats = now;
        }
        if tx.send(Front::Samples { iq, host_ns: bank.host_ns }).is_err() {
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
                gain_db: -1.0,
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
        let (mut a, mut b) = (Vec::new(), Vec::new());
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
            unpack_bank(&data, flags, &mut a, &mut b);
            lap(0, &mut t);
            lv.add(30.0, &a, &b);
            lap(1, &mut t);
            dc[0].run(&mut a, fs);
            dc[1].run(&mut b, fs);
            lap(2, &mut t);
            let _copy = (a.to_vec(), b.to_vec());
            lap(3, &mut t);
            comb.process(&a, &b, &mut out);
            lap(4, &mut t);
            shift.run(&mut out, 0.25 * fs, fs);
            lap(5, &mut t);
        }
        let secs = (banks * n) as f64 / fs;
        let names = ["unpack", "level meter", "DC", "rec copy", "combine", "shift"];
        for (k, name) in names.iter().enumerate() {
            eprintln!("{name:12} {:.3} s/s", t[k] / secs);
        }
        eprintln!("{:12} {:.3} s/s", "total", t.iter().sum::<f64>() / secs);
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
        for m in &msgs {
            let RecMsg::Blocks(events, blocks) = m else { panic!("not a block pair") };
            for e in events {
                let EventKind::Other { kind, fields } = &e.kind else { panic!() };
                match kind.as_str() {
                    rec::SCALE_EVENT => gains[e.rx.unwrap() as usize] = fields["gain"].as_f64(),
                    rec::SHIFT_EVENT => shift = fields["hz"].as_f64(),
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

    /// A meter's worth of an FM carrier of amplitude `amp` (10-bit units)
    /// on both antennas, captured at `gain`.
    fn meter_at(gain: f32, amp: f32, n: usize) -> LevelMeter {
        let x: Vec<Complex32> = (0..n)
            .map(|k| {
                let z = Complex32::from_polar(amp, k as f32 * 0.9);
                // The ADC's rails.
                Complex32::new(z.re.clamp(-512.0, 511.0), z.im.clamp(-512.0, 511.0))
            })
            .collect();
        let mut m = LevelMeter::default();
        m.add(gain, &x, &x);
        m
    }

    #[test]
    fn gain_loop_backs_off_clipping_and_lifts_weak_signals() {
        let fs = 20e6;
        let n = (0.05 * fs) as usize;
        // Overload (as at 30 cm): a big step down at once.
        let mut g = GainLoop::new(30.0, 49.0);
        assert_eq!(g.step(&meter_at(30.0, 700.0, n), fs, 2), Some(20.0));
        // Banks still at the old gain change nothing.
        assert_eq!(g.step(&meter_at(30.0, 700.0, n), fs, 2), None);
        // Too little data at the new gain: wait.
        assert_eq!(g.step(&meter_at(20.0, 700.0, 1000), fs, 2), None);
        // In the band: keep.
        assert_eq!(g.step(&meter_at(20.0, 200.0, n), fs, 2), None);
        // Loud but not clipping: down to the target.
        let down = g.step(&meter_at(20.0, 400.0, n), fs, 2).unwrap();
        assert!((down - 12.0).abs() < 0.1, "{down}");
        // Weak (far away): up, at most 3 dB a step, never past the maximum.
        let mut far = GainLoop::new(47.0, 49.0);
        assert_eq!(far.step(&meter_at(47.0, 3.0, n), fs, 2), Some(49.0));
        assert_eq!(far.step(&meter_at(49.0, 3.0, n), fs, 2), None);
        let mut weak = GainLoop::new(30.0, 49.0);
        assert_eq!(weak.step(&meter_at(30.0, 20.0, n), fs, 2), Some(33.0));
        // Not again before UP_EVERY_S of signal.
        assert_eq!(weak.step(&meter_at(33.0, 28.0, n), fs, 2), None);
    }

    /// The walk of 2026-12-02 evening: weak by RMS at 40 dB, the odd peak at
    /// the rails from 43 dB. The loop used to cycle 37..49 dB several times
    /// a second; it must settle under the clipping gain and stay there.
    #[test]
    fn gain_loop_settles_when_peaks_clip_below_the_rms_target() {
        let fs = 20e6;
        let n = (0.05 * fs) as u64;
        let meter = |g: f32| {
            let rms = 70.0 * 10f64.powf((g as f64 - 40.0) / 20.0);
            let rail_share = if g > 43.0 { 0.004 } else { 0.0 };
            LevelMeter {
                gain_db: g,
                samples: n,
                rail: (rail_share * 2.0 * n as f64) as u64,
                power: [rms * rms * n as f64; 2],
            }
        };
        let mut g = GainLoop::new(30.0, 49.4);
        let mut changes = Vec::new();
        for k in 0..400 {
            // 20 s at one look per 50 ms.
            let at = g.gain_db;
            if let Some(next) = g.step(&meter(at), fs, 2) {
                changes.push((k, next));
            }
        }
        let late: Vec<_> = changes.iter().filter(|(k, _)| *k >= 40).collect();
        // The ceiling relaxes 0.5 dB/s, so a retry about every 10 s at most.
        assert!(late.len() <= 6, "still hunting: {changes:?}");
        assert!(g.gain_db <= 43.0, "ended at {} dB", g.gain_db);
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
        dc.run(&mut x, fs);
        let mut sh = Shift::default();
        sh.run(&mut x, 2e6, fs);
        // After the shift the tone is a constant phasor of magnitude 100.
        let mean = x.iter().fold(Complex32::new(0.0, 0.0), |a, &z| a + z) / n as f32;
        assert!((mean.norm() - 100.0).abs() < 1.0, "{mean}");
        let spread = x.iter().map(|z| (z - mean).norm()).fold(0.0f32, f32::max);
        assert!(spread < 2.0, "{spread}");
    }
}
