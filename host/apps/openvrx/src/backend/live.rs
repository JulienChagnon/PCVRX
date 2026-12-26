// SPDX-License-Identifier: GPL-3.0-or-later
//! Live backend: FX2/C5 receivers through `openvrx-hw`, per-receiver DSP
//! (`openvrx-dsp`), per-view video pipelines (`openvrx-video`) and raw
//! recording (`openvrx-format`).
//!
//! ```text
//! [USB thread per FX2, openvrx-hw] -> RawBlock channel
//! [DSP thread per receiver]  RxDsp::push_bytes -> LineRecord -> views
//!                            \-> RawBlock copy -> recorder (when on)
//! [video thread per view]    VideoPipeline::push_line -> FrameProducer
//!                            (plugin preset: whole fields through LiveFilter)
//! [filter worker per plugin] openvrx-filter: the plugin's calls
//! [recorder thread]          RecordingWriter::write_block
//! [backend thread]           commands, C5 events, gain loop, status
//! ```
//!
//! Hardware is opened on the first command that needs it (opening a
//! receiver view, calibrating or recording), so the app starts instantly
//! and a missing board is reported instead of blocking.

use super::BackendContext;
use super::video_rec::{video_path, VideoRecorder, VideoTap};
use crate::commands::{AppCommand, BackendEvent, MessageLevel, RecordingStatus, VideoRecordingStatus};
use crate::disk;
use super::wifi::{self, WifiRadio};
use crate::settings::{
    ControlMode, DiversityMode, GainMode, ReceiverSettings, SignalSource, SourceSettings, VideoSettings, ViewSource,
    DEFAULT_GAIN,
};
use crate::source::{
    ExchangeSource, FrameExchange, FrameProducer, LockState, RowUpdate, RxStatus, SourceStatus,
    StatusCell,
};
use openvrx_core::clock::now_ns;
use openvrx_core::{LanePreset, LineRecord, RawBlock, RxId, VideoStandard};
use openvrx_dsp::{RxDsp, RxDspConfig, RxEvent, RxStats};
use openvrx_filter::{FilterReport, Finished, LiveFilter, Phase as PluginPhase, PluginInfo};
use openvrx_format::{Event, EventKind, ReceiverInfo, RecordingSource, RecordingWriter, Sidecar, WriterOptions};
use openvrx_hw::c5::{find_c5_ports, C5Client, C5Event, C5Settings, ClientConfig, PortConnector, PortSelector};
use openvrx_hw::control::{GainConfig, GainLoop, GainTable};
use openvrx_hw::fx2::{self, list_fx2, Fx2Found, Fx2Kind, Fx2Selector, StreamStats};
use openvrx_hw::receiver::{auto_pair, LivePairIo, Receiver, ReceiverConfig, ReceiverEvent};
use openvrx_video::{
    CombineMode, DeinterlaceMethod, NtscSeparation, PalSeparation, TemporalMode, VideoConfig, VideoPipeline,
};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering};
use crossbeam_channel::{RecvTimeoutError, TrySendError};
use std::sync::mpsc::{self, Receiver as MpscReceiver, Sender, SyncSender};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

/// Lines buffered between the DSP and a view's video thread.
const LINE_QUEUE: usize = 2048;
/// Queued lines beyond which the video thread drops its backlog and
/// restarts at the next field (about 65 ms behind, see `video_loop`).
const LINE_BACKLOG: usize = LINE_QUEUE / 2;
/// Queued lines at which a view sheds its costly stages (`Shed`), well
/// before the backlog that drops lines.
const SHED_BACKLOG: usize = LINE_BACKLOG / 4;
/// How long a shed view runs light before trying its full configuration
/// again; doubled (up to the cap) each time that try overloads at once.
const SHED_RETRY_NS: u64 = 20_000_000_000;
const SHED_RETRY_MAX_NS: u64 = 320_000_000_000;
/// Raw blocks buffered toward the recorder.
const REC_QUEUE: usize = 1024;
/// Minimum agreement for pairing a C5 with an FX2 by self-test pattern.
const PAIR_MIN_MATCH: f32 = 0.9;
/// Status refresh period.
pub(super) const STATUS_NS: u64 = 100_000_000;

// ---------------------------------------------------------------------
// Pure helpers
// ---------------------------------------------------------------------

/// True when the C5 steers its own gain for this receiver: gain Auto on a
/// layout that carries the top ADC bits (the C5 reads its level back from
/// the lane pads). Folded layouts and angle8 keep the host gain loop.
pub fn gain_on_c5(r: &ReceiverSettings) -> bool {
    r.gain == GainMode::Auto
        && matches!(
            r.lanes,
            LanePreset::I8Q8 | LanePreset::I7Q7 | LanePreset::I6Q6 | LanePreset::I5Q5 | LanePreset::I4Q4Top
        )
}

/// C5 settings for a receiver at a gain index.
pub fn c5_settings(r: &ReceiverSettings, gain: u32) -> C5Settings {
    C5Settings {
        board: r.board,
        lanes: r.lanes,
        divider: r.divider as u32,
        mhz: r.freq_mhz,
        gain,
        agc: Some(gain_on_c5(r)),
        ..C5Settings::default()
    }
}

/// Initial gain index of a receiver.
pub fn initial_gain(r: &ReceiverSettings) -> u32 {
    match r.gain {
        GainMode::Auto => DEFAULT_GAIN as u32,
        GainMode::Manual { index } => index as u32,
    }
}

/// DSP configuration for a receiver.
pub fn dsp_config(r: &ReceiverSettings, standard: Option<VideoStandard>) -> RxDspConfig {
    RxDspConfig {
        sample_format: openvrx_core::SampleFormat::from_preset(r.lanes, r.divider as u32),
        standard,
        ..RxDspConfig::default()
    }
}

/// Video pipeline configuration for the app's video settings (no plugin;
/// the app itself goes through `video_config_with`).
#[cfg(test)]
pub fn video_config(v: &VideoSettings, standard: VideoStandard) -> VideoConfig {
    video_config_with(v, standard, None)
}

/// [`video_config`] with the running filter plugin's wishes: under the
/// plugin preset its info names the pipeline, and its geometry overrides
/// the steady OSD setting.
pub fn video_config_with(v: &VideoSettings, standard: VideoStandard, plugin: Option<&PluginInfo>) -> VideoConfig {
    let preset = v.preset;
    let plugin = plugin.filter(|_| preset.uses_plugin());
    let name = plugin.map_or(preset.pipeline_name(), |i| i.pipeline.as_str());
    let mut cfg = VideoConfig::preset(name, standard).unwrap_or_else(|| VideoConfig::raw(standard));
    cfg.combiner.mode = match v.diversity {
        DiversityMode::Select => CombineMode::Select,
        DiversityMode::Blend => CombineMode::Blend,
        DiversityMode::SampleRepair => CombineMode::Repair,
    };
    if plugin.map_or(v.steady_osd, |i| i.geometry.steady(v.steady_osd)) {
        cfg.deinterlace = DeinterlaceMethod::LineDouble;
    }
    cfg.repair.dense = v.dense_patches;
    cfg.streaming = true;
    // The display reads current_frame(); finished-frame copies are not needed.
    cfg.emit_frames = false;
    cfg
}

/// Recording base path in `folder` for a `created_utc` string
/// (`2026-10-29T21:14:03Z` gives `openvrx-20261029-211403`).
pub fn recording_base(folder: &Path, created_utc: &str) -> PathBuf {
    let digits: String = created_utc.chars().filter(|c| c.is_ascii_digit()).collect();
    let name = if digits.len() >= 14 {
        format!("openvrx-{}-{}", &digits[..8], &digits[8..14])
    } else {
        format!("openvrx-{digits}")
    };
    folder.join(name)
}

/// Stable selector for a found FX2.
pub fn fx2_selector(f: &Fx2Found) -> Fx2Selector {
    match &f.serial {
        Some(s) if !s.is_empty() => Fx2Selector::Serial(s.clone()),
        _ => Fx2Selector::Location {
            bus_id: f.location.bus_id.clone(),
            port_chain: f.location.port_chain.clone(),
        },
    }
}

/// OSD lock state from the DSP's.
pub fn lock_state(l: openvrx_dsp::LockState) -> LockState {
    match l {
        openvrx_dsp::LockState::Searching => LockState::Searching,
        openvrx_dsp::LockState::Locked => LockState::Locked,
        openvrx_dsp::LockState::Coasting => LockState::Flywheel,
    }
}

/// OSD receiver line from DSP and stream statistics.
pub fn rx_status(
    rx: RxId,
    r: &ReceiverSettings,
    gain: u32,
    stats: Option<&RxStats>,
    stream: Option<&StreamStats>,
) -> RxStatus {
    RxStatus {
        rx,
        cn_db: stats.map_or(f32::NAN, |s| s.cn_db),
        power_db: stats.map_or(f32::NAN, |s| s.power_db),
        gain: gain.min(255) as u8,
        gain_on_c5: r.control == ControlMode::Fx2Only || gain_on_c5(r),
        gain_text: String::new(),
        note: String::new(),
        sync_locked: stats.is_some_and(|s| s.lock == openvrx_dsp::LockState::Locked),
        // 0 = unknown: in FX2-only mode the C5 keeps its saved channel.
        freq_mhz: match r.control {
            ControlMode::C5Console => r.freq_mhz,
            ControlMode::Fx2Only => r.fx2_only_mhz.unwrap_or(0),
        },
        sample_rate_hz: stats.map_or(crate::settings::divider_hz(r.divider), |s| s.sample_rate_hz),
        usb_bytes_per_s: stream.map_or(0.0, |s| s.rate_bps),
        dropped_samples: stats.map_or(0, |s| s.lost_samples),
        dropped_transfers: stream.map_or(0, |s| s.dropped_blocks + s.transfer_errors),
        share: 0.0,
    }
}

/// Share of clipped samples above which the OSD warns of overload. The
/// C5 clips I and Q separately, so a heavily clipped FM signal keeps only
/// a few phase steps: the picture gets rainbow stripes in its colour band.
const OVERLOAD_CLIP_PCT: f32 = 30.0;
/// I/Q RMS (in steps of the lowest carried bit) under which the OSD warns
/// that the signal is too small for the lanes: a picture of lines.
const WEAK_RMS_STEPS: f32 = 1.0;

/// OSD warning when the C5's gain does not fit the signal, else None.
/// `i_rms`/`q_rms` in 10-bit ADC units as in `RxStats`.
pub fn level_warning(rx: RxId, r: &ReceiverSettings, clip_pct: f32, i_rms: f32, q_rms: f32) -> Option<String> {
    if clip_pct >= OVERLOAD_CLIP_PCT {
        return Some(format!("rx{rx} overload: {clip_pct:.0}% of samples clipped, lower the C5 gain"));
    }
    let fmt = openvrx_core::SampleFormat::from_preset(r.lanes, r.divider as u32);
    if let openvrx_core::lanes::LaneEncoding::Iq { i, q } = &fmt.lanes.encoding {
        let step = (1u32 << i.adc_lsb().min(q.adc_lsb())) as f32;
        let rms = i_rms.hypot(q_rms) / std::f32::consts::SQRT_2 / step;
        if rms < WEAK_RMS_STEPS {
            return Some(format!("rx{rx} signal under one ADC step ({rms:.1}), raise the C5 gain"));
        }
    }
    None
}

// ---------------------------------------------------------------------
// DSP threads
// ---------------------------------------------------------------------

pub(super) enum DspCmd {
    Config(Box<RxDspConfig>),
    Event(RxEvent),
}

/// Where a receiver's lines go: (view, sender, receivers of the view).
pub(super) type Routes =Mutex<Vec<(usize, crossbeam_channel::Sender<LineRecord>, Vec<RxId>)>>;

/// What the recorder thread writes, in arrival order.
pub(super) enum RecMsg {
    Block(RawBlock),
    /// Blocks of several receivers that must be written or dropped
    /// together (the Wi-Fi adapter's two antennas), with the events that
    /// go before them.
    Blocks(Vec<Event>, Vec<RawBlock>),
    /// FX2 FIFO full since its last status block: samples dropped at
    /// the pins, which leave no position jump in the stream. `byte` is a
    /// stream position.
    FifoFull { rx: RxId, polls: u64, byte: u64, host_ns: u64 },
    /// An app event (picture mode change, once-a-second stats). One with a
    /// receiver and no byte gets that receiver's file size when it is
    /// written: where in the file it happened, give or take the queue.
    Event(Event),
    /// A key of the sidecar's `context`, set before it is rewritten at close.
    Context(String, serde_json::Value),
}

/// Recorder input shared by all DSP threads (blocks) and the backend
/// thread (FIFO-full reports).
#[derive(Default)]
pub(super) struct RecTap {
    pub(super) tx: Mutex<Option<SyncSender<RecMsg>>>,
    pub(super) dropped: AtomicU64,
}

#[derive(Default)]
pub(super) struct DspShared {
    pub(super) stats: Mutex<Option<RxStats>>,
    pub(super) lines_dropped: AtomicU64,
}

pub(super) struct DspThread {
    pub(super) cmd: Sender<DspCmd>,
    pub(super) shared: Arc<DspShared>,
    pub(super) stop: Arc<AtomicBool>,
    pub(super) thread: Option<JoinHandle<()>>,
}

impl Drop for DspThread {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

struct DspCtx {
    rx: RxId,
    word_bytes: u64,
    blocks: crossbeam_channel::Receiver<RawBlock>,
    cmds: MpscReceiver<DspCmd>,
    routes: Arc<Routes>,
    tap: Arc<RecTap>,
    shared: Arc<DspShared>,
    stop: Arc<AtomicBool>,
}

fn spawn_dsp(ctx: DspCtx, cfg: RxDspConfig, cmd: Sender<DspCmd>) -> std::io::Result<DspThread> {
    let shared = Arc::clone(&ctx.shared);
    let stop = Arc::clone(&ctx.stop);
    let thread = std::thread::Builder::new()
        .name(format!("openvrx-dsp-rx{}", ctx.rx))
        .spawn(move || dsp_loop(ctx, cfg))?;
    Ok(DspThread {
        cmd,
        shared,
        stop,
        thread: Some(thread),
    })
}

fn dsp_loop(mut c: DspCtx, cfg: RxDspConfig) {
    let mut dsp = RxDsp::new(c.rx, cfg);
    let mut lines: Vec<LineRecord> = Vec::with_capacity(256);
    let mut next_byte: Option<u64> = None;
    let mut last_stats = 0u64;
    // Drop report (DSP-5): lines the video views could not take, so the next
    // picture loss says whether the DSP or the video side ran short.
    let (mut last_drop_log, mut drops_logged) = (0u64, 0u64);
    while !c.stop.load(Ordering::Relaxed) {
        while let Ok(cmd) = c.cmds.try_recv() {
            match cmd {
                DspCmd::Config(cfg) => {
                    c.word_bytes = cfg.sample_format.lanes.word_bytes as u64;
                    dsp.set_config(*cfg);
                }
                DspCmd::Event(e) => dsp.note_event(e),
            }
        }
        let block = match c.blocks.recv_timeout(Duration::from_millis(100)) {
            Ok(b) => b,
            Err(RecvTimeoutError::Timeout) => continue,
            Err(RecvTimeoutError::Disconnected) => return,
        };
        if let Some(expected) = next_byte {
            if block.first_byte > expected {
                dsp.mark_gap((block.first_byte - expected) / c.word_bytes.max(1));
            }
        }
        next_byte = Some(block.first_byte + block.data.len() as u64);
        {
            let tap = c.tap.tx.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(tx) = tap.as_ref() {
                if tx.try_send(RecMsg::Block(block.clone())).is_err() {
                    c.tap.dropped.fetch_add(1, Ordering::Relaxed);
                }
            }
        }
        lines.clear();
        dsp.push_bytes(&block.data, block.host_ns, &mut lines);
        if !lines.is_empty() {
            route_lines(c.rx, &mut lines, &c.routes, &c.shared);
        }
        let now = now_ns();
        if now - last_stats >= STATUS_NS {
            *c.shared.stats.lock().unwrap_or_else(|e| e.into_inner()) = Some(dsp.stats());
            last_stats = now;
        }
        if now - last_drop_log >= 5_000_000_000 {
            let dropped = c.shared.lines_dropped.load(Ordering::Relaxed);
            if dropped > drops_logged {
                let s = dsp.stats();
                eprintln!(
                    "openvrx: rx{} {} lines dropped in 5 s (video queue full); dsp lines_out {} load {:.2} lock {:?}",
                    c.rx,
                    dropped - drops_logged,
                    s.lines_out,
                    s.load,
                    s.lock
                );
                drops_logged = dropped;
            }
            last_drop_log = now;
        }
    }
}

pub(super) fn route_lines(rx: RxId, lines: &mut Vec<LineRecord>, routes: &Routes, shared: &DspShared) {
    let mut routes = routes.lock().unwrap_or_else(|e| e.into_inner());
    let targets: Vec<usize> = routes
        .iter()
        .enumerate()
        .filter(|(_, r)| r.2.contains(&rx))
        .map(|(k, _)| k)
        .collect();
    let mut dead = Vec::new();
    for (n, &k) in targets.iter().enumerate() {
        let last = n + 1 == targets.len();
        let batch: Vec<LineRecord> = if last {
            std::mem::take(lines)
        } else {
            lines.clone()
        };
        for line in batch {
            match routes[k].1.try_send(line) {
                Ok(()) => {}
                Err(TrySendError::Full(_)) => {
                    shared.lines_dropped.fetch_add(1, Ordering::Relaxed);
                }
                Err(TrySendError::Disconnected(_)) => {
                    dead.push(k);
                    break;
                }
            }
        }
    }
    for k in dead.into_iter().rev() {
        routes.remove(k);
    }
}

// ---------------------------------------------------------------------
// Video threads
// ---------------------------------------------------------------------

struct VideoWorker {
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Drop for VideoWorker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// Video-path health of one view (DSP-5), written by its video thread and
/// read into the view's status.
#[derive(Default)]
struct VideoHealth {
    /// Lines the display lost since the view opened: the assembler's missing
    /// and late lines plus the combiner's late lines, over every rebuild.
    lost_lines: AtomicU64,
    /// Pipeline rebuilds: by the health check, and `catchups`.
    rebuilds: AtomicU64,
    /// Times the video thread was behind, dropped its queue and started anew.
    catchups: AtomicU64,
    last_rebuild_ns: AtomicU64,
    /// Bumped by the backend where the picture's history breaks (retune,
    /// receiver reset): the filter plugin starts its history afresh.
    breaks: AtomicU64,
    /// The filter plugin's state for the OSD (plugin preset), else None.
    filter: Mutex<Option<FilterReport>>,
    /// Shedding level (`Shed`): above 0 the view runs a lighter
    /// configuration than its picture mode asks for, because the PC could
    /// not keep up.
    shed_level: AtomicU8,
    /// Times the view shed since it opened.
    sheds: AtomicU64,
}

/// Deepest shedding level.
const SHED_MAX_LEVEL: u8 = 2;
/// Time at one shedding level before a still backed-up queue sheds more.
const SHED_SETTLE_NS: u64 = 1_000_000_000;

/// The configuration a view runs at shedding `level` when its video thread
/// cannot keep up. Level 1: the motion-compensated denoise becomes the
/// recursive one and a 3D comb or transform the 2D comb. Level 2: no
/// temporal denoise at all (low latency's cost). None when that level
/// changes nothing for this configuration.
fn shed_config(cfg: &VideoConfig, level: u8) -> Option<VideoConfig> {
    let mut c = cfg.clone();
    if level >= 1 {
        if c.denoise.temporal == TemporalMode::MotionCompensated {
            c.denoise.temporal = TemporalMode::Recursive;
        }
        if c.color.ntsc == NtscSeparation::Comb3D {
            c.color.ntsc = NtscSeparation::Comb2D;
        }
        if matches!(c.color.pal, PalSeparation::Comb3D | PalSeparation::Transform2D | PalSeparation::Transform3D) {
            c.color.pal = PalSeparation::Comb2D;
        }
    }
    if level >= 2 {
        c.denoise.temporal = TemporalMode::Off;
    }
    (c != *cfg).then_some(c)
}

/// Load shedding for one view. A picture mode heavier than the PC can run
/// in real time used to fall behind until the whole line backlog was
/// dropped, which shows as black bars or black fields. Instead, once the
/// queue starts to back up the view goes one level lighter (`shed_config`)
/// at the next field end, and a level further if the queue still backs up
/// after `SHED_SETTLE_NS`. After a while it steps back up one level; a step
/// that overloads again at once doubles the wait.
#[derive(Default)]
struct Shed {
    level: u8,
    /// The queue backed up: shed at the next field end.
    pending: bool,
    since_ns: u64,
    wait_ns: u64,
    restored_ns: u64,
}

impl Shed {
    /// The configuration to run for the picture mode's `full` one.
    fn apply(&self, full: VideoConfig) -> VideoConfig {
        if self.level > 0 {
            shed_config(&full, self.level).unwrap_or(full)
        } else {
            full
        }
    }

    /// The line queue is past `SHED_BACKLOG`.
    fn backing_up(&mut self) {
        self.pending = true;
    }

    /// At a field end: Some(level) when the level changes (go lighter or
    /// try one step heavier again), None to keep things as they are.
    fn field_end(&mut self, full: &VideoConfig, now: u64) -> Option<u8> {
        // Levels that change nothing for this configuration are skipped.
        let cur = shed_config(full, self.level);
        if std::mem::take(&mut self.pending) {
            let settled = self.level == 0 || now.saturating_sub(self.since_ns) >= SHED_SETTLE_NS;
            let next = (self.level + 1..=SHED_MAX_LEVEL).find(|&l| shed_config(full, l) != cur);
            let Some(next) = next.filter(|_| settled) else {
                return None;
            };
            // A step back up that overloaded at once: wait twice as long.
            let quick_relapse = self.restored_ns != 0 && now.saturating_sub(self.restored_ns) < SHED_RETRY_NS;
            if quick_relapse {
                self.wait_ns = (self.wait_ns * 2).clamp(SHED_RETRY_NS, SHED_RETRY_MAX_NS);
            } else if self.level == 0 {
                self.wait_ns = SHED_RETRY_NS;
            }
            self.level = next;
            self.since_ns = now;
            return Some(next);
        }
        if self.level > 0 && now.saturating_sub(self.since_ns) >= self.wait_ns {
            // One configuration heavier, at the lowest level that gives it
            // (level 0 when that is the full picture mode).
            let mut l = (0..self.level).rev().find(|&l| shed_config(full, l) != cur).unwrap_or(0);
            while l > 0 && shed_config(full, l - 1) == shed_config(full, l) {
                l -= 1;
            }
            self.level = l;
            self.since_ns = now;
            self.restored_ns = now;
            return Some(self.level);
        }
        None
    }
}

/// Tells the views fed by `rx` that their picture history breaks here.
fn note_break(views: &[Option<LiveView>], rx: RxId) {
    for v in views.iter().flatten().filter(|v| v.rxs.contains(&rx)) {
        v.health.breaks.fetch_add(1, Ordering::Relaxed);
    }
}

/// Lost lines per field above which a second counts as unhealthy, and the
/// run of such seconds that rebuilds the pipeline. Calibrated on the
/// 2026-11-04 flights (live path replayed with `openvrx-cli decode --live`):
/// range-edge relocks reach 17.5 lines per field for single seconds, at
/// most two in a row; the persistent black-row fault lasted minutes.
const HEALTH_LOST_PER_FIELD: f64 = 4.0;
const HEALTH_BAD_SECONDS: u32 = 5;
const HEALTH_WINDOW_FIELDS: u64 = 60;

/// One second's verdict: the new run of unhealthy seconds and whether it
/// calls for a rebuild.
fn health_verdict(bad_seconds: u32, lost_per_field: f64) -> (u32, bool) {
    let bad = if lost_per_field > HEALTH_LOST_PER_FIELD { bad_seconds + 1 } else { 0 };
    (bad, bad >= HEALTH_BAD_SECONDS)
}

/// Rows that stop arriving every field (the black bars of 2026-11-04,
/// DSP-5) are state in the pipeline: the same recording replays clean. A
/// sustained loss rebuilds the pipeline, which resets the combiner, the
/// field assembler and the repair/deinterlace histories, as an app restart
/// did; it is logged on stderr so the next occurrence leaves evidence.
struct HealthCheck {
    fields: u64,
    lost_at_window: u64,
    bad_seconds: u32,
    logged_ns: u64,
}

impl HealthCheck {
    fn new() -> HealthCheck {
        HealthCheck {
            fields: 0,
            lost_at_window: 0,
            bad_seconds: 0,
            logged_ns: 0,
        }
    }

    fn lost(p: &VideoPipeline) -> u64 {
        let s = p.stats();
        s.assembler.missing_lines + s.assembler.late_lines + s.combiner.late_lines
    }

    /// Called after each displayed field; true when the pipeline must be rebuilt.
    fn field_done(&mut self, p: &VideoPipeline, health: &VideoHealth) -> bool {
        self.fields += 1;
        if self.fields % HEALTH_WINDOW_FIELDS != 0 {
            return false;
        }
        let lost = Self::lost(p);
        let window = lost.saturating_sub(self.lost_at_window);
        health.lost_lines.fetch_add(window, Ordering::Relaxed);
        self.lost_at_window = lost;
        let per_field = window as f64 / HEALTH_WINDOW_FIELDS as f64;
        let now = now_ns();
        if per_field > 1.0 && now.saturating_sub(self.logged_ns) > 10_000_000_000 {
            let s = p.stats();
            eprintln!(
                "openvrx: video lost {per_field:.1} lines/field (combiner {:?}; assembler {:?}; \
                 stages {:.2} ms per field)",
                s.combiner,
                s.assembler,
                s.average.total_ns() as f64 * 1e-6
            );
            self.logged_ns = now;
        }
        let rebuild;
        (self.bad_seconds, rebuild) = health_verdict(self.bad_seconds, per_field);
        if !rebuild {
            return false;
        }
        let s = p.stats();
        eprintln!(
            "openvrx: video lost more than {HEALTH_LOST_PER_FIELD} lines/field for {HEALTH_BAD_SECONDS} s \
             (last {per_field:.1}); rebuilding the video pipeline. combiner {:?}; assembler {:?}",
            s.combiner, s.assembler
        );
        health.rebuilds.fetch_add(1, Ordering::Relaxed);
        health.last_rebuild_ns.store(now, Ordering::Relaxed);
        *self = HealthCheck::new();
        true
    }
}

/// The plugin preset of one view, on its video thread. Until the plugin is
/// ready (and after it fails) the view streams rows as usual from the
/// preset's default pipeline; once it is ready the pipeline follows the
/// plugin's info and rows are held until their field is complete, which
/// then goes to the plugin and is published whole: the plugin's picture
/// if it came within the deadline, else the field itself.
struct ViewPlugin {
    filter: LiveFilter,
    /// The info the pipeline is configured for (Some while ready).
    applied: Option<Arc<PluginInfo>>,
    /// How to publish the field the plugin works on (Some while it does).
    waiting: Option<RowUpdate>,
    failure_logged: bool,
    faint: openvrx_video::faint::FaintColour,
}

impl ViewPlugin {
    /// Publishes the field the plugin was given once its picture is there or
    /// its deadline has passed (`wait`: holds the caller until then). True
    /// while the plugin still works on it.
    fn show_finished(
        &mut self,
        wait: bool,
        dense: openvrx_video::DensePatches,
        producer: &mut FrameProducer,
        tap: &VideoTap,
    ) -> bool {
        let Some(update) = self.waiting.take() else {
            return false;
        };
        let shown = match self.filter.finish(wait) {
            Finished::Running => {
                self.waiting = Some(update);
                return true;
            }
            Finished::Filtered { out, conf, field } => {
                self.faint.soften(out, field);
                openvrx_video::unsure::show_unsure(out, field, conf, dense);
                &*out
            }
            Finished::Plain(field) => field,
        };
        producer.publish(shown, update);
        tap.offer(shown);
        false
    }

    /// Starts, keeps or drops the plugin to match the settings.
    fn sync(slot: &mut Option<ViewPlugin>, v: &VideoSettings) {
        match v.plugin() {
            Some((path, config)) => match slot {
                Some(vp) if vp.filter.is(path, &config) => vp.filter.set_deadline_ms(v.plugin_deadline_ms),
                _ => {
                    log::info!("filter plugin {}: loading", path.display());
                    *slot = Some(ViewPlugin {
                        filter: LiveFilter::start(path, &config, v.plugin_deadline_ms),
                        applied: None,
                        waiting: None,
                        failure_logged: false,
                        faint: Default::default(),
                    });
                }
            },
            None => *slot = None,
        }
    }

    /// Follows the plugin's phase at a field end: true when the pipeline
    /// must be reconfigured (the plugin became ready, or stopped).
    fn poll(&mut self) -> bool {
        match self.filter.phase() {
            PluginPhase::Ready(info) => {
                if self.applied.is_some() {
                    return false;
                }
                log::info!("filter plugin ready: {}", info.json);
                self.applied = Some(info);
                true
            }
            PluginPhase::Loading => false,
            PluginPhase::Failed(e) => {
                if !self.failure_logged {
                    log::warn!("filter plugin off, plain picture: {e}");
                    self.failure_logged = true;
                }
                self.applied.take().is_some()
            }
            PluginPhase::Closed => self.applied.take().is_some(),
        }
    }
}

/// The OSD report for the plugin preset (None under other presets).
fn plugin_report(plugin: &Option<ViewPlugin>, v: &VideoSettings) -> Option<FilterReport> {
    match plugin {
        Some(vp) => Some(vp.filter.report()),
        None if v.preset.uses_plugin() => Some(FilterReport::failed(
            Path::new("none"),
            "no plugin library set (video.plugin_path, or --plugin)",
        )),
        None => None,
    }
}

fn video_loop(
    lines: crossbeam_channel::Receiver<LineRecord>,
    settings: Arc<Mutex<VideoSettings>>,
    mut producer: FrameProducer,
    stop: Arc<AtomicBool>,
    health: Arc<VideoHealth>,
    video_tap: Arc<VideoTap>,
) {
    let mut current = settings.lock().unwrap_or_else(|e| e.into_inner()).clone();
    let mut pipe: Option<(VideoStandard, VideoPipeline)> = None;
    let mut check = HealthCheck::new();
    let mut shed = Shed::default();
    let (mut catchups, mut catchup_logged_ns) = (0u64, 0u64);
    let mut plugin: Option<ViewPlugin> = None;
    ViewPlugin::sync(&mut plugin, &current);
    *health.filter.lock().unwrap_or_else(|e| e.into_inner()) = plugin_report(&plugin, &current);
    let mut breaks_seen = health.breaks.load(Ordering::Relaxed);
    // Lines whose rows wait for the end of their field, and the first such row.
    let mut held_lines = 0u32;
    let mut held_from: Option<usize> = None;
    let mark_break = |plugin: &mut Option<ViewPlugin>| {
        if let Some(vp) = plugin.as_mut() {
            vp.filter.mark_break();
        }
    };
    while !stop.load(Ordering::Relaxed) {
        // Fields short of lines cost this thread about twice a full one
        // (colour and repair still run over the lost lines), so once it
        // falls behind it stays behind with the queue full and most rows
        // missing (black bars of 2026-11-06, laptop on battery, weak
        // signal; the recording replays clean). Dropping the backlog and
        // restarting at the next field gets back to full fields.
        if lines.len() > LINE_BACKLOG {
            let dropped = lines.try_iter().take(LINE_QUEUE).count() as u64;
            health.lost_lines.fetch_add(dropped, Ordering::Relaxed);
            health.rebuilds.fetch_add(1, Ordering::Relaxed);
            health.catchups.fetch_add(1, Ordering::Relaxed);
            health.last_rebuild_ns.store(now_ns(), Ordering::Relaxed);
            catchups += 1;
            let now = now_ns();
            if now.saturating_sub(catchup_logged_ns) > 10_000_000_000 {
                eprintln!(
                    "openvrx: video thread behind, dropped {dropped} queued lines and restarted the pipeline \
                     ({catchups} times so far); stages {:.2} ms per field",
                    pipe.as_ref().map_or(0.0, |(_, p)| p.stats().average.total_ns() as f64 * 1e-6)
                );
                catchup_logged_ns = now;
            }
            pipe = None;
            mark_break(&mut plugin);
            shed.backing_up();
            continue;
        }
        if lines.len() > SHED_BACKLOG {
            shed.backing_up();
        }
        // The plugin's picture is shown as soon as it is there, between the
        // lines of the next field. Lines come every 64 us; the short wait
        // is for a signal that stops.
        let mut wait = Duration::from_millis(100);
        if let Some(vp) = plugin.as_mut().filter(|vp| vp.waiting.is_some()) {
            if vp.show_finished(false, current.dense_patches, &mut producer, &video_tap) {
                wait = Duration::from_micros(500);
            } else {
                *health.filter.lock().unwrap_or_else(|e| e.into_inner()) = plugin_report(&plugin, &current);
            }
        }
        let line = match lines.recv_timeout(wait) {
            Ok(l) => l,
            Err(RecvTimeoutError::Timeout) => continue,
            Err(RecvTimeoutError::Disconnected) => return,
        };
        let changed = {
            let s = settings.lock().unwrap_or_else(|e| e.into_inner());
            let changed = *s != current;
            if changed {
                current = s.clone();
            }
            changed
        };
        if changed {
            ViewPlugin::sync(&mut plugin, &current);
            mark_break(&mut plugin);
            // A new picture mode gets a fresh try at its full configuration.
            shed = Shed::default();
            health.shed_level.store(0, Ordering::Relaxed);
            let info = plugin.as_ref().and_then(|vp| vp.applied.clone());
            if let Some((std, p)) = pipe.as_mut() {
                p.set_config(&video_config_with(&current, *std, info.as_deref()));
            }
            *health.filter.lock().unwrap_or_else(|e| e.into_inner()) = plugin_report(&plugin, &current);
        }
        let standard = current.standard.fixed().unwrap_or(line.standard);
        if line.standard != standard {
            continue;
        }
        let info = plugin.as_ref().and_then(|vp| vp.applied.clone());
        if pipe.as_ref().is_none_or(|(s, _)| *s != standard) {
            let cfg = shed.apply(video_config_with(&current, standard, info.as_deref()));
            pipe = Some((standard, VideoPipeline::new(&cfg)));
            held_from = None;
            check = HealthCheck::new();
            mark_break(&mut plugin);
        }
        let Some((_, p)) = pipe.as_mut() else {
            continue;
        };
        let stamp = line.host_ns;
        let out = p.push_line(line);
        let Some(rows) = out.updated_rows else {
            continue;
        };
        let frame_done = out.frames_done > 0;
        let f = p.current_frame();
        let field_done = rows.end + 1 >= f.height;
        match plugin.as_mut() {
            // Plugin ready: rows wait for their field, which is published
            // whole, filtered when the plugin made it in time.
            Some(vp) if vp.applied.is_some() => {
                held_lines = held_lines.saturating_add(1);
                if field_done {
                    if health.breaks.load(Ordering::Relaxed) != breaks_seen {
                        breaks_seen = health.breaks.load(Ordering::Relaxed);
                        vp.filter.mark_break();
                    }
                    let steady = p.config().deinterlace == DeinterlaceMethod::LineDouble;
                    let update = RowUpdate {
                        rows: 0..f.height,
                        lines: std::mem::take(&mut held_lines),
                        field_done: true,
                        frame_done,
                        newest_line_ns: stamp,
                    };
                    // The field before this one goes first (only a backlog
                    // gets here before the plugin is done or late).
                    vp.show_finished(true, current.dense_patches, &mut producer, &video_tap);
                    if vp.filter.begin(f, steady) {
                        vp.waiting = Some(update);
                    } else {
                        producer.publish(f, update);
                        video_tap.offer(f);
                    }
                }
            }
            _ => {
                held_lines = held_lines.saturating_add(1);
                // Only rows this pipeline has written: after a restart the
                // rest of the picture stays as it was.
                let from = held_from.map_or(rows.start, |a| a.min(rows.start));
                if !field_done && producer.whole_fields() {
                    held_from = Some(from);
                    continue;
                }
                held_from = None;
                producer.publish(
                    f,
                    RowUpdate {
                        rows: from..rows.end,
                        lines: std::mem::take(&mut held_lines),
                        field_done,
                        frame_done,
                        newest_line_ns: stamp,
                    },
                );
                if field_done {
                    video_tap.offer(f);
                }
            }
        }
        if !field_done {
            continue;
        }
        if let Some(vp) = plugin.as_mut() {
            if vp.poll() {
                // Ready (or stopped): from the next field the pipeline
                // makes what the plugin asked for.
                let info = vp.applied.clone();
                vp.filter.mark_break();
                p.set_config(&shed.apply(video_config_with(&current, standard, info.as_deref())));
            }
            *health.filter.lock().unwrap_or_else(|e| e.into_inner()) = plugin_report(&plugin, &current);
        }
        let info = plugin.as_ref().and_then(|vp| vp.applied.clone());
        let full = video_config_with(&current, standard, info.as_deref());
        let before = health.shed_level.load(Ordering::Relaxed);
        if let Some(level) = shed.field_end(&full, now_ns()) {
            p.set_config(&shed.apply(full.clone()));
            health.shed_level.store(level, Ordering::Relaxed);
            if level > before {
                health.sheds.fetch_add(1, Ordering::Relaxed);
                eprintln!(
                    "openvrx: video thread falling behind ({} lines queued): lighter picture (level {level}) \
                     for {} s, then one step back up",
                    lines.len(),
                    shed.wait_ns / 1_000_000_000
                );
            }
        }
        if check.field_done(p, &health) {
            // The display keeps its texture; the new pipeline rewrites
            // every row as its lines arrive.
            *p = VideoPipeline::new(&shed.apply(full));
            mark_break(&mut plugin);
        }
    }
}

struct LiveView {
    rxs: Vec<RxId>,
    status: Arc<StatusCell<SourceStatus>>,
    health: Arc<VideoHealth>,
    /// Finished fields for the MP4 recorder (used on view 0).
    video_tap: Arc<VideoTap>,
}

// ---------------------------------------------------------------------
// Recorder
// ---------------------------------------------------------------------

struct Recorder {
    thread: Option<JoinHandle<Result<Sidecar, String>>>,
    bytes: Arc<AtomicU64>,
    /// FX2 FIFO-full polls logged.
    fifo_polls: Arc<AtomicU64>,
    started_ns: u64,
    path: PathBuf,
    disk: disk::Watch,
}

/// One poll of the FX2's AUTOIN loop (firmware/fx2/src/hotloops.asm); a poll
/// that finds the FIFO full stands for about this much of the samples lost.
const FIFO_POLL_US: f64 = 0.833;

/// How often a recording logs the receivers' and the app's state.
const REC_STATS_NS: u64 = 1_000_000_000;

/// Hands an app message to the recorder while one runs. Never blocks: a
/// full queue means the disk is behind, and the raw blocks matter more.
fn rec_send(st: &State, msg: RecMsg) {
    if let Some(live) = st.live.as_ref() {
        if let Some(tx) = live.tap.tx.lock().unwrap_or_else(|e| e.into_inner()).as_ref() {
            let _ = tx.try_send(msg);
        }
    }
}

/// An app event of the given kind; `fields` (an object) become its keys.
fn app_event(rx: Option<RxId>, kind: &str, fields: serde_json::Value) -> Event {
    let fields = match fields {
        serde_json::Value::Object(m) => m,
        v => serde_json::Map::from_iter([("value".to_string(), v)]),
    };
    Event::new(rx, now_ns(), None, EventKind::Other { kind: kind.into(), fields })
}

/// The picture mode and every video setting, for the sidecar and events.
fn video_json(v: &VideoSettings) -> serde_json::Value {
    serde_json::json!({ "picture_mode": v.preset.name(), "video": v })
}

/// A receiver's live state: the decoder's statistics, the USB stream's
/// counters, lines the DSP thread dropped, the gain the app knows.
fn rx_snapshot(r: &LiveRx) -> serde_json::Value {
    let stats = r.dsp.shared.stats.lock().unwrap_or_else(|e| e.into_inner()).clone();
    serde_json::json!({
        "stats": stats,
        "stream": r.receiver.stream_stats(),
        "wifi": r.receiver.wifi().map(|w| wifi::status_json(&w.bridge.status())),
        "dsp_lines_dropped": r.dsp.shared.lines_dropped.load(Ordering::Relaxed),
        "gain": r.gain,
        "connected": r.connected,
    })
}

/// What each open view shows and has lost.
fn views_json(st: &State) -> serde_json::Value {
    let views: Vec<serde_json::Value> = st
        .views
        .iter()
        .enumerate()
        .filter_map(|(k, v)| v.as_ref().map(|v| (k, v)))
        .map(|(k, v)| {
            let filter = v.health.filter.lock().unwrap_or_else(|e| e.into_inner()).as_ref().map(|f| f.osd_line());
            serde_json::json!({
                "view": k,
                "rx": v.rxs,
                "lost_lines": v.health.lost_lines.load(Ordering::Relaxed),
                "rebuilds": v.health.rebuilds.load(Ordering::Relaxed),
                "catchups": v.health.catchups.load(Ordering::Relaxed),
                "filter": filter,
                "shed_level": v.health.shed_level.load(Ordering::Relaxed),
                "sheds": v.health.sheds.load(Ordering::Relaxed),
            })
        })
        .collect();
    serde_json::Value::Array(views)
}

/// The sidecar's `context.summary` at the end: how long, what was lost and
/// where (recorder queue, FX2 FIFO, USB stream, views), the picture mode and
/// video settings at the end, and the host's load.
fn recording_summary(st: &State) -> serde_json::Value {
    let Some(rec) = st.recorder.as_ref() else {
        return serde_json::Value::Null;
    };
    let video = st.video.lock().unwrap_or_else(|e| e.into_inner()).clone();
    let (rx, queue_dropped) = match st.live.as_ref() {
        Some(live) => (
            live.rxs.iter().map(rx_snapshot).collect::<Vec<_>>(),
            live.tap.dropped.load(Ordering::Relaxed),
        ),
        None => (Vec::new(), 0),
    };
    let polls = rec.fifo_polls.load(Ordering::Relaxed);
    serde_json::json!({
        "ended_utc": openvrx_format::utc_now_string(),
        "duration_s": now_ns().saturating_sub(rec.started_ns) as f64 / 1e9,
        "bytes": rec.bytes.load(Ordering::Relaxed),
        "rec_queue_dropped_blocks": queue_dropped,
        "fifo_full_polls": polls,
        "fifo_lost_ms_est": polls as f64 * FIFO_POLL_US / 1e3,
        "end": video_json(&video),
        "views": views_json(st),
        "host": openvrx_format::host_load(),
        "rx": rx,
    })
}

/// Once a second while recording: an `rx_stats` event per receiver and an
/// `app_stats` event (host load, recorder queue drops, views).
fn record_stats(st: &State) {
    let Some(live) = st.live.as_ref() else { return };
    for r in &live.rxs {
        rec_send(st, RecMsg::Event(app_event(Some(r.rx), "rx_stats", rx_snapshot(r))));
    }
    let app = serde_json::json!({
        "host": openvrx_format::host_load(),
        "rec_queue_dropped": live.tap.dropped.load(Ordering::Relaxed),
        "views": views_json(st),
    });
    rec_send(st, RecMsg::Event(app_event(None, "app_stats", app)));
}

fn recorder_loop(
    mut writer: RecordingWriter,
    msgs: MpscReceiver<RecMsg>,
    bytes: Arc<AtomicU64>,
    fifo_polls: Arc<AtomicU64>,
) -> Result<Sidecar, String> {
    let mut first_error: Option<String> = None;
    for m in msgs.iter() {
        let result = match m {
            RecMsg::Block(b) => writer.write_block(&b).map(|n| {
                bytes.fetch_add(n, Ordering::Relaxed);
            }),
            RecMsg::Blocks(events, blocks) => {
                let mut r = Ok(());
                for mut ev in events {
                    // A receiver event without a byte: where its next block starts.
                    if let (Some(rx), None) = (ev.rx, ev.byte) {
                        ev.byte = Some(writer.bytes_written(rx));
                    }
                    r = r.and(writer.log_event(&ev));
                }
                for b in &blocks {
                    r = r.and(writer.write_block(b).map(|n| {
                        bytes.fetch_add(n, Ordering::Relaxed);
                    }));
                }
                r
            }
            RecMsg::FifoFull { rx, polls, byte, host_ns } => {
                let ev = Event::new(Some(rx), host_ns, Some(byte), EventKind::FifoFull { polls });
                writer.log_stream_event(&ev).map(|logged| {
                    if logged {
                        fifo_polls.fetch_add(polls, Ordering::Relaxed);
                    }
                })
            }
            RecMsg::Event(mut ev) => {
                match (ev.rx, ev.byte, &mut ev.kind) {
                    (Some(rx), None, _) => ev.byte = Some(writer.bytes_written(rx)),
                    // An app-wide event: every receiver's file size, in rx order.
                    (None, None, EventKind::Other { fields, .. }) => {
                        let at: Vec<u64> =
                            writer.sidecar().receivers.iter().map(|r| writer.bytes_written(r.rx)).collect();
                        fields.insert("file_bytes".into(), serde_json::json!(at));
                    }
                    _ => {}
                }
                writer.log_event(&ev)
            }
            RecMsg::Context(key, value) => {
                writer.sidecar_mut().context.insert(key, value);
                Ok(())
            }
        };
        if let Err(e) = result {
            if first_error.is_none() {
                first_error = Some(e.to_string());
            }
        }
    }
    let side = writer.close().map_err(|e| e.to_string())?;
    match first_error {
        Some(e) => Err(format!("write error during recording: {e}")),
        None => Ok(side),
    }
}

// ---------------------------------------------------------------------
// Hardware
// ---------------------------------------------------------------------

/// The hardware behind a live receiver.
enum Radio {
    /// A C5 radio head through an FX2 (or the FX2 alone).
    Fx2(Box<Receiver>),
    /// The Wi-Fi adapter (both antennas, combined in its DSP thread).
    Wifi(Box<WifiRadio>),
}

impl Radio {
    fn fx2(&self) -> Option<&Receiver> {
        match self {
            Radio::Fx2(r) => Some(r),
            Radio::Wifi(_) => None,
        }
    }

    fn wifi(&self) -> Option<&WifiRadio> {
        match self {
            Radio::Wifi(w) => Some(w),
            Radio::Fx2(_) => None,
        }
    }

    fn wifi_mut(&mut self) -> Option<&mut WifiRadio> {
        match self {
            Radio::Wifi(w) => Some(w),
            Radio::Fx2(_) => None,
        }
    }

    fn stream_stats(&self) -> Option<StreamStats> {
        self.fx2().and_then(|r| r.stream_stats())
    }

    fn stream(&self) -> Option<&fx2::Fx2Stream> {
        self.fx2().and_then(|r| r.stream())
    }

    fn c5(&self) -> Option<&C5Client> {
        self.fx2().and_then(|r| r.c5())
    }

    fn poll(&mut self) -> Vec<ReceiverEvent> {
        match self {
            Radio::Fx2(r) => r.poll(),
            Radio::Wifi(_) => Vec::new(),
        }
    }

    fn calibrate(&mut self) -> Result<openvrx_hw::calib::CalibReport, String> {
        match self {
            Radio::Fx2(r) => r.calibrate().map_err(|e| e.to_string()),
            Radio::Wifi(_) => Err("the Wi-Fi adapter has no sampling phase to calibrate".into()),
        }
    }

    /// C5 settings (the Wi-Fi adapter takes its own, see `configure`).
    fn set_settings(&mut self, s: C5Settings) -> Result<(), String> {
        match self {
            Radio::Fx2(r) => r.set_settings(s).map_err(|e| e.to_string()),
            Radio::Wifi(_) => Ok(()),
        }
    }
}

struct LiveRx {
    rx: RxId,
    receiver: Radio,
    dsp: DspThread,
    settings: ReceiverSettings,
    gain: u32,
    gain_loop: Option<GainLoop>,
    description: String,
    fx2_serial: String,
    connected: bool,
}

impl LiveRx {
    fn make_gain_loop(r: &ReceiverSettings, gain: u32) -> Option<GainLoop> {
        // FX2 only: the C5 keeps its saved gain (and its own loop); with the
        // C5's loop on, nothing to steer here either.
        if r.gain != GainMode::Auto || r.control == ControlMode::Fx2Only || gain_on_c5(r) {
            return None;
        }
        let lanes = r.lanes.format();
        // Index-to-dB table: 0.5 dB per step until per-board tables are
        // measured on the bench.
        GainConfig::for_lanes(&lanes).map(|cfg| GainLoop::new(cfg, &lanes, GainTable::linear(78, 0.5), gain))
    }
}

/// One receiver to open: C5 port (None when FX2 only), FX2 and their
/// descriptions.
struct Pairing {
    c5_port: Option<String>,
    fx2: Fx2Selector,
    fx2_serial: String,
}

/// Uploads firmware to blank FX2s, then pairs C5 consoles with FX2s.
fn discover(ctx: &BackendContext, wanted: &[ReceiverSettings]) -> Result<Vec<Pairing>, String> {
    let found = list_fx2().map_err(|e| format!("listing FX2 boards: {e}"))?;
    if found.iter().any(|f| f.kind == Fx2Kind::Bootloader) {
        match fx2::firmware::embedded() {
            Ok(fw) => match fx2::upload_all(&fw) {
                Ok(results) => {
                    for (dev, r) in results {
                        match r {
                            Ok(_) => ctx.message(
                                MessageLevel::Info,
                                format!("FX2 firmware loaded: {}", dev.describe()),
                            ),
                            Err(e) => ctx.message(
                                MessageLevel::Warning,
                                format!("FX2 firmware upload failed on {}: {e}", dev.describe()),
                            ),
                        }
                    }
                }
                Err(e) => ctx.message(MessageLevel::Warning, format!("FX2 upload: {e}")),
            },
            Err(e) => ctx.message(MessageLevel::Warning, format!("blank FX2 found: {e}")),
        }
    }
    let mut fx2s: Vec<Fx2Found> = list_fx2()
        .map_err(|e| format!("listing FX2 boards: {e}"))?
        .into_iter()
        .filter(|f| f.kind == Fx2Kind::Openvrx)
        .collect();
    if fx2s.is_empty() {
        return Err("no OpenVRX FX2 board found (check USB and the WinUSB driver)".into());
    }
    let serial_of = |f: &Fx2Found| f.serial.clone().unwrap_or_default();
    if fx2_only(wanted) {
        // No C5 to identify boards by pattern: explicit serials first, the
        // rest in serial order so the mapping is stable between runs.
        fx2s.sort_by_key(serial_of);
        let mut out = Vec::new();
        for (k, r) in wanted.iter().enumerate().take(fx2s.len().max(1)) {
            let pick = match &r.fx2_serial {
                Some(want) => fx2s.iter().position(|f| f.serial.as_deref() == Some(want.as_str())),
                None => (!fx2s.is_empty()).then_some(0),
            };
            let Some(i) = pick else {
                ctx.message(
                    MessageLevel::Warning,
                    format!("rx{k}: FX2 {} not found", r.fx2_serial.as_deref().unwrap_or("?")),
                );
                continue;
            };
            let f = fx2s.remove(i);
            out.push(Pairing {
                c5_port: None,
                fx2: fx2_selector(&f),
                fx2_serial: serial_of(&f),
            });
            if fx2s.is_empty() {
                break;
            }
        }
        return Ok(out);
    }
    let ports: Vec<String> = find_c5_ports()
        .map_err(|e| format!("listing C5 ports: {e}"))?
        .into_iter()
        .map(|p| p.port_name)
        .collect();
    if ports.is_empty() {
        return Err("no ESP32-C5 console port found (use FX2-only control if the C5 is not on USB)".into());
    }

    // Explicit mapping from the settings wins.
    let explicit: Vec<Pairing> = wanted
        .iter()
        .filter_map(|r| {
            let port = r.c5_port.clone()?;
            let serial = r.fx2_serial.clone()?;
            Some(Pairing {
                c5_port: Some(port),
                fx2: Fx2Selector::Serial(serial.clone()),
                fx2_serial: serial,
            })
        })
        .collect();
    if !explicit.is_empty() {
        return Ok(explicit);
    }
    if fx2s.len() == 1 && ports.len() == 1 {
        return Ok(vec![Pairing {
            c5_port: Some(ports[0].clone()),
            fx2: fx2_selector(&fx2s[0]),
            fx2_serial: serial_of(&fx2s[0]),
        }]);
    }
    // Several boards: drive a pattern from each C5 and find its FX2.
    ctx.message(
        MessageLevel::Info,
        format!("pairing {} C5 with {} FX2 by self-test pattern", ports.len(), fx2s.len()),
    );
    let clients: Vec<C5Client> = ports
        .iter()
        .enumerate()
        .filter_map(|(k, p)| {
            let mut s = wanted
                .get(k)
                .map(|r| c5_settings(r, initial_gain(r)))
                .unwrap_or_default();
            s.mhz = s.mhz.max(5000);
            C5Client::start(
                PortConnector::new(PortSelector::Name(p.clone())),
                Some(s),
                ClientConfig::default(),
            )
            .map_err(|e| log::warn!("{p}: {e}"))
            .ok()
        })
        .collect();
    for c in &clients {
        c.wait_connected(Duration::from_secs(3));
    }
    let selectors: Vec<Fx2Selector> = fx2s.iter().map(fx2_selector).collect();
    let pairs = {
        let mut io = LivePairIo {
            c5: clients.iter().collect(),
            fx2: selectors.clone(),
        };
        auto_pair(&mut io, PAIR_MIN_MATCH).map_err(|e| format!("pairing: {e}"))?
    };
    drop(clients);
    let out: Vec<Pairing> = pairs
        .iter()
        .enumerate()
        .filter_map(|(c, f)| {
            f.map(|f| Pairing {
                c5_port: Some(ports[c].clone()),
                fx2: selectors[f].clone(),
                fx2_serial: serial_of(&fx2s[f]),
            })
        })
        .collect();
    if out.is_empty() {
        return Err("no C5 could be paired with an FX2 (check the lane wiring)".into());
    }
    Ok(out)
}

/// True when receivers run on the FX2 alone (also with no receiver
/// configured yet: FX2 only is the default).
fn fx2_only(wanted: &[ReceiverSettings]) -> bool {
    match wanted.first() {
        Some(r) => r.control == ControlMode::Fx2Only,
        None => ControlMode::default() == ControlMode::Fx2Only,
    }
}

struct Live {
    rxs: Vec<LiveRx>,
    routes: Arc<Routes>,
    tap: Arc<RecTap>,
}

/// Opens the Wi-Fi adapter as rx0, tuned and set up like the first
/// receiver of the list (frequency).
fn open_wifi(ctx: &BackendContext, wanted: &[ReceiverSettings], source: &SourceSettings) -> Result<Live, String> {
    let routes: Arc<Routes> = Arc::new(Mutex::new(Vec::new()));
    let tap = Arc::new(RecTap::default());
    let settings = wanted.first().cloned().unwrap_or_default();
    let (radio, dsp) = wifi::open(
        &source.wifi,
        &settings,
        dsp_config(&settings, None),
        Arc::clone(&routes),
        Arc::clone(&tap),
    )?;
    let description = radio.description();
    ctx.message(
        MessageLevel::Info,
        format!(
            "Wi-Fi adapter: starting at {} MS/s on {} (a few seconds; longer on the first start after plugging it in)",
            source.wifi.rate_msps,
            crate::channels::label(settings.freq_mhz)
        ),
    );
    Ok(Live {
        rxs: vec![LiveRx {
            rx: wifi::WIFI_RX,
            receiver: Radio::Wifi(Box::new(radio)),
            dsp,
            settings,
            gain: 0,
            gain_loop: None,
            description,
            fx2_serial: String::new(),
            connected: true,
        }],
        routes,
        tap,
    })
}

fn open_hardware(ctx: &BackendContext, wanted: &[ReceiverSettings], source: &SourceSettings) -> Result<Live, String> {
    if source.kind == SignalSource::WifiAdapter {
        return open_wifi(ctx, wanted, source);
    }
    let pairs = discover(ctx, wanted)?;
    let default_rx = [ReceiverSettings::default()];
    let wanted = if wanted.is_empty() { &default_rx[..] } else { wanted };
    let routes: Arc<Routes> = Arc::new(Mutex::new(Vec::new()));
    let tap = Arc::new(RecTap::default());
    let mut rxs = Vec::new();
    for (k, p) in pairs.into_iter().enumerate() {
        let rx = k as RxId;
        let settings = wanted.get(k).cloned().unwrap_or_default();
        let gain = initial_gain(&settings);
        let cfg = ReceiverConfig::new(
            rx,
            PortSelector::Name(p.c5_port.clone().unwrap_or_default()),
            p.fx2.clone(),
            c5_settings(&settings, gain),
        );
        let started = match &p.c5_port {
            Some(_) => Receiver::start(cfg),
            None => Receiver::start_fx2_only(cfg),
        };
        let receiver = match started {
            Ok(r) => r,
            Err(e) => {
                let via = p.c5_port.clone().unwrap_or_else(|| format!("FX2 {}", p.fx2_serial));
                ctx.message(MessageLevel::Error, format!("rx{rx} ({via}): {e}"));
                continue;
            }
        };
        let (cmd_tx, cmd_rx) = mpsc::channel();
        let dctx = DspCtx {
            rx,
            word_bytes: settings.lanes.format().word_bytes as u64,
            blocks: receiver.blocks().clone(),
            cmds: cmd_rx,
            routes: Arc::clone(&routes),
            tap: Arc::clone(&tap),
            shared: Arc::new(DspShared::default()),
            stop: Arc::new(AtomicBool::new(false)),
        };
        let dsp = spawn_dsp(dctx, dsp_config(&settings, None), cmd_tx).map_err(|e| e.to_string())?;
        let description = match &p.c5_port {
            Some(port) => format!("rx{rx}: C5 {port} + FX2 {}", p.fx2_serial),
            None => format!(
                "rx{rx}: FX2 {} only (C5 saved settings, {} clk {})",
                p.fx2_serial,
                settings.lanes.name(),
                settings.divider
            ),
        };
        ctx.message(MessageLevel::Info, format!("opened {description}"));
        rxs.push(LiveRx {
            rx,
            receiver: Radio::Fx2(Box::new(receiver)),
            dsp,
            gain_loop: LiveRx::make_gain_loop(&settings, gain),
            settings,
            gain,
            description,
            fx2_serial: p.fx2_serial,
            connected: true,
        });
    }
    if rxs.is_empty() {
        return Err("no receiver could be started".into());
    }
    Ok(Live { rxs, routes, tap })
}

// ---------------------------------------------------------------------
// Backend thread
// ---------------------------------------------------------------------

struct State {
    source: SourceSettings,
    receivers: Vec<ReceiverSettings>,
    video: Arc<Mutex<VideoSettings>>,
    live: Option<Live>,
    views: Vec<Option<LiveView>>,
    recorder: Option<Recorder>,
    video_rec: Option<VideoRecorder>,
    hw_error: Option<String>,
}

/// Runs the live backend until shutdown.
pub fn run(ctx: BackendContext) {
    ctx.status.publish(|s| {
        s.name = "live".into();
        s.live = true;
        s.recording.available = true;
    });
    let mut st = State {
        source: SourceSettings::default(),
        receivers: Vec::new(),
        video: Arc::new(Mutex::new(VideoSettings::default())),
        live: None,
        views: (0..crate::settings::VIEW_SLOTS).map(|_| None).collect(),
        recorder: None,
        video_rec: None,
        hw_error: None,
    };
    let mut last_status = 0u64;
    let mut last_rec_stats = 0u64;
    loop {
        match ctx.next_command(Duration::from_millis(20)) {
            Ok(Some(AppCommand::Shutdown)) | Err(()) => break,
            Ok(Some(cmd)) => handle(&ctx, &mut st, cmd),
            Ok(None) => {}
        }
        let now = now_ns();
        tick(&ctx, &mut st, now);
        if now - last_status >= STATUS_NS {
            publish_status(&ctx, &mut st);
            last_status = now;
        }
        if st.recorder.is_some() && now - last_rec_stats >= REC_STATS_NS {
            record_stats(&st);
            watch_disk(&ctx, &mut st, now);
            last_rec_stats = now;
        }
    }
    stop_recording(&ctx, &mut st);
    stop_video_recording(&ctx, &mut st);
    // Views and receivers stop when dropped (DSP threads join, streams
    // stop).
    st.views.clear();
    st.live = None;
}

fn ensure_live(ctx: &BackendContext, st: &mut State) -> bool {
    if st.live.is_some() {
        return true;
    }
    match open_hardware(ctx, &st.receivers, &st.source) {
        Ok(l) => {
            st.hw_error = None;
            st.live = Some(l);
            true
        }
        Err(e) => {
            ctx.message(MessageLevel::Error, e.clone());
            st.hw_error = Some(e);
            false
        }
    }
}

fn handle(ctx: &BackendContext, st: &mut State, cmd: AppCommand) {
    match cmd {
        AppCommand::Shutdown => {}
        AppCommand::OpenView { view, source } => open_view(ctx, st, view, source),
        AppCommand::CloseView { view } => {
            if let Some(slot) = st.views.get_mut(view) {
                *slot = None;
            }
        }
        AppCommand::SetSource(source) => set_source(ctx, st, source),
        AppCommand::ConfigureReceiver { rx, config } => configure(ctx, st, rx, config),
        AppCommand::Calibrate { rx } => {
            if st.source.kind == SignalSource::WifiAdapter {
                // The app asks every receiver of its list; say it once.
                if rx == 0 {
                    ctx.message(MessageLevel::Info, "the Wi-Fi adapter has no sampling phase to calibrate");
                }
                return;
            }
            if !ensure_live(ctx, st) {
                return;
            }
            let Some(r) = st
                .live
                .as_mut()
                .and_then(|l| l.rxs.iter_mut().find(|r| r.rx == rx))
            else {
                ctx.message(MessageLevel::Warning, format!("rx{rx} is not running"));
                return;
            };
            ctx.message(MessageLevel::Info, format!("rx{rx}: calibrating sampling phase"));
            match r.receiver.calibrate() {
                Ok(rep) => {
                    let _ = r.dsp.cmd.send(DspCmd::Event(RxEvent::Reset));
                    note_break(&st.views, rx);
                    let level = if rep.success {
                        MessageLevel::Info
                    } else {
                        MessageLevel::Warning
                    };
                    ctx.message(level, format!("rx{rx}: calibration: {}", rep.message));
                }
                Err(e) => ctx.message(MessageLevel::Error, format!("rx{rx}: calibration failed: {e}")),
            }
        }
        AppCommand::SetVideo(v) => {
            let changed = {
                let mut cur = st.video.lock().unwrap_or_else(|e| e.into_inner());
                let changed = *cur != v;
                *cur = v.clone();
                changed
            };
            // A recording notes every picture mode or video setting change,
            // so a replay can be cut where the view changed.
            if changed {
                rec_send(st, RecMsg::Event(app_event(None, "video_settings", video_json(&v))));
            }
        }
        AppCommand::StartRecording { folder } => start_recording(ctx, st, &folder),
        AppCommand::StopRecording => stop_recording(ctx, st),
        AppCommand::StartVideoRecording { folder } => start_video_recording(ctx, st, &folder),
        AppCommand::StopVideoRecording => stop_video_recording(ctx, st),
    }
}

/// Starts the MP4 recording of view 0's decoded picture.
fn start_video_recording(ctx: &BackendContext, st: &mut State, folder: &Path) {
    if st.video_rec.is_some() {
        return;
    }
    let Some(view) = st.views.first().and_then(|v| v.as_ref()) else {
        ctx.message(MessageLevel::Warning, "video recording: no live picture in view 1 yet");
        return;
    };
    if let Err(e) = std::fs::create_dir_all(folder) {
        ctx.message(MessageLevel::Error, format!("{}: {e}", folder.display()));
        return;
    }
    let path = video_path(&recording_base(folder, &openvrx_format::utc_now_string()));
    match VideoRecorder::start(Arc::clone(&view.video_tap), path, now_ns()) {
        Ok(v) => {
            ctx.message(MessageLevel::Info, format!("video recording to {}", v.path.display()));
            st.video_rec = Some(v);
        }
        Err(e) => ctx.message(MessageLevel::Error, e),
    }
}

fn stop_video_recording(ctx: &BackendContext, st: &mut State) {
    let Some(v) = st.video_rec.take() else {
        return;
    };
    match v.stop() {
        Ok(s) => {
            let note = if s.dropped > 0 {
                format!(", {} fields dropped: encoder too slow", s.dropped)
            } else {
                String::new()
            };
            ctx.message(
                MessageLevel::Info,
                format!(
                    "video saved: {} ({} fields, {:.1} MB{note})",
                    s.path.display(),
                    s.frames,
                    s.bytes as f64 / 1e6
                ),
            );
        }
        Err(e) => ctx.message(MessageLevel::Error, format!("video recording: {e}")),
    }
}

fn open_view(ctx: &BackendContext, st: &mut State, view: usize, source: ViewSource) {
    let rxs = match source {
        ViewSource::Receivers { rx } => rx,
        ViewSource::Test { pattern, standard } => {
            // A clean pattern next to the receivers: the reference for the
            // side-by-side comparison (no hardware, no simulated damage).
            let mut cfg = crate::source::test_pattern::TestSourceConfig::new(pattern, standard, (2 * view) as RxId);
            cfg.clean = true;
            ctx.emit(BackendEvent::ViewOpened {
                view,
                source: Box::new(crate::source::test_pattern::TestPatternSource::start(cfg)),
            });
            return;
        }
    };
    if !ensure_live(ctx, st) {
        ctx.emit(BackendEvent::ViewFailed {
            view,
            error: st.hw_error.clone().unwrap_or_default(),
        });
        return;
    }
    let Some(live) = st.live.as_ref() else {
        return;
    };
    let available: Vec<RxId> = live.rxs.iter().map(|r| r.rx).collect();
    let mut use_rx: Vec<RxId> = rxs.into_iter().filter(|r| available.contains(r)).collect();
    if use_rx.is_empty() {
        use_rx = available;
    }
    let exchange = FrameExchange::new();
    let status = Arc::new(StatusCell::new(SourceStatus {
        label: "LIVE".into(),
        lock: LockState::Searching,
        ..SourceStatus::default()
    }));
    let (tx, rx) = crossbeam_channel::bounded(LINE_QUEUE);
    let stop = Arc::new(AtomicBool::new(false));
    let health = Arc::new(VideoHealth::default());
    let video_tap = Arc::new(VideoTap::default());
    let thread = {
        let producer = exchange.producer();
        let settings = Arc::clone(&st.video);
        let stop = Arc::clone(&stop);
        let health = Arc::clone(&health);
        let tap = Arc::clone(&video_tap);
        std::thread::Builder::new()
            .name(format!("openvrx-video-{view}"))
            .spawn(move || video_loop(rx, settings, producer, stop, health, tap))
    };
    let thread = match thread {
        Ok(t) => t,
        Err(e) => {
            ctx.emit(BackendEvent::ViewFailed {
                view,
                error: format!("video thread: {e}"),
            });
            return;
        }
    };
    {
        let mut routes = live.routes.lock().unwrap_or_else(|e| e.into_inner());
        routes.retain(|r| r.0 != view);
        routes.push((view, tx, use_rx.clone()));
    }
    let worker = VideoWorker {
        stop,
        thread: Some(thread),
    };
    let label = format!(
        "LIVE {}",
        use_rx.iter().map(|r| format!("rx{r}")).collect::<Vec<_>>().join("+")
    );
    let source = ExchangeSource::new(label, exchange, Arc::clone(&status), Some(Box::new(worker)));
    if let Some(slot) = st.views.get_mut(view) {
        *slot = Some(LiveView {
            rxs: use_rx,
            status,
            health,
            video_tap,
        });
    }
    ctx.emit(BackendEvent::ViewOpened {
        view,
        source: Box::new(source),
    });
}

/// A new signal source closes the running receivers (and the recordings
/// of them); the app reopens its views next, which opens the new hardware.
/// Changes the running Wi-Fi adapter can take (antennas, gain) apply live.
fn set_source(ctx: &BackendContext, st: &mut State, source: SourceSettings) {
    let reopen = st.source.reopen_needed(&source);
    st.source = source.clone();
    if reopen {
        if st.live.is_some() {
            stop_recording(ctx, st);
            stop_video_recording(ctx, st);
            st.views.iter_mut().for_each(|v| *v = None);
            st.live = None;
            ctx.message(MessageLevel::Info, format!("signal source: {}", source.kind.name()));
        }
        st.hw_error = None;
        return;
    }
    let wifi = st
        .live
        .as_mut()
        .and_then(|l| l.rxs.first_mut())
        .and_then(|r| r.receiver.wifi_mut());
    if let Some(w) = wifi {
        if let Err(e) = w.apply(&source.wifi) {
            ctx.message(MessageLevel::Error, format!("Wi-Fi adapter: {e}"));
        }
    }
}

fn configure(ctx: &BackendContext, st: &mut State, rx: RxId, config: ReceiverSettings) {
    let k = rx as usize;
    if st.receivers.len() <= k {
        st.receivers.resize(k + 1, ReceiverSettings::default());
    }
    st.receivers[k] = config.clone();
    let Some(r) = st
        .live
        .as_mut()
        .and_then(|l| l.rxs.iter_mut().find(|r| r.rx == rx))
    else {
        return;
    };
    let old = std::mem::replace(&mut r.settings, config.clone());
    if old == config {
        return;
    }
    if let Some(w) = r.receiver.wifi_mut() {
        // The adapter takes only the channel from the receiver settings
        // (its gain and antennas are in the source settings).
        if old.freq_mhz != config.freq_mhz {
            if let Err(e) = w.tune(config.freq_mhz) {
                ctx.message(MessageLevel::Error, format!("Wi-Fi adapter: {e}"));
                return;
            }
            let _ = r.dsp.cmd.send(DspCmd::Event(RxEvent::Retuned {
                mhz: config.freq_mhz,
                offset_khz: 0,
            }));
            note_break(&st.views, rx);
        }
        return;
    }
    if let GainMode::Manual { index } = config.gain {
        r.gain = index as u32;
    }
    if old.gain != config.gain || old.lanes != config.lanes {
        r.gain_loop = LiveRx::make_gain_loop(&config, r.gain);
    }
    if let Err(e) = r.receiver.set_settings(c5_settings(&config, r.gain)) {
        ctx.message(MessageLevel::Error, format!("rx{rx}: {e}"));
        return;
    }
    if old.lanes != config.lanes || old.divider != config.divider {
        let _ = r.dsp.cmd.send(DspCmd::Config(Box::new(dsp_config(&config, None))));
    }
    if old.freq_mhz != config.freq_mhz {
        let _ = r.dsp.cmd.send(DspCmd::Event(RxEvent::Retuned {
            mhz: config.freq_mhz,
            offset_khz: 0,
        }));
    }
    if old.lanes != config.lanes || old.divider != config.divider || old.freq_mhz != config.freq_mhz {
        note_break(&st.views, rx);
    }
    if old.gain != config.gain {
        let _ = r.dsp.cmd.send(DspCmd::Event(RxEvent::GainChanged {
            index: r.gain as u16,
        }));
    }
}

/// The sidecar's `context` at the start: build, host and command line, where
/// it records to, and the app's state (picture mode, video and receiver
/// settings, C5 versions, views, each receiver's statistics).
fn recording_context(
    st: &State,
    live: &Live,
    video: &VideoSettings,
    folder: &Path,
) -> serde_json::Map<String, serde_json::Value> {
    let mut c = openvrx_format::host_context();
    c.insert(
        "output".into(),
        serde_json::json!({ "folder": folder.display().to_string(), "fs": openvrx_format::fs_type(folder) }),
    );
    let receivers: Vec<serde_json::Value> = live
        .rxs
        .iter()
        .map(|r| {
            serde_json::json!({
                "rx": r.rx,
                "description": r.description,
                "settings": r.settings,
                "c5": r.receiver.c5().and_then(|c| c.version()),
                "gain_loop_on_host": r.gain_loop.is_some(),
            })
        })
        .collect();
    let mut app = video_json(video);
    if let serde_json::Value::Object(m) = &mut app {
        m.insert("receivers".into(), serde_json::Value::Array(receivers));
        m.insert("views".into(), views_json(st));
    }
    c.insert("app".into(), app);
    let start: Vec<serde_json::Value> = live.rxs.iter().map(rx_snapshot).collect();
    c.insert("start".into(), serde_json::json!({ "rx": start }));
    c
}

fn start_recording(ctx: &BackendContext, st: &mut State, folder: &Path) {
    if st.recorder.is_some() {
        return;
    }
    if !ensure_live(ctx, st) {
        return;
    }
    let Some(live) = st.live.as_ref() else {
        return;
    };
    let now = now_ns();
    // The Wi-Fi adapter: its two antennas as receivers 0 and 1.
    let wifi = live.rxs.first().and_then(|r| r.receiver.wifi().map(|w| (w, r.settings.freq_mhz)));
    let wifi_context = wifi.map(|(w, _)| w.recording_context());
    let infos: Vec<ReceiverInfo> = match wifi {
        Some((w, mhz)) => w.recording_infos(mhz, now),
        None => fx2_infos(live, now),
    };
    let mut sidecar = Sidecar::new(RecordingSource::Hardware, infos);
    let video = st.video.lock().unwrap_or_else(|e| e.into_inner()).clone();
    sidecar.standard_hint = video.standard.fixed();
    if let Err(e) = std::fs::create_dir_all(folder) {
        ctx.message(MessageLevel::Error, format!("{}: {e}", folder.display()));
        return;
    }
    if disk::free_bytes(folder).is_some_and(|b| b <= disk::RESERVE) {
        ctx.message(MessageLevel::Error, format!("cannot record: the disk of {} is almost full", folder.display()));
        return;
    }
    sidecar.context = recording_context(st, live, &video, folder);
    if let Some(c) = wifi_context {
        sidecar.context.insert("wifi_adapter".into(), c);
    }
    let base = recording_base(folder, &sidecar.created_utc);
    let writer = match RecordingWriter::create(&base, sidecar, WriterOptions::default()) {
        Ok(w) => w,
        Err(e) => {
            ctx.message(MessageLevel::Error, format!("cannot start recording: {e}"));
            return;
        }
    };
    start_recorder(ctx, st, writer, now);
}

/// The FX2 receivers' descriptions for a recording.
fn fx2_infos(live: &Live, now: u64) -> Vec<ReceiverInfo> {
    live
        .rxs
        .iter()
        .filter_map(|r| {
            let fx2 = r.receiver.fx2()?;
            let s = fx2.settings();
            let mut info = ReceiverInfo::new(r.rx, s.sample_format());
            // FX2 only: the channel is the C5's saved one, known only from --mhz.
            info.channel_mhz = match r.settings.control {
                ControlMode::C5Console => s.mhz,
                ControlMode::Fx2Only => r.settings.fx2_only_mhz.unwrap_or(0),
            };
            info.offset_khz = s.offset_khz;
            info.gain = s.gain;
            info.p11 = s.p11;
            info.board = s.board.name().to_string();
            info.c5_fw = r
                .receiver
                .c5()
                .and_then(|c| c.version())
                .map(|v| v.fw)
                .unwrap_or_default();
            info.fx2_serial = r.fx2_serial.clone();
            info.ifclk_inverted = fx2.config().ifclk_inverted;
            info.start_host_ns = now;
            Some(info)
        })
        .collect()
}

/// Starts the recorder thread on `writer` and opens the tap to it.
fn start_recorder(ctx: &BackendContext, st: &mut State, writer: RecordingWriter, now: u64) {
    let Some(live) = st.live.as_ref() else {
        return;
    };
    let path = writer.paths().sidecar();
    let (tx, rx) = mpsc::sync_channel(REC_QUEUE);
    let bytes = Arc::new(AtomicU64::new(0));
    let fifo_polls = Arc::new(AtomicU64::new(0));
    let thread = {
        let bytes = Arc::clone(&bytes);
        let fifo_polls = Arc::clone(&fifo_polls);
        std::thread::Builder::new()
            .name("openvrx-recorder".into())
            .spawn(move || recorder_loop(writer, rx, bytes, fifo_polls))
    };
    match thread {
        Ok(t) => {
            live.tap.dropped.store(0, Ordering::Relaxed);
            *live.tap.tx.lock().unwrap_or_else(|e| e.into_inner()) = Some(tx);
            ctx.message(MessageLevel::Info, format!("recording to {}", path.display()));
            st.recorder = Some(Recorder {
                thread: Some(t),
                bytes,
                fifo_polls,
                started_ns: now,
                path,
                disk: disk::Watch::default(),
            });
        }
        Err(e) => ctx.message(MessageLevel::Error, format!("recorder thread: {e}")),
    }
}

/// Once a second while recording: warns when the disk gets full, and ends the
/// recording while there is still room, instead of losing samples in it.
fn watch_disk(ctx: &BackendContext, st: &mut State, now: u64) {
    let Some(rec) = st.recorder.as_mut() else {
        return;
    };
    let Some(free) = rec.path.parent().and_then(disk::free_bytes) else {
        return;
    };
    let elapsed = now.saturating_sub(rec.started_ns) as f64 / 1e9;
    match rec.disk.check(free, rec.bytes.load(Ordering::Relaxed), elapsed) {
        disk::Action::Nothing => {}
        disk::Action::Warn(s) => {
            ctx.message(MessageLevel::Warning, format!("disk getting full: about {} of recording left", disk::duration(s)));
        }
        disk::Action::Stop => {
            stop_recording(ctx, st);
            ctx.message(MessageLevel::Warning, "recording stopped: the disk is almost full");
        }
    }
}

fn stop_recording(ctx: &BackendContext, st: &mut State) {
    if st.recorder.is_none() {
        return;
    }
    // The summary goes in while the queue is still open; the recorder sets
    // it into the sidecar before the close rewrites it.
    rec_send(st, RecMsg::Context("summary".into(), recording_summary(st)));
    let Some(mut rec) = st.recorder.take() else {
        return;
    };
    let mut dropped = 0;
    if let Some(live) = st.live.as_ref() {
        *live.tap.tx.lock().unwrap_or_else(|e| e.into_inner()) = None;
        dropped = live.tap.dropped.load(Ordering::Relaxed);
    }
    let result = rec.thread.take().map(|t| t.join());
    let mb = rec.bytes.load(Ordering::Relaxed) as f64 / 1e6;
    match result {
        Some(Ok(Ok(_))) => {
            let mut note = if dropped > 0 {
                format!(" ({dropped} blocks dropped: disk too slow)")
            } else {
                String::new()
            };
            let polls = rec.fifo_polls.load(Ordering::Relaxed);
            if polls > 0 {
                note.push_str(&format!(
                    " (FX2 FIFO full {polls} polls: about {:.2} ms of samples lost at the pins)",
                    polls as f64 * FIFO_POLL_US / 1e3
                ));
            }
            ctx.message(
                MessageLevel::Info,
                format!("recording saved: {} ({mb:.1} MB){note}", rec.path.display()),
            );
        }
        Some(Ok(Err(e))) => ctx.message(MessageLevel::Error, format!("recording: {e}")),
        _ => ctx.message(MessageLevel::Error, "recorder thread failed"),
    }
}

/// Receiver housekeeping: C5 events, calibration on boot, gain loop.
/// Hands the FX2's FIFO-full reports to the recorder. The stream's
/// event queue is drained on every tick, recording or not (nothing else in
/// the app reads it), so a new recording never gets reports from before it.
fn forward_fifo_full(tap: &RecTap, r: &LiveRx) {
    let Some(stream) = r.receiver.stream() else {
        return;
    };
    let tx = tap.tx.lock().unwrap_or_else(|e| e.into_inner());
    for ev in stream.events().try_iter() {
        if let (
            Some(tx),
            fx2::StreamEvent::FifoFull {
                new_events,
                byte,
                host_ns,
                ..
            },
        ) = (tx.as_ref(), ev)
        {
            let _ = tx.try_send(RecMsg::FifoFull {
                rx: r.rx,
                polls: new_events as u64,
                byte,
                host_ns,
            });
        }
    }
}

fn tick(ctx: &BackendContext, st: &mut State, now: u64) {
    let Some(live) = st.live.as_mut() else {
        return;
    };
    for r in &mut live.rxs {
        if let Some(w) = r.receiver.wifi_mut() {
            if !w.end_reported {
                if let Some(e) = w.bridge.ended() {
                    w.end_reported = true;
                    r.connected = false;
                    ctx.message(MessageLevel::Error, format!("Wi-Fi adapter stopped: {}", w.end_reason(&e)));
                }
            }
            r.description = w.description();
            if let Err(e) = w.gain_tick() {
                log::warn!("Wi-Fi adapter gain: {e}");
            }
            continue;
        }
        forward_fifo_full(&live.tap, r);
        for ev in r.receiver.poll() {
            match ev {
                ReceiverEvent::C5(C5Event::Disconnected { reason, .. }) => {
                    r.connected = false;
                    ctx.message(MessageLevel::Warning, format!("rx{}: C5 disconnected: {reason}", r.rx));
                }
                ReceiverEvent::C5(C5Event::Connected { .. }) => r.connected = true,
                ReceiverEvent::C5(C5Event::Boot { reason, .. }) => {
                    let _ = r.dsp.cmd.send(DspCmd::Event(RxEvent::Reset));
                    note_break(&st.views, r.rx);
                    ctx.message(MessageLevel::Warning, format!("rx{}: C5 reset ({reason})", r.rx));
                }
                ReceiverEvent::C5(C5Event::StatePushed { errors, .. }) if !errors.is_empty() => {
                    ctx.message(
                        MessageLevel::Warning,
                        format!("rx{}: C5 refused: {}", r.rx, errors.join(", ")),
                    );
                }
                ReceiverEvent::Calibrated(rep) => ctx.message(
                    MessageLevel::Info,
                    format!("rx{}: calibration: {}", r.rx, rep.message),
                ),
                ReceiverEvent::CalibrationFailed(e) => {
                    ctx.message(MessageLevel::Warning, format!("rx{}: calibration failed: {e}", r.rx))
                }
                ReceiverEvent::C5(_) => {}
            }
        }
        let Some(gl) = r.gain_loop.as_mut() else {
            continue;
        };
        let stats = r.dsp.shared.stats.lock().unwrap_or_else(|e| e.into_inner()).clone();
        if let Some(s) = stats {
            gl.measure(now, s.i_rms.max(s.q_rms), s.clip_pct / 100.0);
        }
        // The C5 applies a gain step at once; the DSP locates the step in
        // the data from the GainChanged note.
        if let Some(change) = gl.poll(now, true) {
            r.gain = change.to;
            match r.receiver.set_settings(c5_settings(&r.settings, r.gain)) {
                Ok(()) => {
                    let _ = r.dsp.cmd.send(DspCmd::Event(RxEvent::GainChanged {
                        index: r.gain as u16,
                    }));
                }
                Err(e) => ctx.message(MessageLevel::Warning, format!("rx{}: gain: {e}", r.rx)),
            }
        }
    }
}

fn publish_status(ctx: &BackendContext, st: &mut State) {
    let mut devices = Vec::new();
    let mut warnings = Vec::new();
    if let Some(e) = &st.hw_error {
        warnings.push(e.clone());
    }
    let mut per_rx: Vec<(RxId, RxStatus, Option<RxStats>)> = Vec::new();
    if let Some(live) = st.live.as_ref() {
        for r in &live.rxs {
            devices.push(r.description.clone());
            if let Some(w) = r.receiver.wifi() {
                let stats = r.dsp.shared.stats.lock().unwrap_or_else(|e| e.into_inner()).clone();
                let dropped = r.dsp.shared.lines_dropped.load(Ordering::Relaxed);
                warnings.extend(w.warnings());
                per_rx.push((r.rx, w.rx_status(&r.settings, stats.as_ref(), dropped), stats));
                continue;
            }
            if !r.connected {
                warnings.push(format!("rx{} C5 disconnected", r.rx));
            }
            let stats = r.dsp.shared.stats.lock().unwrap_or_else(|e| e.into_inner()).clone();
            let stream = r.receiver.stream_stats();
            let level = stats
                .as_ref()
                .filter(|s| s.samples_processed > 0)
                .and_then(|s| level_warning(r.rx, &r.settings, s.clip_pct, s.i_rms, s.q_rms));
            if let Some(w) = level {
                warnings.push(w);
            }
            let mut status = rx_status(r.rx, &r.settings, r.gain, stats.as_ref(), stream.as_ref());
            status.dropped_samples += r.dsp.shared.lines_dropped.load(Ordering::Relaxed);
            per_rx.push((r.rx, status, stats));
        }
    }
    for view in st.views.iter().flatten() {
        let mine: Vec<&(RxId, RxStatus, Option<RxStats>)> =
            per_rx.iter().filter(|p| view.rxs.contains(&p.0)).collect();
        let best = mine
            .iter()
            .filter_map(|p| p.2.as_ref())
            .max_by(|a, b| a.cn_db.partial_cmp(&b.cn_db).unwrap_or(std::cmp::Ordering::Equal));
        let lock = best.map_or(LockState::NoSignal, |s| lock_state(s.lock));
        let freq = mine.first().map(|p| p.1.freq_mhz);
        let preset = st.video.lock().unwrap_or_else(|e| e.into_inner()).preset;
        let lost = view.health.lost_lines.load(Ordering::Relaxed);
        let rebuilds = view.health.rebuilds.load(Ordering::Relaxed);
        let since = now_ns().saturating_sub(view.health.last_rebuild_ns.load(Ordering::Relaxed));
        // View-only warnings (the backend-wide ones reach the OSD on their own).
        let mut view_warnings = Vec::new();
        if rebuilds > 0 && since < 10_000_000_000 {
            view_warnings.push(format!("video rows lost: pipeline reset ({rebuilds}x)"));
        }
        let filter = view.health.filter.lock().unwrap_or_else(|e| e.into_inner()).clone();
        view_warnings.extend(filter.as_ref().and_then(|f| f.warning()));
        let shed = view.health.shed_level.load(Ordering::Relaxed) > 0;
        if shed {
            view_warnings.push(format!("PC too slow for {}: lighter picture for now", preset.title()));
        }
        view.status.publish(|s| {
            s.dropped_lines = lost;
            s.filter = filter.as_ref().map(|f| f.osd_line()).unwrap_or_default();
            s.warnings = view_warnings;
            s.label = freq.map_or_else(|| "LIVE".into(), crate::channels::label);
            s.standard = best.and_then(|b| b.standard);
            s.lock = lock;
            s.freq_mhz = freq;
            s.field_rate_hz = best.map_or(0.0, |b| b.field_rate_hz as f32);
            s.pipeline = if shed { format!("{} (reduced)", preset.name()) } else { preset.name().into() };
            s.receivers = mine.iter().map(|p| p.1.clone()).collect();
            s.simulated = false;
        });
    }
    // An encoder that stopped on its own (ffmpeg error, size change) is
    // closed here so its message reaches the app.
    if st.video_rec.as_ref().is_some_and(|v| !v.running()) {
        stop_video_recording(ctx, st);
    }
    let video = match &st.video_rec {
        Some(v) => VideoRecordingStatus {
            active: true,
            started_ns: v.started_ns,
            frames: v.frames.load(Ordering::Relaxed),
            path: Some(v.path.clone()),
        },
        None => VideoRecordingStatus::default(),
    };
    let recording = match &st.recorder {
        Some(r) => RecordingStatus {
            available: true,
            active: true,
            started_ns: r.started_ns,
            bytes: r.bytes.load(Ordering::Relaxed),
            path: Some(r.path.clone()),
            video,
        },
        None => RecordingStatus {
            available: true,
            video,
            ..RecordingStatus::default()
        },
    };
    ctx.status.publish(|s| {
        s.devices = devices;
        s.warnings = warnings;
        s.recording = recording;
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::settings::{StandardChoice, VideoPreset};
    use openvrx_core::LanePreset;

    #[test]
    fn c5_mapping() {
        let r = ReceiverSettings {
            freq_mhz: 5917,
            lanes: LanePreset::I8Q8,
            divider: 12,
            gain: GainMode::Manual { index: 70 },
            ..ReceiverSettings::default()
        };
        let g = initial_gain(&r);
        assert_eq!(g, 70);
        let s = c5_settings(&r, g);
        assert_eq!((s.mhz, s.divider, s.gain, s.lanes), (5917, 12, 70, LanePreset::I8Q8));
        assert!(s.validate().is_ok());
        assert_eq!(initial_gain(&ReceiverSettings::default()), DEFAULT_GAIN as u32);
        let d = dsp_config(&r, Some(VideoStandard::Pal));
        assert_eq!(d.sample_format.divider, 12);
        assert_eq!(d.standard, Some(VideoStandard::Pal));
    }

    #[test]
    fn shedding_lightens_only_the_heavy_stages() {
        for std in [VideoStandard::Ntsc, VideoStandard::Pal] {
            let q = VideoConfig::quality(std);
            let s = shed_config(&q, 1).expect("quality has heavy stages");
            assert_eq!(s.denoise.temporal, TemporalMode::Recursive);
            assert_eq!(s.color.ntsc, NtscSeparation::Comb2D);
            assert_eq!(s.color.pal, PalSeparation::Comb2D);
            // Everything else as the picture mode asked.
            assert_eq!(s.deinterlace, q.deinterlace);
            assert_eq!(s.repair, q.repair);
            assert_eq!(s.denoise.luma_strength, q.denoise.luma_strength);
            // Level 2: no temporal denoise at all.
            assert_eq!(shed_config(&q, 2).unwrap().denoise.temporal, TemporalMode::Off);
            // Balanced has nothing for level 1, only level 2.
            let b = VideoConfig::balanced(std);
            assert!(shed_config(&b, 1).is_none());
            assert_eq!(shed_config(&b, 2).unwrap().denoise.temporal, TemporalMode::Off);
            for light in [VideoConfig::raw(std), VideoConfig::low_latency(std)] {
                for level in 1..=SHED_MAX_LEVEL {
                    assert!(shed_config(&light, level).is_none(), "{:?}", light.denoise.temporal);
                }
            }
        }
    }

    #[test]
    fn shedding_switches_at_field_ends_and_backs_off() {
        let q = VideoConfig::quality(VideoStandard::Ntsc);
        let s = |sec: u64| sec * 1_000_000_000;
        let mut sh = Shed::default();
        assert_eq!(sh.field_end(&q, s(1)), None, "nothing queued");
        sh.backing_up();
        assert_eq!(sh.field_end(&q, s(2)), Some(1));
        assert_eq!(sh.apply(q.clone()), shed_config(&q, 1).unwrap());
        // Still backed up, but too soon to shed more.
        sh.backing_up();
        assert_eq!(sh.field_end(&q, s(2) + SHED_SETTLE_NS / 2), None);
        // Still backed up a second later: one level lighter, then no lower.
        sh.backing_up();
        assert_eq!(sh.field_end(&q, s(3) + SHED_SETTLE_NS), Some(2));
        assert_eq!(sh.apply(q.clone()), shed_config(&q, 2).unwrap());
        sh.backing_up();
        assert_eq!(sh.field_end(&q, s(10)), None, "already at the deepest level");
        // Steps back up one level at a time.
        let t = s(3) + SHED_SETTLE_NS + SHED_RETRY_NS;
        assert_eq!(sh.field_end(&q, t), Some(1));
        assert_eq!(sh.field_end(&q, t + SHED_RETRY_NS), Some(0));
        assert_eq!(sh.apply(q.clone()), q);
        // Overloads again at once: the next wait doubles.
        let t = t + SHED_RETRY_NS + s(1);
        sh.backing_up();
        assert_eq!(sh.field_end(&q, t), Some(1));
        assert_eq!(sh.wait_ns, 2 * SHED_RETRY_NS);
        assert_eq!(sh.field_end(&q, t + SHED_RETRY_NS), None);
        assert_eq!(sh.field_end(&q, t + 2 * SHED_RETRY_NS), Some(0));
        // Balanced skips straight to the level that lightens it, and back.
        let b = VideoConfig::balanced(VideoStandard::Ntsc);
        let mut sb = Shed::default();
        sb.backing_up();
        assert_eq!(sb.field_end(&b, s(1)), Some(2), "level 1 changes nothing for balanced");
        assert_eq!(sb.field_end(&b, s(1) + SHED_RETRY_NS), Some(0));
        // A picture mode with nothing heavy never sheds.
        let mut light = Shed::default();
        light.backing_up();
        assert_eq!(light.field_end(&VideoConfig::low_latency(VideoStandard::Ntsc), s(1)), None);
    }

    #[test]
    fn recorder_writes_app_events_and_context() {
        let dir = std::env::temp_dir().join(format!("openvrx-rec-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let fmt = openvrx_core::SampleFormat::from_preset(LanePreset::I6Q6, 15);
        let mut side = Sidecar::new(RecordingSource::Hardware, vec![ReceiverInfo::new(0, fmt)]);
        side.context = openvrx_format::host_context();
        let writer = RecordingWriter::create(dir.join("t"), side, WriterOptions::default()).unwrap();
        let (tx, rx) = mpsc::sync_channel(16);
        let (bytes, polls) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));
        let t = std::thread::spawn(move || recorder_loop(writer, rx, bytes, polls));
        let v = VideoSettings { preset: VideoPreset::Linear, ..VideoSettings::default() };
        tx.send(RecMsg::Event(app_event(None, "video_settings", video_json(&v)))).unwrap();
        tx.send(RecMsg::Event(app_event(Some(0), "rx_stats", serde_json::json!({"gain": 64})))).unwrap();
        tx.send(RecMsg::Context("summary".into(), serde_json::json!({"duration_s": 1.5}))).unwrap();
        drop(tx);
        let side = t.join().unwrap().unwrap();
        assert_eq!(side.context["summary"]["duration_s"], 1.5);
        assert!(side.context.contains_key("build"));
        let rec = openvrx_format::Recording::open(dir.join("t.openvrx.json")).unwrap();
        assert_eq!(rec.sidecar().context["summary"]["duration_s"], 1.5, "the summary reaches the file");
        let text = std::fs::read_to_string(dir.join("t.events.jsonl")).unwrap();
        let lines: Vec<serde_json::Value> = text.lines().map(|l| serde_json::from_str(l).unwrap()).collect();
        assert_eq!(lines[0]["kind"], "video_settings");
        assert_eq!(lines[0]["picture_mode"], "linear");
        assert_eq!(lines[0]["video"]["preset"], "linear");
        assert_eq!(lines[0]["file_bytes"], serde_json::json!([0]));
        assert_eq!(lines[1]["kind"], "rx_stats");
        assert_eq!(lines[1]["rx"], 0);
        assert_eq!(lines[1]["byte"], 0);
        assert_eq!(lines[1]["gain"], 64);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn video_mapping() {
        let mut v = VideoSettings {
            preset: VideoPreset::Raw,
            standard: StandardChoice::Auto,
            diversity: DiversityMode::Select,
            steady_osd: false,
            ..VideoSettings::default()
        };
        let q = video_config(&v, VideoStandard::Ntsc);
        assert_eq!(q.combiner.mode, CombineMode::Select);
        assert!(q.streaming);
        assert_eq!(q, {
            let mut e = VideoConfig::raw(VideoStandard::Ntsc);
            e.combiner.mode = CombineMode::Select;
            e.streaming = true;
            e.emit_frames = false;
            e
        });
        // The linear filter gets the picture it was fitted on: no repair,
        // nothing smoothed before it, only the streaks of weak lines gone.
        assert!(!q.streaks.enabled);
        v.preset = VideoPreset::Linear;
        let raw = video_config(&v, VideoStandard::Ntsc);
        assert!(raw.streaks.enabled);
        assert!(!raw.repair_enabled);
        assert!(!raw.denoise.is_active());
        v.steady_osd = true;
        assert_eq!(video_config(&v, VideoStandard::Ntsc).deinterlace, DeinterlaceMethod::LineDouble);
        for dense in openvrx_video::DensePatches::ALL {
            v.dense_patches = dense;
            assert_eq!(video_config(&v, VideoStandard::Ntsc).repair.dense, dense);
        }
    }

    #[test]
    fn level_warnings() {
        // 4x4top: one step is 64 ADC units.
        let r = ReceiverSettings {
            lanes: openvrx_core::LanePreset::I4Q4Top,
            ..ReceiverSettings::default()
        };
        assert_eq!(level_warning(0, &r, 0.0, 300.0, 300.0), None);
        assert!(level_warning(0, &r, 99.0, 450.0, 450.0).unwrap().contains("overload"));
        assert!(level_warning(0, &r, 0.0, 40.0, 40.0).unwrap().contains("raise"));
    }

    #[test]
    fn recording_names() {
        let p = recording_base(Path::new("rec"), "2026-10-29T21:14:03Z");
        assert_eq!(p, Path::new("rec").join("openvrx-20261029-211403"));
    }

    #[test]
    fn health_ignores_range_edge_and_catches_persistent_loss() {
        let run = |per_second: &[f64]| {
            let mut bad = 0;
            per_second.iter().any(|&v| {
                let (b, rebuild) = health_verdict(bad, v);
                bad = b;
                rebuild
            })
        };
        // 2026-11-04 range test (231926), lost lines per field per second
        // through the live path: never a rebuild.
        let range = [0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 4.4, 0.0, 17.5, 4.3, 0.0, 0.0, 17.5, 0.0];
        assert!(!run(&range));
        // Four bad seconds, a good one, four more: still not persistent.
        assert!(!run(&[9.0, 9.0, 9.0, 9.0, 0.0, 9.0, 9.0, 9.0, 9.0]));
        // Rows lost every field for five seconds: rebuild.
        assert!(run(&[0.0, 12.0, 12.0, 12.0, 12.0, 12.0]));
        assert_eq!(health_verdict(4, 12.0), (5, true));
        assert_eq!(health_verdict(4, 4.0), (0, false));
    }

    #[test]
    fn status_without_stats() {
        let r = ReceiverSettings::default();
        let s = rx_status(3, &r, 64, None, None);
        assert!(s.cn_db.is_nan());
        assert!(!s.sync_locked);
        // FX2 only (default): the C5's saved channel is unknown without --mhz.
        assert_eq!(s.freq_mhz, 0);
        let known = ReceiverSettings {
            fx2_only_mhz: Some(5880),
            ..r.clone()
        };
        assert_eq!(rx_status(3, &known, 64, None, None).freq_mhz, 5880);
        let console = ReceiverSettings {
            control: ControlMode::C5Console,
            ..r
        };
        assert_eq!(rx_status(3, &console, 64, None, None).freq_mhz, 5658);
        assert!((s.sample_rate_hz - 240e6 / 18.0).abs() < 1.0);
    }

    #[test]
    fn plugin_pipeline_follows_its_info() {
        let mut v = VideoSettings {
            preset: VideoPreset::Plugin,
            steady_osd: false,
            ..VideoSettings::default()
        };
        let info = |pipeline: &str, geometry: &str| {
            openvrx_filter::PluginInfo::parse(&format!(r#"{{"pipeline":"{pipeline}","geometry":"{geometry}"}}"#), "t")
                .unwrap()
        };
        // Until the plugin is ready: raw, the steady OSD setting.
        let c = video_config_with(&v, VideoStandard::Ntsc, None);
        assert_eq!((c.deinterlace, c.repair_enabled), (DeinterlaceMethod::Bob, false));
        // Its pipeline and geometry once ready.
        let c = video_config_with(&v, VideoStandard::Ntsc, Some(&info("low_latency", "steady")));
        assert_eq!((c.deinterlace, c.repair_enabled), (DeinterlaceMethod::LineDouble, true));
        v.steady_osd = true;
        let c = video_config_with(&v, VideoStandard::Ntsc, Some(&info("raw", "fields")));
        assert_eq!(c.deinterlace, DeinterlaceMethod::Bob);
        let c = video_config_with(&v, VideoStandard::Ntsc, Some(&info("raw", "any")));
        assert_eq!(c.deinterlace, DeinterlaceMethod::LineDouble);
        // Another preset ignores a plugin's info.
        v.preset = VideoPreset::Raw;
        assert_eq!(
            video_config_with(&v, VideoStandard::Pal, Some(&info("raw", "fields"))),
            video_config(&v, VideoStandard::Pal)
        );
    }

    /// Encoded NTSC fields through the real video thread with the plugin
    /// preset: once the (in-process) test plugin is ready, every field is
    /// published whole, as the plugin wrote it, with its metadata.
    /// Floods a view's video thread with `fields` NTSC fields as fast as the
    /// queue takes them; returns the view's health afterwards.
    fn flood_view(preset: VideoPreset, fields: u64) -> Arc<VideoHealth> {
        use openvrx_video::encoder::{CompositeEncoder, EncoderConfig};
        use openvrx_video::testgen::{color_bars, field_info, image_to_field};
        let std = VideoStandard::Ntsc;
        let p = std.params();
        let enc = CompositeEncoder::new(std, EncoderConfig::default());
        let pic = color_bars(p.active_width(), p.frame_height(), 0.75);
        let settings = Arc::new(Mutex::new(VideoSettings { preset, ..VideoSettings::default() }));
        let ex = FrameExchange::new();
        let (tx, rx) = crossbeam_channel::bounded(LINE_QUEUE);
        let stop = Arc::new(AtomicBool::new(false));
        let health = Arc::new(VideoHealth::default());
        let thread = {
            let (producer, stop, health) = (ex.producer(), Arc::clone(&stop), Arc::clone(&health));
            std::thread::spawn(move || video_loop(rx, settings, producer, stop, health, Arc::default()))
        };
        for seq in 0..fields {
            let (par, fi) = field_info(seq);
            let f = image_to_field(&pic, std, par, seq);
            for rec in enc.encode_field(&f, fi, (seq as f64 * 1e9 / p.field_hz) as u64 + 1) {
                tx.send(rec).unwrap();
            }
        }
        let t0 = std::time::Instant::now();
        while !tx.is_empty() && t0.elapsed() < Duration::from_secs(20) {
            std::thread::sleep(Duration::from_millis(5));
        }
        stop.store(true, Ordering::SeqCst);
        drop(tx);
        thread.join().unwrap();
        health
    }

    /// Flat grey fields, each its own level, against a display that comes at
    /// any moment: how many of its pictures mix two fields.
    fn mixed_pictures(wake_lines: u32) -> (usize, usize) {
        use crate::source::UploadStaging;
        use openvrx_video::encoder::{CompositeEncoder, EncoderConfig};
        use openvrx_video::testgen::{color_bars, field_info, image_to_field};
        let std = VideoStandard::Ntsc;
        let p = std.params();
        let enc = CompositeEncoder::new(std, EncoderConfig::default());
        let mut pic = color_bars(p.active_width(), p.frame_height(), 0.75);
        let settings = Arc::new(Mutex::new(VideoSettings { preset: VideoPreset::Raw, ..VideoSettings::default() }));
        let ex = FrameExchange::new();
        ex.set_wake_lines(wake_lines);
        let (tx, rx) = crossbeam_channel::bounded(LINE_QUEUE);
        let stop = Arc::new(AtomicBool::new(false));
        let thread = {
            let (producer, stop) = (ex.producer(), Arc::clone(&stop));
            std::thread::spawn(move || video_loop(rx, settings, producer, stop, Arc::default(), Arc::default()))
        };
        let (mut st, mut shown) = (UploadStaging::default(), Vec::new());
        let (mut mixed, mut taken) = (0, 0);
        let (w, h) = (p.active_width(), p.frame_height());
        for seq in 0..24u64 {
            let level = [0.2, 0.5, 0.8][(seq % 3) as usize];
            pic.y.fill(level);
            pic.u.fill(0.0);
            pic.v.fill(0.0);
            let (par, fi) = field_info(seq);
            let f = image_to_field(&pic, std, par, seq);
            for (k, rec) in enc.encode_field(&f, fi, seq + 1).into_iter().enumerate() {
                tx.send(rec).unwrap();
                // Late by another 7 lines every time, 100 lines apart.
                if (seq as usize * 263 + k) % 107 == 0 {
                    let t0 = std::time::Instant::now();
                    while !tx.is_empty() && t0.elapsed() < Duration::from_secs(5) {
                        std::thread::sleep(Duration::from_micros(200));
                    }
                    std::thread::sleep(Duration::from_millis(1));
                    if ex.take(&mut st).is_none() {
                        continue;
                    }
                    shown.resize(h, 0.0f32);
                    for r in &st.ranges {
                        for row in r.start as usize..r.end as usize {
                            shown[row] = st.y[row * w + w / 2].to_f32();
                        }
                    }
                    if seq > 3 {
                        let mid = &shown[20..h - 20];
                        let (lo, hi) = mid.iter().fold((f32::MAX, f32::MIN), |(a, b), &v| (a.min(v), b.max(v)));
                        taken += 1;
                        mixed += (hi - lo > 0.1) as usize;
                    }
                }
            }
        }
        stop.store(true, Ordering::SeqCst);
        drop(tx);
        thread.join().unwrap();
        (mixed, taken)
    }

    #[test]
    fn a_late_display_never_shows_two_fields_at_once() {
        let (mixed, taken) = mixed_pictures(u32::MAX);
        assert!(taken >= 15, "{taken} pictures");
        assert_eq!(mixed, 0, "of {taken}");
        // Row by row (the "every N lines" trigger) they do mix, by design.
        let (mixed, taken) = mixed_pictures(32);
        assert!(mixed * 2 > taken, "{mixed} of {taken}");
    }

    #[test]
    fn the_built_in_modes_have_nothing_heavy_to_shed() {
        // Lines arrive far faster than real time: the queue backs up at once.
        for p in [VideoPreset::Raw, VideoPreset::Linear] {
            assert_eq!(flood_view(p, 40).sheds.load(Ordering::Relaxed), 0, "{}", p.name());
        }
    }

    fn run_plugin_view(config: serde_json::Value, deadline_ms: f32, fields: u64) -> (Vec<[f32; 8]>, FilterReport) {
        use crate::source::UploadStaging;
        use openvrx_video::encoder::{CompositeEncoder, EncoderConfig};
        use openvrx_video::testgen::{color_bars, field_info, image_to_field};
        // Views of one library share a worker: a slow plugin gets its own, not to hold up the tests beside it.
        let slow = config.get("sleep_ms").is_some();
        let path = if slow { "/openvrx-test/slow-filter.so" } else { "/openvrx-test/probe-filter.so" };
        openvrx_filter::register_static(path, &openvrx_filter::fixture::TABLE);
        let std = VideoStandard::Ntsc;
        let p = std.params();
        let enc = CompositeEncoder::new(std, EncoderConfig::default());
        let pic = color_bars(p.active_width(), p.frame_height(), 0.75);
        let settings = Arc::new(Mutex::new(VideoSettings {
            preset: VideoPreset::Plugin,
            plugin_path: Some(path.into()),
            plugin_config: config,
            plugin_deadline_ms: deadline_ms,
            ..VideoSettings::default()
        }));
        let ex = FrameExchange::new();
        let (tx, rx) = crossbeam_channel::bounded(LINE_QUEUE);
        let stop = Arc::new(AtomicBool::new(false));
        let health = Arc::new(VideoHealth::default());
        let thread = {
            let (producer, stop, health) = (ex.producer(), Arc::clone(&stop), Arc::clone(&health));
            std::thread::spawn(move || video_loop(rx, settings, producer, stop, health, Arc::default()))
        };
        let mut st = UploadStaging::default();
        let mut probes = Vec::new();
        for seq in 0..fields {
            let (par, fi) = field_info(seq);
            let f = image_to_field(&pic, std, par, seq);
            for rec in enc.encode_field(&f, fi, (seq as f64 * 1e9 / p.field_hz) as u64 + 1) {
                tx.send(rec).unwrap();
            }
            // Let the video thread finish the field (and the plugin load).
            let t0 = std::time::Instant::now();
            while !tx.is_empty() && t0.elapsed() < Duration::from_secs(5) {
                std::thread::sleep(Duration::from_millis(2));
            }
            // Wait for this field's filtered picture: the exchange keeps only the newest picture, so
            // a fixed short wait missed a field under load (the next one replaced it before the take).
            // Plain fields (plugin still loading, or late) do not count, so they wait the whole 500 ms.
            let t1 = std::time::Instant::now();
            while t1.elapsed() < Duration::from_millis(500) {
                std::thread::sleep(Duration::from_millis(2));
                if ex.take(&mut st).is_some() {
                    let y: Vec<f32> = st.y[..8].iter().map(|v| v.to_f32()).collect();
                    // The probe writes the picture size into samples 6 and 7.
                    if y[6] == p.active_width() as f32 && y[7] == p.frame_height() as f32 {
                        probes.push(y.try_into().unwrap());
                        break;
                    }
                }
            }
        }
        stop.store(true, Ordering::SeqCst);
        drop(tx);
        thread.join().unwrap();
        let report = health.filter.lock().unwrap().clone().expect("a plugin report");
        (probes, report)
    }

    #[test]
    fn plugin_preset_shows_whole_filtered_fields() {
        let (probes, report) = run_plugin_view(serde_json::json!({"mode": "probe"}), 40.0, 14);
        assert_eq!(report.phase, openvrx_filter::ReportPhase::Ready, "{report:?}");
        assert!(probes.len() >= 5, "{} filtered fields seen: {report:?}", probes.len());
        // Every field comes with a confidence plane.
        let steady = (openvrx_filter::abi::OPENVRX_FIELD_STEADY_OSD | openvrx_filter::abi::OPENVRX_FIELD_HAS_CONFIDENCE) as f32;
        let disc = openvrx_filter::abi::OPENVRX_FIELD_DISCONTINUITY as f32;
        // Consecutive indices; line-doubled (steady OSD is the default);
        // the first field starts the history; parities alternate.
        assert_eq!(probes[0][1], steady + disc, "{probes:?}");
        for w in probes.windows(2) {
            assert_eq!(w[1][0], w[0][0] + 1.0, "{probes:?}");
            assert_eq!(w[1][1], steady, "{probes:?}");
            assert_ne!(w[1][2], w[0][2], "{probes:?}");
        }
        assert_eq!(report.late, 0);
        assert!(report.shown >= probes.len() as u64);
        assert!(report.osd_line().contains("ms p50/p99"), "{}", report.osd_line());
    }

    #[test]
    fn where_the_plugin_is_unsure_its_picture_is_not_shown() {
        // The probe's values are in the top row: sure there, they show.
        let sure = serde_json::json!({"mode": "probe", "unsure_below": 0.5});
        let (probes, report) = run_plugin_view(sure, 40.0, 10);
        assert!(!probes.is_empty(), "{report:?}");
        // Unsure everywhere: the field's own picture instead, in every field.
        let unsure = serde_json::json!({"mode": "probe", "unsure_below": 0.0});
        let (probes, report) = run_plugin_view(unsure, 40.0, 10);
        assert!(report.shown > 0, "{report:?}");
        assert!(probes.is_empty(), "{probes:?}");
    }

    #[test]
    fn slow_plugin_falls_back_to_plain_fields() {
        // Far past the deadline: a picture that is there when the video thread looks is shown, and on
        // a busy PC the thread can be away for tens of ms.
        let (probes, report) = run_plugin_view(serde_json::json!({"mode": "probe", "sleep_ms": 250}), 1.0, 10);
        assert!(probes.is_empty(), "no field can make a 1 ms deadline: {probes:?}");
        assert_eq!(report.shown, 0);
        assert!(report.late > 0 && report.late == report.fields, "{report:?}");
    }

    #[test]
    fn plugin_preset_without_a_library_says_so() {
        let mut v = VideoSettings {
            preset: VideoPreset::Plugin,
            ..VideoSettings::default()
        };
        let r = plugin_report(&None, &v).unwrap();
        assert!(r.warning().unwrap().contains("no plugin library set"));
        v.preset = VideoPreset::Raw;
        assert!(plugin_report(&None, &v).is_none());
        // A library that does not load: failed, with the reason.
        v.preset = VideoPreset::Plugin;
        v.plugin_path = Some("/nonexistent/libnothing.so".into());
        let mut slot = None;
        ViewPlugin::sync(&mut slot, &v);
        let vp = slot.as_mut().unwrap();
        vp.filter.wait_ready(Duration::from_secs(5));
        assert!(!vp.poll());
        let r = plugin_report(&slot, &v).unwrap();
        assert!(r.warning().unwrap().contains("cannot load"), "{r:?}");
    }
}
