// SPDX-License-Identifier: GPL-3.0-or-later
//! The live app: polls the view sources, uploads changed rows, draws the
//! picture through the YUV shader and the OSD, handles keys and panels,
//! and keeps the backend in step with the settings.
//!
//! Presentation: sources wake the UI thread only at field ends or every
//! N lines (slice mode), a [`PresentScheduler`] decides when the newest
//! rows go to the GPU, and the swap chain runs the chosen present mode
//! with a maximum frame latency of 1.

use crate::backend::BackendHandle;
use crate::commands::{diff, full_state, AppCommand, BackendEvent, BackendStatus, MessageLevel};
use crate::gpu::{Uniforms, VideoGpu};
use crate::keys::{action_for, key_name, Action, BINDINGS};
use crate::layout::{fit_picture, pixel_aspect, view_cells, Rect as LRect, CELL_GAP};
use crate::menu::{Menu, MenuPick, RowState};
use crate::osd::{fmt_latency, paint_global, paint_view, ViewOsd};
use crate::present::{choose_present_mode, mode_name, PresentScheduler};
use crate::settings::{
    AppSettings, ControlMode, PresentTrigger, SignalSource, SettingsStore, TestPattern, ViewLayout, ViewSource, VIEW_SLOTS,
};
use crate::source::{DirtyRows, FrameSource, SourceStatus, UploadStaging, Waker};
use crate::stats::{LatencyStats, RateMeter, Summary};
use crate::{channels, panels};
use openvrx_core::clock::now_ns;
use std::collections::VecDeque;
use std::sync::Arc;
use std::time::Duration;

/// Latency samples kept for the statistics.
const LATENCY_WINDOW: usize = 2048;
/// How long a message stays on screen.
const MESSAGE_NS: u64 = 8_000_000_000;

/// What the headers of the menu and the recordings page show of the live view.
struct LiveSummary {
    lock: (&'static str, egui::Color32),
    cn_db: Option<f32>,
    recording: Vec<String>,
    channel: String,
}

struct ViewRt {
    source: Option<Box<dyn FrameSource>>,
    staging: UploadStaging,
    dirty: DirtyRows,
    status: SourceStatus,
    error: Option<String>,
    latency: LatencyStats,
    /// Newest line time of rows polled but not yet uploaded.
    pending_ns: u64,
    has_content: bool,
}

impl ViewRt {
    fn new() -> ViewRt {
        ViewRt {
            source: None,
            staging: UploadStaging::default(),
            dirty: DirtyRows::default(),
            status: SourceStatus::default(),
            error: None,
            latency: LatencyStats::new(LATENCY_WINDOW),
            pending_ns: 0,
            has_content: false,
        }
    }
}

pub struct OpenvrxApp {
    pub settings: AppSettings,
    applied: AppSettings,
    applied_views: usize,
    store: SettingsStore,
    backend: BackendHandle,
    backend_status: BackendStatus,
    backend_seen: u64,
    views: Vec<ViewRt>,
    gpu: VideoGpu,
    scheduler: PresentScheduler,
    latency: LatencyStats,
    frame_rate: RateMeter,
    messages: VecDeque<(u64, String)>,
    pub show_panels: bool,
    show_help: bool,
    /// The Esc menu (actions with their keys, band and channel).
    menu: Menu,
    /// The recordings page (key B): player and external tools.
    library: crate::library::Library,
    /// The strip shown when the preset changes (arrow keys, menu).
    preset_switch: crate::preset_switch::PresetSwitch,
    surface_applied: Option<(wgpu::PresentMode, u32)>,
    supported_modes: Vec<wgpu::PresentMode>,
    fullscreen_applied: Option<bool>,
    zoom_applied: f32,
    wake_lines_applied: Option<u32>,
    run_until_ns: Option<u64>,
    waker: Waker,
    adapter_name: String,
    /// Uploaded views whose latency is recorded at the end of this frame.
    uploaded: Vec<(usize, u64)>,
    /// Reference pattern of the side-by-side comparison (key X).
    pub compare_pattern: TestPattern,
    /// Layout and second view's source before the comparison, to restore.
    compare_saved: Option<(ViewLayout, ViewSource)>,
    /// Bench control on stdin (`--bench-control`): lines in, messages out.
    bench_rx: Option<std::sync::mpsc::Receiver<String>>,
    /// Live learned filter as loaded: (on, steady OSD variant).
    live_filter_applied: Option<(bool, bool)>,
}

impl OpenvrxApp {
    pub fn new(
        cc: &eframe::CreationContext<'_>,
        settings: AppSettings,
        store: SettingsStore,
        backend_start: impl FnOnce(Waker) -> std::io::Result<BackendHandle>,
        run_for_s: Option<f64>,
        startup_note: Option<String>,
    ) -> Result<OpenvrxApp, String> {
        let rs = cc
            .wgpu_render_state
            .as_ref()
            .ok_or("the wgpu renderer is required")?;
        crate::theme::apply(&cc.egui_ctx);
        let ctx = cc.egui_ctx.clone();
        let waker: Waker = Arc::new(move || ctx.request_repaint());
        let backend = backend_start(Arc::clone(&waker)).map_err(|e| format!("backend: {e}"))?;
        let gpu = VideoGpu::new(&rs.device, &rs.queue, rs.target_format);
        let info = rs.adapter.get_info();
        let adapter_name = format!("{} ({:?})", info.name, info.backend);
        log::info!("GPU: {adapter_name}");
        let supported_modes = probe_present_modes(cc, rs);
        log::info!("present modes: {supported_modes:?}");
        let d = &settings.display;
        let scheduler = PresentScheduler::new(d.present_trigger, d.present_lines, d.max_present_hz);
        let views = settings.display.layout.count();
        for cmd in full_state(&settings, views) {
            backend.send(cmd);
        }
        let tools_dir = crate::tools::tools_dir(store.path());
        let mut messages = VecDeque::new();
        if let Some(n) = startup_note {
            messages.push_back((now_ns(), n));
        }
        Ok(OpenvrxApp {
            applied: settings.clone(),
            applied_views: views,
            settings,
            store,
            backend,
            backend_status: BackendStatus::default(),
            backend_seen: 0,
            views: (0..VIEW_SLOTS).map(|_| ViewRt::new()).collect(),
            gpu,
            scheduler,
            latency: LatencyStats::new(LATENCY_WINDOW),
            frame_rate: RateMeter::default(),
            messages,
            show_panels: false,
            show_help: false,
            menu: Menu::new(),
            library: crate::library::Library::new(tools_dir),
            preset_switch: Default::default(),
            surface_applied: None,
            supported_modes,
            fullscreen_applied: None,
            zoom_applied: 0.0,
            wake_lines_applied: None,
            run_until_ns: run_for_s.map(|s| now_ns() + (s * 1e9) as u64),
            waker,
            adapter_name,
            uploaded: Vec::new(),
            compare_pattern: TestPattern::BenchCard,
            compare_saved: None,
            bench_rx: None,
            live_filter_applied: None,
        })
    }

    /// The "learned" preset: loads the live filter matching the steady OSD
    /// setting (the field geometry it was fitted on) and switches the field
    /// history and the GPU pass on for the shown views, off otherwise.
    fn apply_live_filter(&mut self) {
        let on = self.settings.video.preset.gpu_filter();
        let steady = self.settings.video.steady_osd;
        if self.live_filter_applied != Some((on, steady)) {
            let text = if steady {
                crate::live_filter::FILTER_STEADY
            } else {
                crate::live_filter::FILTER_FIELDS
            };
            let filter = if on {
                match crate::live_filter::LiveFilter::from_json(text) {
                    Ok(f) => Some(f),
                    Err(e) => {
                        self.note(format!("learned filter not loaded: {e}"));
                        None
                    }
                }
            } else {
                None
            };
            self.gpu.set_filter(filter.as_ref());
            self.live_filter_applied = Some((on, steady));
        }
        let n = self.settings.display.layout.count();
        for (k, v) in self.views.iter_mut().enumerate() {
            let use_it = on && k < n;
            if let Some(src) = v.source.as_mut() {
                src.set_history(use_it);
            }
            self.gpu.set_view_filter(k, use_it);
        }
    }

    /// Side by side: view 1 stays the live picture, view 2 shows the bench
    /// test card as the ESP32 sends it. Again restores the previous layout.
    pub fn toggle_compare(&mut self) {
        if let Some((layout, source)) = self.compare_saved.take() {
            self.settings.display.layout = layout;
            self.settings.views[1].source = source;
            self.note("compare off");
        } else {
            self.compare_saved = Some((self.settings.display.layout, self.settings.views[1].source.clone()));
            self.settings.display.layout = ViewLayout::Dual;
            self.settings.views[1].source = ViewSource::Test {
                pattern: self.compare_pattern,
                standard: openvrx_core::VideoStandard::Ntsc,
            };
            self.note(format!("compare: live | {}", self.compare_pattern.name()));
        }
    }

    /// Reads bench commands from stdin, one per line (`record FOLDER`,
    /// `stop`, `video FOLDER` and `vstop` for the MP4 of view 1, `compare`,
    /// `quit`), and echoes every backend message to
    /// stdout as `MSG ...` so a script can follow (tools/bench/bench.py --live).
    pub fn start_bench_control(&mut self, ctx: egui::Context) {
        let (tx, rx) = std::sync::mpsc::channel();
        let spawned = std::thread::Builder::new().name("bench-stdin".into()).spawn(move || {
            use std::io::BufRead;
            for line in std::io::stdin().lock().lines() {
                let Ok(line) = line else { break };
                if tx.send(line).is_err() {
                    break;
                }
                ctx.request_repaint();
            }
        });
        if spawned.is_ok() {
            self.bench_rx = Some(rx);
            bench_out("READY");
        }
    }

    fn pump_bench(&mut self, ctx: &egui::Context) {
        let Some(rx) = self.bench_rx.as_ref() else { return };
        let lines: Vec<String> = rx.try_iter().collect();
        for line in lines {
            let line = line.trim();
            let (cmd, arg) = line.split_once(' ').unwrap_or((line, ""));
            match cmd {
                "record" if !arg.is_empty() => {
                    self.backend.send(AppCommand::StartRecording { folder: arg.into() });
                    bench_out(&format!("OK record {arg}"));
                }
                "stop" => {
                    self.backend.send(AppCommand::StopRecording);
                    bench_out("OK stop");
                }
                "video" if !arg.is_empty() => {
                    self.backend.send(AppCommand::StartVideoRecording { folder: arg.into() });
                    bench_out(&format!("OK video {arg}"));
                }
                "vstop" => {
                    self.backend.send(AppCommand::StopVideoRecording);
                    bench_out("OK vstop");
                }
                // Picture mode by its saved name (raw, low_latency, ...).
                "mode" => match crate::settings::VideoPreset::ALL.iter().find(|p| p.name() == arg) {
                    Some(&p) => {
                        let cur = self.settings.video.preset;
                        self.set_preset(p, p.index() as i32 - cur.index() as i32);
                        bench_out(&format!("OK mode {}", p.name()));
                    }
                    None => bench_out(&format!("ERR mode {arg}: unknown picture mode")),
                },
                "compare" => {
                    self.toggle_compare();
                    bench_out("OK compare");
                }
                "quit" => {
                    bench_out("OK quit");
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
                "" => {}
                _ => bench_out(&format!("ERR {cmd} unknown")),
            }
        }
    }

    pub fn adapter_name(&self) -> &str {
        &self.adapter_name
    }

    /// Global latency summary (line to frame submission).
    pub fn latency_summary(&mut self) -> Summary {
        self.latency.summary()
    }

    pub fn backend_status(&self) -> &BackendStatus {
        &self.backend_status
    }

    pub fn view_status(&self, v: usize) -> &SourceStatus {
        &self.views[v].status
    }

    pub fn send(&self, cmd: AppCommand) {
        self.backend.send(cmd);
    }

    /// Selects a picture mode and starts the switch overlay; `steps` gives
    /// the direction it slides from (arrow keys: +-1; menu: the index jump).
    pub fn set_preset(&mut self, p: crate::settings::VideoPreset, steps: i32) {
        if steps == 0 || p == self.settings.video.preset {
            return;
        }
        self.settings.video.preset = p;
        self.preset_switch.start(steps, now_ns());
    }

    /// What the switch overlay adds under the description, if anything.
    fn preset_note(&self) -> Option<&'static str> {
        let v = &self.settings.video;
        if v.preset == crate::settings::VideoPreset::Plugin && v.plugin_path.is_none() {
            Some("no plugin set (video.plugin_path, or --plugin): the raw pipeline shows")
        } else {
            None
        }
    }

    pub fn note(&mut self, text: impl Into<String>) {
        self.messages.push_back((now_ns(), text.into()));
        while self.messages.len() > 6 {
            self.messages.pop_front();
        }
    }

    fn wake_lines(&self) -> u32 {
        match self.settings.display.present_trigger {
            PresentTrigger::Lines => self.settings.display.present_lines,
            PresentTrigger::Field | PresentTrigger::Frame => u32::MAX,
        }
    }

    fn pump_backend(&mut self) {
        while let Some(ev) = self.backend.try_event() {
            match ev {
                BackendEvent::ViewOpened { view, mut source } => {
                    let wake_lines = self.wake_lines();
                    if let Some(v) = self.views.get_mut(view) {
                        source.set_waker(Arc::clone(&self.waker));
                        source.set_wake_lines(wake_lines);
                        log::info!("view {view}: {}", source.label());
                        v.source = Some(source);
                        v.error = None;
                        v.status = SourceStatus::default();
                    }
                }
                BackendEvent::ViewFailed { view, error } => {
                    if let Some(v) = self.views.get_mut(view) {
                        v.source = None;
                        v.has_content = false;
                        v.error = Some(error);
                        self.gpu.clear_view(view);
                    }
                }
                BackendEvent::Message { level, text } => {
                    let prefix = match level {
                        MessageLevel::Info => "",
                        MessageLevel::Warning => "warning: ",
                        MessageLevel::Error => "error: ",
                    };
                    if self.bench_rx.is_some() {
                        bench_out(&format!("MSG {prefix}{text}"));
                    }
                    self.note(format!("{prefix}{text}"));
                }
            }
        }
        self.backend
            .read_status(&mut self.backend_status, &mut self.backend_seen);
    }

    fn poll_sources(&mut self, now: u64) {
        let n = self.settings.display.layout.count();
        for (k, v) in self.views.iter_mut().enumerate() {
            let Some(src) = v.source.as_mut() else {
                continue;
            };
            src.status(&mut v.status);
            if k >= n {
                continue;
            }
            while let Some(info) = src.poll(&mut v.staging) {
                if v.dirty.rows() != info.height {
                    v.dirty.resize(info.height);
                }
                for r in &v.staging.ranges {
                    v.dirty.mark(r.start as usize..r.end as usize);
                }
                v.pending_ns = v.pending_ns.max(info.newest_line_ns);
                self.scheduler.on_update(&info, now);
                // A finished field is uploaded and presented alone: the next
                // field's rows (held back by the exchange) wait for the next
                // poll, so they cannot overwrite the top of this field first.
                if info.fields_completed > 0 {
                    break;
                }
            }
        }
    }

    fn upload_pending(&mut self) {
        self.uploaded.clear();
        for (k, v) in self.views.iter_mut().enumerate() {
            if v.dirty.is_empty() {
                continue;
            }
            v.staging.ranges.clear();
            v.dirty.drain_ranges(&mut v.staging.ranges);
            self.gpu.upload(k, &v.staging);
            v.has_content = true;
            if v.pending_ns != 0 {
                self.uploaded.push((k, v.pending_ns));
            }
            v.pending_ns = 0;
        }
    }

    fn handle_keys(&mut self, ctx: &egui::Context) {
        if ctx.egui_wants_keyboard_input() {
            return;
        }
        let pressed: Vec<(egui::Key, bool)> = ctx.input(|i| {
            i.events
                .iter()
                .filter_map(|e| match e {
                    egui::Event::Key {
                        key,
                        pressed: true,
                        repeat: false,
                        modifiers,
                        ..
                    } => Some((*key, modifiers.ctrl)),
                    _ => None,
                })
                .collect()
        });
        for (key, ctrl) in pressed {
            // The recordings page takes its transport keys (Space, arrows...)
            // before the global bindings; the menu takes Up/Down/Enter itself.
            if !ctrl && self.library.handle_key(key) {
                continue;
            }
            if let Some(a) = action_for(key, ctrl) {
                self.act(ctx, a);
            }
        }
    }

    /// Performs a shortcut action.
    pub fn act(&mut self, ctx: &egui::Context, a: Action) {
        let d = &mut self.settings.display;
        match a {
            Action::Help => self.show_help = !self.show_help,
            Action::Fullscreen => d.fullscreen = !d.fullscreen,
            Action::Panels => self.show_panels = !self.show_panels,
            Action::Osd => d.osd = !d.osd,
            Action::Record => self.toggle_recording(),
            Action::RecordVideo => self.toggle_video_recording(),
            Action::Preset => {
                let p = self.settings.video.preset.next();
                self.set_preset(p, 1);
            }
            Action::PresetPrev => {
                let p = self.settings.video.preset.prev();
                self.set_preset(p, -1);
            }
            Action::SteadyOsd => self.settings.video.steady_osd = !self.settings.video.steady_osd,
            Action::Hd3 => d.hd3_mode = !d.hd3_mode,
            Action::Layout => d.layout = d.layout.next(),
            Action::PresentMode => d.present_mode = d.present_mode.next(),
            Action::PresentTrigger => d.present_trigger = d.present_trigger.next(),
            Action::Aspect => {
                if d.hd3_mode {
                    d.hd3_stretch = !d.hd3_stretch;
                } else {
                    d.aspect = d.aspect.next();
                }
            }
            Action::Scaling => d.scaling = d.scaling.next(),
            Action::Damage => d.damage_overlay = !d.damage_overlay,
            Action::Calibrate => {
                for k in 0..self.settings.receivers.len() {
                    self.backend.send(AppCommand::Calibrate { rx: k as u8 });
                }
            }
            Action::ChannelDown | Action::ChannelUp
                if self.channel_on_c5() =>
            {
                self.note("FX2-only mode: the channel is set on the C5 (tools/c5cmd.py ... \"tune MHZ\" save)");
            }
            Action::ChannelDown | Action::ChannelUp => {
                let up = a == Action::ChannelUp;
                if let Some(f) = self.settings.receivers.first().map(|r| r.freq_mhz) {
                    let next = channels::step(f, up);
                    for r in &mut self.settings.receivers {
                        r.freq_mhz = next;
                    }
                    self.note(format!("channel {}", channels::label(next)));
                }
            }
            Action::ResetStats => {
                self.latency.clear();
                for v in &mut self.views {
                    v.latency.clear();
                }
            }
            Action::Library => {
                self.menu.open = false;
                self.library.toggle(&self.settings.recording.folder);
            }
            Action::Escape => {
                if self.show_help || self.show_panels {
                    self.show_help = false;
                    self.show_panels = false;
                } else if self.library.open && !self.menu.open {
                    self.library.close();
                } else {
                    let mhz = self.current_mhz();
                    self.menu.toggle(mhz, ctx.cumulative_frame_nr());
                }
            }
            Action::Compare => self.toggle_compare(),
            Action::Quit => ctx.send_viewport_cmd(egui::ViewportCommand::Close),
        }
    }

    /// Channel of the first receiver (all receivers tune together).
    fn current_mhz(&self) -> u32 {
        self.settings.receivers.first().map_or(0, |r| r.freq_mhz)
    }

    /// Tunes every receiver. FX2-only: the app has no C5 link, so the C5 is
    /// tuned over its console in the background and the label follows once it
    /// answers. With the C5 console mode the backend pushes the change itself.
    fn tune(&mut self, mhz: u32) {
        if self.channel_on_c5() {
            self.menu.start_tune(mhz);
        } else {
            self.set_receivers_mhz(mhz);
        }
    }

    /// FX2-only receivers: the channel lives on the C5, which the app can
    /// reach only over its console. The Wi-Fi adapter tunes through the
    /// backend like the C5 console mode.
    fn channel_on_c5(&self) -> bool {
        self.settings.source.kind == SignalSource::Fx2C5
            && self.settings.receivers.first().map(|r| r.control) == Some(ControlMode::Fx2Only)
    }

    /// Switches the signal source; the settings diff reopens the views on
    /// the new hardware.
    fn set_source(&mut self, s: SignalSource) {
        if !self.backend_status.live {
            self.note("the signal source applies to the live backend (start with --source live)");
        }
        self.settings.source.kind = s;
        self.note(format!("signal source: {}", s.name()));
    }

    fn set_receivers_mhz(&mut self, mhz: u32) {
        for r in &mut self.settings.receivers {
            r.freq_mhz = mhz;
        }
        self.note(format!("channel {}", channels::label(mhz)));
    }

    /// Draws the Esc menu and runs what was picked.
    fn menu_ui(&mut self, ctx: &egui::Context) {
        if let Some(r) = self.menu.poll_tune() {
            match r {
                Ok(mhz) => self.set_receivers_mhz(mhz),
                Err(e) => self.note(format!("channel not changed: {e}")),
            }
        }
        if !self.menu.open {
            return;
        }
        let d = self.settings.display.clone();
        let v = self.settings.video.clone();
        let recording = self.backend_status.recording.active;
        let video_recording = self.backend_status.recording.video.active;
        let jobs = self.library.jobs.running();
        let state = move |a: Action| match a {
            Action::Fullscreen => RowState::On(d.fullscreen),
            Action::Osd => RowState::On(d.osd),
            Action::Hd3 => RowState::On(d.hd3_mode),
            Action::Damage => RowState::On(d.damage_overlay),
            Action::Preset => RowState::Value(v.preset.title().to_string()),
            Action::SteadyOsd => RowState::On(v.steady_osd),
            Action::Record => RowState::On(recording),
            Action::RecordVideo => RowState::On(video_recording),
            Action::Library if jobs > 0 => RowState::Value(format!("{jobs} running")),
            Action::Layout => RowState::Value(d.layout.name().to_string()),
            Action::Aspect => RowState::Value(d.aspect.name().to_string()),
            Action::Scaling => RowState::Value(d.scaling.name().to_string()),
            Action::PresentMode => RowState::Value(d.present_mode.name().to_string()),
            Action::PresentTrigger => RowState::Value(d.present_trigger.name().to_string()),
            _ => RowState::None,
        };
        let preset = self.settings.video.preset;
        let st = self.live_summary();
        let status = crate::menu::MenuStatus {
            mhz: self.current_mhz(),
            source: self.settings.source.kind,
            preset,
            preset_note: self.preset_note(),
            lock: st.lock,
            cn_db: st.cn_db,
            recording: st.recording,
        };
        for pick in self.menu.show(ctx, &status, state) {
            match pick {
                MenuPick::Act(a) => self.act(ctx, a),
                MenuPick::Tune(f) => self.tune(f),
                MenuPick::Preset(p) => self.set_preset(p, p.index() as i32 - preset.index() as i32),
                MenuPick::Source(s) => self.set_source(s),
            }
        }
    }

    /// View 1's lock and best C/N, and the recording tags, for the menu and
    /// the recordings page headers.
    fn live_summary(&self) -> LiveSummary {
        let s = &self.views[0].status;
        let has_source = self.views[0].source.is_some();
        let lock = if has_source { s.lock } else { crate::source::LockState::NoSignal };
        let cn_db = s.receivers.iter().map(|r| r.cn_db).filter(|c| c.is_finite()).reduce(f32::max);
        let now = now_ns();
        let rec = &self.backend_status.recording;
        let recording = [crate::osd::fmt_rec(rec, now), crate::osd::fmt_video_rec(&rec.video, now)]
            .into_iter()
            .flatten()
            .collect();
        LiveSummary {
            lock: (lock.name(), crate::osd::lock_color(lock)),
            cn_db,
            recording,
            channel: if s.label.is_empty() { channels::label(self.current_mhz()) } else { s.label.clone() },
        }
    }

    /// Opens the recordings page (closes the menu and the panels).
    pub fn open_library(&mut self) {
        self.menu.open = false;
        self.show_panels = false;
        if !self.library.open {
            self.library.toggle(&self.settings.recording.folder);
        }
    }

    pub fn toggle_recording(&mut self) {
        if self.backend_status.recording.active {
            self.backend.send(AppCommand::StopRecording);
        } else {
            self.backend.send(AppCommand::StartRecording {
                folder: self.settings.recording.folder.clone(),
            });
        }
    }

    pub fn toggle_video_recording(&mut self) {
        if self.backend_status.recording.video.active {
            self.backend.send(AppCommand::StopVideoRecording);
        } else {
            self.backend.send(AppCommand::StartVideoRecording {
                folder: self.settings.recording.folder.clone(),
            });
        }
    }

    /// Pushes setting changes to the backend, the swap chain and the
    /// window.
    fn apply_settings(&mut self, ctx: &egui::Context, frame: &mut eframe::Frame) {
        self.settings.sanitize();
        let views = self.settings.display.layout.count();
        if self.settings != self.applied || views != self.applied_views {
            for cmd in diff(&self.applied, &self.settings, self.applied_views, views) {
                self.backend.send(cmd);
            }
            for k in views..self.applied_views {
                self.views[k].source = None;
                self.views[k].has_content = false;
                self.gpu.clear_view(k);
            }
            self.applied = self.settings.clone();
            self.applied_views = views;
            self.store.update(&self.settings);
        }
        let d = &self.settings.display;
        self.scheduler
            .configure(d.present_trigger, d.present_lines, d.max_present_hz);
        let wl = self.wake_lines();
        if self.wake_lines_applied != Some(wl) {
            for v in &mut self.views {
                if let Some(s) = v.source.as_mut() {
                    s.set_wake_lines(wl);
                }
            }
            self.wake_lines_applied = Some(wl);
        }
        let mode = choose_present_mode(d.present_mode, &self.supported_modes);
        let want = (mode, d.max_frame_latency);
        if self.surface_applied != Some(want) {
            frame.set_wgpu_surface_config(egui_wgpu::SurfaceConfig {
                present_mode: mode,
                desired_maximum_frame_latency: Some(d.max_frame_latency),
            });
            self.surface_applied = Some(want);
        }
        let eff = d.effective();
        if self.fullscreen_applied != Some(eff.fullscreen) {
            ctx.send_viewport_cmd(egui::ViewportCommand::Fullscreen(eff.fullscreen));
            self.fullscreen_applied = Some(eff.fullscreen);
        }
        if (self.zoom_applied - eff.ui_scale).abs() > 1e-3 {
            ctx.set_zoom_factor(eff.ui_scale);
            self.zoom_applied = eff.ui_scale;
        }
    }

    fn draw_video(&mut self, ui: &mut egui::Ui) {
        let area = ui.max_rect();
        let screen = ui.ctx().content_rect();
        let d = self.settings.display.clone();
        let eff = d.effective();
        let par = pixel_aspect(eff.output_aspect, screen.width(), screen.height());
        let mut cells = [LRect::default(); 4];
        let n = view_cells(
            LRect::new(area.left(), area.top(), area.width(), area.height()),
            d.layout,
            CELL_GAP,
            &mut cells,
        );
        let painter = ui.painter().clone();
        painter.rect_filled(area, 0.0, egui::Color32::BLACK);
        let goggle = eff.osd_layout == crate::settings::OsdLayout::GoggleSafe;
        let cleanup = self.settings.video.cleanup_active();
        // Picture mode badge, top left of the window (laid out first so the
        // views' top lines can step below it; painted after the pictures).
        let preset = self.settings.video.preset;
        let badge_text = preset.title().to_uppercase();
        let badge_color = if self.preset_note().is_some() {
            crate::theme::WARN
        } else {
            crate::theme::mode_color(preset == crate::settings::VideoPreset::Raw)
        };
        let badge = d.osd.then(|| crate::osd::mode_badge_rect(&painter, area, goggle, &badge_text));
        for (k, cell) in cells.iter().enumerate().take(n) {
            let geom = fit_picture(*cell, 4.0 / 3.0, par, eff.aspect, d.overscan_percent);
            let dest = egui::Rect::from_min_size(
                egui::pos2(geom.dest.x, geom.dest.y),
                egui::vec2(geom.dest.w, geom.dest.h),
            );
            let v = &mut self.views[k];
            let (w, h) = self.gpu.view_size(k).unwrap_or((1, 1));
            let u = Uniforms::new(&geom, w, h, &d, d.row_strip && d.osd, v.has_content);
            let paint = self.gpu.prepare(k, &u);
            painter.add(egui_wgpu::Callback::new_paint_callback(dest, paint));
            let latency = v.latency.summary();
            let error = if v.source.is_none() && v.error.is_none() {
                Some("waiting for source")
            } else {
                v.error.as_deref()
            };
            paint_view(
                &painter,
                dest,
                &ViewOsd {
                    status: &v.status,
                    latency,
                    full: d.osd,
                    goggle,
                    cleanup,
                    error,
                    avoid: badge,
                },
            );
        }
        if let Some(b) = badge {
            crate::osd::paint_mode_badge(&painter, b, &badge_text, badge_color);
        }
        if d.osd {
            let now = now_ns();
            while self
                .messages
                .front()
                .is_some_and(|m| now - m.0 > MESSAGE_NS)
            {
                self.messages.pop_front();
            }
            let msgs: Vec<String> = self.messages.iter().map(|m| m.1.clone()).collect();
            paint_global(&painter, area, &self.backend_status, &msgs, now, goggle);
        }
    }

    /// F1: every key in one table (key cap, what it does), and where the
    /// settings and tools live.
    fn help_window(&mut self, ctx: &egui::Context) {
        use crate::theme::{DIM, FAINT, TEXT};
        let mut open = self.show_help;
        egui::Window::new(egui::RichText::new("Keys").color(TEXT))
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .fade_in(false)
            .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
            .show(ctx, |ui| {
                ui.set_width(620.0);
                egui::ScrollArea::vertical()
                    .max_height(ctx.content_rect().height() - 180.0)
                    .show(ui, |ui| {
                        egui::Grid::new("keys").num_columns(2).spacing([14.0, 6.0]).striped(true).show(ui, |ui| {
                            for (key, ctrl, _, text) in BINDINGS {
                                ui.label(
                                    egui::RichText::new(key_name(*key, *ctrl)).font(crate::theme::mono(12.5)).color(TEXT),
                                );
                                ui.label(egui::RichText::new(*text).color(DIM));
                                ui.end_row();
                            }
                        });
                    });
                ui.add_space(8.0);
                ui.label(
                    egui::RichText::new(format!("Settings  {}", self.store.path().display()))
                        .size(crate::theme::SIZE_SMALL)
                        .color(FAINT),
                );
                ui.label(
                    egui::RichText::new(format!("Tools  {}", crate::tools::tools_dir(self.store.path()).display()))
                        .size(crate::theme::SIZE_SMALL)
                        .color(FAINT),
                );
                ui.label(egui::RichText::new(format!("GPU  {}", self.adapter_name)).size(crate::theme::SIZE_SMALL).color(FAINT));
            });
        self.show_help = open;
    }
}

/// Present modes the window's surface supports, from a probe surface on
/// the same window (no swap chain is created; the probe is dropped).
fn probe_present_modes(
    cc: &eframe::CreationContext<'_>,
    rs: &egui_wgpu::RenderState,
) -> Vec<wgpu::PresentMode> {
    // SAFETY: the handles come from the live window behind `cc`.
    let target = match unsafe { wgpu::SurfaceTargetUnsafe::from_window(cc) } {
        Ok(t) => t,
        Err(e) => {
            log::warn!("cannot probe present modes: {e}");
            return vec![wgpu::PresentMode::Fifo];
        }
    };
    // SAFETY: the window behind `cc` outlives this function, and the
    // surface is dropped before returning.
    match unsafe { rs.instance.create_surface_unsafe(target) } {
        Ok(surface) => surface.get_capabilities(&rs.adapter).present_modes,
        Err(e) => {
            log::warn!("cannot probe present modes: {e}");
            vec![wgpu::PresentMode::Fifo]
        }
    }
}

impl eframe::App for OpenvrxApp {
    fn ui(&mut self, ui: &mut egui::Ui, frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        let now = now_ns();
        self.pump_bench(&ctx);
        self.pump_backend();
        self.apply_live_filter();
        self.poll_sources(now);
        if self.scheduler.due(now) {
            self.upload_pending();
            self.scheduler.presented(now);
        } else if let Some(deadline) = self.scheduler.next_deadline_ns() {
            ctx.request_repaint_after(Duration::from_nanos(deadline.saturating_sub(now)));
        }
        self.handle_keys(&ctx);
        for n in self.library.poll() {
            self.note(n);
        }

        if self.show_panels {
            egui::Panel::right("panels")
                .resizable(true)
                .default_size(360.0)
                .frame(egui::Frame::NONE.fill(crate::theme::SURFACE).inner_margin(egui::Margin::symmetric(14, 12)))
                .show(ui, |ui| panels::show(ui, self));
        }
        if self.library.open {
            // The live view keeps running (sources polled and uploaded above,
            // recordings go on); only its drawing gives way to the page.
            let st = self.live_summary();
            let preset = self.settings.video.preset;
            let live = crate::library::LiveLine {
                channel: st.channel,
                lock: st.lock,
                recording: st.recording,
                mode: (preset.title(), crate::theme::mode_color(preset == crate::settings::VideoPreset::Raw)),
            };
            self.library.show(ui, &live);
        } else {
            egui::CentralPanel::default()
                .frame(egui::Frame::NONE.fill(egui::Color32::BLACK))
                .show(ui, |ui| self.draw_video(ui));
        }
        if self.show_help {
            self.help_window(&ctx);
        }
        self.menu_ui(&ctx);
        if !self.library.open {
            let (preset, note) = (self.settings.video.preset, self.preset_note());
            self.preset_switch.draw(&ctx, preset, note, now_ns());
        }
        self.apply_settings(&ctx, frame);

        // Line-to-submit latency: the frame built here is submitted and
        // presented right after this call returns.
        let t = now_ns();
        for &(k, newest) in &self.uploaded {
            if newest <= t {
                let dt = t - newest;
                self.views[k].latency.push(dt);
                self.latency.push(dt);
            }
        }
        self.uploaded.clear();
        self.frame_rate.tick(t);
        ctx.request_repaint_after(Duration::from_secs_f32(
            1.0 / self.settings.display.osd_refresh_hz,
        ));
        if let Some(end) = self.run_until_ns {
            if t >= end {
                let s = self.latency.summary();
                println!(
                    "present mode {} trigger {}: {} ({} samples, max {:.1} ms), {:.1} frames/s, GPU {}",
                    self.surface_applied.map_or("?", |m| mode_name(m.0)),
                    self.settings.display.present_trigger.name(),
                    fmt_latency(&s),
                    s.count,
                    s.max_ms,
                    self.frame_rate.rate(),
                    self.adapter_name
                );
                self.run_until_ns = None;
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }
    }

    fn on_exit(&mut self) {
        // Do not save the comparison as the user's layout.
        if self.compare_saved.is_some() {
            self.toggle_compare();
        }
        self.backend.send(AppCommand::StopRecording);
        self.store.update(&self.settings);
        self.store.flush();
    }
}

/// One line to stdout for the bench script (`--bench-control`), flushed at once.
fn bench_out(line: &str) {
    use std::io::Write;
    let mut o = std::io::stdout().lock();
    let _ = writeln!(o, "{line}");
    let _ = o.flush();
}
