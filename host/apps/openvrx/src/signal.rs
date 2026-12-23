// SPDX-License-Identifier: GPL-3.0-or-later
//! The signal graph under the recordings page's player: C/N and lost sync
//! over the recording, from the `rx_stats` events the app logs once a second
//! while it records (docs/RECORDING_FORMAT.md). Nothing is decoded, so it is
//! there at once; a click goes to that moment.
//!
//! The graph's time is the video's. That holds for a video that begins with
//! the recording: the app's own `NAME.mp4` (started within the same second,
//! or it would have another name), and a tool's video of the whole recording.
//! A video of another length may begin anywhere, so it gets no graph rather
//! than a wrong one (`fits`).

use crate::theme::{self, ACCENT, BAD, DIM, FAINT, SURFACE, TEXT, WARN};
use egui::{Align2, Pos2, Rect, RichText, Sense, Stroke, Vec2};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver};

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Point {
    /// Seconds of recorded data.
    pub t: f64,
    /// dB; none while the receiver had no estimate.
    pub cn_db: Option<f32>,
    /// Share of the lines since the point before without a sync pulse.
    pub lost: f32,
}

/// Something went wrong on the PC between two log entries, whatever the
/// signal was: a black bar here is not the radio's.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct Late {
    pub from: f64,
    pub to: f64,
    /// The video thread was behind, dropped its queue and started anew.
    pub restarts: u64,
    /// Lines the decoder found no room for in that queue.
    pub lines: u64,
    /// Samples that never reached the decoder (USB, or its input queue).
    pub samples: u64,
    /// Blocks missing in the recording (disk), not in the live picture.
    pub blocks: u64,
    /// Times the app went to a lighter picture to keep up.
    pub sheds: u64,
}

impl Late {
    fn any(&self) -> bool {
        self.restarts + self.lines + self.samples + self.blocks + self.sheds > 0
    }

    fn text(&self) -> String {
        [
            (self.restarts, "picture restarts"),
            (self.lines, "lines dropped"),
            (self.samples, "samples lost"),
            (self.blocks, "blocks not recorded"),
            (self.sheds, "times lighter picture"),
        ]
        .iter()
        .filter(|x| x.0 > 0)
        .map(|(n, what)| format!("{n} {what}"))
        .collect::<Vec<_>>()
        .join(", ")
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Signal {
    pub points: Vec<Point>,
    pub late: Vec<Late>,
    pub duration_s: f64,
}

/// Top of the C/N scale.
const TOP_DB: f32 = 30.0;
/// Around here the picture starts to break up (FM threshold).
const THRESHOLD_DB: f32 = 10.0;
const HEIGHT: f32 = 46.0;

/// Reads the points out of an events file. `byte_rate`: receiver 0's.
pub fn parse(events: &str, byte_rate: f64) -> Vec<Point> {
    let mut out = Vec::new();
    let mut before: Option<(f64, f64)> = None; // coasted, all lines
    for l in events.lines() {
        // Cheap test first: the file has many other events.
        if !l.contains("\"rx_stats\"") {
            continue;
        }
        let Ok(v) = serde_json::from_str::<serde_json::Value>(l) else { continue };
        if v["kind"] != "rx_stats" || v["rx"].as_u64() != Some(0) {
            continue;
        }
        let Some(byte) = v["byte"].as_f64() else { continue };
        let s = &v["stats"];
        let now = (s["coasted_lines"].as_f64().unwrap_or(0.0), s["lines_out"].as_f64().unwrap_or(0.0));
        let lost = before.map_or(0.0, |b| {
            let lines = now.1 - b.1;
            // One line per field is coasted on the best signal (262.5 lines).
            if lines > 0.0 { (((now.0 - b.0) / lines - 1.0 / 262.5).clamp(0.0, 1.0)) as f32 } else { 0.0 }
        });
        before = Some(now);
        out.push(Point { t: byte / byte_rate, cn_db: s["cn_db"].as_f64().map(|x| x as f32), lost });
    }
    out
}

/// Where the app itself fell behind, from the counters in `rx_stats` and
/// `app_stats` (they run from the app's start, so only their growth counts).
pub fn parse_late(events: &str, byte_rate: f64) -> Vec<Late> {
    /// A restart that caught up threw away at least this many queued lines
    /// (`LINE_BACKLOG` in backend/live.rs).
    const BACKLOG: u64 = 1024;
    let n = |v: &serde_json::Value| v.as_u64().unwrap_or(0);
    let mut out = Vec::new();
    let mut rx: Option<(f64, [u64; 2])> = None;
    let mut app: Option<(f64, [u64; 5])> = None;
    for l in events.lines() {
        if !l.contains("\"rx_stats\"") && !l.contains("\"app_stats\"") {
            continue;
        }
        let Ok(v) = serde_json::from_str::<serde_json::Value>(l) else { continue };
        // A counter that starts over (the view was opened again) counts from 0.
        let grown = |now: u64, was: u64| if now >= was { now - was } else { now };
        let late = if v["kind"] == "rx_stats" && v["rx"].as_u64() == Some(0) {
            let Some(byte) = v["byte"].as_f64() else { continue };
            let (t, c) = (byte / byte_rate, [n(&v["dsp_lines_dropped"]), n(&v["stats"]["lost_samples"])]);
            let Some((from, was)) = rx.replace((t, c)) else { continue };
            Late { from, to: t, lines: grown(c[0], was[0]), samples: grown(c[1], was[1]), ..Late::default() }
        } else if v["kind"] == "app_stats" {
            let Some(byte) = v["file_bytes"][0].as_f64() else { continue };
            let t = byte / byte_rate;
            let mut c = [n(&v["rec_queue_dropped"]), 0, 0, 0, 0];
            // The first view of receiver 0. `catchups` is u64::MAX in logs
            // from before it was written.
            let views = v["views"].as_array().map_or(&[][..], |a| a);
            if let Some(w) = views.iter().find(|w| w["rx"].as_array().is_some_and(|r| r.iter().any(|x| x.as_u64() == Some(0)))) {
                c = [c[0], n(&w["sheds"]), n(&w["rebuilds"]), n(&w["lost_lines"]), w["catchups"].as_u64().unwrap_or(u64::MAX)];
            }
            let Some((from, was)) = app.replace((t, c)) else { continue };
            let restarts = if c[4] == u64::MAX || was[4] == u64::MAX {
                // The other kind of rebuild (rows missing for seconds) can be
                // the radio's, so only with a whole backlog lost.
                grown(c[2], was[2]).min(grown(c[3], was[3]) / BACKLOG)
            } else {
                grown(c[4], was[4])
            };
            Late { from, to: t, restarts, blocks: grown(c[0], was[0]), sheds: grown(c[1], was[1]), ..Late::default() }
        } else {
            continue;
        };
        if late.any() {
            out.push(late);
        }
    }
    out
}

/// The signal of the recording whose sidecar this is; none for a recording
/// without `rx_stats` (older ones, and those of `openvrx-cli record`).
pub fn load(sidecar: &Path) -> Option<Signal> {
    let rec = openvrx_format::Recording::open(sidecar).ok()?;
    let rate = rec.receiver(0).ok()?.byte_rate();
    if rate <= 0.0 {
        return None;
    }
    let events = std::fs::read_to_string(rec.paths().events()).ok()?;
    let (points, late) = (parse(&events, rate), parse_late(&events, rate));
    let duration_s = rec.rx_bytes(0).ok()? as f64 / rate;
    (points.len() >= 2 && duration_s > 0.0).then_some(Signal { points, late, duration_s })
}

/// Whether the video at `video` begins where the recording `base` (its name)
/// does, as far as names and lengths tell.
pub fn fits(video: &Path, base: &str, video_s: f64, recording_s: f64) -> bool {
    let own = video.file_stem().is_some_and(|s| s.to_string_lossy() == base);
    own || (video_s - recording_s).abs() <= (0.02 * recording_s).max(1.5)
}

/// The graph of the selected recording, read on a background thread.
#[derive(Default)]
pub struct Graph {
    of: Option<PathBuf>,
    loading: Option<Receiver<Option<Signal>>>,
    signal: Option<Signal>,
}

impl Graph {
    /// The recording to show (its sidecar), none for a lone video.
    pub fn select(&mut self, sidecar: Option<&Path>) {
        if self.of.as_deref() == sidecar {
            return;
        }
        self.of = sidecar.map(Path::to_path_buf);
        self.signal = None;
        self.loading = self.of.clone().and_then(|p| {
            let (tx, rx) = mpsc::channel();
            std::thread::Builder::new()
                .name("signal-graph".into())
                .spawn(move || {
                    let _ = tx.send(load(&p));
                })
                .ok()
                .map(|_| rx)
        });
    }

    /// Draws the graph for a video `video_s` long at `pos`, when there is one
    /// that fits it. Returns (time, still dragging) when it was used.
    pub fn show(&mut self, ui: &mut egui::Ui, base: &str, video: &Path, pos: f64, video_s: f64) -> Option<(f64, bool)> {
        if let Some(rx) = &self.loading {
            match rx.try_recv() {
                Ok(s) => (self.signal, self.loading) = (s, None),
                Err(mpsc::TryRecvError::Empty) => ui.ctx().request_repaint_after(std::time::Duration::from_millis(50)),
                Err(mpsc::TryRecvError::Disconnected) => self.loading = None,
            }
        }
        let s = self.signal.as_ref()?;
        if video_s <= 0.0 || !fits(video, base, video_s, s.duration_s) {
            return None;
        }
        ui.add_space(6.0);
        let (rect, r) = ui.allocate_exact_size(Vec2::new(ui.available_width(), HEIGHT), Sense::click_and_drag());
        let p = ui.painter_at(rect);
        p.rect_filled(rect, theme::R, SURFACE);
        let x = |t: f64| rect.left() + rect.width() * (t / video_s) as f32;
        let y = |db: f32| rect.bottom() - 2.0 - (rect.height() - 4.0) * (db / TOP_DB).clamp(0.0, 1.0);
        p.hline(rect.x_range(), y(THRESHOLD_DB), Stroke::new(1.0, theme::LINE));
        for w in s.points.windows(2) {
            // The square root keeps a few lost lines visible.
            let h = (rect.height() - 4.0) * w[1].lost.sqrt();
            if h >= 1.0 {
                let bar = Rect::from_min_max(Pos2::new(x(w[0].t), rect.bottom() - 2.0 - h), Pos2::new(x(w[1].t), rect.bottom() - 2.0));
                p.rect_filled(bar, 0.0, BAD.gamma_multiply(0.45));
            }
        }
        for w in s.points.windows(2) {
            if let (Some(a), Some(b)) = (w[0].cn_db, w[1].cn_db) {
                p.line_segment([Pos2::new(x(w[0].t), y(a)), Pos2::new(x(w[1].t), y(b))], Stroke::new(1.5, ACCENT));
            }
        }
        // Along the top, away from the red bars at the bottom: the PC's own.
        for l in &s.late {
            let bar = Rect::from_min_max(Pos2::new(x(l.from), rect.top()), Pos2::new(x(l.to).max(x(l.from) + 2.0), rect.top() + 5.0));
            p.rect_filled(bar, 0.0, WARN);
        }
        p.vline(x(pos), rect.y_range(), Stroke::new(1.0, TEXT));
        let caption = if s.late.is_empty() { "C/N, lost sync" } else { "C/N, lost sync; top: the PC fell behind" };
        p.text(rect.left_bottom() + Vec2::new(6.0, -2.0), Align2::LEFT_BOTTOM, caption, theme::mono(10.0), FAINT);

        let at = |px: f32| ((px - rect.left()) / rect.width()).clamp(0.0, 1.0) as f64 * video_s;
        let used = r.interact_pointer_pos().filter(|_| r.dragged() || r.drag_stopped() || r.clicked()).map(|q| (at(q.x), r.dragged()));
        if let Some(q) = r.hover_pos() {
            let t = at(q.x);
            if let Some(n) = s.points.iter().min_by(|a, b| (a.t - t).abs().total_cmp(&(b.t - t).abs())) {
                let cn = n.cn_db.map_or("--".into(), |c| format!("{c:.1} dB"));
                let mut text = format!("{}  C/N {cn}  sync lost on {:.1} % of lines", crate::player::fmt_time(t), 100.0 * n.lost);
                for l in s.late.iter().filter(|l| (l.from..=l.to).contains(&t)) {
                    text += &format!("\nPC: {}", l.text());
                }
                r.on_hover_text_at_pointer(RichText::new(text).font(theme::mono(11.5)).color(DIM));
            }
        }
        used
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(rx: u8, byte: u64, cn: &str, coasted: u64, lines: u64) -> String {
        format!(
            r#"{{"rx":{rx},"host_ns":1,"kind":"rx_stats","byte":{byte},"stats":{{"cn_db":{cn},"coasted_lines":{coasted},"lines_out":{lines}}}}}"#
        )
    }

    #[test]
    fn points_from_events() {
        let text = [
            line(0, 0, "20.5", 1000, 100_000),
            r#"{"rx":0,"host_ns":1,"kind":"usb_gap","byte":5,"lost_bytes":2,"reason":"x"}"#.to_string(),
            line(1, 40, "3.0", 0, 0),
            line(0, 100, "null", 1060, 115_750), // one line per field: none lost
            "cut short {".to_string(),
            line(0, 200, "6.0", 8935, 131_500), // half of them
        ]
        .join("\n");
        let p = parse(&text, 100.0);
        assert_eq!(p.iter().map(|p| p.t).collect::<Vec<_>>(), [0.0, 1.0, 2.0]);
        assert_eq!(p[0].cn_db, Some(20.5));
        assert_eq!(p[1].cn_db, None);
        assert!(p[1].lost < 1e-3, "{}", p[1].lost);
        assert!((p[2].lost - 0.5).abs() < 0.01, "{}", p[2].lost);
    }

    #[test]
    fn the_pcs_own_losses_stand_apart() {
        let app = |byte: u64, lost: u64, rebuilds: u64, more: &str| {
            format!(
                r#"{{"rx":null,"kind":"app_stats","byte":null,"file_bytes":[{byte},{byte}],"rec_queue_dropped":0,"views":[{{"view":0,"rx":[0],"lost_lines":{lost},"rebuilds":{rebuilds},"sheds":0{more}}}]}}"#
            )
        };
        let old = [
            app(0, 5000, 7, ""),
            app(100, 5400, 7, ""),  // weak signal: lines lost, no restart
            app(200, 5800, 8, ""),  // rows missing for seconds: may be the radio
            app(300, 6900, 9, ""),  // a whole backlog dropped
        ]
        .join("\n");
        let l = parse_late(&old, 100.0);
        assert_eq!(l, [Late { from: 2.0, to: 3.0, restarts: 1, ..Late::default() }]);
        // Newer logs say it outright; a counter that starts over is no jump.
        let new = [app(0, 0, 3, r#","catchups":3"#), app(100, 0, 4, r#","catchups":3"#), app(200, 0, 6, r#","catchups":4"#), app(300, 0, 0, r#","catchups":0"#)].join("\n");
        assert_eq!(parse_late(&new, 100.0), [Late { from: 1.0, to: 2.0, restarts: 1, ..Late::default() }]);
        let rx = |byte: u64, dropped: u64, lost: u64| {
            format!(r#"{{"rx":0,"kind":"rx_stats","byte":{byte},"dsp_lines_dropped":{dropped},"stats":{{"lost_samples":{lost}}}}}"#)
        };
        let l = parse_late(&[rx(0, 10, 0), rx(100, 10, 8192), rx(200, 60, 8192)].join("\n"), 100.0);
        assert_eq!(l.iter().map(|l| (l.lines, l.samples)).collect::<Vec<_>>(), [(0, 8192), (50, 0)]);
        assert_eq!(l[1].text(), "50 lines dropped");
    }

    #[test]
    fn a_click_goes_to_that_moment() {
        let points = (0..=60).map(|t| Point { t: t as f64, cn_db: Some(20.0), lost: 0.1 }).collect();
        let late = vec![Late { from: 10.0, to: 11.0, restarts: 1, ..Late::default() }];
        let mut g = Graph { signal: Some(Signal { points, late, duration_s: 60.0 }), ..Graph::default() };
        let ctx = egui::Context::default();
        let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(616.0, 200.0));
        let mut used = Vec::new();
        let mut frame = |events: Vec<egui::Event>| {
            let input = egui::RawInput { screen_rect: Some(screen), events, ..Default::default() };
            let _ = ctx.run_ui(input, |ui| {
                let r = g.show(ui, "openvrx-1", Path::new("/r/openvrx-1.mp4"), 0.0, 60.0);
                used.extend(r.map(|r| (r, ui.max_rect())));
            });
        };
        let at = Pos2::new(308.0, 30.0);
        let press = |pressed| egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
        frame(vec![]);
        frame(vec![egui::Event::PointerMoved(at)]);
        frame(vec![press(true)]);
        frame(vec![press(false)]);
        let ((t, _), r) = *used.last().expect("the click was not taken");
        let want = 60.0 * ((at.x - r.left()) / r.width()) as f64;
        assert!((t - want).abs() < 0.2, "{t} {want}");
    }

    #[test]
    fn only_videos_that_start_with_the_recording() {
        let v = |s: &str| PathBuf::from(format!("/r/{s}.mp4"));
        // The app's own may be shorter or longer.
        assert!(fits(&v("openvrx-1"), "openvrx-1", 5.0, 60.0));
        assert!(fits(&v("openvrx-1-clean"), "openvrx-1", 59.5, 60.0));
        // A cut from somewhere.
        assert!(!fits(&v("openvrx-1-clean"), "openvrx-1", 20.0, 60.0));
    }
}
