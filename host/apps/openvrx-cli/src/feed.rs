// SPDX-License-Identifier: GPL-3.0-or-later
//! Receiver 0 of a recording as the DSP takes it: the raw words of a C5
//! receiver, or, for a Wi-Fi adapter recording (`openvrx_hw::wsdr::rec`:
//! antenna A as receiver 0, B as receiver 1), both antennas read in step,
//! each with its recorded gain undone, combined (`openvrx_dsp::twopath`) and
//! shifted to the channel as the live app does. The commands read in chunks
//! through `read` and hand each one to the DSP with `push`.

use openvrx_core::{Complex32, LineRecord};
use openvrx_dsp::twopath::{adapter_dsp_config, live_adapter_dsp_config, Shift, TwoPath, TwoPathConfig};
use openvrx_dsp::{RxDsp, RxDspConfig};
use openvrx_format::{EventKind, RawReader, Recording};
use openvrx_hw::wsdr::rec;

/// True for a recording of the Wi-Fi adapter's antennas.
pub fn is_adapter(r: &Recording) -> bool {
    r.receivers().first().is_some_and(|i| i.board == rec::BOARD[0])
}

/// `base` with the recording's sample format (and, for the adapter, its
/// polarity and the live app's settings for it). OPENVRX_DSP_JSON is merged
/// last and wins.
pub fn dsp_config(r: &Recording, base: RxDspConfig) -> Result<RxDspConfig, String> {
    let c = dsp_config_inner(r, base)?;
    json_patch(c)
}

/// OPENVRX_DSP_JSON='{"channel_filter":{"adaptive":false}}': a JSON object
/// merged into the DSP configuration (objects key by key, anything else
/// replaced), for tuning runs without a rebuild.
fn json_patch(c: RxDspConfig) -> Result<RxDspConfig, String> {
    let Ok(s) = std::env::var("OPENVRX_DSP_JSON") else {
        return Ok(c);
    };
    fn merge(a: &mut serde_json::Value, b: serde_json::Value) {
        match (a, b) {
            (serde_json::Value::Object(a), serde_json::Value::Object(b)) => {
                for (k, v) in b {
                    merge(a.entry(k).or_insert(serde_json::Value::Null), v);
                }
            }
            (a, b) => *a = b,
        }
    }
    let patch: serde_json::Value = serde_json::from_str(&s).map_err(|e| format!("OPENVRX_DSP_JSON: {e}"))?;
    let mut v = serde_json::to_value(&c).map_err(|e| e.to_string())?;
    merge(&mut v, patch);
    serde_json::from_value(v).map_err(|e| format!("OPENVRX_DSP_JSON: {e}"))
}

fn dsp_config_inner(r: &Recording, mut base: RxDspConfig) -> Result<RxDspConfig, String> {
    let info = r.receiver(0).map_err(|e| e.to_string())?;
    if is_adapter(r) {
        let invert = r
            .sidecar()
            .context
            .get("wifi_adapter")
            .and_then(|c| c.get("invert"))
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        // OPENVRX_ADAPTER_DSP=live|plain: the live app's settings for the
        // adapter, or only its sample format (what these tools did before
        // 2026-12-23), to repeat older results.
        let plain = match std::env::var("OPENVRX_ADAPTER_DSP").as_deref() {
            Err(std::env::VarError::NotPresent) | Ok("live") => false,
            Ok("plain") => true,
            other => return Err(format!("OPENVRX_ADAPTER_DSP: live or plain, not {other:?}")),
        };
        let of = if plain { adapter_dsp_config } else { live_adapter_dsp_config };
        return Ok(of(&base, info.sample_rate_hz, invert));
    }
    base.sample_format = info.sample_format.clone();
    Ok(base)
}

/// Where a decode begins: at `at_s` seconds of recorded data, with the
/// decoder started `run_in_s` earlier so that it has settled by then.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct Start {
    pub at_s: f64,
    pub run_in_s: f64,
}

impl Start {
    /// Enough for sync, levels, colour and the filters' memory to settle.
    pub const RUN_IN_S: f64 = 1.0;

    /// From `s` seconds on, with the usual run-in.
    pub fn at(s: f64) -> Result<Start, String> {
        if !(s.is_finite() && s >= 0.0) {
            return Err(format!("start {s}: seconds from the start of the recording, 0 or more"));
        }
        Ok(Start { at_s: s, run_in_s: Start::RUN_IN_S })
    }
}

/// Times of decoded lines and fields in seconds of recorded data: the place
/// in receiver 0's file over its data rate. Samples lost before they reached
/// the file do not count, so a time always finds its bytes again.
pub struct Clock {
    /// Where the feed began.
    pub from_s: f64,
    fs: f64,
    /// Newest fields: number, time of the first line seen.
    fields: std::collections::VecDeque<(u64, f64)>,
}

impl Clock {
    pub fn line(&mut self, l: &LineRecord, feed: &Feed) -> f64 {
        let t = self.from_s + (l.src_position - feed.lost_samples() as f64) / self.fs;
        if self.fields.back().is_none_or(|f| f.0 != l.field_seq) {
            // More than any filter or deinterlacer holds back.
            if self.fields.len() == 16 {
                self.fields.pop_front();
            }
            self.fields.push_back((l.field_seq, t));
        }
        t
    }

    /// Start of field `seq` (`Frame::meta.field_seq`), one of the newest.
    pub fn field(&self, seq: u64) -> f64 {
        let f = self.fields.iter().rev().find(|f| f.0 == seq).or(self.fields.back());
        f.map_or(self.from_s, |f| f.1)
    }
}

pub struct Feed(Kind);

enum Kind {
    Raw { r: RawReader, buf: Vec<u8>, n: usize },
    Adapter(Box<Adapter>),
}

enum Mark {
    Gain(usize, f32),
    Shift(f64),
    /// Bytes lost per antenna.
    Gap(u64),
}

struct Adapter {
    readers: Vec<RawReader>,
    /// File byte (the same in both files).
    pos: u64,
    len: u64,
    block: usize,
    /// (file byte, what starts there), in order.
    marks: Vec<(u64, Mark)>,
    next_mark: usize,
    gain: [f32; 2],
    shift_hz: f64,
    fs: f64,
    comb: Option<TwoPath>,
    shift: Shift,
    bytes: [Vec<u8>; 2],
    iq: [Vec<Complex32>; 2],
    out: Vec<Complex32>,
    /// Samples lost before the chunk in hand.
    gap: u64,
    /// Samples lost in all the chunks handed on.
    lost: u64,
}

/// Reads `buf.len()` bytes unless the file ends first.
fn read_full(r: &mut RawReader, buf: &mut [u8]) -> Result<usize, String> {
    let mut got = 0;
    while got < buf.len() {
        let n = r.read(&mut buf[got..]).map_err(|e| e.to_string())?;
        if n == 0 {
            break;
        }
        got += n;
    }
    Ok(got)
}

impl Feed {
    /// Chunks of about `block` bytes of receiver 0.
    pub fn open(r: &Recording, block: usize) -> Result<Feed, String> {
        if !is_adapter(r) {
            let raw = r.raw_reader(0).map_err(|e| e.to_string())?;
            return Ok(Feed(Kind::Raw { r: raw, buf: vec![0; block], n: 0 }));
        }
        let paths = r.receivers().iter().filter(|i| i.board == rec::BOARD[1]).count() + 1;
        let readers: Vec<RawReader> =
            (0..paths as u8).map(|k| r.raw_reader(k).map_err(|e| e.to_string())).collect::<Result<_, _>>()?;
        let len = readers.iter().map(|x| x.len_bytes()).min().unwrap_or(0);
        let mut marks = Vec::new();
        for k in 0..paths {
            for e in r.events().for_rx(k as u8) {
                let Some(at) = e.byte else { continue };
                match &e.kind {
                    EventKind::Other { kind, fields } if kind == rec::SCALE_EVENT => {
                        if let Some(g) = fields.get("gain").and_then(|v| v.as_f64()) {
                            marks.push((at, Mark::Gain(k, g as f32)));
                        }
                    }
                    EventKind::Other { kind, fields } if kind == rec::SHIFT_EVENT && k == 0 => {
                        if let Some(h) = fields.get("hz").and_then(|v| v.as_f64()) {
                            marks.push((at, Mark::Shift(h)));
                        }
                    }
                    // Both antennas lost the same banks: count antenna A's.
                    EventKind::UsbGap { lost_bytes, .. } if k == 0 => marks.push((at, Mark::Gap(*lost_bytes))),
                    _ => {}
                }
            }
        }
        marks.sort_by_key(|m| m.0);
        let fs = r.receiver(0).map_err(|e| e.to_string())?.sample_rate_hz;
        Ok(Feed(Kind::Adapter(Box::new(Adapter {
            readers,
            pos: 0,
            len,
            block: block & !1,
            marks,
            next_mark: 0,
            gain: [1.0; 2],
            shift_hz: 0.0,
            fs,
            comb: (paths == 2).then(|| {
                // OPENVRX_COMBINER=mrc|null: maximal ratio, or weights that null
                // the noise both antennas share (twopath `null_common`).
                let mut cfg = TwoPathConfig::default();
                match std::env::var("OPENVRX_COMBINER").as_deref() {
                    Ok("null") => cfg.null_common = true,
                    Ok("mrc") => cfg.null_common = false,
                    _ => {}
                }
                // OPENVRX_TWOPATH="alpha=0.1,block_us=25.6,noise_blocks=256": tuning runs.
                if let Ok(s) = std::env::var("OPENVRX_TWOPATH") {
                    for kv in s.split(',').filter(|kv| !kv.is_empty()) {
                        let (k, v) = kv.split_once('=').unwrap_or((kv, ""));
                        let Ok(v) = v.parse::<f64>() else {
                            eprintln!("OPENVRX_TWOPATH: bad value in {kv:?}");
                            continue;
                        };
                        match k {
                            "alpha" => cfg.alpha = v,
                            "block_us" => cfg.block_s = v * 1e-6,
                            "noise_blocks" => cfg.noise_blocks = v,
                            _ => eprintln!("OPENVRX_TWOPATH: unknown key {k:?}"),
                        }
                    }
                }
                TwoPath::new(fs, cfg)
            }),
            shift: Shift::default(),
            bytes: [Vec::new(), Vec::new()],
            iq: [Vec::new(), Vec::new()],
            out: Vec::new(),
            gap: 0,
            lost: 0,
        }))))
    }

    /// As `open`, ready to read at `start` minus its run-in, with the clock
    /// for the lines that come out.
    pub fn open_from(r: &Recording, block: usize, start: Start) -> Result<(Feed, Clock), String> {
        let info = r.receiver(0).map_err(|e| e.to_string())?;
        let rate = info.byte_rate();
        let length = r.rx_bytes(0).map_err(|e| e.to_string())? as f64 / rate;
        if start.at_s > 0.0 && start.at_s >= length {
            return Err(format!("start {} s: the recording is {length:.2} s long", start.at_s));
        }
        let mut feed = Feed::open(r, block)?;
        let from = (start.at_s - start.run_in_s).max(0.0);
        let at = if from > 0.0 { feed.seek((from * rate) as u64)? } else { 0 };
        let fs = rate / info.word_bytes().max(1) as f64;
        Ok((feed, Clock { from_s: at as f64 / rate, fs, fields: Default::default() }))
    }

    /// Goes to byte `at` of receiver 0 (rounded down to a whole word, at most
    /// the end) before the first `read`; returns where it is. The gains and
    /// the channel shift logged before it are in force there; gaps before it
    /// are not reported.
    pub fn seek(&mut self, at: u64) -> Result<u64, String> {
        match &mut self.0 {
            Kind::Raw { r, .. } => r.seek_byte(at).map_err(|e| e.to_string()),
            Kind::Adapter(a) => a.seek(at),
        }
    }

    /// Samples reported to the DSP as lost so far: its line positions count
    /// them, the file does not hold them.
    pub fn lost_samples(&self) -> u64 {
        match &self.0 {
            Kind::Raw { .. } => 0,
            Kind::Adapter(a) => a.lost,
        }
    }

    /// Reads the next chunk. Returns the bytes of receiver 0 it covers (0 at
    /// the end).
    pub fn read(&mut self) -> Result<usize, String> {
        self.read_up_to(usize::MAX)
    }

    /// As `read`, at most `max` bytes of receiver 0.
    pub fn read_up_to(&mut self, max: usize) -> Result<usize, String> {
        match &mut self.0 {
            Kind::Raw { r, buf, n } => {
                let m = buf.len().min(max);
                *n = r.read(&mut buf[..m]).map_err(|e| e.to_string())?;
                Ok(*n)
            }
            Kind::Adapter(a) => a.read(max),
        }
    }

    /// Hands the chunk read last to the DSP.
    pub fn push(&mut self, dsp: &mut RxDsp, host_ns: u64, lines: &mut Vec<LineRecord>) {
        match &mut self.0 {
            Kind::Raw { buf, n, .. } => dsp.push_bytes(&buf[..*n], host_ns, lines),
            Kind::Adapter(a) => {
                if a.gap > 0 {
                    dsp.mark_gap(a.gap);
                    a.lost += a.gap;
                    a.gap = 0;
                }
                dsp.push_iq(&a.out, host_ns, lines);
            }
        }
    }
}

impl Adapter {
    fn seek(&mut self, at: u64) -> Result<u64, String> {
        let at = at.min(self.len) & !1;
        for r in &mut self.readers {
            r.seek_byte(at).map_err(|e| e.to_string())?;
        }
        self.pos = at;
        // The state at `at`; what is logged on that very byte is left to `read`.
        self.next_mark = self.marks.partition_point(|m| m.0 < at);
        for (_, m) in &self.marks[..self.next_mark] {
            match *m {
                Mark::Gain(k, g) => self.gain[k] = g,
                Mark::Shift(h) => self.shift_hz = h,
                Mark::Gap(_) => {}
            }
        }
        Ok(at)
    }

    fn read(&mut self, max: usize) -> Result<usize, String> {
        // What starts here: gains, shift, a gap before this byte.
        while let Some((at, m)) = self.marks.get(self.next_mark) {
            if *at > self.pos {
                break;
            }
            match *m {
                Mark::Gain(k, g) => self.gain[k] = g,
                Mark::Shift(h) => self.shift_hz = h,
                Mark::Gap(lost) => {
                    self.gap += lost / 2;
                    if let Some(c) = self.comb.as_mut() {
                        c.gap();
                    }
                }
            }
            self.next_mark += 1;
        }
        let until = self.marks.get(self.next_mark).map_or(self.len, |m| m.0.min(self.len));
        let take = ((until.saturating_sub(self.pos)) as usize).min(self.block).min(max) & !1;
        if take == 0 {
            // The end, or a caller limit under one word.
            return Ok(0);
        }
        let n = self.readers.len();
        let mut got = take;
        for k in 0..n {
            self.bytes[k].resize(take, 0);
            got = got.min(read_full(&mut self.readers[k], &mut self.bytes[k])?);
        }
        got &= !1;
        if got == 0 {
            return Ok(0);
        }
        for k in 0..n {
            self.iq[k].clear();
            rec::decode(&self.bytes[k][..got], self.gain[k], &mut self.iq[k]);
        }
        // OPENVRX_ANTENNA=a|b: one antenna alone (diversity comparisons).
        let pick = match std::env::var("OPENVRX_ANTENNA").as_deref() {
            Ok("a") => Some(0),
            Ok("b") if n == 2 => Some(1),
            _ => None,
        };
        match (pick, self.comb.as_mut()) {
            (Some(k), _) => {
                self.out.clear();
                self.out.extend_from_slice(&self.iq[k]);
            }
            (None, Some(c)) => {
                c.set_channel_hz(self.shift_hz);
                c.process(&self.iq[0], &self.iq[1], &mut self.out)
            }
            (None, None) => {
                self.out.clear();
                self.out.extend_from_slice(&self.iq[0]);
            }
        }
        self.shift.run(&mut self.out, self.shift_hz, self.fs);
        self.pos += got as u64;
        Ok(got)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openvrx_core::{LanePreset, RawBlock, SampleFormat};
    use openvrx_dsp::testsig::{Rng, SigGen, SigSpec};
    use openvrx_format::{Event, ReceiverInfo, RecordingSource, RecordingWriter, Sidecar, WriterOptions};
    use std::path::{Path, PathBuf};

    /// A Wi-Fi adapter recording as the app writes it: FM video on two
    /// antennas (B 4 dB weaker, turned 1 rad, 2.5 samples early, own
    /// noise), 1.25 MHz off the adapter's centre, 0.5 s at 20 MS/s, with
    /// bank `gap` lost. `paths` 1 keeps antenna A only. `gains`: from each
    /// (bank, dB) on, the adapter's gain relative to the start, logged and
    /// with the 8-bit scale set anew, as the app does.
    fn write_recording(base: &Path, paths: usize, gap: u64, gains: &[(u64, f32)]) -> PathBuf {
        let (fs, shift, n) = (20e6, 1.25e6, 8192usize);
        let mut gen = SigGen::new(SigSpec {
            sample_format: SampleFormat::from_preset(LanePreset::I8Q8, 6),
            blank_hz: shift - 1.0e6,
            ..SigSpec::default()
        });
        let infos = (0..paths)
            .map(|k| {
                let mut i = ReceiverInfo::new(k as u8, SampleFormat::from_preset(LanePreset::I8Q8, 12));
                i.board = rec::BOARD[k].into();
                i
            })
            .collect();
        let mut w =
            RecordingWriter::create(base, Sidecar::new(RecordingSource::Hardware, infos), WriterOptions::default())
                .unwrap();
        let path = w.paths().sidecar();
        let mut qz: [rec::Quantizer; 2] = Default::default();
        let (mut ra, mut rb) = (Rng::new(3), Rng::new(4));
        let sigma = 150.0 / 10f64.powf(6.0 / 20.0) / std::f64::consts::SQRT_2;
        let rot = Complex32::from_polar(0.63, 1.0);
        let mut x2: Vec<Complex32> = Vec::new();
        let grab = |gen: &mut SigGen, x2: &mut Vec<Complex32>, m: usize| {
            let c = gen.next(m);
            x2.extend(c.clean_re.iter().zip(&c.clean_im).map(|(&r, &i)| Complex32::new(r, i)));
        };
        grab(&mut gen, &mut x2, 64);
        for bank in 0..(0.5 * fs / n as f64) as u64 {
            grab(&mut gen, &mut x2, 2 * n);
            let mut ant = [Vec::with_capacity(n), Vec::with_capacity(n)];
            for k in 0..n {
                let g = |r: &mut Rng| Complex32::new((r.gauss() * sigma) as f32, (r.gauss() * sigma) as f32);
                ant[0].push(x2[2 * k + 32] * 150.0 + g(&mut ra));
                ant[1].push(x2[2 * k + 32 + 5] * rot * 150.0 + g(&mut rb));
            }
            x2.drain(..2 * n);
            let db = gains.iter().rev().find(|g| g.0 <= bank).map_or(0.0, |g| g.1);
            ant.iter_mut().flatten().for_each(|z| *z *= 10f32.powf(db / 20.0));
            if bank == gap {
                continue;
            }
            if gains.iter().any(|g| g.0 == bank) {
                let mut f = serde_json::Map::new();
                f.insert("db".into(), serde_json::json!(30.4 + db));
                let at = w.bytes_written(0);
                w.log_event(&Event::new(Some(0), 0, Some(at), EventKind::Other { kind: rec::GAIN_EVENT.into(), fields: f }))
                    .unwrap();
                qz.iter_mut().for_each(rec::Quantizer::reset);
            }
            if bank == 0 {
                let mut f = serde_json::Map::new();
                f.insert("hz".into(), serde_json::json!(shift));
                w.log_event(&Event::new(Some(0), 0, Some(0), EventKind::Other { kind: rec::SHIFT_EVENT.into(), fields: f }))
                    .unwrap();
            }
            for k in 0..paths {
                let mut data = Vec::new();
                if let Some(g) = qz[k].push(&ant[k], &mut data) {
                    let mut f = serde_json::Map::new();
                    f.insert("gain".into(), serde_json::json!(g));
                    let at = w.bytes_written(k as u8);
                    w.log_event(&Event::new(
                        Some(k as u8),
                        0,
                        Some(at),
                        EventKind::Other { kind: rec::SCALE_EVENT.into(), fields: f },
                    ))
                    .unwrap();
                }
                w.write_block(&RawBlock { rx: k as u8, seq: bank, first_byte: bank * 2 * n as u64, host_ns: 0, data })
                    .unwrap();
            }
        }
        w.close().unwrap();
        path
    }

    #[test]
    fn adapter_recordings_replay_combined_through_the_commands_path() {
        let dir = std::env::temp_dir().join(format!("openvrx-feed-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut cn = Vec::new();
        for paths in [1, 2] {
            let p = write_recording(&dir.join(format!("p{paths}")), paths, 300, &[]);
            let r = Recording::open(&p).unwrap();
            assert!(is_adapter(&r));
            let mut frames = 0;
            let (lines, st) = crate::walk_frames(&r, false, openvrx_dsp::DemodKind::Polar, "raw", None, |_| {
                frames += 1;
                Ok(true)
            })
            .unwrap();
            eprintln!("{paths} antenna(s): {lines} lines, {frames} frames, lock {:?}, C/N {:.1} dB", st.lock, st.cn_db);
            assert_eq!(st.lock, openvrx_dsp::LockState::Locked);
            assert!(lines > 7000 && frames > 20, "{lines} lines, {frames} frames");
            cn.push(st.cn_db);
        }
        std::fs::remove_dir_all(&dir).ok();
        assert!(cn[1] > cn[0] + 1.0, "combined {} vs A {}", cn[1], cn[0]);
    }

    /// An adapter recording gets the live app's decoder settings, one of a
    /// C5 receiver only its sample format, at the same rate.
    #[test]
    fn decoder_settings_go_by_the_recording() {
        let dir = std::env::temp_dir().join(format!("openvrx-feed-config-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let config = |board: &str| {
            let mut i = ReceiverInfo::new(0, SampleFormat::from_preset(LanePreset::I8Q8, 6));
            i.board = board.into();
            let w = RecordingWriter::create(
                &dir.join(format!("c-{}", board.len())),
                Sidecar::new(RecordingSource::Hardware, vec![i]),
                WriterOptions::default(),
            )
            .unwrap();
            let path = w.paths().sidecar();
            w.close().unwrap();
            dsp_config(&Recording::open(&path).unwrap(), RxDspConfig::default()).unwrap()
        };
        let (adapter, c5) = (config(rec::BOARD[0]), config("xiao"));
        std::fs::remove_dir_all(&dir).ok();
        let base = RxDspConfig::default();
        assert_eq!(adapter, live_adapter_dsp_config(&base, 40e6, false));
        assert_ne!(adapter.channel_filter, base.channel_filter);
        assert_eq!(c5, RxDspConfig { sample_format: SampleFormat::from_preset(LanePreset::I8Q8, 6), ..base });
    }

    /// Decoding from the middle: the gain, scale and shift in force there are
    /// found again, a gap before it does not move the times, and the fields
    /// carry the times of a decode from the start.
    #[test]
    fn adapter_recordings_decode_from_the_middle() {
        let dir = std::env::temp_dir().join(format!("openvrx-feed-seek-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = write_recording(&dir.join("s"), 2, 100, &[(200, -11.4)]);
        let r = Recording::open(&p).unwrap();
        let times = |start: f64, run_in: f64| {
            let mut t = Vec::new();
            let (_, st) = crate::walk_frames_from(
                &r,
                Start { at_s: start, run_in_s: run_in },
                false,
                openvrx_dsp::DemodKind::Polar,
                "raw",
                None,
                |_, at| {
                    if at >= start {
                        t.push(at);
                    }
                    Ok(true)
                },
            )
            .unwrap();
            (t, st)
        };
        let (all, a) = times(0.0, 0.0);
        let (part, b) = times(0.35, 0.1);
        std::fs::remove_dir_all(&dir).ok();
        assert_eq!(b.lock, openvrx_dsp::LockState::Locked);
        assert!((a.cn_db - b.cn_db).abs() < 0.7, "C/N {} vs {}", a.cn_db, b.cn_db);
        let all: Vec<f64> = all.into_iter().filter(|&t| t >= 0.35).collect();
        assert_eq!(all.len(), part.len());
        assert!(all.len() > 6);
        for (x, y) in all.iter().zip(&part) {
            assert!((x - y).abs() < 1e-5, "field at {x} s in the whole decode, {y} s from the middle");
        }
    }

    /// The app's gain loop at work while recording: the largest step down
    /// it makes and two steps back up. Offline decoding keeps its lock and
    /// loses no more than a few lines against the same signal at one gain.
    #[test]
    fn adapter_recordings_with_gain_changes_replay() {
        let dir = std::env::temp_dir().join(format!("openvrx-feed-gain-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let steps = [(400, -22.8), (600, -11.4), (900, -3.8)];
        let mut got = Vec::new();
        for (name, gains) in [("fixed", &[][..]), ("moved", &steps[..])] {
            let p = write_recording(&dir.join(name), 2, u64::MAX, gains);
            let r = Recording::open(&p).unwrap();
            let logged = r.events().for_rx(0).filter(|e| e.kind.name() == rec::GAIN_EVENT).count();
            assert_eq!(logged, gains.len());
            let mut frames = 0;
            let (lines, st) = crate::walk_frames(&r, false, openvrx_dsp::DemodKind::Polar, "raw", None, |_| {
                frames += 1;
                Ok(true)
            })
            .unwrap();
            eprintln!("{name}: {lines} lines, {frames} frames, lock {:?}, C/N {:.1} dB", st.lock, st.cn_db);
            assert_eq!(st.lock, openvrx_dsp::LockState::Locked);
            got.push((lines, frames, st.cn_db));
        }
        std::fs::remove_dir_all(&dir).ok();
        let (fixed, moved) = (got[0], got[1]);
        assert!(moved.0 + 10 >= fixed.0, "lines {} vs {}", moved.0, fixed.0);
        assert!(moved.1 + 1 >= fixed.1, "frames {} vs {}", moved.1, fixed.1);
        assert!((moved.2 - fixed.2).abs() < 0.7, "C/N {} vs {}", moved.2, fixed.2);
    }
}
