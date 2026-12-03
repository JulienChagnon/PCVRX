// SPDX-License-Identifier: GPL-3.0-or-later
//! Receiver 0 of a recording as the DSP takes it: the raw words of a C5
//! receiver, or, for a Wi-Fi adapter recording (`openvrx_hw::wsdr::rec`:
//! antenna A as receiver 0, B as receiver 1), both antennas read in step,
//! each with its recorded gain undone, combined (`openvrx_dsp::twopath`) and
//! shifted to the channel as the live app does. The commands read in chunks
//! through `read` and hand each one to the DSP with `push`.

use openvrx_core::{Complex32, LineRecord};
use openvrx_dsp::twopath::{adapter_dsp_config, Shift, TwoPath, TwoPathConfig};
use openvrx_dsp::{RxDsp, RxDspConfig};
use openvrx_format::{EventKind, RawReader, Recording};
use openvrx_hw::wsdr::rec;

/// True for a recording of the Wi-Fi adapter's antennas.
pub fn is_adapter(r: &Recording) -> bool {
    r.receivers().first().is_some_and(|i| i.board == rec::BOARD[0])
}

/// `base` with the recording's sample format (and, for the adapter, its
/// polarity and stream settings).
pub fn dsp_config(r: &Recording, mut base: RxDspConfig) -> Result<RxDspConfig, String> {
    let info = r.receiver(0).map_err(|e| e.to_string())?;
    if is_adapter(r) {
        let invert = r
            .sidecar()
            .context
            .get("wifi_adapter")
            .and_then(|c| c.get("invert"))
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        return Ok(adapter_dsp_config(&base, info.sample_rate_hz, invert));
    }
    base.sample_format = info.sample_format.clone();
    Ok(base)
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
            comb: (paths == 2).then(|| TwoPath::new(fs, TwoPathConfig::default())),
            shift: Shift::default(),
            bytes: [Vec::new(), Vec::new()],
            iq: [Vec::new(), Vec::new()],
            out: Vec::new(),
            gap: 0,
        }))))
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
                    a.gap = 0;
                }
                dsp.push_iq(&a.out, host_ns, lines);
            }
        }
    }
}

impl Adapter {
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
            (None, Some(c)) => c.process(&self.iq[0], &self.iq[1], &mut self.out),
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
    /// bank `gap` lost. `paths` 1 keeps antenna A only.
    fn write_recording(base: &Path, paths: usize, gap: u64) -> PathBuf {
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
            if bank == gap {
                continue;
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
            let p = write_recording(&dir.join(format!("p{paths}")), paths, 300);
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
}
