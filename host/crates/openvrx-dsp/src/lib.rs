// SPDX-License-Identifier: GPL-3.0-or-later
//! OpenVRX per-receiver DSP: raw FX2 bytes to time-base-corrected
//! [`LineRecord`]s on the standard's line-locked grid.
//!
//! ```text
//! bytes -> unpack (LUT) -> DC + I/Q correction -> NCO (fine AFC)
//!       -> channel FIR (adaptive) -> FM demodulator -> click/wrap repair
//!       -> de-emphasis -> video low-pass -> sync/flywheel/TBC -> LineRecord
//!                 \-> spectrum tap, raw stats, glitch counter, C/N
//! ```
//!
//! Every stage has a fixed integer delay; the chain compensates them so
//! history index `j` of the video is input sample `j` (the discriminator's
//! inherent half sample is accounted for in `LineRecord::src_position`).
//!
//! Throughput: the hot loops are plain fixed-width lane loops compiled for
//! AVX2+FMA as well as the baseline target (see [`simd`]), and the chain is
//! split after the click repair so the video low-pass and the sync/TBC run
//! on a second thread, overlapped with the front half of the next block
//! (see [`RxDsp`]).
//!
//! Other public pieces: [`probe`] (sampling-phase lottery probe),
//! [`predetect`] (pre-detection diversity combining of complex I/Q from
//! several receivers), [`frontend::FrontEnd`] (unpack-side corrections
//! usable on their own), [`meter`] (a short reading of one channel for a
//! band scan), and `testsig` (synthetic signals, behind the `testsig`
//! feature).

// DSP loops index several arrays in step; explicit indices read better.
#![allow(clippy::needless_range_loop)]

#[macro_use]
pub mod simd;
pub mod channel;
pub mod clicks;
pub mod cn;
pub mod config;
pub mod demod;
pub mod fastmath;
pub mod filters;
pub mod frontend;
pub mod meter;
pub mod predetect;
pub mod probe;
pub mod spectrum;
pub mod subcarrier;
pub mod sync;
#[cfg(any(test, feature = "testsig"))]
pub mod testsig;
pub mod twopath;
pub mod unpack;
pub mod vmath;

#[cfg(test)]
mod tests;

pub use config::*;
pub use sync::LockState;

use channel::{ChannelFilter, Follow, Nco};
use clicks::ClickRepair;
use demod::{ChannelState, Demod};
use filters::{design_lowpass, first_order_shelf, kaiser_beta, kaiser_len, Biquad, SymFir};
use frontend::FrontEnd;
use openvrx_core::lanes::LaneEncoding;
use openvrx_core::{damage, Complex32, DemodChunk, LineRecord, RxId, VideoStandard};
use serde::{Deserialize, Serialize};
use spectrum::SpectrumTap;
use std::collections::VecDeque;
use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};
use sync::{LineCtx, Tbc};

/// Control events the DSP needs to know about.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum RxEvent {
    /// A gain change was commanded (the step is located in the data).
    GainChanged { index: u16 },
    /// The C5 was retuned. The same channel with a different offset is an
    /// AFC correction and moves the carrier by the offset difference.
    Retuned { mhz: u32, offset_khz: i32 },
    /// The sampling clock was slipped (timing jumps by a few samples).
    Slipped { count: u32 },
    /// The radio was reset: start over.
    Reset,
}

/// Receiver statistics for the control loops and the OSD.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RxStats {
    pub rx: RxId,
    pub sample_rate_hz: f64,
    pub samples_processed: u64,
    pub bytes_processed: u64,
    /// Raw I/Q RMS per component (DC removed), 10-bit units.
    pub i_rms: f32,
    pub q_rms: f32,
    pub i_dc: f32,
    pub q_dc: f32,
    pub clip_pct: f32,
    pub iq_gain_db: f32,
    pub iq_phase_deg: f32,
    pub power_db: f32,
    /// Envelope C/N per capture bandwidth (dB), NaN for angle-only lanes.
    pub cn_db: f32,
    /// Blanking (back porch) frequency relative to the tuned centre, Hz
    /// (NaN before sync; then the mean frequency is the best estimate).
    pub carrier_offset_hz: f32,
    /// Mean demodulated frequency relative to the tuned centre, Hz.
    pub mean_freq_hz: f32,
    /// Digital shift applied by the NCO, Hz.
    pub nco_shift_hz: f32,
    /// Sync tip to peak white in units of 6.7 MHz (VTX deviation scale).
    pub deviation_scale: f32,
    pub lock: LockState,
    pub standard: Option<VideoStandard>,
    pub line_rate_hz: f64,
    pub field_rate_hz: f64,
    pub clicks_per_s: f32,
    /// Off-ring sampling glitches per million samples (NaN when the carrier
    /// is too weak to judge).
    pub glitch_ppm: f32,
    pub wraps: u64,
    pub lines_out: u64,
    pub relocks: u64,
    pub coasted_lines: u64,
    pub gaps: u64,
    pub lost_samples: u64,
    pub gain_steps: u64,
    pub demod: DemodKind,
    pub channel_cutoff_hz: f32,
    /// Processing time over real time of the processed samples.
    pub load: f32,
    /// Mean processing time per input sample of each stage in [`STAGES`]
    /// since the chain started (ns).
    pub stage_ns: Vec<f32>,
}

dispatch! {
    /// out[k] = (d[k] * k_hz + shift) in Hz.
    fn to_hz(d: &[f32], k_hz: f64, shift: f64, out: &mut [f32]) {
        for (o, &x) in out.iter_mut().zip(d) {
            *o = (x as f64 * k_hz + shift) as f32;
        }
    }
}

dispatch! {
    /// out[k] = |z[k]|^2.
    fn power(re: &[f32], im: &[f32], out: &mut [f32]) {
        for ((o, &x), &y) in out.iter_mut().zip(re).zip(im) {
            *o = x * x + y * y;
        }
    }
}

dispatch! {
    /// Real and imaginary parts apart.
    fn split_iq(iq: &[Complex32], re: &mut [f32], im: &mut [f32]) {
        for ((z, r), i) in iq.iter().zip(re).zip(im) {
            (*r, *i) = (z.re, z.im);
        }
    }
}

/// Simple FIFO delay line with a fixed delay.
#[derive(Clone, Debug)]
struct Delay<T: Copy> {
    buf: Vec<T>,
    delay: usize,
}

impl<T: Copy> Delay<T> {
    fn new(delay: usize, fill: T) -> Self {
        Delay {
            buf: vec![fill; delay],
            delay,
        }
    }

    fn run(&mut self, input: &[T], out: &mut Vec<T>) {
        out.clear();
        let n = input.len();
        if n >= self.delay {
            // One copy of the block: the held tail, then the input head.
            out.extend_from_slice(&self.buf);
            out.extend_from_slice(&input[..n - self.delay]);
            self.buf.clear();
            self.buf.extend_from_slice(&input[n - self.delay..]);
        } else {
            self.buf.extend_from_slice(input);
            out.extend_from_slice(&self.buf[..n]);
            self.buf.drain(..n);
        }
        debug_assert_eq!(self.buf.len(), self.delay);
    }
}

/// Click-repaired frequency of one block on its way to the back half
/// (video low-pass and sync/TBC), with everything the back half needs.
#[derive(Default)]
struct Mid {
    /// Input index of the block's first sample.
    start: u64,
    /// Frequency in Hz (NCO shift added back), delayed by `d_pre + d_clicks`.
    hz: Vec<f32>,
    /// Damage aligned with `hz`.
    dmg: Vec<u8>,
    /// Raw |z|^2 and clip flags of the block (undelayed).
    env: Vec<f32>,
    clip: Vec<u8>,
    /// |z| aligned with `hz`, only while the video tap is on.
    mag_c: Option<Vec<f32>>,
    /// Total chain delay and the restart point (warm-up marking).
    total: usize,
    seg_start: u64,
    /// Gain steps and clicks (aligned input indices) found in this block.
    steps: Vec<u64>,
    clicks: Vec<u64>,
    colour: ColourBlock,
    /// The colour thread has this block's `colour`.
    colour_sent: bool,
    host_ns: u64,
    /// Smoothed C/N (dB) when the block was demodulated (C/N-dependent video low-pass).
    cn_db: f32,
    /// For the middle stage; what it gives back is in `told`.
    todo: bool,
    ask: Ask,
    told: Told,
}

/// What the front half leaves for the middle stage of a block.
#[derive(Default)]
struct Ask {
    /// The channel filter's output, when the follower demodulates it.
    re: Vec<f32>,
    im: Vec<f32>,
    /// `d` is the demodulated block (rad per sample) and `envd` its |z|^2.
    /// Otherwise `d` is what the follower starts from.
    demodulated: bool,
    d: Vec<f32>,
    envd: Vec<f32>,
    /// Mean input power, C/N and the channel filter's share of the noise.
    p_raw: f64,
    cn_lin: f64,
    nfrac: f64,
    /// The last lines known, and the NCO shift of this block.
    snap: Option<TbcSnap>,
    shift: f64,
    /// NCO shift at the first output sample, where it changes, and to what.
    shifts: (f64, usize, f64),
    d_pre: usize,
    d_clicks: usize,
}

/// What the middle stage measured on a block.
#[derive(Default)]
struct Told {
    mean_rad: f64,
    clicks: u64,
    wraps: u64,
    /// Demodulator, click repair, scaling.
    ns: [u64; 3],
}

/// Middle stage of the chain: the filter that follows the carrier, click
/// repair and the scaling to Hz.
struct Middle {
    rx: RxId,
    fs: f64,
    follow: Option<Follow>,
    colour: Option<ColourStage>,
    clicks: ClickRepair,
    margin_ire: Option<f32>,
    mag_delay_c: Delay<f32>,
    d2: Vec<f32>,
    tmp_f: Vec<f32>,
    tap: Option<TapPoint>,
    tap_buf: Option<DemodChunk>,
}

/// Lowest and highest legal video frequency (sync tip, peak white) after an
/// NCO at `shift`, while locked.
fn level_range(snap: &TbcSnap, shift: f64) -> Option<(f64, f64)> {
    let (tip, blank) = snap.levels.filter(|_| snap.levels_hold)?;
    let sync = -(snap.standard?.params().sync_ire as f64);
    let white = blank + (blank - tip) * 100.0 / sync;
    Some((tip.min(white) - shift, tip.max(white) - shift))
}

impl Middle {
    fn process(&mut self, mid: &mut Mid) {
        let mut clock = Instant::now();
        let mut lap = |ns: &mut u64| {
            let now = Instant::now();
            *ns = (now - clock).as_nanos() as u64;
            clock = now;
        };
        let ask = &mut mid.ask;
        let n = mid.env.len();
        let shift_now = ask.shift;
        let k_hz = self.fs / std::f64::consts::TAU;
        ask.d.resize(n, 0.0);
        ask.envd.resize(n, 0.0);
        let mut nfrac = ask.nfrac;
        if let Some(f) = &mut self.follow {
            if !ask.demodulated {
                f.adapt(mid.cn_db);
                let legal = ask.snap.as_ref().and_then(|s| level_range(s, shift_now));
                f.process(&mut ask.re, &mut ask.im, legal.map(|(a, b)| ((a / k_hz) as f32, (b / k_hz) as f32)), &mut ask.d);
                if let Some(s) = &mut self.colour {
                    f.swap_mixer(&mut mid.colour.mixer);
                    mid.colour_sent = s.submit(&mut mid.colour);
                }
                power(&ask.re, &ask.im, &mut ask.envd);
            }
            nfrac = nfrac.min(2.0 * f.cutoff_hz() / self.fs);
        }
        // Mean frequency, for the AFC's acquisition.
        mid.told.mean_rad = vmath::sums12(&ask.d).0 / n.max(1) as f64;
        lap(&mut mid.told.ns[0]);
        // Click repair.
        let chs_power = ask.p_raw * ask.cn_lin / (1.0 + ask.cn_lin) + (ask.p_raw / (1.0 + ask.cn_lin) * nfrac).max(1e-9);
        self.clicks.video_bounds = match (self.margin_ire, &ask.snap) {
            (Some(m), Some(TbcSnap { levels: Some((tip, blank)), standard: Some(std), levels_hold: true, .. })) if m >= 0.0 => {
                // The last locked levels are absolute Hz. The discriminator
                // sees radians per sample relative to the current NCO.
                let hz_per_ire = (tip - blank) / std.params().sync_ire as f64;
                let white = blank + 100.0 * hz_per_ire;
                let pad = m as f64 * hz_per_ire.abs();
                let rad = |hz: f64| ((hz - shift_now) / k_hz) as f32;
                Some((rad(tip.min(white) - pad), rad(tip.max(white) + pad)))
            }
            _ => None,
        };
        self.d2.clear();
        self.clicks.process(&ask.d, &ask.envd, chs_power as f32, &mut self.d2, &mut mid.dmg);
        for &c in &self.clicks.events {
            let idx = mid.seg_start as i64 + c - ask.d_pre as i64;
            if idx >= 0 {
                mid.clicks.push(idx as u64);
            }
        }
        mid.told.clicks = self.clicks.events.len() as u64;
        mid.told.wraps = self.clicks.wraps;
        self.clicks.events.clear();
        lap(&mut mid.told.ns[1]);
        // Hz with the NCO shift added back at the right sample.
        mid.hz.resize(n, 0.0);
        let (sh0, split, sh1) = ask.shifts;
        to_hz(&self.d2[..split], k_hz, sh0, &mut mid.hz[..split]);
        to_hz(&self.d2[split..n], k_hz, sh1, &mut mid.hz[split..n]);
        // Envelope magnitude aligned with the click output (the back half
        // delays it further for the video tap).
        if self.tap.is_some() {
            self.tmp_f.clear();
            self.tmp_f.extend(ask.envd.iter().map(|&e| e.sqrt()));
            let mut mag_c = Vec::new();
            self.mag_delay_c.run(&self.tmp_f, &mut mag_c);
            if self.tap == Some(TapPoint::Demod) {
                let first_idx = mid.start as i64 - (ask.d_pre + ask.d_clicks) as i64;
                tap_push(&mut self.tap_buf, self.rx, self.fs, first_idx, &mid.hz, &mag_c, &mid.dmg, mid.host_ns);
            }
            mid.mag_c = Some(mag_c);
        }
        lap(&mut mid.told.ns[2]);
        mid.todo = false;
    }
}

/// One block's input and output of the colour stage.
#[derive(Default)]
struct ColourBlock {
    /// The block before the channel filter.
    wide: [Vec<f32>; 2],
    /// Cosine and sine of the follower's mixing angles.
    mixer: [Vec<f32>; 2],
    out: subcarrier::Baseband,
}

impl ColourBlock {
    fn clear(&mut self) {
        for b in &mut self.wide {
            b.clear();
        }
        // `mixer` keeps its length: the follower writes over all of it.
        self.out.uv.clear();
    }

    fn run(&mut self, s: &mut subcarrier::Subcarrier) {
        s.input(&self.wide[0], &self.wide[1]);
        s.process(&self.mixer[0], &self.mixer[1], &mut self.out);
    }
}

enum ColourJob {
    Restart { start: u64, delay: usize },
    Block(ColourBlock),
}

/// Where the colour stage runs. Its own thread works on a block while the
/// front half finishes it and the back half filters its video, so neither
/// waits. The back half takes one result per block, in order: the lines do
/// not depend on the threading.
enum ColourStage {
    Inline(Box<subcarrier::Subcarrier>),
    Thread(Sender<ColourJob>),
}

impl ColourStage {
    fn new(rx: RxId, fs: f64, thread: bool) -> (ColourStage, Option<Receiver<ColourBlock>>) {
        let s = Box::new(subcarrier::Subcarrier::new(fs));
        if !thread {
            return (ColourStage::Inline(s), None);
        }
        let (jtx, jrx) = mpsc::channel::<ColourJob>();
        let (dtx, drx) = mpsc::channel::<ColourBlock>();
        let mut stage = s.clone();
        // Ends when the front half drops its sender.
        let run = move || {
            while let Ok(job) = jrx.recv() {
                match job {
                    ColourJob::Restart { start, delay } => stage.restart(start, delay),
                    ColourJob::Block(mut b) => {
                        b.run(&mut stage);
                        if dtx.send(b).is_err() {
                            return;
                        }
                    }
                }
            }
        };
        match std::thread::Builder::new().name(format!("openvrx-colour-rx{rx}")).spawn(run) {
            Ok(_) => (ColourStage::Thread(jtx), Some(drx)),
            Err(_) => (ColourStage::Inline(s), None),
        }
    }

    fn restart(&mut self, start: u64, delay: usize) {
        match self {
            ColourStage::Inline(s) => s.restart(start, delay),
            ColourStage::Thread(jobs) => {
                let _ = jobs.send(ColourJob::Restart { start, delay });
            }
        }
    }

    /// Runs `block`, or hands it to the thread (true).
    fn submit(&mut self, block: &mut ColourBlock) -> bool {
        match self {
            ColourStage::Inline(s) => {
                block.run(s);
                false
            }
            ColourStage::Thread(jobs) => jobs.send(ColourJob::Block(std::mem::take(block))).is_ok(),
        }
    }
}

/// C/N-dependent video low-pass: same tap count at every cutoff, designs cached.
struct LpfAdapt {
    n: usize,
    beta: f64,
    fs: f64,
    full: f64,
    min: f64,
    lo: f32,
    hi: f32,
    cur: f64,
    designs: Vec<(u64, Vec<f32>)>,
}

impl LpfAdapt {
    /// New taps when the cutoff for `cn_db` moved by a quantisation step.
    fn update(&mut self, cn_db: f32) -> Option<Vec<f32>> {
        if !cn_db.is_finite() {
            return None;
        }
        let t = ((cn_db - self.lo) / (self.hi - self.lo).max(0.1)).clamp(0.0, 1.0) as f64;
        let q = 0.25e6;
        let target = ((self.min + t * (self.full - self.min)) / q).round() * q;
        if (target - self.cur).abs() < 0.5 * q {
            return None;
        }
        self.cur = target;
        let key = target.to_bits();
        if let Some(d) = self.designs.iter().find(|d| d.0 == key) {
            return Some(d.1.clone());
        }
        let h = design_lowpass(self.n, target / self.fs, self.beta);
        self.designs.push((key, h.clone()));
        Some(h)
    }
}

impl Mid {
    fn clear(&mut self) {
        self.hz.clear();
        self.dmg.clear();
        self.env.clear();
        self.clip.clear();
        self.mag_c = None;
        self.steps.clear();
        self.clicks.clear();
        self.colour.clear();
        self.colour_sent = false;
        self.todo = false;
        self.ask.re.clear();
        self.ask.im.clear();
        self.ask.demodulated = false;
        self.told = Told::default();
    }
}

/// What the front half needs to know about the TBC after a block.
#[derive(Copy, Clone, Debug)]
struct TbcSnap {
    levels: Option<(f64, f64)>,
    /// Whether they still stand for the signal ([`Tbc::levels_hold`]).
    levels_hold: bool,
    lock: LockState,
    standard: Option<VideoStandard>,
    report: sync::SyncReport,
    video_ns: u64,
    sync_ns: u64,
}

/// Back half of the chain: de-emphasis, video low-pass, alignment delays
/// and the sync/TBC.
struct Back {
    rx: RxId,
    fs: f64,
    deemph: Option<Biquad>,
    lpf: SymFir,
    chroma: Option<(Delay<f32>, Vec<f32>)>,
    lpf_adapt: Option<LpfAdapt>,
    /// Results of the colour thread, one per block handed to it.
    colour: Option<Receiver<ColourBlock>>,
    /// How long to spin for them.
    wait: Duration,
    tbc: Tbc,
    env_delay: Delay<f32>,
    clip_delay: Delay<u8>,
    mag_delay_v: Delay<f32>,
    dmg_delay: Delay<u8>,
    video: Vec<f32>,
    dmg: Vec<u8>,
    env_al: Vec<f32>,
    clip_al: Vec<u8>,
    mag_v: Vec<f32>,
    /// Video tap output.
    tap_buf: Option<DemodChunk>,
    video_ns: u64,
    sync_ns: u64,
}

impl Back {
    /// Restart point: clears the filters, rebuilds the alignment delays.
    fn restart(&mut self, total: usize) {
        self.lpf.reset();
        if let Some(b) = &mut self.deemph {
            b.reset();
        }
        let dv = self.lpf.delay();
        if let Some((delay, _)) = &mut self.chroma {
            *delay = Delay::new(dv, 0.0);
        }
        self.env_delay = Delay::new(total, 0.0);
        self.clip_delay = Delay::new(total, 0);
        self.mag_delay_v = Delay::new(dv, 0.0);
        self.dmg_delay = Delay::new(dv, damage::LOST);
    }

    fn snap(&self) -> TbcSnap {
        TbcSnap {
            levels: self.tbc.levels_hz(),
            levels_hold: self.tbc.levels_hold(),
            lock: self.tbc.lock_state(),
            standard: self.tbc.standard(),
            report: self.tbc.report,
            video_ns: self.video_ns,
            sync_ns: self.sync_ns,
        }
    }

    fn process(&mut self, mid: &mut Mid, out: &mut Vec<LineRecord>) {
        let t0 = Instant::now();
        let n = mid.hz.len();
        self.tbc.steps.extend(mid.steps.iter().copied());
        self.tbc.clicks.extend(mid.clicks.iter().copied());
        if let Some(bq) = &mut self.deemph {
            for v in mid.hz.iter_mut() {
                *v = bq.run(*v as f64) as f32;
            }
        }
        if let Some(a) = &mut self.lpf_adapt {
            if let Some(h) = a.update(mid.cn_db) {
                self.lpf.set_taps(h);
            }
        }
        self.video.resize(n, 0.0);
        self.lpf.process(&mid.hz, &mut self.video);
        // Align the unfiltered stream before the centred polyphase lowpass.
        if let Some((delay, data)) = &mut self.chroma {
            delay.run(&mid.hz, data);
        }
        self.dmg_delay.run(&mid.dmg, &mut self.dmg);
        self.env_delay.run(&mid.env, &mut self.env_al);
        self.clip_delay.run(&mid.clip, &mut self.clip_al);
        // Aligned start and warm-up marking.
        let total = mid.total as i64;
        let v_first = mid.start as i64 - total;
        let warm_end = mid.seg_start as i64 + total;
        let warm = (warm_end - v_first).clamp(0, n as i64) as usize;
        self.dmg[..warm].fill(damage::LOST);
        if let Some(mag_c) = &mid.mag_c {
            self.mag_delay_v.run(mag_c, &mut self.mag_v);
            self.mag_v.resize(n, 0.0);
            tap_push(&mut self.tap_buf, self.rx, self.fs, v_first, &self.video, &self.mag_v, &self.dmg, mid.host_ns);
        }
        let skip = (-v_first).max(0) as usize;
        if skip < n {
            let s = (v_first + skip as i64) as u64;
            let side = self.chroma.as_ref().map(|(_, data)| &data[skip..]);
            self.tbc.append_pair(s, &self.video[skip..], &self.dmg[skip..], &self.env_al[skip..], &self.clip_al[skip..], side);
        }
        // As late as possible: by now the colour thread is done with it.
        if let (true, Some(rx)) = (mid.colour_sent, &self.colour) {
            if let Some(b) = spin_recv(rx, self.wait) {
                mid.colour = b;
            }
        }
        self.tbc.append_colour(&mid.colour.out);
        let t1 = Instant::now();
        self.tbc.run(LineCtx { rx: self.rx, host_ns: mid.host_ns }, out);
        self.video_ns += (t1 - t0).as_nanos() as u64;
        self.sync_ns += t1.elapsed().as_nanos() as u64;
    }
}

/// Appends demodulator output to a tap chunk (restarting it after a gap).
#[allow(clippy::too_many_arguments)]
fn tap_push(
    tap_buf: &mut Option<DemodChunk>,
    rx: RxId,
    fs: f64,
    first: i64,
    f: &[f32],
    mag: &[f32],
    dmg: &[u8],
    host_ns: u64,
) {
    let skip = (-first).max(0) as usize;
    if skip >= f.len() {
        return;
    }
    let first = (first + skip as i64) as u64;
    let buf = tap_buf.get_or_insert_with(|| DemodChunk {
        rx,
        first_sample: first,
        sample_rate_hz: fs,
        host_ns,
        freq_hz: Vec::new(),
        mag: Vec::new(),
        damage: Vec::new(),
    });
    if buf.first_sample + buf.freq_hz.len() as u64 != first {
        // Discontinuity (gap): restart the chunk.
        buf.first_sample = first;
        buf.freq_hz.clear();
        buf.mag.clear();
        buf.damage.clear();
    }
    buf.freq_hz.extend_from_slice(&f[skip..]);
    buf.mag.extend_from_slice(&mag[skip.min(mag.len())..]);
    buf.mag.resize(buf.freq_hz.len(), 0.0);
    buf.damage.extend_from_slice(&dmg[skip..]);
    buf.host_ns = host_ns;
    const CAP: usize = 1 << 23;
    if buf.freq_hz.len() > CAP {
        let cut = buf.freq_hz.len() - CAP;
        buf.freq_hz.drain(..cut);
        buf.mag.drain(..cut);
        buf.damage.drain(..cut);
        buf.first_sample += cut as u64;
    }
}

/// A finished back-half block.
struct Done {
    mid: Mid,
    lines: Vec<LineRecord>,
    snap: TbcSnap,
}

/// Locks the back half (a panic on the worker leaves the data usable).
fn lock(back: &Mutex<Back>) -> MutexGuard<'_, Back> {
    back.lock().unwrap_or_else(|e| e.into_inner())
}

/// How long a stage's thread spins for its next block. Longer spins keep
/// cores busy for nothing, and the heat costs the processor clock speed.
const STAGE_SPIN: Duration = Duration::from_micros(20);

/// The same for a finished block that the next step needs right now, in a
/// live receiver: there the time to wake up counts against real time.
/// Offline decoders run many at once, and spinning would cost most of the CPU.
const LIVE_SPIN: Duration = Duration::from_millis(5);

/// Receives with a short spin before blocking: blocks arrive tens of
/// microseconds apart while a transfer is processed, and waking a parked
/// thread costs about as much.
fn spin_recv<T>(rx: &Receiver<T>, spin: Duration) -> Option<T> {
    let t = Instant::now();
    let mut k = 0u32;
    loop {
        match rx.try_recv() {
            Ok(v) => return Some(v),
            Err(TryRecvError::Disconnected) => return None,
            Err(TryRecvError::Empty) => {}
        }
        k = k.wrapping_add(1);
        if k.is_multiple_of(64) && t.elapsed() > spin {
            return rx.recv().ok();
        }
        std::hint::spin_loop();
    }
}

fn worker(back: Arc<Mutex<Back>>, jobs: Receiver<Mid>, done: Sender<Done>) {
    while let Some(mut mid) = spin_recv(&jobs, STAGE_SPIN) {
        let mut lines = Vec::new();
        let snap = {
            let mut b = lock(&back);
            b.process(&mut mid, &mut lines);
            b.snap()
        };
        if done.send(Done { mid, lines, snap }).is_err() {
            return;
        }
    }
}

/// The middle stage's thread: hands its blocks on to the back half's.
fn middle_worker(middle: Arc<Mutex<Middle>>, jobs: Receiver<Mid>, next: Sender<Mid>) {
    while let Some(mut mid) = spin_recv(&jobs, STAGE_SPIN) {
        middle.lock().unwrap_or_else(|e| e.into_inner()).process(&mut mid);
        if next.send(mid).is_err() {
            return;
        }
    }
}

/// Where the stages after the front half run.
enum Runner {
    /// On the caller's thread, behind the front half by as many blocks as
    /// with threads.
    Inline { pending: VecDeque<Mid> },
    /// On worker threads, overlapped with the next front-half blocks.
    Thread {
        jobs: Option<Sender<Mid>>,
        done: Receiver<Done>,
        /// Blocks handed over and not collected yet.
        busy: usize,
        handles: Vec<JoinHandle<()>>,
    },
}

impl Runner {
    fn inline() -> Runner {
        Runner::Inline { pending: VecDeque::new() }
    }

    /// Threads for the back half and, given `middle`, the middle stage.
    fn threads(rx: RxId, middle: Option<Arc<Mutex<Middle>>>, back: Arc<Mutex<Back>>) -> std::io::Result<Runner> {
        let (jtx, jrx) = mpsc::channel::<Mid>();
        let (dtx, drx) = mpsc::channel::<Done>();
        let named = |name: &str| std::thread::Builder::new().name(format!("openvrx-{name}-rx{rx}"));
        let mut handles = vec![named("tbc").spawn(move || worker(back, jrx, dtx))?];
        let jobs = match middle {
            Some(m) => {
                let (tx, rx) = mpsc::channel::<Mid>();
                handles.push(named("mid").spawn(move || middle_worker(m, rx, jtx))?);
                tx
            }
            None => jtx,
        };
        Ok(Runner::Thread { jobs: Some(jobs), done: drx, busy: 0, handles })
    }
}

/// The per-receiver DSP chain.
///
/// The chain is split in two halves: the front (unpack, front end, NCO,
/// channel filter, demodulator, click repair) and the back (video
/// low-pass, sync, TBC). Block `j` of the front runs while the back works
/// on block `j - 1`, on a worker thread when
/// [`RxDspConfig::pipeline_thread`] is set. With the filter that follows
/// the carrier, which costs more than the rest of the front, that filter
/// and the click repair are a stage of their own in between: three blocks
/// are then in work at a time. Each call to [`RxDsp::push_bytes`] drains
/// the stages before it returns, so every line of the pushed data is in
/// `out` and the result does not depend on the threading. A live source can
/// give that up ([`RxDsp::set_overlap`]).
pub struct RxDsp {
    rx: RxId,
    cfg: RxDspConfig,
    fs: f64,
    step_i: f32,
    unpack: unpack::Unpacker,
    fe: FrontEnd,
    nco: Nco,
    chan: ChannelFilter,
    demod: Demod,
    spectrum: Option<SpectrumTap>,
    /// The middle stage runs apart from the front half (it has the follower).
    apart: bool,
    /// The colour stage wants the unfiltered signal.
    colour: bool,
    middle: Arc<Mutex<Middle>>,
    back: Arc<Mutex<Back>>,
    runner: Runner,
    /// The last block of a push may still be in the back half, and its
    /// lines when something had to wait for it between pushes.
    overlap: bool,
    held: Vec<LineRecord>,
    snap: TbcSnap,
    spare: Vec<Mid>,
    // Pipeline bookkeeping.
    in_index: u64,
    seg_start: u64,
    lut_path: bool,
    d_pre: usize,
    d_clicks: usize,
    d_video: usize,
    shift_hist: VecDeque<(u64, f64)>,
    // AFC.
    mean_hz: f64,
    mean_valid: bool,
    afc_lines: u64,
    cn_smooth_db: f32,
    // Scratch.
    re: Vec<f32>,
    im: Vec<f32>,
    words: Vec<u16>,
    // Stats.
    wraps: u64,
    bytes: u64,
    gaps: u64,
    lost_samples: u64,
    gain_steps: u64,
    proc_ns: u64,
    proc_samples: u64,
    load: f32,
    clicks_seen: u64,
    clicks_window: (u64, u64),
    clicks_rate: f32,
    tuned: Option<(u32, i32)>,
    stage_ns: [u64; STAGES.len()],
    stage_samples: u64,
}

/// Names of the timed stages in [`RxStats::stage_ns`]. With the pipeline
/// thread, "video" and "sync+tbc" run on the second thread; with the
/// carrier-following filter, "demod" and "clicks" on a third.
pub const STAGES: [&str; 7] = ["frontend", "nco+channel", "demod", "clicks", "video", "sync+tbc", "other"];

impl Drop for RxDsp {
    fn drop(&mut self) {
        if let Runner::Thread { jobs, handles, .. } = &mut self.runner {
            // Closing the job channel ends the workers one after the other.
            jobs.take();
            for h in handles.drain(..) {
                let _ = h.join();
            }
        }
    }
}

impl RxDsp {
    pub fn new(rx: RxId, cfg: RxDspConfig) -> Self {
        let fs = cfg.sample_rate_hz();
        let lanes = &cfg.sample_format.lanes;
        let (full_scale, step_i) = match &lanes.encoding {
            LaneEncoding::Iq { i, .. } => (lanes.component_full_scale(), (1u32 << i.adc_lsb()) as f32),
            LaneEncoding::Angle { .. } => (openvrx_core::LaneFormat::ANGLE_MAGNITUDE, 1.0),
        };
        let has_mag = lanes.has_magnitude();
        let fe = FrontEnd::new(
            fs,
            has_mag,
            full_scale,
            step_i,
            cfg.dc.clone(),
            cfg.iq_correction.clone(),
            cfg.glitch.clone(),
            cfg.stats_window_ms,
        );
        let chan = ChannelFilter::new(&cfg.channel_filter, fs);
        let follow = (cfg.demod == DemodKind::Polar).then(|| Follow::new(&cfg.channel_filter, fs)).flatten();
        let demod = Demod::new(
            cfg.demod,
            fs,
            Some(lanes),
            &cfg.least_squares,
            &cfg.pll,
            &cfg.ekf,
        );
        let tracking = matches!(cfg.demod, DemodKind::Pll | DemodKind::Ekf);
        let clicks = ClickRepair::new(&cfg.clicks, tracking);
        let mut lpf_adapt = None;
        let lpf = if cfg.video_lpf.enabled {
            // Downsampling onto the grid needs the cutoff below the grid
            // Nyquist; the narrower of the configured and safe cutoff wins.
            let grid_nyq = 0.5 * 910.0 * openvrx_core::standard::NTSC.line_hz;
            let cutoff = (cfg.video_lpf.cutoff_hz as f64).min(0.9 * grid_nyq).min(0.49 * fs);
            let n = kaiser_len(cfg.video_lpf.atten_db as f64, cfg.video_lpf.transition_hz as f64 / fs, cfg.video_lpf.max_taps);
            let beta = kaiser_beta(cfg.video_lpf.atten_db as f64);
            if cfg.video_lpf.min_cutoff_hz > 0.0 {
                lpf_adapt = Some(LpfAdapt {
                    n,
                    beta,
                    fs,
                    full: cutoff,
                    min: (cfg.video_lpf.min_cutoff_hz as f64).min(cutoff),
                    lo: cfg.video_lpf.cn_lo_db,
                    hi: cfg.video_lpf.cn_hi_db,
                    cur: cutoff,
                    designs: Vec::new(),
                });
            }
            SymFir::new(design_lowpass(n, cutoff / fs, beta))
        } else {
            SymFir::identity()
        };
        let deemph = cfg
            .deemphasis
            .enabled
            .then(|| first_order_shelf(cfg.deemphasis.pole_hz as f64, cfg.deemphasis.zero_hz as f64, fs));
        let mut tbc = Tbc::new(
            &cfg.sync,
            fs,
            cfg.standard,
            cfg.invert,
            cfg.resampler.taps,
            cfg.resampler.phases,
            if cfg.video_lpf.enabled { cfg.video_lpf.cutoff_hz as f64 } else { 0.5 * fs },
        );
        tbc.set_has_magnitude(has_mag);
        if has_mag {
            tbc.set_quant_step(step_i);
        }
        let d_video = lpf.delay();
        let chroma = (cfg.split_chroma && fs == 40e6 && lpf_adapt.is_some()).then(|| {
            tbc.enable_chroma(cfg.resampler.phases);
            (Delay::new(d_video, 0.0), Vec::new())
        });
        let (colour, colour_done) = if cfg.weak_colour && fs == 40e6 && follow.is_some() {
            let (stage, done) = ColourStage::new(rx, fs, cfg.pipeline_thread);
            (Some(stage), done)
        } else {
            (None, None)
        };
        let back = Back {
            rx,
            fs,
            deemph,
            lpf,
            lpf_adapt,
            colour: colour_done,
            wait: STAGE_SPIN,
            chroma,
            tbc,
            env_delay: Delay::new(0, 0.0),
            clip_delay: Delay::new(0, 0),
            mag_delay_v: Delay::new(0, 0.0),
            dmg_delay: Delay::new(0, 0),
            video: Vec::new(),
            dmg: Vec::new(),
            env_al: Vec::new(),
            clip_al: Vec::new(),
            mag_v: Vec::new(),
            tap_buf: None,
            video_ns: 0,
            sync_ns: 0,
        };
        let snap = back.snap();
        let back = Arc::new(Mutex::new(back));
        let apart = follow.is_some();
        let has_colour = colour.is_some();
        let middle = Arc::new(Mutex::new(Middle {
            rx,
            fs,
            follow,
            colour,
            clicks,
            margin_ire: cfg.clicks.video_margin_ire,
            mag_delay_c: Delay::new(0, 0.0),
            d2: Vec::new(),
            tmp_f: Vec::new(),
            tap: None,
            tap_buf: None,
        }));
        let runner = if cfg.pipeline_thread {
            Runner::threads(rx, apart.then(|| Arc::clone(&middle)), Arc::clone(&back)).unwrap_or_else(|_| Runner::inline())
        } else {
            Runner::inline()
        };
        let spectrum = cfg.spectrum.enabled.then(|| SpectrumTap::new(&cfg.spectrum, fs));
        let mut s = RxDsp {
            rx,
            fs,
            step_i,
            unpack: unpack::Unpacker::new(lanes),
            fe,
            nco: Nco::new(fs),
            chan,
            demod,
            spectrum,
            apart,
            colour: has_colour,
            middle,
            back,
            runner,
            overlap: false,
            held: Vec::new(),
            snap,
            spare: Vec::new(),
            in_index: 0,
            seg_start: 0,
            lut_path: false,
            d_pre: 0,
            d_clicks: 0,
            d_video,
            shift_hist: VecDeque::new(),
            mean_hz: 0.0,
            mean_valid: false,
            afc_lines: 0,
            cn_smooth_db: f32::NAN,
            re: Vec::new(),
            im: Vec::new(),
            words: Vec::new(),
            wraps: 0,
            bytes: 0,
            gaps: 0,
            lost_samples: 0,
            gain_steps: 0,
            proc_ns: 0,
            proc_samples: 0,
            load: 0.0,
            clicks_seen: 0,
            clicks_window: (0, 0),
            clicks_rate: 0.0,
            tuned: None,
            stage_ns: [0; STAGES.len()],
            stage_samples: 0,
            cfg,
        };
        let shift = if s.cfg.afc.enabled { 0.0 } else { s.cfg.afc.manual_shift_hz as f64 };
        s.nco.set_shift(shift);
        s.shift_hist.push_back((0, shift));
        s.restart_chain(false);
        s
    }

    pub fn config(&self) -> &RxDspConfig {
        &self.cfg
    }

    /// The back half, for control operations between blocks (it is idle
    /// then: every push drains it before returning, or `settle` did).
    fn back(&self) -> MutexGuard<'_, Back> {
        lock(&self.back)
    }

    /// The middle stage, likewise.
    fn middle(&self) -> MutexGuard<'_, Middle> {
        self.middle.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// With `on`, a push returns while the back half still works on its last
    /// block, whose lines come with the next push. Pushes of a few blocks
    /// otherwise spend much of their time waiting for that block.
    pub fn set_overlap(&mut self, on: bool) {
        self.settle();
        self.overlap = on;
        self.back().wait = if on { LIVE_SPIN } else { STAGE_SPIN };
    }

    /// Waits for the block a push left in the back half.
    fn settle(&mut self) {
        let mut held = std::mem::take(&mut self.held);
        self.finish_back(0, &mut held);
        self.held = held;
    }

    /// Replaces the configuration. The chain restarts (sync re-acquires).
    pub fn set_config(&mut self, cfg: RxDspConfig) {
        self.settle();
        let mut fresh = RxDsp::new(self.rx, cfg);
        fresh.set_overlap(self.overlap);
        fresh.held = std::mem::take(&mut self.held);
        fresh.in_index = self.in_index;
        fresh.seg_start = self.in_index;
        fresh.bytes = self.bytes;
        fresh.gaps = self.gaps;
        fresh.lost_samples = self.lost_samples;
        fresh.gain_steps = self.gain_steps;
        fresh.middle().tap = self.middle().tap;
        fresh.shift_hist.clear();
        fresh.shift_hist.push_back((self.in_index, fresh.nco.shift_hz()));
        fresh.tuned = self.tuned;
        fresh.back().tbc.append(self.in_index, &[], &[], &[], &[]);
        *self = fresh;
        self.restart_chain(self.lut_path);
    }

    /// Recomputes delays and clears filter states (stream restart point).
    fn restart_chain(&mut self, lut: bool) {
        self.lut_path = lut;
        self.chan.reset();
        self.demod.reset();
        let middle = Arc::clone(&self.middle);
        let mut m = middle.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(f) = &mut m.follow {
            f.reset();
        }
        m.clicks.reset();
        let dc = if lut { 0 } else { self.chan.delay() + m.follow.as_ref().map_or(0, |f| f.delay()) };
        self.d_pre = dc + self.demod.extra_delay();
        self.d_clicks = m.clicks.delay();
        let total = self.total_delay();
        let mixer_delay = self.chan.delay() + m.follow.as_ref().map_or(0, |f| f.mixer_delay());
        if let Some(s) = &mut m.colour {
            s.restart(self.in_index, mixer_delay);
        }
        m.mag_delay_c = Delay::new(self.d_clicks, 0.0);
        drop(m);
        self.back().restart(total);
        self.seg_start = self.in_index;
    }

    fn total_delay(&self) -> usize {
        self.d_pre + self.d_clicks + self.d_video
    }

    /// Feeds raw FX2 bytes. Completed lines are appended to `out`.
    pub fn push_bytes(&mut self, data: &[u8], host_ns: u64, out: &mut Vec<LineRecord>) {
        let t0 = Instant::now();
        self.bytes += data.len() as u64;
        let want_words = self.cfg.demod == DemodKind::LutAngle;
        let mut re = std::mem::take(&mut self.re);
        let mut im = std::mem::take(&mut self.im);
        let mut words = std::mem::take(&mut self.words);
        re.clear();
        im.clear();
        words.clear();
        self.unpack.push(data, &mut re, &mut im, want_words.then_some(&mut words));
        out.append(&mut self.held);
        self.run_blocks(&mut re, &mut im, want_words.then_some(&words[..]), host_ns, out);
        self.end_push(out);
        self.re = re;
        self.im = im;
        self.words = words;
        self.account(t0);
    }

    /// Feeds complex samples (10-bit ADC units), e.g. from the
    /// pre-detection combiner.
    pub fn push_iq(&mut self, iq: &[Complex32], host_ns: u64, out: &mut Vec<LineRecord>) {
        let t0 = Instant::now();
        let mut re = std::mem::take(&mut self.re);
        let mut im = std::mem::take(&mut self.im);
        out.append(&mut self.held);
        // Block by block, so that a block is still in the cache when it is
        // worked on.
        for part in iq.chunks(self.block()) {
            re.resize(part.len(), 0.0);
            im.resize(part.len(), 0.0);
            split_iq(part, &mut re, &mut im);
            self.run_blocks(&mut re, &mut im, None, host_ns, out);
        }
        self.end_push(out);
        self.re = re;
        self.im = im;
        self.account(t0);
    }

    fn account(&mut self, t0: Instant) {
        self.proc_ns += t0.elapsed().as_nanos() as u64;
        let win = (self.cfg.stats_window_ms as f64 * 1e-3 * self.fs) as u64;
        if self.proc_samples >= win.max(1) {
            let real_ns = self.proc_samples as f64 / self.fs * 1e9;
            self.load = (self.proc_ns as f64 / real_ns) as f32;
            let (c0, s0) = self.clicks_window;
            let ds = self.in_index.saturating_sub(s0).max(1);
            self.clicks_rate = ((self.clicks_seen - c0) as f64 * self.fs / ds as f64) as f32;
            self.clicks_window = (self.clicks_seen, self.in_index);
            self.proc_ns = 0;
            self.proc_samples = 0;
        }
    }

    /// Processing block in samples.
    fn block(&self) -> usize {
        self.cfg.block.max(256)
    }

    fn run_blocks(&mut self, re: &mut [f32], im: &mut [f32], words: Option<&[u16]>, host_ns: u64, out: &mut Vec<LineRecord>) {
        let b = self.block();
        let mut pos = 0;
        while pos < re.len() {
            let e = (pos + b).min(re.len());
            let w = words.map(|w| &w[pos..e]);
            let mut mid = self.front_block(pos, e, re, im, w, host_ns, out);
            // The back half of the previous block (with a middle stage the
            // one before) must be done, and its AFC applied, before this
            // one is handed over.
            self.finish_back(self.apart as usize, out);
            mid.ask.snap = Some(self.snap);
            self.submit(mid);
            pos = e;
        }
    }

    fn end_push(&mut self, out: &mut Vec<LineRecord>) {
        if !self.overlap {
            self.finish_back(0, out);
        }
    }

    /// Hands a block to the back half.
    fn submit(&mut self, mid: Mid) {
        let failed = match &mut self.runner {
            Runner::Inline { pending } => {
                pending.push_back(mid);
                None
            }
            Runner::Thread { jobs, busy, .. } => match jobs.as_ref() {
                Some(tx) => match tx.send(mid) {
                    Ok(()) => {
                        *busy += 1;
                        None
                    }
                    Err(e) => Some(e.0),
                },
                None => None,
            },
        };
        if let Some(mid) = failed {
            // Worker gone (it panicked): run inline from now on.
            self.runner = Runner::Inline { pending: VecDeque::from([mid]) };
        }
    }

    /// Waits until at most `leave` blocks are in flight.
    fn finish_back(&mut self, leave: usize, out: &mut Vec<LineRecord>) {
        while match &self.runner {
            Runner::Inline { pending } => pending.len(),
            Runner::Thread { busy, .. } => *busy,
        } > leave
        {
            self.finish_one(out);
        }
    }

    /// Waits for the oldest block in flight, collects its lines and runs
    /// the AFC on the result.
    fn finish_one(&mut self, out: &mut Vec<LineRecord>) {
        let mut worker_gone = false;
        let done = match &mut self.runner {
            Runner::Inline { pending } => match pending.pop_front() {
                Some(mut mid) => {
                    if mid.todo {
                        self.middle.lock().unwrap_or_else(|e| e.into_inner()).process(&mut mid);
                    }
                    let mut b = lock(&self.back);
                    let before = out.len();
                    b.process(&mut mid, out);
                    let snap = b.snap();
                    drop(b);
                    Some((mid, out.len() - before, snap))
                }
                None => None,
            },
            Runner::Thread { done, busy, .. } => {
                if *busy == 0 {
                    None
                } else {
                    *busy -= 1;
                    match spin_recv(done, if self.overlap { LIVE_SPIN } else { STAGE_SPIN }) {
                        Some(d) => {
                            let n = d.lines.len();
                            out.extend(d.lines);
                            Some((d.mid, n, d.snap))
                        }
                        None => {
                            worker_gone = true;
                            None
                        }
                    }
                }
            }
        };
        if worker_gone {
            // Worker gone (it panicked): its block is lost; carry on inline.
            self.runner = Runner::inline();
        }
        if let Some((mut mid, new_lines, snap)) = done {
            self.snap = snap;
            let t = Instant::now();
            if self.apart {
                self.take_told(&mid);
            }
            self.afc(new_lines);
            self.stage_ns[6] += t.elapsed().as_nanos() as u64;
            mid.clear();
            self.spare.push(mid);
        }
    }

    /// Takes over what the middle stage measured on a block.
    fn take_told(&mut self, mid: &Mid) {
        let told = &mid.told;
        // Mean frequency (AFC acquisition) in absolute Hz.
        let mean_abs = told.mean_rad * self.fs / std::f64::consts::TAU + mid.ask.shift;
        if self.mean_valid {
            self.mean_hz += 0.2 * (mean_abs - self.mean_hz);
        } else {
            self.mean_hz = mean_abs;
            self.mean_valid = true;
        }
        self.clicks_seen += told.clicks;
        self.wraps = told.wraps;
        for (s, ns) in self.stage_ns[2..].iter_mut().zip(told.ns) {
            *s += ns;
        }
    }

    /// Front half of one block: returns the block for the stages after it.
    #[allow(clippy::too_many_arguments)]
    fn front_block(
        &mut self,
        a: usize,
        b: usize,
        re_all: &mut [f32],
        im_all: &mut [f32],
        words: Option<&[u16]>,
        host_ns: u64,
        out: &mut Vec<LineRecord>,
    ) -> Mid {
        let (re, im) = (&mut re_all[a..b], &mut im_all[a..b]);
        let n = re.len();
        let start = self.in_index;
        let mut mid = self.spare.pop().unwrap_or_default();
        let mut clock = Instant::now();
        let mut lap = |s: &mut [u64; STAGES.len()], k: usize| {
            let now = Instant::now();
            s[k] += (now - clock).as_nanos() as u64;
            clock = now;
        };
        if let Some(sp) = &mut self.spectrum {
            sp.push(re, im);
        }
        mid.env.resize(n, 0.0);
        mid.clip.resize(n, 0);
        self.fe.process(re, im, &mut mid.env, &mut mid.clip, start);
        lap(&mut self.stage_ns, 0);
        self.gain_steps += self.fe.steps.len() as u64;
        mid.steps.append(&mut self.fe.steps);
        let lut = words.is_some() && self.cfg.demod == DemodKind::LutAngle;
        if lut != self.lut_path {
            // Path change: flush through a zero-length gap.
            self.finish_back(0, out);
            self.gap_internal(0);
            self.restart_chain(lut);
        }
        // C/N smoothing and channel adaptation.
        let cn_db = cn::lin_to_db(self.fe.block_cn);
        if self.cfg.sample_format.lanes.has_magnitude() {
            self.cn_smooth_db = if self.cn_smooth_db.is_finite() {
                self.cn_smooth_db + self.cfg.channel_filter.cn_smooth.clamp(0.01, 1.0) * (cn_db - self.cn_smooth_db)
            } else {
                cn_db
            };
            if !lut {
                self.chan.adapt(self.cn_smooth_db);
            }
        }
        let cn_lin = if self.cn_smooth_db.is_finite() {
            10f64.powf(self.cn_smooth_db as f64 / 10.0)
        } else {
            100.0
        };
        let p_raw = self.fe.mean_power().max(1e-6);
        let a2 = p_raw * cn_lin / (1.0 + cn_lin);
        let nfrac = if lut { 1.0 } else { self.chan.noise_fraction() };
        let n2 =(p_raw / (1.0 + cn_lin) * nfrac).max(1e-9);
        let chs = ChannelState {
            power: a2 + n2,
            cn: a2 / n2,
        };
        let shift_now = self.nco.shift_hz();
        mid.ask.demodulated = lut || !self.apart;
        mid.ask.d.resize(n, 0.0);
        if mid.ask.demodulated {
            mid.ask.envd.resize(n, 0.0);
        }
        if lut {
            let dc = self.fe.dc();
            let corr = if self.cfg.iq_correction.enabled { self.fe.iq_correction() } else { (0.0, 1.0) };
            self.demod.update_lut(dc, corr, self.step_i);
            let w_shift = (std::f64::consts::TAU * shift_now / self.fs) as f32;
            self.demod.process_words(words.unwrap_or(&[]), w_shift, &mut mid.ask.d);
            mid.ask.envd.copy_from_slice(&mid.env);
        } else {
            self.nco.process(re, im);
            if self.colour {
                mid.colour.wide[0].extend_from_slice(re);
                mid.colour.wide[1].extend_from_slice(im);
            }
            self.chan.process(re, im);
            if mid.ask.demodulated {
                power(re, im, &mut mid.ask.envd);
            } else {
                mid.ask.re.extend_from_slice(re);
                mid.ask.im.extend_from_slice(im);
            }
            lap(&mut self.stage_ns, 1);
            // With a follower this is its first look at the frequency, done
            // here because the front half has the time.
            self.demod.process(re, im, chs, &mut mid.ask.d);
        }
        lap(&mut self.stage_ns, 2);
        let d_ck = (self.d_pre + self.d_clicks) as i64;
        let first_idx = start as i64 - d_ck; // input index of the block's first output
        while self.shift_hist.len() > 1 && (self.shift_hist[1].0 as i64) <= first_idx {
            self.shift_hist.pop_front();
        }
        // Samples from `split` on use the next entry of the history.
        mid.ask.shifts = if self.shift_hist.len() > 1 {
            let at = self.shift_hist[1].0 as i64 - first_idx;
            (self.shift_hist[0].1, at.clamp(0, n as i64) as usize, self.shift_hist[1].1)
        } else {
            (self.shift_hist[0].1, n, 0.0)
        };
        (mid.ask.p_raw, mid.ask.cn_lin, mid.ask.nfrac) = (p_raw, cn_lin, nfrac);
        (mid.ask.d_pre, mid.ask.d_clicks, mid.ask.shift) = (self.d_pre, self.d_clicks, shift_now);
        mid.start = start;
        mid.total = self.total_delay();
        mid.seg_start = self.seg_start;
        mid.host_ns = host_ns;
        mid.cn_db = self.cn_smooth_db;
        self.in_index += n as u64;
        self.proc_samples += n as u64;
        self.stage_samples += n as u64;
        mid.todo = true;
        if !self.apart {
            mid.ask.snap = Some(self.snap);
            self.middle().process(&mut mid);
            self.take_told(&mid);
        }
        mid
    }

    /// Enables (Some) or disables (None) the demodulator tap.
    pub fn set_demod_tap(&mut self, point: Option<TapPoint>) {
        self.settle();
        let mut m = self.middle();
        m.tap = point;
        m.tap_buf = None;
        m.mag_delay_c = Delay::new(self.d_clicks, 0.0);
        drop(m);
        let mut b = self.back();
        b.tap_buf = None;
        b.mag_delay_v = Delay::new(self.d_video, 0.0);
    }

    /// Takes the demodulated samples collected since the last call
    /// (delay compensated: `first_sample` is the input sample index).
    pub fn demod_tap(&mut self) -> Option<DemodChunk> {
        let video = self.back().tap_buf.take();
        self.middle().tap_buf.take().or(video)
    }

    /// AFC: once enough lines are out, steer the NCO toward the target.
    fn afc(&mut self, new_lines: usize) {
        if !self.cfg.afc.enabled {
            return;
        }
        let cfg = &self.cfg.afc;
        let lim = cfg.max_shift_frac as f64 * self.fs;
        let cur = self.nco.shift_hz();
        let target = match (self.snap.levels, self.snap.levels_hold) {
            (Some((tip, blank)), true) => {
                self.afc_lines += new_lines as u64;
                if self.afc_lines < 64 {
                    return;
                }
                self.afc_lines = 0;
                match cfg.target {
                    AfcTarget::Centre => {
                        let std = self.snap.standard.unwrap_or(VideoStandard::Ntsc);
                        let sync = std.params().sync_ire as f64;
                        let white = blank + (blank - tip) * 100.0 / (-sync);
                        0.5 * (tip + white)
                    }
                    AfcTarget::Porch { hz } => blank - hz as f64,
                }
            }
            _ => {
                if !self.mean_valid {
                    return;
                }
                // Before sync the mean frequency sits near the middle of the
                // video range; move it toward 0 Hz with a wider deadband.
                if (self.mean_hz - cur).abs() < (cfg.deadband_hz as f64).max(150e3) {
                    return;
                }
                self.mean_hz
            }
        };
        let err = target - cur;
        if err.abs() <= cfg.deadband_hz as f64 {
            return;
        }
        let new = (cur + cfg.loop_gain as f64 * err).clamp(-lim, lim);
        self.set_shift(new);
    }

    fn set_shift(&mut self, hz: f64) {
        if hz == self.nco.shift_hz() {
            return;
        }
        self.nco.set_shift(hz);
        let at = self.in_index + if self.lut_path { 0 } else { self.chan.delay() as u64 };
        self.shift_hist.push_back((at, hz));
        while self.shift_hist.len() > 4 {
            self.shift_hist.pop_front();
        }
    }

    fn gap_internal(&mut self, lost: u64) {
        // Samples still inside the filters are lost too.
        let in_index = self.in_index;
        let mut b = lock(&self.back);
        let inflight = in_index.saturating_sub(b.tbc.end());
        b.tbc.gap(inflight + lost);
        self.snap = b.snap();
        drop(b);
        self.in_index += lost;
    }

    /// Declares `lost_samples` input samples missing (USB loss) before the
    /// next pushed data. Lines touching the gap are flagged SAMPLES_LOST;
    /// short gaps are coasted through, long ones re-acquire.
    pub fn mark_gap(&mut self, lost_samples: u64) {
        self.settle();
        self.unpack.reset();
        self.gaps += 1;
        self.lost_samples += lost_samples;
        self.gap_internal(lost_samples);
        let shift = self.nco.shift_hz();
        self.shift_hist.clear();
        self.shift_hist.push_back((self.in_index, shift));
        self.restart_chain(self.lut_path);
    }

    /// Control events.
    pub fn note_event(&mut self, ev: RxEvent) {
        self.settle();
        match ev {
            RxEvent::GainChanged { .. } => {
                let until = self.in_index + (self.cfg.dc.armed_ms as f64 * 1e-3 * self.fs) as u64;
                self.fe.arm(until);
            }
            RxEvent::Retuned { mhz, offset_khz } => {
                let prev = self.tuned.replace((mhz, offset_khz));
                match prev {
                    Some((m, o)) if m == mhz => {
                        // LO moved up by d: the carrier moves down by d.
                        let d = (offset_khz - o) as f64 * 1e3;
                        {
                            let mut b = lock(&self.back);
                            b.tbc.shift_levels(-d);
                            self.snap = b.snap();
                        }
                        self.mean_hz -= d;
                        let s = self.nco.shift_hz() - d;
                        let lim = self.cfg.afc.max_shift_frac as f64 * self.fs;
                        if self.cfg.afc.enabled {
                            self.set_shift(s.clamp(-lim, lim));
                        }
                    }
                    Some(_) => {
                        // Another channel: start over (AFC and sync).
                        let cfg = self.cfg.clone();
                        self.set_config(cfg);
                    }
                    None => {}
                }
            }
            RxEvent::Slipped { .. } => self.back().tbc.expect_jump(),
            RxEvent::Reset => {
                let cfg = self.cfg.clone();
                self.set_config(cfg);
            }
        }
    }

    /// Latest averaged input spectrum (dB, -fs/2 .. +fs/2), if one is ready.
    pub fn take_spectrum(&mut self) -> Option<Vec<f32>> {
        self.spectrum.as_mut().and_then(|s| s.take())
    }

    /// Input sample index of the next pushed sample.
    pub fn samples_in(&self) -> u64 {
        self.in_index
    }

    pub fn stats(&self) -> RxStats {
        let raw = self.fe.stats();
        let snap = self.snap;
        let rep = snap.report;
        let (carrier, dev) = match (snap.levels, snap.standard) {
            (Some((tip, blank)), Some(s)) => {
                let sync = -(s.params().sync_ire as f64);
                let pp = (blank - tip) * (sync + 100.0) / sync;
                (blank as f32, (pp / 6.7e6) as f32)
            }
            _ => (f32::NAN, f32::NAN),
        };
        let line_rate = if rep.line_period > 0.0 { self.fs / rep.line_period } else { 0.0 };
        let field_rate = if rep.field_lines > 0 && line_rate > 0.0 {
            line_rate / rep.field_lines as f64
        } else {
            0.0
        };
        let has_mag = self.cfg.sample_format.lanes.has_magnitude();
        let mut stage = self.stage_ns;
        stage[4] += snap.video_ns;
        stage[5] += snap.sync_ns;
        RxStats {
            rx: self.rx,
            sample_rate_hz: self.fs,
            samples_processed: self.in_index,
            bytes_processed: self.bytes,
            i_rms: raw.i_rms,
            q_rms: raw.q_rms,
            i_dc: raw.i_dc,
            q_dc: raw.q_dc,
            clip_pct: raw.clip_pct,
            iq_gain_db: raw.iq_gain_db,
            iq_phase_deg: raw.iq_phase_deg,
            power_db: raw.power_db,
            cn_db: if has_mag { raw.cn_db } else { f32::NAN },
            carrier_offset_hz: carrier,
            mean_freq_hz: self.mean_hz as f32,
            nco_shift_hz: self.nco.shift_hz() as f32,
            deviation_scale: dev,
            lock: snap.lock,
            standard: snap.standard,
            line_rate_hz: line_rate,
            field_rate_hz: field_rate,
            clicks_per_s: self.clicks_rate,
            glitch_ppm: raw.glitch_ppm,
            wraps: self.wraps,
            lines_out: rep.lines_out,
            relocks: rep.relocks,
            coasted_lines: rep.coasted_lines,
            gaps: self.gaps,
            lost_samples: self.lost_samples,
            gain_steps: self.gain_steps,
            demod: if self.lut_path { DemodKind::LutAngle } else if self.cfg.demod == DemodKind::LutAngle { DemodKind::Polar } else { self.cfg.demod },
            channel_cutoff_hz: if self.lut_path { (0.5 * self.fs) as f32 } else { self.chan.cutoff_hz() as f32 },
            load: self.load,
            stage_ns: stage
                .iter()
                .map(|&t| t as f32 / self.stage_samples.max(1) as f32)
                .collect(),
        }
    }
}
