// SPDX-License-Identifier: GPL-3.0-or-later
//! Two antennas of one receiver, combined before the FM discriminator.
//!
//! For a receiver that samples two antennas with one clock and one LO (the
//! RTL8812BU Wi-Fi adapter's paths A and B). Unlike [`crate::predetect`],
//! which lines up independent receivers (unknown delay, clock and frequency
//! offsets, a resampler on every branch), the two streams here only differ
//! by a fixed skew and by each antenna's own gain, phase and noise:
//!
//! 1. Skew. The capture can show path B early by a fixed amount (wifi-sdr
//!    measured about 146 ns on an 8812BU, 370 ns on an 8822C; other units
//!    show none). A few samples of skew turn the antennas against each other
//!    at the band edges and the sum gets worse than either antenna, so it is
//!    measured all the time: the cross-correlation of A and B over
//!    +-`max_skew_s`, its magnitude smoothed over many short windows (the
//!    phase between the antennas moves with the quad, the magnitude peak
//!    does not), the peak lag refined to a fraction of a sample by a
//!    parabola. B is then delayed by that amount through an 8-tap windowed
//!    sinc interpolator, A by the fixed latency that leaves room for it.
//! 2. Weights, per block of `block_s`: maximal ratio, each antenna weighted
//!    by sqrt(S)/N, and B turned into phase with A by the angle of their
//!    cross-correlation. S and N of each antenna come from its own 2nd and
//!    4th moments: an FM carrier has a constant envelope and Gaussian noise
//!    does not (M2 = S + N, M4 = S^2 + 4 S N + 2 N^2, so S = sqrt(2 M2^2 -
//!    M4)). That needs nothing to be known about either antenna's gain or
//!    noise floor.
//!
//!    Noise common to both antennas (`null_common`). Maximal ratio assumes
//!    independent noise and can reinforce a shared noise component.
//!    With the noise covariance Q measured
//!    where there is no carrier (a band of width 0.2 fs around minus the
//!    channel offset: the channel sits at +fs/4, its mirror is empty), the
//!    weights become the largest generalised eigenvector of (R, Q), R the
//!    two antennas' covariance over the whole band: w = Q^-1 h, the best
//!    SNR any pair of weights gives, which places a null on the common noise
//!    while keeping as much of the carrier as it can. Without common noise
//!    (Q diagonal) it is maximal ratio again. The scale of Q does not
//!    matter, only its shape, so the band edges' roll-off does not bias it.
//! 3. Continuity. A weight pair means the same turned by any common angle,
//!    so each new pair is turned to lie nearest the one in use (an antenna
//!    with no carrier has a random phase against the other and must not
//!    turn the output), and the weights move in a straight line through
//!    each block, so the discriminator never sees a phase step.
//!
//! Output sample `i` of every call is the input instant `i - latency()`; the
//! stream is one output per input sample, also across [`TwoPath::gap`].

use crate::RxDspConfig;
use openvrx_core::{Complex32, LanePreset, SampleFormat};
use rustfft::num_complex::Complex64;

/// The DSP's configuration for an adapter stream at `fs` (complex samples
/// in 10-bit units through `RxDsp::push_iq`; the lane format only states
/// the rate). `invert`: the adapter's FM polarity is the other way round.
pub fn adapter_dsp_config(base: &RxDspConfig, fs: f64, invert: bool) -> RxDspConfig {
    let divider = (openvrx_core::lanes::C5_PLL_HZ / fs).round().max(1.0) as u32;
    let mut c = base.clone();
    c.sample_format = SampleFormat {
        preset: None,
        ..SampleFormat::from_preset(LanePreset::I8Q8, divider)
    };
    c.invert = invert;
    // The off-ring sampling glitch counter is about the C5's lanes.
    c.glitch.enabled = false;
    c
}

/// [`adapter_dsp_config`] with the settings the live app gives an adapter.
/// The app and the offline tools both take them from here, so a recording
/// decodes as it did live.
///
/// They go by rate, not by USB ID: what the channel filter must pass is set
/// by the video signal, and every adapter the bridge opens delivers the same
/// samples. A filter or black level speed changed in `base` is left alone.
///
/// Test switches (environment): OPENVRX_SPLIT_CHROMA=1, OPENVRX_WEAK_COLOUR=0.
pub fn live_adapter_dsp_config(base: &RxDspConfig, fs: f64, invert: bool) -> RxDspConfig {
    let mut cfg = adapter_dsp_config(base, fs, invert);
    if fs == 40e6 && std::env::var("OPENVRX_SPLIT_CHROMA").as_deref() == Ok("1") {
        cfg.split_chroma = true;
    }
    if std::env::var("OPENVRX_WEAK_COLOUR").as_deref() == Ok("0") {
        cfg.weak_colour = false;
    }
    if fs == 40e6 && cfg.channel_filter == crate::ChannelFilterConfig::default() {
        cfg.channel_filter.min_cutoff_hz = 3.25e6;
        // Opens from here to `cn_hi_db`: any later and white OSD text turns
        // black in short dips of a good signal.
        cfg.channel_filter.cn_lo_db = 2.0;
        cfg.channel_filter.follow_hz = Some(1.75e6);
        // Keeps up with fades of a few milliseconds.
        cfg.channel_filter.cn_smooth = 0.3;
    }
    // FPV cameras move their black level by several IRE within a field when the scene gets bright.
    // The default follows that over dozens of lines, which leaves bands too dark or too bright.
    if fs == 40e6 && cfg.sync.level_noise_ire == crate::SyncConfig::default().level_noise_ire {
        cfg.sync.level_noise_ire = 0.5;
    }
    cfg
}

/// Phase-continuous frequency shift by -f (content at +f moves to 0 Hz):
/// the adapter's tuning grid leaves the channel `shift_hz` off its centre.
#[derive(Default)]
pub struct Shift {
    phase: Complex32,
    f_hz: f64,
    step: Complex32,
    /// Sample index mod 4 on the fs/4 path.
    quarter: usize,
}

impl Shift {
    pub fn run(&mut self, x: &mut [Complex32], f_hz: f64, fs: f64) {
        if f_hz == 0.25 * fs {
            // The adapter's own offset: a shift by -fs/4 is (-j)^n, signs
            // and swaps only, no complex multiply per sample.
            let turn = |z: Complex32, q: usize| match q & 3 {
                0 => z,
                1 => Complex32::new(z.im, -z.re),
                2 => Complex32::new(-z.re, -z.im),
                _ => Complex32::new(-z.im, z.re),
            };
            // Up to the next multiple of 4, whole groups, then the rest.
            let head = ((4 - self.quarter) & 3).min(x.len());
            for (i, z) in x[..head].iter_mut().enumerate() {
                *z = turn(*z, self.quarter + i);
            }
            let body = (x.len() - head) / 4 * 4;
            for g in x[head..head + body].chunks_exact_mut(4) {
                g[1] = Complex32::new(g[1].im, -g[1].re);
                g[2] = Complex32::new(-g[2].re, -g[2].im);
                g[3] = Complex32::new(-g[3].im, g[3].re);
            }
            for (i, z) in x[head + body..].iter_mut().enumerate() {
                *z = turn(*z, i);
            }
            self.quarter = (self.quarter + x.len()) & 3;
            return;
        }
        if self.phase.norm_sqr() == 0.0 {
            self.phase = Complex32::new(1.0, 0.0);
        }
        if f_hz != self.f_hz || self.step.norm_sqr() == 0.0 {
            self.f_hz = f_hz;
            let w = -std::f64::consts::TAU * f_hz / fs;
            self.step = Complex32::new(w.cos() as f32, w.sin() as f32);
        }
        if f_hz == 0.0 {
            return;
        }
        for chunk in x.chunks_mut(1024) {
            let mut p = self.phase;
            for z in chunk.iter_mut() {
                *z *= p;
                p *= self.step;
            }
            // Renormalise against f32 drift once a chunk.
            self.phase = p / p.norm();
        }
    }
}

/// Interpolator length (taps) for the fractional part of the skew.
const TAPS: usize = 8;
/// Samples per window of the skew search, taken every `SKEW_EVERY` blocks
/// until the skew is settled, then every `SKEW_EVERY_SETTLED` (the skew is
/// a property of the hardware; the search only watches it).
const SKEW_WINDOW: usize = 256;
const SKEW_EVERY: u32 = 2;
const SKEW_EVERY_SETTLED: u32 = 32;
/// Skew search windows before the first estimate is applied.
const SKEW_WARMUP: u32 = 24;

/// Settings.
#[derive(Clone, Debug)]
pub struct TwoPathConfig {
    /// Weight update period (s). A fade on a moving quad at 5.8 GHz lasts
    /// a few hundred microseconds.
    pub block_s: f64,
    /// Smoothing of the per-block moments (1 = none).
    pub alpha: f64,
    /// Largest skew searched, either way (s).
    pub max_skew_s: f64,
    /// Fixed skew (samples B leads A) instead of measuring it.
    pub skew: Option<f32>,
    /// SNR (linear) above which an antenna counts as clean: two clean
    /// antennas are weighted alike, so the estimate's noise at high SNR does
    /// not tilt the sum.
    pub snr_cap: f64,
    /// Smallest normalised correlation at the peak lag that moves the skew.
    pub min_coherence: f32,
    /// Weights from the noise covariance (module notes), once the channel
    /// offset is known ([`TwoPath::set_channel_hz`]) and Q has settled.
    pub null_common: bool,
    /// Blocks the noise covariance is averaged over (the common noise is a
    /// property of the setup; the per-path chip gain moves it slowly).
    pub noise_blocks: f64,
}

impl Default for TwoPathConfig {
    fn default() -> Self {
        TwoPathConfig {
            // Longer blocks reduce the frequency of weight updates.
            block_s: 76.8e-6,
            alpha: 0.33,
            max_skew_s: 0.6e-6,
            skew: None,
            snr_cap: 1000.0,
            min_coherence: 0.15,
            null_common: true,
            noise_blocks: 256.0,
        }
    }
}

/// Noise taps (complex band-pass) and their output stride.
const NOISE_TAPS: usize = 48;
const NOISE_STRIDE: usize = 32;
/// Blocks of noise before its covariance is used.
const NOISE_WARMUP: u32 = 32;
/// Diagonal loading of Q, as a share of its mean diagonal: keeps the solve
/// sane if the two antennas' noise were ever (nearly) identical.
const NOISE_LOADING: f64 = 0.01;

/// The two antennas' noise covariance, from a band without the carrier.
struct NoiseCov {
    /// Taps in time order of the samples they multiply (oldest first).
    taps: Vec<Complex32>,
    ha: Vec<Complex32>,
    hb: Vec<Complex32>,
    /// Index in `ha` of the newest sample of the next output.
    next: usize,
    /// This block: sum |a|^2, |b|^2, a conj(b), outputs.
    s: [f64; 4],
    n: u32,
    /// Smoothed per output: E|a|^2, E|b|^2, E a conj(b).
    q: [f64; 4],
    blocks: u32,
}

impl NoiseCov {
    fn new() -> NoiseCov {
        NoiseCov {
            taps: Vec::new(),
            ha: Vec::new(),
            hb: Vec::new(),
            next: NOISE_TAPS - 1,
            s: [0.0; 4],
            n: 0,
            q: [0.0; 4],
            blocks: 0,
        }
    }

    /// Pass band of 0.2 fs centred on `centre_hz`: a Blackman-windowed sinc
    /// turned to that frequency. A common turn of both outputs leaves
    /// a conj(b) alone, so the taps' phase origin does not matter.
    fn tune(&mut self, centre_hz: f64, fs: f64) {
        let fc = 0.1;
        let m = NOISE_TAPS as f64 - 1.0;
        let w0 = std::f64::consts::TAU * centre_hz / fs;
        self.taps = (0..NOISE_TAPS)
            .map(|k| {
                // Tap k multiplies the sample NOISE_TAPS - 1 - k back.
                let d = m - k as f64;
                let x = k as f64 - m / 2.0;
                let sinc = if x.abs() < 1e-9 { 2.0 * fc } else { (std::f64::consts::TAU * fc * x).sin() / (std::f64::consts::PI * x) };
                let u = k as f64 / m;
                let win = 0.42 - 0.5 * (std::f64::consts::TAU * u).cos() + 0.08 * (2.0 * std::f64::consts::TAU * u).cos();
                let h = sinc * win;
                Complex32::new((h * (w0 * d).cos()) as f32, (h * (w0 * d).sin()) as f32)
            })
            .collect();
        self.clear();
        self.q = [0.0; 4];
        self.blocks = 0;
    }

    fn clear(&mut self) {
        self.ha.clear();
        self.hb.clear();
        self.next = NOISE_TAPS - 1;
    }

    fn push(&mut self, a: &[Complex32], b: &[Complex32]) {
        if self.taps.is_empty() {
            return;
        }
        self.ha.extend_from_slice(a);
        self.hb.extend_from_slice(b);
        let t = NOISE_TAPS;
        let mut p = self.next;
        while p < self.ha.len() {
            let [ya, yb] = noise_pair(&self.taps, &self.ha[p + 1 - t..=p], &self.hb[p + 1 - t..=p]);
            let c = ya * yb.conj();
            self.s[0] += ya.norm_sqr() as f64;
            self.s[1] += yb.norm_sqr() as f64;
            self.s[2] += c.re as f64;
            self.s[3] += c.im as f64;
            self.n += 1;
            p += NOISE_STRIDE;
        }
        let keep = self.ha.len().saturating_sub(t - 1);
        self.ha.drain(..keep);
        self.hb.drain(..keep);
        self.next = p - keep;
    }

    fn block_done(&mut self, noise_blocks: f64) {
        if self.n == 0 {
            return;
        }
        self.blocks = self.blocks.saturating_add(1);
        let k = 1.0 / (self.blocks as f64).min(noise_blocks.max(1.0));
        for (q, s) in self.q.iter_mut().zip(&self.s) {
            *q += k * (s / self.n as f64 - *q);
        }
        self.s = [0.0; 4];
        self.n = 0;
    }

    fn ready(&self) -> bool {
        self.blocks >= NOISE_WARMUP && self.q[0] > 0.0 && self.q[1] > 0.0
    }

    fn coherence(&self) -> f32 {
        if self.q[0] > 0.0 && self.q[1] > 0.0 {
            (self.q[2].hypot(self.q[3]) / (self.q[0] * self.q[1]).sqrt()).min(1.0) as f32
        } else {
            0.0
        }
    }
}

/// Independent sums of the kernels below: one running sum is a chain of
/// dependent adds and does not vectorise.
const LANES: usize = 8;

dispatch! {
    /// The noise filter's output for the newest sample of `a` and of `b`.
    fn noise_pair(taps: &[Complex32], a: &[Complex32], b: &[Complex32]) -> [Complex32; 2] {
        let mut acc = [[0f32; LANES]; 4];
        for ((h, a), b) in taps.chunks_exact(LANES).zip(a.chunks_exact(LANES)).zip(b.chunks_exact(LANES)) {
            for l in 0..LANES {
                let (h, x, y) = (h[l], a[l], b[l]);
                acc[0][l] += h.re * x.re - h.im * x.im;
                acc[1][l] += h.re * x.im + h.im * x.re;
                acc[2][l] += h.re * y.re - h.im * y.im;
                acc[3][l] += h.re * y.im + h.im * y.re;
            }
        }
        let s = |r: &[f32; LANES]| r.iter().sum::<f32>();
        [Complex32::new(s(&acc[0]), s(&acc[1])), Complex32::new(s(&acc[2]), s(&acc[3]))]
    }
}

dispatch! {
    /// y[j] = sum_q x[j + q] taps[TAPS - 1 - q].
    fn interpolate(taps: &[f32; TAPS], x: &[Complex32], y: &mut [Complex32]) {
        let n = y.len();
        let x: [&[Complex32]; TAPS] = std::array::from_fn(|q| &x[q..q + n]);
        for (j, y) in y.iter_mut().enumerate() {
            let (mut re, mut im) = (0.0, 0.0);
            for q in 0..TAPS {
                let t = taps[TAPS - 1 - q];
                re += x[q][j].re * t;
                im += x[q][j].im * t;
            }
            *y = Complex32::new(re, im);
        }
    }
}

dispatch! {
    /// Sums of |a|^2, |a|^4, |b|^2, |b|^4 and of a conj(b) (real, imaginary).
    fn block_sums(a: &[Complex32], b: &[Complex32]) -> [[f32; LANES]; 6] {
        let mut acc = [[0f32; LANES]; 6];
        let mut add = |l: usize, x: Complex32, y: Complex32| {
            let pa = x.re * x.re + x.im * x.im;
            let pb = y.re * y.re + y.im * y.im;
            acc[0][l] += pa;
            acc[1][l] += pa * pa;
            acc[2][l] += pb;
            acc[3][l] += pb * pb;
            acc[4][l] += x.re * y.re + x.im * y.im;
            acc[5][l] += x.im * y.re - x.re * y.im;
        };
        let (ca, cb) = (a.chunks_exact(LANES), b.chunks_exact(LANES));
        let (ra, rb) = (ca.remainder(), cb.remainder());
        for (a, b) in ca.zip(cb) {
            for l in 0..LANES {
                add(l, a[l], b[l]);
            }
        }
        for (&x, &y) in ra.iter().zip(rb) {
            add(0, x, y);
        }
        acc
    }
}

dispatch! {
    /// Weighted sum of the antennas, the weights moving in a straight line.
    fn weigh(a: &[Complex32], b: &[Complex32], from: [Complex32; 2], step: [Complex32; 2], out: &mut [Complex32]) {
        for (j, (o, (x, y))) in out.iter_mut().zip(a.iter().zip(b)).enumerate() {
            let wa = from[0] + step[0] * j as f32;
            let wb = from[1] + step[1] * j as f32;
            *o = wa * x + wb * y;
        }
    }
}

/// The largest generalised eigenvector v of (R, Q), 2x2 Hermitian, Q
/// positive definite: R v = lambda Q v. R = [[ra, rc], [rc*, rb]], Q alike.
/// The combiner's output for weights v is v^H x.
fn max_snr_weights(ra: f64, rb: f64, rc: Complex64, qa: f64, qb: f64, qc: Complex64) -> Option<[Complex64; 2]> {
    let det = qa * qb - qc.norm_sqr();
    if !(det > 0.0) {
        return None;
    }
    // M = Q^-1 R.
    let m11 = (qb * ra - qc * rc.conj()) / det;
    let m12 = (qb * rc - qc * rb) / det;
    let m21 = (qa * rc.conj() - qc.conj() * ra) / det;
    let m22 = (qa * rb - qc.conj() * rc) / det;
    let tr = m11 + m22;
    let dm = m11 * m22 - m12 * m21;
    let lam = 0.5 * (tr + (tr * tr - 4.0 * dm).sqrt());
    // Two forms of the same eigenvector: take the better conditioned one.
    let v1 = [m12, lam - m11];
    let v2 = [lam - m22, m21];
    let n = |v: &[Complex64; 2]| v[0].norm_sqr() + v[1].norm_sqr();
    let v = if n(&v1) >= n(&v2) { v1 } else { v2 };
    (n(&v) > 0.0 && n(&v).is_finite()).then_some(v)
}

/// What the combiner sees, for the OSD and status.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TwoPathStats {
    /// Carrier-to-noise of each antenna over the sampled band (dB), as the
    /// weights use it (smoothed over a few blocks).
    pub snr_db: [f32; 2],
    /// Weight magnitudes, the larger one 1.
    pub weight: [f32; 2],
    /// Skew applied (samples B leads A).
    pub skew: f32,
    /// The skew has been measured (or was fixed).
    pub skew_settled: bool,
    /// |correlation| of A and the aligned B over their powers (0..1).
    pub coherence: f32,
    /// The same for the noise band only (0 until measured).
    pub noise_coherence: f32,
    /// The weights come from the noise covariance (`null_common`).
    pub nulling: bool,
}

/// The combiner (see the module notes).
pub struct TwoPath {
    cfg: TwoPathConfig,
    fs: f64,
    block: usize,
    max_lag: usize,
    /// Output latency (samples).
    k: usize,
    /// Input history, `2 k` samples, then the call's chunk.
    xa: Vec<Complex32>,
    xb: Vec<Complex32>,
    /// B at A's instants for the segment in hand (scratch).
    yb: Vec<Complex32>,
    // Skew applied: B delayed by skew_int + taps' fraction.
    skew: f32,
    skew_int: isize,
    taps: [f32; TAPS],
    frac: bool,
    skew_settled: bool,
    /// Normalised |correlation| per lag (-max_lag..=max_lag), smoothed.
    lag_acc: Vec<f32>,
    lag_n: u32,
    blocks: u32,
    // This block so far.
    fill: usize,
    s2: [f64; 2],
    s4: [f64; 2],
    sc: (f64, f64),
    // Smoothed moments.
    m2: [f64; 2],
    m4: [f64; 2],
    c: (f64, f64),
    first: bool,
    snr: [f64; 2],
    /// Weights at the block's first sample, and their step per sample.
    wa: Complex32,
    wb: Complex32,
    wa_step: Complex32,
    wb_step: Complex32,
    /// Channel offset the noise band is placed against (0: not known).
    ch_hz: f64,
    noise: NoiseCov,
    nulling: bool,
}

/// Windowed-sinc taps for the value at position `-frac` relative to tap
/// 3 (taps at offsets +3..-4).
fn interp_taps(frac: f32) -> [f32; TAPS] {
    let mut t = [0f32; TAPS];
    let half = TAPS as f64 / 2.0;
    for (j, v) in t.iter_mut().enumerate() {
        // Tap j reads sample m + 3 - j; the wanted point is m - frac.
        let x = 3.0 - j as f64 + frac as f64;
        let sinc = if x.abs() < 1e-9 { 1.0 } else { (std::f64::consts::PI * x).sin() / (std::f64::consts::PI * x) };
        // Blackman window over (-half, half).
        let u = (x + half) / (2.0 * half);
        let w = 0.42 - 0.5 * (std::f64::consts::TAU * u).cos() + 0.08 * (2.0 * std::f64::consts::TAU * u).cos();
        *v = (sinc * w) as f32;
    }
    let s: f32 = t.iter().sum();
    for v in t.iter_mut() {
        *v /= s;
    }
    t
}

impl TwoPath {
    pub fn new(fs: f64, cfg: TwoPathConfig) -> TwoPath {
        let block = ((cfg.block_s * fs).round() as usize).max(64);
        let max_lag = ((cfg.max_skew_s * fs).ceil() as usize).max(2);
        let k = max_lag + TAPS / 2;
        let mut t = TwoPath {
            fs,
            block,
            max_lag,
            k,
            xa: vec![Complex32::new(0.0, 0.0); 2 * k],
            xb: vec![Complex32::new(0.0, 0.0); 2 * k],
            yb: Vec::new(),
            skew: 0.0,
            skew_int: 0,
            taps: interp_taps(0.0),
            frac: false,
            skew_settled: false,
            lag_acc: vec![0.0; 2 * max_lag + 1],
            lag_n: 0,
            blocks: 0,
            fill: 0,
            s2: [0.0; 2],
            s4: [0.0; 2],
            sc: (0.0, 0.0),
            m2: [0.0; 2],
            m4: [0.0; 2],
            c: (0.0, 0.0),
            first: true,
            snr: [0.0; 2],
            wa: Complex32::new(1.0, 0.0),
            wb: Complex32::new(0.0, 0.0),
            wa_step: Complex32::new(0.0, 0.0),
            wb_step: Complex32::new(0.0, 0.0),
            ch_hz: 0.0,
            noise: NoiseCov::new(),
            nulling: false,
            cfg,
        };
        if let Some(s) = t.cfg.skew {
            t.set_skew(s);
            t.skew_settled = true;
        }
        t
    }

    /// Samples between an input instant and its output.
    pub fn latency(&self) -> usize {
        self.k
    }

    pub fn sample_rate(&self) -> f64 {
        self.fs
    }

    fn set_skew(&mut self, s: f32) {
        let s = s.clamp(-(self.max_lag as f32), self.max_lag as f32);
        self.skew = s;
        let i = s.floor();
        self.skew_int = i as isize;
        let f = s - i;
        self.frac = f > 1e-3;
        self.taps = interp_taps(f);
    }

    /// Where the channel sits in the input (the adapter's offset, +fs/4).
    /// The noise covariance is measured around its mirror, which needs the
    /// channel at least 0.2 fs off centre; nearer, or 0, there is no empty
    /// band and the weights stay maximal ratio. A change starts Q over.
    pub fn set_channel_hz(&mut self, hz: f64) {
        if hz == self.ch_hz {
            return;
        }
        self.ch_hz = hz;
        if hz.abs() >= 0.2 * self.fs && hz.abs() <= 0.3 * self.fs {
            self.noise.tune(-hz, self.fs);
        } else {
            self.noise = NoiseCov::new();
        }
    }

    /// Samples lost on both antennas: the history is dropped (the caller
    /// marks the same gap downstream); weights, skew and Q are kept.
    pub fn gap(&mut self) {
        for z in self.xa.iter_mut().chain(self.xb.iter_mut()) {
            *z = Complex32::new(0.0, 0.0);
        }
        self.noise.clear();
    }

    pub fn stats(&self) -> TwoPathStats {
        let gm = self.wa.norm().max(self.wb.norm()).max(1e-12);
        let db = |s: f64| (10.0 * (s.min(1e4) + 1e-3).log10()) as f32;
        let coh = (self.c.0.hypot(self.c.1) / (self.m2[0] * self.m2[1]).sqrt().max(1e-30)) as f32;
        TwoPathStats {
            snr_db: [db(self.snr[0]), db(self.snr[1])],
            weight: [self.wa.norm() / gm, self.wb.norm() / gm],
            skew: self.skew,
            skew_settled: self.skew_settled,
            coherence: coh.min(1.0),
            noise_coherence: self.noise.coherence(),
            nulling: self.nulling,
        }
    }

    /// Combines `a` and `b` (the same instants of each antenna, DC already
    /// removed) into `out` (cleared first; same length).
    pub fn process(&mut self, a: &[Complex32], b: &[Complex32], out: &mut Vec<Complex32>) {
        assert_eq!(a.len(), b.len());
        out.clear();
        let h = 2 * self.k;
        self.xa.truncate(h);
        self.xb.truncate(h);
        self.xa.extend_from_slice(a);
        self.xb.extend_from_slice(b);
        let n = a.len();
        out.reserve(n);
        let mut i = 0;
        while i < n {
            let m = (n - i).min(self.block - self.fill);
            let every = if self.skew_settled { SKEW_EVERY_SETTLED } else { SKEW_EVERY };
            if self.fill == 0 && self.cfg.skew.is_none() && self.blocks % every == 0 && m >= SKEW_WINDOW {
                self.skew_search(h + i - self.k);
            }
            self.run_segment(h + i, m, out);
            self.fill += m;
            if self.fill == self.block {
                self.block_done();
            }
            i += m;
        }
        // Keep the last h samples as the next call's history.
        let len = self.xa.len();
        self.xa.copy_within(len - h.., 0);
        self.xb.copy_within(len - h.., 0);
        self.xa.truncate(h);
        self.xb.truncate(h);
    }

    /// Outputs for buffer positions p0..p0+m (each the instant p - k).
    ///
    /// Three passes (aligned B, then the block's sums, then the weighted
    /// sum), each a plain loop the compiler vectorises; the sums run in
    /// `LANES` independent accumulators for the same reason (one fused loop
    /// with running float totals does not vectorise).
    fn run_segment(&mut self, p0: usize, m: usize, out: &mut Vec<Complex32>) {
        let k = self.k;
        let fill = self.fill as f32;
        let wa0 = self.wa + self.wa_step * fill;
        let wb0 = self.wb + self.wb_step * fill;
        let (das, dbs) = (self.wa_step, self.wb_step);
        let a_run = &self.xa[p0 - k..p0 - k + m];
        let b0 = (p0 as isize - k as isize - self.skew_int) as usize;

        // 1. B at A's instants.
        let yb = &mut self.yb;
        if self.frac {
            yb.resize(m, Complex32::new(0.0, 0.0));
            interpolate(&self.taps, &self.xb[b0 - 4..b0 - 4 + m + TAPS - 1], yb);
        } else {
            yb.clear();
            yb.extend_from_slice(&self.xb[b0..b0 + m]);
        }

        // 2. The block's sums.
        let acc = block_sums(a_run, yb);
        let sum = |r: &[f32; LANES]| r.iter().map(|&v| v as f64).sum::<f64>();
        self.s2[0] += sum(&acc[0]);
        self.s4[0] += sum(&acc[1]);
        self.s2[1] += sum(&acc[2]);
        self.s4[1] += sum(&acc[3]);
        self.sc.0 += sum(&acc[4]);
        self.sc.1 += sum(&acc[5]);
        if self.cfg.null_common {
            self.noise.push(a_run, yb);
        }

        // 3. Weighted sum, the weights moving in a straight line.
        let base = out.len();
        out.resize(base + m, Complex32::new(0.0, 0.0));
        weigh(a_run, yb, [wa0, wb0], [das, dbs], &mut out[base..]);
    }

    /// One window of the skew search, ending the correlation at buffer
    /// position `t0` (A's instant of the next output).
    fn skew_search(&mut self, t0: usize) {
        let ml = self.max_lag as isize;
        let (xa, xb) = (&self.xa, &self.xb);
        let (mut ea, mut eb) = (0f32, 0f32);
        for j in 0..SKEW_WINDOW {
            ea += xa[t0 + j].norm_sqr();
            eb += xb[t0 + j].norm_sqr();
        }
        let norm = (ea * eb).sqrt();
        if norm <= 0.0 {
            return;
        }
        self.lag_n += 1;
        let beta = (1.0 / self.lag_n as f32).max(1.0 / 128.0);
        for (li, acc) in self.lag_acc.iter_mut().enumerate() {
            let lag = li as isize - ml;
            let (mut r, mut im) = (0f32, 0f32);
            for j in 0..SKEW_WINDOW {
                let x = xa[t0 + j];
                let y = xb[((t0 + j) as isize - lag) as usize];
                r += x.re * y.re + x.im * y.im;
                im += x.im * y.re - x.re * y.im;
            }
            *acc += ((r.hypot(im) / norm) - *acc) * beta;
        }
        if self.lag_n < SKEW_WARMUP {
            return;
        }
        let (pk, &top) = self
            .lag_acc
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .expect("lags");
        if top < self.cfg.min_coherence {
            return;
        }
        let mut est = pk as f32 - ml as f32;
        if pk > 0 && pk + 1 < self.lag_acc.len() {
            let (l, c, r) = (self.lag_acc[pk - 1], top, self.lag_acc[pk + 1]);
            let den = l - 2.0 * c + r;
            if den < 0.0 {
                est += (0.5 * (l - r) / den).clamp(-0.5, 0.5);
            }
        }
        if !self.skew_settled || (est - self.skew).abs() > 0.1 {
            self.set_skew(est);
            self.skew_settled = true;
        }
    }

    fn block_done(&mut self) {
        self.blocks = self.blocks.wrapping_add(1);
        let k = if self.first { 1.0 } else { self.cfg.alpha };
        self.first = false;
        let per = self.fill as f64;
        let mut g = [0f64; 2];
        for t in 0..2 {
            self.m2[t] += k * (self.s2[t] / per - self.m2[t]);
            self.m4[t] += k * (self.s4[t] / per - self.m4[t]);
            let s = (2.0 * self.m2[t] * self.m2[t] - self.m4[t]).max(0.0).sqrt();
            let nz = self.m2[t] - s;
            self.snr[t] = if nz > 0.0 {
                (s / nz).min(1e4)
            } else if self.m2[t] > 0.0 {
                1e4
            } else {
                0.0
            };
            let snr = self.snr[t].min(self.cfg.snr_cap);
            // |w| = sqrt(S) / N, with S / N = snr and S + N = M2.
            g[t] = if self.m2[t] > 0.0 { (snr * (1.0 + snr) / self.m2[t]).sqrt() } else { 0.0 };
            self.s2[t] = 0.0;
            self.s4[t] = 0.0;
        }
        self.c.0 += k * (self.sc.0 / per - self.c.0);
        self.c.1 += k * (self.sc.1 / per - self.c.1);
        self.sc = (0.0, 0.0);
        let fill = self.fill as f32;
        self.fill = 0;
        // Where this block's weights ended, then where the next block goes.
        self.wa += self.wa_step * fill;
        self.wb += self.wb_step * fill;
        let gm = g[0].max(g[1]);
        let cm = self.c.0.hypot(self.c.1);
        let (mut wa, mut wb) = (Complex32::new(1.0, 0.0), Complex32::new(0.0, 0.0));
        if gm > 0.0 && cm > 0.0 {
            wa = Complex32::new((g[0] / gm) as f32, 0.0);
            // a conj(b) has the angle that turns b onto a.
            wb = Complex32::new((g[1] / gm * self.c.0 / cm) as f32, (g[1] / gm * self.c.1 / cm) as f32);
        }
        self.noise.block_done(self.cfg.noise_blocks);
        self.nulling = false;
        if self.cfg.null_common && self.noise.ready() {
            let q = &self.noise.q;
            let load = NOISE_LOADING * 0.5 * (q[0] + q[1]);
            let v = max_snr_weights(
                self.m2[0],
                self.m2[1],
                Complex64::new(self.c.0, self.c.1),
                q[0] + load,
                q[1] + load,
                Complex64::new(q[2], q[3]),
            );
            if let Some(v) = v {
                // Output v^H x: the weights applied are conj(v), the larger 1.
                let top = v[0].norm().max(v[1].norm());
                wa = Complex32::new((v[0].re / top) as f32, (-v[0].im / top) as f32);
                wb = Complex32::new((v[1].re / top) as f32, (-v[1].im / top) as f32);
                self.nulling = true;
            }
        }
        // The same pair turned by the common angle nearest the pair in use.
        let inner = self.wa.conj() * wa + self.wb.conj() * wb;
        let mag = inner.norm();
        if mag > 0.0 {
            let rot = inner.conj() / mag;
            wa *= rot;
            wb *= rot;
        }
        let bl = self.block as f32;
        self.wa_step = (wa - self.wa) / bl;
        self.wb_step = (wb - self.wb) / bl;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testsig::{Rng, SigGen, SigSpec};
    use openvrx_core::{LanePreset, SampleFormat};

    /// FM video at `fs` on two antennas: B leads A by `lead` samples (a
    /// multiple of 0.5: the generator runs at 2 fs), B `b_gain` of A's
    /// amplitude and turned by 1 rad, independent white noise at `snr_db`
    /// on A (same noise power on B). Returns (A, B, clean A).
    fn two_antennas(fs: f64, n: usize, lead: f64, b_gain: f32, snr_db: f64) -> [Vec<Complex32>; 3] {
        let mut gen = SigGen::new(SigSpec {
            sample_format: SampleFormat::from_preset(LanePreset::I8Q8, (120e6 / fs).round() as u32),
            blank_hz: -1.0e6,
            ..SigSpec::default()
        });
        let c = gen.next(2 * n + 128);
        let x2: Vec<Complex32> = c.clean_re.iter().zip(&c.clean_im).map(|(&r, &i)| Complex32::new(r, i)).collect();
        let lead2 = (lead * 2.0).round() as isize;
        let sigma = (10f64.powf(-snr_db / 10.0) / 2.0).sqrt() as f32;
        let (mut ra, mut rb) = (Rng::new(5), Rng::new(6));
        let rot = Complex32::from_polar(b_gain, 1.0);
        let (mut a, mut b, mut s) = (Vec::new(), Vec::new(), Vec::new());
        for k in 0..n {
            let i = 2 * k as isize + 64;
            let sa = x2[i as usize];
            let sb = x2[(i + lead2) as usize] * rot;
            let na = Complex32::new(ra.gauss() as f32, ra.gauss() as f32) * sigma;
            let nb = Complex32::new(rb.gauss() as f32, rb.gauss() as f32) * sigma;
            a.push(sa + na);
            b.push(sb + nb);
            s.push(sa);
        }
        [a, b, s]
    }

    /// SNR (dB) of `y` against the reference `s` (best complex scale).
    fn snr_against(y: &[Complex32], s: &[Complex32]) -> f64 {
        let (mut yr, mut yi, mut ss, mut yy) = (0f64, 0f64, 0f64, 0f64);
        for (&y, &s) in y.iter().zip(s) {
            let (a, b, c, d) = (y.re as f64, y.im as f64, s.re as f64, s.im as f64);
            // y conj(s)
            yr += a * c + b * d;
            yi += b * c - a * d;
            ss += c * c + d * d;
            yy += a * a + b * b;
        }
        let sig = (yr * yr + yi * yi) / ss;
        10.0 * (sig / (yy - sig)).log10()
    }

    fn combine(fs: f64, a: &[Complex32], b: &[Complex32], cfg: TwoPathConfig) -> (Vec<Complex32>, TwoPathStats, usize) {
        let mut t = TwoPath::new(fs, cfg);
        let mut out = Vec::new();
        let mut all = Vec::new();
        for (ca, cb) in a.chunks(8192).zip(b.chunks(8192)) {
            t.process(ca, cb, &mut out);
            all.extend_from_slice(&out);
        }
        (all, t.stats(), t.latency())
    }

    #[test]
    fn measures_the_skew_and_gains_what_maximal_ratio_promises() {
        let fs = 20e6;
        let n = 400_000;
        for lead in [2.5, -1.0, 0.0] {
            let [a, b, s] = two_antennas(fs, n, lead, 0.63, 6.0);
            let (y, st, lat) = combine(fs, &a, &b, TwoPathConfig::default());
            let (y0, _, _) = combine(fs, &a, &b, TwoPathConfig { skew: Some(0.0), ..TwoPathConfig::default() });
            // Skip the first 50 ms (skew warm-up, smoothing).
            let from = 1_000_000.min(n / 4);
            let snr_a = snr_against(&a[from..], &s[from..]);
            let snr_c = snr_against(&y[from + lat..], &s[from..n - lat]);
            let snr_0 = snr_against(&y0[from + lat..], &s[from..n - lat]);
            eprintln!(
                "lead {lead}: skew {:.2} coherence {:.2} snr A {:.2} B {:.2} dB w {:?}; SNR A {snr_a:.2} combined {snr_c:.2} unaligned {snr_0:.2}",
                st.skew, st.coherence, st.snr_db[0], st.snr_db[1], st.weight
            );
            assert!(st.skew_settled);
            assert!((st.skew - lead as f32).abs() < 0.2, "skew {} for {lead}", st.skew);
            // Maximal ratio: 1 + 0.63^2 = +1.46 dB over A alone.
            assert!(snr_c > snr_a + 1.1, "combined {snr_c:.2} vs A {snr_a:.2}");
            if lead != 0.0 {
                assert!(snr_c > snr_0 + 0.5, "alignment gained nothing: {snr_c:.2} vs {snr_0:.2}");
            }
        }
    }

    #[test]
    fn an_antenna_without_signal_is_ignored() {
        let fs = 20e6;
        let n = 200_000;
        let [a, b, s] = two_antennas(fs, n, 2.5, 0.0, 10.0);
        let (y, st, lat) = combine(fs, &a, &b, TwoPathConfig::default());
        let from = n / 4;
        let snr_a = snr_against(&a[from..], &s[from..]);
        let snr_c = snr_against(&y[from + lat..], &s[from..n - lat]);
        eprintln!("dead B: w {:?} SNR A {snr_a:.2} combined {snr_c:.2}", st.weight);
        assert!(st.weight[1] < 0.2, "{:?}", st.weight);
        assert!(snr_c > snr_a - 0.5, "combined {snr_c:.2} vs A {snr_a:.2}");
    }

    #[test]
    fn quarter_shift_matches_the_exact_rotation_across_calls() {
        let fs = 40e6;
        let x: Vec<Complex32> = (0..1001).map(|n| Complex32::new((n as f32 * 0.37).sin(), (n as f32 * 0.11).cos())).collect();
        let mut y = x.clone();
        let mut s = Shift::default();
        let mut at = 0;
        for len in [3, 1, 7, 64, 2, 500, 424] {
            s.run(&mut y[at..at + len], 0.25 * fs, fs);
            at += len;
        }
        for (n, (a, b)) in x.iter().zip(&y).enumerate() {
            let w = -std::f64::consts::TAU * 0.25 * n as f64;
            let want = *a * Complex32::new(w.cos() as f32, w.sin() as f32);
            assert!((want - b).norm() < 1e-5, "n {n}: {want} vs {b}");
        }
    }

    /// Cost per second of 40 MS/s signal (cargo test --release -- --ignored
    /// --nocapture twopath_speed).
    #[test]
    #[ignore]
    fn twopath_speed() {
        let fs = 40e6;
        let n = 4_000_000;
        let [a, b, _] = two_antennas(fs, n, 2.5, 0.63, 6.0);
        for null in [false, true] {
            let mut t = TwoPath::new(fs, TwoPathConfig { null_common: null, ..TwoPathConfig::default() });
            t.set_channel_hz(0.25 * fs);
            let mut out = Vec::new();
            let t0 = std::time::Instant::now();
            for _ in 0..10 {
                for (ca, cb) in a.chunks(16384).zip(b.chunks(16384)) {
                    t.process(ca, cb, &mut out);
                }
            }
            eprintln!("null_common {null}: {:.3} s per s of signal", t0.elapsed().as_secs_f64() / (10.0 * n as f64 / fs));
        }
    }

    /// The envelope C/N estimator reads the combined output's real SNR (white noise, no fade),
    /// so a combined reading under a single antenna's is not the estimator misreading the sum.
    #[test]
    fn envelope_cn_reads_the_combined_snr() {
        use crate::cn::EnvAcc;
        let fs = 40e6;
        let n = 300_000;
        let env_db = |x: &[Complex32]| {
            let mut e = EnvAcc::default();
            for z in x {
                e.add(z.norm_sqr());
            }
            10.0 * e.cn_linear().log10()
        };
        for (gain, snr) in [(1.0f32, 0.0), (0.63, 6.0)] {
            let [a, b, s] = two_antennas(fs, n, 2.5, gain, snr);
            let (y, _, lat) = combine(fs, &a, &b, TwoPathConfig::default());
            let from = n / 3;
            let truth = snr_against(&y[from + lat..], &s[from..n - lat]);
            let got = env_db(&y[from + lat..]);
            eprintln!("gain {gain} snr {snr}: combined true {truth:.2} dB, envelope {got:.2} dB, A {:.2} dB", env_db(&a[from..]));
            assert!((got - truth).abs() < 0.5, "gain {gain} snr {snr}: {got:.2} vs {truth:.2}");
        }
    }

    /// The carrier moved to +fs/4 as the adapter delivers it, then white
    /// noise of total power 1 per antenna: a share `common` of it the same
    /// on both antennas (B's turned by 2.2 rad), the rest independent.
    /// Returns (A, B, A's carrier alone).
    fn common_noise(fs: f64, n: usize, b_gain: f32, snr_db: f64, common: f32) -> [Vec<Complex32>; 3] {
        let [a, b, s] = two_antennas(fs, n, 0.0, b_gain, 80.0);
        let amp = 10f64.powf(snr_db / 20.0) as f32 / (s.iter().map(|z| z.norm_sqr()).sum::<f32>() / n as f32).sqrt();
        let (mut rc, mut ri) = (Rng::new(11), Rng::new(12));
        let sc = (common / 2.0).sqrt();
        let si = ((1.0 - common) / 2.0).sqrt();
        let turn = Complex32::from_polar(1.0, 2.2);
        let mut out = [Vec::new(), Vec::new(), Vec::new()];
        let quarter = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)];
        for k in 0..n {
            let q = quarter[k & 3];
            let up = Complex32::new(q.0, q.1) * amp;
            let c = Complex32::new(rc.gauss() as f32, rc.gauss() as f32) * sc;
            let na = Complex32::new(ri.gauss() as f32, ri.gauss() as f32) * si;
            let nb = Complex32::new(ri.gauss() as f32, ri.gauss() as f32) * si;
            out[0].push(a[k] * up + c + na);
            out[1].push(b[k] * up + c * turn + nb);
            out[2].push(s[k] * up);
        }
        out
    }

    fn combine_at(fs: f64, a: &[Complex32], b: &[Complex32], null: bool) -> (Vec<Complex32>, TwoPathStats, usize) {
        let mut t = TwoPath::new(fs, TwoPathConfig { skew: Some(0.0), null_common: null, ..TwoPathConfig::default() });
        t.set_channel_hz(0.25 * fs);
        let (mut out, mut all) = (Vec::new(), Vec::new());
        for (ca, cb) in a.chunks(8192).zip(b.chunks(8192)) {
            t.process(ca, cb, &mut out);
            all.extend_from_slice(&out);
        }
        (all, t.stats(), t.latency())
    }

    #[test]
    fn nulling_common_noise_beats_maximal_ratio() {
        let fs = 40e6;
        let n = 600_000;
        for (common, want) in [(0.85f32, 3.0), (0.0, -0.3)] {
            let [a, b, s] = common_noise(fs, n, 0.8, 3.0, common);
            let (ym, _, lat) = combine_at(fs, &a, &b, false);
            let (yn, st, _) = combine_at(fs, &a, &b, true);
            let from = n / 3;
            let snr = |y: &[Complex32]| snr_against(&y[from + lat..], &s[from..n - lat]);
            let (sa, sm, sn) = (snr_against(&a[from..], &s[from..]), snr(&ym), snr(&yn));
            eprintln!(
                "common {common}: A {sa:.2} MRC {sm:.2} null {sn:.2} dB, noise coherence {:.3}, nulling {}",
                st.noise_coherence, st.nulling
            );
            assert!(st.nulling);
            assert!((st.noise_coherence - common).abs() < 0.05, "coherence {}", st.noise_coherence);
            assert!(sn > sm + want, "common {common}: null {sn:.2} vs MRC {sm:.2}");
            assert!(sn > sa, "null {sn:.2} vs A {sa:.2}");
        }
    }

    #[test]
    fn max_snr_weights_is_maximal_ratio_without_common_noise() {
        // R = h h^H + Q, Q diagonal: v must be Q^-1 h up to scale.
        let (h0, h1) = (Complex64::new(0.7, 0.2), Complex64::new(-0.3, 0.5));
        let (qa, qb) = (0.5, 2.0);
        let v = max_snr_weights(
            h0.norm_sqr() + qa,
            h1.norm_sqr() + qb,
            h0 * h1.conj(),
            qa,
            qb,
            Complex64::new(0.0, 0.0),
        )
        .expect("weights");
        let want = [h0 / qa, h1 / qb];
        let ratio = v[0] / want[0];
        assert!((v[1] / want[1] - ratio).norm() < 1e-9 * ratio.norm(), "{v:?} vs {want:?}");
    }

    #[test]
    fn interpolator_is_exact_at_zero_and_symmetric_at_half() {
        let t = interp_taps(0.0);
        assert!((t[3] - 1.0).abs() < 1e-6 && t.iter().enumerate().all(|(j, v)| j == 3 || v.abs() < 1e-6));
        let h = interp_taps(0.5);
        for j in 0..TAPS {
            assert!((h[j] - h[TAPS - 1 - j]).abs() < 1e-6, "{h:?}");
        }
    }
}
