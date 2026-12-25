// SPDX-License-Identifier: GPL-3.0-or-later
//! Fine digital frequency shift (NCO) and the complex channel filter.

use crate::config::ChannelFilterConfig;
use crate::filters::{design_lowpass, kaiser_beta, kaiser_len, SymFir};

const NCO_TABLE: usize = 1024;

/// Phase-continuous frequency shifter: multiplies by exp(-j 2 pi f n / fs).
#[derive(Clone, Debug)]
pub struct Nco {
    fs: f64,
    shift_hz: f64,
    /// Phase at the next sample (rad, f64 for long-term accuracy).
    phase: f64,
    tab_c: Vec<f32>,
    tab_s: Vec<f32>,
}

impl Nco {
    pub fn new(fs: f64) -> Nco {
        let mut n = Nco {
            fs,
            shift_hz: f64::NAN,
            phase: 0.0,
            tab_c: vec![1.0; NCO_TABLE],
            tab_s: vec![0.0; NCO_TABLE],
        };
        n.set_shift(0.0);
        n
    }

    pub fn shift_hz(&self) -> f64 {
        self.shift_hz
    }

    /// Sets the shift; takes effect at the next sample, phase-continuous.
    pub fn set_shift(&mut self, hz: f64) {
        if hz == self.shift_hz {
            return;
        }
        self.shift_hz = hz;
        let w = -std::f64::consts::TAU * hz / self.fs;
        // Exact values every 32 entries, a rotation recurrence between
        // (the AFC can retune every block; 2048 libm calls were 40 us).
        let (sw, cw) = w.sin_cos();
        for b in (0..NCO_TABLE).step_by(32) {
            let (mut s, mut c) = (w * b as f64).sin_cos();
            for k in b..(b + 32).min(NCO_TABLE) {
                self.tab_c[k] = c as f32;
                self.tab_s[k] = s as f32;
                let cn = c * cw - s * sw;
                s = s * cw + c * sw;
                c = cn;
            }
        }
    }

    pub fn process(&mut self, re: &mut [f32], im: &mut [f32]) {
        if self.shift_hz == 0.0 {
            return;
        }
        let w = -std::f64::consts::TAU * self.shift_hz / self.fs;
        let n = re.len();
        let mut pos = 0;
        while pos < n {
            let len = (n - pos).min(NCO_TABLE);
            let (s0, c0) = self.phase.sin_cos();
            rotate(
                &mut re[pos..pos + len],
                &mut im[pos..pos + len],
                &self.tab_c[..len],
                &self.tab_s[..len],
                (c0 as f32, s0 as f32),
            );
            self.phase = crate::fastmath::wrap_pi64(self.phase + w * len as f64);
            pos += len;
        }
    }
}

dispatch! {
    /// Multiplies by exp(j (phase0 + table angle)), the start phase given
    /// as (cos, sin).
    fn rotate(r: &mut [f32], i: &mut [f32], tc: &[f32], ts: &[f32], p0: (f32, f32)) {
        let n = r.len().min(i.len()).min(tc.len()).min(ts.len());
        let (r, i, tc, ts) = (&mut r[..n], &mut i[..n], &tc[..n], &ts[..n]);
        let (c0, s0) = p0;
        for k in 0..n {
            let rc = c0 * tc[k] - s0 * ts[k];
            let rs = c0 * ts[k] + s0 * tc[k];
            let (x, y) = (r[k], i[k]);
            r[k] = x * rc - y * rs;
            i[k] = x * rs + y * rc;
        }
    }
}

/// Complex FIR with real (symmetric) coefficients on SoA I/Q. The tap
/// count is fixed when the filter is built, so adaptive cutoff changes
/// never change the group delay.
#[derive(Clone, Debug)]
pub struct ChannelFilter {
    cfg: ChannelFilterConfig,
    fs: f64,
    active: bool,
    taps: usize,
    cutoff_hz: f64,
    fi: SymFir,
    fq: SymFir,
    // Previous filtered IQ and predicted phase increment (rad/sample).
    feedback: (f32, f32, f32),
    /// Tap sets designed so far, by cutoff (f64 bits).
    designs: Vec<(u64, Vec<f32>)>,
}

impl ChannelFilter {
    pub fn new(cfg: &ChannelFilterConfig, fs: f64) -> ChannelFilter {
        let nyq = 0.47 * fs;
        let lowest = if cfg.adaptive {
            (cfg.min_cutoff_hz as f64).min(cfg.cutoff_hz as f64)
        } else {
            cfg.cutoff_hz as f64
        };
        let active = cfg.enabled && lowest < nyq;
        let taps = if active {
            kaiser_len(cfg.atten_db as f64, cfg.transition_hz as f64 / fs, cfg.max_taps)
        } else {
            1
        };
        let mut f = ChannelFilter {
            cfg: cfg.clone(),
            fs,
            active,
            taps,
            cutoff_hz: f64::NAN,
            fi: SymFir::identity(),
            fq: SymFir::identity(),
            feedback: (0.0, 0.0, 0.0),
            designs: Vec::new(),
        };
        f.set_cutoff(cfg.cutoff_hz as f64);
        f
    }

    pub fn delay(&self) -> usize {
        (self.taps - 1) / 2
    }

    pub fn active(&self) -> bool {
        self.active
    }

    /// Current one-sided cutoff (Hz), or fs/2 when inactive.
    pub fn cutoff_hz(&self) -> f64 {
        if self.active {
            self.cutoff_hz.min(0.5 * self.fs)
        } else {
            0.5 * self.fs
        }
    }

    /// Noise bandwidth relative to the full sample-rate band.
    pub fn noise_fraction(&self) -> f64 {
        (2.0 * self.cutoff_hz() / self.fs).min(1.0)
    }

    fn set_cutoff(&mut self, hz: f64) {
        if !self.active || hz == self.cutoff_hz {
            return;
        }
        self.cutoff_hz = hz;
        // Designs are cached: the adaptive cutoff moves between a few
        // quantised values, and a Kaiser design costs microseconds.
        let key = hz.to_bits();
        let h = match self.designs.iter().find(|d| d.0 == key) {
            Some(d) => d.1.clone(),
            None => {
                // The design cutoff is the -6 dB point; place it so the
                // passband edge sits at `hz - transition/2`.
                let h = design_lowpass(
                    self.taps,
                    (hz / self.fs).min(0.5),
                    kaiser_beta(self.cfg.atten_db as f64),
                );
                if self.designs.len() >= 64 {
                    self.designs.remove(0);
                }
                self.designs.push((key, h.clone()));
                h
            }
        };
        self.fi.set_taps(h.clone());
        self.fq.set_taps(h);
    }

    /// Adapts the cutoff to the smoothed C/N (dB).
    pub fn adapt(&mut self, cn_db: f32) {
        if !self.active || !self.cfg.adaptive || !cn_db.is_finite() {
            return;
        }
        let (lo, hi) = (self.cfg.cn_lo_db, self.cfg.cn_hi_db.max(self.cfg.cn_lo_db + 0.1));
        let t = ((cn_db - lo) / (hi - lo)).clamp(0.0, 1.0) as f64;
        let full = self.cfg.cutoff_hz as f64;
        let min = (self.cfg.min_cutoff_hz as f64).min(full);
        let target = min + t * (full - min);
        // Quantise so the filter is not redesigned every block.
        let q = 0.25e6;
        let target = (target / q).round() * q;
        if (target - self.cutoff_hz).abs() >= q * 0.5 {
            self.set_cutoff(target);
        }
    }

    pub fn process(&mut self, re: &mut [f32], im: &mut [f32]) {
        if !self.active {
            return;
        }
        self.fi.process_in_place(re);
        self.fq.process_in_place(im);
        if let Some(hz) = self.cfg.tracking_hz.filter(|&v| v > 0.0) {
            self.track(re, im, hz);
        }
    }

    fn track(&mut self, re: &mut [f32], im: &mut [f32], hz: f32) {
        use crate::fastmath::{atan2, sin_cos};
        let scale = (std::f64::consts::TAU / self.fs) as f32;
        let pole = (-scale * hz).exp();
        let limit = scale * self.cutoff_hz() as f32;
        let (mut x, mut y, mut w) = self.feedback;
        for (i, q) in re.iter_mut().zip(im) {
            // Rotate the previous output forward by the predicted phase.
            // Equivalent to mixing down, low-passing and mixing back up,
            // so the downstream discriminator includes the predicted FM.
            let (s, c) = sin_cos(w);
            *i = (1.0 - pole) * *i + pole * (c * x - s * y);
            *q = (1.0 - pole) * *q + pole * (s * x + c * y);
            let step = atan2(*q * x - *i * y, *i * x + *q * y);
            w += 0.5 * (step.clamp(-limit, limit) - w);
            (x, y) = (*i, *q);
        }
        self.feedback = (x, y, w);
    }

    pub fn reset(&mut self) {
        self.fi.reset();
        self.fq.reset();
        self.feedback = (0.0, 0.0, 0.0);
    }
}

/// Low-pass for an output far narrower than the sample rate: computed at
/// every 8th sample, straight lines between, 8 samples late (a line needs its
/// far end). The grid counts from the reset, so the blocks do not matter.
#[derive(Clone, Debug)]
struct SlowFir {
    /// Zeros in front make the length a multiple of 32.
    taps: Vec<f32>,
    delay: usize,
    buf: Vec<f32>,
    /// Samples since the last grid point (0..SLOW), and the line's ends.
    at: usize,
    ends: (f32, f32),
}

/// Grid of [`SlowFir`] in samples.
const SLOW: usize = 8;

impl SlowFir {
    fn new(h: Vec<f32>) -> SlowFir {
        let mut taps = vec![0.0; h.len().next_multiple_of(32) - h.len()];
        taps.extend_from_slice(&h);
        SlowFir { delay: (h.len() - 1) / 2 + SLOW, buf: vec![0.0; taps.len() - 1], taps, at: 0, ends: (0.0, 0.0) }
    }

    fn delay(&self) -> usize {
        self.delay
    }

    fn reset(&mut self) {
        self.buf.clear();
        self.buf.resize(self.taps.len() - 1, 0.0);
        self.at = 0;
        self.ends = (0.0, 0.0);
    }

    /// Filters `x` into `y` (same length).
    fn process(&mut self, x: &[f32], y: &mut [f32]) {
        self.buf.extend_from_slice(x);
        (self.at, self.ends) = slow_kernel(&self.taps, &self.buf, self.at, self.ends, y);
        self.buf.drain(..x.len());
    }
}

dispatch! {
    /// Lines between sum_j h[j] b[k + j] at the grid points k. Returns the
    /// place on the grid and the line's ends for the next block.
    fn slow_kernel(taps: &[f32], b: &[f32], at: usize, ends: (f32, f32), y: &mut [f32]) -> (usize, (f32, f32)) {
        const W: usize = 32;
        let (l, n) = (taps.len(), y.len());
        let (mut at, mut ends) = (at, ends);
        let mut done = 0;
        while done < n {
            if at == 0 {
                let mut acc = [0.0f32; W];
                for (h, v) in taps.chunks_exact(W).zip(b[done..done + l].chunks_exact(W)) {
                    let h: &[f32; W] = h.try_into().expect("32 taps");
                    let v: &[f32; W] = v.try_into().expect("32 samples");
                    for i in 0..W {
                        acc[i] = h[i].mul_add(v[i], acc[i]);
                    }
                }
                // Added in halves: one after the other, every addition waits
                // for the last, which took longer than the filter itself.
                let mut half = [0.0f32; W / 2];
                for i in 0..W / 2 {
                    half[i] = acc[i] + acc[i + W / 2];
                }
                let mut quarter = [0.0f32; W / 4];
                for i in 0..W / 4 {
                    quarter[i] = half[i] + half[i + W / 4];
                }
                let q = quarter;
                ends = (ends.1, ((q[0] + q[4]) + (q[1] + q[5])) + ((q[2] + q[6]) + (q[3] + q[7])));
            }
            let m = (SLOW - at).min(n - done);
            let step = (ends.1 - ends.0) / SLOW as f32;
            // The whole line at once, of which a block's first and last can
            // need a part.
            let mut line = [0.0f32; SLOW];
            for (i, o) in line.iter_mut().enumerate() {
                *o = ends.0 + step * i as f32;
            }
            match <&mut [f32; SLOW]>::try_from(&mut y[done..done + m]) {
                Ok(o) => *o = line,
                Err(_) => y[done..done + m].copy_from_slice(&line[at..at + m]),
            }
            done += m;
            at = (at + m) % SLOW;
        }
        (at, ends)
    }
}

/// Channel filter that follows the carrier (FM threshold extension).
///
/// A filter fixed on the centre of the video swing hears peak white and sync
/// off to one side: the noise it passes is centred elsewhere than the
/// carrier, so the phase slips toward the centre (dark dots on white, light
/// ones on black). This one demodulates the channel FIR's output once,
/// smooths that frequency, mixes the signal down by it, filters around 0 Hz,
/// demodulates again and adds the smoothed frequency back. Whatever the
/// estimate gets wrong stays in the mixed signal and is demodulated there.
#[derive(Clone, Debug)]
pub struct Follow {
    fs: f64,
    min_hz: f64,
    full_hz: f64,
    lo_db: f32,
    hi_db: f32,
    cutoff_hz: f64,
    beta: f64,
    est: SlowFir,
    fi: SymFir,
    fq: SymFir,
    /// Input waiting for its estimate, and estimate waiting for its output.
    xr: Vec<f32>,
    xi: Vec<f32>,
    w_hist: Vec<f32>,
    prev_in: (f32, f32),
    prev_out: (f32, f32),
    phase: f32,
    d1: Vec<f32>,
    w: Vec<f32>,
    /// Cosine and sine of the last block's mixing angles.
    cos: Vec<f32>,
    sin: Vec<f32>,
    /// Tap sets designed so far, by cutoff (f64 bits).
    designs: Vec<(u64, Vec<f32>)>,
}

impl Follow {
    pub fn new(cfg: &ChannelFilterConfig, fs: f64) -> Option<Follow> {
        let min_hz = cfg.follow_hz.filter(|&v| v > 0.0)? as f64;
        let est_hz = cfg.follow_est_hz as f64;
        let n_est = kaiser_len(30.0, 1.6 * est_hz / fs, 127);
        let est = SlowFir::new(design_lowpass(n_est, est_hz / fs, kaiser_beta(30.0)));
        let n = kaiser_len(cfg.atten_db as f64, cfg.transition_hz as f64 / fs, cfg.max_taps);
        let beta = kaiser_beta(cfg.atten_db as f64);
        let h = design_lowpass(n, min_hz / fs, beta);
        let mut f = Follow {
            fs,
            min_hz,
            full_hz: (cfg.cutoff_hz as f64).max(min_hz),
            lo_db: cfg.follow_lo_db,
            hi_db: cfg.follow_hi_db,
            cutoff_hz: min_hz,
            beta,
            est,
            fi: SymFir::new(h.clone()),
            fq: SymFir::new(h),
            xr: Vec::new(),
            xi: Vec::new(),
            w_hist: Vec::new(),
            prev_in: (0.0, 0.0),
            prev_out: (0.0, 0.0),
            phase: 0.0,
            d1: Vec::new(),
            w: Vec::new(),
            cos: Vec::new(),
            sin: Vec::new(),
            designs: Vec::new(),
        };
        f.reset();
        Some(f)
    }

    pub fn delay(&self) -> usize {
        self.est.delay() + self.fi.delay()
    }

    pub fn cutoff_hz(&self) -> f64 {
        self.cutoff_hz
    }

    /// Cosine and sine of the angles the last block was mixed down by, in
    /// exchange for two buffers to write the next ones into.
    pub fn swap_mixer(&mut self, [cos, sin]: &mut [Vec<f32>; 2]) {
        std::mem::swap(&mut self.cos, cos);
        std::mem::swap(&mut self.sin, sin);
    }

    /// How many samples those angles are behind the input.
    pub fn mixer_delay(&self) -> usize {
        self.est.delay()
    }

    pub fn reset(&mut self) {
        self.est.reset();
        self.fi.reset();
        self.fq.reset();
        self.xr = vec![0.0; self.est.delay()];
        self.xi = vec![0.0; self.est.delay()];
        self.w_hist = vec![0.0; self.fi.delay()];
        self.prev_in = (0.0, 0.0);
        self.prev_out = (0.0, 0.0);
        self.phase = 0.0;
    }

    pub fn adapt(&mut self, cn_db: f32) {
        if !cn_db.is_finite() {
            return;
        }
        let t = ((cn_db - self.lo_db) / (self.hi_db - self.lo_db).max(0.1)).clamp(0.0, 1.0) as f64;
        let q = 0.25e6;
        let c = ((self.min_hz + t * (self.full_hz - self.min_hz)) / q).round() * q;
        if (c - self.cutoff_hz).abs() >= 0.5 * q {
            self.cutoff_hz = c;
            let key = c.to_bits();
            let h = match self.designs.iter().find(|d| d.0 == key) {
                Some(d) => d.1.clone(),
                None => {
                    let h = design_lowpass(self.fi.len(), (c / self.fs).min(0.5), self.beta);
                    self.designs.push((key, h.clone()));
                    h
                }
            };
            self.fi.set_taps(h.clone());
            self.fq.set_taps(h);
        }
    }

    /// `re`, `im`: in, the channel FIR's output; out, the followed signal at
    /// 0 Hz, whose envelope the click repair judges. `d`: rad per sample in
    /// the input's frame. `legal`: range the first frequency is held to
    /// before it is smoothed, so a slip pulls the estimate less.
    ///
    /// Works through the block in pieces, so that all it touches stays in the
    /// first-level cache.
    pub fn process(&mut self, re: &mut [f32], im: &mut [f32], legal: Option<(f32, f32)>, d: &mut [f32]) {
        // Whole groups of eight for `mix_down`: the result does not depend on it.
        const PIECE: usize = 512;
        let n = re.len();
        let (mut cos, mut sin) = (std::mem::take(&mut self.cos), std::mem::take(&mut self.sin));
        cos.resize(n, 0.0);
        sin.resize(n, 0.0);
        for from in (0..n).step_by(PIECE) {
            let part = from..(from + PIECE).min(n);
            let mixer = (&mut cos[part.clone()], &mut sin[part.clone()]);
            self.piece(&mut re[part.clone()], &mut im[part.clone()], legal, mixer, &mut d[part]);
        }
        (self.cos, self.sin) = (cos, sin);
    }

    fn piece(&mut self, re: &mut [f32], im: &mut [f32], legal: Option<(f32, f32)>, (cos, sin): (&mut [f32], &mut [f32]), d: &mut [f32]) {
        let n = re.len();
        self.d1.resize(n, 0.0);
        self.w.resize(n, 0.0);
        crate::vmath::polar(re, im, self.prev_in, &mut self.d1);
        self.prev_in = (re[n - 1], im[n - 1]);
        if let Some((a, b)) = legal {
            hold(&mut self.d1, a, b);
        }
        self.est.process(&self.d1, &mut self.w);
        self.xr.extend_from_slice(re);
        self.xi.extend_from_slice(im);
        self.phase = mix_down(&self.xr[..n], &self.xi[..n], &self.w, self.phase, re, im, cos, sin);
        self.xr.drain(..n);
        self.xi.drain(..n);
        self.fi.process_in_place(re);
        self.fq.process_in_place(im);
        crate::vmath::polar(re, im, self.prev_out, d);
        self.prev_out = (re[n - 1], im[n - 1]);
        self.w_hist.extend_from_slice(&self.w);
        for (o, &w) in d.iter_mut().zip(&self.w_hist) {
            *o += w;
        }
        self.w_hist.drain(..n);
    }
}

dispatch! {
    /// Clamps to [a, b].
    fn hold(v: &mut [f32], a: f32, b: f32) {
        for x in v {
            *x = x.max(a).min(b);
        }
    }
}

dispatch! {
    /// (re, im) = x exp(-j ph), ph the running sum of `w` from `ph0`.
    /// Returns the last phase. Eight samples at a time: a running sum within
    /// the eight, so only the start phase is carried serially. `cos` and
    /// `sin` receive those of `ph`.
    #[allow(clippy::too_many_arguments)]
    fn mix_down(xr: &[f32], xi: &[f32], w: &[f32], ph0: f32, re: &mut [f32], im: &mut [f32], cos: &mut [f32], sin: &mut [f32]) -> f32 {
        use crate::fastmath::{sin_cos, wrap_pi};
        const W: usize = 8;
        let n = xr.len().min(xi.len()).min(w.len()).min(re.len()).min(im.len()).min(cos.len()).min(sin.len());
        let full = n / W * W;
        let mut ph = ph0;
        for k in (0..full).step_by(W) {
            let mut p: [f32; W] = w[k..k + W].try_into().expect("8 lanes");
            for step in [1, 2, 4] {
                let q = p;
                for l in step..W {
                    p[l] += q[l - step];
                }
            }
            let x: &[f32; W] = xr[k..k + W].try_into().expect("8 lanes");
            let y: &[f32; W] = xi[k..k + W].try_into().expect("8 lanes");
            let (mut a, mut b, mut cs, mut sn) = ([0.0f32; W], [0.0f32; W], [0.0f32; W], [0.0f32; W]);
            for l in 0..W {
                let (s, c) = sin_cos(ph + p[l]);
                a[l] = x[l] * c + y[l] * s;
                b[l] = y[l] * c - x[l] * s;
                cs[l] = c;
                sn[l] = s;
            }
            re[k..k + W].copy_from_slice(&a);
            im[k..k + W].copy_from_slice(&b);
            cos[k..k + W].copy_from_slice(&cs);
            sin[k..k + W].copy_from_slice(&sn);
            ph = wrap_pi(ph + p[W - 1]);
        }
        for k in full..n {
            ph = wrap_pi(ph + w[k]);
            let (s, c) = sin_cos(ph);
            re[k] = xr[k] * c + xi[k] * s;
            im[k] = xi[k] * c - xr[k] * s;
            (cos[k], sin[k]) = (c, s);
        }
        ph
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slow_fir_matches_the_full_filter_in_any_blocks() {
        let h = design_lowpass(127, 0.01, kaiser_beta(30.0));
        let mut rng = crate::testsig::Rng::new(3);
        let x: Vec<f32> = (0..20_000).map(|k| (k as f32 * 0.04).sin() + rng.gauss() as f32).collect();
        let mut full = vec![0.0; x.len()];
        SymFir::new(h.clone()).process(&x, &mut full);
        let mut want = vec![0.0; SLOW];
        want.extend_from_slice(&full[..x.len() - SLOW]);
        for blocks in [vec![2048], vec![1, 7, 2048, 3, 64]] {
            let mut f = SlowFir::new(h.clone());
            let (mut got, mut at, mut b) = (vec![0.0; x.len()], 0, 0);
            while at < x.len() {
                let end = (at + blocks[b % blocks.len()]).min(x.len());
                f.process(&x[at..end], &mut got[at..end]);
                (at, b) = (end, b + 1);
            }
            let rms = |v: &mut dyn Iterator<Item = f32>| (v.map(|e| e * e).sum::<f32>() / x.len() as f32).sqrt();
            let err = rms(&mut got.iter().zip(&want).map(|(a, b)| a - b)) / rms(&mut want.iter().copied());
            assert!(err < 0.02, "error {err}");
        }
    }

    /// Cost of the stages, ms per 1/60 s field at 40 MS/s (cargo test --release -p openvrx-dsp follow_cost -- --ignored --nocapture).
    #[test]
    #[ignore]
    fn follow_cost() {
        let n = 2048;
        let blocks = 326;
        let mut rng = crate::testsig::Rng::new(9);
        let src: Vec<f32> = (0..2 * n).map(|_| rng.gauss() as f32).collect();
        let cfg = ChannelFilterConfig { follow_hz: Some(1.75e6), ..Default::default() };
        let mut f = Follow::new(&cfg, 40e6).unwrap();
        let mut d = vec![0.0; n];
        let mut time = |name: &str, run: &mut dyn FnMut(&mut [f32], &mut [f32], &mut [f32])| {
            let mut best = f64::MAX;
            for _ in 0..12 {
                let t = std::time::Instant::now();
                for _ in 0..blocks {
                    let (mut re, mut im) = (src[..n].to_vec(), src[n..].to_vec());
                    run(&mut re, &mut im, &mut d);
                }
                best = best.min(t.elapsed().as_secs_f64() * 1e3);
            }
            eprintln!("{name:16} {best:.2} ms");
        };
        time("follow, all", &mut |re, im, d| f.process(re, im, Some((-1.0, 1.0)), d));
        time("copy only", &mut |_, _, _| ());
        let h = design_lowpass(127, 0.01, kaiser_beta(30.0));
        let (mut full, mut slow) = (SymFir::new(h.clone()), SlowFir::new(h));
        time("estimate, full", &mut |re, _, d| full.process(re, d));
        time("estimate, slow", &mut |re, _, d| slow.process(re, d));
        let (mut a, mut b) = (SymFir::new(f.fi.taps().to_vec()), SymFir::new(f.fi.taps().to_vec()));
        eprintln!("{} taps", a.len());
        time("two filters", &mut |re, im, _| {
            a.process_in_place(re);
            b.process_in_place(im);
        });
        time("demodulate", &mut |re, im, d| crate::vmath::polar(re, im, (1.0, 0.0), d));
        let w = vec![0.01; n];
        time("mix down", &mut |re, im, _| {
            let (x, y) = (re.to_vec(), im.to_vec());
            mix_down(&x, &y, &w, 0.0, re, im, &mut vec![0.0; n], &mut vec![0.0; n]);
        });
    }

    #[test]
    fn tracking_preserves_offset_tone_across_blocks() {
        let mut f = ChannelFilter::new(&ChannelFilterConfig::default(), 40e6);
        let mut x: Vec<_> = (0..512).map(|k| (0.5 * k as f32).cos()).collect();
        let mut y: Vec<_> = (0..512).map(|k| (0.5 * k as f32).sin()).collect();
        for (i, q) in x.chunks_mut(17).zip(y.chunks_mut(17)) {
            f.track(i, q, 2e6);
        }
        assert!((f.feedback.2 - 0.5).abs() < 0.001);
        assert!((x[511].hypot(y[511]) - 1.0).abs() < 0.001);
        f.reset();
        assert_eq!(f.feedback, (0.0, 0.0, 0.0));
    }

    fn follow_cfg() -> ChannelFilterConfig {
        ChannelFilterConfig {
            min_cutoff_hz: 3.25e6,
            follow_hz: Some(1.75e6),
            ..ChannelFilterConfig::default()
        }
    }

    /// FM (rad per sample `w`) plus noise at `cn_db` in the full band.
    fn fm(w: &[f32], cn_db: f32) -> (Vec<f32>, Vec<f32>) {
        let mut rng = crate::testsig::Rng::new(5);
        let s = 10f64.powf(-cn_db as f64 / 20.0) / std::f64::consts::SQRT_2;
        let mut ph = 0.0f64;
        w.iter()
            .map(|&w| {
                ph += w as f64;
                ((ph.cos() + s * rng.gauss()) as f32, (ph.sin() + s * rng.gauss()) as f32)
            })
            .unzip()
    }

    #[test]
    fn follow_keeps_timing_and_does_not_depend_on_blocks() {
        let k = (std::f64::consts::TAU / 40e6) as f32;
        // Steps between -2.2 and +2.3 MHz, 200 samples (5 us) each.
        let w: Vec<f32> = (0..6000).map(|n| k * if (n / 200) % 2 == 0 { -2.2e6 } else { 2.3e6 }).collect();
        let run = |cn: f32, blocks: &[usize]| {
            let (mut re, mut im) = fm(&w, 60.0);
            let mut f = Follow::new(&follow_cfg(), 40e6).unwrap();
            f.adapt(cn);
            let mut d = vec![0.0; w.len()];
            let (mut p, mut j) = (0, 0);
            while p < w.len() {
                let e = (p + blocks[j % blocks.len()]).min(w.len());
                f.process(&mut re[p..e], &mut im[p..e], None, &mut d[p..e]);
                (p, j) = (e, j + 1);
            }
            (d, f.delay(), f.cutoff_hz())
        };
        for (cn, cutoff) in [(0.0, 1.75e6), (20.0, 8e6)] {
            let (a, delay, c) = run(cn, &[2048]);
            assert_eq!(c, cutoff);
            let (b, ..) = run(cn, &[17, 600, 1, 333]);
            for n in 400..w.len() - delay {
                assert!((a[n + delay] - b[n + delay]).abs() < 1e-3, "block size matters at {n}");
                // The middle of each step is exact, at the reported delay.
                if (60..140).contains(&(n % 200)) {
                    assert!((a[n + delay] - w[n]).abs() < 0.03 * k * 4.5e6, "n={n}");
                }
            }
        }
    }

    /// Peak white near threshold: the fixed 2 MHz filter slips toward its
    /// centre again and again, the following one hardly ever.
    #[test]
    fn follow_stops_slips_on_peak_white() {
        let k = (std::f64::consts::TAU / 40e6) as f32;
        let w = vec![2.3e6 * k; 400_000];
        let mean = |d: &[f32]| d[2000..].iter().map(|&x| x as f64).sum::<f64>() / (d.len() - 2000) as f64;
        // Each slip takes one turn (2 pi) out of the summed frequency.
        let slips = |d: &[f32]| (w[0] as f64 - mean(d)) * (d.len() - 2000) as f64 / std::f64::consts::TAU;
        let (re0, im0) = fm(&w, -2.0);
        let mut d = vec![0.0; w.len()];
        let (mut re, mut im) = (re0.clone(), im0.clone());
        let mut fixed = ChannelFilter::new(&ChannelFilterConfig::default(), 40e6);
        fixed.adapt(-2.0);
        fixed.process(&mut re, &mut im);
        crate::vmath::polar(&re, &im, (0.0, 0.0), &mut d);
        let before = slips(&d);
        let (mut re, mut im) = (re0, im0);
        let mut wide = ChannelFilter::new(&follow_cfg(), 40e6);
        wide.adapt(-2.0);
        wide.process(&mut re, &mut im);
        Follow::new(&follow_cfg(), 40e6).unwrap().process(&mut re, &mut im, Some((-2.2e6 * k, 2.3e6 * k)), &mut d);
        let after = slips(&d);
        eprintln!("slips in 10 ms of white: fixed 2 MHz {before:.0}, following {after:.0}");
        assert!(before > 500.0 && after.abs() < 0.1 * before, "{before} {after}");
    }

    #[test]
    fn nco_shifts_tone_phase_continuously() {
        let fs = 13.333e6;
        let mut n = Nco::new(fs);
        n.set_shift(1.234e6);
        let f0 = 2.0e6;
        let len = 5000;
        let mut re: Vec<f32> = (0..len)
            .map(|k| (std::f64::consts::TAU * f0 * k as f64 / fs).cos() as f32)
            .collect();
        let mut im: Vec<f32> = (0..len)
            .map(|k| (std::f64::consts::TAU * f0 * k as f64 / fs).sin() as f32)
            .collect();
        // Odd block sizes exercise the phase carry.
        let mut p = 0;
        for b in [17usize, 1000, 2500, 1483] {
            n.process(&mut re[p..p + b], &mut im[p..p + b]);
            p += b;
        }
        for k in 0..len {
            let a = std::f64::consts::TAU * (f0 - 1.234e6) * k as f64 / fs;
            assert!((re[k] as f64 - a.cos()).abs() < 1e-4, "k={k}");
            assert!((im[k] as f64 - a.sin()).abs() < 1e-4, "k={k}");
        }
    }

    #[test]
    fn channel_filter_adapts_without_delay_change() {
        let cfg = ChannelFilterConfig::default();
        let fs = 26.667e6;
        let mut f = ChannelFilter::new(&cfg, fs);
        assert!(f.active());
        let d = f.delay();
        f.adapt(20.0);
        assert_eq!(f.cutoff_hz(), 8.0e6);
        f.adapt(0.0);
        assert_eq!(f.cutoff_hz(), 2.0e6);
        f.adapt(6.0);
        assert!((f.cutoff_hz() - 5.0e6).abs() < 1.0);
        assert_eq!(f.delay(), d);
        // At 13.33 MS/s the 8 MHz cutoff is above Nyquist but adaptation
        // keeps it active.
        let f13 = ChannelFilter::new(&cfg, 13.333e6);
        assert!(f13.active());
        let off = ChannelFilter::new(
            &ChannelFilterConfig {
                adaptive: false,
                ..cfg
            },
            13.333e6,
        );
        assert!(!off.active());
        assert_eq!(off.delay(), 0);
    }
}
