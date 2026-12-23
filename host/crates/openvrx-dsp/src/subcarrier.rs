// SPDX-License-Identifier: GPL-3.0-or-later
//! Colour from a weak FM signal, taken from the I/Q beside the video path.
//!
//! The filters that keep the picture watchable near the FM threshold (the
//! carrier-following filter at 1.75 MHz, the video low-pass at 2 MHz) also
//! remove the colour subcarrier at 3.58 MHz. Colour is a small phase
//! modulation, so its two sidebands can be read directly against the
//! carrier instead: mix the unfiltered signal down by the followed
//! frequency, multiply by the conjugate of its own low-passed carrier, and
//! keep the quadrature part around the subcarrier. No angle is taken, so
//! there are no clicks and no threshold: the noise is 2 / CNR per burst at
//! any C/N.
//!
//! The output is the complex colour signal against an ideal subcarrier
//! counted in absolute input samples, one value per 16 samples (NTSC,
//! 40 MS/s). Its phase zero is arbitrary, but the same for burst and picture.
//!
//! Carrier and sidebands lie within 4.3 MHz, so after the mixer everything
//! runs at 10 MS/s: a short filter with its zero at 20 MHz, a half-band
//! filter, then the carrier, the quadrature part and the band-pass.

use crate::filters::design_lowpass;
use std::f64::consts::TAU;

/// Input samples per output value.
pub const DECIM: usize = 16;
/// The NTSC subcarrier is exactly 63 cycles per 704 samples at 40 MS/s.
const CYCLES: u64 = 63;
const PERIOD: u64 = 704;
/// Multiples of `DECIM` in the period.
const TURNS: usize = PERIOD as usize / DECIM;
/// Input samples taken to the low rate at a time.
const PIECE: usize = 1024;
/// Input samples per sample at the low rate, and low-rate samples per output.
const LOW: usize = 4;
const PER_OUT: usize = DECIM / LOW;
/// Input samples one low-rate sample reads, and the index of their centre
/// (which is half a sample further).
const REACH: usize = 24;
const CENTRE: usize = 11;
/// Taps at the low rate: carrier low-pass (odd), band-pass (last one 0).
const REF_TAPS: usize = 9;
const BAND_TAPS: usize = 24;

/// Colour values with the input index of the first one.
#[derive(Clone, Debug, Default)]
pub struct Baseband {
    pub first: u64,
    pub uv: Vec<[f32; 2]>,
}

/// See the module text. One per receiver.
#[derive(Clone, Debug)]
pub struct Subcarrier {
    half_band: [f32; 4],
    /// Centre tap, then the taps on both sides.
    ref_taps: [f32; REF_TAPS / 2 + 1],
    band: [[f32; BAND_TAPS]; 2],
    /// Cosine and sine of the subcarrier at the multiples of `DECIM`.
    turns: [Vec<f32>; 2],
    /// Scratch of the band-pass: its input by phase, its output.
    phases: [Vec<f32>; PER_OUT],
    wide: [Vec<f32>; 2],
    /// Unfiltered input waiting for the followed frequency.
    raw: [Vec<f32>; 2],
    /// Samples to drop so that the low rate falls on multiples of `DECIM`.
    skip: usize,
    /// Mixed signal.
    mix: [Vec<f32>; 2],
    /// Low rate: input by phase, even and odd half-rate samples (scratch),
    /// then the signal.
    dealt: [Vec<f32>; LOW],
    even: Vec<f32>,
    odd: Vec<f32>,
    low: [Vec<f32>; 2],
    /// Quadrature part, `quad_first` = input index of its first sample.
    quad: Vec<f32>,
    quad_first: i64,
    carrier: [Vec<f32>; 2],
    /// Mean carrier power, for the floor of the division.
    power: f32,
}

impl Subcarrier {
    pub fn new(fs: f64) -> Subcarrier {
        debug_assert_eq!(fs, 40e6);
        // Half-band: every second tap but the centre is 0.
        let h = design_lowpass(11, 0.25, 3.0);
        let c = design_lowpass(REF_TAPS, 1.3e6 / fs * LOW as f64, 3.0);
        let b = design_lowpass(BAND_TAPS - 1, 0.65e6 / fs * LOW as f64, 4.0);
        let mut band = [[0.0; BAND_TAPS]; 2];
        let angle = |at: f64| (TAU * CYCLES as f64 / PERIOD as f64 * at).sin_cos();
        for (j, &h) in b.iter().enumerate() {
            // The taps count the subcarrier from their centre; the samples
            // are half an input sample after their index.
            let (s, c) = angle((LOW * j) as f64 - (LOW * (BAND_TAPS / 2 - 1)) as f64 + 0.5);
            band[0][j] = h * c as f32;
            band[1][j] = -h * s as f32;
        }
        Subcarrier {
            half_band: [h[5], h[4], h[2], h[0]],
            ref_taps: std::array::from_fn(|k| c[REF_TAPS / 2 + k]),
            band,
            turns: [
                (0..8 * TURNS).map(|k| angle((k % TURNS * DECIM) as f64).1 as f32).collect(),
                (0..8 * TURNS).map(|k| angle((k % TURNS * DECIM) as f64).0 as f32).collect(),
            ],
            phases: Default::default(),
            wide: Default::default(),
            raw: Default::default(),
            skip: 0,
            mix: Default::default(),
            dealt: Default::default(),
            even: Vec::new(),
            odd: Vec::new(),
            low: Default::default(),
            quad: Vec::new(),
            quad_first: 0,
            carrier: Default::default(),
            power: 0.0,
        }
    }

    /// Starts over at input index `start`, with the mixing angles `delay`
    /// samples behind the input.
    pub fn restart(&mut self, start: u64, delay: usize) {
        for b in &mut self.raw {
            b.clear();
            b.resize(delay, 0.0);
        }
        for b in self.mix.iter_mut().chain(&mut self.low) {
            b.clear();
        }
        self.quad.clear();
        self.power = 0.0;
        // First quadrature sample: the centre tap of the band-pass is then
        // on a multiple of DECIM.
        let first = start as i64 - delay as i64;
        let lead = (CENTRE + LOW * (REF_TAPS / 2) + LOW * (BAND_TAPS / 2 - 1)) as i64;
        self.skip = (-(first + lead)).rem_euclid(DECIM as i64) as usize;
        self.quad_first = first + self.skip as i64 + (CENTRE + LOW * (REF_TAPS / 2)) as i64;
    }

    /// Takes the input as it was before the channel filter.
    pub fn input(&mut self, re: &[f32], im: &[f32]) {
        self.raw[0].extend_from_slice(re);
        self.raw[1].extend_from_slice(im);
    }

    /// Mixes the next samples down by the angles whose cosine and sine are
    /// given and appends the colour values that are complete to `out`.
    pub fn process(&mut self, cos: &[f32], sin: &[f32], out: &mut Baseband) {
        let n = cos.len();
        let drop = self.skip.min(n);
        self.skip -= drop;
        let mut from = drop;
        while from < n {
            // Short pieces, so that all of it stays in the first-level cache.
            let to = (from + PIECE).min(n);
            let [mr, mi] = &mut self.mix;
            let at = mr.len();
            mr.resize(at + to - from, 0.0);
            mi.resize(at + to - from, 0.0);
            let part = from..to;
            rotate_down(&self.raw[0][part.clone()], &self.raw[1][part.clone()], &cos[part.clone()], &sin[part], &mut mr[at..], &mut mi[at..]);
            from = to;
            // To 10 MS/s: sample q reads mix[4 q .. 4 q + 24].
            if mr.len() < REACH {
                continue;
            }
            let count = (mr.len() - REACH) / LOW + 1;
            for (m, low) in self.mix.iter_mut().zip(&mut self.low) {
                self.even.resize(count + 5, 0.0);
                self.odd.resize(count + 5, 0.0);
                for p in &mut self.dealt {
                    p.resize(count + 5, 0.0);
                }
                by_phase(&m[..LOW * (count + 5)], &mut self.dealt);
                halve(&self.dealt, &mut self.even, &mut self.odd);
                let at = low.len();
                low.resize(at + count, 0.0);
                half_band(&self.half_band, &self.even, &self.odd, &mut low[at..]);
                m.drain(..LOW * count);
            }
        }
        self.raw[0].drain(..n);
        self.raw[1].drain(..n);

        // Carrier and quadrature part.
        let have = self.low[0].len();
        if have >= REF_TAPS {
            let m = have - REF_TAPS + 1;
            let [lr, li] = &mut self.low;
            let [cr, ci] = &mut self.carrier;
            cr.resize(m, 0.0);
            ci.resize(m, 0.0);
            smooth(&self.ref_taps, lr, cr);
            smooth(&self.ref_taps, li, ci);
            let some = m.div_ceil(8) as f32;
            let p = cr.iter().zip(ci.iter()).step_by(8).map(|(a, b)| a * a + b * b).sum::<f32>() / some;
            self.power = if self.power > 0.0 { self.power + 0.1 * (p - self.power) } else { p };
            let q0 = self.quad.len();
            self.quad.resize(q0 + m, 0.0);
            let c = REF_TAPS / 2;
            quadrature(&lr[c..c + m], &li[c..c + m], cr, ci, 0.05 * self.power + 1e-9, &mut self.quad[q0..]);
            lr.drain(..m);
            li.drain(..m);
        }

        if self.quad.len() < BAND_TAPS {
            return;
        }
        let count = (self.quad.len() - BAND_TAPS) / PER_OUT + 1;
        let centre = self.quad_first + (LOW * (BAND_TAPS / 2 - 1)) as i64;
        debug_assert_eq!(centre.rem_euclid(DECIM as i64), 0);
        // Values from before the stream's first sample are not used.
        let early = (-centre).max(0) as usize / DECIM;
        let each = count + BAND_TAPS / PER_OUT - 1;
        for p in &mut self.phases {
            p.resize(each, 0.0);
        }
        by_phase(&self.quad[..each * PER_OUT], &mut self.phases);
        for w in &mut self.wide {
            w.resize(count, 0.0);
        }
        let [re, im] = &mut self.wide;
        band_pass(&self.band[0], &self.phases, re);
        band_pass(&self.band[1], &self.phases, im);
        if out.uv.is_empty() {
            out.first = (centre + (early * DECIM) as i64) as u64;
        }
        let mut g = early.min(count);
        while g < count {
            // The table holds eight periods in a row.
            let at = (centre.rem_euclid(PERIOD as i64) as usize / DECIM + g) % TURNS;
            let m = (count - g).min(7 * TURNS);
            let len = out.uv.len();
            out.uv.resize(len + m, [0.0; 2]);
            turn(&re[g..g + m], &im[g..g + m], &self.turns[0][at..at + m], &self.turns[1][at..at + m], &mut out.uv[len..]);
            g += m;
        }
        self.quad.drain(..count * PER_OUT);
        self.quad_first += (count * DECIM) as i64;
    }
}

dispatch! {
    /// out = x exp(-j angle).
    fn rotate_down(xr: &[f32], xi: &[f32], c: &[f32], s: &[f32], re: &mut [f32], im: &mut [f32]) {
        let n = re.len();
        let (xr, xi, c, s, im) = (&xr[..n], &xi[..n], &c[..n], &s[..n], &mut im[..n]);
        for k in 0..n {
            re[k] = xr[k] * c[k] + xi[k] * s[k];
            im[k] = xi[k] * c[k] - xr[k] * s[k];
        }
    }
}

dispatch! {
    /// The same into pairs.
    fn turn(xr: &[f32], xi: &[f32], c: &[f32], s: &[f32], out: &mut [[f32; 2]]) {
        let n = out.len();
        let (xr, xi, c, s) = (&xr[..n], &xi[..n], &c[..n], &s[..n]);
        for k in 0..n {
            out[k] = [xr[k] * c[k] + xi[k] * s[k], xi[k] * c[k] - xr[k] * s[k]];
        }
    }
}

dispatch! {
    /// Taps 1 3 3 1 at every second sample of the input dealt out by
    /// `by_phase`, even and odd outputs apart. The last odd one would read
    /// past the end and is left alone.
    fn halve(x: &[Vec<f32>; LOW], even: &mut [f32], odd: &mut [f32]) {
        let n = even.len();
        let [a, b, c, d] = x;
        let (a, b, c, d) = (&a[..n], &b[..n], &c[..n], &d[..n]);
        for q in 0..n {
            even[q] = 0.125 * (a[q] + d[q]) + 0.375 * (b[q] + c[q]);
        }
        let m = n - 1;
        let (a, b, c, d, odd) = (&a[1..], &b[1..], &c[..m], &d[..m], &mut odd[..m]);
        for q in 0..m {
            odd[q] = 0.125 * (c[q] + b[q]) + 0.375 * (d[q] + a[q]);
        }
    }
}

dispatch! {
    fn half_band(h: &[f32; 4], even: &[f32], odd: &[f32], out: &mut [f32]) {
        let n = out.len();
        let e: [&[f32]; 6] = std::array::from_fn(|k| &even[k..k + n]);
        let o = &odd[2..2 + n];
        for q in 0..n {
            out[q] = h[0] * o[q] + h[1] * (e[2][q] + e[3][q]) + h[2] * (e[1][q] + e[4][q]) + h[3] * (e[0][q] + e[5][q]);
        }
    }
}

dispatch! {
    /// Symmetric FIR, `h` from the centre outwards.
    fn smooth(h: &[f32; REF_TAPS / 2 + 1], x: &[f32], out: &mut [f32]) {
        let n = out.len();
        let x: [&[f32]; REF_TAPS] = std::array::from_fn(|k| &x[k..k + n]);
        for q in 0..n {
            out[q] = h[0] * x[4][q] + h[1] * (x[3][q] + x[5][q]) + h[2] * (x[2][q] + x[6][q])
                + h[3] * (x[1][q] + x[7][q]) + h[4] * (x[0][q] + x[8][q]);
        }
    }
}

dispatch! {
    /// Im(m conj c) / |c|^2.
    fn quadrature(mr: &[f32], mi: &[f32], cr: &[f32], ci: &[f32], floor: f32, out: &mut [f32]) {
        let n = out.len();
        let (mr, mi, cr, ci) = (&mr[..n], &mi[..n], &cr[..n], &ci[..n]);
        for q in 0..n {
            out[q] = (mi[q] * cr[q] - mr[q] * ci[q]) / (cr[q] * cr[q] + ci[q] * ci[q] + floor);
        }
    }
}

dispatch! {
    /// Deals the samples out, `out[p][g] = x[4 g + p]`.
    fn by_phase(x: &[f32], out: &mut [Vec<f32>; PER_OUT]) {
        let n = x.len() / PER_OUT;
        let [a, b, c, d] = out;
        let (a, b, c, d) = (&mut a[..n], &mut b[..n], &mut c[..n], &mut d[..n]);
        for (g, v) in x.chunks_exact(PER_OUT).enumerate() {
            (a[g], b[g], c[g], d[g]) = (v[0], v[1], v[2], v[3]);
        }
    }
}

dispatch! {
    /// FIR at every 4th sample of the input dealt out by `by_phase`. 32
    /// outputs at a time: with fewer the additions wait for each other.
    fn band_pass(h: &[f32; BAND_TAPS], x: &[Vec<f32>; PER_OUT], out: &mut [f32]) {
        const W: usize = 32;
        for (b, o) in out.chunks_mut(W).enumerate() {
            let mut acc = [0.0f32; W];
            for (t, &h) in h.iter().enumerate() {
                let v = &x[t % PER_OUT][b * W + t / PER_OUT..];
                if o.len() == W {
                    let v: &[f32; W] = v[..W].try_into().expect("a whole batch");
                    for l in 0..W {
                        acc[l] = h.mul_add(v[l], acc[l]);
                    }
                } else {
                    for l in 0..o.len() {
                        acc[l] = h.mul_add(v[l], acc[l]);
                    }
                }
            }
            o.copy_from_slice(&acc[..o.len()]);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A carrier with a small phase modulation at the subcarrier: the output
    /// is constant, has its phase and about half its depth, in any block
    /// sizes and from any start.
    #[test]
    fn reads_a_subcarrier_in_any_blocks() {
        let n = 40_000usize;
        let delay = 70usize;
        let w = TAU * CYCLES as f64 / PERIOD as f64;
        let (depth, angle) = (0.2, 0.7);
        for start in [1_000_003u64, 0, 8] {
            let (mut re, mut im) = (Vec::new(), Vec::new());
            for k in 0..n {
                let t = (start + k as u64) as f64;
                let p = 1.1 + depth * (w * t + angle).cos();
                re.push(30.0 * p.cos() as f32);
                im.push(30.0 * p.sin() as f32);
            }
            let mut results = Vec::new();
            for blocks in [vec![2048usize], vec![1, 7, 2048, 3, 500]] {
                let mut s = Subcarrier::new(40e6);
                s.restart(start, delay);
                let mut out = Baseband::default();
                let (mut at, mut b) = (0, 0);
                while at < n {
                    let e = (at + blocks[b % blocks.len()]).min(n);
                    s.input(&re[at..e], &im[at..e]);
                    s.process(&vec![1.0; e - at], &vec![0.0; e - at], &mut out);
                    (at, b) = (e, b + 1);
                }
                assert_eq!(out.first % DECIM as u64, 0);
                assert!(out.uv.len() > n / DECIM - 20, "{}", out.uv.len());
                for v in &out.uv[20..] {
                    let (a, p) = ((v[0] as f64).hypot(v[1] as f64), (v[1] as f64).atan2(v[0] as f64));
                    assert!((0.35..0.55).contains(&(a / depth)), "amplitude {a}");
                    assert!((p - angle).abs() < 0.03, "phase {p}");
                }
                results.push(out);
            }
            assert_eq!(results[0].first, results[1].first);
            let n = results[0].uv.len().min(results[1].uv.len());
            for (a, b) in results[0].uv[20..n].iter().zip(&results[1].uv[20..n]) {
                assert!((a[0] - b[0]).abs() < 2e-3 && (a[1] - b[1]).abs() < 2e-3);
            }
        }
    }

    #[test]
    #[ignore]
    fn parts_cost() {
        let n = 2048;
        let x: Vec<f32> = (0..n + 64).map(|k| 1.0 + (k as f32 * 0.7).sin()).collect();
        let (mut a, mut b) = (vec![0.0f32; n], vec![0.0f32; n]);
        let mut time = |name: &str, run: &mut dyn FnMut(&mut [f32], &mut [f32])| {
            let mut best = f64::MAX;
            for _ in 0..400 {
                let t = std::time::Instant::now();
                for _ in 0..326 {
                    run(&mut a, &mut b);
                    std::hint::black_box((&a, &b));
                }
                best = best.min(t.elapsed().as_secs_f64() * 1e3);
            }
            println!("{name:12} {best:.3} ms per field");
        };
        // One dependent addition per step: 4 cycles each on this core.
        let mut acc = 0.0f32;
        time("calibrate", &mut |_, _| for _ in 0..n { acc = std::hint::black_box(acc + 1.0) });
        time("copy", &mut |a, b| { a.copy_from_slice(&x[..n]); b.copy_from_slice(&x[1..n + 1]) });
        time("rotate", &mut |a, b| rotate_down(&x[..n], &x[..n], &x[..n], &x[..n], a, b));
        let mut p: [Vec<f32>; LOW] = std::array::from_fn(|_| vec![0.0; 512]);
        time("deal x2", &mut |_, _| { by_phase(&x[..n], &mut p); std::hint::black_box(&p); by_phase(&x[..n], &mut p); std::hint::black_box(&p); });
        time("halve x2", &mut |a, b| { halve(&p, &mut a[..512], &mut b[..512]); halve(&p, &mut a[512..1024], &mut b[512..1024]) });
        let h = [0.5, 0.3, -0.1, 0.05];
        time("half_band x2", &mut |a, _| { half_band(&h, &x[..520], &x[..520], &mut a[..512]); half_band(&h, &x[..520], &x[..520], &mut a[512..1024]) });
        let r = [0.3, 0.2, 0.1, 0.05, 0.01];
        time("smooth x2", &mut |a, _| { smooth(&r, &x[..520], &mut a[..512]); smooth(&r, &x[..520], &mut a[512..1024]) });
        time("quadrature", &mut |a, _| quadrature(&x[..512], &x[1..513], &x[2..514], &x[3..515], 0.1, &mut a[..512]));
        let mut p: [Vec<f32>; PER_OUT] = std::array::from_fn(|_| vec![0.0; 133]);
        time("band_pass x2", &mut |a, b| {
            by_phase(&x[..532], &mut p);
            band_pass(&[0.1; BAND_TAPS], &p, &mut a[..128]);
            band_pass(&[0.1; BAND_TAPS], &p, &mut b[..128]);
        });
    }

    /// Cost per 1/60 s field (cargo test --release -p openvrx-dsp subcarrier_cost -- --ignored --nocapture).
    #[test]
    #[ignore]
    fn subcarrier_cost() {
        let n = 2048;
        let mut rng = crate::testsig::Rng::new(5);
        let x: Vec<f32> = (0..n).map(|_| 10.0 + rng.gauss() as f32).collect();
        let (c, s) = (vec![0.8f32; n], vec![0.6f32; n]);
        let mut best = f64::MAX;
        let mut sub = Subcarrier::new(40e6);
        sub.restart(0, 80);
        let mut out = Baseband::default();
        for _ in 0..300 {
            let t = std::time::Instant::now();
            for _ in 0..326 {
                out.uv.clear();
                sub.input(&x, &x);
                sub.process(&c, &s, &mut out);
                std::hint::black_box(&out);
            }
            best = best.min(t.elapsed().as_secs_f64() * 1e3);
        }
        println!("subcarrier: {best:.3} ms per field");
    }
}
