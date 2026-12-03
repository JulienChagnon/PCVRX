// SPDX-License-Identifier: GPL-3.0-or-later
//! Chroma noise reduction: a Gaussian on U and V whose width follows the
//! signal's noise.
//!
//! Composite colour is carried at low resolution (the chroma low-pass is
//! about 1.3 MHz and real colour edges are softer still), so most of the
//! decoded chroma above about 0.5 MHz is noise. On the bench a plain 2D
//! Gaussian on U/V lowered the colour error against clean targets at every
//! signal level, also on colour edges, and a luma-guided filter did no
//! better: moderate smoothing (sigma about 4 px) when the signal is clean,
//! wide smoothing (about 10 px each way) near threshold, where it keeps real
//! colour that is otherwise lost in noise.
//!
//! Along the line the width is set per row from the row's C/N (fades inside
//! a field get more smoothing on their rows). Down the picture it is one
//! width per frame, from the previous frame's median C/N, so the streaming
//! lookahead is known in advance; it is capped by `max_v` (latency: the
//! vertical pass needs `3 * b` rows below each row, b about sigma).
//!
//! Each pass is three box filters in a row (close to a Gaussian, cost
//! independent of the width): along the line as sliding sums with
//! fractional edge taps, down the picture as running sums over rows.

use openvrx_core::quality::LineQuality;
use openvrx_core::Frame;
use rayon::prelude::*;

/// Smoothing sigma (output pixels) for a row's C/N, from the bench
/// calibration (2026-11-24): C/N 30 and up 3, 24 dB 4, 11 dB 9, 8 dB and
/// below 10. Rows without a C/N (angle-only lane formats) use their noise
/// level instead (3 IRE is about C/N 24, 12.5 IRE about 11).
pub fn sigma_for(q: &LineQuality) -> f32 {
    let cn = if q.cn_db.is_finite() {
        q.cn_db
    } else if q.noise_ire.is_finite() {
        24.0 - (q.noise_ire - 3.0) * 1.4
    } else {
        return 4.0;
    };
    sigma_for_cn(cn)
}

pub fn sigma_for_cn(cn: f32) -> f32 {
    const PTS: [(f32, f32); 4] = [(8.0, 10.0), (11.0, 9.0), (24.0, 4.0), (30.0, 3.0)];
    if cn <= PTS[0].0 {
        return PTS[0].1;
    }
    for k in 1..PTS.len() {
        let (c0, s0) = PTS[k - 1];
        let (c1, s1) = PTS[k];
        if cn <= c1 {
            return s0 + (s1 - s0) * (cn - c0) / (c1 - c0);
        }
    }
    PTS[PTS.len() - 1].1
}

/// Half-width of each of three cascaded boxes giving a Gaussian of `sigma`
/// (each box of width 2b+1 adds ((2b+1)^2 - 1) / 12 to the variance).
pub fn box_half_width(sigma: f32) -> f32 {
    ((4.0 * sigma * sigma + 1.0).sqrt() - 1.0) * 0.5
}

/// One box of half-width `b` (fractional) along a row, edges extended: the
/// 2a+1 pixels around x (a = floor(b)) at weight 1 and the next one on each
/// side at weight b - a, as a sliding sum (cost independent of b). `pad` is
/// scratch.
#[cfg(test)]
fn box_row(src: &[f32], b: f32, out: &mut [f32], pad: &mut Vec<f32>) {
    let w = src.len();
    let a = b.floor().max(0.0) as usize;
    let f = b - a as f32;
    let r = a + 1;
    pad.clear();
    pad.resize(r, src[0]);
    pad.extend_from_slice(src);
    pad.resize(w + 2 * r, src[w - 1]);
    let norm = 1.0 / ((2 * a + 1) as f32 + 2.0 * f);
    // Window around pad index c = x + r: full c-a ..= c+a, partial c-a-1, c+a+1.
    let mut s: f32 = pad[r - a..=r + a].iter().sum();
    for (x, o) in out.iter_mut().enumerate() {
        let c = x + r;
        *o = (s + f * (pad[c - a - 1] + pad[c + a + 1])) * norm;
        s += pad[c + a + 1] - pad[c - a];
    }
}

fn pad_row(src: &[f32], r: usize, pad: &mut Vec<f32>) {
    let w = src.len();
    pad.clear();
    pad.resize(r, src[0]);
    pad.extend_from_slice(src);
    pad.resize(w + 2 * r, src[w - 1]);
}

/// [`box_row`] on U and V together: the two running sums are independent,
/// so the CPU overlaps them (a single sum is bound by the add latency).
fn box_row2(su: &[f32], sv: &[f32], b: f32, ou: &mut [f32], ov: &mut [f32], pu: &mut Vec<f32>, pv: &mut Vec<f32>) {
    let w = su.len();
    let a = b.floor().max(0.0) as usize;
    let f = b - a as f32;
    let r = a + 1;
    pad_row(su, r, pu);
    pad_row(sv, r, pv);
    let norm = 1.0 / ((2 * a + 1) as f32 + 2.0 * f);
    let mut s0: f32 = pu[r - a..=r + a].iter().sum();
    let mut s1: f32 = pv[r - a..=r + a].iter().sum();
    let (pu, pv) = (&pu[..w + 2 * r], &pv[..w + 2 * r]);
    for x in 0..w {
        let c = x + r;
        let (l, h) = (c - a - 1, c + a + 1);
        ou[x] = (s0 + f * (pu[l] + pu[h])) * norm;
        ov[x] = (s1 + f * (pv[l] + pv[h])) * norm;
        s0 += pu[h] - pu[l + 1];
        s1 += pv[h] - pv[l + 1];
    }
}

/// Scratch for [`gauss_row2`].
#[derive(Default)]
struct RowScratch {
    tu: Vec<f32>,
    tv: Vec<f32>,
    pu: Vec<f32>,
    pv: Vec<f32>,
}

/// Gaussian of `sigma` along one row of U and V (three boxes each).
fn gauss_row2(su: &[f32], sv: &[f32], sigma: f32, ou: &mut [f32], ov: &mut [f32], s: &mut RowScratch) {
    if sigma <= 0.0 {
        ou.copy_from_slice(su);
        ov.copy_from_slice(sv);
        return;
    }
    let b = box_half_width(sigma);
    let w = su.len();
    s.tu.resize(w, 0.0);
    s.tv.resize(w, 0.0);
    box_row2(su, sv, b, ou, ov, &mut s.pu, &mut s.pv);
    box_row2(ou, ov, b, &mut s.tu, &mut s.tv, &mut s.pu, &mut s.pv);
    box_row2(&s.tu, &s.tv, b, ou, ov, &mut s.pu, &mut s.pv);
}

/// Gaussian of `sigma` along one row (three boxes); `tmp` and `pad` are scratch.
#[cfg(test)]
fn gauss_row(src: &[f32], sigma: f32, out: &mut [f32], tmp: &mut Vec<f32>, pad: &mut Vec<f32>) {
    if sigma <= 0.0 {
        out.copy_from_slice(src);
        return;
    }
    let b = box_half_width(sigma);
    tmp.clear();
    tmp.resize(src.len(), 0.0);
    box_row(src, b, out, pad);
    box_row(out, b, tmp, pad);
    box_row(tmp, b, out, pad);
}

/// Running box over rows of one plane, edges extended; rows are produced in
/// order as their inputs become available.
#[derive(Default)]
struct RowBox {
    out: Vec<f32>,
    sum: Vec<f32>,
    done: usize,
}

impl RowBox {
    fn reset(&mut self, w: usize, h: usize) {
        // Rows are written before they are read: size only.
        self.out.resize(w * h, 0.0);
        self.sum.resize(w, 0.0);
        self.done = 0;
    }

    /// Produces rows while their inputs (rows of `src` below `src_done`)
    /// are there; `b` is the integer half-width.
    fn advance(&mut self, src: &[f32], src_done: usize, w: usize, h: usize, b: usize) {
        let clampr = |j: isize| j.clamp(0, h as isize - 1) as usize;
        let n = (2 * b + 1) as f32;
        while self.done < h {
            let r = self.done;
            if (r + b).min(h - 1) >= src_done {
                break;
            }
            if r == 0 {
                self.sum.fill(0.0);
                for j in -(b as isize)..=(b as isize) {
                    let s = &src[clampr(j) * w..(clampr(j) + 1) * w];
                    for (a, v) in self.sum.iter_mut().zip(s) {
                        *a += v;
                    }
                }
            } else {
                let add = clampr(r as isize + b as isize);
                let sub = clampr(r as isize - b as isize - 1);
                let (sa, ss) = (&src[add * w..(add + 1) * w], &src[sub * w..(sub + 1) * w]);
                for ((a, p), m) in self.sum.iter_mut().zip(sa).zip(ss) {
                    *a += p - m;
                }
            }
            let o = &mut self.out[r * w..(r + 1) * w];
            for (o, a) in o.iter_mut().zip(&self.sum) {
                *o = a / n;
            }
            self.done += 1;
        }
    }
}

/// Streaming chroma smoother for one frame at a time.
#[derive(Default)]
pub struct ChromaNr {
    w: usize,
    h: usize,
    /// Vertical box half-width for this frame (0: no vertical pass).
    bv: usize,
    /// Along-the-line result, U and V.
    hor: [Vec<f32>; 2],
    hor_done: usize,
    stages: [[RowBox; 3]; 2],
    scratch: RowScratch,
}

impl ChromaNr {
    /// Starts a frame. `sigma_v` is the vertical sigma in rows (0: none).
    pub fn begin(&mut self, w: usize, h: usize, sigma_v: f32) {
        self.w = w;
        self.h = h;
        self.bv = if sigma_v > 0.0 { box_half_width(sigma_v).round() as usize } else { 0 };
        // Every row is written before it is read: no clearing, only sizing.
        for p in &mut self.hor {
            p.resize(w * h, 0.0);
        }
        self.hor_done = 0;
        for plane in &mut self.stages {
            for s in plane.iter_mut() {
                s.reset(w, h);
            }
        }
    }

    /// True when `begin` set it up for a frame of this size.
    pub fn is_for(&self, w: usize, h: usize) -> bool {
        self.w == w && self.h == h && w > 0 && self.hor[0].len() == w * h
    }

    /// Rows of input needed below a row before it is final.
    pub fn lookahead(&self) -> usize {
        3 * self.bv
    }

    /// Processes input rows `0..ready`; returns the number of rows whose
    /// smoothed U/V are final.
    pub fn advance(&mut self, input: &Frame, ready: usize, parallel: bool) -> usize {
        let (w, h) = (self.w, self.h);
        let ready = ready.min(h);
        if ready > self.hor_done {
            let r0 = self.hor_done;
            let quality = &input.row_quality;
            let (su, sv) = (&input.u, &input.v);
            let [hu, hv] = &mut self.hor;
            let rows_u = &mut hu[r0 * w..ready * w];
            let rows_v = &mut hv[r0 * w..ready * w];
            let job = |s: &mut RowScratch, (i, (ou, ov)): (usize, (&mut [f32], &mut [f32]))| {
                let r = r0 + i;
                let sigma = quality.get(r).map_or(4.0, sigma_for);
                gauss_row2(&su[r * w..(r + 1) * w], &sv[r * w..(r + 1) * w], sigma, ou, ov, s);
            };
            if parallel {
                rows_u
                    .par_chunks_mut(w)
                    .zip(rows_v.par_chunks_mut(w))
                    .enumerate()
                    .for_each_init(RowScratch::default, job);
            } else {
                rows_u
                    .chunks_mut(w)
                    .zip(rows_v.chunks_mut(w))
                    .enumerate()
                    .for_each(|item| job(&mut self.scratch, item));
            }
            self.hor_done = ready;
        }
        if self.bv == 0 {
            return self.hor_done;
        }
        let bv = self.bv;
        let mut done = h;
        for k in 0..2 {
            let [s0, s1, s2] = &mut self.stages[k];
            s0.advance(&self.hor[k], self.hor_done, w, h, bv);
            s1.advance(&s0.out, s0.done, w, h, bv);
            s2.advance(&s1.out, s1.done, w, h, bv);
            done = done.min(s2.done);
        }
        done
    }

    /// Smoothed U and V of row `r` (final rows only).
    pub fn row(&self, r: usize) -> (&[f32], &[f32]) {
        let w = self.w;
        if self.bv == 0 {
            (&self.hor[0][r * w..(r + 1) * w], &self.hor[1][r * w..(r + 1) * w])
        } else {
            (&self.stages[0][2].out[r * w..(r + 1) * w], &self.stages[1][2].out[r * w..(r + 1) * w])
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sigma_follows_cn() {
        assert_eq!(sigma_for_cn(5.0), 10.0);
        assert_eq!(sigma_for_cn(11.0), 9.0);
        assert_eq!(sigma_for_cn(24.0), 4.0);
        assert_eq!(sigma_for_cn(40.0), 3.0);
        assert!((sigma_for_cn(17.5) - 6.5).abs() < 1e-4);
    }

    #[test]
    fn three_boxes_make_the_gaussian_variance() {
        for sigma in [1.0f32, 3.0, 4.0, 9.0] {
            let b = box_half_width(sigma);
            let var = 3.0 * ((2.0 * b + 1.0).powi(2) - 1.0) / 12.0;
            assert!((var.sqrt() - sigma).abs() < 1e-4, "{sigma}: {}", var.sqrt());
        }
    }

    #[test]
    fn row_gaussian_keeps_flat_and_mean_and_spreads_an_impulse() {
        let (mut tmp, mut prefix) = (Vec::new(), Vec::new());
        let flat = vec![0.3f32; 64];
        let mut out = vec![0.0; 64];
        gauss_row(&flat, 6.0, &mut out, &mut tmp, &mut prefix);
        assert!(out.iter().all(|v| (v - 0.3).abs() < 1e-6));
        let mut imp = vec![0.0f32; 101];
        imp[50] = 1.0;
        let mut res = vec![0.0f32; 101];
        gauss_row(&imp, 4.0, &mut res, &mut tmp, &mut prefix);
        let sum: f32 = res.iter().sum();
        assert!((sum - 1.0).abs() < 1e-4, "sum {sum}");
        let var: f32 = res.iter().enumerate().map(|(x, v)| v * (x as f32 - 50.0).powi(2)).sum();
        // Sampling the continuous boxes on the pixel grid adds a little.
        assert!((var.sqrt() - 4.0).abs() < 0.15, "sigma {}", var.sqrt());
    }

    #[test]
    fn paired_rows_match_single_rows() {
        let u: Vec<f32> = (0..90).map(|x| ((x * 37) % 11) as f32 * 0.01).collect();
        let v: Vec<f32> = (0..90).map(|x| ((x * 53) % 7) as f32 * -0.02).collect();
        for sigma in [0.0f32, 1.0, 3.5, 9.0] {
            let (mut tmp, mut pad) = (Vec::new(), Vec::new());
            let (mut a, mut b) = (vec![0.0; 90], vec![0.0; 90]);
            gauss_row(&u, sigma, &mut a, &mut tmp, &mut pad);
            gauss_row(&v, sigma, &mut b, &mut tmp, &mut pad);
            let (mut c, mut d) = (vec![0.0; 90], vec![0.0; 90]);
            gauss_row2(&u, &v, sigma, &mut c, &mut d, &mut RowScratch::default());
            assert_eq!(a, c, "U at sigma {sigma}");
            assert_eq!(b, d, "V at sigma {sigma}");
        }
    }

    fn noisy_frame(w: usize, h: usize, cn: f32, seed: u32) -> Frame {
        let mut f = Frame::new(w, h);
        let mut s = seed;
        let mut rnd = || {
            s = s.wrapping_mul(1_103_515_245).wrapping_add(12345);
            (s >> 8) as f32 / (1 << 24) as f32 - 0.5
        };
        for r in 0..h {
            for x in 0..w {
                let k = r * w + x;
                // A colour edge at x = w/2 under noise.
                let base = if x < w / 2 { -0.1 } else { 0.1 };
                f.u[k] = base + 0.08 * rnd();
                f.v[k] = -base + 0.08 * rnd();
            }
            f.row_quality[r].cn_db = cn;
        }
        f
    }

    #[test]
    fn streaming_matches_whole_frame() {
        let (w, h) = (40, 30);
        let f = noisy_frame(w, h, 12.0, 7);
        let mut whole = ChromaNr::default();
        whole.begin(w, h, 3.0);
        assert_eq!(whole.advance(&f, h, false), h);
        let mut st = ChromaNr::default();
        st.begin(w, h, 3.0);
        let mut done = 0;
        for ready in (0..=h).step_by(3) {
            let d = st.advance(&f, ready, true);
            assert!(d + st.lookahead() >= ready.min(h) || ready == 0, "rows final too late: {d} of {ready}");
            assert!(d <= ready, "row final before its input: {d} > {ready}");
            done = d;
        }
        done = done.max(st.advance(&f, h, false));
        assert_eq!(done, h);
        for r in 0..h {
            let (a, b) = (whole.row(r), st.row(r));
            assert_eq!(a.0, b.0, "row {r} U");
            assert_eq!(a.1, b.1, "row {r} V");
        }
    }

    #[test]
    fn lowers_chroma_noise_and_keeps_the_colour_edge() {
        let (w, h) = (120, 40);
        let f = noisy_frame(w, h, 12.0, 3);
        let mut c = ChromaNr::default();
        c.begin(w, h, sigma_for_cn(12.0));
        assert_eq!(c.advance(&f, h, false), h);
        let r = h / 2;
        let (u, _) = c.row(r);
        // Flat parts: noise (0.08 / sqrt(12) = 0.023 rms) mostly gone.
        let flat = &u[5..w / 2 - 25];
        let rms = (flat.iter().map(|v| (v + 0.1).powi(2)).sum::<f32>() / flat.len() as f32).sqrt();
        assert!(rms < 0.004, "rms {rms}");
        // The edge stays in place: crosses zero within a pixel of w/2.
        let cross = (1..w).find(|&x| u[x - 1] < 0.0 && u[x] >= 0.0).unwrap();
        assert!((cross as isize - (w / 2) as isize).abs() <= 1, "edge at {cross}");
    }
}

#[cfg(test)]
mod bench {
    use super::*;

    /// `cargo test -p openvrx-video --release --lib -- --ignored diag_chroma_cost --nocapture`
    #[test]
    #[ignore]
    fn diag_chroma_cost() {
        let (w, h) = (754, 480);
        let mut f = Frame::new(w, h);
        for (k, (u, v)) in f.u.iter_mut().zip(f.v.iter_mut()).enumerate() {
            *u = ((k * 7919) % 101) as f32 / 1000.0;
            *v = ((k * 104729) % 97) as f32 / 1000.0;
        }
        for q in &mut f.row_quality {
            q.cn_db = 12.0;
        }
        for sv in [0.0f32, 2.0, 10.0] {
            let mut c = ChromaNr::default();
            let t = std::time::Instant::now();
            let n = 20;
            for _ in 0..n {
                c.begin(w, h, sv);
                c.advance(&f, h, false);
            }
            println!("sigma_v {sv}: {:.2} ms per frame (one thread)", t.elapsed().as_secs_f64() * 1e3 / n as f64);
        }
    }
}
