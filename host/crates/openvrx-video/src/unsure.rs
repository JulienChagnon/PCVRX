// SPDX-License-Identifier: GPL-3.0-or-later
//! The look of the patches an external filter is not sure about.
//!
//! A filter that rebuilds a broken picture has to put something in the
//! patches where nothing of it came through, and what it puts there can pass
//! for the real thing. Where the filter says it was guessing, the picture is
//! made from the filter's input again, in the look the user chose for broken
//! patches ([`DensePatches`]), as the repair stage does for its own.

use crate::repair::{median, DensePatches, LANES};
use crate::util::smoothstep;
use openvrx_core::Frame;
use rayon::prelude::*;

/// Confidence at and below which a sample takes the look fully, and at and
/// above which it stays the filter's.
const UNSURE: (f32, f32) = (0.35, 0.65);
/// Rows between the lines taken together: one field line, in both the
/// half-line and the line-doubled geometry.
const LINE_STEP: usize = 2;
/// Sideways distance of the median's outer columns.
const MEDIAN_STEP: usize = 5;
/// Samples each side that the local mean is taken over.
const MEAN_REACH: usize = 24;
/// Side of the cells the confidence is averaged in, in samples.
const CELL: usize = 4;
/// Cells each side of the mean that tells a patch from a small spot (52
/// samples across), and of the search for a patch near a sample (36).
const SPOT_REACH: usize = 6;
const PATCH_REACH: usize = 4;

/// Puts `look` into `out` where `conf` (0 a guess .. 1 sure, one value per
/// sample) is low over a whole patch. Small unsure spots in a picture that is
/// otherwise sure stay the filter's: they are mostly the letters of the
/// on-screen display, which are better half right than gone. `input` is the
/// picture the filter was given. Nothing happens when the sizes differ.
pub fn show_unsure(out: &mut Frame, input: &Frame, conf: &[f32], look: DensePatches) {
    let (w, h) = (input.width, input.height);
    if (out.width, out.height) != (w, h) || conf.len() != w * h || w == 0 {
        return;
    }
    if !conf.iter().any(|&c| c < UNSURE.1) {
        return;
    }
    let conf = &without_spots(conf, w, h);
    let Frame { y, u, v, .. } = out;
    y.par_chunks_mut(w)
        .zip(u.par_chunks_mut(w))
        .zip(v.par_chunks_mut(w))
        .zip(conf.par_chunks(w))
        .enumerate()
        .for_each(|(j, (((y, u), v), conf))| {
            // Written so that an unknown (NaN) confidence counts as sure.
            if conf.iter().any(|&c| c < UNSURE.1) {
                let line = Line { input, j };
                match look {
                    DensePatches::Speckle => line.mix([y, u, v], conf, |x| line.sample(x)),
                    DensePatches::Dark => {
                        let m = line.medians(conf);
                        line.mix([y, u, v], conf, |x| [m[0][x], m[1][x], m[2][x]]);
                    }
                    DensePatches::Grey => {
                        let m = line.means();
                        line.mix([y, u, v], conf, |x| m[x]);
                    }
                }
            }
        });
}

/// `conf` raised where the unsure samples are only a small spot: to the
/// confidence of the surroundings, taken as the lowest local mean nearby, so
/// that a real patch keeps its own values up to its edge.
fn without_spots(conf: &[f32], w: usize, h: usize) -> Vec<f32> {
    let (cw, ch) = (w.div_ceil(CELL), h.div_ceil(CELL));
    let mut cells = vec![0f32; cw * ch];
    cells.par_chunks_mut(cw).zip(conf.par_chunks(CELL * w)).for_each(|(cells, rows)| {
        for row in rows.chunks_exact(w) {
            for (o, c) in cells.iter_mut().zip(row.chunks(CELL)) {
                // An unknown (NaN) confidence counts as sure.
                *o += c.iter().map(|&c| if c.is_nan() { 1.0 } else { c }).sum::<f32>() / c.len() as f32;
            }
        }
        let n = (rows.len() / w) as f32;
        cells.iter_mut().for_each(|c| *c /= n);
    });
    let mean = |v: &[f32]| v.iter().sum::<f32>() / v.len() as f32;
    let low = |v: &[f32]| v.iter().copied().fold(f32::INFINITY, f32::min);
    let near = window(&window(&cells, cw, ch, SPOT_REACH, mean), cw, ch, PATCH_REACH, low);
    let mut out = conf.to_vec();
    out.par_chunks_mut(w).enumerate().for_each(|(j, row)| {
        for (o, &n) in row.chunks_mut(CELL).zip(&near[j / CELL * cw..]) {
            o.iter_mut().for_each(|c| *c = c.max(n));
        }
    });
    out
}

/// `f` of the cells within `reach` of each cell, along the rows and then
/// along the columns (cells outside the picture are left out).
fn window(cells: &[f32], w: usize, h: usize, reach: usize, f: impl Fn(&[f32]) -> f32) -> Vec<f32> {
    // Each pass writes its result turned by 90 degrees, so two give it back upright.
    let pass = |c: &[f32], w: usize, h: usize| {
        let mut out = vec![0.0; w * h];
        for (j, row) in c.chunks_exact(w).enumerate() {
            for x in 0..w {
                out[x * h + j] = f(&row[x.saturating_sub(reach)..(x + reach + 1).min(w)]);
            }
        }
        out
    };
    pass(&pass(cells, w, h), h, w)
}

struct Line<'a> {
    input: &'a Frame,
    j: usize,
}

impl Line<'_> {
    fn sample(&self, x: usize) -> [f32; 3] {
        let k = self.j * self.input.width + x;
        [self.input.y[k], self.input.u[k], self.input.v[k]]
    }

    fn mix(&self, out: [&mut [f32]; 3], conf: &[f32], look: impl Fn(usize) -> [f32; 3]) {
        let [y, u, v] = out;
        for (x, &c) in conf.iter().enumerate() {
            if c < UNSURE.1 {
                let k = 1.0 - smoothstep(UNSURE.0, UNSURE.1, c);
                let l = look(x);
                y[x] += (l[0] - y[x]) * k;
                u[x] += (l[1] - u[x]) * k;
                v[x] += (l[2] - v[x]) * k;
            }
        }
    }

    /// The five field lines around this one, the nearest where one is
    /// outside the picture.
    fn rows(&self) -> [usize; 5] {
        let last = self.input.height - 1;
        std::array::from_fn(|k| match (self.j + k * LINE_STEP).checked_sub(2 * LINE_STEP) {
            Some(r) if r <= last => r,
            Some(_) => last - (last - self.j) % LINE_STEP,
            None => self.j % LINE_STEP,
        })
    }

    /// Medians of the five lines, where a sample of `conf` needs them: luma
    /// from three samples of each line, U and V from one.
    fn medians(&self, conf: &[f32]) -> [Vec<f32>; 3] {
        let w = self.input.width;
        let rows = self.rows();
        let mut m = [vec![0.0; w], vec![0.0; w], vec![0.0; w]];
        for x in (0..w).step_by(LANES) {
            let n = LANES.min(w - x);
            if !conf[x..x + n].iter().any(|&c| c < UNSURE.1) {
                continue;
            }
            let mut c = [[0f32; LANES]; 15];
            for (r, c) in rows.iter().zip(c.chunks_exact_mut(3)) {
                let l = &self.input.y[r * w..(r + 1) * w];
                for i in 0..n {
                    c[0][i] = l[(x + i).saturating_sub(MEDIAN_STEP)];
                    c[1][i] = l[x + i];
                    c[2][i] = l[(x + i + MEDIAN_STEP).min(w - 1)];
                }
            }
            m[0][x..x + n].copy_from_slice(&median(c)[..n]);
            for (o, p) in m[1..].iter_mut().zip([&self.input.u, &self.input.v]) {
                let mut c = [[0f32; LANES]; 5];
                for (c, r) in c.iter_mut().zip(rows) {
                    c[..n].copy_from_slice(&p[r * w + x..r * w + x + n]);
                }
                o[x..x + n].copy_from_slice(&median(c)[..n]);
            }
        }
        m
    }

    /// Mean of the five lines within `MEAN_REACH` of each sample.
    fn means(&self) -> Vec<[f32; 3]> {
        let w = self.input.width;
        let rows = self.rows();
        let mut out = vec![[0f32; 3]; w];
        let (mut col, mut total) = (vec![0f32; w], vec![0f64; w + 1]);
        // Noise beyond black or white is not visible.
        let planes = [(&self.input.y, 0.0, 1.0), (&self.input.u, -1.0, 1.0), (&self.input.v, -1.0, 1.0)];
        for (i, (p, lo, hi)) in planes.into_iter().enumerate() {
            col.fill(0.0);
            for r in rows {
                for (c, s) in col.iter_mut().zip(&p[r * w..(r + 1) * w]) {
                    *c += s.clamp(lo, hi);
                }
            }
            // Running total, so that each mean is one difference.
            for x in 0..w {
                total[x + 1] = total[x] + col[x] as f64;
            }
            for (x, o) in out.iter_mut().enumerate() {
                let (a, b) = (x.saturating_sub(MEAN_REACH), (x + MEAN_REACH + 1).min(w));
                o[i] = ((total[b] - total[a]) / (5 * (b - a)) as f64) as f32;
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Rng;

    /// A filter output of 0.5 grey, and an input of black and white dashes.
    fn pair(w: usize, h: usize) -> (Frame, Frame) {
        let (mut out, mut input) = (Frame::new(w, h), Frame::new(w, h));
        out.y.fill(0.5);
        let mut rng = Rng::new(3);
        for y in input.y.iter_mut() {
            *y = if rng.below(100) < 70 { 0.0 } else { 1.0 };
        }
        (out, input)
    }

    fn mean(v: &[f32]) -> f32 {
        v.iter().sum::<f32>() / v.len() as f32
    }

    #[test]
    fn each_look_fills_only_the_unsure_part() {
        let (w, h) = (100, 40);
        let (out, input) = pair(w, h);
        // Unsure from row 20 down.
        let mut conf = vec![1.0; w * h];
        conf[20 * w..].fill(0.0);
        let run = |look| {
            let mut o = out.clone();
            show_unsure(&mut o, &input, &conf, look);
            assert_eq!(o.y[..20 * w], out.y[..20 * w], "{look:?}: the sure part stays");
            o.y[20 * w..].to_vec()
        };
        assert_eq!(run(DensePatches::Speckle), input.y[20 * w..]);
        let dark = run(DensePatches::Dark);
        assert!(mean(&dark) < 0.12, "mostly black: {}", mean(&dark));
        let grey = run(DensePatches::Grey);
        assert!((mean(&grey) - 0.3).abs() < 0.04 && grey.iter().all(|v| (v - 0.3).abs() < 0.15), "{}", mean(&grey));
    }

    /// Time per field: `cargo test --release -p openvrx-video cost -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn cost_of_a_live_field() {
        let (w, h) = (754, 480);
        let (out, input) = pair(w, h);
        for (name, c) in [("sure", 1.0f32), ("unsure", 0.0)] {
            for look in DensePatches::ALL {
                let mut o = out.clone();
                let mut ms: Vec<f64> = (0..300)
                    .map(|_| {
                        let t = std::time::Instant::now();
                        show_unsure(&mut o, &input, &vec![c; w * h], look);
                        t.elapsed().as_secs_f64() * 1e3
                    })
                    .collect();
                ms.sort_by(f64::total_cmp);
                println!("{name} {look:?}: median {:.2} ms, 99 % {:.2} ms", ms[150], ms[297]);
            }
        }
    }

    #[test]
    fn small_unsure_spots_stay_but_patches_do_not() {
        let (w, h) = (300, 200);
        let (out, input) = pair(w, h);
        // A letter (12 by 16) and a patch (100 by 100).
        let within = |x: usize, y: usize, (x0, y0, a, b): (usize, usize, usize, usize)| (x0..x0 + a).contains(&x) && (y0..y0 + b).contains(&y);
        let (letter, patch) = ((40, 40, 12, 16), (180, 60, 100, 100));
        let conf: Vec<f32> = (0..w * h)
            .map(|i| if within(i % w, i / w, letter) || within(i % w, i / w, patch) { 0.0 } else { 1.0 })
            .collect();
        let mut o = out.clone();
        show_unsure(&mut o, &input, &conf, DensePatches::Speckle);
        for i in 0..w * h {
            if !within(i % w, i / w, patch) {
                assert_eq!(o.y[i], out.y[i], "outside the patch, letter included: {} {}", i % w, i / w);
            }
        }
        let shown = (0..w * h).filter(|&i| within(i % w, i / w, patch) && o.y[i] == input.y[i]).count();
        assert!(shown > 9_000, "the patch takes the look up to its edge: {shown} of 10000");
    }

    #[test]
    fn sure_or_unknown_changes_nothing() {
        let (w, h) = (33, 7);
        let (out, input) = pair(w, h);
        for c in [1.0, UNSURE.1, f32::NAN] {
            let mut o = out.clone();
            show_unsure(&mut o, &input, &vec![c; w * h], DensePatches::Dark);
            assert_eq!(o.y, out.y, "confidence {c}");
        }
        // A plane of another size is left out.
        let mut o = out.clone();
        show_unsure(&mut o, &input, &[0.0; 4], DensePatches::Dark);
        assert_eq!(o.y, out.y);
    }

    #[test]
    fn rows_stay_inside_and_on_the_same_field_lines() {
        for h in [1, 2, 3, 8, 9] {
            let input = Frame::new(4, h);
            for j in 0..h {
                let rows = Line { input: &input, j }.rows();
                assert!(rows.iter().all(|&r| r < h && r % LINE_STEP == j % LINE_STEP), "{h} {j} {rows:?}");
                assert_eq!(rows[2], j);
            }
        }
        // Small pictures in every look.
        for look in DensePatches::ALL {
            let (mut o, i) = pair(3, 2);
            show_unsure(&mut o, &i, &[0.0; 6], look);
            assert!(o.y.iter().all(|v| v.is_finite()));
        }
    }
}
