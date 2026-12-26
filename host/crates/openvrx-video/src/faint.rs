// SPDX-License-Identifier: GPL-3.0-or-later
//! Faint colour after an external filter, in weak signal.
//!
//! A filter that removes noise also removes colour that is hardly above it:
//! a wall with a faint tint comes back as patches of that colour with a hard
//! edge. Where colour is faint, it is taken from the filter's input instead,
//! averaged over a small area, so that it fades out softly. It is shown
//! weaker than it came, the fainter the more: cameras make too much of the
//! colour of a lamp on a grey wall, and in weak signal part of it is noise.
//! Clear colours and brightness stay the filter's, and so does all of the
//! picture in strong signal.

use crate::util::smoothstep;
use openvrx_core::Frame;
use rayon::prelude::*;

/// Side of the cells the colour is averaged in, in samples.
const CELL: usize = 4;
/// Reach (cells) and width (standard deviation, cells) of the soft average.
const REACH: usize = 8;
const WIDTH: f32 = 3.5;
/// Strength of colour (1 = full scale) up to which it counts as faint, and
/// from which it is the filter's alone.
const FAINT: (f32, f32) = (16.0 / 255.0, 26.0 / 255.0);
/// Share of the faintest colour that is shown, and the strengths between
/// which the share rises to all of it.
const LEAST: f32 = 0.15;
const FULL: (f32, f32) = (8.0 / 255.0, 26.0 / 255.0);
/// C/N (dB) at which this is fully on, and off.
const WEAK: (f32, f32) = (11.0, 17.0);
/// Fields over which the C/N is averaged: a fade lasts a few fields, and the
/// colour must not come and go with it.
const FIELDS: f32 = 30.0;

/// The faint colour of one view.
#[derive(Clone, Debug, Default)]
pub struct FaintColour {
    /// Averaged C/N (dB), once there was one.
    cn_db: Option<f32>,
    scratch: Vec<f32>,
}

/// Colour of each cell: U, V and a weight, row by row.
struct Cells {
    w: usize,
    h: usize,
    v: Vec<[f32; 3]>,
}

impl FaintColour {
    /// Changes the colour of `out`, the filter's picture of `input`. Nothing
    /// happens in strong signal, when the C/N is unknown, or when the sizes
    /// differ.
    pub fn soften(&mut self, out: &mut Frame, input: &Frame) {
        let on = self.weak(input);
        let (w, h) = (input.width, input.height);
        if on == 0.0 || (out.width, out.height) != (w, h) || w == 0 || h == 0 {
            return;
        }
        // Strong colours are left out of the average, or they would leak
        // into the wall beside them.
        let faint = |s: f32| 1.0 - smoothstep(FAINT.0, FAINT.1, s);
        let soft = blur(&cells(input, |u, v| faint(u.hypot(v)) + 1e-3));
        let theirs = cells(out, |_, _| 1.0);
        // Per cell: how much is replaced, and by what.
        let mut plan = Cells { w: soft.w, h: soft.h, v: vec![[0.0; 3]; soft.v.len()] };
        plan.v.par_iter_mut().zip(&soft.v).zip(&theirs.v).for_each(|((p, s), t)| {
            let strength = s[0].hypot(s[1]);
            let share = LEAST + (1.0 - LEAST) * smoothstep(FULL.0, FULL.1, strength);
            *p = [share * s[0], share * s[1], on * faint(strength.max(t[0].hypot(t[1])))];
        });
        let plan = &plan;
        let Frame { u, v, .. } = out;
        u.par_chunks_mut(w).zip(v.par_chunks_mut(w)).enumerate().for_each(|(j, (u, v))| {
            let row = plan.row(j);
            for (x, (u, v)) in u.iter_mut().zip(v).enumerate() {
                let (a, b, f) = between(x, plan.w);
                let [pu, pv, k]: [f32; 3] = std::array::from_fn(|i| row[a][i] + f * (row[b][i] - row[a][i]));
                // The edge of a clear colour inside a cell stays sharp.
                let k = k * faint(u.hypot(*v));
                *u += k * (pu - *u);
                *v += k * (pv - *v);
            }
        });
    }

    /// 0 strong .. 1 weak, from the averaged C/N of the rows.
    fn weak(&mut self, input: &Frame) -> f32 {
        self.scratch.clear();
        self.scratch.extend(input.row_quality.iter().map(|q| q.cn_db).filter(|c| c.is_finite()));
        if !self.scratch.is_empty() {
            let mid = self.scratch.len() / 2;
            let now = *self.scratch.select_nth_unstable_by(mid, f32::total_cmp).1;
            let old = self.cn_db.unwrap_or(now);
            self.cn_db = Some(old + (now - old) / FIELDS);
        }
        self.cn_db.map_or(0.0, |c| 1.0 - smoothstep(WEAK.0, WEAK.1, c))
    }
}

/// The two cells `x` lies between and how far it is on the way.
fn between(x: usize, n: usize) -> (usize, usize, f32) {
    let at = ((x as f32 + 0.5) / CELL as f32 - 0.5).clamp(0.0, (n - 1) as f32);
    let a = at as usize;
    (a, (a + 1).min(n - 1), at - a as f32)
}

impl Cells {
    /// The cells' values at sample row `j`.
    fn row(&self, j: usize) -> Vec<[f32; 3]> {
        let (a, b, f) = between(j, self.h);
        let line = |r: usize| &self.v[r * self.w..(r + 1) * self.w];
        line(a).iter().zip(line(b)).map(|(a, b)| std::array::from_fn(|i| a[i] + f * (b[i] - a[i]))).collect()
    }
}

/// Mean colour of the cells of `f`, and a weight from it.
fn cells(f: &Frame, weight: impl Fn(f32, f32) -> f32 + Sync) -> Cells {
    let (w, h) = (f.width.div_ceil(CELL), f.height.div_ceil(CELL));
    let mut v = vec![[0.0f32; 3]; w * h];
    v.par_chunks_mut(w).enumerate().for_each(|(r, cells)| {
        let rows = r * CELL..((r + 1) * CELL).min(f.height);
        for j in rows.clone() {
            let at = j * f.width..(j + 1) * f.width;
            let lines = f.u[at.clone()].chunks(CELL).zip(f.v[at].chunks(CELL));
            for (c, (u, v)) in cells.iter_mut().zip(lines) {
                let n = (rows.len() * u.len()) as f32;
                c[0] += u.iter().sum::<f32>() / n;
                c[1] += v.iter().sum::<f32>() / n;
            }
        }
        for c in cells {
            // Broken input must not spread.
            if !(c[0].is_finite() && c[1].is_finite()) {
                *c = [0.0; 3];
            }
            c[2] = weight(c[0], c[1]);
        }
    });
    Cells { w, h, v }
}

/// Weighted Gaussian average of the cells.
fn blur(c: &Cells) -> Cells {
    let g: [f32; REACH + 1] = std::array::from_fn(|k| (-0.5 * (k as f32 / WIDTH).powi(2)).exp());
    // Along the rows; the result is turned by 90 degrees, so two passes give
    // it back upright.
    let pass = |v: &[[f32; 3]], w: usize, h: usize| {
        let mut out = vec![[0.0f32; 3]; w * h];
        out.par_chunks_mut(h).enumerate().for_each(|(x, col)| {
            let near = x.saturating_sub(REACH)..(x + REACH + 1).min(w);
            for (o, row) in col.iter_mut().zip(v.chunks_exact(w)) {
                for (i, s) in near.clone().zip(&row[near.clone()]) {
                    let g = g[i.abs_diff(x)];
                    for (o, s) in o.iter_mut().zip(s) {
                        *o += g * s;
                    }
                }
            }
        });
        out
    };
    let sums: Vec<_> = c.v.iter().map(|&[u, v, k]| [k * u, k * v, k]).collect();
    let mut v = pass(&pass(&sums, c.w, c.h), c.h, c.w);
    for s in &mut v {
        *s = [s[0] / s[2], s[1] / s[2], s[2]];
    }
    Cells { w: c.w, h: c.h, v }
}

#[cfg(test)]
mod tests {
    use super::*;

    const L: f32 = 1.0 / 255.0;

    fn frame(w: usize, h: usize, cn: f32, u: impl Fn(usize, usize) -> f32) -> Frame {
        let mut f = Frame::new(w, h);
        f.y.fill(0.5);
        for (i, o) in f.u.iter_mut().enumerate() {
            *o = u(i % w, i / w);
        }
        f.row_quality.iter_mut().for_each(|q| q.cn_db = cn);
        f
    }

    fn run(input: &Frame, filtered: &Frame) -> Frame {
        let mut o = filtered.clone();
        FaintColour::default().soften(&mut o, input);
        o
    }

    /// The filter cuts a tint that fades out over the picture at 5 levels:
    /// the edge must go, and the tint be weaker than it came.
    #[test]
    fn a_cut_tint_fades_out_softly() {
        let tint = |x: usize, _| 10.0 * L * (1.0 - x as f32 / 300.0);
        let input = frame(300, 80, 5.0, tint);
        let cut = frame(300, 80, 5.0, |x, y| if tint(x, y) < 5.0 * L { 0.0 } else { tint(x, y) });
        let step = |f: &Frame| (1..300).map(|x| (f.u[40 * 300 + x] - f.u[40 * 300 + x - 1]).abs()).fold(0.0, f32::max);
        let o = run(&input, &cut);
        assert!(step(&cut) > 4.9 * L && step(&o) < 0.2 * L, "{} {}", step(&cut) / L, step(&o) / L);
        for x in [60, 150, 240] {
            let (is, was) = (o.u[40 * 300 + x], tint(x, 0));
            assert!(is > 0.1 * was && is < 0.4 * was, "at {x}: {} of {}", is / L, was / L);
        }
        assert_eq!(o.y, cut.y);
    }

    #[test]
    fn clear_colour_stays_and_does_not_leak() {
        // Orange on the left, grey on the right.
        let input = frame(200, 80, 0.0, |x, _| if x < 100 { 60.0 * L } else { 0.0 });
        let o = run(&input, &input);
        for (x, (a, b)) in o.u[40 * 200..41 * 200].iter().zip(&input.u[40 * 200..]).enumerate() {
            assert!((a - b).abs() < 0.5 * L, "at {x}: {} for {}", a / L, b / L);
        }
    }

    #[test]
    fn strong_or_unknown_signal_changes_nothing() {
        for cn in [WEAK.1, 30.0, f32::NAN] {
            let input = frame(60, 40, cn, |_, _| 8.0 * L);
            let filtered = frame(60, 40, cn, |x, _| (x % 7) as f32 * L);
            assert_eq!(run(&input, &filtered).u, filtered.u, "C/N {cn}");
        }
    }

    /// A fade of a few fields in strong signal does not change the colour much.
    #[test]
    fn a_short_fade_does_not_switch_it() {
        let mut s = FaintColour::default();
        let (strong, weak) = (frame(60, 40, 22.0, |_, _| 8.0 * L), frame(60, 40, 0.0, |_, _| 8.0 * L));
        s.soften(&mut strong.clone(), &strong);
        let mut last = 0.0;
        for _ in 0..6 {
            let mut o = weak.clone();
            s.soften(&mut o, &weak);
            last = 8.0 - o.u[20 * 60 + 30] / L;
        }
        assert!(last < 0.5, "{last} levels less after 0.1 s");
        for _ in 0..90 {
            let mut o = weak.clone();
            s.soften(&mut o, &weak);
            last = 8.0 - o.u[20 * 60 + 30] / L;
        }
        assert!(last > 4.0, "only {last} levels less after 1.5 s");
    }

    #[test]
    fn small_and_broken_pictures() {
        for (w, h) in [(1, 1), (3, 2), (5, 9), (33, 7)] {
            let mut input = frame(w, h, 0.0, |_, _| 5.0 * L);
            input.u[0] = f32::NAN;
            let filtered = frame(w, h, 0.0, |_, _| 0.0);
            let o = run(&input, &filtered);
            assert!(o.u.iter().chain(&o.v).all(|v| v.is_finite()), "{w} x {h}");
        }
        let mut o = frame(8, 8, 0.0, |_, _| 5.0 * L);
        let before = o.u.clone();
        FaintColour::default().soften(&mut o, &frame(4, 4, 0.0, |_, _| 0.0));
        assert_eq!(o.u, before);
    }

    /// Time per field: `cargo test --release -p openvrx-video faint -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn cost_of_a_live_field() {
        let input = frame(754, 480, 0.0, |x, y| ((x * 7 + y * 3) % 40) as f32 * L);
        let mut s = FaintColour::default();
        let mut ms: Vec<f64> = (0..400)
            .map(|_| {
                let mut o = input.clone();
                let t = std::time::Instant::now();
                s.soften(&mut o, &input);
                t.elapsed().as_secs_f64() * 1e3
            })
            .collect();
        ms.sort_by(f64::total_cmp);
        println!("median {:.2} ms, 99 % {:.2} ms", ms[200], ms[395]);
    }
}
