// SPDX-License-Identifier: GPL-3.0-or-later
//! Removes the thin black and white streaks of a weak FM signal from the luma
//! of a field, ahead of the linear filter.
//!
//! Near the threshold the noise throws single lines far off for a few dozen
//! samples. A linear filter can only spread such a streak over its
//! neighbours. Here a sample is a streak when it lies outside of three
//! others by more than a threshold, on the same side of all of them: the
//! lines above and below, and the same place in the previous field of the
//! same parity. It then takes the nearer of two estimates, the mean of the
//! two lines or the sample of the previous field. So
//!
//! - thin detail that stays put (OSD text) agrees with the previous field and
//!   is kept, and detail that moves but is two lines tall or more agrees with
//!   a neighbouring line;
//! - an area where the previous field is broken too mostly stays broken: the
//!   comparison is with that field as received, never as repaired. Breakup
//!   that lasts stays visible as the range warning it is.
//!
//! Thin detail that moves is lost, which costs more than the streaks on a
//! good line. So this fades out with the line's C/N.

use crate::util::smoothstep;
use openvrx_core::YuvField;
use serde::{Deserialize, Serialize};
use std::ops::Range;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct StreakConfig {
    pub enabled: bool,
    /// How far (luma, 0..1) a streak lies outside of its surroundings.
    pub threshold: f32,
    /// Line C/N (dB) up to which streaks go fully, and from which on nothing
    /// is changed.
    pub cn_lo_db: f32,
    pub cn_hi_db: f32,
}

impl Default for StreakConfig {
    fn default() -> Self {
        StreakConfig { enabled: false, threshold: 0.04, cn_lo_db: 6.0, cn_hi_db: 8.0 }
    }
}

/// The last field of one parity as received.
#[derive(Default)]
struct Last {
    seq: u64,
    y: Vec<f32>,
}

#[derive(Default)]
pub(crate) struct Streaks {
    last: [Last; 2],
}

impl Streaks {
    /// Cleans `lines` of `src` into `dst`, which holds a copy of them already.
    /// The line below each has to be decoded, or be outside of the field.
    pub(crate) fn clean(&self, cfg: &StreakConfig, src: &YuvField, dst: &mut YuvField, lines: Range<usize>) {
        let (w, last) = (src.width, &self.last[src.parity.index()]);
        if last.y.len() != src.y.len() || last.seq + 2 != src.seq {
            return;
        }
        for j in lines.start.max(1)..lines.end.min(src.lines - 1) {
            let cn = src.quality[j].cn_db;
            // (NaN: nothing received, nothing to compare.)
            if !(cn < cfg.cn_hi_db) {
                continue;
            }
            let k = 1.0 - smoothstep(cfg.cn_lo_db, cfg.cn_hi_db, cn);
            let row = |p: &[f32], j: usize| -> Range<usize> { j * w..((j + 1) * w).min(p.len()) };
            let at = row(&src.y, j);
            let up = &src.y[row(&src.y, j - 1)][..w];
            let dn = &src.y[row(&src.y, j + 1)][..w];
            let old = &last.y[at.clone()][..w];
            let y = &mut dst.y[at.clone()][..w];
            let u = &mut dst.u[at.clone()][..w];
            let v = &mut dst.v[at][..w];
            let (uu, ud) = (&src.u[row(&src.u, j - 1)][..w], &src.u[row(&src.u, j + 1)][..w]);
            let (vu, vd) = (&src.v[row(&src.v, j - 1)][..w], &src.v[row(&src.v, j + 1)][..w]);
            for x in 0..w {
                // As displayed: noise beyond black and white is not visible.
                let c = y[x].clamp(0.0, 1.0);
                let (a, b, o) = (up[x].clamp(0.0, 1.0), dn[x].clamp(0.0, 1.0), old[x].clamp(0.0, 1.0));
                let streak = (c < a.min(b).min(o) - cfg.threshold) | (c > a.max(b).max(o) + cfg.threshold);
                let m = 0.5 * (a + b);
                let to = if (m - c).abs() < (o - c).abs() { m } else { o };
                // No branches, so that it vectorises.
                let k = if streak { k } else { 0.0 };
                y[x] += k * (to - y[x]);
                u[x] += k * (0.5 * (uu[x] + ud[x]) - u[x]);
                v[x] += k * (0.5 * (vu[x] + vd[x]) - v[x]);
            }
        }
    }

    /// Keeps a complete field, as received, for the next one of its parity.
    pub(crate) fn remember(&mut self, f: &YuvField) {
        let l = &mut self.last[f.parity.index()];
        l.seq = f.seq;
        l.y.clone_from(&f.y);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openvrx_core::{FieldParity, VideoStandard};

    /// A grey field at `cn` dB with an OSD line one line tall at line 50.
    fn field(seq: u64, cn: f32) -> YuvField {
        let mut f = YuvField::new(VideoStandard::Ntsc, seq, FieldParity::First);
        f.y.fill(0.5);
        f.quality.iter_mut().for_each(|q| q.cn_db = cn);
        let w = f.width;
        f.y[50 * w + 100..50 * w + 140].fill(1.0);
        f
    }

    fn run(first: &YuvField, second: &YuvField) -> YuvField {
        let cfg = StreakConfig { enabled: true, ..Default::default() };
        let mut s = Streaks::default();
        s.remember(first);
        let mut out = second.clone();
        s.clean(&cfg, second, &mut out, 0..second.lines);
        out
    }

    #[test]
    fn a_streak_goes_and_still_text_stays() {
        let mut f = field(4, 3.0);
        let w = f.width;
        f.y[80 * w + 200..80 * w + 240].fill(0.0);
        let out = run(&field(2, 3.0), &f);
        assert!(out.y[80 * w + 200..80 * w + 240].iter().all(|&v| (v - 0.5).abs() < 1e-6));
        assert!(out.y[50 * w + 100..50 * w + 140].iter().all(|&v| v == 1.0));
        assert_eq!(out.y, field(4, 3.0).y);
    }

    #[test]
    fn nothing_changes_on_a_good_line_or_without_the_field_before() {
        let mut f = field(4, 9.0);
        let w = f.width;
        f.y[80 * w + 200..80 * w + 240].fill(0.0);
        assert_eq!(run(&field(2, 9.0), &f).y, f.y);
        f.quality.iter_mut().for_each(|q| q.cn_db = 3.0);
        assert_eq!(run(&field(1, 3.0), &f).y, f.y);
    }

    #[test]
    fn breakup_that_lasts_stays_visible() {
        let mut f = field(4, 3.0);
        let w = f.width;
        f.y[80 * w + 200..80 * w + 240].fill(0.0);
        let mut before = f.clone();
        before.seq = 2;
        assert_eq!(run(&before, &f).y, f.y);
    }
}
