// SPDX-License-Identifier: GPL-3.0-or-later
//! Damage-mask driven concealment on decoded fields.
//!
//! - C1 sparkle/click concealment: samples the damage mask flags on an
//!   otherwise good line are filled from the previous same-parity field
//!   where the neighbourhood is static, else by edge-directed spatial
//!   interpolation from the lines above and below (ELA over five
//!   directions), else by vertical interpolation from the nearest clean
//!   lines, else horizontally for short runs.
//! - C2 bad-line/dropout replacement: a line whose damage covers at least
//!   `bad_line_fraction` of the picture is replaced from the previous
//!   same-parity field where the surrounding lines show no motion, else
//!   spatially; when no spatial source exists the past field is used as a
//!   best effort.
//! - C3 streaks in weak areas: where most of the line around a sample is
//!   graded `weak_damage` or worse, the neighbouring lines are no safer than
//!   the line itself, and copying one of them spreads its streaks. There a
//!   sample that stands out of the lines above and below and of the median
//!   of the five lines around it is replaced by that median, and so are the
//!   marked samples that take no past fill. The median comes from the
//!   current field only, so it never shows an old picture. Where most of
//!   the area is broken the median fails too; `dense` picks the look there.
//!
//! Safety rules:
//! - Only samples at or above `min_damage` in the mask are ever modified,
//!   and in weak areas those at or above `weak_damage`.
//! - Filling from the past is limited per region (blocks of 16 field lines
//!   x 64 samples): a block may be filled from the past for at most
//!   `max_past_fields` consecutive fields. After that the raw picture shows
//!   again in that block until a field arrives that needs no past fill
//!   there. Breakup is the pilot's range warning and must stay visible.
//!
//! The per-line work depends only on the unrepaired field, the previous
//! repaired field and the block permissions frozen at field start, so the
//! streaming and the whole-field paths give identical results.

use openvrx_core::quality::damage;
use openvrx_core::{YuvField, VideoStandard};
use crate::util::RowsMut;
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use std::borrow::Cow;
use std::ops::Range;
use std::sync::Arc;

/// Region size for the past-fill limit.
pub const BLOCK_LINES: usize = 16;
pub const BLOCK_WIDTH: usize = 64;
/// Lines below a line that must be decoded before it can be repaired.
pub const LOOKAHEAD: usize = 2;

/// What a dense patch looks like: a weak area so broken that the median of
/// its lines is as likely to be a streak as the picture.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DensePatches {
    /// The median all the same. Calm, but mostly dark whatever is there.
    #[default]
    Dark,
    /// No median: the breakup shows as black and white flecks.
    Speckle,
    /// The local mean: a soft patch without detail.
    Grey,
}

impl DensePatches {
    pub const ALL: [DensePatches; 3] = [DensePatches::Dark, DensePatches::Speckle, DensePatches::Grey];

    pub fn name(self) -> &'static str {
        match self {
            DensePatches::Dark => "Solid dark",
            DensePatches::Speckle => "Speckle",
            DensePatches::Grey => "Smooth grey",
        }
    }

    pub fn next(self) -> Self {
        match self {
            DensePatches::Dark => DensePatches::Speckle,
            DensePatches::Speckle => DensePatches::Grey,
            DensePatches::Grey => DensePatches::Dark,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RepairConfig {
    /// C1 sparkle concealment.
    pub sparkle: bool,
    /// C2 bad-line / dropout replacement.
    pub dropout: bool,
    /// Allow filling from the previous same-parity field.
    pub temporal: bool,
    /// Lowest damage value treated as damaged.
    pub min_damage: u8,
    /// Damaged fraction of a line that makes it a bad line (C2).
    pub bad_line_fraction: f32,
    /// Consecutive fields a region may be filled from the past.
    pub max_past_fields: u8,
    /// Mean absolute Y difference (0..1) below which a neighbourhood is
    /// static, on top of the noise allowance.
    pub motion_threshold: f32,
    /// C3 streak concealment in weak areas.
    pub weak: bool,
    /// Lowest damage value that counts towards a weak area. Below
    /// `min_damage`: the signal is weak there, the sample may still be good.
    pub weak_damage: u8,
    /// Luma distance (0..1) from the local median that makes a sample of a
    /// weak area a streak.
    pub weak_threshold: f32,
    /// Line C/N (dB) at or above which nothing on the line is weak: FM noise
    /// only breaks into streaks near the threshold, and on a better line the
    /// grade means fine picture detail.
    pub weak_max_cn_db: f32,
    /// The look of the patches too broken for the median.
    pub dense: DensePatches,
}

impl Default for RepairConfig {
    fn default() -> Self {
        RepairConfig {
            sparkle: true,
            dropout: true,
            temporal: true,
            min_damage: damage::CLICK,
            bad_line_fraction: 0.5,
            max_past_fields: 3,
            motion_threshold: 0.02,
            weak: true,
            weak_damage: damage::NOISY,
            weak_threshold: 0.15,
            weak_max_cn_db: 8.0,
            dense: DensePatches::Dark,
        }
    }
}

/// Counters for the OSD and tests.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct RepairStats {
    pub temporal_samples: u64,
    pub spatial_samples: u64,
    pub unrepaired_samples: u64,
    /// Samples where a past fill was wanted but the region limit blocked it.
    pub limited_samples: u64,
    pub bad_lines: u64,
}

impl std::ops::AddAssign for RepairStats {
    fn add_assign(&mut self, o: RepairStats) {
        self.temporal_samples += o.temporal_samples;
        self.spatial_samples += o.spatial_samples;
        self.unrepaired_samples += o.unrepaired_samples;
        self.limited_samples += o.limited_samples;
        self.bad_lines += o.bad_lines;
    }
}

pub struct Repairer {
    cfg: RepairConfig,
    standard: VideoStandard,
    width: usize,
    lines: usize,
    bx: usize,
    by: usize,
    /// Consecutive past-filled fields per block.
    counters: Vec<u8>,
    /// Blocks allowed to take past fills in the current field.
    allowed: Vec<bool>,
    /// Blocks that wanted a past fill in the current field.
    demand: Vec<bool>,
    history: Vec<Arc<YuvField>>,
    cur_key: Option<(u64, openvrx_core::FieldParity)>,
    done: usize,
    field_stats: RepairStats,
    total: RepairStats,
}

impl Repairer {
    pub fn new(standard: VideoStandard, cfg: &RepairConfig) -> Repairer {
        let p = standard.params();
        let width = p.active_width();
        let lines = p.active_lines_per_field as usize;
        let bx = width.div_ceil(BLOCK_WIDTH);
        let by = lines.div_ceil(BLOCK_LINES);
        Repairer {
            cfg: cfg.clone(),
            standard,
            width,
            lines,
            bx,
            by,
            counters: vec![0; bx * by],
            allowed: vec![true; bx * by],
            demand: vec![false; bx * by],
            history: Vec::new(),
            cur_key: None,
            done: 0,
            field_stats: RepairStats::default(),
            total: RepairStats::default(),
        }
    }

    pub fn set_config(&mut self, cfg: &RepairConfig) {
        self.cfg = cfg.clone();
    }

    pub fn config(&self) -> &RepairConfig {
        &self.cfg
    }

    pub fn stats(&self) -> RepairStats {
        self.total
    }

    pub fn last_field_stats(&self) -> RepairStats {
        self.field_stats
    }

    /// Consecutive past-fill count of the block holding field line `j`,
    /// sample `x`.
    pub fn block_count(&self, j: usize, x: usize) -> u8 {
        self.counters[(j / BLOCK_LINES) * self.bx + x / BLOCK_WIDTH]
    }

    pub fn reset(&mut self) {
        let cfg = self.cfg.clone();
        *self = Repairer::new(self.standard, &cfg);
    }

    fn begin(&mut self, src: &YuvField) {
        let max = self.cfg.max_past_fields;
        for (a, &c) in self.allowed.iter_mut().zip(&self.counters) {
            *a = c < max;
        }
        self.demand.fill(false);
        self.cur_key = Some((src.seq, src.parity));
        self.done = 0;
        self.field_stats = RepairStats::default();
    }

    fn prev_same_parity(&self, src: &YuvField) -> Option<&YuvField> {
        self.history
            .iter()
            .find(|h| h.parity == src.parity && h.seq + 2 == src.seq)
            .map(|h| h.as_ref())
    }

    /// Repairs every line whose lookahead is decoded (`lines_ready` active
    /// lines of `src` are final, `complete` when all are). Lines are
    /// written to `out` (which must have the same geometry); returns the
    /// newly finished lines.
    pub fn advance(&mut self, src: &YuvField, lines_ready: usize, complete: bool, out: &mut YuvField, parallel: bool) -> Range<usize> {
        if self.cur_key != Some((src.seq, src.parity)) {
            self.begin(src);
        }
        let target = if complete {
            self.lines
        } else {
            lines_ready.saturating_sub(LOOKAHEAD).min(self.lines)
        };
        let start = self.done;
        if target <= start {
            return start..start;
        }
        let w = self.width;
        let enabled = self.cfg.sparkle || self.cfg.dropout;
        let prev = if self.cfg.temporal { self.prev_same_parity(src) } else { None };
        let ctx = LineCtx {
            cfg: &self.cfg,
            src,
            prev,
            allowed: &self.allowed,
            bx: self.bx,
            lines_avail: if complete { self.lines } else { lines_ready },
        };
        let job = |(i, (((y, u), v), d)): (usize, RowsMut)| -> (RepairStats, Vec<usize>) {
            let j = start + i;
            y.copy_from_slice(&src.y[j * w..(j + 1) * w]);
            u.copy_from_slice(&src.u[j * w..(j + 1) * w]);
            v.copy_from_slice(&src.v[j * w..(j + 1) * w]);
            d.copy_from_slice(&src.damage[j * w..(j + 1) * w]);
            if enabled {
                ctx.repair_line(j, y, u, v, d)
            } else {
                (RepairStats::default(), Vec::new())
            }
        };
        let ys = &mut out.y[start * w..target * w];
        let us = &mut out.u[start * w..target * w];
        let vs = &mut out.v[start * w..target * w];
        let ds = &mut out.damage[start * w..target * w];
        let results: Vec<(RepairStats, Vec<usize>)> = if parallel {
            ys.par_chunks_mut(w)
                .zip(us.par_chunks_mut(w))
                .zip(vs.par_chunks_mut(w))
                .zip(ds.par_chunks_mut(w))
                .enumerate()
                .map(job)
                .collect()
        } else {
            ys.chunks_mut(w)
                .zip(us.chunks_mut(w))
                .zip(vs.chunks_mut(w))
                .zip(ds.chunks_mut(w))
                .enumerate()
                .map(job)
                .collect()
        };
        for (st, blocks) in results {
            self.field_stats += st;
            for b in blocks {
                self.demand[b] = true;
            }
        }
        for j in start..target {
            out.quality[j] = src.quality[j];
            out.source[j] = src.source[j];
        }
        out.first_ns = src.first_ns;
        out.last_ns = src.last_ns;
        self.done = target;
        start..target
    }

    /// Finishes the field: updates the per-region past-fill counters and
    /// keeps the repaired field as the temporal source.
    pub fn finish_field(&mut self, src: &YuvField, out: &mut YuvField, parallel: bool) -> Range<usize> {
        let r = self.finish_lines(src, out, parallel);
        self.remember(Arc::new(out.clone()));
        r
    }

    /// `finish_field` without keeping the temporal source: the caller
    /// passes the finished field to `remember` (shared, no copy).
    pub(crate) fn finish_lines(&mut self, src: &YuvField, out: &mut YuvField, parallel: bool) -> Range<usize> {
        let r = self.advance(src, self.lines, true, out, parallel);
        for (c, &d) in self.counters.iter_mut().zip(&self.demand) {
            *c = if d { c.saturating_add(1) } else { 0 };
        }
        self.total += self.field_stats;
        self.cur_key = None;
        r
    }

    /// Keeps a repaired field as the temporal source of later fields.
    pub(crate) fn remember(&mut self, f: Arc<YuvField>) {
        self.history.insert(0, f);
        self.history.truncate(2);
    }

    /// Whole-field convenience.
    pub fn repair_field(&mut self, src: &YuvField) -> YuvField {
        let mut out = src.clone();
        self.finish_field(src, &mut out, true);
        out
    }

    /// Rows in the block grid (for tests).
    pub fn block_rows(&self) -> usize {
        self.by
    }
}

struct LineCtx<'a> {
    cfg: &'a RepairConfig,
    src: &'a YuvField,
    prev: Option<&'a YuvField>,
    allowed: &'a [bool],
    bx: usize,
    lines_avail: usize,
}

/// Samples each side of a sample that decide whether its area is weak.
const WEAK_REACH: usize = 16;
/// Sideways distance of the median's outer columns: far enough apart that
/// the narrowed video band has not already smeared the same noise over them.
const MEDIAN_STEP: usize = 5;
/// Samples the lane-wise median works on at once.
pub(crate) const LANES: usize = 8;
/// Mean step in luma from a line to the next where a patch starts to count
/// as dense, and where it fully does. Streaks are one line tall, so they
/// raise it far more than picture detail does.
const DENSE_ROUGH: (f32, f32) = (0.16, 0.24);
/// Samples each side that the roughness and the local mean are taken over.
const DENSE_REACH: usize = 24;

/// The dense patches of one line.
struct Dense {
    /// 0: not dense, 1: fully, in between at the rim of a patch.
    weight: Vec<f32>,
    /// Local mean (Y, U, V).
    mean: Vec<[f32; 3]>,
}

impl Dense {
    /// `c` moved towards the local mean by the weight at x.
    fn soften(&self, x: usize, c: (f32, f32, f32)) -> (f32, f32, f32) {
        let (k, m) = (self.weight[x], self.mean[x]);
        (c.0 + (m[0] - c.0) * k, c.1 + (m[1] - c.1) * k, c.2 + (m[2] - c.2) * k)
    }
}

/// One line of a field with weak areas.
struct WeakLine {
    /// The sample lies in a weak area (and `y` holds a value there).
    area: Vec<bool>,
    /// Luma median of the five lines around it, three samples from each.
    y: Vec<f32>,
    /// U and V medians of the five lines, at the same samples as `y`.
    u: Vec<f32>,
    v: Vec<f32>,
    /// The five lines, those outside the picture replaced by the nearest.
    rows: [usize; 5],
    /// Dense patches to soften (`DensePatches::Grey` only).
    dense: Option<Dense>,
}

impl WeakLine {
    /// The replacement (Y, U, V) for sample x.
    fn fill(&self, x: usize) -> (f32, f32, f32) {
        (self.y[x], self.u[x], self.v[x])
    }
}

/// Lane-wise median of an odd number of rows (at least 3). Forgetful
/// selection: the smallest and the largest of any n / 2 + 2 of the n values
/// cannot be the median, so drop them, take in the next value and repeat.
pub(crate) fn median<const N: usize>(mut c: [[f32; LANES]; N]) -> [f32; LANES] {
    #[inline(always)]
    fn order<const N: usize>(c: &mut [[f32; LANES]; N], a: usize, b: usize) {
        let (p, q) = (c[a], c[b]);
        for i in 0..LANES {
            c[a][i] = if p[i] < q[i] { p[i] } else { q[i] };
            c[b][i] = if p[i] < q[i] { q[i] } else { p[i] };
        }
    }
    let (mut lo, mut hi) = (0, (N / 2 + 2).min(N));
    let mut next = hi;
    loop {
        for k in lo + 1..hi {
            order(&mut c, lo, k);
        }
        for k in lo + 1..hi - 1 {
            order(&mut c, k, hi - 1);
        }
        lo += 1;
        hi -= 1;
        if hi - lo == 1 {
            return c[lo];
        }
        if next < N {
            c[hi] = c[next];
            next += 1;
            hi += 1;
        }
    }
}

enum Fill {
    Temporal,
    Spatial,
}

impl LineCtx<'_> {
    #[inline]
    fn bad(&self, j: usize, x: usize) -> bool {
        self.src.damage[j * self.src.width + x] >= self.cfg.min_damage
    }

    fn repair_line(&self, j: usize, y: &mut [f32], u: &mut [f32], v: &mut [f32], d: &mut [u8]) -> (RepairStats, Vec<usize>) {
        let w = self.src.width;
        let thr = self.cfg.min_damage;
        let mut st = RepairStats::default();
        let mut blocks = Vec::new();
        let weak = if self.cfg.weak { self.weak_line(j) } else { None };
        let count = d.iter().filter(|&&v| v >= thr).count();
        if let Some(m) = &weak {
            st.spatial_samples += self.fill_streaks(j, m, [&mut *y, &mut *u, &mut *v], d);
        }
        if count == 0 {
            return (st, blocks);
        }
        let bad_line = count as f32 >= self.cfg.bad_line_fraction * w as f32;
        if bad_line {
            st.bad_lines += 1;
            if !self.cfg.dropout {
                st.unrepaired_samples += count as u64;
                return (st, blocks);
            }
        } else if !self.cfg.sparkle {
            st.unrepaired_samples += count as u64;
            return (st, blocks);
        }
        let q = &self.src.quality[j];
        let sigma = if q.noise_ire.is_finite() { (q.noise_ire / 100.0).min(0.3) } else { 0.02 };
        // Process damaged runs.
        let src_d = &self.src.damage[j * w..(j + 1) * w];
        let mut x = 0;
        while x < w {
            if src_d[x] < thr {
                x += 1;
                continue;
            }
            let rs = x;
            while x < w && src_d[x] >= thr {
                x += 1;
            }
            let run = rs..x;
            let static_state = self.prev.and_then(|p| self.static_check(p, j, run.clone(), sigma));
            for xx in run.clone() {
                let block = (j / BLOCK_LINES) * self.bx + xx / BLOCK_WIDTH;
                let temporal_ok = self
                    .prev
                    .map(|p| p.damage[j * w + xx] < thr)
                    .unwrap_or(false);
                let mut spatial = self.spatial(j, xx, run.clone());
                // Decide what we would like to use.
                let want_past = temporal_ok && (static_state == Some(true) || (bad_line && spatial.is_none()));
                // The median instead of a neighbour in a weak area, and where
                // there is no neighbour: inside a gap of lost lines it still
                // reaches the lines at the edges.
                if let Some(m) = &weak {
                    if m.y[xx].is_finite() && (m.area[xx] || spatial.is_none()) {
                        spatial = Some(m.fill(xx));
                    }
                    if let (Some(g), Some(s)) = (&m.dense, spatial) {
                        spatial = Some(g.soften(xx, s));
                    }
                }
                let mut fill = None;
                if want_past {
                    if !blocks.contains(&block) {
                        blocks.push(block);
                    }
                    if self.allowed[block] {
                        fill = Some(Fill::Temporal);
                    } else {
                        st.limited_samples += 1;
                    }
                }
                if fill.is_none() && spatial.is_some() {
                    fill = Some(Fill::Spatial);
                }
                match fill {
                    Some(Fill::Temporal) => {
                        let p = self.prev.expect("prev");
                        let k = j * w + xx;
                        y[xx] = p.y[k];
                        u[xx] = p.u[k];
                        v[xx] = p.v[k];
                        d[xx] = d[xx].min(damage::REPAIRED);
                        st.temporal_samples += 1;
                    }
                    Some(Fill::Spatial) => {
                        let (a, b, c) = spatial.expect("spatial");
                        y[xx] = a;
                        u[xx] = b;
                        v[xx] = c;
                        d[xx] = d[xx].min(damage::REPAIRED);
                        st.spatial_samples += 1;
                    }
                    None => st.unrepaired_samples += 1,
                }
            }
        }
        (st, blocks)
    }

    /// The weak areas of line j and its local medians, None when the line has
    /// neither a weak area nor lost samples.
    fn weak_line(&self, j: usize) -> Option<WeakLine> {
        let w = self.src.width;
        let s = self.src;
        let lines = s.lines.min(self.lines_avail);
        let row = &s.damage[j * w..(j + 1) * w];
        // Most of the samples within WEAK_REACH must be weak: a grade on a few
        // samples alone is more often fine picture detail than a weak signal.
        // Nor may the marks fill the window: a solid marked run is a dropout,
        // which the lines around it fill better.
        let is_weak = |v: u8| v >= self.cfg.weak_damage && v < damage::LOST;
        let is_mark = |v: u8| v >= self.cfg.min_damage && v < damage::SEVERE;
        let mut area = vec![false; w];
        // Weak however many marks: where a dense patch may be.
        let mut any_weak = vec![false; w];
        let (mut weak, mut marks) = (0usize, 0usize);
        // An unknown C/N (NaN) is not below the limit: no weak area.
        let end = if s.quality[j].cn_db < self.cfg.weak_max_cn_db { w + WEAK_REACH } else { 0 };
        for x in 0..end {
            if x < w {
                weak += is_weak(row[x]) as usize;
                marks += is_mark(row[x]) as usize;
            }
            if x > 2 * WEAK_REACH {
                let gone = row[x - 2 * WEAK_REACH - 1];
                weak -= is_weak(gone) as usize;
                marks -= is_mark(gone) as usize;
            }
            // The window is now centred on x - WEAK_REACH.
            if x >= WEAK_REACH {
                let c = x - WEAK_REACH;
                any_weak[c] = weak > WEAK_REACH && row[c] < damage::LOST;
                area[c] = any_weak[c] && marks <= 3 * WEAK_REACH / 2;
            }
        }
        let dense_on = self.cfg.dense != DensePatches::Dark && any_weak.contains(&true);
        if !area.contains(&true) && !row.contains(&damage::LOST) && !dense_on {
            return None;
        }
        let rows: [usize; 5] = std::array::from_fn(|k| (j + k).saturating_sub(2).min(lines - 1));
        // Their luma, lost samples taken from the nearest line that has one.
        let lum: Vec<Cow<[f32]>> = rows
            .iter()
            .map(|&r| {
                let y = &s.y[r * w..(r + 1) * w];
                let dr = &s.damage[r * w..(r + 1) * w];
                if !dr.contains(&damage::LOST) {
                    return y.into();
                }
                let mut o = y.to_vec();
                for x in 0..w {
                    if dr[x] == damage::LOST {
                        o[x] = rows
                            .iter()
                            .filter(|&&q| s.damage[q * w + x] < damage::LOST)
                            .min_by_key(|&&q| q.abs_diff(r))
                            .map_or(f32::NAN, |&q| s.y[q * w + x]);
                    }
                }
                o.into()
            })
            .collect();
        let mut dense = dense_on.then(|| self.dense(&lum, &rows, &any_weak));
        if self.cfg.dense == DensePatches::Speckle {
            if let Some(g) = dense.take() {
                for (a, k) in area.iter_mut().zip(&g.weight) {
                    *a &= *k < 0.5;
                }
            }
        }
        let mut y = vec![f32::NAN; w];
        let (mut u, mut v) = (vec![0.0; w], vec![0.0; w]);
        for x in (0..w).step_by(LANES) {
            let n = LANES.min(w - x);
            if !area[x..x + n].contains(&true) && !row[x..x + n].contains(&damage::LOST) {
                continue;
            }
            let mut c = [[0f32; LANES]; 15];
            let inside = x >= MEDIAN_STEP && x + LANES + MEDIAN_STEP <= w;
            for (l, c) in lum.iter().zip(c.chunks_exact_mut(3)) {
                // Away from the edges, on a line with no lost samples: copy.
                if let (true, Cow::Borrowed(l)) = (inside, l) {
                    c[0].copy_from_slice(&l[x - MEDIAN_STEP..][..LANES]);
                    c[1].copy_from_slice(&l[x..][..LANES]);
                    c[2].copy_from_slice(&l[x + MEDIAN_STEP..][..LANES]);
                    continue;
                }
                for i in 0..n {
                    let mid = l[x + i];
                    let side = |v: f32| if v.is_nan() { mid } else { v };
                    c[0][i] = side(l[(x + i).saturating_sub(MEDIAN_STEP)]);
                    c[1][i] = mid;
                    c[2][i] = side(l[(x + i + MEDIAN_STEP).min(w - 1)]);
                }
            }
            y[x..x + n].copy_from_slice(&median(c)[..n]);
            for (o, p) in [(&mut u, &s.u), (&mut v, &s.v)] {
                let mut c = [[0f32; LANES]; 5];
                for (c, r) in c.iter_mut().zip(rows) {
                    c[..n].copy_from_slice(&p[r * w + x..r * w + x + n]);
                }
                o[x..x + n].copy_from_slice(&median(c)[..n]);
            }
        }
        Some(WeakLine { area, y, u, v, rows, dense })
    }

    /// The dense patches among the weak samples of a line, from the luma of
    /// the five lines around it.
    fn dense(&self, lum: &[Cow<[f32]>], rows: &[usize; 5], weak: &[bool]) -> Dense {
        let w = self.src.width;
        // Per column: is it usable, roughness, Y, U, V.
        let mut col = vec![[0f32; 5]; w];
        for (x, c) in col.iter_mut().enumerate() {
            let y: [f32; 5] = std::array::from_fn(|k| lum[k][x].clamp(0.0, 1.0));
            if y.iter().any(|v| v.is_nan()) {
                continue; // lost on all five lines
            }
            let mean = |p: &[f32]| rows.iter().map(|&r| p[r * w + x]).sum::<f32>() / 5.0;
            let rough = y.windows(2).map(|p| (p[1] - p[0]).abs()).sum::<f32>() / 4.0;
            *c = [1.0, rough, y.iter().sum::<f32>() / 5.0, mean(&self.src.u), mean(&self.src.v)];
        }
        let mut g = Dense { weight: vec![0.0; w], mean: vec![[0.0; 3]; w] };
        // f64: the running sum must not depend on what went through it.
        let mut sum = [0f64; 5];
        for x in 0..w + DENSE_REACH {
            if x < w {
                for (s, c) in sum.iter_mut().zip(col[x]) {
                    *s += c as f64;
                }
            }
            if x > 2 * DENSE_REACH {
                for (s, c) in sum.iter_mut().zip(col[x - 2 * DENSE_REACH - 1]) {
                    *s -= c as f64;
                }
            }
            if x >= DENSE_REACH && weak[x - DENSE_REACH] && sum[0] > 0.5 {
                let c = x - DENSE_REACH;
                let m = sum.map(|s| (s / sum[0]) as f32);
                g.weight[c] = ((m[1] - DENSE_ROUGH.0) / (DENSE_ROUGH.1 - DENSE_ROUGH.0)).clamp(0.0, 1.0);
                g.mean[c] = [m[2], m[3], m[4]];
            }
        }
        g
    }

    /// Replaces the unmarked samples of line j's weak areas that stand out of
    /// their surroundings (the marked ones are filled as damage). Returns how
    /// many.
    fn fill_streaks(&self, j: usize, m: &WeakLine, out: [&mut [f32]; 3], d: &mut [u8]) -> u64 {
        let w = self.src.width;
        let sy = &self.src.y[j * w..(j + 1) * w];
        let sd = &self.src.damage[j * w..(j + 1) * w];
        let [y, u, v] = out;
        // Compared as displayed: noise beyond black or white is not visible.
        let shown = |v: f32| v.clamp(0.0, 1.0);
        // A streak is thin: it stands out of one of the two lines above and
        // of one of the two below, the same way as out of the median. Picture
        // detail four lines tall or more never does; thinner detail can.
        let line = |k: usize| &self.src.y[m.rows[k] * w..(m.rows[k] + 1) * w];
        let (l0, l1, l3, l4, my) = (line(0), line(1), line(3), line(4), &m.y[..w]);
        let mut far = vec![false; w];
        for (x, far) in far.iter_mut().enumerate() {
            let c = shown(sy[x]);
            let off = c - shown(my[x]);
            let side = if off < 0.0 { -1.0 } else { 1.0 };
            let out_of = |v: f32| (c - shown(v)) * side > self.cfg.weak_threshold;
            // `|` and `&`, not `||` and `&&`: no branches, so it vectorises.
            *far = (off * side > self.cfg.weak_threshold) & (out_of(l0[x]) | out_of(l1[x])) & (out_of(l3[x]) | out_of(l4[x]));
        }
        let mut filled = 0;
        for x in 0..w {
            if sd[x] < self.cfg.weak_damage || sd[x] >= self.cfg.min_damage {
                continue;
            }
            // The flanks of a streak, still under the threshold, go with it.
            let streak = m.area[x] && far[x.saturating_sub(2)..(x + 3).min(w)].contains(&true);
            if streak {
                (y[x], u[x], v[x]) = m.fill(x);
            }
            let soft = m.dense.as_ref().filter(|g| g.weight[x] > 0.0);
            if let Some(g) = soft {
                (y[x], u[x], v[x]) = g.soften(x, (y[x], u[x], v[x]));
            }
            if streak || soft.is_some() {
                d[x] = d[x].max(damage::REPAIRED);
                filled += 1;
            }
        }
        filled
    }

    /// Some(true) when the neighbourhood of `run` on line j matches the
    /// previous same-parity field, Some(false) when it moved, None when
    /// too few clean samples exist to tell.
    fn static_check(&self, prev: &YuvField, j: usize, run: Range<usize>, sigma: f32) -> Option<bool> {
        let w = self.src.width;
        let thr = self.cfg.min_damage;
        let lo = run.start.saturating_sub(12);
        let hi = (run.end + 12).min(w);
        let j0 = j.saturating_sub(2);
        let j1 = (j + 2).min(self.lines_avail.saturating_sub(1)).min(self.src.lines - 1);
        let mut sum = 0.0f32;
        let mut n = 0usize;
        for jj in j0..=j1 {
            for x in lo..hi {
                let k = jj * w + x;
                if self.src.damage[k] >= thr || prev.damage[k] >= thr {
                    continue;
                }
                sum += (self.src.y[k] - prev.y[k]).abs()
                    + 0.5 * ((self.src.u[k] - prev.u[k]).abs() + (self.src.v[k] - prev.v[k]).abs());
                n += 1;
            }
        }
        if n < 16 {
            return None;
        }
        let mean = sum / n as f32;
        Some(mean < self.cfg.motion_threshold + 1.6 * sigma)
    }

    /// Spatial estimate (Y, U, V) for sample x of line j.
    fn spatial(&self, j: usize, x: usize, run: Range<usize>) -> Option<(f32, f32, f32)> {
        let w = self.src.width;
        let lines = self.src.lines.min(self.lines_avail);
        let s = self.src;
        let at = |jj: usize, xx: usize| jj * w + xx;
        // ELA between the adjacent lines.
        if j >= 1 && j + 1 < lines {
            let (ja, jb) = (j - 1, j + 1);
            let mut best: Option<(f32, isize)> = None;
            for dd in -2isize..=2 {
                let xa = x as isize + dd;
                let xb = x as isize - dd;
                if xa - 1 < 0 || xb - 1 < 0 || xa + 1 >= w as isize || xb + 1 >= w as isize {
                    continue;
                }
                let (xa, xb) = (xa as usize, xb as usize);
                if self.bad(ja, xa) || self.bad(jb, xb) {
                    continue;
                }
                let mut cost = 0.0;
                let mut ok = true;
                for i in -1isize..=1 {
                    let pa = (xa as isize + i) as usize;
                    let pb = (xb as isize + i) as usize;
                    if self.bad(ja, pa) || self.bad(jb, pb) {
                        ok = false;
                        break;
                    }
                    cost += (s.y[at(ja, pa)] - s.y[at(jb, pb)]).abs();
                }
                if !ok {
                    continue;
                }
                cost += 0.004 * dd.unsigned_abs() as f32;
                if best.map(|b| cost < b.0).unwrap_or(true) {
                    best = Some((cost, dd));
                }
            }
            if let Some((_, dd)) = best {
                let ka = at(ja, (x as isize + dd) as usize);
                let kb = at(jb, (x as isize - dd) as usize);
                return Some((
                    0.5 * (s.y[ka] + s.y[kb]),
                    0.5 * (s.u[ka] + s.u[kb]),
                    0.5 * (s.v[ka] + s.v[kb]),
                ));
            }
        }
        // Nearest clean lines above and below within two lines.
        let mut above = None;
        for dj in 1..=2 {
            if j >= dj && !self.bad(j - dj, x) {
                above = Some(j - dj);
                break;
            }
        }
        let mut below = None;
        for dj in 1..=2 {
            if j + dj < lines && !self.bad(j + dj, x) {
                below = Some(j + dj);
                break;
            }
        }
        match (above, below) {
            (Some(a), Some(b)) => {
                let t = (j - a) as f32 / (b - a) as f32;
                let ka = at(a, x);
                let kb = at(b, x);
                return Some((
                    s.y[ka] + t * (s.y[kb] - s.y[ka]),
                    s.u[ka] + t * (s.u[kb] - s.u[ka]),
                    s.v[ka] + t * (s.v[kb] - s.v[ka]),
                ));
            }
            (Some(a), None) if j - a == 1 => {
                let k = at(a, x);
                return Some((s.y[k], s.u[k], s.v[k]));
            }
            (None, Some(b)) if b - j == 1 => {
                let k = at(b, x);
                return Some((s.y[k], s.u[k], s.v[k]));
            }
            _ => {}
        }
        // Horizontal interpolation across a short run.
        if run.len() <= 16 && run.start >= 1 && run.end < w {
            let ka = at(j, run.start - 1);
            let kb = at(j, run.end);
            let t = (x - run.start + 1) as f32 / (run.len() + 1) as f32;
            return Some((
                s.y[ka] + t * (s.y[kb] - s.y[ka]),
                s.u[ka] + t * (s.u[kb] - s.u[ka]),
                s.v[ka] + t * (s.v[kb] - s.v[ka]),
            ));
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Rng;

    fn check<const N: usize>(rng: &mut Rng) {
        for _ in 0..200 {
            let mut c = [[0f32; LANES]; N];
            for v in c.iter_mut().flatten() {
                // Few distinct values, so ties are common.
                *v = rng.below(20) as f32;
            }
            let want: [f32; LANES] = std::array::from_fn(|i| {
                let mut s: Vec<f32> = c.iter().map(|r| r[i]).collect();
                s.sort_by(f32::total_cmp);
                s[N / 2]
            });
            assert_eq!(median(c), want, "{N} values");
        }
    }

    #[test]
    fn median_matches_a_sort() {
        let mut rng = Rng::new(1);
        check::<3>(&mut rng);
        check::<5>(&mut rng);
        check::<9>(&mut rng);
        check::<15>(&mut rng);
    }
}
