// SPDX-License-Identifier: GPL-3.0-or-later
//! Sync separation, line flywheel, field detection and time-base
//! correction onto the standard's line-locked grid.
//!
//! Input: demodulated video in Hz at the input sample rate (delay
//! compensated, so history index `j` is input sample `j`), with per-sample
//! damage, raw |z|^2 and clip flags.
//!
//! 1. A ~1 us box filter feeds a hysteresis slicer at the midpoint of the
//!    tracked sync-tip and blanking levels. Low intervals become pulses,
//!    classified by width (equalising, horizontal, broad). While searching,
//!    the slicer level comes from percentiles of the signal.
//! 2. Acquisition: a train of horizontal pulses spaced by one (or two)
//!    nominal line periods of NTSC or PAL locks the flywheel and picks the
//!    standard (the periods differ by 0.7 %; the match tolerance is 0.25 %).
//! 3. Flywheel: a two-state Kalman filter (0H position, line period in
//!    input samples) predicts each line start. The pulse found near the
//!    prediction is timed to sub-sample precision by Newton iteration on
//!    the band-limited (windowed-sinc interpolated) video at the 50 % level
//!    between tip and blanking; the measurement variance comes from the
//!    noise and the edge slope, so at high C/N the flywheel follows each
//!    edge and at low C/N it averages many lines. Missing or rejected
//!    pulses are coasted (FLYWHEEL). Consistent off-grid pulses for a few
//!    lines force a relock (RELOCK); after `coast_lines` without pulses the
//!    acquisition search runs again while the flywheel keeps the picture
//!    running.
//! 4. Vertical: the pulse kinds at 0H and at mid-line of each line form a
//!    half-line pattern; the broad-pulse block with its equalising pulses is
//!    matched against the standard's template. The block starting at 0H
//!    means field 1 (NTSC frame line 4, PAL line 1), at mid-line field 2
//!    (NTSC line 266, PAL line 313).
//! 5. Levels: blanking (after the burst, or the flat part of equalising
//!    lines) and sync tip are measured per line and tracked by scalar
//!    Kalman filters (random walk), so the clamp follows quickly at high
//!    C/N and averages at low C/N. IRE = (f - blank) * (-sync_ire) /
//!    (blank - tip): any VTX deviation normalises to standard levels.
//! 6. Each line [0H(n), 0H(n+1)) is resampled onto the grid with a
//!    polyphase windowed-sinc kernel; damage is resampled by maximum.

use crate::cn::EnvAcc;
use crate::config::SyncConfig;
use crate::filters::InterpTable;
use crate::subcarrier;
use openvrx_core::{
    damage, dtype, FieldParity, LineFlags, LineQuality, LineRecord, RxId, StandardParams, VideoStandard, WeakColour,
};
use std::collections::VecDeque;

/// Pulse classes.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PulseKind {
    None,
    Eq,
    H,
    Broad,
    Other,
}

#[derive(Copy, Clone, Debug)]
struct Pulse {
    start: f64,
    end: f64,
    kind: PulseKind,
}

/// Lock state for statistics.
#[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LockState {
    /// Never locked, or searching with no flywheel.
    Searching,
    /// Flywheel locked to sync pulses.
    Locked,
    /// Flywheel running without pulses (lost or coasting).
    Coasting,
}

#[derive(Copy, Clone, Debug)]
struct Scalar {
    x: f64,
    p: f64,
}

impl Scalar {
    fn update(&mut self, z: f64, r: f64, q: f64, gate: f64) -> bool {
        let pp = self.p + q;
        let s = pp + r;
        let nu = z - self.x;
        if nu.abs() > gate.max(5.0 * s.sqrt()) {
            self.p = pp;
            return false;
        }
        let k = pp / s;
        self.x += k * nu;
        self.p = (1.0 - k) * pp;
        true
    }
}

#[derive(Clone, Debug)]
struct Levels {
    tip: Scalar,
    blank: Scalar,
    /// Noise RMS (Hz) of the video on flat regions, smoothed.
    noise: f64,
    valid: bool,
}

/// Per-line context supplied by the receiver chain.
#[derive(Copy, Clone, Debug)]
pub struct LineCtx {
    pub rx: RxId,
    pub host_ns: u64,
}

/// Measurements exposed for AFC and statistics.
#[derive(Copy, Clone, Debug, Default)]
pub struct SyncReport {
    pub locked: bool,
    pub tip_hz: f64,
    pub blank_hz: f64,
    pub noise_hz: f64,
    pub line_period: f64,
    pub field_lines: u32,
    pub fields: u64,
    pub relocks: u64,
    pub coasted_lines: u64,
    pub lines_out: u64,
    /// Times the levels had collapsed and a search re-measured them.
    pub level_resets: u64,
    /// Times the vertical integrator re-phased the frame line counter (no
    /// vertical sync matched, the field's blanking sat inside the picture).
    pub vphase_fixes: u64,
}

/// Where in the line the sync pulses moved to, if they did. `hist` holds, per
/// line, an off-grid pulse (None: none, or the line's own pulse was where
/// it belongs) and whether the line was strong. Strong lines need the last
/// `few` pulses within `spread` of each other. On weak lines noise does that
/// by chance and a real move misses pulses too, so there it takes `votes`
/// pulses near the newest among all lines of `hist`.
fn moved_to(hist: &VecDeque<(Option<f64>, bool)>, (few, votes): (usize, usize), spread: f64) -> Option<f64> {
    let newest = hist.back()?.0?;
    let near = |h: &&(Option<f64>, bool)| h.0.is_some_and(|x| (x - newest).abs() < 0.5 * spread);
    if hist.iter().rev().take(few).any(|h| !h.1) {
        return (hist.iter().filter(near).count() >= votes).then_some(newest);
    }
    if hist.len() < few {
        return None;
    }
    let (lo, hi) = hist
        .iter()
        .rev()
        .take(few)
        .filter_map(|h| h.0)
        .fold((newest, newest), |(lo, hi), x| (lo.min(x), hi.max(x)));
    (hi - lo < spread).then_some(newest)
}

/// Whether the off-grid pulses of `hist` (as in `moved_to`) walk by `walk`
/// per line of length `p`: those of a camera whose lines are that much
/// longer. They never stay in one place long enough to have moved there, and
/// now and then one passes through the gate and looks like a found line.
fn walks(hist: &VecDeque<(Option<f64>, bool)>, votes: usize, walk: f64, p: f64, spread: f64) -> bool {
    let Some(newest) = hist.back().and_then(|h| h.0) else { return false };
    let fits = |&(k, h): &(usize, &(Option<f64>, bool))| {
        h.0.is_some_and(|x| {
            let d = (x - (newest - walk * k as f64)) / p;
            (d - d.round()).abs() * p < 0.5 * spread
        })
    };
    hist.iter().rev().enumerate().filter(fits).count() >= votes
}

#[derive(Copy, Clone, Debug)]
struct Slots {
    line: u64,
    s0: PulseKind,
    s1: PulseKind,
}

/// A level reading this much (dB) above `SyncConfig::reading_cn_db` is as good
/// as the tracked noise level says, even where the line around it is lost.
const READING_GOOD_DB: f32 = 5.0;

/// Weight of a new line in the smoothed C/N.
const CN_AVG_ALPHA: f32 = 0.25;
/// The same for the slow average.
const CN_SLOW_ALPHA: f32 = 0.01;

/// The source's line period, averaged over thousands of good lines.
#[derive(Copy, Clone, Debug, Default)]
struct LongPeriod {
    mean: f64,
    /// Mean square of the distance from it.
    var: f64,
    n: f64,
}

impl LongPeriod {
    /// About a quarter of a second.
    const LINES: f64 = 4000.0;
    /// Lines before it is used.
    const LEAST: f64 = 400.0;
    /// Largest RMS wander, as a share of the period, of a source that runs on a
    /// crystal. Those measured stay under 3e-6.
    const WANDER: f64 = 1e-5;

    fn add(&mut self, p: f64) {
        self.n = (self.n + 1.0).min(Self::LINES);
        let d = p - self.mean;
        self.mean += d / self.n;
        if self.n > 1.0 {
            self.var += (d * d - self.var) / self.n;
        }
    }

    /// The average, if the source keeps to it.
    fn steady(&self) -> Option<f64> {
        (self.n >= Self::LEAST && self.var < (Self::WANDER * self.mean).powi(2)).then_some(self.mean)
    }
}

/// How a tracked level (black, sync tip) moves from line to line within a
/// field. The coupling of an FPV camera or transmitter lets it swing by ten
/// IRE and more, nearly the same way in every field, as long as the scene is.
#[derive(Clone, Debug, Default)]
struct Sway {
    d: Vec<f64>,
    sum: f64,
    /// How far the level stays behind its readings on each line of a strong
    /// signal. Weak lines must stay behind as far: closer to the readings, a
    /// picture got brighter or darker each time the signal turned weak.
    behind: Vec<f64>,
}

impl Sway {
    /// Weight of the newest field.
    const ALPHA: f64 = 0.3;
    /// Smoothed C/N of the lines it is learned from.
    const LEAST_CN_DB: f32 = 0.0;
    /// Lines after a fade in which the level still catches up.
    const SETTLE: u32 = 20;

    fn learn(&mut self, line: usize, d: f64) {
        if self.d.len() <= line {
            self.d.resize(line + 1, 0.0);
        }
        let c = Self::ALPHA * (d - self.d[line]);
        self.d[line] += c;
        self.sum += c;
    }

    fn learn_behind(&mut self, line: usize, left: f64) {
        if self.behind.len() <= line {
            self.behind.resize(line + 1, 0.0);
        }
        self.behind[line] += Self::ALPHA * (left - self.behind[line]);
    }

    fn behind(&self, line: usize) -> f64 {
        self.behind.get(line).copied().unwrap_or(0.0)
    }

    /// The move on `line`, without the drift from field to field.
    fn step(&self, line: usize) -> f64 {
        self.d.get(line).map_or(0.0, |d| d - self.sum / self.d.len() as f64)
    }
}

/// The time-base corrector.
pub struct Tbc {
    cfg: SyncConfig,
    fs: f64,
    std_override: Option<VideoStandard>,
    invert: bool,
    interp: InterpTable,
    chroma: Option<(InterpTable, Vec<f32>)>,
    chroma_gate: openvrx_core::records::ChromaGate,
    chroma_key: Option<(u64, FieldParity, VideoStandard)>,
    /// Colour from the I/Q, in input samples / [`subcarrier::DECIM`].
    colour: subcarrier::Baseband,
    hz_lpf_frac: f64,
    // History.
    base: u64,
    v: Vec<f32>,
    s: Vec<f32>,
    dmg: Vec<u8>,
    env: Vec<f32>,
    clip: Vec<u8>,
    box_half: usize,
    // Detector.
    scan: u64,
    low: bool,
    cross_down: f64,
    cross_up: f64,
    pulse_start: f64,
    pending: Option<Pulse>,
    pulses: VecDeque<Pulse>,
    thr: f32,
    hyst: f32,
    acq_next: u64,
    // Levels.
    lv: Levels,
    // Flywheel.
    std: Option<VideoStandard>,
    ever_locked: bool,
    searching: bool,
    /// Sync depth (blank - tip, Hz) measured at the last lock. The FM
    /// deviation fixes it, so a tracked depth far from it means the level
    /// trackers were pulled off by bad readings.
    ref_depth: f64,
    /// Levels collapsed: keep searching until a full lock re-measures them.
    relevel: bool,
    /// Lines in a row with a strong carrier but no pulse at all.
    blind: u32,
    t: f64,
    p: f64,
    cov: [f64; 3],
    misses: u32,
    /// Those of them that were strong enough to show a pulse.
    missed_strong: u32,
    slot0: PulseKind,
    /// Off-grid pulse of the last lines and whether the line was strong.
    relock_hist: VecDeque<(Option<f64>, bool)>,
    expect_jump: bool,
    relock_flag: bool,
    /// Start of the next line after a relock found by acquisition.
    t_jump: Option<f64>,
    line_n: u64,
    // Field.
    frame_line: u16,
    field_known: bool,
    lines_since_lock: u64,
    field_seq: u64,
    slots: VecDeque<Slots>,
    last_vsync: Option<u64>,
    vsync_bad: u32,
    vsync_checked_upto: u64,
    // Events (aligned input indices).
    pub clicks: VecDeque<u64>,
    pub steps: VecDeque<u64>,
    pub lost: VecDeque<(u64, u64)>,
    // Stats.
    pub report: SyncReport,
    scratch: Vec<f32>,
    /// State of the optional 4.43 MHz notch (`hp_notch_443`); carries across lines.
    notch443: Notch443,
    /// Standard deviation of the last timing innovation (input samples).
    innov_sd: f64,
    /// Envelope C/N (dB) smoothed over a few lines.
    cn_avg: f32,
    /// The lower of that and the line's own.
    cn_low: f32,
    /// Smoothed C/N of the lines the tracked noise level comes from.
    noise_cn: f32,
    /// C/N smoothed over about a hundred lines: what the signal is like
    /// outside a short fade.
    cn_slow: f32,
    long_p: LongPeriod,
    sway_blank: Sway,
    sway_tip: Sway,
    /// Lines in a row good enough to learn them from.
    good_run: u32,
    /// Whether the line now due could show its pulse at 0H (`slot0`).
    slot0_timed: bool,
    /// Consecutive flywheeled lines up to and including the current one
    /// (0 after a measured line), for the TORN type bit.
    fly_run: u32,
    /// Vertical integrator: per frame line, the running share of the line's
    /// samples below the slicer (about 0.85 on a broad-pulse line, 0.07 on
    /// others), and the frames averaged since it was last reset.
    vprof: Vec<f32>,
    vprof_frames: u32,
    /// Offset (input samples) of the next line's own measured edge from its
    /// flywheel start, 0 when that line is cut on the flywheel.
    cut_off: f64,
    has_mag: bool,
    /// Squared quantiser step of the lanes in envelope units (C/N cap and floor test,
    /// `cn::quant_cap`), 0 when unknown.
    step2: f64,
    /// Context of the latest `run` (for lines coasted through a gap).
    last_ctx: Option<LineCtx>,
    /// Lines coasted through a gap, emitted with the next `run`.
    pending_out: Vec<LineRecord>,
}

const MAX_PULSES: usize = 256;

dispatch! {
    /// Box filter of `2h + 1` samples: `out[k]` is the mean of
    /// `v[from + k - h ..= from + k + h]`. Summed directly, 32 outputs at a
    /// time in registers: no running-sum dependency chain and no rounding
    /// drift, a few vector adds per output.
    fn box_filter(v: &[f32], h: usize, from: usize, out: &mut [f32]) {
        const W: usize = 8;
        const R: usize = 4;
        let n = out.len();
        let len = 2 * h + 1;
        let w = 1.0 / len as f32;
        let x = &v[from - h..from + n + h];
        let full = n / (W * R) * (W * R);
        let mut k = 0;
        while k < full {
            let mut acc = [[0.0f32; W]; R];
            for d in 0..len {
                let s: &[f32; W * R] = x[k + d..k + d + W * R].try_into().expect("block");
                for (r, a) in acc.iter_mut().enumerate() {
                    for q in 0..W {
                        a[q] += s[r * W + q];
                    }
                }
            }
            let o: &mut [f32; W * R] = (&mut out[k..k + W * R]).try_into().expect("block");
            for (r, a) in acc.iter().enumerate() {
                for q in 0..W {
                    o[r * W + q] = a[q] * w;
                }
            }
            k += W * R;
        }
        for k in full..n {
            out[k] = x[k..k + len].iter().sum::<f32>() * w;
        }
    }
}

dispatch! {
    /// First index with `s[k] < t` (`below`) or `s[k] > t`, scanning in
    /// vectorisable chunks.
    fn first_cross(s: &[f32], t: f32, below: bool) -> Option<usize> {
        const C: usize = 32;
        let mut base = 0;
        for c in s.chunks(C) {
            let hit = if below {
                c.iter().fold(false, |a, &v| a | (v < t))
            } else {
                c.iter().fold(false, |a, &v| a | (v > t))
            };
            if hit {
                let o = if below { c.iter().position(|&v| v < t) } else { c.iter().position(|&v| v > t) };
                return o.map(|o| base + o);
            }
            base += c.len();
        }
        None
    }
}

dispatch! {
    /// How many samples are below `t`.
    fn count_below(x: &[f32], t: f32) -> u32 {
        x.iter().map(|&v| (v < t) as u32).sum()
    }
}

/// Damage at grid positions `t0 + k * step` (local indices): the worse of
/// the two neighbouring input samples, LOST outside the history. Positions
/// step in 32.32 fixed point (no float to integer conversion per sample).
fn resample_damage(src: &[u8], t0: f64, step: f64, out: &mut [u8]) {
    const FX: f64 = 4_294_967_296.0;
    let mut pos = (t0 * FX).round() as i64;
    let st = (step * FX).round() as i64;
    let last = src.len() as i64 - 1;
    for d in out.iter_mut() {
        let i = pos >> 32;
        pos += st;
        *d = if i < 0 || i >= last {
            damage::LOST
        } else {
            let iu = i as usize;
            src[iu].max(src[iu + 1])
        };
    }
}

/// Burst-window variance below this multiple of the blanking noise variance
/// counts as colour lost (a locked burst sits far above the noise).
const BURST_LOST_RATIO: f64 = 3.0;

/// TORN type bit: a measured line whose timing innovation exceeds this many
/// samples per output pixel.
const TORN_JUMP: f64 = 3.0;
/// TORN type bit: lines of a flywheel run that count as torn.
const TORN_FLY_LINES: u32 = 12;

/// Vertical integrator (the noise-proof vertical sync of analogue sets: one
/// average over many lines instead of a pulse-width decision per half line).
/// Weight of a new frame in the per-line profile.
const VPROF_ALPHA: f32 = 0.25;
/// Frames averaged before the profile may re-phase the frame line counter.
const VPROF_MIN_FRAMES: u32 = 4;
/// Only re-phase after this many fields without a matched vertical sync.
const VPROF_STALE_FIELDS: u64 = 2;
/// Required lead of the best phase over the current one, summed over the six
/// broad-pulse lines (a broad line reads about 0.8 above a picture line, so a
/// real roll leads by about 4.5).
const VPROF_MARGIN: f32 = 1.5;

/// Cycles/px of the 4.43 MHz PAL subcarrier at the decode rate, and the pole
/// radius of the notch below (0.9: a ~0.1 rad wide notch, a ~10-sample ring).
const NOTCH443_CYCLES: f32 = 0.3091;
const NOTCH443_POLE: f32 = 0.9;

/// Second-order notch at the PAL subcarrier, for the damage grade only: the
/// delay-4 comb nulls 0.25 cycles/sample exactly; a source whose video carries
/// the PAL chroma adds 0.3091 beside it, which the comb passes. The numerator
/// zeros sit on the unit circle at +-w0, so a tone at w0 is nulled exactly in
/// steady state (any phase, any amplitude); the pole radius sets the width.
/// The state carries across lines (the subcarrier is continuous in the source),
/// so only the cold start rings.
struct Notch443 {
    /// -2 cos(w0): the x[k - 1] tap.
    b1: f32,
    /// -2 r cos(w0): the y[k - 1] feedback.
    a1: f32,
    /// r^2: the y[k - 2] feedback.
    a2: f32,
    x1: f32,
    x2: f32,
    y1: f32,
    y2: f32,
}

impl Notch443 {
    fn new() -> Self {
        let w = 2.0 * std::f32::consts::PI * NOTCH443_CYCLES;
        let c = w.cos();
        Notch443 {
            b1: -2.0 * c,
            a1: -2.0 * NOTCH443_POLE * c,
            a2: NOTCH443_POLE * NOTCH443_POLE,
            x1: 0.0,
            x2: 0.0,
            y1: 0.0,
            y2: 0.0,
        }
    }

    /// `y[k] = x[k] + b1 x[k-1] + x[k-2] - a1 y[k-1] - a2 y[k-2]`; the state
    /// carries across calls, so the ring is a cold-start effect only.
    fn apply(&mut self, x: &[f32], out: &mut [f32]) {
        for (o, &s) in out.iter_mut().zip(x) {
            let y = s + self.b1 * self.x1 + self.x2 - self.a1 * self.y1 - self.a2 * self.y2;
            self.x2 = self.x1;
            self.x1 = s;
            self.y2 = self.y1;
            self.y1 = y;
            *o = y;
        }
    }
}

/// Grades each sample whose luma deviates from the mean of its 4-sample
/// horizontal box (the window slides at the line ends so it always holds four
/// samples), after a delay-4 comb removes the colour subcarrier: at 4x fsc
/// sampling the subcarrier is exactly 0.25 cycles/sample, so `d[k] - d[k - 4]`
/// nulls it (and DC and Nyquist) exactly, at any phase, while an isolated
/// impulse passes at full amplitude (marked at k and at its mirror k + 4) and a
/// hard edge passes with its peak raised 1.25x over the 5-tap box. More than
/// `thr` (sample units) grades to at least `damage::NOISY`, more than
/// `click_thr` (when > 0) to at least `damage::CLICK` (grade = max of the old
/// and the new). The box mean is the line's local average: an impulse, a dot or
/// a torn-row edge stands out from it, flat picture, smooth fades and saturated
/// colour do not. With `notch` (the optional 4.43 MHz notch, `hp_notch_443`),
/// the samples are filtered before the box residual, so the PAL subcarrier is
/// nulled beside the 3.58 MHz one the comb removes.
fn grade_hp(
    dmg: &mut [u8],
    samples: &[f32],
    thr: f32,
    click_thr: f32,
    notch: Option<&mut Notch443>,
) {
    let n = samples.len();
    // The notch runs first (the state carries across lines); the box residual
    // and the comb then see the notched line. Off: the input is untouched and
    // the grade is unchanged.
    let mut notched: Vec<f32>;
    let src: &[f32] = if let Some(nz) = notch {
        notched = vec![0.0f32; n];
        nz.apply(samples, &mut notched);
        &notched
    } else {
        samples
    };
    let mut d = vec![0.0f32; n];
    box_residual(src, 4, 2, &mut d);
    // The comb reference d[k - 4] has no sample before the line starts:
    // mirror it from the other end of the line, or drop it on lines too
    // short to hold the delay.
    let head = n.min(4);
    let mut start = [0.0f32; 4];
    for (k, r) in start[..head].iter_mut().enumerate() {
        *r = d[k] - d.get(k + 4).copied().unwrap_or(0.0);
    }
    raise(&mut dmg[..head], &start[..head], &[], thr, click_thr);
    raise(&mut dmg[head..], &d[head..], &d[..n - head], thr, click_thr);
}

dispatch! {
    /// `out[k]` = `x[k]` minus the mean of the `len` samples (3 or 4) from
    /// `x[k - back]` on. The window slides at the line ends instead of
    /// clamping, so it always holds `len` samples: a period-4 subcarrier then
    /// has the same box mean (the DC) at every sample and the comb of
    /// `grade_hp` nulls it line-wide.
    fn box_residual(x: &[f32], len: usize, back: usize, out: &mut [f32]) {
        let n = x.len();
        let at = |k: usize| {
            let a = k.saturating_sub(back).min(n.saturating_sub(len));
            let b = (a + len).min(n);
            x[k] - x[a..b].iter().sum::<f32>() / (b - a) as f32
        };
        // Whole windows, then the ends.
        let m = (n + 1).saturating_sub(len);
        if m > 0 {
            let (a, b, c, d) = (&x[..m], &x[1..1 + m], &x[2..2 + m], &x[len - 1..len - 1 + m]);
            let (mid, o) = (&x[back..back + m], &mut out[back..back + m]);
            if len == 4 {
                for k in 0..m {
                    o[k] = mid[k] - (a[k] + b[k] + c[k] + d[k]) / 4.0;
                }
            } else {
                for k in 0..m {
                    o[k] = mid[k] - (a[k] + b[k] + c[k]) / 3.0;
                }
            }
        }
        for k in (0..back.min(n)).chain((back + m).min(n)..n) {
            out[k] = at(k);
        }
    }
}

dispatch! {
    /// Raises the damage where |x - y| (or |x|, `y` empty) is over `thr` to
    /// at least `NOISY`, over `click_thr` (when > 0) to at least `CLICK`.
    fn raise(dmg: &mut [u8], x: &[f32], y: &[f32], thr: f32, click_thr: f32) {
        let t2 = thr * thr;
        let c2 = if click_thr > 0.0 { click_thr * click_thr } else { f32::INFINITY };
        let grade = |d: &mut u8, r: f32| {
            let r2 = r * r;
            let noisy = if r2 > t2 { damage::NOISY } else { 0 };
            *d = (*d).max(if r2 > c2 { damage::CLICK } else { noisy });
        };
        if y.is_empty() {
            for (d, &x) in dmg.iter_mut().zip(x) {
                grade(d, x);
            }
        } else {
            for ((d, &x), &y) in dmg.iter_mut().zip(x).zip(y) {
                grade(d, x - y);
            }
        }
    }
}

/// FM-noise grade, per pixel: the residual of each sample against the mean of
/// a short 3-sample centred window (the window slides at the line ends so it
/// always holds three samples) is the local FM noise the discriminator leaves
/// on a flat picture. More than `thr` (sample units) grades to at least
/// `damage::NOISY`, more than `click_thr` (when > 0) to at least
/// `damage::CLICK` (grade = max of the old and the new). Unlike the high-pass
/// grade it keeps no comb, so a saturated subcarrier passes: the threshold is
/// what separates noise from picture.
fn grade_fm(dmg: &mut [u8], samples: &[f32], thr: f32, click_thr: f32) {
    let mut r = vec![0.0f32; samples.len()];
    box_residual(samples, 3, 1, &mut r);
    raise(dmg, &r, &[], thr, click_thr);
}

impl Tbc {
    pub fn new(
        cfg: &SyncConfig,
        fs: f64,
        std_override: Option<VideoStandard>,
        invert: bool,
        taps: usize,
        phases: usize,
        lpf_cutoff_hz: f64,
    ) -> Tbc {
        let box_len = ((1.0e-6 * fs).round() as usize).max(3) | 1;
        Tbc {
            cfg: cfg.clone(),
            fs,
            std_override,
            invert,
            interp: InterpTable::new(taps.max(8), phases.max(64), 0.47, 7.0),
            chroma: None,
            chroma_gate: Default::default(),
            chroma_key: None,
            colour: Default::default(),
            hz_lpf_frac: (2.0 * lpf_cutoff_hz / fs).clamp(0.05, 1.0),
            base: 0,
            v: Vec::new(),
            s: Vec::new(),
            dmg: Vec::new(),
            env: Vec::new(),
            clip: Vec::new(),
            box_half: box_len / 2,
            scan: 1,
            low: false,
            cross_down: 0.0,
            cross_up: 0.0,
            pulse_start: 0.0,
            pending: None,
            pulses: VecDeque::new(),
            thr: f32::NEG_INFINITY,
            hyst: 0.0,
            acq_next: 0,
            lv: Levels {
                tip: Scalar { x: 0.0, p: 1e18 },
                blank: Scalar { x: 0.0, p: 1e18 },
                noise: 0.0,
                valid: false,
            },
            std: std_override,
            ever_locked: false,
            searching: true,
            ref_depth: 0.0,
            relevel: false,
            blind: 0,
            t: 0.0,
            p: 0.0,
            cov: [0.0; 3],
            misses: 0,
            missed_strong: 0,
            slot0: PulseKind::H,
            relock_hist: VecDeque::new(),
            expect_jump: false,
            relock_flag: false,
            t_jump: None,
            line_n: 0,
            frame_line: 1,
            field_known: false,
            lines_since_lock: 0,
            field_seq: 0,
            slots: VecDeque::new(),
            last_vsync: None,
            vsync_bad: 0,
            vsync_checked_upto: 0,
            clicks: VecDeque::new(),
            steps: VecDeque::new(),
            lost: VecDeque::new(),
            report: SyncReport::default(),
            scratch: Vec::new(),
            notch443: Notch443::new(),
            innov_sd: 1.0,
            cn_avg: 0.0,
            cn_low: 0.0,
            noise_cn: 0.0,
            cn_slow: 0.0,
            long_p: LongPeriod::default(),
            sway_blank: Sway::default(),
            sway_tip: Sway::default(),
            good_run: 0,
            slot0_timed: true,
            fly_run: 0,
            vprof: Vec::new(),
            vprof_frames: 0,
            cut_off: 0.0,
            has_mag: true,
            step2: 0.0,
            last_ctx: None,
            pending_out: Vec::new(),
        }
    }

    /// Angle-only lanes carry no envelope: C/N is unknown and the
    /// no-carrier test is skipped.
    pub fn set_has_magnitude(&mut self, has_mag: bool) {
        self.has_mag = has_mag;
    }

    /// Quantiser step of the carried I/Q bits, in the envelope's units (10-bit ADC units for
    /// the lanes). Readings are then capped by what the quantiser can deliver, and a segment or
    /// line whose power sits at the quantiser floor counts as carrier lost
    /// (`cn::quant_cap`, `cn::at_floor`). 0 (the default) disables both.
    pub fn set_quant_step(&mut self, step: f32) {
        self.step2 = if step > 0.0 { step as f64 * step as f64 } else { 0.0 };
    }

    pub fn standard(&self) -> Option<VideoStandard> {
        self.std
    }

    pub fn lock_state(&self) -> LockState {
        if !self.ever_locked {
            LockState::Searching
        } else if self.searching || self.misses > 8 {
            LockState::Coasting
        } else {
            LockState::Locked
        }
    }

    /// Whether the tracked levels still stand for the signal: also while a
    /// fade hides the pulses, but not when a strong signal has none.
    pub fn levels_hold(&self) -> bool {
        self.ever_locked && !self.searching && self.missed_strong <= 8
    }

    /// Sign applied to stored video (polarity).
    fn sign(&self) -> f32 {
        if self.invert {
            -1.0
        } else {
            1.0
        }
    }

    /// Tracked levels in absolute Hz (None before the first lock).
    pub fn levels_hz(&self) -> Option<(f64, f64)> {
        if !self.lv.valid {
            return None;
        }
        let sg = self.sign() as f64;
        Some((self.lv.tip.x * sg, self.lv.blank.x * sg))
    }

    /// Shifts the tracked levels after the carrier moved by `hz` (retune).
    pub fn shift_levels(&mut self, hz: f64) {
        let d = hz * self.sign() as f64;
        self.lv.tip.x += d;
        self.lv.blank.x += d;
    }

    /// The next pulses may be off-grid (sampling clock slip): relock on the
    /// first consistent pulse.
    pub fn expect_jump(&mut self) {
        self.expect_jump = true;
    }

    /// End of the history (absolute index of the next sample expected).
    pub fn end(&self) -> u64 {
        self.base + self.v.len() as u64
    }

    /// Appends samples starting at absolute index `start`. Samples before
    /// the current end are dropped (overlap after a pipeline restart).
    pub fn append(&mut self, start: u64, video: &[f32], dmg: &[u8], env: &[f32], clip: &[u8]) {
        self.append_pair(start, video, dmg, env, clip, None);
    }

    /// Colour values of the next stretch of input (a gap starts over).
    pub(crate) fn append_colour(&mut self, b: &subcarrier::Baseband) {
        const D: u64 = subcarrier::DECIM as u64;
        if b.uv.is_empty() {
            return;
        }
        let c = &mut self.colour;
        if c.first + c.uv.len() as u64 * D != b.first {
            c.uv.clear();
        }
        // About four lines are in flight; keep 16.
        if c.uv.len() > 4096 {
            let cut = c.uv.len() - 2560;
            c.uv.drain(..cut);
            c.first += cut as u64 * D;
        }
        if c.uv.is_empty() {
            c.first = b.first;
        }
        c.uv.extend_from_slice(&b.uv);
    }

    /// The colour of the line from `t0`, `step` input samples per grid sample.
    fn weak_colour(&self, par: &StandardParams, t0: f64, step: f64, picture: bool) -> Option<WeakColour> {
        if self.colour.uv.is_empty() || par.standard != VideoStandard::Ntsc {
            return None;
        }
        let uv = &self.colour.uv;
        let scale = 1.0 / subcarrier::DECIM as f64;
        let at0 = (t0 - self.colour.first as f64) * scale;
        let per = step * scale;
        let last = (WeakColour::FIRST + WeakColour::STEP * WeakColour::POINTS) as f64;
        if at0 + 80.0 * per < 0.0 || (at0 + last * per) as usize + 1 >= uv.len() {
            return None;
        }
        let get = |grid: f64| {
            let p = at0 + grid * per;
            let i = p as usize;
            let f = (p - i as f64) as f32;
            let (a, b) = (uv[i], uv[i + 1]);
            [a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])]
        };
        let mut burst = [0.0f32; 2];
        for k in 0..7 {
            let v = get(WeakColour::BURST - 9.0 + 3.0 * k as f64);
            burst[0] += v[0] / 7.0;
            burst[1] += v[1] / 7.0;
        }
        let points = if picture { WeakColour::POINTS } else { 0 };
        let row = (0..points).map(|k| get((WeakColour::FIRST + WeakColour::STEP * k) as f64)).collect();
        Some(WeakColour { t: t0 / self.fs, dt: step / self.fs, burst, uv: row })
    }

    pub(crate) fn enable_chroma(&mut self, phases: usize) {
        // Fuse anti-alias filtering and interpolation at the output grid rate.
        self.chroma = Some((InterpTable::new(32, phases.max(64), 5.25e6 / self.fs, 5.0), Vec::new()));
    }

    pub(crate) fn append_pair(&mut self, start: u64, video: &[f32], dmg: &[u8], env: &[f32], clip: &[u8], side: Option<&[f32]>) {
        let end = self.end();
        if self.v.is_empty() && start > end {
            self.base = start;
            self.scan = start + 1;
            self.acq_next = start;
        }
        let end = self.end();
        let skip = end.saturating_sub(start) as usize;
        if skip >= video.len() {
            return;
        }
        if start + (skip as u64) > end {
            // Hole: fill with lost samples.
            let hole = (start + skip as u64 - end) as usize;
            self.fill_lost(hole);
        }
        let sg = self.sign();
        if let Some((_, data)) = &mut self.chroma {
            data.extend(side.unwrap_or(video)[skip..].iter().map(|&x| x * sg));
        }
        self.v.extend(video[skip..].iter().map(|&x| x * sg));
        self.dmg.extend_from_slice(&dmg[skip..]);
        self.env.extend_from_slice(&env[skip..]);
        self.clip.extend_from_slice(&clip[skip..]);
    }

    fn fill_lost(&mut self, n: usize) {
        let fill = if self.lv.valid {
            self.lv.blank.x as f32
        } else {
            self.v.last().copied().unwrap_or(0.0)
        };
        let at = self.end();
        if let Some((_, data)) = &mut self.chroma {
            data.extend(std::iter::repeat_n(fill, n));
        }
        self.v.extend(std::iter::repeat_n(fill, n));
        self.dmg.extend(std::iter::repeat_n(damage::LOST, n));
        self.env.extend(std::iter::repeat_n(0.0, n));
        self.clip.extend(std::iter::repeat_n(0, n));
        match self.lost.back_mut() {
            Some(last) if last.1 == at => last.1 += n as u64,
            _ => self.lost.push_back((at, at + n as u64)),
        }
    }

    /// USB loss of `lost` samples at the current end. Short gaps are
    /// filled and coasted through; long ones restart acquisition.
    pub fn gap(&mut self, lost: u64) {
        let field = self.fs / 50.0;
        if lost as f64 > 2.0 * field || !self.ever_locked {
            let at = self.end() + lost;
            self.lost.push_back((self.end(), at));
            if let Some((_, data)) = &mut self.chroma {
                data.clear();
            }
            self.v.clear();
            self.s.clear();
            self.dmg.clear();
            self.env.clear();
            self.clip.clear();
            self.base = at;
            self.scan = at + 1;
            self.acq_next = at;
            self.low = false;
            self.pending = None;
            self.pulses.clear();
            self.cut_off = 0.0;
            self.ever_locked = false;
            self.searching = true;
            self.field_known = false;
            self.slots.clear();
            self.last_vsync = None;
            self.std = self.std_override;
        } else if let Some(ctx) = self.last_ctx {
            // Fill and coast through the gap in pieces, so the fill (often
            // many times the real data when USB blocks are dropped) stays
            // in cache; the lines go out with the next `run`.
            const PIECE: u64 = 16384;
            let mut out = std::mem::take(&mut self.pending_out);
            let mut left = lost;
            while left > 0 {
                let m = left.min(PIECE);
                self.fill_lost(m as usize);
                left -= m;
                if left > 0 {
                    self.run(ctx, &mut out);
                }
            }
            self.pending_out = out;
        } else {
            self.fill_lost(lost as usize);
        }
    }

    fn us(&self, us: f64) -> f64 {
        us * 1e-6 * self.fs
    }

    /// Updates the box-filtered sync signal.
    fn update_box(&mut self) {
        let h = self.box_half;
        let n = self.v.len();
        if n < 2 * h + 1 {
            return;
        }
        // s[j] valid for j in [h, n - h); positions before h copy the first.
        let from = self.s.len();
        let to = n - h;
        if from >= to {
            return;
        }
        if from < h {
            let v0 = self.v[0];
            self.s.resize(h, v0);
        }
        let from = self.s.len();
        self.s.resize(to, 0.0);
        // Inside a filled USB gap the signal is constant: copy it instead
        // of filtering (gaps can be far longer than the real data).
        let base = self.base;
        let hh = h as u64;
        let mut j = from;
        while j < to {
            let abs = base + j as u64;
            let inside = self.lost.iter().find(|&&(ls, le)| ls + hh <= abs && abs + hh < le);
            if let Some(&(_, le)) = inside {
                let end = ((le - hh - base) as usize).min(to);
                self.s[j..end].copy_from_slice(&self.v[j..end]);
                j = end;
            } else {
                let next = self
                    .lost
                    .iter()
                    .filter(|&&(ls, le)| ls + hh > abs && ls + 2 * hh < le)
                    .map(|&(ls, _)| ls + hh)
                    .min();
                let end = next.map_or(to, |a| ((a - base) as usize).min(to));
                box_filter(&self.v, h, j, &mut self.s[j..end]);
                j = end;
            }
        }
    }

    fn classify(&self, width: f64) -> PulseKind {
        let w = width / self.fs * 1e6;
        if (1.2..3.4).contains(&w) {
            PulseKind::Eq
        } else if (3.4..7.5).contains(&w) {
            PulseKind::H
        } else if (18.0..31.0).contains(&w) {
            PulseKind::Broad
        } else {
            PulseKind::Other
        }
    }

    /// Runs the slicer over new box-filtered samples.
    fn detect(&mut self) {
        let s_end = self.base + self.s.len() as u64;
        if self.scan < self.base + 1 {
            self.scan = self.base + 1;
        }
        let merge_gap = self.us(0.35);
        let base = self.base as f64;
        while self.scan < s_end {
            // Threshold for this stretch: tracked levels when locked, else
            // the percentile estimate, refreshed every half window.
            let mut seg_end = s_end;
            if !self.searching && self.lv.valid {
                let mid = 0.5 * (self.lv.tip.x + self.lv.blank.x);
                self.thr = mid as f32;
                self.hyst = (0.12 * (self.lv.blank.x - self.lv.tip.x)) as f32;
            } else {
                if self.scan >= self.acq_next {
                    self.acquire_threshold();
                }
                seg_end = seg_end.min(self.acq_next.max(self.scan + 1));
            }
            let (thr, hy) = (self.thr, self.hyst);
            let lo = (self.scan - self.base) as usize;
            let hi = (seg_end - self.base) as usize;
            if !self.low {
                let target = thr - hy;
                let Some(o) = first_cross(&self.s[lo..hi], target, true) else {
                    self.scan = seg_end;
                    if let Some(p) = self.pending {
                        if seg_end as f64 - p.end > merge_gap {
                            self.push_pulse(p);
                            self.pending = None;
                        }
                    }
                    continue;
                };
                let j = lo + o;
                // Walk back to the crossing of the threshold itself.
                let mut i = j;
                while i > 1 && self.s[i - 1] < thr {
                    i -= 1;
                }
                let (a, b) = (self.s[i - 1], self.s[i]);
                let cross = if a >= thr && a > b {
                    (i - 1) as f64 + (a - thr) as f64 / (a - b) as f64
                } else {
                    i as f64
                } + base;
                self.cross_down = cross;
                match self.pending {
                    Some(p) if cross - p.end < merge_gap => {
                        self.pulse_start = p.start;
                        self.pending = None;
                    }
                    Some(p) => {
                        self.push_pulse(p);
                        self.pending = None;
                        self.pulse_start = cross;
                    }
                    None => self.pulse_start = cross,
                }
                self.low = true;
                self.scan = self.base + j as u64 + 1;
            } else {
                let target = thr + hy;
                let Some(o) = first_cross(&self.s[lo..hi], target, false) else {
                    self.scan = seg_end;
                    continue;
                };
                let j = lo + o;
                let mut i = j;
                while i > 1 && self.s[i - 1] >= thr {
                    i -= 1;
                }
                let (a, b) = (self.s[i - 1], self.s[i]);
                let cross = if a < thr && b > a {
                    (i - 1) as f64 + (thr - a) as f64 / (b - a) as f64
                } else {
                    i as f64
                } + base;
                self.cross_up = cross;
                self.low = false;
                self.pending = Some(Pulse {
                    start: self.pulse_start,
                    end: cross,
                    kind: self.classify(cross - self.pulse_start),
                });
                self.scan = self.base + j as u64 + 1;
            }
        }
    }

    fn push_pulse(&mut self, p: Pulse) {
        let p = Pulse {
            kind: self.classify(p.end - p.start),
            ..p
        };
        if p.kind == PulseKind::Other {
            return;
        }
        self.pulses.push_back(p);
        while self.pulses.len() > MAX_PULSES {
            self.pulses.pop_front();
        }
        if self.searching && p.kind == PulseKind::H {
            self.try_acquire();
        }
    }

    /// Percentile-based slicer level while searching.
    fn acquire_threshold(&mut self) {
        let win = self.us(4.0 * 64.0) as usize;
        let j = (self.scan - self.base) as usize;
        let lo = j.saturating_sub(win);
        self.acq_next = self.scan + (win as u64 / 2).max(1);
        if j - lo < win / 2 {
            return;
        }
        self.scratch.clear();
        self.scratch.extend_from_slice(&self.s[lo..j]);
        let n = self.scratch.len();
        let k2 = n / 50;
        let p02 = *self.scratch.select_nth_unstable_by(k2, |a, b| a.total_cmp(b)).1;
        let p50 = *self.scratch.select_nth_unstable_by(n / 2, |a, b| a.total_cmp(b)).1;
        let depth = p50 - p02;
        if depth > 2.0e5 {
            self.thr = p02 + 0.3 * depth;
            self.hyst = 0.05 * depth;
        } else {
            self.thr = f32::NEG_INFINITY;
        }
    }

    fn nominal_period(&self, std: VideoStandard) -> f64 {
        self.fs / std.params().line_hz
    }

    /// Looks for a train of horizontal pulses ending at the newest one.
    fn try_acquire(&mut self) {
        let hs: Vec<f64> = self
            .pulses
            .iter()
            .filter(|p| p.kind == PulseKind::H)
            .map(|p| p.start)
            .collect();
        if hs.len() < 7 {
            return;
        }
        let stds: Vec<VideoStandard> = match self.std_override {
            Some(s) => vec![s],
            None => VideoStandard::ALL.to_vec(),
        };
        let need_lines = if self.ever_locked { 6 } else { 8 };
        for std in stds {
            let pn = self.nominal_period(std);
            let mut cur = *hs.last().unwrap();
            let mut lines = 0u32;
            let mut count = 1u32;
            let mut idx = hs.len() - 1;
            while idx > 0 && lines < need_lines + 4 {
                let mut matched = false;
                for j in (0..idx).rev() {
                    let d = cur - hs[j];
                    if d > 2.2 * pn {
                        break;
                    }
                    for k in 1..=2u32 {
                        if (d - k as f64 * pn).abs() < 0.0025 * pn * k as f64 + 1.0 {
                            lines += k;
                            count += 1;
                            cur = hs[j];
                            idx = j;
                            matched = true;
                            break;
                        }
                    }
                    if matched {
                        break;
                    }
                }
                if !matched {
                    break;
                }
            }
            if lines >= need_lines && count >= 6 {
                let newest = *hs.last().unwrap();
                let period = (newest - cur) / lines as f64;
                if (period / pn - 1.0).abs() < 0.0025 {
                    self.lock(std, newest, period);
                    return;
                }
            }
        }
    }

    fn lock(&mut self, std: VideoStandard, newest: f64, period: f64) {
        let p = std.params();
        // Levels from the newest pulses.
        let starts: Vec<f64> = self
            .pulses
            .iter()
            .rev()
            .filter(|q| q.kind == PulseKind::H)
            .take(8)
            .map(|q| q.start)
            .collect();
        let (mut tip, mut blank, mut nt, mut nb) = (0.0, 0.0, 0usize, 0usize);
        let (bw0, bw1) = self.blank_window(p);
        for &st in &starts {
            if let Some(m) = self.mean_range(st + self.us(0.25 * p.hsync_us), st + self.us(0.75 * p.hsync_us)) {
                tip += m.0;
                nt += 1;
            }
            if let Some(m) = self.mean_range(st + bw0, st + bw1) {
                blank += m.0;
                nb += 1;
            }
        }
        if nt == 0 || nb == 0 {
            return;
        }
        let (tip, blank) = (tip / nt as f64, blank / nb as f64);
        if blank - tip < 2.0e5 {
            return;
        }
        let relock = self.ever_locked;
        self.lv.tip = Scalar { x: tip, p: 1e8 };
        self.lv.blank = Scalar { x: blank, p: 1e8 };
        self.lv.valid = true;
        self.ref_depth = blank - tip;
        self.relevel = false;
        if self.lv.noise == 0.0 {
            self.lv.noise = 0.02 * (blank - tip);
        }
        let t = self.fine_edge(newest).map(|x| x.0).unwrap_or(newest);
        // On a relock keep the flywheel's period: it was refined over many
        // fine edges, while the train's comes from coarse slicer crossings
        // over a few lines (a few tenths of a microsecond of edge spread
        // make it wrong enough that the prediction walks out of the gate
        // every few lines). A camera's line rate does not jump; the period
        // loop still follows a slow change.
        let period = if relock && self.std == Some(std) { self.p } else { period };
        if relock {
            // Jump the running flywheel to the new train: the next line
            // starts at the train's grid point after the current line start.
            let k = ((self.t + 0.5 * self.p - t) / period).ceil();
            self.t_jump = Some(t + k * period);
            self.relock_flag = true;
            self.report.relocks += 1;
        } else {
            self.t = t;
            self.long_p = LongPeriod::default();
            self.cut_off = 0.0;
            self.line_n = 0;
            self.vsync_checked_upto = 0;
            self.vsync_bad = 0;
            self.field_known = false;
            self.lines_since_lock = 0;
            self.slots.clear();
            self.last_vsync = None;
        }
        if self.std.is_some_and(|s| s != std) {
            // Another camera: what the last one taught is of no use.
            self.long_p = LongPeriod::default();
            self.sway_blank = Sway::default();
            self.sway_tip = Sway::default();
        }
        if self.std != Some(std) {
            self.field_known = false;
            self.slots.clear();
            self.last_vsync = None;
        }
        self.std = Some(std);
        self.p = period;
        self.cov = [0.05, 0.0, 1e-4];
        self.misses = 0;
        self.missed_strong = 0;
        self.slot0 = PulseKind::H;
        self.searching = false;
        self.ever_locked = true;
        self.relock_hist.clear();
    }

    /// Blanking window after 0H (input samples): the breezeway, the burst
    /// and 0.3 us after it. The burst's whole cycles average to the
    /// blanking level, and the window ends before the picture of cameras
    /// that start it earlier than the standard: a window running to the
    /// standard picture start measures a dark left edge as blanking and
    /// walks the level into the picture (whole fields go dark).
    fn blank_window(&self, p: &StandardParams) -> (f64, f64) {
        (self.us(p.hsync_us + 0.4), self.us(Self::burst_end_us(p) + 0.3))
    }

    fn burst_end_us(p: &StandardParams) -> f64 {
        p.burst_start_us + p.burst_cycles / p.fsc_hz * 1e6
    }

    /// Noise variance of the blanking from its flat parts only (the burst
    /// would count as noise), absolute line start `t0`. Both porches are
    /// taken wide (~30 samples together): a 2-3 sample variance is dominated
    /// by its own estimator noise, and the after window sat on the burst's
    /// edge, so how much of the carrier leaked into it depended on the line
    /// phase. That phase-dependent spread, not a missing burst, is what made
    /// the colour test fire on clean lines.
    fn blank_flat_var(&self, t0: f64, p: &StandardParams) -> Option<f64> {
        let before =
            self.mean_range(t0 + self.us(p.hsync_us + 0.05), t0 + self.us(p.burst_start_us - 0.05));
        let after = self.mean_range(
            t0 + self.us(Self::burst_end_us(p) + 0.086),
            t0 + self.us(p.active_start_us - 0.05),
        );
        match (before, after) {
            (Some(x), Some(y)) => Some((x.1 * x.2 as f64 + y.1 * y.2 as f64) / (x.2 + y.2) as f64),
            (Some(x), None) | (None, Some(x)) => Some(x.1),
            (None, None) => None,
        }
    }

    /// True when the envelope over absolute [a, b) shows a carrier well
    /// above the slicer's needs (`blind_cn_db`, not at the quantiser floor).
    fn line_strong(&self, a: f64, b: f64) -> bool {
        self.line_above(a, b, self.cfg.blind_cn_db)
    }

    fn line_above(&self, a: f64, b: f64, cn_db: f32) -> bool {
        self.line_cn(a, b).is_some_and(|c| c >= cn_db)
    }

    /// Envelope C/N (dB) over absolute [a, b); None at the quantiser floor.
    fn line_cn(&self, a: f64, b: f64) -> Option<f32> {
        let base = self.base as f64;
        let n = self.env.len();
        let lo = ((a - base).max(0.0) as usize).min(n);
        let hi = ((b - base).max(0.0) as usize).min(n);
        if hi <= lo + 16 {
            return None;
        }
        let mut acc = EnvAcc::default();
        acc.add_slice(&self.env[lo..hi]);
        (acc.mean() > 0.0 && !acc.at_floor(self.step2)).then(|| acc.cn_db_q(self.step2))
    }

    /// Mean and variance of v over absolute [a, b).
    fn mean_range(&self, a: f64, b: f64) -> Option<(f64, f64, usize)> {
        let lo = a.ceil() as i64 - self.base as i64;
        let hi = b.floor() as i64 - self.base as i64;
        if lo < 0 || hi as usize > self.v.len() || hi - lo < 2 {
            return None;
        }
        let x = &self.v[lo as usize..hi as usize];
        let n = x.len() as f64;
        let m = x.iter().map(|&v| v as f64).sum::<f64>() / n;
        let var = x.iter().map(|&v| (v as f64 - m).powi(2)).sum::<f64>() / n;
        Some((m, var, x.len()))
    }

    /// Sub-sample 50 % crossing of a falling edge near `coarse`. Returns
    /// (absolute position, standard deviation in samples).
    fn fine_edge(&self, coarse: f64) -> Option<(f64, f64)> {
        let l50 = (0.5 * (self.lv.tip.x + self.lv.blank.x)) as f32;
        let depth = (self.lv.blank.x - self.lv.tip.x) as f32;
        let (rl, rh) = self.interp.reach();
        let c = coarse - self.base as f64;
        let span = self.us(0.6).max(2.0);
        let lo = ((c - span).floor().max(rl as f64 + 1.0)) as usize;
        let hi = ((c + span).ceil() as usize).min(self.v.len().saturating_sub(rh + 2));
        if hi <= lo {
            return None;
        }
        let mut best: Option<f64> = None;
        for j in lo..hi {
            let (a, b) = (self.v[j], self.v[j + 1]);
            if a >= l50 && b < l50 {
                let x = j as f64 + (a - l50) as f64 / (a - b) as f64;
                if best.is_none_or(|bx| (x - c).abs() < (bx - c).abs()) {
                    best = Some(x);
                }
            }
        }
        let mut t = best?;
        let j0 = t.floor();
        let mut slope = 0.0f64;
        for _ in 0..5 {
            let i = t.floor() as usize;
            let fr = t - i as f64;
            let val = (self.interp.eval(&self.v, i, fr) - l50) as f64;
            let der = self.interp.eval_deriv(&self.v, i, fr) as f64;
            slope = der;
            if der > -0.02 * depth as f64 {
                break;
            }
            let step = (val / der).clamp(-1.0, 1.0);
            t = (t - step).clamp(j0 - 1.0, j0 + 2.0);
            if step.abs() < 1e-4 {
                break;
            }
        }
        if slope > -0.02 * depth as f64 {
            return None;
        }
        let sigma = (self.lv.noise / slope.abs()).max(1e-3);
        Some((t + self.base as f64, sigma))
    }

    /// Pulse with a start inside [a, b] closest to `x`.
    fn pulse_near(&self, x: f64, w: f64) -> Option<Pulse> {
        self.pulses
            .iter()
            .filter(|p| (p.start - x).abs() <= w)
            .min_by(|a, b| (a.start - x).abs().total_cmp(&(b.start - x).abs()))
            .copied()
    }

    /// Main loop: detection, acquisition and line output.
    pub fn run(&mut self, ctx: LineCtx, out: &mut Vec<LineRecord>) {
        self.last_ctx = Some(ctx);
        out.append(&mut self.pending_out);
        self.update_box();
        self.detect();
        if self.ever_locked {
            while let Some(std) = self.std {
                let need = self.t + self.p + self.us(self.cfg.window_us as f64 + 9.0);
                if (self.scan as f64) < need || (self.end() as f64) < need {
                    break;
                }
                self.step_line(std, ctx, out);
            }
        }
        self.trim();
    }

    fn trim(&mut self) {
        let keep_from = if self.ever_locked {
            (self.t - self.us(70.0)).max(0.0) as u64
        } else {
            self.scan.saturating_sub(self.us(300.0) as u64)
        };
        let keep_from = keep_from.min(self.scan.saturating_sub(self.us(300.0) as u64 + 2));
        if keep_from > self.base + 65536 {
            let cut = (keep_from - self.base) as usize;
            let cut = cut.min(self.s.len());
            if let Some((_, data)) = &mut self.chroma {
                data.drain(..cut);
            }
            self.v.drain(..cut);
            self.s.drain(..cut);
            self.dmg.drain(..cut);
            self.env.drain(..cut);
            self.clip.drain(..cut);
            self.base += cut as u64;
        }
        let horizon = self.base as f64;
        while self.clicks.front().is_some_and(|&c| (c as f64) < horizon) {
            self.clicks.pop_front();
        }
        while self.steps.front().is_some_and(|&c| (c as f64) < horizon) {
            self.steps.pop_front();
        }
        while self.lost.front().is_some_and(|&(_, e)| (e as f64) < horizon) {
            self.lost.pop_front();
        }
    }

    /// Processes one line boundary and emits the line that ends there.
    fn step_line(&mut self, std: VideoStandard, ctx: LineCtx, out: &mut Vec<LineRecord>) {
        let par = std.params();
        let w = self.us(self.cfg.window_us as f64);
        let (qt, qp) = (
            (self.cfg.phase_noise as f64).powi(2),
            (self.cfg.period_noise as f64).powi(2),
        );
        // Predict.
        let [a, b, c] = self.cov;
        let pa = a + 2.0 * b + c + qt;
        let pb = b + c;
        let pc = c + qp;
        let t_start = self.t; // start of the line being emitted
        // Where this line's samples are cut from, relative to t_start: its own
        // measured edge when the previous step found it precise.
        let off_this = std::mem::take(&mut self.cut_off);
        let pred = self.t + self.p;
        let found = self.pulse_near(pred, w).filter(|p| p.kind != PulseKind::Other);
        let mut measured = None;
        let mut innovation = f64::INFINITY;
        let mut outlier = false;
        // Edge of a pulse found near the prediction but outside the gate.
        let mut outlier_at = None;
        // Measured edge of the next line and its sigma (accepted or not).
        let mut edge = None;
        // Whether a pulse found here means anything. In a deep fade noise makes
        // them, and with the noise level of better lines they pass for sharp
        // edges. The reading of one line scatters, hence also the average.
        let cn = self.line_cn(t_start, pred + self.us(5.0)).unwrap_or(-10.0);
        self.cn_avg += CN_AVG_ALPHA * (cn - self.cn_avg);
        self.cn_slow += CN_SLOW_ALPHA * (cn - self.cn_slow);
        self.cn_low = self.cn_avg.min(cn);
        let timed = !self.has_mag || self.cn_low >= self.cfg.timing_cn_db;
        // The first lines of a fade are noisier than the tracked noise level
        // says: one edge taken for a precise one there shifts all of the fade.
        let coarser = if self.has_mag && self.cn_low < self.cfg.period_cn_db {
            10f64.powf((self.noise_cn - self.cn_low).max(0.0) as f64 / 20.0)
        } else {
            1.0
        };
        if let Some(pu) = found.filter(|_| timed) {
            if let Some((m, sig)) = self.fine_edge(pu.start).map(|(m, sig)| (m, sig * coarser)) {
                edge = Some((m, sig));
                let r = sig * sig;
                let s = pa + r;
                let nu = m - pred;
                self.innov_sd = s.sqrt();
                let gate = (4.0 * s.sqrt()).max(self.us(self.cfg.gate_min_us as f64));
                if nu.abs() <= gate {
                    let k0 = pa / s;
                    let k1 = pb / s;
                    self.cov = [(1.0 - k0) * pa, (1.0 - k0) * pb, pc - k1 * pb];
                    self.t = pred + k0 * nu;
                    self.p += k1 * nu;
                    measured = Some(m);
                    innovation = nu;
                } else {
                    outlier = true;
                    outlier_at = Some(m);
                }
            }
        }
        if measured.is_none() {
            self.t = pred;
            self.cov = [pa, pb, pc];
            self.misses += 1;
            self.missed_strong += timed as u32;
            self.report.coasted_lines += 1;
        } else {
            self.misses = 0;
            self.missed_strong = 0;
            if self.searching && !self.relevel {
                self.searching = false;
            }
        }
        let pn = self.nominal_period(std);
        self.p = self.p.clamp(pn * 0.995, pn * 1.005);
        // A weak line's edge says little about the period, and the picture runs
        // sideways with every error of it: a few parts in a million are a
        // pixel after some hundred lines. The crystal behind it does not move
        // in a fade, so weak lines keep the average of the good ones.
        if self.has_mag && self.cn_avg < self.cfg.period_cn_db {
            if let Some(p) = self.long_p.steady() {
                self.p = p;
                self.cov[1] = 0.0;
                self.cov[2] = 0.0;
            }
        } else if self.has_mag && measured.is_some() {
            self.long_p.add(self.p);
        }
        // The next line is cut from its own edge if that edge is precise and
        // near the flywheel; the flywheel (t, p) is not moved by this. A jump
        // below resets it.
        // Carrier present around the edge: in a dropout the tracked noise
        // level is stale, so a noise pulse would look like a precise edge.
        if self.cfg.follow_edge_us > 0.0 && !self.searching && cn >= self.cfg.blind_cn_db {
            if let Some((m, sig)) = edge {
                let off = m - self.t;
                // Dead zone: an offset within edge noise (k innovation sd) is
                // noise, and the flywheel (many edges) is the better start.
                if sig <= self.us(self.cfg.follow_sigma_us as f64)
                    && off.abs() <= self.us(self.cfg.follow_edge_us as f64)
                    && off.abs() > self.cfg.follow_min_sd as f64 * self.innov_sd
                {
                    self.cut_off = off;
                }
            }
        }
        // Half-line slot of the line being emitted.
        let s1 = self
            .pulse_near(t_start + 0.5 * self.p, w)
            .map(|p| p.kind)
            .unwrap_or(PulseKind::None);
        let slot0_this = self.slot0;
        self.slot0 = found.map(|p| p.kind).unwrap_or(PulseKind::None);

        // Off-grid horizontal pulses inside the emitted line (relock).
        let off = self
            .pulses
            .iter()
            .filter(|p| p.kind == PulseKind::H && p.start > t_start + w && p.start < t_start + self.p - w)
            .map(|p| p.start - t_start)
            .next_back()
            // A pulse near the prediction but outside the gate is a relock
            // candidate too. Without this, pulses that moved by more than
            // the gate but less than the search window were neither
            // accepted nor off-grid: the flywheel coasted on a wrong phase
            // until the full search after coast_lines, with the level
            // windows on the wrong part of the line (fields dark or washed
            // out, without colour).
            .or(outlier_at.map(|m| m - t_start));
        let missing = measured.is_none() || outlier;
        let off = off.filter(|_| missing && timed);
        let strong = off.is_some()
            && (!self.has_mag || self.line_above(t_start, t_start + self.p, self.cfg.relock_cn_db));
        self.relock_hist.push_back((off, strong));
        let few = self.cfg.relock_pulses.max(1) as usize;
        let votes = few.max(self.cfg.relock_pulses_weak as usize);
        while self.relock_hist.len() > 2 * votes {
            self.relock_hist.pop_front();
        }
        let need = if self.expect_jump { (1, 1) } else { (few, votes) };
        let mut jump_to = moved_to(&self.relock_hist, need, self.us(0.5)).map(|o| {
            let base_t = t_start + o;
            if o < 0.5 * self.p { base_t + self.p } else { base_t }
        });
        if let Some(jt) = self.t_jump.take() {
            jump_to = Some(jt);
        }
        // A camera of the other standard: only a search changes that. It
        // measures the levels anew as well, so that a line which passes for a
        // found one does not end it.
        if jump_to.is_none() && !self.searching && self.std_override.is_none() {
            let there = |&s: &VideoStandard| {
                s != std && walks(&self.relock_hist, votes, self.nominal_period(s) - self.p, self.p, self.us(0.5))
            };
            if VideoStandard::ALL.iter().any(there) {
                self.relock_hist.clear();
                self.relevel = true;
                self.searching = true;
            }
        }
        let mut relock = std::mem::take(&mut self.relock_flag);
        let mut line_end = self.t;
        if let Some(jt) = jump_to {
            line_end = t_start + self.p;
            // Lines in another place may be those of another camera, which has
            // a line rate of its own. Held to the old one, its weak lines ran
            // out of the gate again and again. (Most relocks after a fade only
            // measure the levels again and find the lines where they were.)
            let moved = (jt - pred) / self.p;
            if (moved - moved.round()).abs() * self.p > self.us(self.cfg.gate_min_us as f64) {
                self.long_p = LongPeriod::default();
            }
            self.t = jt;
            self.cut_off = 0.0;
            self.cov = [0.05, 0.0, self.cov[2].max(1e-4)];
            self.relock_hist.clear();
            self.expect_jump = false;
            self.misses = 0;
            self.missed_strong = 0;
            if !relock {
                self.report.relocks += 1;
            }
            relock = true;
            // The half-line pattern restarts after a jump.
            self.slots.clear();
        }
        if self.missed_strong > self.cfg.coast_lines {
            self.searching = true;
        }
        // Collapsed levels (after fades and clipping): tip and blank pulled
        // toward each other, the gate (a share of the depth) then refuses
        // the good readings and the slicer, half way between them, misses
        // real pulses, so whole fields coast at good C/N with the picture
        // scaled many times over. Search now (the percentile threshold does
        // not use the levels) and let the next lock measure them again.
        if !self.relevel && self.lv.valid && self.ref_depth > 0.0 {
            let d = self.lv.blank.x - self.lv.tip.x;
            if d < 0.5 * self.ref_depth || d > 2.0 * self.ref_depth {
                self.relevel = true;
                self.searching = true;
                self.report.level_resets += 1;
            }
        }
        // Levels moved away from the slicer while coasting: the demodulated
        // signal shifted (and its sync depth changed) so the threshold sits
        // outside it and no pulse is seen at all, although the carrier is
        // strong. The tracked levels only update on measured lines, so the
        // check above cannot see this; without it the flywheel coasts blind
        // for `coast_lines` lines, although a search finds the pulses at
        // once.
        if self.cfg.blind_lines > 0 && !self.searching && self.lv.valid && self.has_mag {
            let (a, b) = (t_start - w, t_start + self.p - w);
            let any = self.pulses.iter().any(|p| p.start >= a && p.start < b);
            if any || !self.line_strong(t_start, t_start + self.p) {
                self.blind = 0;
            } else {
                self.blind += 1;
                if self.blind >= self.cfg.blind_lines {
                    self.blind = 0;
                    self.relevel = true;
                    self.searching = true;
                    self.report.level_resets += 1;
                }
            }
        } else {
            self.blind = 0;
        }
        // Emit the line [t_start, line_end).
        let lpf_frame = par.lines_per_frame;
        // Noise can also pass for a vertical sync: the picture then jumped up or down.
        let slot0_timed = std::mem::replace(&mut self.slot0_timed, timed);
        self.slots.push_back(Slots {
            line: self.line_n,
            s0: if slot0_timed { slot0_this } else { PulseKind::None },
            s1: if timed { s1 } else { PulseKind::None },
        });
        while self.slots.len() > 24 {
            self.slots.pop_front();
        }
        self.field_detect(std);
        let fl = self.frame_line;
        let emit = self.field_known
            || self.lines_since_lock
                > self.cfg.provisional_fields as u64 * par.lines_per_field[0] as u64;
        if emit {
            if !self.field_known {
                self.field_known = true;
            }
            let rec = self.make_line(
                std,
                ctx,
                // Rigid shift: the line keeps the flywheel's length, so its
                // picture is not stretched toward the next line's edge.
                t_start + off_this,
                line_end + off_this,
                fl,
                slot0_this,
                measured.is_some(),
                innovation,
                relock,
            );
            self.report.lines_out += 1;
            out.push(rec);
        }
        self.lines_since_lock += 1;
        self.line_n += 1;
        self.frame_line = if fl >= lpf_frame { 1 } else { fl + 1 };
        if self.frame_line == 1 || self.frame_line == par.lines_per_field[0] + 1 {
            self.field_seq += 1;
        }
        self.vertical_integrate(std, t_start, line_end, fl);
        self.report.locked = !self.searching;
        self.report.line_period = self.p;
    }

    /// Vertical integrator, the fallback when no vertical sync matches for a
    /// while: averages per frame line the share of the line below the slicer.
    /// The broad-pulse lines stand out by that average even when noise breaks
    /// every pulse into pieces the width test rejects. When they sit elsewhere
    /// than the counter says (the picture shows its blanking as a black band,
    /// rolled), the counter is re-phased onto them.
    fn vertical_integrate(&mut self, std: VideoStandard, a: f64, b: f64, fl: u16) {
        let lpf = std.params().lines_per_frame as usize;
        if self.vprof.len() != lpf {
            self.vprof = vec![0.0; lpf];
            self.vprof_frames = 0;
        }
        let lo = a.ceil() as i64 - self.base as i64;
        let hi = b.floor() as i64 - self.base as i64;
        if fl == 0 || lo < 0 || hi as usize > self.s.len() || hi - lo < 16 {
            return;
        }
        let x = &self.s[lo as usize..hi as usize];
        let below = count_below(x, self.thr) as f32 / x.len() as f32;
        let i = (fl as usize - 1) % lpf;
        let w = if self.vprof_frames == 0 { 1.0 } else { VPROF_ALPHA };
        self.vprof[i] += w * (below - self.vprof[i]);
        if i != lpf - 1 {
            return;
        }
        self.vprof_frames += 1;
        let field = std.params().lines_per_field[0] as u64;
        let stale = self
            .last_vsync
            .is_none_or(|v| self.line_n.saturating_sub(v) > VPROF_STALE_FIELDS * field);
        if self.vprof_frames < VPROF_MIN_FRAMES {
            return;
        }
        // First broad-pulse line of each field (0-based frame line), as in field_detect.
        let (v1, v2) = match std {
            VideoStandard::Ntsc => (3usize, 265usize),
            VideoStandard::Pal => (0, 312),
        };
        let score = |o: usize| -> f32 {
            (0..3)
                .map(|k| self.vprof[(v1 + k + o) % lpf] + self.vprof[(v2 + k + o) % lpf])
                .sum()
        };
        let (mut best, mut best_o) = (score(0), 0usize);
        for o in 1..lpf {
            let sc = score(o);
            if sc > best {
                best = sc;
                best_o = o;
            }
        }
        if !stale || best_o == 0 || best - score(0) < VPROF_MARGIN {
            return;
        }
        // The broad pulses sit best_o lines later than the counter says, so the
        // next line's true frame line is best_o lower.
        let next = self.frame_line as usize - 1;
        self.frame_line = ((next + lpf - best_o) % lpf) as u16 + 1;
        self.vprof.rotate_left(best_o);
        self.field_seq += 1;
        self.report.vphase_fixes += 1;
    }

    /// Matches the half-line pulse pattern around the broad pulses.
    fn field_detect(&mut self, std: VideoStandard) {
        let par = std.params();
        let (nb, ne) = match std {
            VideoStandard::Ntsc => (6i64, 6i64),
            VideoStandard::Pal => (5, 5),
        };
        // Half-line sequence of the stored lines.
        let n = self.slots.len();
        if n < 12 {
            return;
        }
        let first_line = self.slots[0].line;
        let mut seq = Vec::with_capacity(2 * n);
        for s in &self.slots {
            seq.push(s.s0);
            seq.push(s.s1);
        }
        let broad: Vec<i64> = seq
            .iter()
            .enumerate()
            .filter(|(_, k)| **k == PulseKind::Broad)
            .map(|(i, _)| i as i64)
            .collect();
        if broad.len() < 2 {
            return;
        }
        let (b0, b1) = (broad[0], *broad.last().unwrap());
        // Need the post-equalising pulses seen and not re-checked.
        if (seq.len() as i64) < b1 + ne + 2 || b1 - b0 > nb + 2 {
            return;
        }
        let vs_line_guess = first_line + (b0 / 2) as u64;
        if vs_line_guess < self.vsync_checked_upto {
            return;
        }
        // Frame line of the line being emitted (self.line_n) when the broad
        // pulses start at half line `s`.
        let lpf = par.lines_per_frame as u64;
        let place = |s: i64| {
            let parity = if s % 2 == 0 { FieldParity::First } else { FieldParity::Second };
            let vline = first_line + (s / 2) as u64;
            let vframe: u64 = match (std, parity) {
                (VideoStandard::Ntsc, FieldParity::First) => 4,
                (VideoStandard::Ntsc, FieldParity::Second) => 266,
                (VideoStandard::Pal, FieldParity::First) => 1,
                (VideoStandard::Pal, FieldParity::Second) => 313,
            };
            (vline, ((vframe - 1 + (self.line_n - vline)) % lpf) as u16 + 1)
        };
        let mut best = (i64::MIN, 0i64);
        let mut counted = None;
        for s in (b1 - nb + 1)..=b0 {
            let mut score = 0i64;
            for j in (s - ne).max(0)..(s + nb + ne).min(seq.len() as i64) {
                let expect = if j < s || j >= s + nb { PulseKind::Eq } else { PulseKind::Broad };
                let got = seq[j as usize];
                if got == PulseKind::None {
                    continue;
                }
                score += if got == expect { 1 } else { -1 };
            }
            if score > best.0 {
                best = (score, s);
            }
            if self.field_known && s >= 0 && place(s).1 == self.frame_line {
                counted = Some((score, s));
            }
        }
        if best.0 < (nb + ne) / 2 {
            return;
        }
        // Half a line off costs a vertical sync seen in full four points. A
        // fade leaves only a part of it, which fits at several places: then
        // the lines counted since the last one decide. The picture changed
        // fields or moved by a line for one field.
        if let Some(c) = counted.filter(|c| best.0 - c.0 < 4) {
            best = c;
        }
        let (vline, fl) = place(best.1);
        self.vsync_checked_upto = vline + 4;
        if let Some(prev) = self.last_vsync {
            let d = vline - prev;
            if whole_fields(d, par.lines_per_field) {
                self.vsync_bad = 0;
                if d < lpf {
                    self.report.field_lines = d as u32;
                }
            } else {
                self.vsync_bad += 1;
            }
            self.report.fields += 1;
        }
        self.last_vsync = Some(vline);
        if fl != self.frame_line || !self.field_known {
            self.frame_line = fl;
            self.field_known = true;
        }
        if self.vsync_bad >= 3 && self.std_override.is_none() {
            // Field length disagrees with the standard: search again.
            self.vsync_bad = 0;
            self.searching = true;
            self.std = None;
            self.ever_locked = false;
        }
    }

    /// Grades the damage of each segment of the line by its envelope C/N:
    /// 0 at or above `segment_clean_db`, rising linearly to `NOISY` at 0 dB.
    /// A segment at the quantiser floor is `SEVERE` (carrier lost: what the
    /// discriminator makes of it is flat grey and streaks), which the repair
    /// conceals and the diversity combiner all but ignores.
    ///
    /// With `fade_enable` and `fade_db` > 0, a second, per-line grading runs on
    /// the same segments: the median of the segment envelope means is the robust
    /// reference, and a segment whose mean power sits more than `fade_db` dB
    /// below it is raised to at least `CLICK`, more than 2 x `fade_db` dB below
    /// to at least `SEVERE` (grade = max of the old and the new). This catches
    /// the fade streaks whose per-segment C/N still reads clean because the
    /// carrier dropped along with the line.
    /// Returns the envelope statistics of the whole line.
    fn grade_segments(&self, dmg: &mut [u8], lo: usize, hi: usize, t0_local: f64, step: f64) -> (EnvAcc, bool) {
        let grade = self.has_mag && self.cfg.segment_us > 0.0;
        let seg = if grade { (self.us(self.cfg.segment_us as f64) as usize).max(16) } else { hi - lo };
        let clean = self.cfg.segment_clean_db.max(1.0);
        let fade = self.has_mag && self.cfg.fade_enable && self.cfg.fade_db > 0.0;
        let mut total = EnvAcc::default();
        // (start, end, envelope mean) of the graded segments, for the fade pass.
        let mut segs: Vec<(usize, usize, f64)> = Vec::new();
        let mut a = lo;
        while a < hi {
            let b = (a + seg).min(hi);
            let mut acc = EnvAcc::default();
            acc.add_slice(&self.env[a..b]);
            total.merge(&acc);
            if !grade || b - a < seg / 2 {
                a = b;
                continue;
            }
            if fade {
                segs.push((a, b, acc.mean()));
            }
            let cn = acc.cn_db_q(self.step2);
            if cn < clean {
                let g = if acc.at_floor(self.step2) {
                    damage::SEVERE
                } else {
                    ((clean - cn.max(0.0)) / clean * damage::NOISY as f32) as u8
                };
                // Grid samples whose input position falls in [a, b).
                let k0 = (((a as f64 - t0_local) / step).ceil().max(0.0)) as usize;
                let k1 = ((((b as f64) - t0_local) / step).ceil().max(0.0) as usize).min(dmg.len());
                for d in &mut dmg[k0.min(k1)..k1] {
                    *d = (*d).max(g);
                }
            }
            a = b;
        }
        let mut fade_hit = false;
        if fade && segs.len() >= 2 {
            let mut ms: Vec<f64> = segs.iter().map(|s| s.2).collect();
            ms.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
            let n = ms.len();
            let med = if n % 2 == 1 { ms[n / 2] } else { 0.5 * (ms[n / 2 - 1] + ms[n / 2]) };
            if med > 0.0 {
                let ref_db = 10.0 * med.log10();
                let fd = self.cfg.fade_db as f64;
                for &(a, b, m) in &segs {
                    let g = if m <= 0.0 {
                        damage::SEVERE
                    } else {
                        let drop = ref_db - 10.0 * m.log10();
                        if drop > 2.0 * fd {
                            damage::SEVERE
                        } else if drop > fd {
                            damage::CLICK
                        } else {
                            0
                        }
                    };
                    if g != 0 {
                        fade_hit = true;
                        let k0 = (((a as f64 - t0_local) / step).ceil().max(0.0)) as usize;
                        let k1 = ((((b as f64) - t0_local) / step).ceil().max(0.0) as usize).min(dmg.len());
                        for d in &mut dmg[k0.min(k1)..k1] {
                            *d = (*d).max(g);
                        }
                    }
                }
            }
        }
        (total, fade_hit)
    }

    #[allow(clippy::too_many_arguments)]
    fn make_line(
        &mut self,
        std: VideoStandard,
        ctx: LineCtx,
        t0: f64,
        t1: f64,
        frame_line: u16,
        kind0: PulseKind,
        measured: bool,
        innovation: f64,
        relock: bool,
    ) -> LineRecord {
        let par = std.params();
        let spl = par.samples_per_line;
        let step = (t1 - t0) / spl as f64;
        let mut flags = LineFlags::default();
        // Levels from this line.
        let sync_ire = par.sync_ire as f64;
        let hzpi = (self.lv.blank.x - self.lv.tip.x) / (-sync_ire);
        let q_b = (self.cfg.level_noise_ire as f64 * hzpi).powi(2);
        let neff = |n: usize| (n as f64 * self.hz_lpf_frac).max(1.0);
        // Equalising pulses only occur in vertical blanking. Near threshold the width test calls a
        // share of the horizontal pulses on picture lines "Eq", and the Eq blanking window (most of
        // the half line) then measures the picture, with a long window's small variance: those
        // readings would pull the blanking level toward the picture. On a picture line blanking is
        // measured on the back porch, as for the horizontal pulse it is (make_line runs only once the
        // field is known).
        let parity = if frame_line <= par.lines_per_field[0] { FieldParity::First } else { FieldParity::Second };
        let field_line = (frame_line - par.field_first_frame_line(parity)) as usize;
        let first_act = par.first_active_field_line(parity);
        let picture = field_line >= first_act && field_line < first_act + par.active_lines_per_field as usize;
        // A weak line often shows no pulse because the slicer goes by the same levels: left unread, the
        // error kept itself alive. The flywheel knows where the pulse belongs.
        let faint = self.has_mag && self.cn_avg < self.cfg.period_cn_db;
        let kind0_lv =
            if faint && picture && kind0 == PulseKind::None && self.levels_hold() { PulseKind::H } else { kind0 };
        let kind_lv = if kind0_lv == PulseKind::Eq && picture { PulseKind::H } else { kind0_lv };
        let (blank_was, tip_was) = (self.lv.blank.x, self.lv.tip.x);
        // How far behind the readings the levels belong on this line.
        let (mut blank_behind, mut tip_behind) = (0.0, 0.0);
        if faint {
            self.lv.blank.x += self.sway_blank.step(field_line);
            self.lv.tip.x += self.sway_tip.step(field_line);
            (blank_behind, tip_behind) = (self.sway_blank.behind(field_line), self.sway_tip.behind(field_line));
        }
        let (mut blank_left, mut tip_left) = (None, None);
        let (bw0, bw1) = match kind_lv {
            PulseKind::Eq => (self.us(par.eq_pulse_us + 0.6), self.us(0.5 * 1e6 / par.line_hz - 1.6)),
            _ => self.blank_window(par),
        };
        let mut noise_meas = Vec::new();
        // Noise pulls the mean of an FM discriminator toward the middle of the band, the same way on every
        // line: a smaller weight would only slow the drift, so readings of weak lines are left out. With
        // them a fade dragged the black level up and the picture went black. The C/N reading of a single
        // line scatters by several dB there, so that alone lets far weaker lines through.
        let weak = self.has_mag && self.cn_low < self.cfg.level_cn_db;
        // How far a reading over [a, b) can be trusted: a factor on its noise, None to leave it out. An
        // echo can wipe out a narrow band only, and each brightness is a frequency of its own. The porch
        // then reads far too bright on a line whose tip and picture are fine, or the other way round, and
        // the line's C/N does not show it. The carrier within the reading itself does.
        let trust = |a: f64, b: f64| {
            if !faint {
                return (!weak).then_some(1.0);
            }
            let cn = self.line_cn(a, b).unwrap_or(-10.0);
            let sure = self.cfg.reading_cn_db + READING_GOOD_DB;
            // On a signal that is always this weak, the noise level knows already.
            let good = sure.min(self.cn_slow);
            let least = if weak { sure } else { good - READING_GOOD_DB };
            (cn >= least).then(|| 10f64.powf((good - cn).max(0.0) as f64 / 10.0))
        };
        let blank_trust =
            trust(t0 + bw0, t0 + bw1).filter(|_| matches!(kind_lv, PulseKind::H | PulseKind::Eq));
        // The tip keeps the pulse's own class: a pulse that looked like Eq on a picture line was likely
        // cut short or hit by a click at its tip, so its tip reading would pull the depth in.
        let tip_us = if kind0_lv == PulseKind::Broad { par.broad_pulse_us } else { par.hsync_us };
        let (tw0, tw1) = (self.us(0.2 * tip_us), self.us(0.8 * tip_us));
        let tip_trust =
            trust(t0 + tw0, t0 + tw1).filter(|_| matches!(kind0_lv, PulseKind::H | PulseKind::Broad));
        if let Some(k) = blank_trust {
            if let Some((m, var, n)) = self.mean_range(t0 + bw0, t0 + bw1) {
                // An H window holds the burst: its spread is not noise.
                let var = if kind_lv == PulseKind::H {
                    self.blank_flat_var(t0, par).unwrap_or(var)
                } else {
                    var
                };
                let r = k * (self.lv.noise.powi(2)).max(var) / neff(n);
                let gate = 0.15 * (self.lv.blank.x - self.lv.tip.x);
                let before = self.lv.blank.x;
                if self.lv.blank.update(m - blank_behind, r, q_b, gate) {
                    noise_meas.push(var);
                    blank_left = Some(m - self.lv.blank.x);
                    // A shift of the whole signal (the camera's coupling, the carrier) moves the tip as
                    // well. Left behind, the tip soon fails its own gate, and the depth, which sets the
                    // gain, stays wrong by a quarter for dozens of lines.
                    self.lv.tip.x += self.lv.blank.x - before;
                }
            }
        }
        if let Some(k) = tip_trust {
            if let Some((m, var, n)) = self.mean_range(t0 + tw0, t0 + tw1) {
                let r = k * (self.lv.noise.powi(2)).max(var) / neff(n);
                let gate = 0.15 * (self.lv.blank.x - self.lv.tip.x);
                if self.lv.tip.update(m - tip_behind, r, 0.25 * q_b, gate) {
                    noise_meas.push(var);
                    tip_left = Some(m - self.lv.tip.x);
                }
            }
        }
        self.good_run = if relock || self.cn_avg < Sway::LEAST_CN_DB { 0 } else { self.good_run.saturating_add(1) };
        if self.good_run > Sway::SETTLE {
            // Not from the line that only the longer field has: the moves end at zero over the lines
            // learned, and one more in every second field adds up as long as nothing is read.
            if field_line < par.lines_per_field[0].min(par.lines_per_field[1]) as usize {
                self.sway_blank.learn(field_line, self.lv.blank.x - blank_was);
                self.sway_tip.learn(field_line, self.lv.tip.x - tip_was);
            }
            if let Some(d) = blank_left.filter(|_| !faint) {
                self.sway_blank.learn_behind(field_line, d);
            }
            if let Some(d) = tip_left.filter(|_| !faint) {
                self.sway_tip.learn_behind(field_line, d);
            }
        }
        if !noise_meas.is_empty() {
            let v = noise_meas.iter().sum::<f64>() / noise_meas.len() as f64;
            self.lv.noise += 0.1 * (v.sqrt() - self.lv.noise);
            self.noise_cn += 0.1 * (self.cn_avg - self.noise_cn);
        }
        let blank = self.lv.blank.x;
        let depth = (self.lv.blank.x - self.lv.tip.x).max(1.0);
        let gain = (-sync_ire / depth) as f32;
        let blank32 = blank as f32;

        // Resample.
        let mut samples = vec![0.0f32; spl];
        let mut dmg = vec![0u8; spl];
        let base = self.base as f64;
        let vlen = self.v.len();
        let tl = t0 - base;
        let (a, b) = (t0 as u64, t1.ceil() as u64);
        // Lines entirely inside a filled USB gap are blanking with every
        // sample lost: no need to resample the fill.
        let reach = self.interp.taps() as u64;
        let all_lost = self.lost.iter().any(|&(s, e)| s + reach <= a && e >= b + reach);
        if all_lost {
            dmg.fill(damage::LOST);
        } else {
            self.interp.resample(&self.v, tl, step, &mut samples, blank32);
            for s in samples.iter_mut() {
                *s = (*s - blank32) * gain;
            }
            resample_damage(&self.dmg, tl, step, &mut dmg);
            if self.cfg.hp_enable && self.cfg.hp_ire > 0.0 {
                let notch = if self.cfg.hp_notch_443 {
                    Some(&mut self.notch443)
                } else {
                    None
                };
                grade_hp(&mut dmg, &samples, self.cfg.hp_ire, self.cfg.hp_click, notch);
            }
            if self.cfg.fm_enable && self.cfg.fm_ire > 0.0 {
                grade_fm(&mut dmg, &samples, self.cfg.fm_ire, self.cfg.fm_click);
            }
        }

        // Envelope and clip statistics over the line.
        let lo = ((t0 - base).max(0.0) as usize).min(vlen);
        let hi = ((t1 - base).max(0.0) as usize).min(vlen);
        // Segment grading and the line statistics share one pass.
        let (acc, clipped, silent, fade_hit) = if all_lost {
            // The fill has no envelope and no clipping.
            let acc = EnvAcc {
                n: (hi - lo) as u64,
                ..EnvAcc::default()
            };
            (acc, false, true, false)
        } else {
            let (acc, fade_hit) = self.grade_segments(&mut dmg, lo, hi, t0 - base, step);
            let clipped = self.clip[lo..hi].iter().fold(0u8, |a, &c| a | c) != 0;
            let silent = self.env[lo..hi].iter().all(|&e| e == 0.0);
            (acc, clipped, silent, fade_hit)
        };
        let ratio = acc.ratio();
        let cn_db = if !self.has_mag || silent { f32::NAN } else { acc.cn_db_q(self.step2) };
        // No carrier: an envelope like Gaussian noise, or a line whose power sits at the lanes'
        // quantiser floor (a deep fade on coarse lanes, where the quantised envelope looks
        // constant instead).
        let no_carrier =
            self.has_mag && !silent && ((ratio.is_finite() && ratio < 1.1) || acc.at_floor(self.step2));
        if clipped {
            flags.insert(LineFlags::CLIPPED);
        }
        if no_carrier {
            flags.insert(LineFlags::NO_CARRIER);
            for d in &mut dmg {
                *d = (*d).max(damage::SEVERE);
            }
        }
        if !measured {
            flags.insert(LineFlags::FLYWHEEL);
        }
        if relock {
            flags.insert(LineFlags::RELOCK);
        }
        let clicks = self.clicks.iter().filter(|&&c| c >= a && c < b).count();
        if self.steps.iter().any(|&s| s >= a && s < b) {
            flags.insert(LineFlags::GAIN_STEP);
        }
        if self.lost.iter().any(|&(s, e)| s < b && e > a) || dmg.contains(&damage::LOST) {
            flags.insert(LineFlags::SAMPLES_LOST);
        }
        if !picture {
            flags.insert(LineFlags::VBI);
        }

        // Damage type bits: what kind of damage, not how bad (the mask carries
        // severity). CLICK counts the demodulator's own click events; TORN a
        // sync jump or flywheel; LOST dropped samples or no carrier; FADE a
        // graded fade streak; COLOR a burst collapsed into the blanking noise.
        // Only active-video H lines carry a burst, so only they get the test:
        // on Eq/Broad/None lines the "burst" window holds blanking or picture,
        // and comparing it with the flat noise measured nothing but estimator
        // noise (it fired on most of them).
        let color_lost = kind_lv == PulseKind::H
            && !flags.contains(LineFlags::VBI)
            && {
                let flat = self.blank_flat_var(t0, &par);
                let burst = self.mean_range(
                    t0 + self.us(par.burst_start_us),
                    t0 + self.us(Self::burst_end_us(&par)),
                );
                match (burst, flat) {
                    (Some(b), Some(f)) => b.1 < f * BURST_LOST_RATIO,
                    _ => false,
                }
            };
        let mut types = 0u8;
        if clicks > 0 {
            types |= dtype::CLICK;
        }
        // TORN: a relock, a measured timing jump of more than TORN_JUMP samples per
        // output pixel, or the first TORN_FLY_LINES lines of a flywheel run. A long
        // run indicates sustained sync loss.
        self.fly_run = if measured { 0 } else { self.fly_run.saturating_add(1) };
        let jump = measured && (innovation / step).abs() > TORN_JUMP;
        if relock || jump || (!measured && self.fly_run <= TORN_FLY_LINES) {
            types |= dtype::TORN;
        }
        if flags.contains(LineFlags::SAMPLES_LOST) || flags.contains(LineFlags::NO_CARRIER) {
            types |= dtype::LOST;
        }
        if fade_hit {
            types |= dtype::FADE;
        }
        if color_lost {
            types |= dtype::COLOR;
        }

        // Noise on flat grid regions.
        let mut nsum = 0.0f64;
        let mut ncount = 0usize;
        let mut add_region = |r: std::ops::Range<usize>| {
            let x = &samples[r];
            if x.len() < 3 {
                return;
            }
            let m = x.iter().map(|&v| v as f64).sum::<f64>() / x.len() as f64;
            nsum += x.iter().map(|&v| (v as f64 - m).powi(2)).sum::<f64>();
            ncount += x.len();
        };
        add_region(par.back_porch_range());
        if kind0 != PulseKind::Eq {
            add_region(par.sync_tip_range());
        }
        let noise_ire = if ncount > 0 { (nsum / ncount as f64).sqrt() as f32 } else { f32::INFINITY };
        let timing_err = if measured { (innovation / step) as f32 } else { f32::INFINITY };
        let sync_score = if measured {
            let tip_line = self.mean_range(t0 + self.us(0.2 * par.hsync_us), t0 + self.us(0.8 * par.hsync_us));
            let depth_ok = tip_line
                .map(|(m, _, _)| ((blank - m) / depth).clamp(0.0, 1.0))
                .unwrap_or(0.0) as f32;
            let nf = 1.0 / (1.0 + (noise_ire / 10.0).powi(2));
            let sd = self.innov_sd.max(1e-3);
            let tf = (-0.5 * (innovation / (3.0 * sd)).powi(2)).exp() as f32;
            (depth_ok * nf * tf.max(0.2)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let weight = if no_carrier || !noise_ire.is_finite() {
            0.0
        } else {
            LineQuality::weight_from_noise(noise_ire) / (1.0 + 0.5 * clicks as f32)
        };
        let quality = LineQuality {
            cn_db,
            noise_ire,
            sync_score,
            clicks: clicks.min(u16::MAX as usize) as u16,
            timing_err,
            power_db: (10.0 * acc.mean().max(1e-12).log10()) as f32,
            weight,
            flags,
            types,
        };
        let field_seq = self.field_seq;
        LineRecord {
            rx: ctx.rx,
            standard: std,
            field_seq,
            parity,
            field_line: field_line as u16,
            frame_line,
            samples,
            chroma_input: self.chroma.as_ref().map(|(interp, data)| {
                debug_assert_eq!(data.len(), self.v.len());
                let key = (field_seq, parity, std);
                if self.chroma_key != Some(key) {
                    if self.chroma_key != Some((field_seq.wrapping_sub(1), parity.other(), std)) {
                        self.chroma_gate = Default::default();
                    }
                    self.chroma_key = Some(key);
                }
                let picture = self.chroma_gate.update(cn_db).is_some() && !no_carrier && picture;
                let range = if picture { 0..spl } else { par.burst_range() };
                let mut row = vec![0.0; range.len()];
                if !all_lost {
                    interp.resample_chroma(data, tl, step, range.start, &mut row, blank32);
                    for x in &mut row {
                        *x = (*x - blank32) * gain;
                    }
                }
                row
            }),
            weak_colour: {
                if all_lost || flags.contains(LineFlags::VBI) { None } else { self.weak_colour(par, t0, step, picture) }
            },
            damage: dmg,
            quality,
            // Video sample j represents input time j - 0.5 (phase difference).
            src_position: t0 - 0.5,
            src_line_len: self.p,
            host_ns: ctx.host_ns,
        }
    }
}

#[cfg(test)]
mod fade_tests {
    use super::Tbc;
    use crate::config::SyncConfig;
    use openvrx_core::damage;

    const FS: f64 = 13.5e6;
    /// segment_us (4) * 1e-6 * fs: the segment length grade_segments uses.
    const SEG: usize = 54;

    fn tbc(fade_db: f32, enable: bool) -> Tbc {
        let mut cfg = SyncConfig::default();
        cfg.fade_db = fade_db;
        cfg.fade_enable = enable;
        Tbc::new(&cfg, FS, None, false, 16, 512, 5.0e6)
    }

    /// One line of 16 segments of SEG samples each; the segments listed in
    /// `faded` have envelope mean 0.1 (10 dB below the 1.0 of the others).
    fn env_line(faded: &[usize]) -> Vec<f32> {
        let mut env = Vec::with_capacity(16 * SEG);
        for s in 0..16 {
            let m = if faded.contains(&s) { 0.1 } else { 1.0 };
            env.extend(std::iter::repeat(m).take(SEG));
        }
        env
    }

    /// append() the line, then grade it; returns the damage bytes.
    fn grades(env: &[f32], fade_db: f32, enable: bool, prefill: u8) -> Vec<u8> {
        let mut t = tbc(fade_db, enable);
        let video = vec![0.0f32; env.len()];
        let mut dmg = vec![prefill; env.len()];
        t.append(0, &video, &[], env, &[]);
        t.grade_segments(&mut dmg, 0, env.len(), 0.0, 1.0);
        dmg
    }

    /// Damage value of segment s, asserting every sample agrees.
    fn seg(dmg: &[u8], s: usize) -> u8 {
        let g = dmg[s * SEG];
        assert!(dmg[s * SEG..(s + 1) * SEG].iter().all(|&x| x == g));
        g
    }

    #[test]
    fn fade_marks_segments_db_below_the_line_median() {
        let env = env_line(&[12, 13, 14, 15]);
        // Master switch off: nothing graded.
        assert!(grades(&env, 6.0, false, 0).iter().all(|&g| g == 0));
        // D = 6: a 10 dB drop is > D but not > 2D -> CLICK.
        let d = grades(&env, 6.0, true, 0);
        for s in 0..12 {
            assert_eq!(seg(&d, s), 0);
        }
        for s in 12..16 {
            assert_eq!(seg(&d, s), damage::CLICK);
        }
        // D = 3: 10 dB > 2D -> SEVERE.
        let d = grades(&env, 3.0, true, 0);
        for s in 12..16 {
            assert_eq!(seg(&d, s), damage::SEVERE);
        }
        // D = 12: 10 dB is not > D -> untouched.
        assert!(grades(&env, 12.0, true, 0).iter().all(|&g| g == 0));
    }

    #[test]
    fn fade_reference_is_the_median_of_segment_means() {
        // 8 segments at 1.0 and 8 at 0.1: the median of the means is 0.55, so
        // the faded segments sit 7.4 dB below the reference (CLICK at D = 6,
        // not SEVERE). A max or min reference would grade differently.
        let env = env_line(&(8..16).collect::<Vec<_>>());
        let d = grades(&env, 6.0, true, 0);
        for s in 0..8 {
            assert_eq!(seg(&d, s), 0);
        }
        for s in 8..16 {
            assert_eq!(seg(&d, s), damage::CLICK);
        }
    }

    #[test]
    fn fade_silent_segments_are_severe_and_grade_takes_the_max() {
        let mut env = env_line(&[15]);
        for x in &mut env[15 * SEG..] {
            *x = 0.0;
        }
        // A zero-mean segment is a lost carrier: SEVERE whatever the drop.
        let d = grades(&env, 6.0, true, 0);
        assert_eq!(seg(&d, 15), damage::SEVERE);
        // grade = max(old, new): a pre-filled SEVERE stays, and a clean segment
        // keeps the pre-fill (the fade pass only raises).
        let d = grades(&env, 6.0, true, damage::NOISY);
        assert_eq!(seg(&d, 15), damage::SEVERE);
        assert_eq!(seg(&d, 0), damage::NOISY);
    }

    #[test]
    fn fade_needs_at_least_two_segments() {
        // A line of one segment has no median to compare against: no fade.
        let env = env_line(&[15]);
        let one = &env[..SEG];
        assert!(grades(one, 6.0, true, 0).iter().all(|&g| g == 0));
    }
}

#[cfg(test)]
mod field_count_tests {
    use super::{PulseKind, Slots, Tbc};
    use crate::config::SyncConfig;
    use openvrx_core::VideoStandard;

    /// Frame line after matching the half lines around the vertical sync of
    /// lines 4 to 6, those from line 1 on that are in `hidden` unseen, with the
    /// count at `counted` where line 16 is due.
    fn matched(hidden: &[usize], counted: u16) -> u16 {
        let mut t = Tbc::new(&SyncConfig::default(), 13.5e6, None, false, 16, 512, 5.0e6);
        let kind = |half: usize| match half {
            _ if hidden.contains(&half) => PulseKind::None,
            6..=11 => PulseKind::Broad,
            0..=17 => PulseKind::Eq,
            _ if half % 2 == 0 => PulseKind::H,
            _ => PulseKind::None,
        };
        t.slots.extend((0..15).map(|k| Slots { line: 1000 + k as u64, s0: kind(2 * k), s1: kind(2 * k + 1) }));
        t.line_n = 1015;
        (t.field_known, t.frame_line) = (true, counted);
        t.field_detect(VideoStandard::Ntsc);
        t.frame_line
    }

    /// The part of a vertical sync that a fade leaves can fit at several
    /// places: the count since the last one decides, so the picture does not
    /// jump for a field.
    #[test]
    fn a_vertical_sync_seen_in_part_keeps_the_count() {
        // Without the count these fit as well half a line and a line earlier.
        for hidden in [&[][..], &[5, 6, 11, 12, 17], &[4, 5, 6, 7, 10, 11, 12, 13, 16, 17]] {
            assert_eq!(matched(hidden, 16), 16, "hidden {hidden:?}");
        }
    }

    /// Seen in full, or with a clear end, it corrects a wrong count.
    #[test]
    fn a_clear_vertical_sync_corrects_the_count() {
        for wrong in [15, 17, 278, 100] {
            assert_eq!(matched(&[], wrong), 16);
        }
        assert_eq!(matched(&[0, 1, 2, 3], 278), 16);
    }
}

#[cfg(test)]
mod hp_tests {
    use super::{grade_hp, Notch443};
    use crate::config::SyncConfig;
    use openvrx_core::damage;

    fn graded(samples: &[f32], thr: f32, click_thr: f32, prefill: u8) -> Vec<u8> {
        let mut dmg = vec![prefill; samples.len()];
        grade_hp(&mut dmg, samples, thr, click_thr, None);
        dmg
    }

    #[test]
    fn hp_leaves_a_flat_line_and_a_smooth_ramp_alone() {
        let flat = vec![50.0f32; 64];
        assert!(graded(&flat, 8.0, 0.0, 0).iter().all(|&g| g == 0));
        // A linear ramp: the 4-sample box mean of a ramp is k - 0.5, so the
        // interior has d = 0.5 and the comb's d[k] - d[k - 4] cancels it;
        // the windows sliding at the line ends give r = ±2 at worst, below
        // any sensible threshold.
        let ramp: Vec<f32> = (0..64).map(|k| k as f32).collect();
        assert!(graded(&ramp, 8.0, 0.0, 0).iter().all(|&g| g == 0));
    }

    #[test]
    fn hp_marks_an_impulse_and_the_test_is_strict() {
        // An impulse of 40 on a flat 50 line: the impulse itself sees
        // d = 40 - 10 = 30 (the box mean absorbs a quarter of it) and the
        // comb marks it at 32 and at its mirror 36; the four neighbours
        // whose box window straddles the impulse see d = -10 and fire too,
        // so the mark spreads over 31..39.
        let mut s = vec![50.0f32; 64];
        s[32] = 90.0;
        let d = graded(&s, 8.0, 0.0, 0);
        assert_eq!(d[32], damage::NOISY);
        assert!(d.iter().enumerate().all(|(k, &g)| g == 0 || (31..39).contains(&k)));
        // A larger impulse (45) lifts the neighbours over the threshold too.
        let mut s = vec![50.0f32; 64];
        s[32] = 95.0;
        let d = graded(&s, 8.0, 0.0, 0);
        for k in 31..39 {
            assert_eq!(d[k], damage::NOISY, "sample {k}");
        }
        assert!(d.iter().enumerate().all(|(k, &g)| g == 0 || (31..39).contains(&k)));
    }

    #[test]
    fn hp_grading_takes_the_max_at_the_line_ends() {
        let mut s = vec![50.0f32; 64];
        s[0] = 500.0; // impulse at the very first sample: the window slides to x[0..4)
        s[63] = -500.0;
        let d = graded(&s, 8.0, 0.0, 0);
        assert_eq!(d[0], damage::NOISY);
        assert_eq!(d[63], damage::NOISY);
        // grade = max(old, new): a pre-filled higher grade stays, and a
        // pre-filled NOISY elsewhere is kept (the pass only raises).
        let d = graded(&s, 8.0, 0.0, damage::SEVERE);
        assert!(d.iter().all(|&g| g == damage::SEVERE));
        let d = graded(&s, 8.0, 0.0, damage::NOISY);
        assert!(d.iter().all(|&g| g == damage::NOISY));
    }

    #[test]
    fn hp_click_tier_splits_strong_deviations() {
        // thr 8, click 24. An impulse of 25 (d = 13.75 at the peak) grades
        // the peak and its mirror NOISY; an impulse of 40 (d = 30) grades
        // them CLICK. The tier never lowers a higher prefill.
        let mut s = vec![50.0f32; 64];
        s[32] = 75.0;
        let d = graded(&s, 8.0, 24.0, 0);
        assert_eq!(d[32], damage::NOISY);
        assert_eq!(d[36], damage::NOISY);
        assert!(d.iter().enumerate().all(|(k, &g)| g == 0 || k == 32 || k == 36));
        let mut s = vec![50.0f32; 64];
        s[32] = 90.0;
        let d = graded(&s, 8.0, 24.0, 0);
        assert_eq!(d[32], damage::CLICK);
        assert_eq!(d[36], damage::CLICK);
        let d = graded(&s, 8.0, 24.0, damage::SEVERE);
        assert!(d.iter().all(|&g| g == damage::SEVERE));
    }

    #[test]
    fn hp_nulls_the_fsc_subcarrier() {
        // A pure subcarrier at 4x fsc sampling is exactly 0.25 cycles/sample
        // (period 4 samples): the delay-4 comb nulls it at any phase, so the
        // line grades clean everywhere even though the deviation from the box
        // mean alone would carry the full amplitude (200 > click 64). The box
        // window slides at the line ends instead of clamping, so the null
        // holds across the whole line, porch included.
        let s: Vec<f32> = (0..64)
            .map(|k| 50.0 + 200.0 * (2.0 * std::f32::consts::PI * k as f32 / 4.0).sin())
            .collect();
        let d = graded(&s, 32.0, 64.0, 0);
        assert!(d.iter().all(|&g| g == 0), "subcarrier leaked into the grade");
        // A phase-shifted subcarrier (a different colour phase) too.
        let s: Vec<f32> = (0..64)
            .map(|k| 50.0 + 200.0 * (2.0 * std::f32::consts::PI * (k as f32 + 1.0) / 4.0).sin())
            .collect();
        let d = graded(&s, 32.0, 64.0, 0);
        assert!(d.iter().all(|&g| g == 0), "phase-shifted subcarrier leaked");
    }

    #[test]
    fn hp_notch443_nulls_the_pal_subcarrier() {
        // The 4.43 MHz PAL subcarrier is 0.3091 cycles/px at the decode rate;
        // the delay-4 comb nulls 0.25 only, so a line carrying the tone flags
        // without the notch (the comb passes it at ~1.35x its amplitude) and
        // grades clean with it on. In production the notch state carries across
        // lines, so the ring a cold state shows is confined to the line start.
        assert!(!SyncConfig::default().hp_notch_443, "the notch defaults off");
        let w = 2.0 * std::f32::consts::PI * 0.3091;
        let s: Vec<f32> = (0..512)
            .map(|k| 50.0 + 100.0 * (w * k as f32).sin())
            .collect();
        let off = graded(&s, 32.0, 64.0, 0);
        assert!(off.iter().any(|&g| g != 0), "the 4.43 tone should flag without the notch");
        let mut nz = Notch443::new();
        let mut dmg = vec![0u8; s.len()];
        grade_hp(&mut dmg, &s, 32.0, 64.0, Some(&mut nz));
        assert!(dmg[32..].iter().all(|&g| g == 0), "the notch leaked");
        // A phase-shifted tone too: the zeros are a conjugate pair on the unit
        // circle, so any phase nulls.
        let s: Vec<f32> = (0..512)
            .map(|k| 50.0 + 100.0 * (w * (k as f32 + 0.37)).sin())
            .collect();
        let mut nz = Notch443::new();
        let mut dmg = vec![0u8; s.len()];
        grade_hp(&mut dmg, &s, 32.0, 64.0, Some(&mut nz));
        assert!(dmg[32..].iter().all(|&g| g == 0), "phase-shifted tone leaked");
    }

    #[test]
    fn hp_isolated_impulse_still_reaches_click() {
        // An isolated impulse of the same amplitude as the subcarrier test:
        // the comb passes it through at full size (the impulse sits in
        // exactly one of the two box windows), marked CLICK at k and at its
        // mirror k + 4, with NOISY on the neighbours whose window straddles
        // it.
        let mut s = vec![50.0f32; 64];
        s[32] = 250.0;
        let d = graded(&s, 32.0, 64.0, 0);
        assert_eq!(d[32], damage::CLICK);
        assert_eq!(d[36], damage::CLICK);
        for k in 0..64 {
            assert_eq!(d[k] != 0, (31..39).contains(&k), "sample {k}");
        }
    }

    #[test]
    fn hp_step_edge_stays_at_noisy() {
        // An OSD-like hard step (flat 50 -> 150): the comb raises the peak
        // deviation to 0.5A, but under thr 32 / click 64 an edge of
        // amplitude 100 grades NOISY, never CLICK.
        let mut s = vec![50.0f32; 64];
        for x in s.iter_mut().skip(32) {
            *x += 100.0;
        }
        let d = graded(&s, 32.0, 64.0, 0);
        assert!(d.iter().all(|&g| g <= damage::NOISY));
        assert!(d.iter().any(|&g| g == damage::NOISY));
    }
}

#[cfg(test)]
mod fm_tests {
    use super::grade_fm;
    use openvrx_core::damage;

    fn graded(samples: &[f32], thr: f32, click_thr: f32, prefill: u8) -> Vec<u8> {
        let mut dmg = vec![prefill; samples.len()];
        grade_fm(&mut dmg, samples, thr, click_thr);
        dmg
    }

    #[test]
    fn fm_leaves_a_flat_line_and_a_smooth_ramp_alone() {
        let flat = vec![50.0f32; 64];
        assert!(graded(&flat, 8.0, 0.0, 0).iter().all(|&g| g == 0));
        // A linear ramp: the 3-sample mean of a ramp is the ramp itself, so
        // the residual is 0 everywhere, the windows sliding at the line ends
        // included.
        let ramp: Vec<f32> = (0..64).map(|k| k as f32).collect();
        assert!(graded(&ramp, 8.0, 0.0, 0).iter().all(|&g| g == 0));
    }

    #[test]
    fn fm_marks_an_impulse_and_the_tiers_split() {
        // An impulse of 45 on a flat 50 line: the peak sees r = 30 (the
        // window mean absorbs a third of it) and the two neighbours whose
        // window straddles the impulse see r = -15, so the mark spreads over
        // 31..33 with thr 8.
        let mut s = vec![50.0f32; 64];
        s[32] = 95.0;
        let d = graded(&s, 8.0, 0.0, 0);
        assert_eq!(d[32], damage::NOISY);
        assert!(d.iter().enumerate().all(|(k, &g)| g == 0 || (31..34).contains(&k)));
        // thr 8, click 24: the peak (r = 30) grades CLICK, the neighbours
        // (r = 15) NOISY; the tier never lowers a higher prefill.
        let d = graded(&s, 8.0, 24.0, 0);
        assert_eq!(d[32], damage::CLICK);
        assert_eq!(d[31], damage::NOISY);
        assert_eq!(d[33], damage::NOISY);
        let d = graded(&s, 8.0, 24.0, damage::SEVERE);
        assert!(d.iter().all(|&g| g == damage::SEVERE));
    }

    #[test]
    fn fm_grading_takes_the_max_at_the_line_ends() {
        let mut s = vec![50.0f32; 64];
        s[0] = 500.0; // impulse at the very first sample: the window slides to x[0..3)
        s[63] = -500.0;
        let d = graded(&s, 8.0, 0.0, 0);
        assert_eq!(d[0], damage::NOISY);
        assert_eq!(d[63], damage::NOISY);
        let d = graded(&s, 8.0, 0.0, damage::NOISY);
        assert!(d.iter().all(|&g| g == damage::NOISY));
    }

    #[test]
    fn fm_keeps_no_comb_so_the_subcarrier_passes() {
        // Unlike grade_hp, grade_fm keeps no delay-4 comb: a pure subcarrier
        // at 4x fsc sampling (period 4 samples) passes at 2/3 of its
        // amplitude (thr 32, click 64, amplitude 200: the peaks see r =
        // 133): the threshold is what separates noise from picture, not the
        // comb. This is the documented difference from the high-pass grade.
        let s: Vec<f32> = (0..64)
            .map(|k| 50.0 + 200.0 * (2.0 * std::f32::consts::PI * k as f32 / 4.0).sin())
            .collect();
        let d = graded(&s, 32.0, 64.0, 0);
        assert!(d.iter().any(|&g| g != 0), "the subcarrier should pass grade_fm");
    }
}

#[cfg(test)]
mod relock_tests {
    use super::*;

    /// Lines (us) through `moved_to` as the tracker calls it: how often it moves.
    fn moves(lines: impl Iterator<Item = (Option<f64>, bool)>) -> usize {
        let cfg = SyncConfig::default();
        let (few, votes) = (cfg.relock_pulses as usize, cfg.relock_pulses_weak as usize);
        let mut hist = VecDeque::new();
        let mut n = 0;
        for l in lines {
            hist.push_back(l);
            while hist.len() > 2 * votes {
                hist.pop_front();
            }
            if moved_to(&hist, (few, votes), 0.5).is_some() {
                hist.clear();
                n += 1;
            }
        }
        n
    }

    #[test]
    fn noise_pulses_do_not_move_the_line() {
        // What a deep fade gives: no usable pulse on a third of the lines, the
        // others anywhere in the search window around the right place.
        let mut rng = crate::testsig::Rng::new(3);
        let mut noise = |strong| -> Vec<(Option<f64>, bool)> {
            (0..100_000)
                .map(|_| {
                    let x = 63.5 + 3.2 * (rng.uniform() - 0.5);
                    ((rng.uniform() > 0.33 && (x - 63.5).abs() > 0.4).then_some(x), strong)
                })
                .collect()
        };
        let (weak, strong) = (noise(false), noise(true));
        assert!(moves(strong.into_iter()) > 100, "three pulses in a row agree often enough in noise");
        let n = moves(weak.into_iter());
        assert!(n < 10, "{n} moves in 100000 lines of noise");
        // A real move: three strong lines, or weak ones that miss half their pulses.
        assert_eq!(moves([(Some(20.0), true); 3].into_iter()), 1);
        assert_eq!(moves([(Some(20.0), false); 11].into_iter()), 0);
        assert_eq!(moves((0..24).map(|k| ((k % 2 == 1).then_some(20.0), false))), 1);
    }
}

#[cfg(test)]
mod color_tests {
    use crate::testsig::{Picture, SigGen, SigSpec};
    use crate::{RxDsp, RxDspConfig};
    use openvrx_core::{dtype, LineFlags, LineRecord};

    /// Runs `spec` through the chain and collects the line records.
    fn lines_for(spec: SigSpec, samples: usize) -> Vec<LineRecord> {
        let mut gen = SigGen::new(spec.clone());
        let mut dsp = RxDsp::new(
            0,
            RxDspConfig {
                sample_format: spec.sample_format.clone(),
                ..RxDspConfig::default()
            },
        );
        let mut lines = Vec::new();
        let mut done = 0;
        while done < samples {
            let n = 20_000.min(samples - done);
            let c = gen.next(n);
            dsp.push_bytes(&c.bytes, 0, &mut lines);
            done += n;
        }
        lines
    }

    /// (lines that fired COLOR, active lines): active picture lines are the
    /// ones without the VBI flag; only they carry a burst.
    fn color_fires(lines: &[LineRecord]) -> (usize, usize) {
        let active: Vec<&LineRecord> = lines
            .iter()
            .filter(|l| !l.quality.flags.contains(LineFlags::VBI))
            .collect();
        let fired = active.iter().filter(|l| l.quality.types & dtype::COLOR != 0).count();
        (fired, active.len())
    }

    #[test]
    fn color_bit_tracks_the_burst_only() {
        let spec = SigSpec {
            picture: Picture::Flat(50.0),
            burst: true,
            cn_db: Some(20.0),
            ..SigSpec::default()
        };
        let (fired, n) = color_fires(&lines_for(spec.clone(), 300_000));
        assert!(n > 50, "only {n} active lines");
        assert_eq!(fired, 0, "{fired} of {n} clean lines fired COLOR");
        // Burst removed: the burst window holds only blanking noise, the test
        // fires, and only on the active lines (the gate).
        let spec = SigSpec { burst: false, ..spec };
        let (fired, n) = color_fires(&lines_for(spec, 300_000));
        assert!(2 * fired > n, "only {fired} of {n} lines fired COLOR with the burst removed");
    }
}

/// Whether `d` lines are a whole number of fields of the standard.
fn whole_fields(d: u64, lines_per_field: [u16; 2]) -> bool {
    let [a, b] = lines_per_field.map(u64::from);
    let rest = d % (a + b);
    d > 0 && (rest == 0 || rest == a || rest == b)
}

#[cfg(test)]
mod vsync_tests {
    use super::*;
    use crate::testsig::{SigGen, SigSpec};
    use crate::{RxDsp, RxDspConfig};

    #[test]
    fn only_whole_fields_fit_the_standard() {
        let ntsc = VideoStandard::Ntsc.params().lines_per_field;
        for d in [262, 263, 525, 787, 788, 1050, 1312, 1575] {
            assert!(whole_fields(d, ntsc), "{d}");
        }
        for d in [0, 1, 261, 264, 312, 313, 524, 526, 625, 937] {
            assert!(!whole_fields(d, ntsc), "{d}");
        }
    }

    /// A fade over every second vertical sync, many times in a row, does not
    /// cost the lock: no line is missing.
    #[test]
    fn hidden_vertical_syncs_do_not_end_the_lock() {
        let spec = SigSpec { cn_db: Some(20.0), ..SigSpec::default() };
        let mut gen = SigGen::new(spec.clone());
        let mut dsp = RxDsp::new(0, RxDspConfig { sample_format: spec.sample_format.clone(), ..RxDspConfig::default() });
        let (line, mut lines) = (gen.line_samples(), Vec::new());
        let n = line as usize;
        for k in 0..12 * 525 {
            let at = k as f64 * n as f64 / line;
            let hidden = at > 1050.0 && (258.0..274.0).contains(&(at % 525.0));
            gen.set_cn(Some(if hidden { -25.0 } else { 20.0 }));
            let c = gen.next(n);
            dsp.push_bytes(&c.bytes, 0, &mut lines);
        }
        assert!(lines.len() > 11 * 525, "only {} lines", lines.len());
        let hole = lines.windows(2).skip(525).map(|w| (w[1].src_position - w[0].src_position) / line).fold(0.0, f64::max);
        assert!(hole < 1.5, "{hole:.1} lines without a picture");
    }
}
