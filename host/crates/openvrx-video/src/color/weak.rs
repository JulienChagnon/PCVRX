// SPDX-License-Identifier: GPL-3.0-or-later
//! Colour for weak NTSC signals, from [`WeakColour`] lines.
//!
//! On a weak signal the composite has lost its subcarrier to the receiver's
//! filters and the burst decoder rightly goes grey. These lines carry the
//! colour read from the I/Q instead: noisy, but unbiased down to a C/N of
//! about -3 dB. Three things make a picture of it:
//!
//! 1. One reference for all lines. The camera's subcarrier comes from a
//!    crystal and the values are in the receiver's own time, so one phase and
//!    one frequency error hold for minutes. A Kalman filter reads them from
//!    groups of 16 bursts; line timing errors do not enter. On the air
//!    echoes turn the subcarrier against the carrier as well, by up to 60
//!    degrees within a few ms around a signal dip, burst and picture alike:
//!    a second, fast filter follows that line by line and returns to the slow
//!    phase where there is nothing to read.
//! 2. Smoothing by the noise, which follows from the C/N (2 / CNR of the
//!    burst's power, less if the bursts show less): wider when weaker, lines
//!    weighted by what is left of the signal in them. The C/N of one line is
//!    a rough reading, so the mean over its neighbours counts. By that the
//!    colour can be used down to about -10 dB.
//! 3. An average over about four fields that a change of colour resets, point
//!    by point, or everywhere at a cut. A line with no signal adds nothing:
//!    the last colour stays and fades within about a quarter of a second,
//!    also when the reference itself is lost.
//!
//! What is left is scaled down where it is not above its own noise, so grey
//! areas stay grey. Not down to nothing: a pale colour that single points
//! cannot show still stands out in a wide average, and without it a tinted
//! wall came out as patches of colour on grey.

use super::Kernel;
use crate::util::{smoothstep, wrap_pi};
use openvrx_core::quality::dtype;
use openvrx_core::{Field, Frame, LineFlags, VideoStandard, WeakColour};
use std::f64::consts::TAU;
use std::ops::Range;

/// Compiles a kernel twice, for the baseline CPU and for AVX2 + FMA, and
/// picks at run time (as `dispatch!` does in the receiver crate).
macro_rules! fast {
    ($(#[$m:meta])* fn $name:ident($($a:ident : $t:ty),* $(,)?) $(-> $r:ty)? $body:block) => {
        $(#[$m])*
        fn $name($($a: $t),*) $(-> $r)? {
            #[inline(always)]
            fn inner($($a: $t),*) $(-> $r)? $body
            #[cfg(target_arch = "x86_64")]
            {
                #[target_feature(enable = "avx2,fma")]
                unsafe fn avx($($a: $t),*) $(-> $r)? {
                    inner($($a),*)
                }
                if crate::util::has_avx2() {
                    // SAFETY: the CPU supports AVX2 and FMA (checked above).
                    return unsafe { avx($($a),*) };
                }
            }
            inner($($a),*)
        }
    };
}

const P: usize = WeakColour::POINTS;
/// Samples kept beyond the outer points (for the chroma delay), and in all.
const EDGE: usize = 8;
const WIDE: usize = WeakColour::STEP * (P - 1) + 2 * EDGE;
/// Lines looked ahead (and back) by the vertical smoothing.
const REACH: usize = 8;
/// Length of an NTSC line (s), the only standard with this colour.
const LINE_S: f64 = 1.0 / 15_734.264;
/// Bursts per phase reading.
const GROUP: u32 = 16;
/// C/N (dB) up to which this colour is shown alone, and from which the
/// composite's is.
const FADE_DB: (f32, f32) = (17.0, 20.0);
/// Change of the colour per field the average allows for (burst = 1, squared).
const DRIFT: f32 = 0.005;
/// Phase turned by echoes: variance (rad^2) and how fast it forgets (s).
const ECHO: f64 = 0.06;
const ECHO_S: f64 = 0.02;
/// Frequency error (Hz) that is too much for the slow phase to be of use.
const DRIFT_HZ: f64 = 10.0;
/// A line this far (dB) below the usual C/N is in a dip, and the least
/// variance (rad^2) of the echoes' phase there.
const DIP_DB: f64 = 12.0;
const DIP_VAR: f64 = 0.5;
/// Share of a turn against the average that is taken back. With much more the
/// average would hold itself up and drift off.
const TAKEN_BACK: f32 = 0.75;
/// Blocks of a line's brightness, and samples in one: whole periods of the
/// subcarrier, so the colour is not in it.
const BLOCKS: usize = 11;
const BLOCK: usize = 64;
/// Change of that brightness (IRE) from one field to the next up to which it
/// is the same picture, and from which it is another one.
const STILL_IRE: (f32, f32) = (5.0, 12.0);
/// Swing of the lines' C/N (dB) from which that begins, and is in full use.
const SWING_DB: (f32, f32) = (1.0, 2.5);
/// The C/N reading of a line (dB) cannot go lower: it found no carrier.
const NO_CARRIER_DB: f32 = -9.95;
/// Time constant (lines) of the mean of the C/N ratio, and the least mean at
/// which a line still counts.
const NEAR: f32 = 5.0;
const DEAD: f32 = 0.05;
/// Distance from the average (squared, in noise powers) from which a point
/// is taken for another colour: in a new picture, and in one that has stayed
/// for ten fields.
const FAR: (f32, f32) = (6.0, 12.0);
/// C/N ratio below which the noise grows no further: signal and noise are
/// both taken relative to what is received in all.
const NOISE_FLOOR: f64 = 0.075;
/// Trust in the reference from which its colour is used, and in full.
const TRUST: (f32, f32) = (7.0, 10.0);
/// Lines (about) for which the last trusted colour may stay without a
/// reference. It has faded long before.
const HOLD_LINES: f32 = 5000.0;
/// Cells of the wide average: rows and points in one, and cells in a row.
const TALL: usize = 16;
const ACROSS: usize = 8;
const CELLS: usize = P / ACROSS;
/// Colour (burst = 1) from which a point hardly counts as pale.
const PALE: f32 = 0.25;
/// Points a full cell and its neighbours have (weighted), how many readings
/// of their own those are worth (they are smoothed already), and the least
/// error (burst = 1) of the average: echoes shift the colour of whole areas.
const FULL: f32 = (16 * TALL * ACROSS) as f32;
const OWN: f32 = 6.0;
const SHIFT: f32 = 0.02;
/// Variance of the points from which that average fades, and is gone.
const STALE: (f32, f32) = (0.05, 0.2);

/// Share of the colour the receiver still delivers at a C/N ratio: the
/// carrier it is read against drowns in noise as well. (Measured on flights;
/// a mean over a few lines is rough, so it never goes to nothing.)
fn left(cnr: f64) -> f64 {
    0.35 + 0.65 / (1.0 + (0.12 / cnr.max(1e-3)).powi(4))
}

/// Burst phase and frequency error in the receiver's time.
#[derive(Clone, Debug)]
struct Reference {
    phase: f64,
    /// rad/s.
    freq: f64,
    p: [f64; 3],
    /// What echoes add to the phase now, and its variance.
    echo: f64,
    echo_var: f64,
    locked: bool,
    last_t: f64,
    /// Bursts of the group, weighted by their C/N, and the weights.
    sum: [f64; 2],
    weight: f64,
    n: u32,
    /// Acquisition: turn from group to group.
    prev: [f64; 2],
    turn: [f64; 2],
    turn_abs: f64,
    groups: u32,
    /// The last group against the phase, the mean turn from one group to the
    /// next (about 100 of them) and its largest possible size: what is left
    /// of the frequency error. Groups for which that has been too much.
    before: [f64; 2],
    drift: [f64; 2],
    drift_abs: f64,
    drifting: u32,
    /// Mean power of a burst reading, noise included.
    power: f64,
    /// Mean in-phase burst and the power of what is left per line.
    amp: f64,
    noise: f64,
    /// That power times the line's C/N, and the C/N (dB) over some fields.
    excess: f64,
    usual_db: f64,
    /// Mean distance of the lines' C/N (dB) from it: a signal that comes and
    /// goes has echoes, one from a cable or close by does not.
    swing_db: f64,
    /// Sums over the bursts since the lock, each counted by what it can tell
    /// and forgotten the same way, so a fade does not wipe out what the
    /// strong lines said: expected share, in-phase part, its variance.
    seen: [f64; 3],
}

impl Reference {
    fn new() -> Reference {
        Reference {
            phase: 0.0,
            freq: 0.0,
            p: [10.0, 0.0, 0.0],
            echo: 0.0,
            echo_var: 0.0,
            locked: false,
            last_t: f64::NAN,
            sum: [0.0; 2],
            weight: 0.0,
            n: 0,
            prev: [0.0; 2],
            turn: [0.0; 2],
            turn_abs: 0.0,
            groups: 0,
            before: [0.0; 2],
            drift: [0.0; 2],
            drift_abs: 0.0,
            drifting: 0,
            power: 0.0,
            amp: 0.0,
            noise: 0.0,
            excess: 0.0,
            usual_db: f64::NAN,
            swing_db: 0.0,
            seen: [0.0; 3],
        }
    }

    /// Phase of the burst at the last line's time, echoes included.
    fn now(&self) -> f64 {
        self.phase + self.echo
    }

    /// One line's burst at time `t`, received at the C/N `cnr` (ratio, mean
    /// of the lines around) and `db` (this line alone); the phase then holds
    /// for `t`.
    fn step(&mut self, t: f64, burst: [f32; 2], cnr: f64, db: f64) {
        let dt = t - self.last_t;
        if !(0.0..0.5).contains(&dt) {
            // First line, a long gap or a restarted clock.
            *self = Reference::new();
            self.last_t = t;
            return;
        }
        self.last_t = t;
        self.phase = wrap_pi(self.phase + self.freq * dt);
        // Drift of the two crystals against each other.
        self.p[0] += 2.0 * dt * self.p[1] + dt * dt * self.p[2] + 0.05 * dt;
        self.p[1] += dt * self.p[2];
        self.p[2] += 4.0 * dt;
        let (s, c) = self.phase.sin_cos();
        let (x, y) = (burst[0] as f64, burst[1] as f64);
        let (re, im) = (x * c + y * s, y * c - x * s);
        self.sum[0] += cnr * re;
        self.sum[1] += cnr * im;
        self.weight += cnr;
        self.n += 1;
        // The same against the phase with echoes, as predicted for this line.
        let keep = (-dt / ECHO_S).exp();
        self.echo *= keep;
        self.echo_var = self.echo_var * keep * keep + ECHO * (1.0 - keep * keep);
        let (s2, c2) = self.echo.sin_cos();
        let (re, im) = (re * c2 + im * s2, im * c2 - re * s2);
        self.power += (x * x + y * y - self.power) / 200.0;
        let left = left(cnr);
        let d = re - self.amp * left;
        let off = d * d + im * im;
        self.noise += (off - self.noise) / 200.0;
        self.excess += (off * cnr - self.excess) / 200.0;
        // 200 good lines are remembered, or more weak ones, but not for
        // longer than a few seconds.
        let tells = cnr.min(1.0) * left;
        let keep = (1.0 - tells / 200.0 - dt / 4.0).max(0.0);
        self.seen[0] = keep * self.seen[0] + tells * left;
        self.seen[1] = keep * self.seen[1] + tells * re;
        self.seen[2] = keep * keep * self.seen[2] + tells * tells * off;
        if self.seen[0] > 20.0 {
            self.amp = self.seen[1] / self.seen[0];
        }
        // Around a dip far below the usual C/N the echoes can turn the phase
        // by any amount within a few lines: what it was says little then.
        if self.usual_db.is_nan() {
            self.usual_db = db;
        }
        self.usual_db += (db - self.usual_db) / 2000.0;
        self.swing_db += ((db - self.usual_db).abs() - self.swing_db) / 4000.0;
        if db < self.usual_db - DIP_DB {
            self.echo_var = self.echo_var.max(DIP_VAR);
        }
        if self.locked {
            let amp = self.amp.max(1e-4) * left;
            // Not better than the bursts have been lately for their C/N: a
            // camera without colour has no burst at any. (For their C/N: the
            // noise of a dip would hold it back for a field after the dip.)
            let r = (self.excess / (8.0 * amp * amp)).max(self.quiet()) / cnr.max(NOISE_FLOOR) + 0.002;
            // Past a quarter turn the sine falls again: full size there.
            let e = if re > 0.0 { im } else { re.hypot(im).copysign(im) } / amp;
            let k = self.echo_var / (self.echo_var + r);
            // Wrapped: it returns to the slow phase the short way round. A
            // whole turn picked up in a dip would pull the colour off for good.
            self.echo = wrap_pi(self.echo + k * e.clamp(-1.5, 1.5));
            self.echo_var *= 1.0 - k;
        }
        if self.n == GROUP {
            self.group(c, s);
        }
    }

    fn group(&mut self, c: f64, s: f64) {
        let g = 1.0 / self.weight.max(1e-9);
        let (a, b) = (self.sum[0] * g, self.sum[1] * g);
        self.sum = [0.0; 2];
        self.weight = 0.0;
        self.n = 0;
        // Back against the ideal subcarrier for the turn between groups.
        let m = [a * c - b * s, a * s + b * c];
        let turn = [m[0] * self.prev[0] + m[1] * self.prev[1], m[1] * self.prev[0] - m[0] * self.prev[1]];
        let size = m[0].hypot(m[1]) * self.prev[0].hypot(self.prev[1]);
        self.prev = m;
        for k in 0..2 {
            self.turn[k] = 0.94 * self.turn[k] + turn[k];
        }
        self.turn_abs = 0.94 * self.turn_abs + size;
        self.groups += 1;
        // Steady turn while the lock has nothing: it is on the wrong phase.
        let steady = self.turn[0].hypot(self.turn[1]) / self.turn_abs.max(1e-30);
        if self.locked && self.groups > 32 && steady > 0.75 && self.trust() < 3.0 {
            self.locked = false;
        }
        if !self.locked {
            if self.groups > 12 && steady > 0.55 {
                // (Not by the last line's own distance: that one may have the
                // vertical blanking before it.)
                self.freq = self.turn[1].atan2(self.turn[0]) / (GROUP as f64 * LINE_S);
                self.phase = m[1].atan2(m[0]);
                self.p = [1.0, 0.0, (TAU * 25.0).powi(2)];
                self.echo = 0.0;
                self.echo_var = ECHO;
                self.locked = true;
                self.groups = 0;
                self.amp = m[0].hypot(m[1]);
                self.noise = self.power;
                self.seen = [0.0; 3];
                self.before = [0.0; 2];
                (self.drift, self.drift_abs, self.drifting) = ([0.0; 2], 0.0, 0);
            }
            return;
        }
        // Echoes last for many groups, so once the lock has settled (about a
        // second) a group says little about the camera's own phase.
        let echoes = 2.0 * (self.groups as f64 / 1000.0).min(1.0);
        let r = g.max(self.noise / (8.0 * GROUP as f64) / (self.amp * self.amp).max(1e-9)).clamp(1e-4, 1e3) + echoes;
        let e = b.atan2(a);
        let (k0, k1) = (self.p[0] / (self.p[0] + r), self.p[1] / (self.p[0] + r));
        self.phase = wrap_pi(self.phase + k0 * e);
        // The sum of the two stays.
        self.echo = wrap_pi(self.echo - k0 * e);
        self.freq = (self.freq + k1 * e).clamp(-3200.0, 3200.0);
        self.p[2] -= k1 * self.p[1];
        self.p[1] *= 1.0 - k0;
        self.p[0] *= 1.0 - k0;
        self.watch(a, b, k0 * e, (1.0 / (g * GROUP as f64)).min(1.0));
    }

    /// Looks for a wrong frequency: a lock made in noise, or another camera
    /// after the first. The phase of the echoes then follows the steady turn,
    /// a little behind, so the bursts look right and the hue was wrong for
    /// good. `a`, `b`: the group against the phase as it was before `moved`,
    /// `share`: how much of it was received. Echoes turn the bursts to and
    /// fro, which leaves nothing over a hundred groups.
    fn watch(&mut self, a: f64, b: f64, moved: f64, share: f64) {
        let (s, c) = moved.sin_cos();
        let v = [share * (a * c + b * s), share * (b * c - a * s)];
        let last = std::mem::replace(&mut self.before, v);
        // (Against the group as it came, so what the phase moved is no turn.)
        let now = [share * a, share * b];
        self.drift[0] = 0.99 * self.drift[0] + now[0] * last[0] + now[1] * last[1];
        self.drift[1] = 0.99 * self.drift[1] + now[1] * last[0] - now[0] * last[1];
        self.drift_abs = 0.99 * self.drift_abs + now[0].hypot(now[1]) * last[0].hypot(last[1]);
        let steady = self.drift[0].hypot(self.drift[1]) > 0.5 * self.drift_abs;
        let off = self.drift[1].atan2(self.drift[0]) / (GROUP as f64 * LINE_S);
        self.drifting = if steady && off.abs() > TAU * DRIFT_HZ { self.drifting + 1 } else { 0 };
        if self.drifting >= 100 {
            // As after a new lock, from the phase the bursts have now.
            self.freq = (self.freq + off).clamp(-3200.0, 3200.0);
            self.phase = self.now();
            self.p = [1.0, 0.0, (TAU * 25.0).powi(2)];
            self.echo = 0.0;
            self.echo_var = ECHO;
            self.groups = 0;
            (self.drift, self.drift_abs, self.drifting) = ([0.0; 2], 0.0, 0);
        }
    }

    /// Mean burst in standard deviations of that mean. The lock has to prove
    /// itself on the 200 lines after the ones it was made from.
    fn trust(&self) -> f64 {
        if !self.locked || self.groups * GROUP < 200 {
            return 0.0;
        }
        self.seen[1].max(0.0) / (2.0 * self.seen[2] + 1e-12).sqrt()
    }

    /// Noise of the bursts against 2 / CNR of their power (at most 1). A
    /// transmitter with a larger swing has less of it at the same C/N.
    fn quiet(&self) -> f64 {
        (self.excess / (2.0 * self.amp * self.amp).max(1e-9)).clamp(0.3, 1.0)
    }
}

/// One row of complex points.
#[derive(Clone)]
struct Row {
    re: [f32; P],
    im: [f32; P],
}

const EMPTY: Row = Row { re: [0.0; P], im: [0.0; P] };

pub(crate) struct Weak {
    reference: Reference,
    /// Smoothed C/N (dB), and the smoothing kernels for it.
    cn: f32,
    kernel_cn: f32,
    kernel: ([f32; 9], [f32; 9]),
    /// Mean C/N ratio of the last lines.
    near: f32,
    /// How far the reference was trusted lately.
    held: f32,
    /// Lines of the field: colour against the reference (burst = 1), smoothed
    /// along the line; weight of each (1 / its noise), 0 = missing.
    line: Vec<Row>,
    ratio: Vec<f32>,
    noise: Vec<f32>,
    done: usize,
    /// Running average over the fields, and its variance.
    mean: Vec<Row>,
    var: Vec<[f32; P]>,
    /// Share of points that changed over the last rows.
    changed: f32,
    /// New rows against the average over the last rows: product (re, im) and
    /// the power of both without their noise.
    turned: Vec<[f32; 4]>,
    /// Fields in the average.
    age: Vec<f32>,
    pale: Pale,
    /// Lines with a reference to read their colour by.
    known: Vec<bool>,
    /// Brightness (IRE) of blocks of each line, now and when the line last
    /// came (NaN: not yet).
    luma: Vec<[f32; BLOCKS]>,
    luma_before: Vec<[f32; BLOCKS]>,
    seq: u64,
    /// Finished rows: what to show and how much of it (0 = composite colour).
    shown: Vec<Row>,
    weight: Vec<f32>,
    ready: usize,
    on: bool,
    /// Grid samples from point 0 to the picture's first sample, and the scale
    /// of U, V with the controls.
    first: f32,
    scale: f32,
    turn: [f32; 2],
}

fast! {
    /// A row `x` with noise power `nv` against the average at the same place:
    /// product (re, im) and the power of both without their noise, all
    /// weighted by the noise.
    fn compare(x: &Row, nv: f32, mean: &Row, var: &[f32; P]) -> [f32; 4] {
        let mut s = [[0.0f32; 8]; 4];
        for b in 0..P / 8 {
            for l in 0..8 {
                let i = 8 * b + l;
                let on = if var[i] < 0.2 { 1.0 } else { 0.0 };
                let (p, q, c, d) = (x.re[i], x.im[i], mean.re[i], mean.im[i]);
                s[0][l] += on * (p * c + q * d);
                s[1][l] += on * (q * c - p * d);
                s[2][l] += on * (p * p + q * q - nv);
                s[3][l] += on * (c * c + d * d - var[i]);
            }
        }
        s.map(|s| s.iter().sum::<f32>() / (nv + 0.02))
    }
}

impl Weak {
    pub(super) fn new() -> Weak {
        Weak {
            reference: Reference::new(),
            cn: f32::NAN,
            kernel_cn: f32::NAN,
            kernel: Default::default(),
            near: 1.0,
            held: 0.0,
            line: Vec::new(),
            ratio: Vec::new(),
            noise: Vec::new(),
            done: 0,
            mean: Vec::new(),
            var: Vec::new(),
            changed: 0.0,
            turned: Vec::new(),
            age: Vec::new(),
            pale: Pale::default(),
            known: Vec::new(),
            luma: Vec::new(),
            luma_before: Vec::new(),
            seq: 0,
            shown: Vec::new(),
            weight: Vec::new(),
            ready: 0,
            on: false,
            first: 0.0,
            scale: 0.0,
            turn: [1.0, 0.0],
        }
    }

    pub(super) fn reset(&mut self) {
        *self = Weak::new();
    }

    pub(super) fn begin(&mut self, seq: u64, lines: usize) {
        if self.mean.len() != lines {
            self.line = vec![EMPTY; lines];
            self.mean = vec![EMPTY; lines];
            self.var = vec![[1.0; P]; lines];
            self.shown = vec![EMPTY; lines];
            self.ratio = vec![0.0; lines];
            self.noise = vec![0.0; lines];
            self.weight = vec![0.0; lines];
            self.age = vec![0.0; lines];
            self.known = vec![false; lines];
            self.luma = vec![[f32::NAN; BLOCKS]; lines];
            self.luma_before = self.luma.clone();
        }
        // Fields that never came: the average is older than one field.
        let missed = seq.wrapping_sub(self.seq).min(64) as f32 - 1.0;
        if missed > 0.0 {
            for v in self.var.iter_mut().flatten() {
                *v = (*v + 4.0 * DRIFT * missed).min(1.0);
            }
        }
        self.seq = seq;
        for (b, l) in self.luma_before.iter_mut().zip(&mut self.luma) {
            if l[0].is_finite() {
                *b = std::mem::replace(l, [f32::NAN; BLOCKS]);
            }
        }
        // Lines that never come have nothing: not what the last field had.
        self.ratio.fill(0.0);
        self.weight.fill(0.0);
        self.known.fill(false);
        self.pale.finish(lines);
        self.turned.clear();
        self.turned.resize(lines, [0.0; 4]);
        self.done = 0;
        self.ready = 0;
        self.on = false;
    }

    /// Takes line `n` of the field, in line order.
    pub(super) fn step(&mut self, field: &Field, n: usize, first: usize, k: &Kernel) {
        if n < first || n >= first + self.line.len() || field.standard != VideoStandard::Ntsc {
            return;
        }
        let j = n - first;
        self.on = true;
        self.done = j + 1;
        self.first = k.active.start as f32 - k.chroma_delay - WeakColour::FIRST as f32;
        self.scale = k.p.burst_ire / (k.p.white_ire - k.p.black_ire);
        self.turn = [k.sat_cos, k.sat_sin];
        let q = field.quality[n];
        let w = &field.weak_colour[n];
        self.ratio[j] = 0.0;
        self.weight[j] = 0.0;
        if w.uv.len() != P || !q.cn_db.is_finite() {
            // Nothing received here: as weak as it gets, in small steps.
            if self.cn.is_finite() {
                self.cn += (-10.0 - self.cn) / 64.0;
            }
        } else {
            self.cn = if self.cn.is_finite() { self.cn + (q.cn_db - self.cn) / 64.0 } else { q.cn_db };
            let tb = w.t + WeakColour::BURST * w.dt;
            if q.flags.contains(LineFlags::SAMPLES_LOST) {
                self.reference.step(tb, w.burst, 0.01, -20.0);
            } else {
                let cnr = if q.cn_db > NO_CARRIER_DB { 10f32.powf(0.1 * q.cn_db.min(20.0)) } else { 0.0 };
                self.near += (cnr - self.near) / NEAR;
                self.ratio[j] = self.near.max(0.002);
                self.reference.step(tb, w.burst, self.ratio[j] as f64, q.cn_db as f64);
                let picture = field.line(n)[k.active.start..].chunks_exact(BLOCK);
                for (o, b) in self.luma[j].iter_mut().zip(picture) {
                    *o = b.iter().sum::<f32>() / BLOCK as f32;
                }
            }
        }
        let trust = self.reference.trust() as f32;
        let amp = self.reference.amp as f32;
        // Half the phase swing of a burst of 3 IRE at the usual deviation.
        self.known[j] = self.reference.locked;
        // Without a trusted reference the last colour is still shown, and
        // fades. Not after a new start: that is another picture.
        self.held *= if self.reference.locked { 1.0 - 1.0 / HOLD_LINES } else { 0.0 };
        if amp > 0.013 && trust > TRUST.0 {
            self.held = self.held.max(smoothstep(TRUST.0, TRUST.1, trust));
        } else {
            self.ratio[j] = 0.0;
        }
        if self.cn.is_finite() {
            self.weight[j] = (1.0 - smoothstep(FADE_DB.0, FADE_DB.1, self.cn)) * self.held;
        }
        if self.ratio[j] > 0.0 {
            let uv: &[[f32; 2]; P] = w.uv[..].try_into().expect("a full row");
            // Turn the values to the reference; it runs on along the line.
            let r = &self.reference;
            // (a few degrees, so a straight line from the middle will do).
            let step = (r.freq * w.dt * WeakColour::STEP as f64) as f32;
            let middle = WeakColour::FIRST as f64 + (WeakColour::STEP * P / 2) as f64 - WeakColour::BURST;
            let (s, c) = (r.now() + r.freq * w.dt * middle).sin_cos();
            // (Made whole again: divided by what is left of the colour.)
            let amp = amp * left(self.ratio[j] as f64) as f32;
            let (s, c) = (s as f32 / amp, c as f32 / amp);
            let mut raw = EMPTY;
            turn_back(uv, s, c, step, &mut raw);
            let taps = self.kernels().0;
            along(&taps, &raw.re, &mut self.line[j].re);
            along(&taps, &raw.im, &mut self.line[j].im);
            // Noise power of one point after it (2 / CNR is the burst's,
            // averaged over 3.4 points).
            let gain = taps[0] * taps[0] + 2.0 * taps[1..].iter().map(|t| t * t).sum::<f32>();
            let cnr = self.ratio[j] as f64;
            let noise = self.reference.quiet() * 2.0 / (cnr.max(NOISE_FLOOR) * left(cnr).powi(2));
            self.noise[j] = 3.4 * gain * noise as f32;
            self.ratio[j] = if self.near < DEAD { 0.0 } else { 1.0 / self.noise[j] };
            self.turned[j] = compare(&self.line[j], self.noise[j], &self.mean[j], &self.var[j]);
        }
    }

    /// Noise of a burst relative to its size, at the smoothed C/N.
    fn spread(&self) -> f32 {
        (2.0 * 10f32.powf(-0.1 * self.cn.clamp(-10.0, 30.0))).sqrt()
    }

    /// Smoothing along the line and across lines for the C/N, redone when it
    /// has moved by a tenth of a dB.
    fn kernels(&mut self) -> ([f32; 9], [f32; 9]) {
        if !((self.cn - self.kernel_cn).abs() < 0.1) {
            self.kernel_cn = self.cn;
            let s = self.spread();
            self.kernel = (gauss::<4>((0.7 + 1.3 * s).min(2.2)), gauss::<REACH>((1.5 + 3.0 * s).min(5.0)));
        }
        self.kernel
    }

    /// Finishes the rows whose neighbours are in (`complete`: all).
    pub(super) fn advance(&mut self, complete: bool) {
        let n = self.line.len();
        while self.on && self.ready < n {
            let j = self.ready;
            if j >= self.done && !complete {
                break;
            }
            if j >= self.done {
                self.known[j] = false;
                self.weight[j] = 0.0;
            }
            // On a strong signal it is not shown but still remembered: the next
            // field may have a dip in the same place.
            if self.known[j] {
                if j + REACH >= self.done && !complete {
                    break;
                }
                self.row(j);
            } else {
                // Out of use: what is remembered is no longer true.
                self.var[j] = [1.0; P];
                self.age[j] = 0.0;
            }
            self.ready += 1;
        }
    }

    /// How much the picture around row `j` is still that of the field before
    /// (0..1), by its brightness: echoes turn the colour, but leave that.
    fn still(&self, j: usize) -> f32 {
        let (mut diff, mut sum) = ([0.0f32; BLOCKS], 0.0f32);
        for i in j.saturating_sub(REACH)..self.done.min(j + REACH + 1) {
            if self.luma[i][0].is_finite() && self.luma_before[i][0].is_finite() {
                let w = (-0.5 * ((i as f32 - j as f32) / 4.0).powi(2)).exp();
                sum += w;
                for (d, (a, b)) in diff.iter_mut().zip(self.luma[i].iter().zip(&self.luma_before[i])) {
                    *d += w * (a - b);
                }
            }
        }
        if sum == 0.0 {
            return 0.0;
        }
        // A dip may shift the black level a little.
        let mean = (diff.iter().sum::<f32>() / BLOCKS as f32).clamp(-8.0 * sum, 8.0 * sum);
        let rms = (diff.iter().map(|d| (d - mean).powi(2)).sum::<f32>() / BLOCKS as f32).sqrt() / sum;
        1.0 - smoothstep(STILL_IRE.0, STILL_IRE.1, rms)
    }

    /// Turns the row `x` towards the average.
    ///
    /// Echoes turn the picture's colour and the burst by different angles, so
    /// around a dip the burst alone gives a wrong hue. Where the rows show the
    /// same colours as the fields before, only turned, most of the turn is
    /// taken back; the rest lets a hue that really is another one come in.
    fn align(&self, j: usize, x: &mut Row) {
        // Nothing to take back on a steady signal, from a cable or close by.
        let most = TAKEN_BACK * smoothstep(SWING_DB.0, SWING_DB.1, self.reference.swing_db as f32);
        if most == 0.0 {
            return;
        }
        let mut sum = [0.0f32; 4];
        let first = j.saturating_sub(REACH);
        for (i, t) in self.turned.iter().enumerate().take(self.done.min(j + REACH + 1)).skip(first) {
            let w = (-0.5 * ((i as f32 - j as f32) / 4.0).powi(2)).exp();
            for (o, t) in sum.iter_mut().zip(t) {
                *o += w * t;
            }
        }
        let [re, im, xx, mm] = sum;
        if mm <= 0.0 {
            return;
        }
        // (On weak rows the new power is mostly noise and says little.)
        let xx = xx.clamp(0.5 * mm, 3.0 * mm);
        let size = re.hypot(im);
        // Alike, and enough colour for an angle: its variance is about 1 / mm.
        let fit = smoothstep(0.5, 0.75, size / (xx * mm).sqrt()) * smoothstep(8.0, 30.0, mm);
        // A young average is no judge of a hue yet.
        let age = self.age[j];
        let phi = -most * fit * (age / (age + 2.0)) * im.atan2(re);
        let (sn, cs) = phi.sin_cos();
        for i in 0..P {
            let (a, b) = (x.re[i], x.im[i]);
            x.re[i] = a * cs - b * sn;
            x.im[i] = b * cs + a * sn;
        }
    }

    fn row(&mut self, j: usize) {
        let taps = self.kernels().1;
        let mut x = EMPTY;
        let (mut sum, mut power) = (0.0f32, 0.0f32);
        let first = j.saturating_sub(REACH);
        let last = (j + REACH + 1).min(self.done);
        let mut weights = [0.0f32; 2 * REACH + 1];
        for (w, i) in weights.iter_mut().zip(first..last) {
            *w = taps[i.abs_diff(j)] * self.ratio[i];
            sum += *w;
            power += *w * *w * self.noise[i];
        }
        if sum > 0.0 {
            weigh(&weights[..last - first], &self.line[first..last], &mut x);
        }
        // Variance of the smoothed row; without any signal the average runs on.
        let (gain, nv) = if sum > 0.0 { (1.0 / sum, power / (sum * sum)) } else { (0.0, 1e6) };
        let cut = smoothstep(0.25, 0.4, self.changed);
        if sum > 0.0 {
            // After a cut or a fast turn of the camera the average is of
            // another picture: it has to begin anew as a judge of hues.
            self.age[j] *= self.still(j);
            self.align(j, &mut x);
            self.age[j] = if cut > 0.5 { 0.0 } else { (self.age[j] + 1.0).min(30.0) };
        }
        // Judged against the noise a C/N can have at most: echoes in a dip
        // move the values too, and must not pass for another picture.
        let far = FAR.0 + (FAR.1 - FAR.0) * (self.age[j] / 10.0).min(1.0);
        let far = far / self.reference.quiet() as f32;
        let share = update(&x, gain, nv, cut, far, &mut self.mean[j], &mut self.var[j]);
        self.changed += (share - self.changed) / 12.0;
        // At the weakest, leftover noise is wide enough to look like
        // blotches of colour: ask for more than the noise power there. Also
        // where the bursts show little noise, as all do on the air: echoes add
        // some to the picture that the bursts know nothing of. (Asking for
        // still more makes grey walls calmer, but pale colours go too.)
        let doubt = (self.reference.quiet() as f32).powf(-0.5) + 1.5 * (1.0 - smoothstep(-1.0, 4.0, self.cn));
        gather(&self.mean[j], &self.var[j], &mut self.pale.sum[j / TALL]);
        // (Not in a new picture: the wide average is still of the last one.)
        let mut wide = EMPTY;
        self.pale.around(j, (self.age[j] / 3.0).min(1.0), &mut wide);
        shrink(&self.mean[j], &self.var[j], doubt, &wide, &mut self.shown[j]);
    }

    /// Frame rows of the field that need no more input (`off` as in `apply`).
    pub(crate) fn rows_ready(&self, off: usize) -> usize {
        // Rows that show none of this colour are only remembered: that may
        // happen later, the picture does not wait for it.
        let mut j = self.ready;
        while j < self.done && self.weight[j] == 0.0 {
            j += 1;
        }
        if !self.on || j >= self.line.len() {
            usize::MAX
        } else {
            2 * j + off
        }
    }

    /// Mixes the colour into newly rendered frame rows.
    pub(crate) fn apply(&self, frame: &mut Frame, range: Range<usize>, off: usize) {
        if !self.on || self.weight.is_empty() {
            return;
        }
        let w = frame.width.min(WIDE - 2 * EDGE);
        let (mut u, mut v) = ([0.0f32; WIDE], [0.0f32; WIDE]);
        let mut have = usize::MAX;
        // Whole and fractional grid samples from point 0 to picture sample 0.
        let whole = self.first.floor().clamp(-(EDGE as f32), EDGE as f32);
        let from = (EDGE as f32 + whole) as usize;
        let frac = (self.first - whole).clamp(0.0, 1.0);
        for y in range {
            let j = (y.saturating_sub(off) / 2).min(self.weight.len() - 1);
            let weight = self.weight[j];
            if weight == 0.0 {
                continue;
            }
            if have != j {
                have = j;
                // The burst points along -U: (re, im) is (-U, -V).
                let (c, s) = (self.turn[0] * self.scale, self.turn[1] * self.scale);
                let r = &self.shown[j];
                let (mut a, mut b) = ([0.0f32; P], [0.0f32; P]);
                for i in 0..P {
                    a[i] = r.im[i] * s - r.re[i] * c;
                    b[i] = -(r.re[i] * s + r.im[i] * c);
                }
                widen(&a, frac, &mut u);
                widen(&b, frac, &mut v);
            }
            let at = y * frame.width;
            blend(weight, &u[from..from + w], &mut frame.u[at..at + w]);
            blend(weight, &v[from..from + w], &mut frame.v[at..at + w]);
            if weight > 0.5 {
                if let Some(q) = frame.row_quality.get_mut(y) {
                    q.types &= !dtype::COLOR;
                }
            }
        }
    }
}

/// The pale colours of the picture, averaged over wide areas. A field is
/// shown with the average of the one before: its own is not complete until
/// its last row.
#[derive(Default)]
struct Pale {
    /// Of this field so far, per cell: colour (re, im), weight, and noise,
    /// all times the weight.
    sum: Vec<[[f32; 4]; CELLS]>,
    /// Colour around the middle of each cell in the last field.
    wide: Vec<[[f32; 2]; CELLS]>,
}

impl Pale {
    /// Ends the last field and begins one of `lines` rows.
    fn finish(&mut self, lines: usize) {
        let rows = lines.div_ceil(TALL);
        self.sum.resize(rows, [[0.0; 4]; CELLS]);
        self.wide.resize(rows, [[0.0; 2]; CELLS]);
        for (r, wide) in self.wide.iter_mut().enumerate() {
            for (c, wide) in wide.iter_mut().enumerate() {
                let mut s = [0.0f32; 4];
                for (a, row) in self.sum.iter().enumerate().take(r + 2).skip(r.saturating_sub(1)) {
                    for (b, cell) in row.iter().enumerate().take(c + 2).skip(c.saturating_sub(1)) {
                        let w = if a == r { 2.0 } else { 1.0 } * if b == c { 2.0 } else { 1.0 };
                        for (s, v) in s.iter_mut().zip(cell) {
                            *s += w * v;
                        }
                    }
                }
                *wide = [0.0; 2];
                // Among strong colours, or where nothing came, there is none.
                if s[2] > 0.25 * FULL {
                    let (re, im) = (s[0] / s[2], s[1] / s[2]);
                    let noise = s[3] / s[2] * FULL / (OWN * s[2]) + SHIFT * SHIFT;
                    // Not read for some fields: that is wrong everywhere alike,
                    // so the average knows it no better than a point does.
                    let fresh = 1.0 - smoothstep(STALE.0, STALE.1, s[3] / s[2]);
                    let g = fresh * (1.0 - noise / (re * re + im * im + 1e-9)).max(0.0);
                    *wide = [g * re, g * im];
                }
            }
        }
        self.sum.fill([[0.0; 4]; CELLS]);
    }

    /// The colour around the points of row `j`, `gain` times.
    fn around(&self, j: usize, gain: f32, out: &mut Row) {
        let last = self.wide.len() - 1;
        let at = ((j as f32 + 0.5) / TALL as f32 - 0.5).clamp(0.0, last as f32);
        let (a, b) = (&self.wide[at as usize], &self.wide[(at as usize + 1).min(last)]);
        let f = at.fract();
        let row: [[f32; 2]; CELLS] =
            std::array::from_fn(|c| std::array::from_fn(|k| gain * (a[c][k] + f * (b[c][k] - a[c][k]))));
        for i in 0..P {
            let at = ((i as f32 + 0.5) / ACROSS as f32 - 0.5).clamp(0.0, (CELLS - 1) as f32);
            let (a, b) = (row[at as usize], row[(at as usize + 1).min(CELLS - 1)]);
            let f = at.fract();
            out.re[i] = a[0] + f * (b[0] - a[0]);
            out.im[i] = a[1] + f * (b[1] - a[1]);
        }
    }
}

/// Half of a Gaussian kernel (centre first), sum of the whole 1.
fn gauss<const R: usize>(sigma: f32) -> [f32; 9] {
    let mut h = [0.0f32; 9];
    for (k, h) in h.iter_mut().enumerate().take(R + 1) {
        *h = (-0.5 * (k as f32 / sigma).powi(2)).exp();
    }
    let sum = h[0] + 2.0 * h[1..].iter().sum::<f32>();
    h.map(|v| v / sum)
}

fast! {
    /// out = uv exp(-j angle), with the angle's sine `s` and cosine `c` in
    /// the middle and `step` more per point (small angles).
    fn turn_back(uv: &[[f32; 2]; P], s: f32, c: f32, step: f32, out: &mut Row) {
        for i in 0..P {
            let a = step * (i as i32 - P as i32 / 2) as f32;
            let (sn, cs) = (s + a * c, c - a * s);
            let v = uv[i];
            out.re[i] = v[0] * cs + v[1] * sn;
            out.im[i] = v[1] * cs - v[0] * sn;
        }
    }
}

fast! {
    /// Smooths a row with reach 4; the ends repeat.
    fn along(h: &[f32; 9], x: &[f32; P], out: &mut [f32; P]) {
        let mut e = [0.0f32; P + 8];
        e[..4].fill(x[0]);
        e[4..P + 4].copy_from_slice(x);
        e[P + 4..].fill(x[P - 1]);
        for i in 0..P {
            let c = i + 4;
            out[i] = h[0] * e[c]
                + h[1] * (e[c - 1] + e[c + 1])
                + h[2] * (e[c - 2] + e[c + 2])
                + h[3] * (e[c - 3] + e[c + 3])
                + h[4] * (e[c - 4] + e[c + 4]);
        }
    }
}

fast! {
    /// Weighted sum of rows, 32 points at a time over all rows so that the
    /// sums stay in registers.
    fn weigh(w: &[f32], rows: &[Row], out: &mut Row) {
        const W: usize = 32;
        for b in 0..P / W {
            let (mut re, mut im) = ([0.0f32; W], [0.0f32; W]);
            for (&w, r) in w.iter().zip(rows) {
                let x: &[f32; W] = r.re[b * W..(b + 1) * W].try_into().expect("a whole batch");
                for l in 0..W {
                    re[l] += w * x[l];
                }
            }
            for (&w, r) in w.iter().zip(rows) {
                let x: &[f32; W] = r.im[b * W..(b + 1) * W].try_into().expect("a whole batch");
                for l in 0..W {
                    im[l] += w * x[l];
                }
            }
            out.re[b * W..(b + 1) * W].copy_from_slice(&re);
            out.im[b * W..(b + 1) * W].copy_from_slice(&im);
        }
    }
}

fast! {
    /// Draws lines between the points, one value per grid sample, `frac` of
    /// a sample late. The ends repeat for `EDGE` samples.
    fn widen(x: &[f32; P], frac: f32, out: &mut [f32; WIDE]) {
        const S: usize = WeakColour::STEP;
        let f: [f32; S] = std::array::from_fn(|l| (l as f32 + frac) / S as f32);
        out[..EDGE].fill(x[0]);
        out[WIDE - EDGE..].fill(x[P - 1]);
        let cells: &mut [f32] = &mut out[EDGE..WIDE - EDGE];
        for (o, p) in cells.chunks_exact_mut(S).zip(x.windows(2)) {
            let d = p[1] - p[0];
            for l in 0..S {
                o[l] = p[0] + f[l] * d;
            }
        }
    }
}

fn blend(w: f32, x: &[f32], out: &mut [f32]) {
    if w == 1.0 {
        out.copy_from_slice(x);
        return;
    }
    for (o, &x) in out.iter_mut().zip(x) {
        *o += w * (x - *o);
    }
}

fast! {
    /// Takes the row `gain * x` with noise power `nv` into the average.
    /// Points more than `far` noise powers off let the old colour go; returns
    /// their share.
    fn update(x: &Row, gain: f32, nv: f32, cut: f32, far: f32, mean: &mut Row, var: &mut [f32; P]) -> f32 {
        // Weak but useful rows always count for a quarter.
        let least = 0.25 * (0.15 / nv).min(1.0);
        let least = least.max(cut);
        // Without any signal the last colour fades.
        let drift = if gain == 0.0 { 4.0 * DRIFT } else { DRIFT };
        let mut moved = [0.0f32; P];
        for i in 0..P {
            let (dr, di) = (gain * x.re[i] - mean.re[i], gain * x.im[i] - mean.im[i]);
            let old = var[i] + drift;
            let new = ((dr * dr + di * di) / (far * (nv + var[i])) - 1.0).max(0.0).min(1.0);
            moved[i] = new;
            let a = (old / (old + nv)).max(least).max(new);
            mean.re[i] += a * dr;
            mean.im[i] += a * di;
            var[i] = ((1.0 - a) * (1.0 - a) * old + a * a * nv).min(1.0);
        }
        moved.iter().sum::<f32>() / P as f32
    }
}

fast! {
    /// Adds the pale points of a row to its cells.
    fn gather(x: &Row, var: &[f32; P], cells: &mut [[f32; 4]; CELLS]) {
        for (c, s) in cells.iter_mut().enumerate() {
            let mut add = [[0.0f32; ACROSS]; 4];
            for l in 0..ACROSS {
                let i = c * ACROSS + l;
                let (re, im, v) = (x.re[i], x.im[i], var[i]);
                let p = (re * re + im * im) / (PALE * PALE + v);
                let w = 1.0 / (1.0 + p * p);
                add[0][l] = w * re;
                add[1][l] = w * im;
                add[2][l] = w;
                add[3][l] = w * v;
            }
            for (s, a) in s.iter_mut().zip(&add) {
                *s += a.iter().sum::<f32>();
            }
        }
    }
}

fast! {
    /// Scales colour down to that around it (`wide`) by the share of its
    /// power that is noise, the noise taken `doubt` times.
    fn shrink(x: &Row, var: &[f32; P], doubt: f32, wide: &Row, out: &mut Row) {
        let mut p = [0.0f32; P + 2];
        for i in 0..P {
            p[i + 1] = x.re[i] * x.re[i] + x.im[i] * x.im[i];
        }
        p[0] = p[1];
        p[P + 1] = p[P];
        for i in 0..P {
            let mean = (p[i] + p[i + 1] + p[i + 2]) * (1.0 / 3.0);
            let g = (1.0 - doubt * var[i] / (mean + 1e-9)).max(0.0);
            out.re[i] = g * x.re[i] + (1.0 - g) * wide.re[i];
            out.im[i] = g * x.im[i] + (1.0 - g) * wide.im[i];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Gaussian pair from a small generator.
    struct Noise(u64);
    impl Noise {
        fn uniform(&mut self) -> f64 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
        fn pair(&mut self, power: f64) -> [f64; 2] {
            let r = (-power * (1.0 - self.uniform()).ln()).sqrt();
            let a = TAU * self.uniform();
            [r * a.cos(), r * a.sin()]
        }
    }

    const LINE: f64 = 1.0 / 15734.264;

    impl Reference {
        /// A line whose own C/N reading is exact.
        fn line(&mut self, t: f64, burst: [f32; 2], cnr: f64) {
            self.step(t, burst, cnr, 10.0 * cnr.log10());
        }
    }

    /// `lines` bursts 330 Hz off with noise power `n` of the burst's.
    fn feed(r: &mut Reference, t: &mut f64, lines: usize, amp: f64, n: f64, noise: &mut Noise) {
        for _ in 0..lines {
            let p = TAU * 330.0 * *t + 1.0;
            let e = noise.pair(n);
            r.line(*t, [(amp * (p.cos() + e[0])) as f32, (amp * (p.sin() + e[1])) as f32], 2.0 / n);
            *t += LINE;
        }
    }

    #[test]
    fn reference_follows_echoes_around_a_dip() {
        // 60 degrees and back within 6 ms, as the C/N falls from 15 to 0 dB, twenty times a second.
        let (mut r, mut noise) = (Reference::new(), Noise(5));
        let (mut worst, mut slow) = (Vec::new(), Vec::new());
        for k in 0..40_000 {
            let t = 10.0 + k as f64 * LINE;
            let x = (t.rem_euclid(0.05) - 0.025) / 0.0015;
            let dip = (-0.5 * x * x).exp();
            let p = TAU * 330.0 * t + 1.0 + 60f64.to_radians() * dip * if k / 787 % 2 == 0 { 1.0 } else { -1.0 };
            let cnr = 10f64.powf(1.5 * (1.0 - dip));
            let e = noise.pair(2.0 / cnr);
            r.line(t, [(0.068 * (p.cos() + e[0])) as f32, (0.068 * (p.sin() + e[1])) as f32], cnr);
            if k > 10_000 {
                worst.push(wrap_pi(r.now() - p).to_degrees().powi(2));
                slow.push(wrap_pi(r.phase - p).to_degrees().powi(2));
            }
        }
        let rms = |x: &[f64]| (x.iter().sum::<f64>() / x.len() as f64).sqrt();
        println!("phase error: {:.1} degrees rms, {:.1} without the echo part", rms(&worst), rms(&slow));
        assert!(rms(&worst) < 0.6 * rms(&slow), "{} {}", rms(&worst), rms(&slow));
    }

    /// Another camera, or the same one switched on again, is up to 100 Hz off
    /// the frequency the reference has. The echo part followed that turn a
    /// little behind, which kept the reference trusted and the hue wrong.
    #[test]
    fn reference_does_not_stay_on_a_wrong_frequency() {
        let mut worst = 0;
        for (k, (gap, hz, turn)) in [0.0, 0.1, 2.0, 5.0]
            .into_iter()
            .flat_map(|g| [40.0, 100.0, -100.0].map(|f| (g, f)))
            .flat_map(|(g, f)| [40.0f64, 90.0, 140.0, 180.0].map(|p| (g, f, p)))
            .enumerate()
        {
            let (mut r, mut t, mut noise) = (Reference::new(), 10.0, Noise(100 + k as u64));
            feed(&mut r, &mut t, 30_000, 0.068, 0.1, &mut noise);
            for _ in 0..(gap / LINE) as usize {
                let e = noise.pair(20.0);
                r.line(t, [(0.068 * e[0]) as f32, (0.068 * e[1]) as f32], 0.1);
                t += LINE;
            }
            let begin = t;
            let mut wrong = 0;
            for _ in 0..60 {
                let mut off = 0.0;
                for _ in 0..262 {
                    let p = TAU * (330.0 * t + hz * (t - begin)) + 1.0 + turn.to_radians();
                    let e = noise.pair(0.2);
                    r.line(t, [(0.068 * (p.cos() + e[0])) as f32, (0.068 * (p.sin() + e[1])) as f32], 10.0);
                    t += LINE;
                    off += if r.trust() > TRUST.0 as f64 { wrap_pi(r.now() - p).to_degrees() / 262.0 } else { 0.0 };
                }
                wrong += (off.abs() > 12.0) as u32;
            }
            worst = worst.max(wrong);
        }
        println!("hue wrong for up to {worst} fields of 60");
        assert!(worst < 20, "hue wrong for {worst} of 60 fields");
    }

    #[test]
    fn reference_is_right_again_soon_after_a_null() {
        // 40 lines at -10 dB, and the phase comes out of them turned by 100 degrees.
        let (mut worst, mut noise) = (0.0f64, Noise(7));
        for side in [1.0, -1.0] {
            let (mut r, mut t) = (Reference::new(), 10.0);
            feed(&mut r, &mut t, 8000, 0.068, 0.05, &mut noise);
            for k in 0..100 {
                let cnr = if k < 40 { 0.1 } else { 10.0 };
                let p = TAU * 330.0 * t + 1.0 + if k < 20 { 0.0 } else { side * 100f64.to_radians() };
                let e = noise.pair(2.0 / cnr);
                let a = if k < 40 { 0.0 } else { 0.068 };
                r.line(t, [(a * p.cos() + 0.068 * e[0]) as f32, (a * p.sin() + 0.068 * e[1]) as f32], cnr);
                if k >= 60 {
                    worst = worst.max(wrap_pi(r.now() - p).to_degrees().abs());
                }
                t += LINE;
            }
        }
        assert!(worst < 35.0, "{worst} degrees more than 20 lines after the null");
    }

    #[test]
    fn reference_keeps_no_whole_turn_after_a_dip() {
        // The phase goes once around within 60 weak lines and is then where it was.
        for side in [1.0, -1.0] {
            let (mut r, mut t, mut noise) = (Reference::new(), 10.0, Noise(9));
            feed(&mut r, &mut t, 8000, 0.068, 0.05, &mut noise);
            let (mut sum, mut n) = (0.0, 0.0);
            for k in 0..460 {
                let cnr = if k < 60 { 1.5 } else { 30.0 };
                let p = TAU * 330.0 * t + 1.0 + side * TAU * (k as f64 / 60.0).min(1.0);
                let e = noise.pair(0.2 / cnr);
                r.line(t, [(0.068 * (p.cos() + e[0])) as f32, (0.068 * (p.sin() + e[1])) as f32], cnr);
                if k >= 160 {
                    sum += wrap_pi(r.now() - p).to_degrees();
                    n += 1.0;
                }
                t += LINE;
            }
            assert!(f64::abs(sum / n) < 2.0, "{} degrees off on average", sum / n);
        }
    }

    #[test]
    fn reference_holds_at_minus_three_db_and_through_a_fade() {
        let (mut r, mut t, mut noise) = (Reference::new(), 10.0, Noise(3));
        feed(&mut r, &mut t, 4000, 0.068, 4.0, &mut noise);
        let err = |r: &Reference, t: f64| wrap_pi(r.now() - (TAU * 330.0 * (t - LINE) + 1.0)).to_degrees().abs();
        assert!(r.locked && r.trust() > 5.0, "{r:?}");
        assert!(err(&r, t) < 15.0, "{}", err(&r, t));
        // A second of nothing, then the same signal again.
        for _ in 0..15734 {
            let e = noise.pair(16.0);
            r.line(t, [(0.068 * e[0]) as f32, (0.068 * e[1]) as f32], 2.0 / 16.0);
            t += LINE;
        }
        assert!(r.trust() < 3.5, "trust in noise {}", r.trust());
        feed(&mut r, &mut t, 2000, 0.068, 1.0, &mut noise);
        assert!(r.trust() > 5.0 && err(&r, t) < 15.0, "{} {}", r.trust(), err(&r, t));
    }

    #[test]
    fn noise_alone_is_not_trusted() {
        // A weak signal, and a good one from a camera without colour.
        for cnr in [1.0, 30.0] {
            let mut noise = Noise(11);
            let (mut r, mut t, mut most) = (Reference::new(), 0.0, 0.0f64);
            for _ in 0..100_000 {
                let e = noise.pair(1.0);
                r.line(t, [e[0] as f32 * 0.1, e[1] as f32 * 0.1], cnr);
                t += LINE;
                most = most.max(r.trust());
            }
            assert!(most < 5.0, "{most} at a C/N ratio of {cnr}");
        }
    }

    /// Cost per field (cargo test --release -p openvrx-video weak_cost -- --ignored --nocapture).
    #[test]
    #[ignore]
    fn weak_cost() {
        use openvrx_core::FieldParity;
        let std = VideoStandard::Ntsc;
        let p = std.params();
        let k = Kernel::new(p, &Default::default());
        let mut noise = Noise(7);
        let mut fields = Vec::new();
        for s in 0..40u64 {
            let mut f = Field::new(std, s, FieldParity::First);
            for n in 0..f.lines {
                let t = (s as f64 * 262.5 + n as f64) * LINE;
                let phase = TAU * 330.0 * t;
                let mut v = |a: f64| {
                    let e = noise.pair(1.0);
                    [(0.068 * (a * phase.cos() + e[0])) as f32, (0.068 * (a * phase.sin() + e[1])) as f32]
                };
                f.weak_colour.push(WeakColour { t, dt: LINE / 910.0, burst: v(1.0), uv: (0..P).map(|_| v(0.5)).collect() });
                f.quality[n].cn_db = 4.5;
                f.quality[n].flags = LineFlags(0);
            }
            fields.push(f);
        }
        let first = p.first_active_field_line(FieldParity::First);
        let rows = p.active_lines_per_field as usize;
        let mut frame = Frame::new(p.active_width(), 2 * rows);
        let mut w = Weak::new();
        let mut best = [f64::MAX; 2];
        for f in fields.iter().chain(&fields).chain(&fields) {
            let t = std::time::Instant::now();
            w.begin(f.seq, rows);
            for n in 0..f.lines {
                w.step(f, n, first, &k);
                w.advance(false);
            }
            w.advance(true);
            let a = t.elapsed().as_secs_f64() * 1e3;
            w.apply(&mut frame, 0..2 * rows, 0);
            let b = t.elapsed().as_secs_f64() * 1e3 - a;
            if w.weight[100] == 1.0 {
                best = [best[0].min(a), best[1].min(b)];
            }
        }
        println!("weak colour: {:.3} ms per field, mixing into the frame {:.3} ms", best[0], best[1]);
    }

    /// Fields of one flat colour, the picture turned against the burst by
    /// `turn(field, line)` degrees, at the C/N `cn(field, line)`; the angle
    /// (degrees) remembered for line `at` after each field.
    /// `cut`: the field from which the brightness is that of another picture.
    fn hues(count: u64, at: usize, swing: f64, cut: u64, cn: fn(u64, usize) -> f32, turn: fn(u64, usize) -> f64) -> Vec<f64> {
        use openvrx_core::FieldParity;
        let std = VideoStandard::Ntsc;
        let p = std.params();
        let k = Kernel::new(p, &Default::default());
        let (mut noise, mut w) = (Noise(3), Weak::new());
        let first = p.first_active_field_line(FieldParity::First);
        (0..count)
            .map(|s| {
                let mut f = Field::new(std, s, FieldParity::First);
                w.begin(s, p.active_lines_per_field as usize);
                for n in 0..f.lines {
                    let t = (s as f64 * 262.5 + n as f64) * LINE;
                    let (db, power) = (cn(s, n), 2.0 * 10f64.powf(-0.1 * cn(s, n) as f64));
                    let mut v = |a: f64, phase: f64| {
                        let e = noise.pair(power);
                        [(0.068 * (a * phase.cos() + e[0])) as f32, (0.068 * (a * phase.sin() + e[1])) as f32]
                    };
                    // The crystals differ by 330 Hz, and go on doing so along
                    // the line.
                    let dt = LINE / 910.0;
                    let phase = |sample: f64| TAU * 330.0 * (t + sample * dt);
                    let off = turn(s, n).to_radians();
                    let uv = (0..P).map(|i| v(0.5, phase((WeakColour::FIRST + WeakColour::STEP * i) as f64) + off)).collect();
                    f.weak_colour.push(WeakColour { t, dt, burst: v(1.0, phase(WeakColour::BURST)), uv });
                    f.quality[n].cn_db = db;
                    f.quality[n].flags = LineFlags(0);
                }
                for n in 0..f.lines {
                    let bend = if s < cut { 90.0 } else { 60.0 };
                    f.line_mut(n).iter_mut().enumerate().for_each(|(i, x)| *x = 50.0 + 30.0 * (i as f32 / bend).sin());
                    w.reference.swing_db = swing;
                    w.step(&f, n, first, &k);
                    w.advance(false);
                }
                w.advance(true);
                let r = &w.mean[at];
                (r.im.iter().sum::<f32>() as f64).atan2(r.re.iter().sum::<f32>() as f64).to_degrees()
            })
            .collect()
    }

    /// A strong signal, then a dip in which echoes turn the picture's colour
    /// but not the burst: the hue from before the dip stays.
    #[test]
    fn hue_holds_through_a_dip() {
        let dip = |s: u64, n: usize| if s >= 60 && (100..180).contains(&n) { 5.0 } else { 24.0 };
        let turn = |s: u64, n: usize| if s >= 60 && (100..180).contains(&n) { 40.0 } else { 0.0 };
        let with = hues(66, 120, 4.0, u64::MAX, dip, turn);
        let without = hues(66, 120, 0.0, u64::MAX, dip, turn);
        println!("hue in the dip: {:.1?} degrees off, {:.1?} by the burst alone", &with[58..], &without[58..]);
        // After four fields, longer than most dips.
        assert!(without[63] > 15.0, "the dip no longer turns the hue, so this tests nothing");
        assert!(with[63].abs() < 0.5 * without[63], "held back too little");
    }

    /// Flat colour of size 0.5 that falls from 15 dB to `db` at field 60, with
    /// rough C/N readings per line: mean colour shown on line 120 per field.
    fn faded(db: f64, count: u64) -> Vec<[f32; 2]> {
        use openvrx_core::FieldParity;
        let p = VideoStandard::Ntsc.params();
        let k = Kernel::new(p, &Default::default());
        let first = p.first_active_field_line(FieldParity::First);
        let (mut noise, mut w) = (Noise(13), Weak::new());
        (0..count)
            .map(|s| {
                let mut f = Field::new(VideoStandard::Ntsc, s, FieldParity::First);
                w.begin(s, p.active_lines_per_field as usize);
                for n in 0..f.lines {
                    let cnr = 10f64.powf(0.1 * if s < 60 { 15.0 } else { db });
                    // As from a camera on the air: half of 2 / CNR in the
                    // burst, 3.4 times that in one point.
                    let (size, power) = (0.095 * left(cnr), 1.0 / cnr.max(NOISE_FLOOR));
                    let mut v = |a: f64, points: f64| {
                        let e = noise.pair(power * points);
                        [(size * a + 0.095 * e[0]) as f32, (0.095 * e[1]) as f32]
                    };
                    let (burst, uv) = (v(1.0, 1.0), (0..P).map(|_| v(0.5, 3.4)).collect());
                    f.weak_colour.push(WeakColour { t: (s as f64 * 262.5 + n as f64) * LINE, dt: LINE / 910.0, burst, uv });
                    // The reading: right on average, never under -10 dB.
                    let read = cnr * (1.0 + 0.7 * noise.pair(1.0)[0]);
                    f.quality[n].cn_db = 10.0 * read.max(0.1).log10() as f32;
                    f.quality[n].flags = LineFlags(0);
                }
                for n in 0..f.lines {
                    w.step(&f, n, first, &k);
                    w.advance(false);
                }
                w.advance(true);
                let (r, g) = (&w.shown[120], w.weight[120] / P as f32);
                [g * r.re.iter().sum::<f32>(), g * r.im.iter().sum::<f32>()]
            })
            .collect()
    }

    /// Eight dB under the noise the colour is still there, and right.
    #[test]
    fn colour_stays_at_minus_eight_db() {
        let c = faded(-8.0, 180);
        println!("shown at -8 dB, of 0.5: {:.2?}", c[58..].iter().map(|c| c[0].hypot(c[1])).collect::<Vec<_>>());
        for (s, c) in c.iter().enumerate().skip(62) {
            let (size, turn) = (c[0].hypot(c[1]), c[1].atan2(c[0]).to_degrees());
            assert!(size > 0.2 && size < 0.75 && turn.abs() < 25.0, "field {s}: size {size}, {turn} degrees off");
        }
        let mean = c[80..].iter().map(|c| c[0]).sum::<f32>() / 100.0;
        // (Paler than it was: scaled down for the noise left in it.)
        assert!(mean > 0.27 && mean < 0.55, "{mean}");
    }

    /// With the carrier gone it fades within half a second, and noise does
    /// not bring colour back.
    #[test]
    fn colour_fades_without_a_carrier() {
        let c = faded(-30.0, 240);
        let size: Vec<f32> = c.iter().map(|c| c[0].hypot(c[1])).collect();
        println!("shown after the carrier went: {:.2?}", &size[58..90]);
        assert!(size[60] > 0.2, "gone at once");
        assert!(size[90..].iter().all(|&s| s < 0.05), "{:?}", &size[90..]);
    }

    /// A receiver that starts over (another channel, a long gap) has another
    /// picture: the last colour is not held over that one.
    #[test]
    fn colour_does_not_outlive_the_reference_it_was_read_against() {
        use openvrx_core::FieldParity;
        let p = VideoStandard::Ntsc.params();
        let k = Kernel::new(p, &Default::default());
        let first = p.first_active_field_line(FieldParity::First);
        let (mut noise, mut w) = (Noise(17), Weak::new());
        let mut shown = Vec::new();
        for s in 0..44u64 {
            // From field 40 on another camera, a second later, without colour.
            let new = s >= 40;
            let mut f = Field::new(VideoStandard::Ntsc, if new { s - 40 } else { s }, FieldParity::First);
            w.begin(f.seq, p.active_lines_per_field as usize);
            for n in 0..f.lines {
                let t = (s as f64 * 262.5 + n as f64) * LINE + if new { 1.0 } else { 0.0 };
                let mut v = |a: f64| {
                    let e = noise.pair(0.2);
                    [(0.068 * (a + e[0])) as f32, (0.068 * e[1]) as f32]
                };
                let uv = (0..P).map(|_| v(if new { 0.0 } else { 0.5 })).collect();
                f.weak_colour.push(WeakColour { t, dt: LINE / 910.0, burst: v(1.0), uv });
                f.quality[n].cn_db = 10.0;
                f.quality[n].flags = LineFlags(0);
            }
            for n in 0..f.lines {
                w.step(&f, n, first, &k);
                w.advance(false);
            }
            w.advance(true);
            let colour = |j: usize| w.weight[j] / P as f32 * w.shown[j].re.iter().sum::<f32>().abs();
            shown.push((0..w.weight.len()).map(colour).fold(0.0, f32::max));
        }
        println!("most colour shown: {:.2?}", &shown[36..]);
        assert!(shown[39] > 0.4, "no colour before, so this tests nothing");
        assert!(shown[40..].iter().all(|&c| c < 0.1), "{:?}", &shown[40..]);
    }

    /// Field `s` at a C/N of `db`, with the noise of the bursts and of the
    /// picture against what that says, and the colour of each point.
    fn air(s: u64, db: f64, burst: f64, picture: f64, noise: &mut Noise, colour: impl Fn(usize) -> f64) -> Field {
        let mut f = Field::new(VideoStandard::Ntsc, s, openvrx_core::FieldParity::First);
        let keep = left(10f64.powf(0.1 * db));
        for n in 0..f.lines {
            let t = (s as f64 * 262.5 + n as f64) * LINE;
            // The filter before leaves noise that is alike over about four
            // points: that is what makes blotches.
            let power = |i: usize| 0.5 * 10f64.powf(-0.1 * db) * if i < P { picture } else { burst };
            let e: Vec<[f64; 2]> = (0..P + 4).map(|i| noise.pair(power(i))).collect();
            let v = |i: usize, a: f64| {
                let sum = |c: usize| e[i..i + 4].iter().map(|e| e[c]).sum::<f64>();
                [(0.068 * (a * keep + sum(0))) as f32, (0.068 * sum(1)) as f32]
            };
            let uv = (0..P).map(|i| v(i, colour(i))).collect();
            f.weak_colour.push(WeakColour { t, dt: LINE / 910.0, burst: v(P, 1.0), uv });
            f.quality[n].cn_db = db as f32;
            f.quality[n].flags = LineFlags(0);
        }
        f
    }

    /// A wall with a faint tint all over came out as patches of that colour
    /// on grey, where the noise happened to lift it over the limit. And the
    /// tint must go with the wall: nothing of it over the next picture.
    #[test]
    fn a_pale_wall_has_no_patches() {
        let p = VideoStandard::Ntsc.params();
        let k = Kernel::new(p, &Default::default());
        let first = p.first_active_field_line(openvrx_core::FieldParity::First);
        for (db, tint) in [(5.0, 0.13), (-2.0, 0.2)] {
            let (mut noise, mut w) = (Noise(23), Weak::new());
            let (mut sum, mut square, mut n, mut after) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
            for s in 0..130 {
                let wall = s < 120;
                let db = if s < 40 { 12.0 } else { db };
                let mut f = air(s, db, 0.3, 0.45, &mut noise, |_| if wall { tint } else { 0.0 });
                for l in 0..f.lines {
                    for (i, v) in f.line_mut(l).iter_mut().enumerate() {
                        *v = if wall { 30.0 } else { 60.0 * (i / 200 % 2) as f32 };
                    }
                }
                w.begin(s, p.active_lines_per_field as usize);
                for l in 0..f.lines {
                    w.step(&f, l, first, &k);
                    w.advance(false);
                }
                w.advance(true);
                for r in &w.shown[20..220] {
                    let row = &r.re[8..P - 8];
                    if s >= 80 && wall {
                        sum += row.iter().map(|&v| v as f64).sum::<f64>();
                        square += row.iter().map(|&v| (v as f64).powi(2)).sum::<f64>();
                        n += row.len() as f64;
                    } else if s >= 122 {
                        after += row.iter().map(|&v| v as f64).sum::<f64>() / (8.0 * 200.0 * row.len() as f64);
                    }
                }
            }
            let mean = sum / n;
            let uneven = (square / n - mean * mean).sqrt() / mean;
            println!("at {db} dB a tint of {tint} is shown as {mean:.3}, uneven by {:.0} %, then {after:.3}", 100.0 * uneven);
            assert!((0.8..1.15).contains(&(mean / tint)), "a tint of {tint} shown as {mean}");
            assert!(uneven < 0.35, "patches: uneven by {uneven} of the tint");
            assert!(after < 0.15 * tint, "{after} left on the next picture");
        }
    }

    /// Leftover noise must not tint a grey wall, and a pale colour beside it
    /// must not be taken for that.
    #[test]
    fn a_grey_wall_stays_grey_beside_a_pale_colour() {
        use openvrx_core::FieldParity;
        let p = VideoStandard::Ntsc.params();
        let k = Kernel::new(p, &Default::default());
        let first = p.first_active_field_line(FieldParity::First);
        let mut seen = Vec::new();
        // Noise in the bursts and in the picture, against what the C/N says:
        // on the air the bursts show less of it. The last one is a cable.
        for (db, burst, picture, most, least) in
            [(6.0, 0.3, 0.45, 0.007, 0.17), (-3.0, 0.3, 0.45, 0.004, 0.15), (6.0, 1.0, 1.0, 0.01, 0.17)]
        {
            let (mut noise, mut w) = (Noise(17), Weak::new());
            let (mut wall, mut edge, mut pale, mut rows) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
            for s in 0..120 {
                // Stronger at first, for the reference.
                let db = if s < 40 { 12.0 } else { db };
                let f = air(s, db, burst, picture, &mut noise, |i| if i < P / 2 { 0.0 } else { 0.2 });
                w.begin(s, p.active_lines_per_field as usize);
                for n in 0..f.lines {
                    w.step(&f, n, first, &k);
                    w.advance(false);
                }
                w.advance(true);
                if s >= 80 {
                    let points = (P / 2 - 16) as f64;
                    for r in &w.shown[20..220] {
                        // Next to the colour the wide average may leave a
                        // little of it: that is no noise, and counts apart.
                        let tint = |i: std::ops::Range<usize>| {
                            let n = i.len() as f64;
                            i.map(|i| r.re[i].hypot(r.im[i]) as f64).sum::<f64>() / n
                        };
                        wall += tint(8..P / 2 - 16);
                        edge += tint(P / 2 - 16..P / 2);
                        pale += (P / 2 + 8..P - 8).map(|i| r.re[i] as f64).sum::<f64>() / points;
                        rows += 1.0;
                    }
                }
            }
            let (wall, pale) = (wall / rows, pale / rows);
            let edge = edge / rows;
            println!("at {db} dB: {wall:.4} of tint on the wall, {edge:.3} at its edge, the colour of 0.2 shown as {pale:.3}");
            seen.push((wall < most, edge < 0.03, pale > least));
        }
        assert!(seen.iter().all(|s| s.0), "tint on the wall");
        assert!(seen.iter().all(|s| s.1), "the pale colour runs into the wall");
        assert!(seen.iter().all(|s| s.2), "the pale colour is gone");
    }

    /// On a strong signal the picture does not wait for the remembering.
    #[test]
    fn a_strong_signal_is_not_held_back() {
        use openvrx_core::FieldParity;
        let p = VideoStandard::Ntsc.params();
        let k = Kernel::new(p, &Default::default());
        let first = p.first_active_field_line(FieldParity::First);
        for (db, wait) in [(30.0, 0), (8.0, REACH)] {
            let (mut noise, mut w) = (Noise(5), Weak::new());
            for s in 0..40 {
                let mut f = Field::new(VideoStandard::Ntsc, s, FieldParity::First);
                w.begin(s, p.active_lines_per_field as usize);
                for n in 0..f.lines {
                    let t = (s as f64 * 262.5 + n as f64) * LINE;
                    let mut v = |a: f64| {
                        let e = noise.pair(2.0 * 10f64.powf(-0.1 * db));
                        [(0.068 * (a + e[0])) as f32, (0.068 * e[1]) as f32]
                    };
                    let uv = (0..P).map(|_| v(0.5)).collect();
                    f.weak_colour.push(WeakColour { t, dt: LINE / 910.0, burst: v(1.0), uv });
                    f.quality[n].cn_db = db as f32;
                    f.quality[n].flags = LineFlags(0);
                }
                for n in 0..f.lines {
                    w.step(&f, n, first, &k);
                    w.advance(false);
                    if s == 39 && n == first + 100 {
                        assert!(w.known[90], "the reference is not in use, so this tests nothing");
                        assert_eq!(w.rows_ready(0), 2 * (101 - wait), "at {db} dB");
                    }
                }
                w.advance(true);
                assert_eq!(w.rows_ready(0), usize::MAX);
            }
        }
    }

    /// A hue that really is another one comes in within about half a second.
    #[test]
    fn a_new_hue_is_not_held_back_for_long() {
        let h = hues(120, 120, 4.0, u64::MAX, |_, _| 14.0, |s, _| if s >= 60 { 40.0 } else { 0.0 });
        println!("after a change by 40 degrees: {:?}", (60..120).step_by(6).map(|s| h[s].round()).collect::<Vec<_>>());
        assert!(h[59].abs() < 3.0 && h[95] > 25.0 && h[119] > 34.0, "{:?}", &h[59..]);
    }

    /// Another picture, as in a fast flip: its colours come in as fast as
    /// without the hold.
    #[test]
    fn another_picture_is_not_held_back() {
        for (cn, turn) in [
            ((|_, _| 5.0) as fn(u64, usize) -> f32, (|s, _| if s >= 60 { 90.0 } else { 0.0 }) as fn(u64, usize) -> f64),
            (|_, _| 14.0, |s, _| if s >= 60 { 40.0 } else { 0.0 }),
            (|_, _| 14.0, |s, _| if s >= 60 { 135.0 } else { 0.0 }),
        ] {
            let late = |swing: f64, cut: u64| {
                let h = hues(100, 120, swing, cut, cn, turn);
                (60..100).find(|&s| (h[s] - turn(s as u64, 0)).abs() < 15.0).unwrap_or(100) - 60
            };
            let (held, new, without) = (late(4.0, u64::MAX), late(4.0, 60), late(0.0, 60));
            println!("fields until a hue turned by {} is right: {new} in another picture, {held} in the same one, {without} without the hold", turn(60, 0));
            assert!(new <= without + 1, "{new} fields, {without} without the hold");
            assert!(held > new, "the hold does nothing here, so this tests nothing");
        }
    }

    fn flat(re: f32) -> Row {
        Row { re: [re; P], im: [0.0; P] }
    }

    #[test]
    fn average_lets_go_of_a_changed_colour_and_fades_without_signal() {
        let (mut mean, mut var) = (flat(0.0), [1.0; P]);
        for _ in 0..10 {
            update(&flat(1.0), 1.0, 0.03, 0.0, FAR.1, &mut mean, &mut var);
        }
        assert!((mean.re[5] - 1.0).abs() < 0.02);
        // Another colour: gone within one field.
        let share = update(&flat(-0.5), 1.0, 0.03, 0.0, FAR.1, &mut mean, &mut var);
        assert!(share > 0.9 && (mean.re[5] + 0.5).abs() < 0.05, "{share} {}", mean.re[5]);
        // No signal: held at first, gone after 0.3 s.
        let mut out = EMPTY;
        let mut shown = Vec::new();
        for _ in 0..18 {
            update(&EMPTY, 0.0, 1e6, 0.0, FAR.1, &mut mean, &mut var);
            shrink(&mean, &var, 1.0, &EMPTY, &mut out);
            shown.push(out.re[5]);
        }
        assert!(shown[1] < -0.3 && shown[17].abs() < 0.02, "{shown:?}");
    }
}
