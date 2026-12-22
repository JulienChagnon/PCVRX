// SPDX-License-Identifier: GPL-3.0-or-later
//! The Wi-Fi adapter's gain loop: level meter and decision, no I/O.
//!
//! The chip's own AGC is Wi-Fi's (it acts on packets) and leaves an analog
//! FPV signal at its starting gain, so the adapter always runs at a fixed
//! gain and OpenVRX moves it.
//!
//! What limits a strong signal is not the ADC's rails but the analog stages
//! before it: they compress, and the level then stops near a ceiling well
//! below full scale. Samples never reach the rails, so clipping alone does
//! not show it; the level does. The loop therefore keeps the RMS of the
//! stronger antenna, in the adapter's own 12-bit counts, inside a band
//! under that ceiling:
//!
//! - inside the band: nothing moves (a gain change is a level step in the
//!   picture chain, so the band is wide);
//! - over it: straight to the gain that brings the level nearest the band's
//!   middle, since the level follows the gain dB for dB;
//! - near the ceiling that is no longer true and the level does not say how
//!   far over it is: a fixed number of steps down, then another look;
//! - under it: up, but only when the strongest signal of the last quarter
//!   second is under it too, and to the gain that suits that one.
//!
//! Down at once and up late, because the signal of a moving transmitter
//! fades by many dB within one field when it is near: a loop that follows
//! each fade is always one behind, and the next peak meets too much gain.
//! Little is lost by waiting: a near signal has C/N to spare in its fades,
//! and a far one rests at the most gain anyway.
//!
//! Peaks at the rails with a moderate RMS (Wi-Fi bursts over a weak video
//! signal) take one step down and keep the loop from climbing back to that
//! gain for a while.

use openvrx_core::Complex32;
use std::collections::VecDeque;

/// The gain register's values the loop uses, strongest gain first. Larger
/// value, less gain; one unit is [`gain_step_db`].
const GAINS: [i32; 12] = [0x1C, 0x20, 0x24, 0x28, 0x2C, 0x30, 0x34, 0x3C, 0x40, 0x44, 0x48, 0x4C];
/// Register value of 0 dB, and of the most gain.
const REG_0DB: i32 = 0x50;
const REG_MAX_GAIN: i32 = 0x1C;

/// Gain the bridge starts at under the gain loop.
pub const AGC_START_DB: f32 = 30.0;

/// One video field: the loop looks at the level over this long (s).
const FIELD_S: f64 = 1.0 / 59.94;
/// 12-bit counts per unit of the unpacked samples (`wsdr::unpack_bank`).
const COUNTS: f64 = 4.0;
/// |I| or |Q| at or past this, in unpacked units, is at the ADC's rail.
const RAIL: f32 = 496.0;

/// dB per register unit, from the range the bridge reports (0: not known).
pub fn gain_step_db(gain_max: f64) -> f64 {
    if gain_max > 0.0 {
        gain_max / (REG_0DB - REG_MAX_GAIN) as f64
    } else {
        0.95
    }
}

/// One antenna's samples over a bank, as unpacked.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BankLevel {
    /// Mean (the LO leakage), unpacked units.
    pub mean: Complex32,
    /// Power around that mean, unpacked units squared.
    pub var: f64,
    /// Share of samples at the rails.
    pub rail: f64,
}

impl BankLevel {
    /// Everything the front end wants to know of a bank, in one pass.
    ///
    /// The sums run in `LANES` independent f32 accumulators, which the
    /// compiler vectorises (running f64 totals it does not), and go to f64
    /// every `CHUNK` samples, before f32 rounding matters.
    pub fn of(x: &[Complex32]) -> BankLevel {
        const LANES: usize = 8;
        const CHUNK: usize = 32 * LANES;
        if x.is_empty() {
            return BankLevel::default();
        }
        let (mut re, mut im, mut p, mut rail) = (0.0f64, 0.0f64, 0.0f64, 0u64);
        for chunk in x.chunks(CHUNK) {
            let (mut cr, mut ci, mut cp, mut cn) = ([0f32; LANES], [0f32; LANES], [0f32; LANES], [0u32; LANES]);
            let mut add = |l: usize, z: Complex32| {
                cr[l] += z.re;
                ci[l] += z.im;
                cp[l] += z.re * z.re + z.im * z.im;
                cn[l] += u32::from((z.re.abs() >= RAIL) | (z.im.abs() >= RAIL));
            };
            let whole = chunk.chunks_exact(LANES);
            // Fewer than LANES samples are left over: one per lane.
            whole.remainder().iter().enumerate().for_each(|(l, &z)| add(l, z));
            for v in whole {
                for l in 0..LANES {
                    add(l, v[l]);
                }
            }
            re += cr.iter().map(|&v| v as f64).sum::<f64>();
            im += ci.iter().map(|&v| v as f64).sum::<f64>();
            p += cp.iter().map(|&v| v as f64).sum::<f64>();
            rail += cn.iter().map(|&v| v as u64).sum::<u64>();
        }
        let n = x.len() as f64;
        let (re, im) = (re / n, im / n);
        BankLevel {
            mean: Complex32::new(re as f32, im as f32),
            var: (p / n - re * re - im * im).max(0.0),
            rail: rail as f64 / n,
        }
    }

    /// RMS around the mean, in 12-bit counts.
    pub fn rms(&self) -> f64 {
        self.var.sqrt() * COUNTS
    }
}

/// What the loop sees of one field at one gain.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Look {
    /// End of the field on the samples' own clock (s since the start).
    pub t: f64,
    pub gain_db: f32,
    /// Median over the field's banks of the louder antenna's RMS (counts).
    pub rms: f64,
    /// Mean share of samples at the rails, louder antenna.
    pub rail: f64,
}

/// The last field's banks, all at one gain.
#[derive(Clone, Debug, Default)]
pub struct LevelMeter {
    /// Samples received so far, in seconds.
    t: f64,
    gain_db: f32,
    /// Banks in a field.
    need: usize,
    /// (RMS, rail share) per bank, oldest first.
    banks: VecDeque<(f64, f64)>,
}

impl LevelMeter {
    /// One bank: `gain_db` as the bridge reported it (negative while a
    /// change is under way: the bank may be mixed and is left out).
    /// `n`: samples per antenna; `levels`: A and B (B all 0 if not there).
    pub fn add(&mut self, gain_db: f32, fs: f64, n: usize, levels: &[BankLevel; 2]) {
        if fs > 0.0 {
            self.t += n as f64 / fs;
        }
        if gain_db != self.gain_db {
            self.gain_db = gain_db;
            self.banks.clear();
        }
        if gain_db < 0.0 || n == 0 || fs <= 0.0 {
            return;
        }
        self.need = ((fs * FIELD_S / n as f64).round() as usize).max(1);
        let [a, b] = levels;
        self.push(a.rms().max(b.rms()), a.rail.max(b.rail));
    }

    fn push(&mut self, rms: f64, rail: f64) {
        while self.banks.len() >= self.need {
            self.banks.pop_front();
        }
        self.banks.push_back((rms, rail));
    }

    /// The last field, once there is a whole one since the last look.
    pub fn take(&mut self) -> Option<Look> {
        if self.need == 0 || self.banks.len() < self.need {
            return None;
        }
        let mut v: Vec<f64> = self.banks.iter().map(|b| b.0).collect();
        v.sort_by(f64::total_cmp);
        let n = v.len();
        let look = Look {
            t: self.t,
            gain_db: self.gain_db,
            rms: 0.5 * (v[(n - 1) / 2] + v[n / 2]),
            rail: self.banks.iter().map(|b| b.1).sum::<f64>() / n as f64,
        };
        self.banks.clear();
        Some(look)
    }
}

/// The decision (see the module's head).
#[derive(Clone, Debug)]
pub struct GainLoop {
    /// Index into [`GAINS`] of the gain asked for.
    k: usize,
    step_db: f64,
    /// The strongest gain allowed while `hold` looks last (rails).
    min_k: usize,
    hold: u32,
    /// The looks of the last [`GainLoop::MEMORY_S`]: (time, level the signal
    /// would have at 0 dB of gain, in dB over one count), oldest first.
    seen: VecDeque<(f64, f64)>,
}

impl GainLoop {
    /// The RMS band (counts). Wider than the largest gap in [`GAINS`], or
    /// the loop could hunt between two neighbours.
    const LO: f64 = 280.0;
    const HI: f64 = 800.0;
    /// From here the analog stages compress.
    const LIMIT: f64 = 1000.0;
    /// The level hardly rises past this, however strong the signal.
    const CEILING: f64 = 1200.0;
    /// Steps down at the limit, and at the ceiling.
    const DOWN: usize = 3;
    const DOWN_FAR: usize = 5;
    /// Share of samples at the rails that costs a step: a few isolated
    /// peaks are a click or two, not worth one.
    const RAIL_SHARE: f64 = 1e-3;
    /// Looks before a gain that hit the rails may be tried again (at least
    /// 8 s: a look takes a field or more).
    const RETRY: u32 = 500;
    /// How far back the gain remembers the strongest signal (s), and how
    /// much of that it must have seen before it goes up.
    const MEMORY_S: f64 = 0.25;
    const ENOUGH_S: f64 = 0.15;

    /// Starts at the gain nearest `gain_db`.
    pub fn new(gain_db: f32) -> GainLoop {
        let step_db = gain_step_db(0.0);
        let k = nearest(REG_0DB as f64 - (gain_db as f64 / step_db).round());
        GainLoop { k, step_db, min_k: 0, hold: 0, seen: VecDeque::new() }
    }

    /// The adapter's dB per register unit, once the bridge reported it.
    pub fn set_step_db(&mut self, step_db: f64) {
        self.step_db = step_db;
    }

    /// The gain asked for.
    pub fn gain_db(&self) -> f32 {
        ((REG_0DB - GAINS[self.k]) as f64 * self.step_db) as f32
    }

    /// Whether a bank reported at `gain_db` is at the gain asked for.
    pub fn is_at(&self, gain_db: f32) -> bool {
        ((gain_db - self.gain_db()).abs() as f64) < 0.5 * self.step_db
    }

    /// One look at a field captured at the gain asked for: moves the gain
    /// if needed, and says whether it did. `t`, `rms`, `rail`: see [`Look`].
    pub fn look(&mut self, t: f64, rms: f64, rail: f64) -> bool {
        let last = GAINS.len() - 1;
        let was = self.k;
        let gain = (REG_0DB - GAINS[was]) as f64 * self.step_db;
        // Also drops looks "after" this one: the meter's clock starts over
        // with the stream.
        self.seen.retain(|s| (0.0..Self::MEMORY_S).contains(&(t - s.0)));
        self.seen.push_back((t, 20.0 * uncompressed(rms).max(0.1).log10() - gain));
        self.hold = self.hold.saturating_sub(1);
        if self.hold == 0 {
            self.min_k = 0;
        }
        let railed = rail > Self::RAIL_SHARE;
        if railed {
            self.min_k = (was + 1).min(last);
            self.hold = Self::RETRY;
        }
        if rms >= Self::LIMIT {
            let down = if rms >= Self::CEILING { Self::DOWN_FAR } else { Self::DOWN };
            self.k = (was + down).min(last);
        } else {
            let target = 20.0 * (Self::LO * Self::HI).sqrt().log10();
            // The gain that brings a signal of `db` at 0 dB to the target.
            let gain_for = |db: f64| nearest(REG_0DB as f64 - (target - db) / self.step_db);
            let top = self.seen.iter().fold(f64::NEG_INFINITY, |m, s| m.max(s.1));
            if rms > Self::HI {
                self.k = nearest(GAINS[was] as f64 + (20.0 * rms.log10() - target) / self.step_db);
            } else if top + gain < 20.0 * Self::LO.log10() && t - self.seen[0].0 > Self::ENOUGH_S {
                self.k = gain_for(top).min(was);
            }
        }
        self.k = self.k.max(self.min_k);
        self.k != was
    }
}

/// The RMS (counts) a level would have without the analog stages'
/// compression, modelled as a soft limit at `TOP`. Near the limit the level
/// says little, so the answer is capped at about twice the limit.
fn uncompressed(rms: f64) -> f64 {
    const TOP: f64 = 1220.0;
    let y = (rms / TOP).min(0.985);
    y * TOP / (1.0 - y.powi(4)).powf(0.25)
}

/// Index of the gain nearest register value `reg` (the stronger of two
/// equally near).
fn nearest(reg: f64) -> usize {
    let d = |k: usize| (GAINS[k] as f64 - reg).abs();
    (1..GAINS.len()).fold(0, |best, k| if d(k) < d(best) { k } else { best })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(reg: i32) -> GainLoop {
        let g = GainLoop::new(((REG_0DB - reg) as f64 * 0.95) as f32);
        assert_eq!(GAINS[g.k], reg);
        g
    }

    /// A front end that compresses: the level of a signal `drive_db` (dB,
    /// counts at 0 dB of gain) at the loop's gain, soft limited at 1220.
    fn level(drive_db: f64, g: &GainLoop) -> f64 {
        let x = 10f64.powf((drive_db + g.gain_db() as f64) / 20.0);
        x / (1.0 + (x / 1220.0).powi(4)).powf(0.25)
    }

    /// The next field: one look, one field after the last.
    fn next(g: &mut GainLoop, rms: f64, rail: f64) -> bool {
        let t = g.seen.back().map_or(0.0, |s| s.0) + FIELD_S;
        g.look(t, rms, rail)
    }

    #[test]
    fn holds_in_the_band_and_moves_outside_it() {
        let mut g = at(0x30);
        for rms in [280.0, 500.0, 800.0] {
            assert!(!next(&mut g, rms, 0.0), "{rms}");
        }
        // Compressing: three steps down; at the ceiling: five.
        assert!(next(&mut g, 1050.0, 0.0));
        assert_eq!(GAINS[g.k], 0x40);
        let mut g = at(0x30);
        assert!(next(&mut g, 1210.0, 0.0));
        assert_eq!(GAINS[g.k], 0x48);
        // Weak: straight to the most gain once it has been weak for a
        // while, and quiet there.
        let mut g = at(0x30);
        let waited = (1..60).find(|_| next(&mut g, 20.0, 0.0)).unwrap();
        assert!((9..=11).contains(&waited), "{waited} fields");
        assert_eq!(GAINS[g.k], 0x1C);
        assert!(!next(&mut g, 80.0, 0.0));
        // The strongest signal leaves it at the least gain.
        let mut g = at(0x4C);
        assert!(!next(&mut g, 1215.0, 0.0));
        // The clock started over: old looks do not count, nor block it.
        let mut g = at(0x30);
        g.look(500.0, 500.0, 0.0);
        assert!(!g.look(0.0, 20.0, 0.0) && g.seen.len() == 1);
    }

    /// Deep fades from field to field, as near a moving transmitter: the
    /// gain goes to what the peaks need and stays; when the signal really
    /// goes, it follows.
    #[test]
    fn fades_do_not_move_the_gain_but_a_lost_signal_does() {
        let mut g = at(0x30);
        // Peaks at 30 dB, fades of up to 24 dB, no two fields alike.
        let fade = |n: usize| [0.0, 9.0, 17.0, 3.0, 24.0, 12.0, 6.0][n % 7];
        let moves = |g: &mut GainLoop, drive: f64, fields: usize| {
            (0..fields).filter(|&n| { let r = level(drive - fade(n), g); next(g, r, 0.0) }).count()
        };
        assert!(moves(&mut g, 30.0, 60) <= 2);
        let gain = g.gain_db();
        assert_eq!(moves(&mut g, 30.0, 600), 0);
        assert!(level(30.0, &g) < GainLoop::LIMIT);
        let up = (1..60).find(|_| { let r = level(0.0, &g); next(&mut g, r, 0.0) }).unwrap();
        assert!(up <= 16 && g.gain_db() > gain, "{up} fields");
    }

    /// Any level from any gain: settled within a few looks, then no change,
    /// and never left compressing while a lower gain exists.
    #[test]
    fn settles_from_any_gain_at_any_level_without_hunting() {
        for tenth in -100..900 {
            let drive = tenth as f64 / 10.0;
            for reg in GAINS {
                let mut g = at(reg);
                let changes: Vec<usize> = (0..200).filter(|_| { let r = level(drive, &g); next(&mut g, r, 0.0) }).collect();
                assert!(changes.len() < 6 && changes.iter().all(|&n| n < 40),"drive {drive} from {reg:#x}: {changes:?}");
                let end = level(drive, &g);
                assert!(end < GainLoop::LIMIT || GAINS[g.k] == 0x4C, "drive {drive} from {reg:#x}: {end}");
            }
        }
    }

    /// Weak by RMS, with bursts that reach the rails at the gain the RMS
    /// asks for: settles one step under it, with a rare retry at most.
    #[test]
    fn peaks_at_the_rails_do_not_make_it_cycle() {
        let mut g = at(0x30);
        let mut changes = Vec::new();
        for k in 0..2000 {
            let db = g.gain_db() as f64;
            let rail = if db > 43.0 { 0.004 } else { 0.0 };
            if next(&mut g, 280.0 * 10f64.powf((db - 41.0) / 20.0), rail) {
                changes.push(k);
            }
        }
        assert!(g.gain_db() < 43.0, "{}", g.gain_db());
        assert!(changes.iter().filter(|&&k| k > 5).count() <= 8, "{changes:?}");
        // The level alone would go back up: not before the retry.
        let mut g = at(0x20);
        assert!(next(&mut g, 300.0, 0.01));
        assert_eq!(GAINS[g.k], 0x24);
        for _ in 0..GainLoop::RETRY - 1 {
            assert!(!next(&mut g, 200.0, 0.0));
        }
        assert!(next(&mut g, 200.0, 0.0));
    }

    /// The gain asked for survives the trip to the bridge ("%.1f" dB there,
    /// a register value back) on both chip families' steps.
    #[test]
    fn gains_survive_the_bridge_text() {
        for (gain_max, step) in [(49.4, 0.95), (52.0, 1.0)] {
            assert!((gain_step_db(gain_max) - step).abs() < 1e-9);
            for k in 0..GAINS.len() {
                let mut g = at(GAINS[k]);
                g.set_step_db(step);
                let sent: f64 = format!("{:.1}", g.gain_db()).parse().unwrap();
                let reg = REG_0DB - (sent / step).round() as i32;
                assert_eq!(reg, GAINS[k]);
                assert!(g.is_at(((REG_0DB - reg) as f64 * step) as f32));
                assert!(!g.is_at(((REG_0DB - reg - 1) as f64 * step) as f32));
            }
        }
    }

    #[test]
    fn meter_reads_the_louder_antenna_without_dc_over_one_field() {
        let tone = |amp: f32, dc: f32| -> Vec<Complex32> {
            (0..8192).map(|k| Complex32::from_polar(amp, k as f32 * 0.9) + Complex32::new(dc, -dc)).collect()
        };
        let (a, b) = (tone(25.0, 30.0), tone(100.0, 5.0));
        let add = |m: &mut LevelMeter, gain_db: f32, fs: f64, a: &[Complex32], b: &[Complex32]| {
            m.add(gain_db, fs, a.len(), &[BankLevel::of(a), BankLevel::of(b)])
        };
        let mut m = LevelMeter::default();
        assert_eq!(m.take(), None);
        for _ in 0..40 {
            add(&mut m, 30.4, 20e6, &a, &b);
            assert_eq!(m.take(), None);
        }
        add(&mut m, 30.4, 20e6, &a, &b);
        let l = m.take().unwrap();
        // 100 units are 400 counts of the 12-bit ADC.
        assert!((l.rms - 400.0).abs() < 0.5 && l.rail == 0.0 && l.gain_db == 30.4, "{l:?}");
        assert_eq!(m.take(), None);
        // A gain change starts over; its mixed bank counts for neither.
        for _ in 0..40 {
            add(&mut m, 30.4, 20e6, &a, &b);
        }
        add(&mut m, -1.0, 20e6, &a, &b);
        for _ in 0..40 {
            add(&mut m, 26.6, 20e6, &b, &a);
        }
        assert_eq!(m.take(), None);
        add(&mut m, 26.6, 20e6, &b, &a);
        assert_eq!(m.take().unwrap().gain_db, 26.6);
        // Only the newest field counts when nobody looked for a while.
        for x in [&b, &a] {
            for _ in 0..81 {
                add(&mut m, 26.6, 40e6, x, &[]);
            }
        }
        assert!((m.take().unwrap().rms - 100.0).abs() < 0.5);
        // Samples at the rails.
        let loud: Vec<Complex32> = (0..100).map(|k| Complex32::new(if k < 3 { 511.0 } else { 0.0 }, 0.0)).collect();
        assert!((BankLevel::of(&loud).rail - 0.03).abs() < 1e-9);
    }

    /// Decisions and levels against a reference model's, from files it
    /// wrote: `loop.jsonl` ({"start": reg, "looks": [[t, rms, rail, reg after],
    /// ..]}) and `banks.jsonl` ({"file", "offset", "bytes", "flags",
    /// "rms": [a, b]}, raw adapter words).
    /// OPENVRX_GAIN_CASES=DIR cargo test -p openvrx gain_reference -- --ignored --nocapture
    #[test]
    #[ignore]
    fn gain_reference() {
        use std::io::{Read, Seek, SeekFrom};
        let dir = std::path::PathBuf::from(std::env::var("OPENVRX_GAIN_CASES").expect("OPENVRX_GAIN_CASES"));
        let rows = |name: &str| -> Vec<serde_json::Value> {
            let text = std::fs::read_to_string(dir.join(name)).unwrap();
            text.lines().map(|l| serde_json::from_str(l).unwrap()).collect()
        };
        let (mut looks, mut moves) = (0, 0);
        let cases = rows("loop.jsonl");
        for c in &cases {
            let mut g = at(c["start"].as_i64().unwrap() as i32);
            for (n, l) in c["looks"].as_array().unwrap().iter().enumerate() {
                moves += g.look(l[0].as_f64().unwrap(), l[1].as_f64().unwrap(), l[2].as_f64().unwrap()) as u32;
                looks += 1;
                assert_eq!(GAINS[g.k] as i64, l[3].as_i64().unwrap(), "{} look {n}: {l}", c["name"]);
            }
        }
        assert!(looks > 0 && moves > 0);
        eprintln!("{} runs, {looks} looks, {moves} gain changes: all the same", cases.len());

        let (mut a, mut b) = (Vec::new(), Vec::new());
        let mut worst = 0.0f64;
        let banks = rows("banks.jsonl");
        for c in &banks {
            let mut f = std::fs::File::open(c["file"].as_str().unwrap()).unwrap();
            f.seek(SeekFrom::Start(c["offset"].as_u64().unwrap())).unwrap();
            let mut data = vec![0u8; c["bytes"].as_u64().unwrap() as usize];
            f.read_exact(&mut data).unwrap();
            openvrx_hw::wsdr::unpack_bank(&data, c["flags"].as_u64().unwrap() as u32, &mut a, &mut b);
            for (x, want) in [&a, &b].into_iter().zip(c["rms"].as_array().unwrap()) {
                let want = want.as_f64().unwrap();
                worst = worst.max((BankLevel::of(x).rms() / want - 1.0).abs());
            }
        }
        assert!(!banks.is_empty() && worst < 1e-4, "level off by {worst}");
        eprintln!("{} banks: levels within {worst:.1e} of the reference", banks.len());
    }
}
