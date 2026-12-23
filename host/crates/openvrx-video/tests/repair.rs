// SPDX-License-Identifier: GPL-3.0-or-later
//! Repair safety rules and concealment quality on decoded fields.

use openvrx_core::quality::damage;
use openvrx_core::{VideoStandard, YuvField};
use openvrx_video::metrics::{mse, Region};
use openvrx_video::repair::{DensePatches, RepairConfig, Repairer};
use openvrx_video::testgen::{field_info, image_to_field, Scene};
use openvrx_video::util::Rng;

const STD: VideoStandard = VideoStandard::Pal;

fn field(scene: &Scene, seq: u64, t: f64) -> YuvField {
    let p = STD.params();
    let pic = scene.render(p.active_width(), p.frame_height(), t);
    image_to_field(&pic, STD, field_info(seq).0, seq)
}

/// Corrupts samples (+-0.5 luma) and flags them.
fn corrupt(f: &mut YuvField, k: usize, len: usize) {
    for i in k..k + len {
        f.y[i] += if i % 2 == 0 { 0.5 } else { -0.5 };
        f.u[i] = 0.3;
        f.damage[i] = damage::CLICK;
    }
}

#[test]
fn only_flagged_samples_change_and_clicks_are_concealed() {
    let scene = Scene::new(8, (0.0, 0.0), (0.0, 0.0));
    let mut rep = Repairer::new(STD, &RepairConfig::default());
    let mut rng = Rng::new(2);
    for seq in 0..6u64 {
        let truth = field(&scene, seq, 0.0);
        let mut f = truth.clone();
        for _ in 0..200 {
            let k = rng.below((f.y.len() - 8) as u64) as usize;
            corrupt(&mut f, k, 1 + rng.below(4) as usize);
        }
        let out = rep.repair_field(&f);
        for i in 0..f.y.len() {
            if f.damage[i] < damage::CLICK {
                assert_eq!((out.y[i], out.u[i], out.v[i]), (f.y[i], f.u[i], f.v[i]), "unflagged sample {i} changed");
            } else {
                assert!(out.damage[i] <= damage::REPAIRED);
            }
        }
        let r = Region::full(f.width, f.lines);
        let before = mse(&f.y, &truth.y, f.width, r);
        let after = mse(&out.y, &truth.y, f.width, r);
        let gain = 10.0 * (before / after).log10();
        println!("field {seq}: concealment gain {gain:.1} dB");
        if seq >= 2 {
            // Static scene: the previous same-parity field fills exactly.
            assert!(gain > 25.0, "field {seq}: concealment gain {gain:.1} dB");
        } else {
            assert!(gain > 10.0, "field {seq}: spatial concealment gain {gain:.1} dB");
        }
    }
}

#[test]
fn past_fill_stops_after_three_fields() {
    let scene = Scene::new(8, (0.0, 0.0), (0.0, 0.0));
    let cfg = RepairConfig::default();
    let mut rep = Repairer::new(STD, &cfg);
    let w = STD.params().active_width();
    // Field lines 40..45 lost in fields 2..=9, clean again from field 10.
    let mut filled = Vec::new();
    for seq in 0..12u64 {
        let truth = field(&scene, seq, 0.0);
        let mut f = truth.clone();
        let damaged = (2..=9).contains(&seq);
        if damaged {
            corrupt(&mut f, 40 * w, 5 * w);
        }
        let out = rep.repair_field(&f);
        if damaged {
            let k = 42 * w + w / 2;
            filled.push(out.y[k] != f.y[k]);
        }
    }
    let mut run = 0;
    let mut max_run = 0;
    for &fl in &filled {
        run = if fl { run + 1 } else { 0 };
        max_run = max_run.max(run);
    }
    assert!(max_run <= cfg.max_past_fields as usize, "filled {filled:?}");
    assert!(filled.iter().filter(|&&f| f).count() >= 3, "filled {filled:?}");
    assert!(!filled[filled.len() - 1], "still filling at the end: {filled:?}");
    // After clean fields the counter is back at zero.
    assert_eq!(rep.block_count(42, w / 2), 0);
}

#[test]
fn moving_dropout_uses_spatial_not_stale_past() {
    let scene = Scene::new(8, (6.0, 0.0), (0.0, 0.0));
    let mut rep = Repairer::new(STD, &RepairConfig::default());
    let w = STD.params().active_width();
    let mut last = (0.0, 0.0);
    for seq in 0..6u64 {
        let truth = field(&scene, seq, seq as f64);
        let mut f = truth.clone();
        corrupt(&mut f, 100 * w, w);
        let out = rep.repair_field(&f);
        let r = Region { x0: 16, x1: w - 16, y0: 100, y1: 101 };
        last = (mse(&out.y, &truth.y, w, r), mse(&f.y, &truth.y, w, r));
    }
    assert!(rep.last_field_stats().spatial_samples > 0);
    assert!(10.0 * (last.1 / last.0).log10() > 15.0, "{last:?}");
}

/// A field graded weak all over, with black and white streaks one line tall
/// on about a tenth of it. None of them is marked as damage.
fn weak_field(truth: &YuvField, rng: &mut Rng) -> YuvField {
    let mut f = truth.clone();
    f.damage.fill(damage::NOISY);
    f.quality.iter_mut().for_each(|q| q.cn_db = 3.0);
    let n = f.y.len() - 20;
    for i in 0..n / 100 {
        let k = rng.below(n as u64) as usize;
        for y in &mut f.y[k..k + 6 + rng.below(8) as usize] {
            *y = if i % 2 == 0 { 0.0 } else { 1.0 };
        }
    }
    f
}

#[test]
fn unmarked_streaks_in_a_weak_area_are_concealed_without_the_past() {
    // Fast motion, so a sample taken from an older field would show.
    let scene = Scene::new(8, (9.0, 4.0), (0.0, 0.0));
    let mut rep = Repairer::new(STD, &RepairConfig::default());
    let mut rng = Rng::new(5);
    for seq in 0..4u64 {
        let truth = field(&scene, seq, seq as f64);
        let f = weak_field(&truth, &mut rng);
        let out = rep.repair_field(&f);
        let r = Region::full(f.width, f.lines);
        let gain = 10.0 * (mse(&f.y, &truth.y, f.width, r) / mse(&out.y, &truth.y, f.width, r)).log10();
        println!("field {seq}: gain {gain:.1} dB");
        assert!(gain > 8.0, "field {seq}: gain {gain:.1} dB");
        assert_eq!(rep.last_field_stats().temporal_samples, 0);
        // The same field on its own gives the same picture.
        let alone = Repairer::new(STD, &RepairConfig::default()).repair_field(&f);
        assert_eq!(alone.y, out.y);
    }
}

#[test]
fn a_few_weak_grades_do_not_open_a_weak_area() {
    // Thin bright detail, graded weak only where it is.
    let truth = field(&Scene::new(8, (0.0, 0.0), (0.0, 0.0)), 0, 0.0);
    let mut f = truth.clone();
    f.quality.iter_mut().for_each(|q| q.cn_db = 3.0);
    let mut rng = Rng::new(6);
    for j in (4..f.lines - 4).step_by(6) {
        let k = j * f.width + 40 + rng.below(500) as usize;
        f.y[k..k + 12].fill(1.0);
        f.damage[k..k + 12].fill(damage::NOISY);
    }
    let out = Repairer::new(STD, &RepairConfig::default()).repair_field(&f);
    assert_eq!(out.y, f.y);
    assert_eq!(out.damage, f.damage);
}

#[test]
fn detail_four_lines_tall_survives_in_a_weak_area() {
    // Dark window panes, 4 lines by 10 samples, on a grey wall.
    let mut f = field(&Scene::new(8, (0.0, 0.0), (0.0, 0.0)), 0, 0.0);
    let (w, lines) = (f.width, f.lines);
    f.damage.fill(damage::NOISY);
    f.quality.iter_mut().for_each(|q| q.cn_db = 3.0);
    for j in 0..lines {
        for x in 0..w {
            f.y[j * w + x] = if j % 8 < 4 && x % 16 < 10 { 0.1 } else { 0.6 };
        }
    }
    let out = Repairer::new(STD, &RepairConfig::default()).repair_field(&f);
    assert_eq!(out.y, f.y);
}

#[test]
fn dense_patches_take_the_chosen_look() {
    let truth = field(&Scene::new(8, (0.0, 0.0), (0.0, 0.0)), 0, 0.0);
    let (w, lines) = (truth.width, truth.lines);
    // Weak all over, but broken only on lines 80 to 119: mostly black dashes.
    let mut f = truth.clone();
    f.damage.fill(damage::NOISY);
    f.quality.iter_mut().for_each(|q| q.cn_db = 3.0);
    let mut rng = Rng::new(10);
    for j in 80..120 {
        for x in (0..w - 12).step_by(12) {
            let v = if rng.below(100) < 65 { 0.0 } else { 0.8 };
            f.y[j * w + x..j * w + x + 12].fill(v);
        }
    }
    let run = |dense| Repairer::new(STD, &RepairConfig { dense, ..RepairConfig::default() }).repair_field(&f);
    let (dark, speckle, grey) = (run(DensePatches::Dark), run(DensePatches::Speckle), run(DensePatches::Grey));
    let patch = 90 * w + 60..110 * w - 60;
    let stats = |y: &[f32]| {
        let p = &y[patch.clone()];
        let m = p.iter().sum::<f32>() / p.len() as f32;
        (m, (p.iter().map(|v| (v - m).powi(2)).sum::<f32>() / p.len() as f32).sqrt())
    };
    let (raw, d, s, g) = (stats(&f.y), stats(&dark.y), stats(&speckle.y), stats(&grey.y));
    println!("mean, spread: raw {raw:?} dark {d:?} speckle {s:?} grey {g:?}");
    assert!(d.0 < 0.7 * raw.0, "the median goes dark");
    // Not every sample: where dashes happen to line up the patch is not dense.
    let left = patch.clone().filter(|&k| speckle.y[k] == f.y[k]).count() as f32 / patch.len() as f32;
    println!("speckle: {left:.3} left alone, spread {:.3}", s.1);
    assert!(left > 0.95, "speckle leaves the breakup: {left}");
    assert!((g.0 - raw.0).abs() < 0.05 && g.1 < 0.4 * raw.1, "grey is the local mean");
    // Away from the patch all three are the same picture, but for detail that
    // alternates from line to line as streaks do.
    for y in [&speckle.y, &grey.y] {
        let other = (0..lines * w).filter(|k| !(78 * w..122 * w).contains(k) && y[*k] != dark.y[*k]).count();
        assert!(other < lines * w / 100, "{other} samples differ outside the patch");
    }
}

#[test]
fn a_static_weak_area_still_takes_the_past_first() {
    let scene = Scene::new(8, (0.0, 0.0), (0.0, 0.0));
    let mut rep = Repairer::new(STD, &RepairConfig::default());
    let w = STD.params().active_width();
    let clean = field(&scene, 0, 0.0);
    rep.repair_field(&clean);
    rep.repair_field(&field(&scene, 1, 0.0));
    // A band with no carrier: nothing in it or beside it to go by.
    let mut f = field(&scene, 2, 0.0);
    let band = 80 * w..96 * w;
    f.y[band.clone()].fill(0.0);
    f.damage[band].fill(damage::SEVERE);
    f.quality.iter_mut().for_each(|q| q.cn_db = -5.0);
    let out = rep.repair_field(&f);
    let row = 88 * w..89 * w;
    assert_eq!(out.y[row.clone()], clean.y[row]);
}

#[test]
fn weak_grades_on_a_line_with_good_cn_change_nothing() {
    let truth = field(&Scene::new(8, (0.0, 0.0), (0.0, 0.0)), 0, 0.0);
    let mut f = weak_field(&truth, &mut Rng::new(7));
    for cn in [16.0, f32::NAN] {
        f.quality.iter_mut().for_each(|q| q.cn_db = cn);
        let out = Repairer::new(STD, &RepairConfig::default()).repair_field(&f);
        assert_eq!((&out.y, &out.damage), (&f.y, &f.damage), "C/N {cn}");
    }
}

#[test]
fn a_gap_of_four_lost_lines_is_filled_from_its_edges() {
    let truth = field(&Scene::new(8, (0.0, 0.0), (0.0, 0.0)), 0, 0.0);
    let mut f = truth.clone();
    let gap = 60 * f.width..64 * f.width;
    f.y[gap.clone()].fill(0.0);
    f.damage[gap.clone()].fill(damage::LOST);
    let out = Repairer::new(STD, &RepairConfig::default()).repair_field(&f);
    assert!(out.damage[gap].iter().all(|&d| d <= damage::REPAIRED));
    let r = Region { x0: 0, x1: f.width, y0: 60, y1: 64 };
    let gain = 10.0 * (mse(&f.y, &truth.y, f.width, r) / mse(&out.y, &truth.y, f.width, r)).log10();
    assert!(gain > 10.0, "gain {gain:.1} dB");
}
