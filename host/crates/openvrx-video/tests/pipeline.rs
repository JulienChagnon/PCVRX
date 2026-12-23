// SPDX-License-Identifier: GPL-3.0-or-later
//! Pipeline: streaming (line by line) output is bit-identical to field
//! mode, rows update as lines arrive, presets decode a picture correctly,
//! configs round-trip through serde.

mod common;

use common::*;
use openvrx_core::quality::damage;
use openvrx_core::{Field, Frame, LineRecord, VideoStandard};
use openvrx_video::metrics::{psnr, Region};
use openvrx_video::pipeline::{VideoConfig, VideoPipeline};
use openvrx_video::testgen::{add_clicks, add_noise, Scene};
use openvrx_video::util::Rng;

/// Noisy lines with clicks and a few lost lines, from a moving scene.
fn lines(std: VideoStandard, fields: u64) -> (Vec<LineRecord>, Vec<openvrx_video::testgen::YuvImage>) {
    let p = std.params();
    let enc = encoder(std);
    let scene = Scene::new(4, (1.0, 0.25), (3.0, 1.0));
    let mut rng = Rng::new(17);
    let mut out = Vec::new();
    let mut pics = Vec::new();
    for seq in 0..fields {
        let pic = scene.render(p.active_width(), p.frame_height(), seq as f64);
        for mut l in encode(&enc, &pic, seq) {
            if rng.uniform() < 0.01 {
                continue; // lost line
            }
            add_noise(&mut l, 1.5, &mut rng);
            if rng.uniform() < 0.1 {
                add_clicks(&mut l, 2, &mut rng);
            }
            out.push(l);
        }
        pics.push(pic);
    }
    (out, pics)
}

fn same(a: &Frame, b: &Frame) -> bool {
    a.y == b.y && a.u == b.u && a.v == b.v && a.damage == b.damage && a.row_source == b.row_source
}

/// After a dip the receiver may start a field and leave it a few lines later,
/// or jump to the end of one: the picture before it stays, no black one.
#[test]
fn a_field_without_picture_lines_is_not_shown() {
    for std in VideoStandard::ALL {
        let (recs, _) = lines(std, 6);
        // `cut`: where field 2 breaks off. In "last line" one line ends both
        // that field, which has a picture, and its own, which has none.
        for (what, cut, keep) in [("start", 400, 0..9u16), ("end", 400, 248..400), ("last line", 200, 400..400)] {
            let recs = recs.iter().filter(|l| match l.field_seq {
                2 => l.field_line < cut,
                3 => {
                    let last = l.field_line as usize + 1 == std.params().field_lines(l.parity);
                    keep.contains(&l.field_line) || (keep.is_empty() && last)
                }
                _ => true,
            });
            for name in ["low_latency", "raw"] {
                let mut cfg = VideoConfig::preset(name, std).unwrap();
                cfg.streaming = true;
                cfg.emit_frames = true;
                let mut p = VideoPipeline::new(&cfg);
                let (mut seen, mut dark) = (Vec::new(), 0);
                for l in recs.clone() {
                    let out = p.push_combined_line(l);
                    seen.extend(out.frames_completed.iter().map(|f| f.meta.field_seq));
                    // What the display shows from the second field on.
                    if l.field_seq >= 2 && out.updated_rows.is_some() {
                        let f = p.current_frame();
                        let mid = f.width * (f.height / 4)..f.width * (f.height * 3 / 4);
                        let lost = f.damage[mid.clone()].iter().filter(|&&d| d == damage::LOST).count();
                        dark += (lost * 2 > mid.len()) as usize;
                    }
                }
                assert_eq!(seen, [0, 1, 2, 4, 5][..seen.len()], "{std:?} {name} {what}");
                assert!(seen.len() >= 4, "{std:?} {name} {what}: {seen:?}");
                assert_eq!((dark, p.stats().stubs), (0, 1), "{std:?} {name} {what}");
            }
        }
    }
}

#[test]
fn split_chroma_keeps_stock_repair_and_returns_to_stock() {
    for std in VideoStandard::ALL {
        let (recs, _) = lines(std, 8);
        for cfg in [VideoConfig::low_latency(std), VideoConfig::balanced(std), VideoConfig::quality(std)] {
            let mut stock = VideoPipeline::new(&cfg);
            let mut split = VideoPipeline::new(&cfg);
            let mut changed = false;
            let mut strong = false;
            for mut line in recs.iter().cloned() {
                let seq = line.field_seq;
                line.quality.cn_db = match seq {
                    0 | 1 => 0.0,
                    2..=4 => 5.0,
                    _ => 20.0,
                };
                let wide = line.samples.clone();
                if seq <= 4 {
                    line.samples[std.params().burst_range()].fill(0.0);
                }
                let a = stock.push_combined_line(&line);
                line.chroma_input = Some(wide);
                let b = split.push_combined_line(&line);
                assert_eq!(a.updated_rows, b.updated_rows);
                assert_eq!(a.frames_completed.len(), b.frames_completed.len());
                for (x, y) in a.frames_completed.iter().zip(&b.frames_completed) {
                    assert_eq!(x.damage, y.damage);
                    assert!(x.y == y.y);
                    match x.meta.field_seq {
                        0 | 1 => assert!(same(x, y)),
                        2..=4 => changed |= x.u != y.u,
                        7 => {
                            strong = true;
                            if cfg.denoise.temporal == openvrx_video::denoise::TemporalMode::Off {
                                assert!(same(x, y));
                            }
                        }
                        _ => {}
                    }
                }
            }
            assert!(changed && strong);
        }
    }
}

#[test]
fn streaming_equals_field_mode() {
    for std in VideoStandard::ALL {
        let (recs, _) = lines(std, 8);
        let single_line = VideoConfig {
            stream_batch_lines: 1,
            ..VideoConfig::balanced(std)
        };
        for (name, cfg) in [
            ("balanced, every line", single_line),
            ("low_latency", VideoConfig::low_latency(std)),
            ("balanced", VideoConfig::balanced(std)),
            ("quality", VideoConfig::quality(std)),
            ("raw", VideoConfig::raw(std)),
        ] {
            // Streaming, line by line.
            let mut sp = VideoPipeline::new(&cfg);
            let mut streamed = Vec::new();
            let mut updates = 0usize;
            for r in &recs {
                let o = sp.push_line(r.clone());
                if let Some(rows) = o.updated_rows {
                    assert!(rows.end <= sp.current_frame().height);
                    updates += 1;
                }
                streamed.extend(o.frames_completed);
            }
            streamed.extend(sp.flush());
            // Field mode.
            let mut fields: Vec<Field> = Vec::new();
            let mut cur: Option<Field> = None;
            for r in &recs {
                let new = cur.as_ref().map(|f| (f.seq, f.parity) != (r.field_seq, r.parity)).unwrap_or(true);
                if new {
                    if let Some(f) = cur.take() {
                        fields.push(f);
                    }
                    cur = Some(Field::new(std, r.field_seq, r.parity));
                }
                cur.as_mut().unwrap().put_line(r);
            }
            fields.extend(cur);
            let mut fp = VideoPipeline::new(&cfg);
            let mut offline = Vec::new();
            for f in fields {
                offline.extend(fp.push_field(f));
            }
            offline.extend(fp.flush());
            assert_eq!(streamed.len(), offline.len(), "{std:?} {name}");
            for (a, b) in streamed.iter().zip(&offline) {
                assert_eq!(a.meta.field_seq, b.meta.field_seq);
                assert!(same(a, b), "{std:?} {name}: field {} differs", a.meta.field_seq);
            }
            // Rows were updated many times per field (once per batch of
            // lines; the quality preset uses larger batches).
            let per_field = (200 / cfg.stream_batch_lines.max(1)).min(15);
            assert!(updates > per_field * streamed.len(), "{std:?} {name}: {updates} updates");
        }
    }
}

/// Largest number of frame rows the updated rows trail the newest line by.
fn row_lag(cfg: &VideoConfig, std: VideoStandard) -> isize {
    let p = std.params();
    let (recs, _) = lines(std, 3);
    let mut sp = VideoPipeline::new(cfg);
    let mut max_lag = 0isize;
    for r in &recs {
        let fl = r.field_line as isize;
        let o = sp.push_line(r.clone());
        if r.field_seq < 2 {
            continue;
        }
        if let Some(rows) = o.updated_rows {
            if !o.frames_completed.is_empty() {
                continue;
            }
            // Output row of the newest received line vs. newest updated row.
            let first = p.first_active_field_line(r.parity) as isize;
            let newest_row = 2 * (fl - first) + p.field_row_offset(r.parity) as isize;
            max_lag = max_lag.max(newest_row - rows.end as isize);
        }
    }
    max_lag
}

#[test]
fn rows_follow_arriving_lines() {
    let std = VideoStandard::Pal;
    let cfg = |base: VideoConfig, chroma: bool| {
        let mut c = VideoConfig {
            stream_batch_lines: 1,
            ..base
        };
        c.denoise.chroma_nr = chroma;
        c
    };
    // Comb (2 lines) + dot grade (1, it needs the line below) + repair (2)
    // + deinterlace (2) + denoise (1-2): under 16 frame rows, about 0.5 ms
    // behind the newest line.
    let base = row_lag(&cfg(VideoConfig::balanced(std), false), std);
    assert!(base < 16, "row lag {base}");
    // The chroma smoother's vertical pass looks 3 box half-widths ahead:
    // Low latency caps it at 2 rows of sigma (6 rows more at most);
    // Balanced on a clean signal (sigma 3) about 9 rows more (it grows to
    // about 30 near threshold, where it pays most).
    let low = row_lag(&cfg(VideoConfig::low_latency(std), true), std);
    assert!(low <= base + 6, "low latency row lag {low} (without chroma smoothing {base})");
    let bal = row_lag(&cfg(VideoConfig::balanced(std), true), std);
    assert!(bal <= base + 9, "balanced row lag {bal} (without chroma smoothing {base})");
}

#[test]
fn presets_decode_the_picture() {
    for std in VideoStandard::ALL {
        let (recs, pics) = lines(std, 10);
        for cfg in [VideoConfig::low_latency(std), VideoConfig::balanced(std), VideoConfig::quality(std)] {
            let mut sp = VideoPipeline::new(&cfg);
            let mut frames = Vec::new();
            for r in &recs {
                frames.extend(sp.push_line(r.clone()).frames_completed);
            }
            let fr = frames.iter().find(|f| f.meta.field_seq == 8).expect("frame 8");
            let truth = &pics[8];
            let reg = Region::inset(fr.width, fr.height, 24, 12);
            let py = psnr(&fr.y, &truth.y, fr.width, reg, 1.0);
            let pu = psnr(&fr.u, &truth.u, fr.width, reg, 1.0);
            println!("{std:?} {}: Y {py:.2} dB, U {pu:.2} dB, timings {:?}", fr.meta.pipeline, sp.stats().last);
            assert!(py > 28.0, "{std:?} {} luma {py}", fr.meta.pipeline);
            assert!(pu > 30.0, "{std:?} {} chroma {pu}", fr.meta.pipeline);
        }
    }
}

#[test]
fn config_serde_roundtrip() {
    for name in ["low_latency", "balanced", "quality", "raw"] {
        let c = VideoConfig::preset(name, VideoStandard::Ntsc).unwrap();
        let s = serde_json::to_string(&c).unwrap();
        let back: VideoConfig = serde_json::from_str(&s).unwrap();
        assert_eq!(c, back);
    }
    let partial: VideoConfig = serde_json::from_str(r#"{"standard":"ntsc","deinterlace":"bob"}"#).unwrap();
    assert_eq!(partial.deinterlace, openvrx_video::DeinterlaceMethod::Bob);
}

