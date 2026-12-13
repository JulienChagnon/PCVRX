// SPDX-License-Identifier: GPL-3.0-or-later
use super::*;

/// Track the wide burst even while the stock path is selected.
#[derive(Default)]
struct Rows {
    weight: Vec<f32>,
    uv: Vec<[f32; 2]>,
    stride: usize,
    delay: f32,
}

pub(crate) struct Split {
    rows: Rows,
    tracker: BurstTracker,
    gate: openvrx_core::records::ChromaGate,
}

impl Split {
    pub(super) fn new(tracker: BurstTracker) -> Self {
        Self { tracker, gate: Default::default(), rows: Rows::default() }
    }

    pub(super) fn reset(&mut self) {
        self.tracker.reset();
        self.gate = Default::default();
    }

    pub(super) fn begin(&mut self, lines: usize) {
        self.rows.weight.clear();
        if self.rows.stride > 0 {
            self.rows.weight.resize(lines, 0.0);
        }
    }

    pub(super) fn step(&mut self, field: &Field, n: usize, first: usize, k: &Kernel, core: Range<usize>) {
        let q = field.quality[n];
        let line = &field.chroma_input[n * field.width..(n + 1) * field.width];
        let burst = (!q.flags.contains(LineFlags::VBI)).then(|| {
            measure_burst(line, field.damage_line(n), core, &k.osc_c, &k.osc_s)
        });
        let lc = self.tracker.step(burst, q.noise_ire);
        let Some((low, high)) = self.gate.update(q.cn_db) else { return };
        let confidence = 1.0 - smoothstep(22.0, 38.0, self.tracker.phase_noise_deg() as f32);
        // Keep some stock colour even at high confidence to limit noise
        // and hue excursions as the two estimates diverge.
        let mix = 0.85 * smoothstep(1.0, 3.0, low)
            * (1.0 - smoothstep(11.0, 14.0, high))
            * confidence;
        let lines = k.p.active_lines_per_field as usize;
        if mix == 0.0 || field.burst_only[n] || n < first || n >= first + lines || q.flags.contains(LineFlags::NO_CARRIER) {
            return;
        }
        // The mixer lowpass selects the subcarrier band directly. Keep one
        // complex sample per four grid samples, including control margins.
        let rows = &mut self.rows;
        let j = n - first;
        rows.weight.resize(lines, 0.0);
        rows.weight[j] = mix;
        rows.stride = (k.active.len() + 2 * UV_MARGIN).div_ceil(4) + 1;
        rows.delay = UV_MARGIN as f32 - k.chroma_delay;
        rows.uv.resize(rows.stride * lines, [0.0; 2]);
        let gain = 2.0 * lc.gain / (k.p.white_ire - k.p.black_ire);
        let (sin, cos) = lc.phase.sin_cos();
        let lp = &k.lp;
        // Modulate the lowpass once per line. Advance the centre phase
        // separately for PAL, whose sample rate differs slightly from 4fsc.
        let mut taps = [[0.0f32; 2]; 32];
        for (t, &h) in lp.iter().enumerate() {
            taps[t] = [h * k.osc_c[t], h * k.osc_s[t]];
        }
        for (i, dest) in rows.uv[j * rows.stride..(j + 1) * rows.stride].iter_mut().enumerate() {
            let x = k.active.start - UV_MARGIN + 4 * i - lp.len() / 2;
            // NTSC has a short front porch at the far right edge.
            let mut edge = [line[line.len() - 1]; 32];
            let src = line.get(x..x + 32).unwrap_or_else(|| {
                edge[..line.len() - x].copy_from_slice(&line[x..]);
                &edge
            });
            let mut a = [0.0; 4];
            let mut b = [0.0; 4];
            for t in 0..32 {
                a[t % 4] += src[t] * taps[t][0];
                b[t % 4] += src[t] * taps[t][1];
            }
            let (a, b) = (a.iter().sum::<f32>(), b.iter().sum::<f32>());
            let re = a * k.osc_c[x] - b * k.osc_s[x];
            let im = a * k.osc_s[x] + b * k.osc_c[x];
            let u = gain * (im * cos + re * sin);
            let v = gain * (re * cos - im * sin) * lc.vswitch;
            *dest = [u * k.sat_cos - v * k.sat_sin, u * k.sat_sin + v * k.sat_cos];
        }
    }

    /// Apply only to newly rendered rows. Temporal repair compares stock
    /// U/V as well as Y, so its input and history must remain untouched.
    pub(crate) fn apply(&self, frame: &mut openvrx_core::Frame, range: Range<usize>, off: usize) {
        let rows = &self.rows;
        if rows.weight.is_empty() {
            return;
        }
        for y in range {
            let j = (y.saturating_sub(off) / 2).min(rows.weight.len() - 1);
            let weight = rows.weight[j];
            if weight == 0.0 {
                continue;
            }
            let row = &rows.uv[j * rows.stride..(j + 1) * rows.stride];
            for x in 0..frame.width {
                let p = y * frame.width + x;
                if frame.damage[p] >= damage::REPAIRED {
                    continue;
                }
                let t = (x as f32 + rows.delay) * 0.25;
                let a = t as usize;
                let f = t - a as f32;
                let [u, v] = std::array::from_fn(|c| row[a][c] + f * (row[a + 1][c] - row[a][c]));
                frame.u[p] += weight * (u - frame.u[p]);
                frame.v[p] += weight * (v - frame.v[p]);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn switching_one_tracker_changes_stock_gain_on_return() {
        for std in VideoStandard::ALL {
            let p = std.params();
            let cfg = TrackerConfig { acc: true, killer: true, line_jitter_deg: 3.0 };
            let mut stock = BurstTracker::new(p, 32, cfg);
            let mut shared = stock.clone();
            let mut wide = stock.clone();
            let mut changed = 0;
            for n in 0..800 {
                let phase = std::f64::consts::TAU * p.fsc_per_sample() * p.samples_per_line as f64 * n as f64;
                let pal = if std == VideoStandard::Pal { std::f64::consts::FRAC_PI_4 } else { 0.0 };
                let (s, c) = (phase + if n % 2 == 0 { -pal } else { pal }).sin_cos();
                let burst = |amp| Some(BurstMeasure { re: -s * amp, im: c * amp, clean: true });
                let fade = (200..600).contains(&n);
                let narrow = burst(if fade { 0.3 } else { 20.0 });
                let side = burst(if fade { 11.0 } else { 20.0 });
                let a = stock.step(narrow, 1.0);
                let b = shared.step(if fade { side } else { narrow }, 1.0);
                let _ = wide.step(side, 1.0);
                if n >= 600 && (a.gain - b.gain).abs() > 0.05 {
                    changed += 1;
                }
            }
            eprintln!("{std:?} shared tracker changed gain on {changed} return lines");
            assert!(changed > 0);
        }
    }
}
