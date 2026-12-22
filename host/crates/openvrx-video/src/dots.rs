// SPDX-License-Identifier: GPL-3.0-or-later
//! Dot breakup grade on the decoded luma of a field.
//!
//! Dot breakup is the FM threshold effect's sparkles: the noise reaches the
//! carrier for a moment and the discriminator throws one line's picture far
//! off for a few samples. Two shapes, measured against the per-type truth:
//!
//! - At mid C/N, 1 to 3 px impulses along the line: the pixel stands out of
//!   its 3 px horizontal neighbourhood (`H_THR`).
//! - At weak C/N, wider blots on one line: the pixel stands out of BOTH the
//!   lines above and below in the same direction (`V_THR`). A picture edge
//!   lies between its neighbours, so it does not count. Only where the DSP
//!   already graded the pixel at least `damage::NOISY`.
//!
//! The DSP's per-sample grades see the composite line, where the colour
//! subcarrier forces a high threshold, and only one line at a time. Here the
//! luma is already separated from the chroma and the neighbouring lines of
//! the same field are at hand. Hits are graded at least `damage::CLICK`.

use openvrx_core::quality::damage;

/// Horizontal impulse: |Y - mean of the 3 px around it| (luma, 1.0 = 100 IRE).
/// 30 codes of the 0..255 field picture.
pub const H_THR: f32 = 30.0 / 255.0;
/// Vertical peak: how far the pixel stands out of both line neighbours.
/// 45 codes of the 0..255 field picture.
pub const V_THR: f32 = 45.0 / 255.0;

/// True unless OPENVRX_DOTS=off (for A/B tests against the old mask). Read
/// once per process.
pub fn enabled() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| !std::env::var("OPENVRX_DOTS").is_ok_and(|v| v == "off"))
}

/// Grades one line's damage `d` from its luma `row` and the luma of the
/// field lines above and below (None at the field's edges: no vertical test).
pub fn grade_row(up: Option<&[f32]>, row: &[f32], dn: Option<&[f32]>, d: &mut [u8]) {
    let w = row.len().min(d.len());
    for x in 0..w {
        let c = row[x];
        let mut hit = false;
        if x > 0 && x + 1 < w {
            let m = (row[x - 1] + c + row[x + 1]) / 3.0;
            hit = (c - m).abs() > H_THR;
        }
        // The vertical test also fires on thin horizontal picture detail (a sill
        // one field line tall), so it needs the receiver to have seen noise
        // there: a blot can only come from the noise reaching the carrier.
        if !hit && d[x] >= damage::NOISY {
            if let (Some(u), Some(n)) = (up, dn) {
                let (a, b) = (c - u[x], c - n[x]);
                hit = a.signum() == b.signum() && a.abs().min(b.abs()) > V_THR;
            }
        }
        if hit {
            d[x] = d[x].max(damage::CLICK);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn field(w: usize, rows: usize, v: f32) -> Vec<f32> {
        vec![v; w * rows]
    }

    /// Grades row j of field `y` (width w, `rows` rows) into `d`.
    fn grade(y: &[f32], w: usize, j: usize, rows: usize, d: &mut [u8]) {
        let up = (j > 0).then(|| &y[(j - 1) * w..j * w]);
        let dn = (j + 1 < rows).then(|| &y[(j + 1) * w..(j + 2) * w]);
        grade_row(up, &y[j * w..(j + 1) * w], dn, d);
    }

    #[test]
    fn flat_field_has_no_dots() {
        let (w, rows) = (16, 5);
        let y = field(w, rows, 0.5);
        let mut d = vec![0u8; w];
        grade(&y, w, 2, rows, &mut d);
        assert!(d.iter().all(|&v| v == 0));
    }

    #[test]
    fn single_pixel_impulse_is_a_dot() {
        let (w, rows) = (16, 5);
        let mut y = field(w, rows, 0.5);
        y[2 * w + 7] = 0.9;
        let mut d = vec![0u8; w];
        grade(&y, w, 2, rows, &mut d);
        assert_eq!(d[7], damage::CLICK);
    }

    #[test]
    fn wide_blot_on_one_line_is_a_dot() {
        let (w, rows) = (16, 5);
        let mut y = field(w, rows, 0.5);
        for x in 3..12 {
            y[2 * w + x] = 0.1;
        }
        let mut d = vec![damage::NOISY; w];
        grade(&y, w, 2, rows, &mut d);
        // Inside the blot the horizontal test is quiet, the vertical one fires.
        assert_eq!(d[7], damage::CLICK);
    }

    #[test]
    fn thin_line_on_clean_signal_is_not_a_dot() {
        let (w, rows) = (16, 5);
        let mut y = field(w, rows, 0.5);
        for x in 3..12 {
            y[2 * w + x] = 0.1;
        }
        let mut d = vec![0u8; w];
        grade(&y, w, 2, rows, &mut d);
        assert_eq!(d[7], 0);
    }

    #[test]
    fn horizontal_edge_is_not_a_dot() {
        let (w, rows) = (16, 5);
        let mut y = field(w, rows, 0.2);
        for k in 2 * w..rows * w {
            y[k] = 0.9;
        }
        // Row 2 is the first bright row: above is dark, below is bright.
        let mut d = vec![0u8; w];
        grade(&y, w, 2, rows, &mut d);
        assert!(d.iter().all(|&v| v == 0));
    }

    #[test]
    fn existing_grade_is_kept_when_higher() {
        let (w, rows) = (16, 5);
        let mut y = field(w, rows, 0.5);
        y[2 * w + 7] = 0.9;
        let mut d = vec![damage::LOST; w];
        grade(&y, w, 2, rows, &mut d);
        assert_eq!(d[7], damage::LOST);
    }
}
