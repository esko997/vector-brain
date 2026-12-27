//! Pure-Rust gray tray center-stripe estimator for charger docking lateral/yaw geometry.
//!
//! Given a raw grayscale frame (typically `320x240`, un-enhanced so the matte-black tray
//! channels flanking the bright center stripe retain crisp step contrast) and the 4 sub-pixel
//! virtual corners `[TL, TR, BR, BL]` of the charger backplate's white outer square, this module:
//! 1. Scans horizontal rows in the tray region below the backplate icon.
//! 2. Segments the bright center stripe bounded on BOTH sides by darker matte-black tray channels.
//! 3. Tracks the longest row-contiguous stripe chain and trims top/bottom end effects (pin glare
//!    and front-lip bevel).
//! 4. Fits two robust 2-pass trimmed lines `x_l = a_l * y + b_l` and `x_r = a_r * y + b_r`.
//! 5. Intersects them to obtain the vanishing point `(u_vp, v_vp)` and derives a scale-free
//!    lateral offset ratio `lateral_half_widths = -(a_l + a_r + 2 * tilt_corr) / (a_r - a_l)`.
//!
//! All metric outputs use `PROVISIONAL_STRIPE_WIDTH_MM` (unmeasured by caliper) and follow
//! `crate::charger_pose::ChargerPose3D` sign conventions. Unconvincing, clipped, occluded,
//! glare-flooded, or non-converging geometry returns `None`.

use crate::charger_pose::{POSE_HFOV_RAD, POSE_VFOV_RAD};

/// Provisional physical width of the charger tray's bright gray center stripe (mm).
/// Unmeasured by caliper; scaled proportionally if later calibrated on physical hardware.
pub const PROVISIONAL_STRIPE_WIDTH_MM: f32 = 32.0;

/// Estimated charger-frame lateral offset and plane yaw from the tray center stripe.
/// Sign conventions match `crate::charger_pose::ChargerPose3D`.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StripeEstimate {
    /// Provisional lateral offset of the camera from the tray stripe centerline (mm).
    /// Positive = camera is on the right side when facing the charger;
    /// Negative = camera is on the left side when facing the charger.
    pub lateral_mm: f32,
    /// Estimated yaw of the charger plane in the robot level frame (rad).
    /// Positive = vanishing point left of image center;
    /// Negative = vanishing point right of image center.
    pub normal_yaw_rad: f32,
    /// Scale-free lateral offset in units of `PROVISIONAL_STRIPE_WIDTH_MM / 2`.
    pub lateral_half_widths: f32,
    /// Intersected vanishing point `(u_vp, v_vp)` of the left and right stripe edges (pixels).
    pub vp_px: (f32, f32),
    /// Minimum inlier row count across the left and right trimmed line fits.
    pub inlier_rows: u16,
    /// Vertical span of fitted inlier rows divided by icon height.
    pub span_ratio: f32,
    /// Worst RMS line-fit residual (pixels) across the left and right edges.
    pub edge_rms_px: f32,
    /// Median contrast between the stripe interior and its darker adjacent tray flank (gray levels).
    pub contrast_gray: f32,
    /// Perspective widening slope `a_r - a_l` (pixels of width gained per downward image row).
    pub width_slope: f32,
    /// Heuristic quality score in `[0.0, 1.0]` reflecting span, edge straightness, and contrast.
    pub confidence: f32,
}

#[derive(Clone, Copy)]
struct StripeRow {
    y: f32,
    cx: f32,
    xl: f32,
    xr: f32,
    min_drop: f32,
    width: f32,
}

/// Estimate charger-frame lateral offset and plane yaw from the tray center stripe below
/// a detected white-square icon `corners = [TL, TR, BR, BL]`.
///
/// Prefer passing raw (un-enhanced) grayscale pixels; local shadow-lifting filters can raise
/// the dark matte-black tray flanks and reduce edge contrast. Returns `None` whenever the tray
/// is clipped, too small, occluded, glare-washed, or fails geometric sanity gates.
pub fn estimate(
    gray: &[u8],
    w: usize,
    h: usize,
    corners: [(f32, f32); 4],
) -> Option<StripeEstimate> {
    if w < 64 || h < 48 || gray.len() < w.saturating_mul(h) {
        return None;
    }
    for (px, py) in corners {
        if !px.is_finite() || !py.is_finite() {
            return None;
        }
    }
    let [tl, tr, br, bl] = corners;
    if tr.0 <= tl.0 + 6.0 || br.0 <= bl.0 + 6.0 || bl.1 <= tl.1 + 6.0 || br.1 <= tr.1 + 6.0 {
        return None;
    }

    let wf = w as f32;
    let hf = h as f32;
    let icon_cx = 0.25 * (tl.0 + tr.0 + br.0 + bl.0);
    let icon_bot = 0.5 * (bl.1 + br.1);
    let icon_w = 0.5 * ((tr.0 - tl.0).hypot(tr.1 - tl.1) + (br.0 - bl.0).hypot(br.1 - bl.1));
    let icon_h = 0.5 * ((bl.0 - tl.0).hypot(bl.1 - tl.1) + (br.0 - tr.0).hypot(br.1 - tr.1));
    let scale_ref = 0.5 * (icon_w + icon_h);

    // Reject icons too small to resolve tray edges or too close (tray clipped off bottom).
    if scale_ref < 18.0 || scale_ref > hf * 0.42 {
        return None;
    }

    let y_start_f = (icon_bot + 0.34 * icon_h).round();
    let y_end_f = (icon_bot + 1.28 * icon_h).round();
    if y_start_f < 0.0 || y_start_f >= (h.saturating_sub(10)) as f32 {
        return None;
    }
    let y_start = y_start_f as usize;
    let y_end = (y_end_f.max(0.0) as usize).min(h.saturating_sub(3));
    let min_rows = ((0.42 * icon_h).round() as usize).max(10);
    if y_end <= y_start || (y_end - y_start) < min_rows {
        return None;
    }

    let x_lo = ((icon_cx - 1.25 * icon_w).round().max(2.0) as usize).min(w.saturating_sub(3));
    let x_hi = ((icon_cx + 1.25 * icon_w).round().max(2.0) as usize).min(w.saturating_sub(3));
    if x_hi <= x_lo {
        return None;
    }
    let rw = x_hi - x_lo + 1;
    if rw < 20 {
        return None;
    }

    let flank_w = ((0.18 * icon_w).round() as usize).max(3);
    let min_run_w = (0.34 * icon_w).max(5.0);
    let max_run_w = 1.22 * icon_w;

    let mut sm = vec![0.0f32; rw];
    let mut sorted = vec![0.0f32; rw];
    let mut raw_rows: Vec<StripeRow> = Vec::with_capacity(y_end - y_start);

    for y in y_start..y_end {
        let row_off = y * w + x_lo;
        sm[0] = gray[row_off] as f32;
        for i in 1..(rw - 1) {
            sm[i] = 0.25
                * (gray[row_off + i - 1] as f32
                    + 2.0 * gray[row_off + i] as f32
                    + gray[row_off + i + 1] as f32);
        }
        sm[rw - 1] = gray[row_off + rw - 1] as f32;

        sorted.copy_from_slice(&sm);
        sorted.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let dark_base = sorted[rw / 5];
        let peak_v = sorted[((rw * 19) / 20).min(rw - 1)];
        let row_contrast = peak_v - dark_base;
        if row_contrast < 9.0 {
            continue;
        }
        let thr = dark_base + 0.48 * row_contrast;

        let mut best_cand: Option<StripeRow> = None;
        let mut i = 0usize;
        while i < rw {
            if sm[i] >= thr {
                let mut j = i;
                while j < rw && sm[j] >= thr {
                    j += 1;
                }
                let xl = if i > 0 && (sm[i] - sm[i - 1]).abs() > 1e-6 {
                    i as f32 - ((sm[i] - thr) / (sm[i] - sm[i - 1])).clamp(0.0, 1.0)
                } else {
                    i as f32
                };
                let xr = if j < rw && (sm[j - 1] - sm[j]).abs() > 1e-6 {
                    (j - 1) as f32 + ((sm[j - 1] - thr) / (sm[j - 1] - sm[j])).clamp(0.0, 1.0)
                } else {
                    (j - 1) as f32
                };
                let run_w = xr - xl;
                if run_w >= min_run_w && run_w <= max_run_w && i >= 3 && j + 3 <= rw {
                    let fl_l0 = i.saturating_sub(flank_w + 1);
                    let fl_l1 = i.saturating_sub(1).max(fl_l0 + 1);
                    let fl_r0 = (j + 1).min(rw - 1);
                    let fl_r1 = (j + flank_w + 1).min(rw);
                    if fl_r1 > fl_r0 {
                        let left_flank = mean_slice(&sm[fl_l0..fl_l1]);
                        let right_flank = mean_slice(&sm[fl_r0..fl_r1]);
                        let interior = mean_slice(&sm[i..j]);
                        let min_drop = (interior - left_flank).min(interior - right_flank);
                        if min_drop >= 8.0 && min_drop >= 0.42 * row_contrast {
                            let cx_abs = x_lo as f32 + 0.5 * (xl + xr);
                            let cand = StripeRow {
                                y: y as f32,
                                cx: cx_abs,
                                xl: x_lo as f32 + xl,
                                xr: x_lo as f32 + xr,
                                min_drop,
                                width: run_w,
                            };
                            if best_cand
                                .map_or(true, |b| (cx_abs - icon_cx).abs() < (b.cx - icon_cx).abs())
                            {
                                best_cand = Some(cand);
                            }
                        }
                    }
                }
                i = j;
            } else {
                i += 1;
            }
        }
        if let Some(c) = best_cand {
            raw_rows.push(c);
        }
    }

    if raw_rows.len() < min_rows {
        return None;
    }

    // Keep the longest row-contiguous chain with smooth center & width progression.
    let max_step_x = (0.14 * icon_w).max(3.0);
    let max_step_w = (0.16 * icon_w).max(3.5);
    let mut best_start = 0usize;
    let mut best_len = 0usize;
    let mut cur_start = 0usize;
    for idx in 1..raw_rows.len() {
        let prev = raw_rows[idx - 1];
        let cur = raw_rows[idx];
        let dy = cur.y - prev.y;
        let linked = dy <= 3.0
            && (cur.cx - prev.cx).abs() <= max_step_x * dy
            && (cur.width - prev.width).abs() <= max_step_w * dy;
        if !linked {
            let len = idx - cur_start;
            if len > best_len {
                best_start = cur_start;
                best_len = len;
            }
            cur_start = idx;
        }
    }
    let last_len = raw_rows.len() - cur_start;
    if last_len > best_len {
        best_start = cur_start;
        best_len = last_len;
    }
    if best_len < min_rows {
        return None;
    }

    let chain = &raw_rows[best_start..(best_start + best_len)];
    let trim_n = chain.len() / 8;
    let core = if chain.len() >= 2 * trim_n + 8 {
        &chain[trim_n..(chain.len() - trim_n)]
    } else {
        chain
    };

    let pts_l: Vec<(f32, f32)> = core.iter().map(|r| (r.y, r.xl)).collect();
    let pts_r: Vec<(f32, f32)> = core.iter().map(|r| (r.y, r.xr)).collect();

    let (al, bl, rms_l, nl, y_l0, y_l1) = fit_line_trimmed(&pts_l, 1.5)?;
    let (ar, br, rms_r, nr, y_r0, y_r1) = fit_line_trimmed(&pts_r, 1.5)?;

    let edge_rms_px = rms_l.max(rms_r);
    if edge_rms_px > 1.10 {
        return None;
    }

    let inlier_rows_usize = nl.min(nr);
    let y_top = y_l0.max(y_r0);
    let y_bot = y_l1.min(y_r1);
    let y_span = y_bot - y_top;
    let span_ratio = y_span / icon_h;
    if inlier_rows_usize < 8 || span_ratio < 0.40 {
        return None;
    }

    // Perspective widening gate: approaching horizontal tray stripe must widen downward.
    let width_slope = ar - al;
    if !(0.27..=0.72).contains(&width_slope) {
        return None;
    }

    let w_top = (ar * y_top + br) - (al * y_top + bl);
    let w_bot = (ar * y_bot + br) - (al * y_bot + bl);
    if w_top < min_run_w * 0.9 || (w_bot - w_top) < 3.0 {
        return None;
    }

    // Extrapolated top centerline at icon bottom must stay aligned near the backplate icon.
    let x_center_at_bot = 0.5 * ((al + ar) * icon_bot + (bl + br));
    if (x_center_at_bot - icon_cx).abs() > 0.42 * icon_w {
        return None;
    }

    // Vanishing point of the two parallel tray-stripe edges.
    let v_vp = (br - bl) / (al - ar);
    let u_vp = al * v_vp + bl;
    if !u_vp.is_finite() || !v_vp.is_finite() {
        return None;
    }
    if v_vp >= icon_bot - 0.25 * icon_h || v_vp < 0.22 * hf || v_vp > 0.62 * hf {
        return None;
    }

    let cx = 0.5 * wf;
    let cy = 0.5 * hf;
    let fx = (0.5 * wf) / (0.5 * POSE_HFOV_RAD).tan();
    let fy = (0.5 * hf) / (0.5 * POSE_VFOV_RAD).tan();

    let p_rel = ((v_vp - cy) / fy).atan();
    let normal_yaw_rad = -(((u_vp - cx) * p_rel.cos()) / fx).atan();
    if !normal_yaw_rad.is_finite() || normal_yaw_rad.abs() > 0.85 {
        return None;
    }

    let a_center = 0.5 * (al + ar);
    let a_center_corr = a_center + (fx / fy) * normal_yaw_rad.tan() * p_rel.sin();
    let lateral_half_widths = -2.0 * a_center_corr / width_slope;
    let lateral_mm = 0.5 * PROVISIONAL_STRIPE_WIDTH_MM * lateral_half_widths;
    if !lateral_mm.is_finite() || lateral_mm.abs() > 130.0 {
        return None;
    }

    let mut contrasts: Vec<f32> = core.iter().map(|r| r.min_drop).collect();
    contrasts.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let contrast_gray = contrasts[contrasts.len() / 2];

    let c_span = ((span_ratio - 0.40) / 0.30).clamp(0.0, 1.0);
    let c_rms = ((1.10 - edge_rms_px) / 0.80).clamp(0.0, 1.0);
    let c_con = ((contrast_gray - 8.0) / 30.0).clamp(0.0, 1.0);
    let confidence = (0.40 * c_span + 0.35 * c_rms + 0.25 * c_con).clamp(0.0, 1.0);

    Some(StripeEstimate {
        lateral_mm,
        normal_yaw_rad,
        lateral_half_widths,
        vp_px: (u_vp, v_vp),
        inlier_rows: inlier_rows_usize.min(u16::MAX as usize) as u16,
        span_ratio,
        edge_rms_px,
        contrast_gray,
        width_slope,
        confidence,
    })
}

fn mean_slice(s: &[f32]) -> f32 {
    if s.is_empty() {
        return 0.0;
    }
    s.iter().sum::<f32>() / (s.len() as f32)
}

/// 2-pass trimmed OLS fit `x = a * y + b` over `(y, x)` samples.
/// Returns `(a, b, rms_px, inlier_count, first_inlier_y, last_inlier_y)`.
fn fit_line_trimmed(pts: &[(f32, f32)], trim_px: f32) -> Option<(f32, f32, f32, usize, f32, f32)> {
    if pts.len() < 6 {
        return None;
    }
    let (a0, b0) = ols_line(pts)?;
    let inliers: Vec<(f32, f32)> = pts
        .iter()
        .copied()
        .filter(|&(y, x)| (x - (a0 * y + b0)).abs() <= trim_px)
        .collect();
    if inliers.len() < 6 {
        return None;
    }
    let (a, b) = ols_line(&inliers)?;
    let sum_sq: f32 = inliers
        .iter()
        .map(|&(y, x)| {
            let e = x - (a * y + b);
            e * e
        })
        .sum();
    let rms = (sum_sq / (inliers.len() as f32)).sqrt();
    let y0 = inliers.first()?.0;
    let y1 = inliers.last()?.0;
    Some((a, b, rms, inliers.len(), y0, y1))
}

fn ols_line(pts: &[(f32, f32)]) -> Option<(f32, f32)> {
    let n = pts.len() as f64;
    if n < 2.0 {
        return None;
    }
    let (mut sy, mut sx, mut syy, mut syx) = (0.0f64, 0.0, 0.0, 0.0);
    for &(y, x) in pts {
        let yf = y as f64;
        let xf = x as f64;
        sy += yf;
        sx += xf;
        syy += yf * yf;
        syx += yf * xf;
    }
    let denom = n * syy - sy * sy;
    if denom.abs() < 1e-6 {
        return None;
    }
    let a = (n * syx - sy * sx) / denom;
    let b = (sx - a * sy) / n;
    if !a.is_finite() || !b.is_finite() {
        return None;
    }
    Some((a as f32, b as f32))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::charger_pose::CHARGER_SQUARE_MM;

    const W: usize = 320;
    const H: usize = 240;

    /// Render a synthetic `320x240` grayscale scene with exact pinhole projection of the
    /// upright 52 mm backplate icon and the horizontal 32 mm tray center stripe.
    fn synth_tray_scene(
        fwd_mm: f32,
        lat_mm: f32,
        phi_rad: f32,
        cam_pitch_rad: f32,
        tray_drop_mm: f32,
        bg_val: u8,
        stripe_val: u8,
    ) -> (Vec<u8>, [(f32, f32); 4]) {
        let fx = (0.5 * W as f32) / (0.5 * POSE_HFOV_RAD).tan();
        let fy = (0.5 * H as f32) / (0.5 * POSE_VFOV_RAD).tan();
        let cx = 0.5 * W as f32;
        let cy = 0.5 * H as f32;
        let sp = phi_rad.sin();
        let cp = phi_rad.cos();
        let sin_p = cam_pitch_rad.sin();
        let cos_p = cam_pitch_rad.cos();

        // Invert ChargerPose3D frame equations:
        // fwd = -tx * sin(phi) + tz * cos(phi), lat = -(tx * cos(phi) + tz * sin(phi))
        let tx = -lat_mm * cp - fwd_mm * sp;
        let tz = -lat_mm * sp + fwd_mm * cp;
        let ty_icon = 26.0f32;

        let project = |xr: f32, yr: f32, zr: f32| -> Option<(f32, f32)> {
            let xc = xr;
            let yc = yr * cos_p + zr * sin_p;
            let zc = -yr * sin_p + zr * cos_p;
            if zc < 20.0 {
                return None;
            }
            Some((cx + fx * (xc / zc), cy + fy * (yc / zc)))
        };

        let half_icon = 0.5 * CHARGER_SQUARE_MM;
        let obj = [
            (-half_icon, -half_icon),
            (half_icon, -half_icon),
            (half_icon, half_icon),
            (-half_icon, half_icon),
        ];
        let mut corners = [(0.0f32, 0.0f32); 4];
        for i in 0..4 {
            let (mx, my) = obj[i];
            let xr = tx + mx * cp;
            let yr = ty_icon + my;
            let zr = tz + mx * sp;
            corners[i] = project(xr, yr, zr).expect("icon corner in front of camera");
        }

        // Rasterize horizontal tray stripe: mz in [14..102 mm] forward from backplate,
        // mx in [-W_stripe/2 .. +W_stripe/2], plane at yr = tray_drop_mm below camera.
        let mut gray = vec![bg_val; W * H];
        let half_stripe = 0.5 * PROVISIONAL_STRIPE_WIDTH_MM;
        let mz_near = 102.0f32;
        let mz_far = 14.0f32;

        for y in 0..H {
            let yc_ray = (y as f32 - cy) / fy;
            for x in 0..W {
                let xc_ray = (x as f32 - cx) / fx;
                // Un-pitch ray into robot level frame:
                // xr = t * xc_ray, yr = t * (yc_ray * cos_p - sin_p), zr = t * (yc_ray * sin_p + cos_p)
                let dir_y = yc_ray * cos_p - sin_p;
                let dir_z = yc_ray * sin_p + cos_p;
                if dir_y <= 1e-4 {
                    continue;
                }
                let t = tray_drop_mm / dir_y;
                if t <= 20.0 {
                    continue;
                }
                let xr = t * xc_ray;
                let zr = t * dir_z;
                let dx = xr - tx;
                let dz = zr - tz;
                // Project into charger frame: mx along r1=(cp, sp), mz outward along (sp, -cp)
                let mx = dx * cp + dz * sp;
                let mz = dx * sp - dz * cp;
                if mz >= mz_far && mz <= mz_near && mx.abs() <= half_stripe {
                    gray[y * W + x] = stripe_val;
                }
            }
        }

        (gray, corners)
    }

    #[test]
    fn centered_frontal_stripe_recovers_zero_lateral_and_yaw() {
        let (gray, corners) = synth_tray_scene(220.0, 0.0, 0.0, 0.03, 72.0, 18, 95);
        let est = estimate(&gray, W, H, corners).expect("clean frontal stripe should resolve");
        assert!(est.lateral_mm.abs() < 1.5, "lat={}", est.lateral_mm);
        assert!(
            est.normal_yaw_rad.abs() < 0.03,
            "yaw={}",
            est.normal_yaw_rad
        );
        assert!(est.edge_rms_px < 0.5, "rms={}", est.edge_rms_px);
        assert!(est.confidence > 0.7, "conf={}", est.confidence);
    }

    #[test]
    fn lateral_and_yaw_signs_match_charger_pose_3d_on_both_sides() {
        // Robot on RIGHT side facing charger (+24 mm), plane yaw -10 deg (VP right of center)
        let phi_r = (-10.0f32).to_radians();
        let (g_r, c_r) = synth_tray_scene(220.0, 24.0, phi_r, 0.03, 72.0, 18, 95);
        let e_r = estimate(&g_r, W, H, c_r).expect("right-offset stripe should resolve");
        assert!(
            (e_r.lateral_mm - 24.0).abs() < 2.5,
            "expected ~+24mm, got {:.2}mm",
            e_r.lateral_mm
        );
        assert!(
            (e_r.normal_yaw_rad - phi_r).abs() < 0.04,
            "expected ~-10deg, got {:.2}deg",
            e_r.normal_yaw_rad.to_degrees()
        );

        // Robot on LEFT side facing charger (-18 mm), plane yaw +9 deg (VP left of center)
        let phi_l = (9.0f32).to_radians();
        let (g_l, c_l) = synth_tray_scene(220.0, -18.0, phi_l, 0.03, 72.0, 18, 95);
        let e_l = estimate(&g_l, W, H, c_l).expect("left-offset stripe should resolve");
        assert!(
            (e_l.lateral_mm - (-18.0)).abs() < 2.5,
            "expected ~-18mm, got {:.2}mm",
            e_l.lateral_mm
        );
        assert!(
            (e_l.normal_yaw_rad - phi_l).abs() < 0.04,
            "expected ~+9deg, got {:.2}deg",
            e_l.normal_yaw_rad.to_degrees()
        );
    }

    #[test]
    fn rejects_clipped_close_up_and_too_far_views() {
        // Very close view: tray extends past image bottom (clipped)
        let (g_close, c_close) = synth_tray_scene(105.0, 0.0, 0.0, 0.03, 72.0, 18, 95);
        assert!(estimate(&g_close, W, H, c_close).is_none());

        // Far view: icon height < 18 px
        let (g_far, c_far) = synth_tray_scene(540.0, 0.0, 0.0, 0.03, 72.0, 18, 95);
        assert!(estimate(&g_far, W, H, c_far).is_none());
    }

    #[test]
    fn rejects_occlusion_glare_vertical_bar_noise_and_bad_inputs() {
        let (base_gray, corners) =
            synth_tray_scene(220.0, 10.0, (-4.0f32).to_radians(), 0.03, 72.0, 18, 95);
        assert!(estimate(&base_gray, W, H, corners).is_some());

        // 1. Uniform dark & uniform bright frames
        assert!(estimate(&vec![20u8; W * H], W, H, corners).is_none());
        assert!(estimate(&vec![220u8; W * H], W, H, corners).is_none());

        // 2. Deterministic pseudo-random noise
        let mut state = 0x1234_5678_9abc_def0u64;
        let mut noise = vec![0u8; W * H];
        for px in &mut noise {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            *px = ((state >> 32) % 200) as u8;
        }
        assert!(estimate(&noise, W, H, corners).is_none());

        // 3. Vertical constant-width bar (zero perspective widening -> wall/furniture leg, not tray!)
        let mut bar = vec![18u8; W * H];
        for y in 160..235 {
            for x in 148..172 {
                bar[y * W + x] = 130;
            }
        }
        assert!(estimate(&bar, W, H, corners).is_none());

        // 4. Glare flooding one side (destroys dark-flank symmetry)
        let mut glare = base_gray.clone();
        for y in 160..H {
            for x in 0..170 {
                glare[y * W + x] = 210;
            }
        }
        assert!(estimate(&glare, W, H, corners).is_none());

        // 5. Heavy occlusion across middle of the tray stripe
        let mut occluded = base_gray.clone();
        for y in 175..220 {
            for x in 100..220 {
                occluded[y * W + x] = 18;
            }
        }
        assert!(estimate(&occluded, W, H, corners).is_none());

        // 6. Malformed inputs: short buffer, bad corner ordering, non-finite corner
        assert!(estimate(&base_gray[..100], W, H, corners).is_none());
        let mut bad_c = corners;
        bad_c[0].0 = f32::NAN;
        assert!(estimate(&base_gray, W, H, bad_c).is_none());
        let flipped = [corners[1], corners[0], corners[3], corners[2]];
        assert!(estimate(&base_gray, W, H, flipped).is_none());
    }
}
