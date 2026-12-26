//! Pure-Rust sub-pixel 4-corner quad extractor and upright-plane 3D PnP pose solver for
//! Vector 2.0's charger backplate icon.
//!
//! Given a coarse bounding box `(x0, y0, s)` from `ChargerCnn` (or native NCC detector):
//! 1. Segments the bright white outer rounded-square border inside the matte-black backplate.
//! 2. Fits 4 robust straight lines to the middle 55% of the Top, Bottom, Left, and Right edges
//!    (with sub-pixel gray-edge interpolation + 2-pass outlier trimming), eliminating rounded-corner
//!    bias and JPEG noise.
//! 3. Intersects the 4 lines analytically to obtain sub-pixel virtual corners `[TL, TR, BR, BL]`.
//! 4. Solves upright-plane 4-DOF PnP `(tx, ty, tz, phi)` via coarse 13-angle global grid search
//!    followed by damped Gauss-Newton (Levenberg-Marquardt) refinement using the BMI160 camera
//!    pitch, recovering drift-free 3D `(forward_mm, lateral_mm, normal_yaw_rad)` directly in the
//!    charger's own coordinate frame!

use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

/// Physical outer edge-to-edge width of Vector 2.0's white square charger icon (mm),
/// paired with Vector 2.0's true ~90 deg horizontal FOV (`POSE_HFOV_RAD = 1.57`,
/// `POSE_VFOV_RAD = 1.24`; `CAM_HFOV_RAD = 1.95` is the diagonal FOV).
/// Calibrated directly against VL53L0X ToF captures on real Vector 2.0 hardware (`262mm` vs `263mm`!).
pub const CHARGER_SQUARE_MM: f32 = 52.0;
pub const POSE_HFOV_RAD: f32 = 1.57; // ~90 deg true horizontal FOV on Vector 2.0
pub const POSE_VFOV_RAD: f32 = 1.24; // ~71 deg true vertical FOV (4:3 aspect)

/// Drift-free 3D pose of Vector relative to the charger backplate's own coordinate frame.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub struct ChargerPose3D {
    /// Distance straight out in front of the charger backplate along its outward normal (mm).
    pub forward_mm: f32,
    /// Signed lateral offset of Vector from the charger's true centerline (mm).
    /// Positive = robot is on the charger's right (robot's right when facing charger),
    /// Negative = robot is on the charger's left (robot's left when facing charger).
    pub lateral_mm: f32,
    /// Yaw angle of charger plane in robot level frame (rad):
    /// Positive = right edge is farther -> robot is on left side of centerline;
    /// Negative = left edge is farther -> robot is on right side of centerline.
    pub normal_yaw_rad: f32,
    /// Euclidean horizontal distance from camera to charger center (mm).
    pub dist_mm: f32,
    /// Charger center in robot level frame: right (+X_r) and forward (+Z_r) in mm.
    pub tx_mm: f32,
    pub tz_mm: f32,
    /// Sub-pixel virtual corners `[TL, TR, BR, BL]` in image pixel coordinates.
    pub corners_px: [(f32, f32); 4],
    /// RMS corner reprojection error (pixels); lower is cleaner.
    pub reproj_err_px: f32,
}

impl ChargerPose3D {
    /// Compute the robot-frame `(fwd_mm, right_mm)` vector to the point `stage_dist_mm` directly
    /// along the charger's outward normal centerline (`lateral = 0`).
    /// Driving to this point places Vector squarely on the dock's straight-in axis with zero
    /// odometry dependency!
    pub fn stage_point_robot_frame(&self, stage_dist_mm: f32) -> (f32, f32) {
        let right_mm = self.tx_mm + stage_dist_mm * self.normal_yaw_rad.sin();
        let fwd_mm = self.tz_mm - stage_dist_mm * self.normal_yaw_rad.cos();
        (fwd_mm, right_mm)
    }
}

/// Extract sub-pixel `[TL, TR, BR, BL]` corners of the white outer square inside a coarse
/// charger bounding box `(box_x0, box_y0, box_s)` and solve its 3D pose.
///
/// Works on both `ChargerCnn` boxes (which wrap the outer black plaque slightly around the white
/// square) and tight icon boxes (e.g. from `vector-sim` or NCC).
pub fn estimate_charger_pose_3d(
    gray: &[u8],
    w: usize,
    h: usize,
    box_x0: usize,
    box_y0: usize,
    box_s: usize,
    cam_pitch_rad: f32,
) -> Option<ChargerPose3D> {
    estimate_charger_pose_3d_debug(gray, w, h, box_x0, box_y0, box_s, cam_pitch_rad).ok()
}

/// Same as `estimate_charger_pose_3d` but returns a short diagnostic reason on failure.
pub fn estimate_charger_pose_3d_debug(
    gray: &[u8],
    w: usize,
    h: usize,
    box_x0: usize,
    box_y0: usize,
    box_s: usize,
    cam_pitch_rad: f32,
) -> Result<ChargerPose3D, String> {
    if box_s < 12 || w < 64 || h < 48 || gray.len() < w * h {
        return Err(format!("small_box(s={})", box_s));
    }
    let corners = extract_white_square_corners_debug(gray, w, h, box_x0, box_y0, box_s)?;
    solve_upright_square_pose_debug(corners, w, h, cam_pitch_rad, CHARGER_SQUARE_MM)
}

/// Extract the 4 sub-pixel virtual corners `[TL, TR, BR, BL]` of the charger's white outer square
/// by segmenting the bright connected component inside the dark backplate and fitting 4 trimmed
/// least-squares lines to the straight middle 55% of each side.
pub fn extract_white_square_corners(
    gray: &[u8],
    w: usize,
    h: usize,
    box_x0: usize,
    box_y0: usize,
    box_s: usize,
) -> Option<[(f32, f32); 4]> {
    extract_white_square_corners_debug(gray, w, h, box_x0, box_y0, box_s).ok()
}

fn extract_white_square_corners_debug(
    gray: &[u8],
    w: usize,
    h: usize,
    box_x0: usize,
    box_y0: usize,
    box_s: usize,
) -> Result<[(f32, f32); 4], String> {
    // Expand ROI moderately (+15%) around the CNN/NCC box so we include the whole white border
    // even on close-ups where the CNN box is slightly shifted; outer wall bleed is rejected by
    // connected-component border touch checks.
    let pad = (box_s / 6).max(5);
    let rx0 = box_x0.saturating_sub(pad);
    let ry0 = box_y0.saturating_sub(pad);
    let rx1 = (box_x0 + box_s + pad).min(w);
    let ry1 = (box_y0 + box_s + pad).min(h);
    let rw = rx1.saturating_sub(rx0);
    let rh = ry1.saturating_sub(ry0);
    if rw < 14 || rh < 14 {
        return Err(format!("roi_small({}x{})", rw, rh));
    }

    // Compute Otsu threshold on the inner 76% of the CNN box (pure matte-black plaque + white icon)
    let inset = (box_s / 8).max(1);
    let cx0 = (box_x0 + inset).min(w - 1);
    let cy0 = (box_y0 + inset).min(h - 1);
    let cx1 = (box_x0 + box_s.saturating_sub(inset)).min(w).max(cx0 + 1);
    let cy1 = (box_y0 + box_s.saturating_sub(inset)).min(h).max(cy0 + 1);

    let mut hist = [0u32; 256];
    let mut total = 0u32;
    let mut vmin = 255u8;
    let mut vmax = 0u8;
    for y in cy0..cy1 {
        let row = y * w;
        for x in cx0..cx1 {
            let v = gray[row + x];
            hist[v as usize] += 1;
            total += 1;
            if v < vmin {
                vmin = v;
            }
            if v > vmax {
                vmax = v;
            }
        }
    }
    if total < 49 || vmax.saturating_sub(vmin) < 20 {
        return Err(format!("low_contrast(tot={} min={} max={})", total, vmin, vmax));
    }
    let thresh = otsu_threshold(&hist, total);

    // Connected-component labeling of bright pixels (`>= thresh`) inside ROI.
    // Pick the component closest to the CNN box center that does NOT bleed across the entire ROI
    // (which would be a bright sunlit wall outside the black backplate!).
    let target_cx = box_x0 as f32 + box_s as f32 * 0.5;
    let target_cy = box_y0 as f32 + box_s as f32 * 0.5;
    let mut visited = vec![false; rw * rh];
    let mut best_comp: Option<(f32, Vec<(usize, usize)>, usize, usize, usize, usize)> = None;
    let mut queue = VecDeque::new();

    for ly in 0..rh {
        let gy = ry0 + ly;
        let row = gy * w;
        for lx in 0..rw {
            let idx = ly * rw + lx;
            if visited[idx] || gray[row + rx0 + lx] < thresh {
                continue;
            }
            visited[idx] = true;
            queue.clear();
            queue.push_back((lx, ly));
            let mut pts = Vec::new();
            let (mut min_x, mut max_x, mut min_y, mut max_y) = (rx0 + lx, rx0 + lx, gy, gy);
            let mut touches_roi_edge = 0usize;

            while let Some((px, py)) = queue.pop_front() {
                let gx = rx0 + px;
                let gyy = ry0 + py;
                pts.push((gx, gyy));
                if gx < min_x { min_x = gx; }
                if gx > max_x { max_x = gx; }
                if gyy < min_y { min_y = gyy; }
                if gyy > max_y { max_y = gyy; }
                if px == 0 || px + 1 == rw || py == 0 || py + 1 == rh {
                    touches_roi_edge += 1;
                }
                for (dx, dy) in [(-1isize, 0), (1, 0), (0, -1), (0, 1)] {
                    let nx = px as isize + dx;
                    let ny = py as isize + dy;
                    if nx >= 0 && nx < rw as isize && ny >= 0 && ny < rh as isize {
                        let nux = nx as usize;
                        let nuy = ny as usize;
                        let nidx = nuy * rw + nux;
                        if !visited[nidx] && gray[(ry0 + nuy) * w + (rx0 + nux)] >= thresh {
                            visited[nidx] = true;
                            queue.push_back((nux, nuy));
                        }
                    }
                }
            }

            let bw = max_x - min_x + 1;
            let bh = max_y - min_y + 1;
            // Must be a plausible square-ish icon inside the CNN box, not background wall bleed
            if bw < 9 || bh < 9 {
                continue;
            }
            let aspect = bw as f32 / bh as f32;
            if aspect < 0.35 || aspect > 1.65 {
                continue;
            }
            // Reject components that leak broadly onto the outer ROI border (wall glare),
            // while tolerating a close-up square whose bottom/side sits close to the ROI edge.
            if touches_roi_edge > (bw + bh) * 2 / 3 {
                continue;
            }
            // Hollow square icon should have fill ratio ~0.14..0.92
            let fill = pts.len() as f32 / (bw * bh) as f32;
            if fill < 0.14 || fill > 0.92 {
                continue;
            }
            let ccx = 0.5 * (min_x + max_x) as f32;
            let ccy = 0.5 * (min_y + max_y) as f32;
            let center_dist = (ccx - target_cx).hypot(ccy - target_cy);
            if center_dist > box_s as f32 * 0.55 {
                continue;
            }
            // Score: large icon centered in the CNN box
            let score = (bw * bh) as f32 / (1.0 + center_dist * 0.12);
            if best_comp.as_ref().map_or(true, |b| score > b.0) {
                best_comp = Some((score, pts, min_x, max_x, min_y, max_y));
            }
        }
    }

    let (_, pts, min_x, max_x, min_y, max_y) = best_comp
        .ok_or_else(|| format!("no_comp(t={} box={},{} s={})", thresh, box_x0, box_y0, box_s))?;
    let bw = max_x - min_x + 1;
    let bh = max_y - min_y + 1;
    if bw < 9 || bh < 9 {
        return Err(format!("comp_small({}x{})", bw, bh));
    }

    // Build fast membership mask for this exact component inside its tight bounding box
    let mut mask = vec![false; bw * bh];
    for &(gx, gy) in &pts {
        mask[(gy - min_y) * bw + (gx - min_x)] = true;
    }

    // Collect outer-edge samples along the middle 56% of each side (skipping rounded corners!)
    // Use 1-pixel sub-pixel linear interpolation at the gray transition across `thresh`.
    let tf = thresh as f32;
    let x_lo = min_x + ((bw as f32) * 0.22).round() as usize;
    let x_hi = max_x.saturating_sub(((bw as f32) * 0.22).round() as usize);
    let y_lo = min_y + ((bh as f32) * 0.22).round() as usize;
    let y_hi = max_y.saturating_sub(((bh as f32) * 0.22).round() as usize);

    let mut top_pts: Vec<(f32, f32)> = Vec::new();
    let mut bot_pts: Vec<(f32, f32)> = Vec::new();
    for x in x_lo..=x_hi {
        // Topmost pixel of this component in column x
        for y in min_y..=max_y {
            if mask[(y - min_y) * bw + (x - min_x)] {
                let sy = if y > 0 {
                    let v_in = gray[y * w + x] as f32;
                    let v_out = gray[(y - 1) * w + x] as f32;
                    let denom = (v_in - v_out).max(1.0);
                    (y as f32) - ((v_in - tf) / denom).clamp(0.0, 1.0)
                } else {
                    y as f32
                };
                top_pts.push((x as f32, sy));
                break;
            }
        }
        // Bottommost pixel of this component in column x
        for y in (min_y..=max_y).rev() {
            if mask[(y - min_y) * bw + (x - min_x)] {
                let sy = if y + 1 < h {
                    let v_in = gray[y * w + x] as f32;
                    let v_out = gray[(y + 1) * w + x] as f32;
                    let denom = (v_in - v_out).max(1.0);
                    (y as f32) + ((v_in - tf) / denom).clamp(0.0, 1.0)
                } else {
                    y as f32
                };
                bot_pts.push((x as f32, sy));
                break;
            }
        }
    }

    let mut left_pts: Vec<(f32, f32)> = Vec::new();
    let mut right_pts: Vec<(f32, f32)> = Vec::new();
    for y in y_lo..=y_hi {
        // Leftmost pixel of this component in row y -> stored as (y, x) for x = a*y + b fit
        for x in min_x..=max_x {
            if mask[(y - min_y) * bw + (x - min_x)] {
                let sx = if x > 0 {
                    let v_in = gray[y * w + x] as f32;
                    let v_out = gray[y * w + (x - 1)] as f32;
                    let denom = (v_in - v_out).max(1.0);
                    (x as f32) - ((v_in - tf) / denom).clamp(0.0, 1.0)
                } else {
                    x as f32
                };
                left_pts.push((y as f32, sx));
                break;
            }
        }
        // Rightmost pixel of this component in row y -> stored as (y, x)
        for x in (min_x..=max_x).rev() {
            if mask[(y - min_y) * bw + (x - min_x)] {
                let sx = if x + 1 < w {
                    let v_in = gray[y * w + x] as f32;
                    let v_out = gray[y * w + (x + 1)] as f32;
                    let denom = (v_in - v_out).max(1.0);
                    (x as f32) + ((v_in - tf) / denom).clamp(0.0, 1.0)
                } else {
                    x as f32
                };
                right_pts.push((y as f32, sx));
                break;
            }
        }
    }

    // Fit 4 robust lines: y = a_t*x + b_t, y = a_b*x + b_b, x = a_l*y + b_l, x = a_r*y + b_r
    let (at, bt, rms_t) = fit_line_trimmed(&top_pts).ok_or_else(|| "fit_top".to_string())?;
    let (ab, bb, rms_b) = fit_line_trimmed(&bot_pts).ok_or_else(|| "fit_bot".to_string())?;
    let (al, bl, rms_l) = fit_line_trimmed(&left_pts).ok_or_else(|| "fit_left".to_string())?;
    let (ar, br, rms_r) = fit_line_trimmed(&right_pts).ok_or_else(|| "fit_right".to_string())?;

    // Reject noisy / curved / broken edges
    if rms_t > 2.8 || rms_b > 2.8 || rms_l > 2.8 || rms_r > 2.8 {
        return Err(format!(
            "edge_rms(t={:.2} b={:.2} l={:.2} r={:.2} bw={} bh={})",
            rms_t, rms_b, rms_l, rms_r, bw, bh
        ));
    }

    // Intersect y = a_h*x + b_h with x = a_v*y + b_v:
    // x = a_v*(a_h*x + b_h) + b_v => x*(1 - a_v*a_h) = a_v*b_h + b_v
    let intersect = |ah: f32, bh: f32, av: f32, bv: f32| -> Result<(f32, f32), String> {
        let denom = 1.0 - av * ah;
        if denom.abs() < 0.25 {
            return Err("parallel".to_string());
        }
        let x = (av * bh + bv) / denom;
        let y = ah * x + bh;
        if x.is_finite() && y.is_finite() {
            Ok((x, y))
        } else {
            Err("nonfinite".to_string())
        }
    };

    let tl = intersect(at, bt, al, bl)?;
    let tr = intersect(at, bt, ar, br)?;
    let br_pt = intersect(ab, bb, ar, br)?;
    let bl_pt = intersect(ab, bb, al, bl)?;

    // Sanity check geometry: proper ordering & plausible perspective trapezoid
    let top_w = (tr.0 - tl.0).hypot(tr.1 - tl.1);
    let bot_w = (br_pt.0 - bl_pt.0).hypot(br_pt.1 - bl_pt.1);
    let left_h = (bl_pt.0 - tl.0).hypot(bl_pt.1 - tl.1);
    let right_h = (br_pt.0 - tr.0).hypot(br_pt.1 - tr.1);
    if top_w < 9.0 || bot_w < 9.0 || left_h < 9.0 || right_h < 9.0 {
        return Err(format!("quad_small(tw={:.1} bw={:.1} lh={:.1} rh={:.1})", top_w, bot_w, left_h, right_h));
    }
    if tr.0 <= tl.0 + 7.0 || br_pt.0 <= bl_pt.0 + 7.0 || bl_pt.1 <= tl.1 + 7.0 || br_pt.1 <= tr.1 + 7.0 {
        return Err("quad_order".to_string());
    }
    let w_ratio = top_w / bot_w;
    let h_ratio = left_h / right_h;
    if !(0.55..=1.80).contains(&w_ratio) || !(0.55..=1.80).contains(&h_ratio) {
        return Err(format!("quad_ratio(wr={:.2} hr={:.2})", w_ratio, h_ratio));
    }

    Ok([tl, tr, br_pt, bl_pt])
}

/// Solve upright-plane 4-DOF PnP `(tx, ty, tz, phi)` from the 4 ordered image corners
/// `[TL, TR, BR, BL]` of a vertical square marker of physical side `marker_size_mm`.
pub fn solve_upright_square_pose(
    corners: [(f32, f32); 4],
    w: usize,
    h: usize,
    cam_pitch_rad: f32,
    marker_size_mm: f32,
) -> Option<ChargerPose3D> {
    solve_upright_square_pose_debug(corners, w, h, cam_pitch_rad, marker_size_mm).ok()
}

fn solve_upright_square_pose_debug(
    corners: [(f32, f32); 4],
    w: usize,
    h: usize,
    cam_pitch_rad: f32,
    marker_size_mm: f32,
) -> Result<ChargerPose3D, String> {
    let fx = (w as f32 * 0.5) / (POSE_HFOV_RAD * 0.5).tan();
    let fy = (h as f32 * 0.5) / (POSE_VFOV_RAD * 0.5).tan();
    let cx = w as f32 * 0.5;
    let cy = h as f32 * 0.5;
    let half = marker_size_mm * 0.5;

    let obj = [
        (-half, -half), // TL
        (half, -half),  // TR
        (half, half),   // BR
        (-half, half),  // BL
    ];

    let sin_p = cam_pitch_rad.sin();
    let cos_p = cam_pitch_rad.cos();

    let project = |tx: f32, ty: f32, tz: f32, phi: f32| -> Option<[(f32, f32); 4]> {
        let sp = phi.sin();
        let cp = phi.cos();
        let mut out = [(0.0f32, 0.0f32); 4];
        for i in 0..4 {
            let (mx, my) = obj[i];
            let xr = tx + mx * cp;
            let yr = ty + my;
            let zr = tz + mx * sp;
            let xc = xr;
            let yc = yr * cos_p + zr * sin_p;
            let zc = -yr * sin_p + zr * cos_p;
            if zc < 25.0 {
                return None;
            }
            out[i] = (cx + fx * (xc / zc), cy + fy * (yc / zc));
        }
        Some(out)
    };

    let err_sq = |tx: f32, ty: f32, tz: f32, phi: f32| -> f32 {
        let Some(p) = project(tx, ty, tz, phi) else {
            return 1e12;
        };
        let mut s = 0.0f32;
        for i in 0..4 {
            let du = p[i].0 - corners[i].0;
            let dv = p[i].1 - corners[i].1;
            s += du * du + dv * dv;
        }
        s
    };

    // Analytical initialization from observed quad height & center
    let left_h = (corners[3].1 - corners[0].1).abs();
    let right_h = (corners[2].1 - corners[1].1).abs();
    let avg_h = 0.5 * (left_h + right_h).max(12.0);
    let avg_u = 0.25 * (corners[0].0 + corners[1].0 + corners[2].0 + corners[3].0);
    let avg_v = 0.25 * (corners[0].1 + corners[1].1 + corners[2].1 + corners[3].1);

    let zc0 = (marker_size_mm * fy / avg_h).clamp(60.0, 1400.0);
    let xc0 = (avg_u - cx) * zc0 / fx;
    let yc0 = (avg_v - cy) * zc0 / fy;
    // Un-pitch camera coordinates back into level robot frame
    let tx0 = xc0;
    let ty0 = yc0 * cos_p - zc0 * sin_p;
    let tz0 = (yc0 * sin_p + zc0 * cos_p).max(60.0);

    // Coarse global grid search over yaw phi in [-60 deg .. +60 deg] (prevents local planar-flip minima!)
    let mut best_phi = 0.0f32;
    let mut best_e = f32::MAX;
    for k in -12..=12 {
        let phi = (k as f32) * (5.0f32.to_radians());
        let e = err_sq(tx0, ty0, tz0, phi);
        if e < best_e {
            best_e = e;
            best_phi = phi;
        }
    }

    // Damped Gauss-Newton (Levenberg-Marquardt) over 4 parameters [tx, ty, tz, phi]
    let mut params = [tx0, ty0, tz0, best_phi];
    let mut lambda = 1e-2f32;
    let eps = [0.5f32, 0.5, 0.5, 0.002];

    for _ in 0..18 {
        let Some(p0) = project(params[0], params[1], params[2], params[3]) else {
            break;
        };
        let mut r = [0.0f32; 8];
        let mut cur_cost = 0.0f32;
        for i in 0..4 {
            r[i * 2] = p0[i].0 - corners[i].0;
            r[i * 2 + 1] = p0[i].1 - corners[i].1;
            cur_cost += r[i * 2] * r[i * 2] + r[i * 2 + 1] * r[i * 2 + 1];
        }

        // Finite-difference 8x4 Jacobian J
        let mut j = [[0.0f32; 4]; 8];
        let mut ok = true;
        for col in 0..4 {
            let mut q = params;
            q[col] += eps[col];
            let Some(pq) = project(q[0], q[1], q[2], q[3]) else {
                ok = false;
                break;
            };
            let inv = 1.0 / eps[col];
            for i in 0..4 {
                j[i * 2][col] = (pq[i].0 - p0[i].0) * inv;
                j[i * 2 + 1][col] = (pq[i].1 - p0[i].1) * inv;
            }
        }
        if !ok {
            break;
        }

        // Normal equations (J^T J + lambda * diag) * delta = -J^T r
        let mut jtj = [[0.0f32; 4]; 4];
        let mut jtr = [0.0f32; 4];
        for row in 0..8 {
            for a in 0..4 {
                jtr[a] -= j[row][a] * r[row];
                for b in 0..4 {
                    jtj[a][b] += j[row][a] * j[row][b];
                }
            }
        }
        for a in 0..4 {
            jtj[a][a] += lambda * (jtj[a][a].max(1e-3));
        }

        let Some(delta) = solve_4x4(jtj, jtr) else {
            lambda *= 10.0;
            continue;
        };
        let cand = [
            (params[0] + delta[0]).clamp(-1200.0, 1200.0),
            (params[1] + delta[1]).clamp(-400.0, 400.0),
            (params[2] + delta[2]).clamp(55.0, 1500.0),
            (params[3] + delta[3]).clamp(-1.18, 1.18),
        ];
        let new_cost = err_sq(cand[0], cand[1], cand[2], cand[3]);
        if new_cost < cur_cost {
            params = cand;
            lambda = (lambda * 0.35).max(1e-5);
            if (cur_cost - new_cost) < 1e-4 {
                break;
            }
        } else {
            lambda = (lambda * 5.0).min(1e4);
        }
    }

    let final_cost = err_sq(params[0], params[1], params[2], params[3]);
    let rms_px = (final_cost / 4.0).sqrt();
    // Scale-relative reprojection gate: <= 4.8px at normal range, up to 10.5% of icon height
    // on close-ups (e.g. 75px square -> 7.8px) where tiny camera roll/pitch offsets scale up.
    let rms_limit = 4.8f32.max(avg_h * 0.105);
    if rms_px > rms_limit {
        return Err(format!("pnp_rms({:.2}px>{:.1})", rms_px, rms_limit));
    }

    let tx = params[0];
    let tz = params[2];
    let phi = params[3];
    // Transform robot origin into charger's own coordinate frame:
    // r1 = (cos(phi), 0, sin(phi)), r3 = (-sin(phi), 0, cos(phi))
    let forward_mm = -tx * phi.sin() + tz * phi.cos();
    let lateral_mm = -(tx * phi.cos() + tz * phi.sin());
    let dist_mm = tx.hypot(tz);
    if !(55.0..=1400.0).contains(&forward_mm) || lateral_mm.abs() > 1100.0 {
        return Err(format!("pnp_range(fwd={:.0} lat={:.0})", forward_mm, lateral_mm));
    }

    Ok(ChargerPose3D {
        forward_mm,
        lateral_mm,
        normal_yaw_rad: phi,
        dist_mm,
        tx_mm: tx,
        tz_mm: tz,
        corners_px: corners,
        reproj_err_px: rms_px,
    })
}

fn otsu_threshold(hist: &[u32; 256], total: u32) -> u8 {
    let mut sum_all = 0.0f64;
    for (i, &c) in hist.iter().enumerate() {
        sum_all += (i as f64) * (c as f64);
    }
    let total_f = total as f64;
    let mut w_b = 0.0f64;
    let mut sum_b = 0.0f64;
    let mut best_var = -1.0f64;
    let mut best_t = 128u8;
    for t in 0..255usize {
        w_b += hist[t] as f64;
        if w_b < 1.0 {
            continue;
        }
        let w_f = total_f - w_b;
        if w_f < 1.0 {
            break;
        }
        sum_b += (t as f64) * (hist[t] as f64);
        let m_b = sum_b / w_b;
        let m_f = (sum_all - sum_b) / w_f;
        let diff = m_b - m_f;
        let var = w_b * w_f * diff * diff;
        if var > best_var {
            best_var = var;
            // Place threshold at the midpoint between dark backplate mean and white icon mean
            // so clean bimodal histograms with empty valleys never latch onto the dark peak!
            best_t = ((m_b + m_f) * 0.5).round().clamp(22.0, 235.0) as u8;
        }
    }
    best_t.clamp(22, 235)
}

/// 2-pass trimmed least-squares fit `y = a*x + b`, returning `(a, b, rms_residual)`.
fn fit_line_trimmed(pts: &[(f32, f32)]) -> Option<(f32, f32, f32)> {
    if pts.len() < 3 {
        return None;
    }
    let (a0, b0) = ols_line(pts)?;
    // Drop outliers > 1.8 px from initial fit (handles rounded corner leaks or JPEG artifacts)
    let inliers: Vec<(f32, f32)> = pts
        .iter()
        .copied()
        .filter(|&(x, y)| (y - (a0 * x + b0)).abs() <= 1.8)
        .collect();
    let use_pts = if inliers.len() >= 4 { &inliers[..] } else { pts };
    let (a, b) = ols_line(use_pts)?;
    let mut sum_sq = 0.0f32;
    for &(x, y) in use_pts {
        let e = y - (a * x + b);
        sum_sq += e * e;
    }
    let rms = (sum_sq / use_pts.len() as f32).sqrt();
    Some((a, b, rms))
}

fn ols_line(pts: &[(f32, f32)]) -> Option<(f32, f32)> {
    let n = pts.len() as f64;
    if n < 2.0 {
        return None;
    }
    let (mut sx, mut sy, mut sxx, mut sxy) = (0.0f64, 0.0, 0.0, 0.0);
    for &(x, y) in pts {
        let xf = x as f64;
        let yf = y as f64;
        sx += xf;
        sy += yf;
        sxx += xf * xf;
        sxy += xf * yf;
    }
    let denom = n * sxx - sx * sx;
    if denom.abs() < 1e-6 {
        return None;
    }
    let a = (n * sxy - sx * sy) / denom;
    let b = (sy - a * sx) / n;
    Some((a as f32, b as f32))
}

fn solve_4x4(mut a: [[f32; 4]; 4], mut b: [f32; 4]) -> Option<[f32; 4]> {
    for col in 0..4 {
        let mut pivot = col;
        let mut best = a[col][col].abs();
        for r in (col + 1)..4 {
            let v = a[r][col].abs();
            if v > best {
                best = v;
                pivot = r;
            }
        }
        if best < 1e-10 {
            return None;
        }
        if pivot != col {
            a.swap(col, pivot);
            b.swap(col, pivot);
        }
        let diag = a[col][col];
        for r in (col + 1)..4 {
            let f = a[r][col] / diag;
            for c in col..4 {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = [0.0f32; 4];
    for i in (0..4).rev() {
        let mut s = b[i];
        for c in (i + 1)..4 {
            s -= a[i][c] * x[c];
        }
        x[i] = s / a[i][i];
        if !x[i].is_finite() {
            return None;
        }
    }
    Some(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synth_corners(
        tx: f32,
        ty: f32,
        tz: f32,
        phi: f32,
        cam_pitch: f32,
        w: usize,
        h: usize,
    ) -> [(f32, f32); 4] {
        let fx = (w as f32 * 0.5) / (POSE_HFOV_RAD * 0.5).tan();
        let fy = (h as f32 * 0.5) / (POSE_VFOV_RAD * 0.5).tan();
        let cx = w as f32 * 0.5;
        let cy = h as f32 * 0.5;
        let half = CHARGER_SQUARE_MM * 0.5;
        let sp = phi.sin();
        let cp = phi.cos();
        let sin_p = cam_pitch.sin();
        let cos_p = cam_pitch.cos();
        let obj = [(-half, -half), (half, -half), (half, half), (-half, half)];
        let mut out = [(0.0f32, 0.0f32); 4];
        for i in 0..4 {
            let (mx, my) = obj[i];
            let xr = tx + mx * cp;
            let yr = ty + my;
            let zr = tz + mx * sp;
            let xc = xr;
            let yc = yr * cos_p + zr * sin_p;
            let zc = -yr * sin_p + zr * cos_p;
            out[i] = (cx + fx * (xc / zc), cy + fy * (yc / zc));
        }
        out
    }

    #[test]
    fn pnp_recovers_exact_3d_pose_across_angles_and_stage_vector() {
        // Case 1: Straight on at 250mm
        let c1 = synth_corners(0.0, 5.0, 250.0, 0.0, 0.05, 400, 300);
        let p1 = solve_upright_square_pose(c1, 400, 300, 0.05, CHARGER_SQUARE_MM).unwrap();
        assert!((p1.forward_mm - 250.0).abs() < 1.5, "fwd={}", p1.forward_mm);
        assert!(p1.lateral_mm.abs() < 1.5, "lat={}", p1.lateral_mm);
        assert!(p1.normal_yaw_rad.abs() < 0.02, "phi={}", p1.normal_yaw_rad);
        let (sf, sr) = p1.stage_point_robot_frame(200.0);
        assert!((sf - 50.0).abs() < 2.0 && sr.abs() < 2.0);

        // Case 2: Robot 100mm LEFT of centerline looking straight at charger (phi = +21.8 deg)
        let phi2 = 21.8f32.to_radians();
        let c2 = synth_corners(0.0, 4.0, 269.3, phi2, 0.0, 400, 300);
        let p2 = solve_upright_square_pose(c2, 400, 300, 0.0, CHARGER_SQUARE_MM).unwrap();
        assert!((p2.forward_mm - 250.0).abs() < 2.5, "fwd={}", p2.forward_mm);
        assert!((p2.lateral_mm - (-100.0)).abs() < 3.0, "lat={}", p2.lateral_mm);
        assert!((p2.normal_yaw_rad - phi2).abs() < 0.02, "phi={}", p2.normal_yaw_rad);
        // Centerline staging point 200mm in front of charger must be ~74mm to the robot's RIGHT!
        let (sf2, sr2) = p2.stage_point_robot_frame(200.0);
        assert!(sr2 > 68.0 && sr2 < 80.0, "expected +74mm right, got {}", sr2);
        assert!(sf2 > 78.0 && sf2 < 90.0, "expected +84mm fwd, got {}", sf2);

        // Case 3: Robot 110mm RIGHT of centerline looking slightly off-center (phi = -28 deg)
        let phi3 = -28.0f32.to_radians();
        let c3 = synth_corners(-25.0, 6.0, 240.0, phi3, -0.08, 400, 300);
        let p3 = solve_upright_square_pose(c3, 400, 300, -0.08, CHARGER_SQUARE_MM).unwrap();
        assert!((p3.normal_yaw_rad - phi3).abs() < 0.025, "phi={}", p3.normal_yaw_rad);
        assert!(p3.lateral_mm > 120.0, "robot is on right side -> lateral_mm > 0, got {}", p3.lateral_mm);
        let (_, sr3) = p3.stage_point_robot_frame(200.0);
        assert!(sr3 < -100.0, "must steer LEFT (negative right_mm), got {}", sr3);
    }

    #[test]
    fn quad_extractor_recovers_corners_on_synthetic_white_square() {
        let (w, h) = (400usize, 300usize);
        let mut gray = vec![85u8; w * h];
        let phi_true = 24.0f32.to_radians();
        let corners_true = synth_corners(0.0, 4.0, 240.0, phi_true, 0.0, w, h);
        // Draw matte-black backplate around the projected white square
        for y in 70..230 {
            for x in 130..270 {
                gray[y * w + x] = 24;
            }
        }
        // Rasterize true perspective-projected white square border from `corners_true` [TL, TR, BR, BL]
        let (tl, tr, br, bl) = (corners_true[0], corners_true[1], corners_true[2], corners_true[3]);
        for y in 80..220 {
            for x in 140..260 {
                // Check if (x, y) is inside the convex quad via cross-products
                let pts = [tl, tr, br, bl];
                let mut inside = true;
                for i in 0..4 {
                    let a = pts[i];
                    let b = pts[(i + 1) % 4];
                    let cross = (b.0 - a.0) * (y as f32 - a.1) - (b.1 - a.1) * (x as f32 - a.0);
                    if cross < 0.0 {
                        inside = false;
                        break;
                    }
                }
                if inside {
                    // Make center hollow (inner 55% dark) so fill matches real Vector white square frame
                    let cx = 0.25 * (tl.0 + tr.0 + br.0 + bl.0);
                    let cy = 0.25 * (tl.1 + tr.1 + br.1 + bl.1);
                    let hw = 0.25 * ((tr.0 - tl.0) + (br.0 - bl.0));
                    let hh = 0.25 * ((bl.1 - tl.1) + (br.1 - tr.1));
                    let in_hole = (x as f32 - cx).abs() < hw * 0.55 && (y as f32 - cy).abs() < hh * 0.55;
                    gray[y * w + x] = if in_hole { 24 } else { 228 };
                }
            }
        }
        let pose = estimate_charger_pose_3d(&gray, w, h, 150, 100, 100, 0.0)
            .expect("should recover 3D pose from perspective white square");
        assert!(
            (pose.normal_yaw_rad - phi_true).abs() < 0.09,
            "expected phi≈{:.2}deg, got {:.2}deg",
            phi_true.to_degrees(),
            pose.normal_yaw_rad.to_degrees()
        );
        assert!(
            (pose.forward_mm - 240.0 * phi_true.cos()).abs() < 18.0,
            "fwd={:.1}mm",
            pose.forward_mm
        );
        assert!(
            (pose.lateral_mm - (-240.0 * phi_true.sin())).abs() < 25.0,
            "lat={:.1}mm",
            pose.lateral_mm
        );
        assert!(pose.reproj_err_px < 1.5, "reproj={}", pose.reproj_err_px);
    }
}
