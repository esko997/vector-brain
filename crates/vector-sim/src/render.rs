//! Synthetic 320x240 camera renderer for `vector-sim`: renders walls, floor, true 3D ray-plane
//! perspective-projected Vector 2.0 charger backplate icon, raised lift occlusion, rotational
//! motion blur, flashlight falloff, and dark-room grain.

use crate::world::World;
use vector_brain::charger_pose::{POSE_HFOV_RAD, POSE_VFOV_RAD};
use vector_brain::map::normalize_angle;
use vector_brain::tray_stripe::PROVISIONAL_STRIPE_WIDTH_MM;
use vector_proto::FlashlightMode;

pub const SIM_W: usize = 320;
pub const SIM_H: usize = 240;

/// Opt-in synthetic dock tray and center-stripe rendering options (`--stripe-alcove`).
/// Dimensions (ramp slope, tray extent, and `PROVISIONAL_STRIPE_WIDTH_MM`) are provisional
/// approximations for simulator coverage and not measured hardware ground truth.
#[derive(Debug, Clone, Copy)]
pub struct TrayStripeRender {
    pub enabled: bool,
    /// Contrast multiplier for the gray center stripe relative to the matte-black tray
    /// (`1.0` = nominal matte-gray stripe; `<= 0.08` = washed-out negative control).
    pub contrast_scale: f32,
}

pub struct SimpleRng(u64);

impl SimpleRng {
    pub fn new(seed: u64) -> Self {
        Self(seed.wrapping_add(0x9E37_79B9_7F4A_7C15))
    }
    pub fn next_u32(&mut self) -> u32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        (x >> 32) as u32
    }
    /// Uniform in `[-1.0, 1.0]`.
    pub fn signed(&mut self) -> f32 {
        (self.next_u32() as f32 / (u32::MAX as f32)) * 2.0 - 1.0
    }
}

/// Render a 320x240 RGB + grayscale synthetic camera frame from Vector's current physical pose.
/// Returns `(rgb, gray, raw_cam_luma)`. Keeps legacy / `--direct-alcove` / `--hardware-alcove`
/// scenes unchanged (no synthetic tray stripe).
pub fn render_camera(
    world: &World,
    x_mm: f32,
    y_mm: f32,
    yaw_rad: f32,
    head_pitch_rad: f32,
    lift_height: f32,
    omega_rad_s: f32,
    flashlight: FlashlightMode,
    luma_cap: Option<f32>,
    rng: &mut SimpleRng,
) -> (Vec<u8>, Vec<u8>, f32) {
    render_camera_with_tray(
        world,
        x_mm,
        y_mm,
        yaw_rad,
        head_pitch_rad,
        lift_height,
        omega_rad_s,
        flashlight,
        luma_cap,
        None,
        rng,
    )
}

/// Render a 320x240 synthetic camera frame with an optional provisional dock tray + center stripe
/// projected from the dock ramp plane (`--stripe-alcove`).
#[allow(clippy::too_many_arguments)]
pub fn render_camera_with_tray(
    world: &World,
    x_mm: f32,
    y_mm: f32,
    yaw_rad: f32,
    head_pitch_rad: f32,
    lift_height: f32,
    omega_rad_s: f32,
    flashlight: FlashlightMode,
    luma_cap: Option<f32>,
    tray_stripe: Option<TrayStripeRender>,
    rng: &mut SimpleRng,
) -> (Vec<u8>, Vec<u8>, f32) {
    let w = SIM_W;
    let h = SIM_H;
    let mut rgb = vec![0u8; w * h * 3];
    let mut gray = vec![0u8; w * h];

    let cx = w as f32 * 0.5;
    let cy = h as f32 * 0.5;
    let fx = cx / (POSE_HFOV_RAD * 0.5).tan();
    let fy = cy / (POSE_VFOV_RAD * 0.5).tan();
    let horizon_y = (cy + head_pitch_rad.tan() * fy).clamp(-40.0, h as f32 + 40.0);

    let fl_power = match flashlight {
        FlashlightMode::Off => 0.0f32,
        FlashlightMode::Visor => 110.0,
        FlashlightMode::FullWhite => 185.0,
    };

    // Estimate raw camera luma based on ambient room light + nearby flashlight bounce
    let (center_dist, _, _) = world.raycast(x_mm, y_mm, yaw_rad);
    let bounce_m = (center_dist / 1000.0).clamp(0.15, 2.5);
    let fl_luma = fl_power / (bounce_m * bounce_m + 0.35);
    let raw_luma = (world.ambient_luma + fl_luma * 0.35).clamp(2.0, luma_cap.unwrap_or(130.0));

    // Effective camera brightness gain (models auto-exposure hitting its ceiling in pitch dark)
    let light_scale = (raw_luma / 75.0).clamp(0.18, 1.25);

    // 1. Render 2.5D raycasted walls, furniture legs & hardwood floor across 320 columns
    let mut col_dists = [4500.0f32; SIM_W];
    for col in 0..w {
        let bearing = -((col as f32 + 0.5 - cx) / fx).atan();
        let ray_ang = yaw_rad + bearing;
        let (dist_mm, base_col, _) = world.raycast(x_mm, y_mm, ray_ang);
        col_dists[col] = dist_mm;

        let depth_mm = (dist_mm * bearing.cos()).max(30.0);
        // Wall bottom meets floor at cam_height = 38mm below optical axis; wall top ~280mm above floor
        let wall_bot = (horizon_y + (38.0 * fy / depth_mm)).clamp(0.0, h as f32) as usize;
        let wall_top = (horizon_y - (260.0 * fy / depth_mm)).clamp(0.0, h as f32) as usize;

        let dist_m = depth_mm / 1000.0;
        let col_fl = fl_power / (dist_m * dist_m + 0.30);
        let illum = ((world.ambient_luma + col_fl * 0.55) / 75.0).clamp(0.12, 1.35);

        for row in 0..h {
            let (r, g, b) = if row < wall_top {
                let c = (110.0 * light_scale).clamp(4.0, 220.0) as u8;
                (c, c, c)
            } else if row < wall_bot {
                let r = (base_col[0] as f32 * illum).clamp(3.0, 245.0) as u8;
                let g = (base_col[1] as f32 * illum).clamp(3.0, 245.0) as u8;
                let b = (base_col[2] as f32 * illum).clamp(3.0, 245.0) as u8;
                (r, g, b)
            } else {
                let dy = (row as f32 - horizon_y).max(4.0);
                let floor_d_m = ((38.0 * fy / dy) / 1000.0).clamp(0.08, 3.0);
                let f_illum = ((world.ambient_luma + fl_power / (floor_d_m * floor_d_m + 0.25) * 0.55) / 75.0)
                    .clamp(0.10, 1.30);
                let r = (108.0 * f_illum).clamp(3.0, 230.0) as u8;
                let g = (84.0 * f_illum).clamp(3.0, 210.0) as u8;
                let b = (62.0 * f_illum).clamp(3.0, 190.0) as u8;
                (r, g, b)
            };
            let idx = (row * w + col) * 3;
            rgb[idx] = r;
            rgb[idx + 1] = g;
            rgb[idx + 2] = b;
            gray[row * w + col] = ((r as u32 * 77 + g as u32 * 150 + b as u32 * 29) >> 8) as u8;
        }
    }

    // 2. Exact 3D perspective ray-plane projection of Vector 2.0's matte-black charger backplate
    //    (80x76mm) + crisp 52x52mm white outer square border + centered white house icon!
    //    Matches `charger_pose.rs` pinhole intrinsics identically so 4-corner 3D PnP runs verbatim!
    let dx_c = world.dock.backplate_x - x_mm;
    let dy_c = 0.0 - y_mm;
    let dist_c = dx_c.hypot(dy_c);
    let bear_world = dy_c.atan2(dx_c);
    let rel_bear = normalize_angle(bear_world - yaw_rad);
    let view_ang = (-dy_c).atan2(x_mm - world.dock.backplate_x).abs();

    if x_mm > world.dock.backplate_x + 12.0
        && dist_c > 80.0
        && dist_c < 1400.0
        && rel_bear.abs() < (POSE_HFOV_RAD * 0.52)
        && view_ang < 1.18
    {
        let cos_y = yaw_rad.cos();
        let sin_y = yaw_rad.sin();
        let cos_p = head_pitch_rad.cos();
        let sin_p = head_pitch_rad.sin();
        let cam_z_mm = 38.0f32;
        let icon_center_z_mm = 36.0f32;

        // Compute tight image bounding box by projecting the 4 corners of the 82x76mm black plaque
        let plaque_hw = 41.0f32;
        let plaque_hh = 38.0f32;
        let mut u_min = w as f32;
        let mut u_max = 0.0f32;
        let mut v_min = h as f32;
        let mut v_max = 0.0f32;
        let mut any_in_front = false;
        for &(wy, wz) in &[
            (-plaque_hw, icon_center_z_mm - plaque_hh),
            (plaque_hw, icon_center_z_mm - plaque_hh),
            (plaque_hw, icon_center_z_mm + plaque_hh),
            (-plaque_hw, icon_center_z_mm + plaque_hh),
        ] {
            let rx_w = world.dock.backplate_x - x_mm;
            let ry_w = wy - y_mm;
            let rz_w = wz - cam_z_mm;
            // Robot level frame: +zr = forward, +xr = right, +yr = down (-world_z)
            let zr = rx_w * cos_y + ry_w * sin_y;
            let xr = rx_w * sin_y - ry_w * cos_y;
            let yr = -rz_w;
            // Camera pitched frame
            let xc = xr;
            let yc = yr * cos_p + zr * sin_p;
            let zc = -yr * sin_p + zr * cos_p;
            if zc > 25.0 {
                any_in_front = true;
                let u = cx + fx * (xc / zc);
                let v = cy + fy * (yc / zc);
                u_min = u_min.min(u);
                u_max = u_max.max(u);
                v_min = v_min.min(v);
                v_max = v_max.max(v);
            }
        }

        if any_in_front {
            let px0 = (u_min.floor() as isize - 1).clamp(0, w as isize - 1) as usize;
            let px1 = (u_max.ceil() as isize + 1).clamp(0, w as isize - 1) as usize;
            let py0 = (v_min.floor() as isize - 1).clamp(0, h as isize - 1) as usize;
            let py1 = (v_max.ceil() as isize + 1).clamp(0, h as isize - 1) as usize;

            let depth_m = (dist_c * rel_bear.cos()).max(60.0) / 1000.0;
            let icon_illum = ((world.ambient_luma + fl_power / (depth_m * depth_m + 0.22)) / 72.0)
                .clamp(0.09, 1.35);
            let blk = (20.0 * icon_illum).clamp(5.0, 48.0) as u8;
            let wht = (228.0 * icon_illum).clamp(16.0, 246.0) as u8;

            for py in py0..=py1 {
                let yc_ray = (py as f32 + 0.5 - cy) / fy;
                for px in px0..=px1 {
                    let xc_ray = (px as f32 + 0.5 - cx) / fx;
                    // Un-pitch ray into robot level frame
                    let xr = xc_ray;
                    let yr = yc_ray * cos_p - sin_p;
                    let zr = yc_ray * sin_p + cos_p;
                    // Transform ray to world frame
                    let rdx = zr * cos_y + xr * sin_y;
                    let rdy = zr * sin_y - xr * cos_y;
                    let rdz = -yr;
                    if rdx >= -1e-4 {
                        continue;
                    }
                    let t = (world.dock.backplate_x - x_mm) / rdx;
                    if t <= 20.0 {
                        continue;
                    }
                    let ray_xy_dist = t * rdx.hypot(rdy);
                    // Occlusion check against walls / furniture / table legs!
                    if col_dists[px] + 35.0 < ray_xy_dist {
                        continue;
                    }
                    let hy = y_mm + t * rdy;
                    let hz = cam_z_mm + t * rdz;
                    let v_mm = hz - icon_center_z_mm;
                    if hy.abs() <= plaque_hw && v_mm.abs() <= plaque_hh {
                        // Outer white square is exactly 52.0 x 52.0 mm (half = 26.0 mm),
                        // stroke thickness ~5.0 mm (inner moat 21.0 mm), plus small centered house!
                        let ax = hy.abs();
                        let ay = v_mm.abs();
                        let on_white_square = ax <= 26.0 && ay <= 26.0 && (ax >= 20.5 || ay >= 20.5);
                        // Small centered house icon (matches real Vector 2.0 charger graphic)
                        let in_roof = v_mm >= 1.5 && v_mm <= 11.5 && ax <= (11.5 - v_mm) * 1.15;
                        let in_house_body = v_mm >= -10.5 && v_mm <= 2.0 && ax <= 8.5;
                        let in_door = v_mm >= -10.5 && v_mm <= -1.0 && ax <= 3.0;
                        let on_house = (in_roof || in_house_body) && !in_door;

                        let val = if on_white_square || on_house { wht } else { blk };
                        let idx = (py * w + px) * 3;
                        rgb[idx] = val;
                        rgb[idx + 1] = val;
                        rgb[idx + 2] = val;
                        gray[py * w + px] = val;
                    }
                }
            }
        }
    }

    // 2b. Opt-in 3D ray-plane projection of the matte-black charger tray base + centered
    //     matte-gray guide stripe sloping down from the backplate toward the front ramp lip.
    //     Provisional dimensions only (pending physical caliper verification).
    if let Some(tray_cfg) = tray_stripe.filter(|t| t.enabled) {
        if x_mm > world.dock.backplate_x + 12.0
            && dist_c > 70.0
            && dist_c < 1400.0
            && rel_bear.abs() < (POSE_HFOV_RAD * 0.65)
            && view_ang < 1.25
        {
            let cos_y = yaw_rad.cos();
            let sin_y = yaw_rad.sin();
            let cos_p = head_pitch_rad.cos();
            let sin_p = head_pitch_rad.sin();
            let cam_z_mm = 38.0f32;

            // Provisional sloped tray ramp plane: z(x) = z_back - (x - backplate_x) * tan(slope)
            let tray_z_back_mm = 10.0f32;
            let tan_slope = 10.0_f32.to_radians().tan();
            let c_plane = tray_z_back_mm + world.dock.backplate_x * tan_slope;
            let tray_x_min = world.dock.backplate_x;
            let tray_x_max = 64.0f32;
            let stripe_x_min = -24.0f32; // Recessed dark contact-pin bay ahead of backplate
            let stripe_x_max = 60.0f32;
            let tray_hw = 48.0f32;
            let stripe_hw = 0.5 * PROVISIONAL_STRIPE_WIDTH_MM;

            let mut u_min = w as f32;
            let mut u_max = 0.0f32;
            let mut v_min = h as f32;
            let mut v_max = 0.0f32;
            let mut any_visible = false;
            for &wx in &[tray_x_min, tray_x_max] {
                let wz = tray_z_back_mm - (wx - world.dock.backplate_x) * tan_slope;
                for &wy in &[-tray_hw, tray_hw] {
                    let rx_w = wx - x_mm;
                    let ry_w = wy - y_mm;
                    let rz_w = wz - cam_z_mm;
                    let zr = rx_w * cos_y + ry_w * sin_y;
                    let xr = rx_w * sin_y - ry_w * cos_y;
                    let yr = -rz_w;
                    let xc = xr;
                    let yc = yr * cos_p + zr * sin_p;
                    let zc = -yr * sin_p + zr * cos_p;
                    if zc > 20.0 {
                        any_visible = true;
                        let u = cx + fx * (xc / zc);
                        let v = cy + fy * (yc / zc);
                        u_min = u_min.min(u);
                        u_max = u_max.max(u);
                        v_min = v_min.min(v);
                        v_max = v_max.max(v);
                    } else {
                        // Near-plane clipping: front corners close to/behind lens span bottom edge.
                        any_visible = true;
                        u_min = 0.0;
                        u_max = w as f32;
                        v_max = h as f32;
                    }
                }
            }

            if any_visible {
                let px0 = (u_min.floor() as isize - 1).clamp(0, w as isize - 1) as usize;
                let px1 = (u_max.ceil() as isize + 1).clamp(0, w as isize - 1) as usize;
                let py0 = (v_min.floor() as isize - 1).clamp(0, h as isize - 1) as usize;
                let py1 = (v_max.ceil() as isize + 1).clamp(0, h as isize - 1) as usize;

                let depth_m = (dist_c * rel_bear.cos()).max(60.0) / 1000.0;
                let tray_illum = ((world.ambient_luma + fl_power / (depth_m * depth_m + 0.22)) / 72.0)
                    .clamp(0.09, 1.35);
                let tray_blk = (16.0 * tray_illum).clamp(4.0, 42.0);
                let stripe_nom = 115.0 * tray_illum;
                let c_scale = tray_cfg.contrast_scale.clamp(0.0, 1.5);
                let tray_blk_u8 = tray_blk as u8;
                let stripe_u8 = (tray_blk + (stripe_nom - tray_blk) * c_scale)
                    .clamp(tray_blk, 235.0) as u8;

                let plane_num = c_plane - (cam_z_mm + x_mm * tan_slope);
                for py in py0..=py1 {
                    let yc_ray = (py as f32 + 0.5 - cy) / fy;
                    for px in px0..=px1 {
                        let xc_ray = (px as f32 + 0.5 - cx) / fx;
                        let xr = xc_ray;
                        let yr = yc_ray * cos_p - sin_p;
                        let zr = yc_ray * sin_p + cos_p;
                        let rdx = zr * cos_y + xr * sin_y;
                        let rdy = zr * sin_y - xr * cos_y;
                        let rdz = -yr;
                        let denom = rdz + rdx * tan_slope;
                        if denom >= -1e-4 {
                            continue;
                        }
                        let t = plane_num / denom;
                        if t <= 20.0 {
                            continue;
                        }
                        let ray_xy_dist = t * rdx.hypot(rdy);
                        if col_dists[px] + 15.0 < ray_xy_dist {
                            continue;
                        }
                        let hx = x_mm + t * rdx;
                        let hy = y_mm + t * rdy;
                        if hx >= tray_x_min && hx <= tray_x_max && hy.abs() <= tray_hw {
                            let on_stripe =
                                hx >= stripe_x_min && hx <= stripe_x_max && hy.abs() <= stripe_hw;
                            let val = if on_stripe { stripe_u8 } else { tray_blk_u8 };
                            let idx = (py * w + px) * 3;
                            rgb[idx] = val;
                            rgb[idx + 1] = val;
                            rgb[idx + 2] = val;
                            gray[py * w + px] = val;
                        }
                    }
                }
            }
        }
    }

    // 3. Raised lift occlusion (if lift_height > 0.35, Vector's black lift arm blocks bottom-middle view!)
    if lift_height > 0.35 {
        let bar_y = ((h as f32) * (0.85 - (lift_height - 0.35) * 0.5)).clamp(80.0, 210.0) as usize;
        for row in bar_y..h {
            for col in (w / 5)..((w * 4) / 5) {
                let is_bar = row < bar_y + 18 || col < w / 5 + 16 || col > (w * 4) / 5 - 16;
                if is_bar {
                    let idx = (row * w + col) * 3;
                    rgb[idx] = 14;
                    rgb[idx + 1] = 14;
                    rgb[idx + 2] = 16;
                    gray[row * w + col] = 14;
                }
            }
        }
    }

    // 4. Rotational motion blur during fast spins (real OV7251/GC0308 rolling exposure ~45-70ms!)
    if omega_rad_s.abs() > 0.75 {
        let exposure_s = if raw_luma < 20.0 { 0.085 } else { 0.045 };
        let blur_r = ((omega_rad_s.abs() * exposure_s * fx * 0.5).round() as usize).clamp(1, 12);
        let mut g_blur = vec![0u8; w * h];
        let mut rgb_blur = vec![0u8; w * h * 3];
        for y in 0..h {
            let row = y * w;
            for x in 0..w {
                let x0 = x.saturating_sub(blur_r);
                let x1 = (x + blur_r).min(w - 1);
                let n = (x1 - x0 + 1) as u32;
                let (mut sr, mut sg, mut sb, mut sv) = (0u32, 0u32, 0u32, 0u32);
                for xx in x0..=x1 {
                    let i = (row + xx) * 3;
                    sr += rgb[i] as u32;
                    sg += rgb[i + 1] as u32;
                    sb += rgb[i + 2] as u32;
                    sv += gray[row + xx] as u32;
                }
                let di = (row + x) * 3;
                rgb_blur[di] = (sr / n) as u8;
                rgb_blur[di + 1] = (sg / n) as u8;
                rgb_blur[di + 2] = (sb / n) as u8;
                g_blur[row + x] = (sv / n) as u8;
            }
        }
        rgb = rgb_blur;
        gray = g_blur;
    }

    // 5. Realistic dark-room high-ISO grain when scene is dim
    if raw_luma < 18.0 {
        let noise_amp = (18.0 - raw_luma) * 1.4;
        for p in 0..(w * h) {
            let n = (rng.signed() * noise_amp) as i32;
            let g = (gray[p] as i32 + n).clamp(0, 255) as u8;
            gray[p] = g;
            let i = p * 3;
            rgb[i] = (rgb[i] as i32 + n).clamp(0, 255) as u8;
            rgb[i + 1] = (rgb[i + 1] as i32 + n).clamp(0, 255) as u8;
            rgb[i + 2] = (rgb[i + 2] as i32 + n).clamp(0, 255) as u8;
        }
    }

    (rgb, gray, raw_luma)
}

#[cfg(test)]
mod tests {
    use super::*;
    use vector_brain::charger_pose::CHARGER_SQUARE_MM;
    use vector_brain::dock_evidence::tray_pose;
    use vector_brain::state::VisionOverlay;
    use vector_brain::tray_stripe;
    use vector_brain::vision;

    fn project_icon_corners(
        world: &World,
        x_mm: f32,
        y_mm: f32,
        yaw_rad: f32,
        cam_pitch_rad: f32,
    ) -> [(f32, f32); 4] {
        let cx = SIM_W as f32 * 0.5;
        let cy = SIM_H as f32 * 0.5;
        let fx = cx / (POSE_HFOV_RAD * 0.5).tan();
        let fy = cy / (POSE_VFOV_RAD * 0.5).tan();
        let cos_y = yaw_rad.cos();
        let sin_y = yaw_rad.sin();
        let cos_p = cam_pitch_rad.cos();
        let sin_p = cam_pitch_rad.sin();
        let cam_z = 38.0f32;
        let icon_z = 36.0f32;
        let half = 0.5 * CHARGER_SQUARE_MM;
        let pts = [
            (-half, icon_z + half), // TL
            (half, icon_z + half),  // TR
            (half, icon_z - half),  // BR
            (-half, icon_z - half), // BL
        ];
        let mut corners = [(0.0f32, 0.0f32); 4];
        for (i, &(wy, wz)) in pts.iter().enumerate() {
            let rx_w = world.dock.backplate_x - x_mm;
            let ry_w = wy - y_mm;
            let rz_w = wz - cam_z;
            let zr = rx_w * cos_y + ry_w * sin_y;
            let xr = rx_w * sin_y - ry_w * cos_y;
            let yr = -rz_w;
            let xc = xr;
            let yc = yr * cos_p + zr * sin_p;
            let zc = -yr * sin_p + zr * cos_p;
            assert!(zc > 20.0, "icon corner behind camera");
            corners[i] = (cx + fx * (xc / zc), cy + fy * (yc / zc));
        }
        corners
    }

    #[test]
    fn tray_stripe_head_on_and_offset_views_recover_signed_lateral_mm() {
        let world = World::alcove_4leg_table(8.0);
        let tray_on = Some(TrayStripeRender {
            enabled: true,
            contrast_scale: 1.0,
        });
        let lens_offset = 34.0f32;

        // (chassis_x, chassis_y, yaw_deg) covering head-on, ±15mm, and ±30mm offsets
        // with the 34mm hardware camera lever arm applied to the lens position.
        let cases = [
            (215.0f32, 0.0f32, 180.0f32, 0.0f32),
            (216.0, 15.0, -176.0, 0.0),
            (216.0, -15.0, 176.0, 0.0),
            (220.0, 30.0, -174.0, 0.0),
            (220.0, -30.0, 174.0, 0.0),
            (220.0, 30.0, 180.0, 0.0),
            (220.0, -30.0, 180.0, 0.0),
        ];

        for (i, &(cx_mm, cy_mm, yaw_deg, cam_pitch)) in cases.iter().enumerate() {
            let yaw = yaw_deg.to_radians();
            let lx = cx_mm + lens_offset * yaw.cos();
            let ly = cy_mm + lens_offset * yaw.sin();
            let mut rng = SimpleRng::new(7100 + i as u64);
            let (rgb, gray, _) = render_camera_with_tray(
                &world,
                lx,
                ly,
                yaw,
                cam_pitch,
                0.0,
                0.0,
                FlashlightMode::FullWhite,
                Some(11.0),
                tray_on,
                &mut rng,
            );
            let corners = project_icon_corners(&world, lx, ly, yaw, cam_pitch);
            let est = tray_stripe::estimate(&gray, SIM_W, SIM_H, corners)
                .expect("stable standoff view should recognize tray stripe");
            assert!(
                (est.lateral_mm - ly).abs() < 4.5,
                "case {i} (lens_y={ly:+.1}): got lat={:+.2}mm",
                est.lateral_mm
            );
            if ly.abs() >= 10.0 {
                assert_eq!(
                    est.lateral_mm.signum(),
                    ly.signum(),
                    "case {i} wrong sign: got {:+.2}mm for lens_y={ly:+.1}",
                    est.lateral_mm
                );
            } else {
                assert!(est.lateral_mm.abs() < 3.0, "head-on lat={:+.2}mm", est.lateral_mm);
                assert!(
                    est.normal_yaw_rad.abs() < 0.06,
                    "head-on yaw={:+.3}rad",
                    est.normal_yaw_rad
                );
            }
            assert!(est.confidence >= 0.65, "case {i} low conf={:.2}", est.confidence);

            // End-to-end check through `vision::analyze_rgb_gray` + `dock_evidence::tray_pose`
            let vres = vision::analyze_rgb_gray(&rgb, &gray, SIM_W, SIM_H, cam_pitch, &[]);
            assert!(vres.charger_detected, "case {i} charger not detected");
            let vtray = vres.tray.expect("case {i} vision pipeline missed tray stripe");
            assert!(
                (vtray.lateral_mm - ly).abs() < 6.0,
                "case {i} vision tray lat={:+.2}mm vs lens_y={ly:+.1}mm",
                vtray.lateral_mm
            );
            let overlay = VisionOverlay {
                charger_pose_3d: vres.charger_pose_3d,
                tray: vres.tray,
                ..Default::default()
            };
            assert!(
                tray_pose(&overlay).is_some(),
                "case {i} tray_pose geometric consistency gate rejected clean render"
            );
        }
    }

    #[test]
    fn tray_stripe_rejects_clipped_low_contrast_and_legacy_views() {
        let world = World::alcove_4leg_table(8.0);
        let tray_on = Some(TrayStripeRender {
            enabled: true,
            contrast_scale: 1.0,
        });

        // 1. Legacy renderer (`render_camera`) keeps tray disabled
        let mut rng_leg = SimpleRng::new(7200);
        let (_, gray_leg, _) = render_camera(
            &world,
            181.0,
            0.0,
            std::f32::consts::PI,
            0.0,
            0.0,
            0.0,
            FlashlightMode::FullWhite,
            Some(11.0),
            &mut rng_leg,
        );
        let c_leg = project_icon_corners(&world, 181.0, 0.0, std::f32::consts::PI, 0.0);
        assert!(tray_stripe::estimate(&gray_leg, SIM_W, SIM_H, c_leg).is_none());

        // 2. Clipped close-up view (fwd = 94 mm): tray extends past image bottom
        let mut rng_clip = SimpleRng::new(7201);
        let (_, gray_clip, _) = render_camera_with_tray(
            &world,
            46.0,
            5.0,
            std::f32::consts::PI,
            0.0,
            0.0,
            0.0,
            FlashlightMode::FullWhite,
            Some(11.0),
            tray_on,
            &mut rng_clip,
        );
        let c_clip = project_icon_corners(&world, 46.0, 5.0, std::f32::consts::PI, 0.0);
        assert!(tray_stripe::estimate(&gray_clip, SIM_W, SIM_H, c_clip).is_none());

        // 3. Clipped by upward head pitch at close standoff
        let mut rng_up = SimpleRng::new(7202);
        let (_, gray_up, _) = render_camera_with_tray(
            &world,
            92.0,
            0.0,
            std::f32::consts::PI,
            0.24,
            0.0,
            0.0,
            FlashlightMode::FullWhite,
            Some(11.0),
            tray_on,
            &mut rng_up,
        );
        let c_up = project_icon_corners(&world, 92.0, 0.0, std::f32::consts::PI, 0.24);
        assert!(tray_stripe::estimate(&gray_up, SIM_W, SIM_H, c_up).is_none());

        // 4. Low-contrast washed-out tray negative control at nominal standoff
        let mut rng_low = SimpleRng::new(7203);
        let (_, gray_low, _) = render_camera_with_tray(
            &world,
            181.0,
            12.0,
            (-176.0f32).to_radians(),
            0.0,
            0.0,
            0.0,
            FlashlightMode::FullWhite,
            Some(11.0),
            Some(TrayStripeRender {
                enabled: true,
                contrast_scale: 0.04,
            }),
            &mut rng_low,
        );
        let c_low = project_icon_corners(&world, 181.0, 12.0, (-176.0f32).to_radians(), 0.0);
        assert!(tray_stripe::estimate(&gray_low, SIM_W, SIM_H, c_low).is_none());

        // 5. Negative away-facing view (no charger, no tray)
        let mut rng_away = SimpleRng::new(7204);
        let (rgb_away, gray_away, _) = render_camera_with_tray(
            &world,
            215.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            FlashlightMode::FullWhite,
            Some(11.0),
            tray_on,
            &mut rng_away,
        );
        let vres_away = vision::analyze_rgb_gray(&rgb_away, &gray_away, SIM_W, SIM_H, 0.0, &[]);
        assert!(!vres_away.charger_detected);
        assert!(vres_away.tray.is_none());
    }
}
