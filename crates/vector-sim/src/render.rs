//! Synthetic 320x240 camera renderer for `vector-sim`: renders walls, floor, true 3D ray-plane
//! perspective-projected Vector 2.0 charger backplate icon, raised lift occlusion, rotational
//! motion blur, flashlight falloff, and dark-room grain.

use crate::world::World;
use vector_brain::charger_pose::{POSE_HFOV_RAD, POSE_VFOV_RAD};
use vector_brain::map::normalize_angle;
use vector_proto::FlashlightMode;

pub const SIM_W: usize = 320;
pub const SIM_H: usize = 240;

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
/// Returns `(rgb, gray, raw_cam_luma)`.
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
