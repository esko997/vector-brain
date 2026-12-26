//! Synthetic 320x240 camera renderer for `vector-sim`: renders walls, floor, perspective-projected
//! Vector charger backplate icon, raised lift occlusion, flashlight falloff, and dark-room grain.

use crate::world::World;
use vector_brain::map::normalize_angle;
use vector_brain::vision::{CAM_HFOV_RAD, CAM_VFOV_RAD};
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
    flashlight: FlashlightMode,
    rng: &mut SimpleRng,
) -> (Vec<u8>, Vec<u8>, f32) {
    let w = SIM_W;
    let h = SIM_H;
    let mut rgb = vec![0u8; w * h * 3];
    let mut gray = vec![0u8; w * h];

    let fx = (w as f32 * 0.5) / (CAM_HFOV_RAD * 0.5).tan();
    let fy = (h as f32 * 0.5) / (CAM_VFOV_RAD * 0.5).tan();
    let horizon_y = (h as f32 * 0.5 + head_pitch_rad.tan() * fy).clamp(-40.0, h as f32 + 40.0);

    let fl_power = match flashlight {
        FlashlightMode::Off => 0.0f32,
        FlashlightMode::Visor => 110.0,
        FlashlightMode::FullWhite => 185.0,
    };

    // Estimate raw camera luma based on ambient room light + nearby flashlight bounce
    let (center_dist, _, _) = world.raycast(x_mm, y_mm, yaw_rad);
    let bounce_m = (center_dist / 1000.0).clamp(0.15, 2.5);
    let fl_luma = fl_power / (bounce_m * bounce_m + 0.35);
    let raw_luma = (world.ambient_luma + fl_luma * 0.35).clamp(2.0, 130.0);

    // Effective camera brightness gain (models auto-exposure hitting its ceiling in pitch dark)
    let light_scale = (raw_luma / 75.0).clamp(0.18, 1.25);

    // 1. Render 2.5D raycasted walls & hardwood floor across 320 columns
    let mut col_dists = [4500.0f32; SIM_W];
    for col in 0..w {
        let cx_norm = ((col as f32 + 0.5) / w as f32) * 2.0 - 1.0;
        let bearing = -cx_norm * (CAM_HFOV_RAD * 0.5);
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
                // Ceiling
                let c = (110.0 * light_scale).clamp(4.0, 220.0) as u8;
                (c, c, c)
            } else if row < wall_bot {
                // Wall / furniture leg
                let r = (base_col[0] as f32 * illum).clamp(3.0, 245.0) as u8;
                let g = (base_col[1] as f32 * illum).clamp(3.0, 245.0) as u8;
                let b = (base_col[2] as f32 * illum).clamp(3.0, 245.0) as u8;
                (r, g, b)
            } else {
                // Hardwood floor with subtle plank shading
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

    // 2. Perspective-project the physical Vector charger backplate icon (at x = -46, y = 0, facing +X)
    //    Only visible when robot is in front of the charger (x > -40) and facing roughly toward it!
    let dx_c = world.dock.backplate_x - x_mm;
    let dy_c = 0.0 - y_mm;
    let dist_c = dx_c.hypot(dy_c);
    let bear_world = dy_c.atan2(dx_c);
    let rel_bear = normalize_angle(bear_world - yaw_rad);
    // Angle of incidence relative to charger normal (+X): robot must be in front (x > -42)
    let view_ang = (-dy_c).atan2(x_mm - world.dock.backplate_x).abs();

    if x_mm > -40.0
        && dist_c > 85.0
        && dist_c < 1400.0
        && rel_bear.abs() < (CAM_HFOV_RAD * 0.46)
        && view_ang < 1.15
    {
        let depth_c = (dist_c * rel_bear.cos()).max(60.0);
        // Check occlusion against raycast column distances
        let center_col = ((0.5 - rel_bear / CAM_HFOV_RAD) * w as f32).round() as isize;
        let occluded = if center_col >= 0 && (center_col as usize) < w {
            col_dists[center_col as usize] + 45.0 < dist_c
        } else {
            true
        };

        if !occluded {
            // Real Vector charger matte-black backplate is ~58mm wide x 54mm tall around a ~32mm white home icon
            let foreshorten = view_ang.cos().max(0.35);
            let px_w = ((58.0 * fx / depth_c) * foreshorten).clamp(8.0, 160.0) as isize;
            let px_h = (54.0 * fy / depth_c).clamp(8.0, 150.0) as isize;
            let cy_c = (horizon_y + ((38.0 - 34.0) * fy / depth_c)).round() as isize;

            let x0 = center_col - px_w / 2;
            let y0 = cy_c - px_h / 2;

            let d_m = depth_c / 1000.0;
            let icon_illum = ((world.ambient_luma + fl_power / (d_m * d_m + 0.22)) / 72.0).clamp(0.08, 1.35);
            let blk = (24.0 * icon_illum).clamp(6.0, 55.0) as u8;
            let wht = (225.0 * icon_illum).clamp(12.0, 245.0) as u8;

            // Draw matte black square border (22% margin each side) + crisp white home icon outline + dark hollow center
            for dy in 0..px_h {
                let py = y0 + dy;
                if py < 0 || py >= h as isize {
                    continue;
                }
                let ny = dy as f32 / px_h.max(1) as f32;
                for dx in 0..px_w {
                    let px = x0 + dx;
                    if px < 0 || px >= w as isize {
                        continue;
                    }
                    let nx = dx as f32 / px_w.max(1) as f32;
                    let on_border = nx < 0.22 || nx > 0.78 || ny < 0.22 || ny > 0.78;
                    let in_hole = nx > 0.39 && nx < 0.61 && ny > 0.42 && ny < 0.66;
                    let val = if on_border || in_hole { blk } else { wht };
                    let idx = (py as usize * w + px as usize) * 3;
                    rgb[idx] = val;
                    rgb[idx + 1] = val;
                    rgb[idx + 2] = val;
                    gray[py as usize * w + px as usize] = val;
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

    // 4. Realistic dark-room high-ISO grain when scene is dim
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
