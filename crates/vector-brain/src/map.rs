use serde::{Deserialize, Serialize};
use std::collections::{BinaryHeap, HashMap};
use std::path::Path;
use vector_proto::TelemetryFrame;

/// 2D Occupancy Grid: 200x200 cells at 40mm/cell = 8.0m x 8.0m mapped area centered at (0,0) = charger.
pub const GRID_W: usize = 200;
pub const GRID_H: usize = 200;
pub const CELL_MM: f32 = 40.0;

/// Vector physical constants from Anki HAL: (0.96 * 29.0 * 0.25 * PI) / 172.3 = 0.1269 mm/tick
const WHEEL_MM_PER_TICK: f32 = 0.1269;
const WHEELBASE_MM: f32 = 48.0;

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub struct Pose2D {
    pub x_mm: f32,
    pub y_mm: f32,
    /// Radians; 0 = +X (forward off charger)
    pub yaw_rad: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AprilTagLandmark {
    pub id: u16,
    pub room: String,
    pub x_mm: f32,
    pub y_mm: f32,
    pub yaw_rad: f32,
    pub last_seen_ms: u64,
    pub observations: u32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RoomAnnotation {
    pub name: String,
    pub x_mm: f32,
    pub y_mm: f32,
    pub caption: String,
    pub updated_ms: u64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MapSummary {
    pub width_cells: usize,
    pub height_cells: usize,
    pub cell_mm: f32,
    pub pose: Pose2D,
    pub charger_pose: Pose2D,
    pub explored_area_m2: f32,
    pub bounding_width_m: f32,
    pub bounding_height_m: f32,
    pub landmarks: Vec<AprilTagLandmark>,
    pub rooms: Vec<RoomAnnotation>,
    /// RLE or flat i8 log-odds grid (-128..127: < -10 free, > 15 occupied, 0 unknown)
    pub cells: Vec<i8>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SpatialMap {
    pub pose: Pose2D,
    pub charger_pose: Pose2D,
    /// Log-odds occupancy per cell (-100 = definitely free, 0 = unknown, +100 = definitely wall/obstacle)
    pub grid: Vec<i8>,
    pub landmarks: HashMap<u16, AprilTagLandmark>,
    pub rooms: Vec<RoomAnnotation>,
    #[serde(skip)]
    last_enc: Option<[i32; 2]>,
    #[serde(skip)]
    last_ts_ms: Option<u64>,
}

impl Default for SpatialMap {
    fn default() -> Self {
        Self {
            pose: Pose2D::default(),
            charger_pose: Pose2D::default(),
            grid: vec![0i8; GRID_W * GRID_H],
            landmarks: HashMap::new(),
            rooms: Vec::new(),
            last_enc: None,
            last_ts_ms: None,
        }
    }
}

impl SpatialMap {
    pub fn load(path: &Path) -> Self {
        if let Ok(txt) = std::fs::read_to_string(path) {
            if let Ok(mut m) = serde_json::from_str::<Self>(&txt) {
                if m.grid.len() == GRID_W * GRID_H {
                    m.last_enc = None;
                    m.last_ts_ms = None;
                    return m;
                }
            }
        }
        Self::default()
    }

    pub fn save(&self, path: &Path) {
        if let Ok(json) = serde_json::to_string(self) {
            let _ = std::fs::write(path, json);
        }
    }

    pub fn world_to_cell(x_mm: f32, y_mm: f32) -> Option<(usize, usize)> {
        let cx = (x_mm / CELL_MM).round() as isize + (GRID_W as isize / 2);
        let cy = (y_mm / CELL_MM).round() as isize + (GRID_H as isize / 2);
        if cx >= 0 && cy >= 0 && (cx as usize) < GRID_W && (cy as usize) < GRID_H {
            Some((cx as usize, cy as usize))
        } else {
            None
        }
    }

    pub fn cell_to_world(cx: usize, cy: usize) -> (f32, f32) {
        let x = (cx as f32 - (GRID_W as f32 / 2.0)) * CELL_MM;
        let y = (cy as f32 - (GRID_H as f32 / 2.0)) * CELL_MM;
        (x, y)
    }

    /// Update pose from wheel encoders + gravity-projected IMU gyro yaw, and raycast ToF proximity into the 2D grid.
    pub fn update_from_telemetry(&mut self, t: &TelemetryFrame) {
        let l_enc = t.encoders[0].pos;
        let r_enc = -t.encoders[1].pos; // MOTOR_RIGHT is inverted in Anki HAL

        if t.on_charger {
            // Re-anchor smoothly to charger origin when physically docked
            self.pose.x_mm = self.pose.x_mm * 0.8 + self.charger_pose.x_mm * 0.2;
            self.pose.y_mm = self.pose.y_mm * 0.8 + self.charger_pose.y_mm * 0.2;
        }

        if let (Some(prev_enc), Some(prev_ts)) = (self.last_enc, self.last_ts_ms) {
            let dt = ((t.timestamp_ms.saturating_sub(prev_ts)) as f32 / 1000.0).clamp(0.0, 0.25);
            let dr = (r_enc - prev_enc[0]) as f32 * WHEEL_MM_PER_TICK;
            let dl = (l_enc - prev_enc[1]) as f32 * WHEEL_MM_PER_TICK;

            // Ignore wild jumps on restart
            if dr.abs() < 120.0 && dl.abs() < 120.0 {
                let ds = 0.5 * (dr + dl);
                let dyaw_wheel = (dr - dl) / WHEELBASE_MM;

                // Project 3D BMI160 gyro onto vertical gravity unit vector (invariant to head pitch!)
                let ax = t.imu.accel_g[0];
                let ay = t.imu.accel_g[1];
                let az = t.imu.accel_g[2];
                let amag = (ax * ax + ay * ay + az * az).sqrt();
                let dyaw = if amag > 0.5 && amag < 1.5 {
                    let gx = t.imu.gyro_dps[0];
                    let gy = t.imu.gyro_dps[1];
                    let gz = t.imu.gyro_dps[2];
                    let yaw_dps = (gx * (-ax) + gy * (-ay) + gz * (-az)) / amag;
                    let dyaw_imu = yaw_dps.to_radians() * dt;
                    // Blend IMU gyro (80%, immune to tread slip) with wheel odometry (20%)
                    if ds.abs() > 0.2 || dyaw_wheel.abs() > 0.002 {
                        0.80 * dyaw_imu + 0.20 * dyaw_wheel
                    } else if yaw_dps.abs() > 2.0 {
                        dyaw_imu
                    } else {
                        0.0
                    }
                } else {
                    dyaw_wheel
                };

                let mid_yaw = self.pose.yaw_rad + 0.5 * dyaw;
                self.pose.x_mm += ds * mid_yaw.cos();
                self.pose.y_mm += ds * mid_yaw.sin();
                self.pose.yaw_rad = normalize_angle(self.pose.yaw_rad + dyaw);
            }
        }

        self.last_enc = Some([r_enc, l_enc]);
        self.last_ts_ms = Some(t.timestamp_ms);

        // Mark robot footprint as free
        if let Some((rx, ry)) = Self::world_to_cell(self.pose.x_mm, self.pose.y_mm) {
            self.adjust_cell(rx, ry, -8);
        }

        // Raycast ToF laser sensor when reading is reliable (signal_rate > 1500, range 35..800 mm)
        let range_mm = t.prox.raw_range_mm as f32;
        if t.prox.signal_rate_mcps > 1500 && range_mm >= 35.0 && range_mm <= 780.0 {
            let hit = range_mm < 620.0;
            self.raycast_tof(range_mm.min(620.0), hit);
        }
    }

    fn adjust_cell(&mut self, cx: usize, cy: usize, delta: i8) {
        let idx = cy * GRID_W + cx;
        self.grid[idx] = self.grid[idx].saturating_add(delta).clamp(-100, 100);
    }

    fn raycast_tof(&mut self, dist_mm: f32, mark_hit: bool) {
        let steps = (dist_mm / (CELL_MM * 0.5)).ceil() as usize;
        let cos = self.pose.yaw_rad.cos();
        let sin = self.pose.yaw_rad.sin();
        for s in 1..steps {
            let d = (s as f32) * (CELL_MM * 0.5);
            let wx = self.pose.x_mm + d * cos;
            let wy = self.pose.y_mm + d * sin;
            if let Some((cx, cy)) = Self::world_to_cell(wx, wy) {
                self.adjust_cell(cx, cy, -4);
            }
        }
        if mark_hit {
            let wx = self.pose.x_mm + dist_mm * cos;
            let wy = self.pose.y_mm + dist_mm * sin;
            if let Some((cx, cy)) = Self::world_to_cell(wx, wy) {
                self.adjust_cell(cx, cy, 18);
            }
        }
    }

    /// Observe an AprilTag at relative `(dist_mm, bearing_rad)`: either register new landmark or relocalize pose!
    pub fn observe_apriltag(&mut self, tag_id: u16, dist_mm: f32, bearing_rad: f32, now_ms: u64) {
        let world_angle = self.pose.yaw_rad + bearing_rad;
        let est_x = self.pose.x_mm + dist_mm * world_angle.cos();
        let est_y = self.pose.y_mm + dist_mm * world_angle.sin();

        if let Some(lm) = self.landmarks.get_mut(&tag_id) {
            // Relocalize robot pose gently toward known tag anchor (eliminates odometry drift!)
            let expected_rx = lm.x_mm - dist_mm * world_angle.cos();
            let expected_ry = lm.y_mm - dist_mm * world_angle.sin();
            self.pose.x_mm = self.pose.x_mm * 0.65 + expected_rx * 0.35;
            self.pose.y_mm = self.pose.y_mm * 0.65 + expected_ry * 0.35;
            lm.last_seen_ms = now_ms;
            lm.observations += 1;
        } else {
            let room = if tag_id == 0 {
                "Charger Dock".to_string()
            } else {
                format!("Zone {}", tag_id)
            };
            self.landmarks.insert(
                tag_id,
                AprilTagLandmark {
                    id: tag_id,
                    room,
                    x_mm: est_x,
                    y_mm: est_y,
                    yaw_rad: normalize_angle(world_angle + std::f32::consts::PI),
                    last_seen_ms: now_ms,
                    observations: 1,
                },
            );
        }
    }

    pub fn add_room_annotation(&mut self, name: String, caption: String, now_ms: u64) {
        if let Some(existing) = self
            .rooms
            .iter_mut()
            .find(|r| r.name.eq_ignore_ascii_case(&name))
        {
            existing.caption = caption;
            existing.updated_ms = now_ms;
            return;
        }
        self.rooms.push(RoomAnnotation {
            name,
            x_mm: self.pose.x_mm,
            y_mm: self.pose.y_mm,
            caption,
            updated_ms: now_ms,
        });
    }

    /// A* shortest collision-free path from current pose to `(goal_x_mm, goal_y_mm)`.
    pub fn plan_path_mm(&self, goal_x_mm: f32, goal_y_mm: f32) -> Vec<(f32, f32)> {
        let Some(start) = Self::world_to_cell(self.pose.x_mm, self.pose.y_mm) else {
            return vec![(goal_x_mm, goal_y_mm)];
        };
        let Some(goal) = Self::world_to_cell(goal_x_mm, goal_y_mm) else {
            return vec![(goal_x_mm, goal_y_mm)];
        };
        if start == goal {
            return vec![(goal_x_mm, goal_y_mm)];
        }

        #[derive(Copy, Clone, Eq, PartialEq)]
        struct Node {
            f: i32,
            g: i32,
            x: usize,
            y: usize,
        }
        impl Ord for Node {
            fn cmp(&self, other: &Self) -> std::cmp::Ordering {
                other.f.cmp(&self.f)
            }
        }
        impl PartialOrd for Node {
            fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
                Some(self.cmp(other))
            }
        }

        let mut open = BinaryHeap::new();
        let mut g_score = vec![i32::MAX; GRID_W * GRID_H];
        let mut came_from = vec![usize::MAX; GRID_W * GRID_H];

        let s_idx = start.1 * GRID_W + start.0;
        let g_idx = goal.1 * GRID_W + goal.0;
        g_score[s_idx] = 0;
        open.push(Node {
            f: heur(start.0, start.1, goal.0, goal.1),
            g: 0,
            x: start.0,
            y: start.1,
        });

        let dirs: [(isize, isize, i32); 8] = [
            (1, 0, 10),
            (-1, 0, 10),
            (0, 1, 10),
            (0, -1, 10),
            (1, 1, 14),
            (1, -1, 14),
            (-1, 1, 14),
            (-1, -1, 14),
        ];

        let mut expansions = 0;
        while let Some(cur) = open.pop() {
            let c_idx = cur.y * GRID_W + cur.x;
            if c_idx == g_idx {
                let mut rev = Vec::new();
                let mut p = c_idx;
                while p != s_idx && p != usize::MAX {
                    let px = p % GRID_W;
                    let py = p / GRID_W;
                    rev.push(Self::cell_to_world(px, py));
                    p = came_from[p];
                }
                rev.reverse();
                // Subsample waypoints every ~160mm for smooth driving
                let mut smooth = Vec::new();
                for (i, pt) in rev.iter().enumerate() {
                    if i % 4 == 0 || i + 1 == rev.len() {
                        smooth.push(*pt);
                    }
                }
                return smooth;
            }
            if cur.g > g_score[c_idx] {
                continue;
            }
            expansions += 1;
            if expansions > 18_000 {
                break;
            }
            for &(dx, dy, step_cost) in &dirs {
                let nx = cur.x as isize + dx;
                let ny = cur.y as isize + dy;
                if nx < 1 || ny < 1 || nx >= (GRID_W as isize - 1) || ny >= (GRID_H as isize - 1) {
                    continue;
                }
                let nxu = nx as usize;
                let nyu = ny as usize;
                let n_idx = nyu * GRID_W + nxu;
                // Avoid occupied cells (> 20) except goal itself
                if n_idx != g_idx && self.grid[n_idx] > 20 {
                    continue;
                }
                // Slight penalty for unknown space so Vector prefers known safe corridors
                let extra = if self.grid[n_idx] >= 0 { 4 } else { 0 };
                let ng = cur.g + step_cost + extra;
                if ng < g_score[n_idx] {
                    g_score[n_idx] = ng;
                    came_from[n_idx] = c_idx;
                    open.push(Node {
                        f: ng + heur(nxu, nyu, goal.0, goal.1),
                        g: ng,
                        x: nxu,
                        y: nyu,
                    });
                }
            }
        }

        // Direct fallback if enclosed
        vec![(goal_x_mm, goal_y_mm)]
    }

    pub fn summary(&self) -> MapSummary {
        let mut min_x = GRID_W;
        let mut max_x = 0usize;
        let mut min_y = GRID_H;
        let mut max_y = 0usize;
        let mut known_free = 0usize;

        for y in 0..GRID_H {
            for x in 0..GRID_W {
                let v = self.grid[y * GRID_W + x];
                if v != 0 {
                    if v < -5 {
                        known_free += 1;
                    }
                    min_x = min_x.min(x);
                    max_x = max_x.max(x);
                    min_y = min_y.min(y);
                    max_y = max_y.max(y);
                }
            }
        }

        let cell_m = CELL_MM / 1000.0;
        let (bw, bh) = if max_x >= min_x && max_y >= min_y {
            (
                (max_x - min_x + 1) as f32 * cell_m,
                (max_y - min_y + 1) as f32 * cell_m,
            )
        } else {
            (0.0, 0.0)
        };

        let mut landmarks: Vec<AprilTagLandmark> = self.landmarks.values().cloned().collect();
        landmarks.sort_by_key(|l| l.id);

        MapSummary {
            width_cells: GRID_W,
            height_cells: GRID_H,
            cell_mm: CELL_MM,
            pose: self.pose,
            charger_pose: self.charger_pose,
            explored_area_m2: known_free as f32 * cell_m * cell_m,
            bounding_width_m: bw,
            bounding_height_m: bh,
            landmarks,
            rooms: self.rooms.clone(),
            cells: self.grid.clone(),
        }
    }
}

fn heur(x0: usize, y0: usize, x1: usize, y1: usize) -> i32 {
    let dx = (x0 as isize - x1 as isize).abs() as i32;
    let dy = (y0 as isize - y1 as isize).abs() as i32;
    10 * (dx + dy)
}

pub fn normalize_angle(mut a: f32) -> f32 {
    while a > std::f32::consts::PI {
        a -= std::f32::consts::TAU;
    }
    while a < -std::f32::consts::PI {
        a += std::f32::consts::TAU;
    }
    a
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn astar_plans_cleanly_around_wall() {
        let mut map = SpatialMap::default();
        // Build a vertical wall across x = +200mm (cx = 105) from y = -400mm..+400mm
        for cy in 90..=110 {
            map.grid[cy * GRID_W + 105] = 90;
        }
        let path = map.plan_path_mm(400.0, 0.0);
        assert!(!path.is_empty());
        // Path must never pass through the blocked wall cells
        for &(px, py) in &path {
            if let Some((cx, cy)) = SpatialMap::world_to_cell(px, py) {
                assert!(map.grid[cy * GRID_W + cx] <= 20, "path hit wall at ({}, {})", cx, cy);
            }
        }
        let last = path.last().unwrap();
        assert!((last.0 - 400.0).abs() < 60.0 && last.1.abs() < 60.0);
    }

    #[test]
    fn apriltag_relocalization_corrects_odometry_drift() {
        let mut map = SpatialMap::default();
        map.observe_apriltag(1, 500.0, 0.0, 1000);
        // Simulate 100mm odometry drift
        map.pose.x_mm = 100.0;
        map.observe_apriltag(1, 500.0, 0.0, 2000);
        assert!(map.pose.x_mm < 80.0, "expected relocalization pull toward 0, got {}", map.pose.x_mm);
    }
}
