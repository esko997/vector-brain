use crate::vision::{VisualFingerprint, CAM_HFOV_RAD};
use serde::{Deserialize, Serialize};
use std::collections::{BinaryHeap, HashMap, VecDeque};
use std::path::Path;
use vector_proto::TelemetryFrame;

/// 2D Occupancy Grid: 200x200 cells at 40mm/cell = 8.0m x 8.0m mapped area centered at (0,0) = charger.
pub const GRID_W: usize = 200;
pub const GRID_H: usize = 200;
pub const CELL_MM: f32 = 40.0;

/// Vector physical constants from Anki HAL: (0.96 * 29.0 * 0.25 * PI) / 172.3 = 0.1269 mm/tick
const WHEEL_MM_PER_TICK: f32 = 0.1269;
const WHEELBASE_MM: f32 = 48.0;
const MAX_VISUAL_KEYFRAMES: usize = 240;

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
pub struct RememberedObject {
    pub name: String,
    pub room: Option<String>,
    pub x_mm: f32,
    pub y_mm: f32,
    pub observations: u32,
    pub last_seen_ms: u64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HazardZone {
    pub kind: String,
    pub x_mm: f32,
    pub y_mm: f32,
    pub radius_mm: f32,
    pub hits: u32,
    pub last_seen_ms: u64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct KeepOutLine {
    pub id: u32,
    pub label: String,
    pub x1_mm: f32,
    pub y1_mm: f32,
    pub x2_mm: f32,
    pub y2_mm: f32,
    #[serde(default = "default_keepout_margin")]
    pub margin_mm: f32,
    #[serde(default)]
    pub auto_learned: bool,
}

fn default_keepout_margin() -> f32 {
    150.0
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VisualKeyframe {
    pub id: u32,
    pub x_mm: f32,
    pub y_mm: f32,
    pub yaw_rad: f32,
    pub tof_mm: u16,
    pub fingerprint: VisualFingerprint,
    pub created_ms: u64,
    pub hits: u32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct KeyframeSummary {
    pub id: u32,
    pub x_mm: f32,
    pub y_mm: f32,
    pub yaw_rad: f32,
    pub hits: u32,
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
    pub objects: Vec<RememberedObject>,
    pub hazards: Vec<HazardZone>,
    pub keepout_lines: Vec<KeepOutLine>,
    pub keyframes: Vec<KeyframeSummary>,
    pub charger_templates: usize,
    pub active_frontier: Option<(f32, f32)>,
    pub cells: Vec<i8>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SpatialMap {
    pub pose: Pose2D,
    pub charger_pose: Pose2D,
    /// Log-odds occupancy per cell (-100 = definitely free, 0 = unknown, +100 = definitely wall/obstacle)
    pub grid: Vec<i8>,
    #[serde(default)]
    pub landmarks: HashMap<u16, AprilTagLandmark>,
    #[serde(default)]
    pub rooms: Vec<RoomAnnotation>,
    #[serde(default)]
    pub objects: Vec<RememberedObject>,
    #[serde(default)]
    pub hazards: Vec<HazardZone>,
    #[serde(default)]
    pub keepout_lines: Vec<KeepOutLine>,
    #[serde(default)]
    next_keepout_id: u32,
    #[serde(default)]
    pub visual_keyframes: Vec<VisualKeyframe>,
    #[serde(default)]
    pub charger_keyframes: Vec<VisualFingerprint>,
    #[serde(default)]
    next_kf_id: u32,
    #[serde(skip)]
    pub active_frontier: Option<(f32, f32)>,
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
            objects: Vec::new(),
            hazards: Vec::new(),
            keepout_lines: Vec::new(),
            next_keepout_id: 1,
            visual_keyframes: Vec::new(),
            charger_keyframes: Vec::new(),
            next_kf_id: 1,
            active_frontier: None,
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
                    if m.next_kf_id == 0 {
                        m.next_kf_id = m.visual_keyframes.iter().map(|k| k.id).max().unwrap_or(0) + 1;
                    }
                    if m.next_keepout_id == 0 {
                        m.next_keepout_id = m.keepout_lines.iter().map(|l| l.id).max().unwrap_or(0) + 1;
                    }
                    m.last_enc = None;
                    m.last_ts_ms = None;
                    m.active_frontier = None;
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

    /// Update pose from wheel encoders + gravity-projected IMU gyro yaw, and raycast ToF proximity.
    pub fn update_from_telemetry(&mut self, t: &TelemetryFrame) {
        let l_enc = t.encoders[0].pos;
        let r_enc = -t.encoders[1].pos; // MOTOR_RIGHT is inverted in Anki HAL

        if t.on_charger {
            self.pose.x_mm = self.pose.x_mm * 0.8 + self.charger_pose.x_mm * 0.2;
            self.pose.y_mm = self.pose.y_mm * 0.8 + self.charger_pose.y_mm * 0.2;
        }

        if let (Some(prev_enc), Some(prev_ts)) = (self.last_enc, self.last_ts_ms) {
            let dt = ((t.timestamp_ms.saturating_sub(prev_ts)) as f32 / 1000.0).clamp(0.0, 0.25);
            let dl = (l_enc - prev_enc[0]) as f32 * WHEEL_MM_PER_TICK;
            let dr = (r_enc - prev_enc[1]) as f32 * WHEEL_MM_PER_TICK;

            if dr.abs() < 120.0 && dl.abs() < 120.0 {
                let ds = 0.5 * (dr + dl);
                let dyaw_wheel = (dr - dl) / WHEELBASE_MM;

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

        self.last_enc = Some([l_enc, r_enc]);
        self.last_ts_ms = Some(t.timestamp_ms);

        // Mark robot footprint as free
        if let Some((rx, ry)) = Self::world_to_cell(self.pose.x_mm, self.pose.y_mm) {
            self.adjust_cell(rx, ry, -8);
        }

        // Raycast metric ToF laser sensor (high weight: laser ground truth)
        let range_mm = t.prox.raw_range_mm as f32;
        if t.prox.signal_rate_mcps > 1500 && range_mm >= 35.0 && range_mm <= 850.0 {
            let hit = range_mm < 650.0;
            self.raycast_angle(self.pose.yaw_rad, range_mm.min(650.0), hit, -5, 18);
        }
    }

    /// Gently project wide-FOV monocular floor-obstacle rays into the 2D occupancy grid.
    /// Uses lighter weights than ToF so laser ground truth always dominates while wide vision catches chair legs!
    pub fn project_vision_obstacles(&mut self, rays_mm: &[Option<f32>; 16]) {
        for (col, maybe_d) in rays_mm.iter().enumerate() {
            let Some(dist) = *maybe_d else { continue };
            if dist < 110.0 || dist > 1100.0 {
                continue;
            }
            let cx_norm = ((col as f32 + 0.5) / 16.0) * 2.0 - 1.0;
            let bearing = -(cx_norm * CAM_HFOV_RAD * 0.5);
            let world_angle = self.pose.yaw_rad + bearing;
            let mark_hit = dist < 850.0;
            self.raycast_angle(world_angle, dist.min(850.0), mark_hit, -1, 5);
        }
    }

    fn adjust_cell(&mut self, cx: usize, cy: usize, delta: i8) {
        let idx = cy * GRID_W + cx;
        self.grid[idx] = self.grid[idx].saturating_add(delta).clamp(-100, 100);
    }

    fn raycast_angle(&mut self, angle_rad: f32, dist_mm: f32, mark_hit: bool, free_delta: i8, hit_delta: i8) {
        let steps = (dist_mm / (CELL_MM * 0.5)).ceil() as usize;
        let cos = angle_rad.cos();
        let sin = angle_rad.sin();
        for s in 1..steps {
            let d = (s as f32) * (CELL_MM * 0.5);
            let wx = self.pose.x_mm + d * cos;
            let wy = self.pose.y_mm + d * sin;
            if let Some((cx, cy)) = Self::world_to_cell(wx, wy) {
                self.adjust_cell(cx, cy, free_delta);
            }
        }
        if mark_hit {
            let wx = self.pose.x_mm + dist_mm * cos;
            let wy = self.pose.y_mm + dist_mm * sin;
            if let Some((cx, cy)) = Self::world_to_cell(wx, wy) {
                self.adjust_cell(cx, cy, hit_delta);
            }
        }
    }

    /// Tag-free visual place recognition & keyframe memory!
    /// Returns `Some((keyframe_id, similarity))` when a strong visual loop-closure relocalized the pose.
    pub fn process_visual_keyframe(
        &mut self,
        fp: &VisualFingerprint,
        tof_mm: u16,
        now_ms: u64,
        allow_record: bool,
    ) -> Option<(u32, f32)> {
        // 1. Search existing visual keyframes for a strong, unambiguous match
        let mut best_idx: Option<usize> = None;
        let mut best_sim = 0.0f32;
        let mut second_sim = 0.0f32;
        let mut best_yaw_off = 0.0f32;

        for (i, kf) in self.visual_keyframes.iter().enumerate() {
            // Skip very recent keyframes (< 10s old) so we don't self-match while sitting still
            if now_ms.saturating_sub(kf.created_ms) < 10_000 {
                continue;
            }
            let (sim, yaw_off) = fp.similarity_with_yaw(&kf.fingerprint);
            // Small consistency boost if ToF distance also agrees within 220mm
            let tof_bonus = if tof_mm > 40 && kf.tof_mm > 40 && tof_mm.abs_diff(kf.tof_mm) < 220 {
                0.02
            } else {
                0.0
            };
            let score = (sim + tof_bonus).min(1.0);
            if score > best_sim {
                second_sim = best_sim;
                best_sim = score;
                best_idx = Some(i);
                best_yaw_off = yaw_off;
            } else if score > second_sim {
                second_sim = score;
            }
        }

        let mut relocalized = None;
        if let Some(idx) = best_idx {
            let kf = &mut self.visual_keyframes[idx];
            let dist_from_est = ((self.pose.x_mm - kf.x_mm).powi(2) + (self.pose.y_mm - kf.y_mm).powi(2)).sqrt();
            // Require high similarity + distinct margin (or within reasonable 1.5m drift radius)
            if best_sim >= 0.87 && (best_sim - second_sim >= 0.03 || dist_from_est < 1200.0) {
                if dist_from_est > 45.0 && dist_from_est < 2200.0 {
                    // Gently pull estimated pose toward remembered visual landmark!
                    self.pose.x_mm = self.pose.x_mm * 0.70 + kf.x_mm * 0.30;
                    self.pose.y_mm = self.pose.y_mm * 0.70 + kf.y_mm * 0.30;
                    let target_yaw = normalize_angle(kf.yaw_rad + best_yaw_off);
                    let dyaw = normalize_angle(target_yaw - self.pose.yaw_rad);
                    self.pose.yaw_rad = normalize_angle(self.pose.yaw_rad + dyaw * 0.25);
                }
                kf.hits += 1;
                relocalized = Some((kf.id, best_sim));
            }
        }

        // 2. Record a new keyframe if Vector moved > 360 mm or rotated > 50° from nearest stored keyframe
        if allow_record && self.visual_keyframes.len() < MAX_VISUAL_KEYFRAMES {
            let far_enough = self.visual_keyframes.iter().all(|kf| {
                let d = ((self.pose.x_mm - kf.x_mm).powi(2) + (self.pose.y_mm - kf.y_mm).powi(2)).sqrt();
                let dy = normalize_angle(self.pose.yaw_rad - kf.yaw_rad).abs();
                d > 360.0 || (d > 140.0 && dy > 0.88)
            });
            if far_enough {
                let id = self.next_kf_id;
                self.next_kf_id += 1;
                self.visual_keyframes.push(VisualKeyframe {
                    id,
                    x_mm: self.pose.x_mm,
                    y_mm: self.pose.y_mm,
                    yaw_rad: self.pose.yaw_rad,
                    tof_mm,
                    fingerprint: fp.clone(),
                    created_ms: now_ms,
                    hits: 1,
                });
            }
        }

        relocalized
    }

    pub fn save_charger_template(&mut self, fp: VisualFingerprint) {
        if self.charger_keyframes.len() >= 4 {
            self.charger_keyframes.remove(0);
        }
        self.charger_keyframes.push(fp);
    }

    /// Record a persistent hazard keep-out zone (cliff, stall, chair-leg trap) so A* routes around it!
    pub fn record_hazard(&mut self, kind: &str, forward_offset_mm: f32, radius_mm: f32, now_ms: u64) {
        let hx = self.pose.x_mm + forward_offset_mm * self.pose.yaw_rad.cos();
        let hy = self.pose.y_mm + forward_offset_mm * self.pose.yaw_rad.sin();

        // Stamp soft obstacle core into grid too
        if let Some((cx, cy)) = Self::world_to_cell(hx, hy) {
            self.adjust_cell(cx, cy, 45);
        }

        for h in &mut self.hazards {
            let d = ((h.x_mm - hx).powi(2) + (h.y_mm - hy).powi(2)).sqrt();
            if d < 180.0 && h.kind == kind {
                h.x_mm = h.x_mm * 0.7 + hx * 0.3;
                h.y_mm = h.y_mm * 0.7 + hy * 0.3;
                h.hits += 1;
                h.last_seen_ms = now_ms;
                return;
            }
        }
        if self.hazards.len() >= 60 {
            self.hazards.remove(0);
        }
        self.hazards.push(HazardZone {
            kind: kind.to_string(),
            x_mm: hx,
            y_mm: hy,
            radius_mm,
            hits: 1,
            last_seen_ms: now_ms,
        });
    }

    pub fn add_keepout_line(
        &mut self,
        label: String,
        x1_mm: f32,
        y1_mm: f32,
        x2_mm: f32,
        y2_mm: f32,
        margin_mm: f32,
        auto_learned: bool,
    ) -> KeepOutLine {
        let id = self.next_keepout_id.max(1);
        self.next_keepout_id = id + 1;
        let line = KeepOutLine {
            id,
            label,
            x1_mm,
            y1_mm,
            x2_mm,
            y2_mm,
            margin_mm: margin_mm.clamp(80.0, 450.0),
            auto_learned,
        };
        if self.keepout_lines.len() >= 48 {
            if let Some(pos) = self.keepout_lines.iter().position(|l| l.auto_learned) {
                self.keepout_lines.remove(pos);
            } else {
                self.keepout_lines.remove(0);
            }
        }
        self.keepout_lines.push(line.clone());
        line
    }

    /// Automatically stamp a perpendicular virtual cliff boundary line in front of Vector
    /// when a confirmed multi-sensor stair/ledge edge is encountered.
    pub fn stamp_cliff_barrier_ahead(&mut self, forward_offset_mm: f32, half_width_mm: f32) -> KeepOutLine {
        let cx = self.pose.x_mm + forward_offset_mm * self.pose.yaw_rad.cos();
        let cy = self.pose.y_mm + forward_offset_mm * self.pose.yaw_rad.sin();
        // Skip duplicating if an existing keep-out line is already right here
        if let Some(existing) = self
            .keepout_lines
            .iter()
            .find(|l| dist_point_to_segment(cx, cy, l.x1_mm, l.y1_mm, l.x2_mm, l.y2_mm) < 140.0)
            .cloned()
        {
            return existing;
        }
        let perp_x = -self.pose.yaw_rad.sin();
        let perp_y = self.pose.yaw_rad.cos();
        self.add_keepout_line(
            "Cliff Edge".to_string(),
            cx - perp_x * half_width_mm,
            cy - perp_y * half_width_mm,
            cx + perp_x * half_width_mm,
            cy + perp_y * half_width_mm,
            150.0,
            true,
        )
    }

    pub fn is_near_keepout_line(&self, x_mm: f32, y_mm: f32) -> bool {
        self.keepout_lines
            .iter()
            .any(|l| dist_point_to_segment(x_mm, y_mm, l.x1_mm, l.y1_mm, l.x2_mm, l.y2_mm) <= l.margin_mm)
    }

    pub fn is_in_hazard(&self, x_mm: f32, y_mm: f32) -> bool {
        self.is_near_keepout_line(x_mm, y_mm)
            || self.hazards.iter().any(|h| {
                let dx = x_mm - h.x_mm;
                let dy = y_mm - h.y_mm;
                (dx * dx + dy * dy) < (h.radius_mm * h.radius_mm)
            })
    }

    /// Optional AprilTag relocalization (if user places any temporary tags).
    pub fn observe_apriltag(&mut self, tag_id: u16, dist_mm: f32, bearing_rad: f32, now_ms: u64) {
        let world_angle = self.pose.yaw_rad + bearing_rad;
        let est_x = self.pose.x_mm + dist_mm * world_angle.cos();
        let est_y = self.pose.y_mm + dist_mm * world_angle.sin();

        if let Some(lm) = self.landmarks.get_mut(&tag_id) {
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

    /// Record a remembered household object observed by VLM curiosity (projected ~350mm in front of Vector).
    pub fn record_object(&mut self, name: String, room: Option<String>, now_ms: u64) {
        let clean = name.trim().to_lowercase();
        if clean.len() < 2 {
            return;
        }
        let ox = self.pose.x_mm + 350.0 * self.pose.yaw_rad.cos();
        let oy = self.pose.y_mm + 350.0 * self.pose.yaw_rad.sin();

        for obj in &mut self.objects {
            let d = ((obj.x_mm - ox).powi(2) + (obj.y_mm - oy).powi(2)).sqrt();
            if obj.name == clean && d < 750.0 {
                obj.x_mm = obj.x_mm * 0.65 + ox * 0.35;
                obj.y_mm = obj.y_mm * 0.65 + oy * 0.35;
                obj.observations += 1;
                obj.last_seen_ms = now_ms;
                if room.is_some() {
                    obj.room = room;
                }
                return;
            }
        }
        if self.objects.len() >= 80 {
            self.objects.remove(0);
        }
        self.objects.push(RememberedObject {
            name: clean,
            room,
            x_mm: ox,
            y_mm: oy,
            observations: 1,
            last_seen_ms: now_ms,
        });
    }

    /// Find the highest-value unexplored frontier cluster (free cell bordering unknown space, outside hazards).
    pub fn find_best_frontier(&self) -> Option<(f32, f32)> {
        let mut is_frontier = vec![false; GRID_W * GRID_H];
        let mut count = 0usize;

        for y in 2..(GRID_H - 2) {
            for x in 2..(GRID_W - 2) {
                let idx = y * GRID_W + x;
                if self.grid[idx] >= -6 {
                    continue; // must be known-free
                }
                // Must have at least one unknown neighbor and no immediate wall neighbor
                let neighbors = [
                    self.grid[idx - 1],
                    self.grid[idx + 1],
                    self.grid[idx - GRID_W],
                    self.grid[idx + GRID_W],
                ];
                let touches_unknown = neighbors.iter().any(|&v| v == 0);
                let touches_wall = neighbors.iter().any(|&v| v > 20);
                if touches_unknown && !touches_wall {
                    let (wx, wy) = Self::cell_to_world(x, y);
                    if !self.is_in_hazard(wx, wy) {
                        is_frontier[idx] = true;
                        count += 1;
                    }
                }
            }
        }

        if count < 2 {
            return None;
        }

        // Cluster adjacent frontier cells via BFS and pick the best utility = size / (dist + 300)
        let mut visited = vec![false; GRID_W * GRID_H];
        let mut queue = VecDeque::new();
        let mut best_score = 0.0f32;
        let mut best_target = None;

        for sy in 2..(GRID_H - 2) {
            for sx in 2..(GRID_W - 2) {
                let sidx = sy * GRID_W + sx;
                if !is_frontier[sidx] || visited[sidx] {
                    continue;
                }
                visited[sidx] = true;
                queue.clear();
                queue.push_back((sx, sy));
                let mut cluster: Vec<(usize, usize)> = Vec::with_capacity(16);

                while let Some((x, y)) = queue.pop_front() {
                    cluster.push((x, y));
                    if cluster.len() >= 14 {
                        break;
                    }
                    for (dx, dy) in [(-1isize, 0), (1, 0), (0, -1), (0, 1)] {
                        let nx = (x as isize + dx) as usize;
                        let ny = (y as isize + dy) as usize;
                        let nidx = ny * GRID_W + nx;
                        if is_frontier[nidx] && !visited[nidx] {
                            visited[nidx] = true;
                            queue.push_back((nx, ny));
                        }
                    }
                }

                let n = cluster.len();
                if n < 2 {
                    continue;
                }
                let mean_x = cluster.iter().map(|p| p.0 as f32).sum::<f32>() / n as f32;
                let mean_y = cluster.iter().map(|p| p.1 as f32).sum::<f32>() / n as f32;
                // Pick the actual frontier cell closest to this arc's centroid (never collapses inside a ring!)
                let &(cx, cy) = cluster
                    .iter()
                    .min_by(|a, b| {
                        let da = (a.0 as f32 - mean_x).powi(2) + (a.1 as f32 - mean_y).powi(2);
                        let db = (b.0 as f32 - mean_x).powi(2) + (b.1 as f32 - mean_y).powi(2);
                        da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .unwrap();
                let (wx, wy) = Self::cell_to_world(cx, cy);
                let dist = ((wx - self.pose.x_mm).powi(2) + (wy - self.pose.y_mm).powi(2)).sqrt();
                if dist < 160.0 {
                    continue;
                }
                let score = (n as f32).sqrt() / (dist + 350.0);
                if score > best_score {
                    best_score = score;
                    best_target = Some((wx, wy));
                }
            }
        }

        best_target
    }

    /// Resolve a room name, remembered object name, or AprilTag label to world `(x_mm, y_mm)`.
    pub fn lookup_place(&self, query: &str) -> Option<(String, f32, f32)> {
        let q = query.trim().to_lowercase();
        if q.contains("charger") || q.contains("dock") || q.contains("home") {
            return Some(("charger".to_string(), self.charger_pose.x_mm, self.charger_pose.y_mm));
        }
        if let Some(r) = self.rooms.iter().find(|r| r.name.to_lowercase().contains(&q) || q.contains(&r.name.to_lowercase())) {
            return Some((r.name.clone(), r.x_mm, r.y_mm));
        }
        if let Some(o) = self.objects.iter().find(|o| o.name.contains(&q) || q.contains(&o.name)) {
            return Some((o.name.clone(), o.x_mm, o.y_mm));
        }
        if let Some(l) = self.landmarks.values().find(|l| l.room.to_lowercase().contains(&q)) {
            return Some((l.room.clone(), l.x_mm, l.y_mm));
        }
        None
    }

    /// Compact spatial memory briefing injected into Familiar/LLM prompts for spatial questions!
    pub fn world_context_prompt(&self) -> String {
        let s = self.summary();
        let mut out = format!(
            "Vector's live spatial memory: pose=({:.2}m, {:.2}m, {:.0}deg), mapped area={:.1}m^2 ({:.1}m x {:.1}m), {} visual keyframes, {} hazards, {} no-go barriers.",
            s.pose.x_mm / 1000.0,
            s.pose.y_mm / 1000.0,
            s.pose.yaw_rad.to_degrees(),
            s.explored_area_m2,
            s.bounding_width_m,
            s.bounding_height_m,
            s.keyframes.len(),
            s.hazards.len(),
            s.keepout_lines.len(),
        );
        if !s.rooms.is_empty() {
            let rooms: Vec<String> = s
                .rooms
                .iter()
                .map(|r| format!("{} at ({:.1}m,{:.1}m): {}", r.name, r.x_mm / 1000.0, r.y_mm / 1000.0, r.caption))
                .collect();
            out.push_str(&format!(" Known rooms: [{}].", rooms.join("; ")));
        }
        if !s.objects.is_empty() {
            let objs: Vec<String> = s
                .objects
                .iter()
                .rev()
                .take(12)
                .map(|o| {
                    if let Some(ref rm) = o.room {
                        format!("{} ({} {:.1}m,{:.1}m)", o.name, rm, o.x_mm / 1000.0, o.y_mm / 1000.0)
                    } else {
                        format!("{} ({:.1}m,{:.1}m)", o.name, o.x_mm / 1000.0, o.y_mm / 1000.0)
                    }
                })
                .collect();
            out.push_str(&format!(" Remembered objects: [{}].", objs.join(", ")));
        }
        out
    }

    /// A* shortest collision- and hazard-free path from current pose to `(goal_x_mm, goal_y_mm)`.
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

        // Precompute hazard cell penalty mask & virtual no-go wall blocks for O(1) lookup inside A*
        let mut hazard_cost = vec![0i32; GRID_W * GRID_H];
        let mut keepout_blocked = vec![false; GRID_W * GRID_H];
        for h in &self.hazards {
            if let Some((hcx, hcy)) = Self::world_to_cell(h.x_mm, h.y_mm) {
                let r_cells = (h.radius_mm / CELL_MM).ceil() as isize;
                for dy in -r_cells..=r_cells {
                    for dx in -r_cells..=r_cells {
                        if dx * dx + dy * dy <= r_cells * r_cells {
                            let nx = hcx as isize + dx;
                            let ny = hcy as isize + dy;
                            if nx >= 0 && ny >= 0 && (nx as usize) < GRID_W && (ny as usize) < GRID_H {
                                hazard_cost[ny as usize * GRID_W + nx as usize] += 140;
                            }
                        }
                    }
                }
            }
        }
        for line in &self.keepout_lines {
            let min_x = line.x1_mm.min(line.x2_mm) - line.margin_mm;
            let max_x = line.x1_mm.max(line.x2_mm) + line.margin_mm;
            let min_y = line.y1_mm.min(line.y2_mm) - line.margin_mm;
            let max_y = line.y1_mm.max(line.y2_mm) + line.margin_mm;
            let cx0 = ((min_x / CELL_MM).floor() as isize + (GRID_W as isize / 2)).clamp(0, GRID_W as isize - 1) as usize;
            let cx1 = ((max_x / CELL_MM).ceil() as isize + (GRID_W as isize / 2)).clamp(0, GRID_W as isize - 1) as usize;
            let cy0 = ((min_y / CELL_MM).floor() as isize + (GRID_H as isize / 2)).clamp(0, GRID_H as isize - 1) as usize;
            let cy1 = ((max_y / CELL_MM).ceil() as isize + (GRID_H as isize / 2)).clamp(0, GRID_H as isize - 1) as usize;
            for cy in cy0..=cy1 {
                for cx in cx0..=cx1 {
                    let (wx, wy) = Self::cell_to_world(cx, cy);
                    let d = dist_point_to_segment(wx, wy, line.x1_mm, line.y1_mm, line.x2_mm, line.y2_mm);
                    if d <= line.margin_mm {
                        keepout_blocked[cy * GRID_W + cx] = true;
                    } else if d <= line.margin_mm + 90.0 {
                        hazard_cost[cy * GRID_W + cx] += 180;
                    }
                }
            }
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
                if n_idx != g_idx && (self.grid[n_idx] > 20 || keepout_blocked[n_idx]) {
                    continue;
                }
                let extra = (if self.grid[n_idx] >= 0 { 4 } else { 0 }) + hazard_cost[n_idx];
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

        let keyframes: Vec<KeyframeSummary> = self
            .visual_keyframes
            .iter()
            .map(|k| KeyframeSummary {
                id: k.id,
                x_mm: k.x_mm,
                y_mm: k.y_mm,
                yaw_rad: k.yaw_rad,
                hits: k.hits,
            })
            .collect();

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
            objects: self.objects.clone(),
            hazards: self.hazards.clone(),
            keepout_lines: self.keepout_lines.clone(),
            keyframes,
            charger_templates: self.charger_keyframes.len(),
            active_frontier: self.active_frontier,
            cells: self.grid.clone(),
        }
    }
}

fn heur(x0: usize, y0: usize, x1: usize, y1: usize) -> i32 {
    let dx = (x0 as isize - x1 as isize).abs() as i32;
    let dy = (y0 as isize - y1 as isize).abs() as i32;
    10 * (dx + dy)
}

pub fn dist_point_to_segment(px: f32, py: f32, x1: f32, y1: f32, x2: f32, y2: f32) -> f32 {
    let vx = x2 - x1;
    let vy = y2 - y1;
    let len2 = vx * vx + vy * vy;
    if len2 < 1e-4 {
        return (px - x1).hypot(py - y1);
    }
    let t = (((px - x1) * vx + (py - y1) * vy) / len2).clamp(0.0, 1.0);
    let proj_x = x1 + t * vx;
    let proj_y = y1 + t * vy;
    (px - proj_x).hypot(py - proj_y)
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
    fn astar_plans_cleanly_around_wall_and_hazards() {
        let mut map = SpatialMap::default();
        for cy in 90..=110 {
            map.grid[cy * GRID_W + 105] = 90;
        }
        // Also place a hazard zone right above the wall
        map.hazards.push(HazardZone {
            kind: "cliff".to_string(),
            x_mm: 200.0,
            y_mm: 480.0,
            radius_mm: 120.0,
            hits: 1,
            last_seen_ms: 1000,
        });
        let path = map.plan_path_mm(400.0, 0.0);
        assert!(!path.is_empty());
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
        map.pose.x_mm = 100.0;
        map.observe_apriltag(1, 500.0, 0.0, 2000);
        assert!(map.pose.x_mm < 80.0);
    }

    #[test]
    fn frontier_finder_selects_unexplored_boundary_outside_hazards() {
        let mut map = SpatialMap::default();
        // Paint a 10x10 free patch around origin (0..+400mm)
        for cy in 98..=108 {
            for cx in 98..=108 {
                map.grid[cy * GRID_W + cx] = -40;
            }
        }
        let frontier = map.find_best_frontier();
        assert!(frontier.is_some(), "expected frontier on boundary of free patch");
        let (fx, fy) = frontier.unwrap();
        assert!(fx.hypot(fy) >= 180.0);
    }

    #[test]
    fn tag_free_visual_keyframe_relocalizes_pose() {
        let mut map = SpatialMap::default();
        let fp = VisualFingerprint {
            patch: (0..192).map(|i| ((i % 7) as i8 - 3) * 30).collect(),
            color_hist: [10, 40, 80, 30, 15, 50, 70, 20, 20, 35, 65, 25],
        };
        // Record keyframe at (0, 0) at t=1000
        assert!(map.process_visual_keyframe(&fp, 450, 1000, true).is_none());
        assert_eq!(map.visual_keyframes.len(), 1);

        // Simulate 200mm drift 15 seconds later -> identical scene should pull pose back toward 0!
        map.pose.x_mm = 200.0;
        let m = map.process_visual_keyframe(&fp, 440, 16_000, false);
        assert!(m.is_some(), "expected tag-free visual relocalization match");
        assert!(map.pose.x_mm < 160.0, "expected pose correction toward 0, got {}", map.pose.x_mm);
    }

    #[test]
    fn astar_routes_around_virtual_cliff_keepout_barrier() {
        let mut map = SpatialMap::default();
        // Place a virtual stair/cliff barrier across x = 200mm from y = -280..+280mm
        map.add_keepout_line("Stairs".to_string(), 200.0, -280.0, 200.0, 280.0, 120.0, false);
        let path = map.plan_path_mm(520.0, 0.0);
        assert!(!path.is_empty());
        for &(px, py) in &path {
            let d = dist_point_to_segment(px, py, 200.0, -280.0, 200.0, 280.0);
            assert!(d > 110.0, "path violated virtual cliff keep-out barrier at ({}, {}): d={}", px, py, d);
        }
    }
}
