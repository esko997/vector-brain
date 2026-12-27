use crate::vision::{VisualFingerprint, CAM_HFOV_RAD};
use serde::{Deserialize, Serialize};
use std::collections::{BinaryHeap, HashMap, VecDeque};
use std::path::{Path, PathBuf};
use vector_proto::{SafetyTrip, TelemetryFrame};

/// 2D Occupancy Grid: 400x400 cells at 55mm/cell = 22.0m x 22.0m mapped area (+/-11.0m from charger)
/// — covers multi-room whole-floor navigation (Living Room + Hallway + Bedrooms) at crisp 5.5cm alcove resolution!
pub const GRID_W: usize = 400;
pub const GRID_H: usize = 400;
pub const CELL_MM: f32 = 55.0;

/// Vector physical constants from Anki HAL: (0.96 * 29.0 * 0.25 * PI) / 172.3 = 0.1269 mm/tick
pub(crate) const WHEEL_MM_PER_TICK: f32 = 0.1269;
/// Long gaps truncate gyro integration. Large wheel jumps are discarded.
/// Neither can preserve map or survey coordinates across the gap.
pub(crate) const MAX_ODOM_MS: u64 = 250;
pub(crate) const MAX_ODOM_STEP_MM: f32 = 120.;
const WHEELBASE_MM: f32 = 48.0;
const MAX_VISUAL_KEYFRAMES: usize = 240;

/// On-disk `spatial_map.json` format version (files written before versioning load as 0).
const MAP_FORMAT_VERSION: u32 = 2;
/// Serializes in-process saves so two tasks never interleave on the same temp file.
static SAVE_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// Cells with log-odds above this are treated as obstacles by the planner.
const OCC_THRESH: i8 = 20;
/// Footprint inflation: ~50 mm robot half-width => 1 cell of clearance around occupied cells.
const INFLATE_CELLS: isize = 1;
/// Inflated (not occupied) cells stay traversable at a cost within this many cells of start/goal,
/// so the robot can always leave a tight spot and reach goals that sit next to a wall (e.g. the dock).
const SOFT_ZONE_CELLS: usize = 2;
const SOFT_ZONE_COST: i32 = 30;
/// Longest straight segment (in path cells) produced by waypoint thinning.
const THIN_MAX_CELLS: usize = 4;

/// Keyframe relocalization: a 16x12 descriptor observes heading, not position.
const KF_MIN_SIM: f32 = 0.87;
const KF_MIN_MARGIN: f32 = 0.03;
const KF_YAW_GAIN: f32 = 0.25;
/// Largest yaw error a +-4 column shift match can legitimately explain.
const KF_MAX_YAW_CORR_RAD: f32 = 0.6;
const KF_POS_MIN_STREAK: u32 = 3;
const KF_POS_MAX_STEP_MM: f32 = 60.0;
const KF_POS_MAX_DIST_MM: f32 = 600.0;
const KF_POS_MIN_INTERVAL_MS: u64 = 2_000;
/// Keyframes closer than this (and with a similar implied heading) describe the same place.
const KF_SAME_PLACE_MM: f32 = 400.0;

/// Never stamp hazards on top of the dock / home pose.
const HAZARD_DOCK_KEEP_CLEAR_MM: f32 = 300.0;
const CLIFF_HAZARD_TTL_MS: u64 = 30 * 24 * 3600 * 1000;
const STALL_HAZARD_TTL_MS: u64 = 6 * 3600 * 1000;
/// A frontier within this distance of a blacklisted point is skipped.
const FRONTIER_BLACKLIST_RADIUS_MM: f32 = 250.0;

fn hazard_ttl_ms(kind: &str) -> u64 {
    if kind == "cliff" {
        CLIFF_HAZARD_TTL_MS
    } else {
        STALL_HAZARD_TTL_MS
    }
}

fn unix_ms() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis() as u64
}

/// Obstacle masks shared by A*, waypoint thinning and frontier reachability.
struct PlanGrid {
    occ: Vec<bool>,
    infl: Vec<bool>,
    hazard: Vec<i32>,
}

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
    pub epoch: u32,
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
    /// 0 for files written before versioning existed.
    #[serde(default)]
    pub format_version: u32,
    /// Saved routes and travel history belong to exactly one charger origin.
    #[serde(default = "legacy_epoch")]
    pub epoch: u32,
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
    /// Driven-floor topological breadcrumbs [(x_mm, y_mm)] for guaranteed return-home backtracking
    #[serde(default)]
    pub breadcrumbs: Vec<(f32, f32)>,
    #[serde(default)]
    next_kf_id: u32,
    #[serde(skip)]
    pub active_frontier: Option<(f32, f32)>,
    #[serde(skip)]
    last_enc: Option<[i32; 2]>,
    #[serde(skip)]
    last_ts_ms: Option<u64>,
    /// True while telemetry reports the robot is held in the air (no mapping, no pose corrections).
    #[serde(skip)]
    picked_up: bool,
    /// Sign of the last real wheel translation (+1 forward, -1 reverse, 0 unknown).
    #[serde(skip)]
    last_motion_sign: f32,
    /// (keyframe id, consecutive matching frames) for position-correction gating.
    #[serde(skip)]
    reloc_streak: (u32, u32),
    #[serde(skip)]
    last_pos_reloc_ms: u64,
}

fn legacy_epoch()->u32 { 1 }
impl Default for SpatialMap {
    fn default() -> Self {
        Self {
            format_version: MAP_FORMAT_VERSION,
            epoch: ((unix_ms() % 2_000_000_000) as u32) + 2,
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
            breadcrumbs: Vec::new(),
            next_kf_id: 1,
            active_frontier: None,
            last_enc: None,
            last_ts_ms: None,
            picked_up: false,
            last_motion_sign: 0.0,
            reloc_streak: (0, 0),
            last_pos_reloc_ms: 0,
        }
    }
}

/// Shared by the live loop and the simulator. Use a monotonic clock
/// for repeat suppression and the map's own clock for expiration.
#[derive(Default)]
pub struct TripRecorder {
    last: Option<u64>,
}

impl TripRecorder {
    pub fn observe(
        &mut self,
        map: &mut SpatialMap,
        t: &TelemetryFrame,
        elapsed_ms: u64,
        map_ms: u64,
    ) -> Option<String> {
        if t.on_charger
            || !matches!(t.safety_trip, SafetyTrip::Cliff | SafetyTrip::Stall)
            || self.last.is_some_and(|at| elapsed_ms.saturating_sub(at) < 2000)
        {
            return None;
        }
        self.last = Some(elapsed_ms);
        if t.safety_trip == SafetyTrip::Cliff {
            let stamped = map.record_hazard("cliff", 65., 145., map_ms);
            if t.cliff_mask & 0b0011 == 0b0011 {
                return map.stamp_cliff_barrier_ahead(70., 130.).map(|line| {
                    format!("Confirmed multi-sensor cliff edge -> stamped virtual barrier #{}", line.id)
                });
            }
            return stamped.then(|| "Learned cliff hazard keep-out zone on map".into());
        }
        // Stamp behind a reversing robot, in front of a moving one.
        map.record_hazard("stall", 55. * map.travel_sign(), 130., map_ms)
            .then(|| "Learned stall hazard keep-out zone on map".into())
    }
}

/// Exploration policy phase automatically chosen by the frontier planner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExplorePhase {
    /// Breadth-first macro skeleton discovery: push boldly outward along wide open corridors
    /// and unexplored compass sectors to sketch overall room dimensions & doorways fast.
    Macro,
    /// Detail / resolution fill-in: polish remaining small interior pockets & corners once
    /// the coarse macro skeleton has no large open frontiers left.
    FillIn,
}

/// Selected frontier target with cluster size and exploration phase metadata.
#[derive(Debug, Clone, Copy)]
pub struct FrontierPick {
    pub x_mm: f32,
    pub y_mm: f32,
    pub cells: usize,
    pub phase: ExplorePhase,
}

/// Minimum frontier cluster width (cells @ 50 mm/cell = 30 cm opening) treated as a
/// breadth-first "macro" corridor/room opening rather than a local interior pocket.
const MACRO_FRONTIER_MIN_CELLS: usize = 6;
const FRONTIER_CLUSTER_MAX_CELLS: usize = 24;

impl SpatialMap {
    fn sibling_path(path: &Path, suffix: &str) -> PathBuf {
        let mut s = path.as_os_str().to_owned();
        s.push(suffix);
        PathBuf::from(s)
    }

    fn read_map_file(path: &Path) -> Result<Self, String> {
        let txt = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        let mut m = serde_json::from_str::<Self>(&txt).map_err(|e| e.to_string())?;
        if m.grid.len() != GRID_W * GRID_H {
            return Err(format!("grid has {} cells, expected {}", m.grid.len(), GRID_W * GRID_H));
        }
        if m.format_version > MAP_FORMAT_VERSION {
            eprintln!(
                "[map] {} has newer format version {} (this build writes {}); loading best-effort",
                path.display(),
                m.format_version,
                MAP_FORMAT_VERSION
            );
        }
        m.format_version = MAP_FORMAT_VERSION;
        if m.next_keepout_id == 0 {
            m.next_keepout_id = m.keepout_lines.iter().map(|l| l.id).max().unwrap_or(0) + 1;
        }
        if m.next_kf_id == 0 {
            m.next_kf_id = m.visual_keyframes.iter().map(|k| k.id).max().unwrap_or(0) + 1;
        }
        m.last_enc = None;
        m.last_ts_ms = None;
        m.active_frontier = None;
        // Purge any legacy auto-learned cliff barrier accidentally stamped over the charger dock
        let cp = m.charger_pose;
        m.keepout_lines.retain(|l| {
            !l.auto_learned
                || dist_point_to_segment(cp.x_mm, cp.y_mm, l.x1_mm, l.y1_mm, l.x2_mm, l.y2_mm)
                    >= HAZARD_DOCK_KEEP_CLEAR_MM
        });
        m.prune_expired_hazards(unix_ms());
        Ok(m)
    }

    /// Load the map; on a corrupt main file fall back to `<path>.bak` and move the corrupt file
    /// aside as `<path>.corrupt-<unix ts>` so the next save can never overwrite the evidence
    /// (or rotate garbage into the backup slot).
    pub fn load(path: &Path) -> Self {
        let bak = Self::sibling_path(path, ".bak");
        if path.exists() {
            match Self::read_map_file(path) {
                Ok(m) => return m,
                Err(e) => {
                    eprintln!("[map] failed to load {}: {}", path.display(), e);
                    let aside = Self::sibling_path(path, &format!(".corrupt-{}", unix_ms() / 1000));
                    match std::fs::rename(path, &aside) {
                        Ok(()) => eprintln!("[map] moved unreadable map aside to {}", aside.display()),
                        Err(e2) => eprintln!("[map] could not move {} aside: {}", path.display(), e2),
                    }
                }
            }
        }
        if bak.exists() {
            match Self::read_map_file(&bak) {
                Ok(m) => {
                    eprintln!("[map] restored map from backup {}", bak.display());
                    return m;
                }
                Err(e) => eprintln!("[map] failed to load backup {}: {}", bak.display(), e),
            }
        }
        Self::default()
    }

    /// Atomic save: write a temp file in the same directory, keep the previous good file as
    /// `<path>.bak`, then rename the temp file into place.
    pub fn save(&self, path: &Path) {
        if let Err(e) = self.save_atomic(path) {
            eprintln!("[map] failed to save {}: {}", path.display(), e);
        }
    }

    fn save_atomic(&self, path: &Path) -> std::io::Result<()> {
        use std::io::Write;
        let json = serde_json::to_string(self).map_err(std::io::Error::from)?;
        let _guard = SAVE_LOCK.lock().unwrap_or_else(|p| p.into_inner());
        let tmp = Self::sibling_path(path, ".tmp");
        {
            let mut f = std::fs::File::create(&tmp)?;
            f.write_all(json.as_bytes())?;
            f.sync_all()?;
        }
        if path.exists() {
            let bak = Self::sibling_path(path, ".bak");
            if let Err(e) = std::fs::rename(path, &bak) {
                eprintln!("[map] could not rotate {} to backup: {}", path.display(), e);
            }
        }
        std::fs::rename(&tmp, path)
    }

    pub fn world_to_cell(x_mm: f32, y_mm: f32) -> Option<(usize, usize)> {
        if !x_mm.is_finite() || !y_mm.is_finite() {
            return None;
        }
        // Client coordinates may saturate an integer cast. Reject them
        // before adding the centre offset can wrap or panic.
        let cx = ((x_mm / CELL_MM).round() as isize).checked_add(GRID_W as isize / 2)?;
        let cy = ((y_mm / CELL_MM).round() as isize).checked_add(GRID_H as isize / 2)?;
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
    pub(crate) fn reset_odometry_baseline(&mut self) {
        self.last_enc = None;
        self.last_ts_ms = None;
    }

    pub fn update_from_telemetry(&mut self, t: &TelemetryFrame) {
        self.integrate_telemetry(t, true);
    }

    /// Both range and camera can look down at the floor while the front
    /// treads cross the ramp. Do not project hits OR free rays from here.
    /// Motor safety still sees every unmodified proximity sample.
    pub(crate) fn on_dock_slope(&self, t: &TelemetryFrame) -> bool {
        if t.on_charger {
            return true;
        }
        let dock = self.charger_pose;
        let dx = self.pose.x_mm - dock.x_mm;
        let dy = self.pose.y_mm - dock.y_mm;
        let (s, c) = dock.yaw_rad.sin_cos();
        (-110.0..=150.0).contains(&(dx * c + dy * s))
            && (dy * c - dx * s).abs() < 100.
            && normalize_angle(self.pose.yaw_rad - dock.yaw_rad).abs() < 0.50
            && t.cliffs[2..].iter().any(|&v| (1..=300).contains(&v))
    }

    /// Individual body packets that may contribute to a survey. The
    /// caller also checks the pose anchor, packet age and map epoch.
    pub fn survey_packet(t: &TelemetryFrame) -> bool {
        t.safety_trip == SafetyTrip::None && t.cliff_mask == 0 && t.cliff_gray_mask == 0
    }

    /// Set anchored to false to track relative motion without making
    /// persistent edits from a pose that is no longer trusted.
    pub fn integrate_telemetry(&mut self, t: &TelemetryFrame, anchored: bool) {
        let l_enc = t.encoders[0].pos;
        let r_enc = t.encoders[1].pos.wrapping_neg(); // MOTOR_RIGHT is inverted in Anki HAL

        // Held in the air: wheels spin free and the ToF sees the room from an arbitrary pose.
        let picked_up = t.safety_trip == SafetyTrip::PickedUp;
        self.picked_up = picked_up;

        if t.on_charger && !picked_up {
            self.pose.x_mm = self.pose.x_mm * 0.8 + self.charger_pose.x_mm * 0.2;
            self.pose.y_mm = self.pose.y_mm * 0.8 + self.charger_pose.y_mm * 0.2;
            // The rear contacts only mate one way round, so the docked heading is the charger
            // pose yaw (0 = +X, forward off the charger).
            let dyaw = normalize_angle(self.charger_pose.yaw_rad - self.pose.yaw_rad);
            self.pose.yaw_rad = normalize_angle(self.pose.yaw_rad + 0.2 * dyaw);
        }

        if let (Some(prev_enc), Some(prev_ts)) = (self.last_enc, self.last_ts_ms) {
            let dt = t.timestamp_ms.saturating_sub(prev_ts).min(MAX_ODOM_MS) as f32 / 1000.0;
            let dl = l_enc.wrapping_sub(prev_enc[0]) as f32 * WHEEL_MM_PER_TICK;
            let dr = r_enc.wrapping_sub(prev_enc[1]) as f32 * WHEEL_MM_PER_TICK;

            if dr.abs() < MAX_ODOM_STEP_MM && dl.abs() < MAX_ODOM_STEP_MM {
                // While picked up ignore the encoders entirely (gyro heading only).
                let (ds, dyaw_wheel) = if picked_up {
                    (0.0, 0.0)
                } else {
                    (0.5 * (dr + dl), (dr - dl) / WHEELBASE_MM)
                };
                if ds.abs() > 0.3 {
                    self.last_motion_sign = ds.signum();
                }

                let ax = t.imu.accel_g[0];
                let ay = t.imu.accel_g[1];
                let az = t.imu.accel_g[2];
                let amag = (ax * ax + ay * ay + az * az).sqrt();
                let dyaw = if amag > 0.5 && amag < 1.5 {
                    let gx = t.imu.gyro_dps[0];
                    let gy = t.imu.gyro_dps[1];
                    let gz = t.imu.gyro_dps[2];
                    // Verified on Vector 2.0 BMI160: +X points downward (accel ≈ -1g along -X),
                    // so CCW (+yaw, left back / right fwd) produces negative gyro along -X ->
                    // POSITIVE dot product `(gyro · accel) / |accel|`!
                    // Use 100% pure BMI160 gyro when healthy: rubber tank treads skid laterally
                    // (~2.2x effective wheelbase), so even an 8% wheel-yaw blend systematically
                    // under-rotates 180° docking spins by ~16-20 deg!
                    let yaw_dps = (gx * ax + gy * ay + gz * az) / amag;
                    let dyaw_imu = yaw_dps.to_radians() * dt;
                    if ds.abs() > 0.2 || dyaw_wheel.abs() > 0.002 || yaw_dps.abs() > 2.0 {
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

        // Preserve relative odometry for docking without writing a trail,
        // clearing walls or creating obstacles from unlocated motion.
        if !anchored || !Self::survey_packet(t) {
            return;
        }

        // A 55 mm cell approximates the tread width. The eight adjacent
        // cells can include a leg beside a stationary robot. Never erase
        // those observations just because another body packet arrived.
        if let Some((rx, ry)) = Self::world_to_cell(self.pose.x_mm, self.pose.y_mm) {
            self.adjust_cell(rx, ry, -10);
        }

        // Record guaranteed-traversable topological breadcrumb every 150mm of driven floor travel
        if !t.on_charger {
            let need_crumb = match self.breadcrumbs.last() {
                None => true,
                Some(&(bx, by)) => (self.pose.x_mm - bx).hypot(self.pose.y_mm - by) >= 150.0,
            };
            if need_crumb {
                if self.breadcrumbs.is_empty() {
                    self.breadcrumbs.push((self.charger_pose.x_mm, self.charger_pose.y_mm));
                }
                if self.breadcrumbs.len() >= 320 {
                    // Keep index 0 (charger anchor) and drop oldest non-anchor breadcrumb
                    self.breadcrumbs.remove(1);
                }
                self.breadcrumbs.push((self.pose.x_mm, self.pose.y_mm));
            }
        }

        if self.on_dock_slope(t) {
            return;
        }
        // A filtered sample can mean lift glare, a weak return or a
        // missing reading. None of those measures the distance to an
        // obstacle. Only a valid range can clear cells beyond the treads.
        // The motion controller still receives the unmodified sample.
        if let Some(r_mm) = t.prox.filtered_range_mm() {
            let range_mm = r_mm as f32;
            if range_mm >= 35.0 && range_mm <= 850.0 {
                let hit = range_mm < 650.0;
                self.raycast_angle(self.pose.yaw_rad, range_mm.min(650.0), hit, -5, 18, 100);
            }
        }
    }

    /// Gently project wide-FOV monocular floor-obstacle rays into the 2D occupancy grid.
    /// Capped at +14 (below OCC_THRESH=20) so hardwood plank seams and dark-room grain NEVER create
    /// fake impassable hard walls — only the metric 940nm ToF laser can paint hard walls!
    pub fn project_vision_obstacles(&mut self, rays_mm: &[Option<f32>; 16]) {
        if self.picked_up {
            return;
        }
        for (col, maybe_d) in rays_mm.iter().enumerate() {
            let Some(dist) = *maybe_d else { continue };
            if dist < 110.0 || dist > 1100.0 {
                continue;
            }
            let cx_norm = ((col as f32 + 0.5) / 16.0) * 2.0 - 1.0;
            let bearing = -(cx_norm * CAM_HFOV_RAD * 0.5);
            let world_angle = self.pose.yaw_rad + bearing;
            let mark_hit = dist < 850.0;
            self.raycast_angle(world_angle, dist.min(850.0), mark_hit, -1, 4, 14);
        }
    }

    fn adjust_cell(&mut self, cx: usize, cy: usize, delta: i8) {
        let idx = cy * GRID_W + cx;
        self.grid[idx] = self.grid[idx].saturating_add(delta).clamp(-100, 100);
    }

    fn adjust_cell_capped(&mut self, cx: usize, cy: usize, delta: i8, max_pos: i8) {
        let idx = cy * GRID_W + cx;
        let cur = self.grid[idx];
        if delta > 0 && cur >= max_pos {
            return;
        }
        let next = cur.saturating_add(delta).clamp(-100, max_pos.max(cur));
        self.grid[idx] = next;
    }

    fn raycast_angle(
        &mut self,
        angle_rad: f32,
        dist_mm: f32,
        mark_hit: bool,
        free_delta: i8,
        hit_delta: i8,
        hit_cap: i8,
    ) {
        let steps = (dist_mm / (CELL_MM * 0.5)).ceil() as usize;
        let cos = angle_rad.cos();
        let sin = angle_rad.sin();
        // Samples every half cell often land twice in the same cell.
        // A ray contributes at most one free vote per cell and no free
        // vote at its own hit, even along a diagonal.
        let hit = if mark_hit {
            Self::world_to_cell(self.pose.x_mm + dist_mm * cos, self.pose.y_mm + dist_mm * sin)
        } else {
            None
        };
        let mut previous = None;
        for s in 1..steps {
            let d = (s as f32) * (CELL_MM * 0.5);
            let wx = self.pose.x_mm + d * cos;
            let wy = self.pose.y_mm + d * sin;
            if let Some(cell) = Self::world_to_cell(wx, wy) {
                if Some(cell) != previous && Some(cell) != hit {
                    self.adjust_cell(cell.0, cell.1, free_delta);
                }
                previous = Some(cell);
            }
        }
        if let Some((cx, cy)) = hit {
            self.adjust_cell_capped(cx, cy, hit_delta, hit_cap);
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
        // Never match, correct or record from mid-air.
        if self.picked_up {
            self.reloc_streak = (0, 0);
            return None;
        }

        // 1. Score every (not brand new) keyframe
        let mut scores: Vec<(usize, f32, f32)> = Vec::with_capacity(self.visual_keyframes.len());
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
            scores.push((i, (sim + tof_bonus).min(1.0), yaw_off));
        }
        let best = scores
            .iter()
            .copied()
            .max_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal));

        let mut relocalized = None;
        if let Some((idx, best_sim, best_yaw_off)) = best {
            let (kf_id, kx, ky, target_yaw) = {
                let kf = &self.visual_keyframes[idx];
                (kf.id, kf.x_mm, kf.y_mm, normalize_angle(kf.yaw_rad + best_yaw_off))
            };
            // Runner-up among keyframes that imply a *different* pose: neighbours describing the
            // same place and heading corroborate the match, they do not make it ambiguous.
            let mut second_sim = 0.0f32;
            for &(i, s, yo) in &scores {
                if i == idx {
                    continue;
                }
                let k = &self.visual_keyframes[i];
                let d = ((k.x_mm - kx).powi(2) + (k.y_mm - ky).powi(2)).sqrt();
                let dyaw = normalize_angle(k.yaw_rad + yo - target_yaw).abs();
                if (d > KF_SAME_PLACE_MM || dyaw > 0.5) && s > second_sim {
                    second_sim = s;
                }
            }

            // Always require high similarity AND a distinct margin.
            if best_sim >= KF_MIN_SIM && best_sim - second_sim >= KF_MIN_MARGIN {
                let dist_from_est = ((self.pose.x_mm - kx).powi(2) + (self.pose.y_mm - ky).powi(2)).sqrt();
                self.reloc_streak = if self.reloc_streak.0 == kf_id {
                    (kf_id, self.reloc_streak.1 + 1)
                } else {
                    (kf_id, 1)
                };
                if dist_from_est < 2200.0 {
                    // Heading is what the descriptor actually observes (column shift).
                    let dyaw = normalize_angle(target_yaw - self.pose.yaw_rad);
                    if dyaw.abs() < KF_MAX_YAW_CORR_RAD {
                        self.pose.yaw_rad = normalize_angle(self.pose.yaw_rad + dyaw * KF_YAW_GAIN);
                    }
                    // Position: only a small, rate-limited nudge after several consecutive
                    // consistent matches to the same keyframe.
                    if self.reloc_streak.1 >= KF_POS_MIN_STREAK
                        && dist_from_est > 45.0
                        && dist_from_est < KF_POS_MAX_DIST_MM
                        && now_ms.saturating_sub(self.last_pos_reloc_ms) >= KF_POS_MIN_INTERVAL_MS
                    {
                        let step = (dist_from_est * 0.30).min(KF_POS_MAX_STEP_MM);
                        self.pose.x_mm += (kx - self.pose.x_mm) / dist_from_est * step;
                        self.pose.y_mm += (ky - self.pose.y_mm) / dist_from_est * step;
                        self.last_pos_reloc_ms = now_ms;
                    }
                }
                self.visual_keyframes[idx].hits += 1;
                relocalized = Some((kf_id, best_sim));
            }
        }
        if relocalized.is_none() {
            self.reloc_streak = (0, 0);
        }

        // 2. Record a new keyframe if Vector moved > 360 mm, or rotated > 50° (even on the spot,
        //    so a Scan360 leaves several) relative to every stored keyframe.
        if allow_record {
            let far_enough = self.visual_keyframes.iter().all(|kf| {
                let d = ((self.pose.x_mm - kf.x_mm).powi(2) + (self.pose.y_mm - kf.y_mm).powi(2)).sqrt();
                let dy = normalize_angle(self.pose.yaw_rad - kf.yaw_rad).abs();
                d > 360.0 || dy > 0.88
            });
            if far_enough {
                // Store full: evict the least-matched (oldest on ties) instead of stopping forever.
                if self.visual_keyframes.len() >= MAX_VISUAL_KEYFRAMES {
                    if let Some(evict) = self
                        .visual_keyframes
                        .iter()
                        .enumerate()
                        .min_by_key(|(_, k)| (k.hits, k.created_ms))
                        .map(|(i, _)| i)
                    {
                        self.visual_keyframes.remove(evict);
                    }
                }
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

    /// Save a visual charger template (up to 6 diverse day/night/angle views; skips flat/dark
    /// fingerprints and near-duplicates).
    pub fn save_charger_template(&mut self, fp: VisualFingerprint) {
        let energy: u32 = fp.patch.iter().map(|&v| (v as i32 * v as i32) as u32).sum();
        if energy < 2000 {
            return;
        }
        if self
            .charger_keyframes
            .iter()
            .any(|existing| existing.similarity_with_yaw(&fp).0 >= 0.96)
        {
            return;
        }
        if self.charger_keyframes.len() >= 6 {
            self.charger_keyframes.remove(0);
        }
        self.charger_keyframes.push(fp);
    }

    /// Optimal on-axis pre-dock staging waypoint directly in front of the charger dock (`standoff_mm`
    /// along the charger's outward `+X` axis) so Vector lines up straight before spinning 180°.
    pub fn pre_dock_staging_mm(&self, standoff_mm: f32) -> (f32, f32) {
        (
            self.charger_pose.x_mm + standoff_mm * self.charger_pose.yaw_rad.cos(),
            self.charger_pose.y_mm + standoff_mm * self.charger_pose.yaw_rad.sin(),
        )
    }

    pub fn distance_to_charger_mm(&self) -> f32 {
        (self.pose.x_mm - self.charger_pose.x_mm).hypot(self.pose.y_mm - self.charger_pose.y_mm)
    }

    /// +1.0 if the last real wheel motion was forward (or unknown), -1.0 if it was reverse.
    pub fn travel_sign(&self) -> f32 {
        if self.last_motion_sign < 0.0 {
            -1.0
        } else {
            1.0
        }
    }

    /// Drop hazards not re-observed within their lifetime (cliffs long-lived, stalls a few hours)
    /// and soften the obstacle core they stamped. Returns how many expired.
    pub fn prune_expired_hazards(&mut self, now_ms: u64) -> usize {
        let mut expired: Vec<(f32, f32)> = Vec::new();
        self.hazards.retain(|h| {
            let keep = now_ms.saturating_sub(h.last_seen_ms) < hazard_ttl_ms(&h.kind);
            if !keep {
                expired.push((h.x_mm, h.y_mm));
            }
            keep
        });
        for &(x, y) in &expired {
            if let Some((cx, cy)) = Self::world_to_cell(x, y) {
                let idx = cy * GRID_W + cx;
                if self.grid[idx] > 0 {
                    self.grid[idx] = (self.grid[idx] as i16 - 45).max(0) as i8;
                }
            }
        }
        expired.len()
    }

    /// Record a hazard keep-out zone (cliff, stall, chair-leg trap) so A* routes around it.
    /// `forward_offset_mm` is signed along the heading: positive = ahead of the robot, negative =
    /// behind it (trip while reversing). Returns false (nothing stamped) inside the dock keep-clear
    /// radius. Hazards expire when not re-observed, see `prune_expired_hazards`.
    pub fn record_hazard(&mut self, kind: &str, forward_offset_mm: f32, radius_mm: f32, now_ms: u64) -> bool {
        self.prune_expired_hazards(now_ms);
        let hx = self.pose.x_mm + forward_offset_mm * self.pose.yaw_rad.cos();
        let hy = self.pose.y_mm + forward_offset_mm * self.pose.yaw_rad.sin();

        let dock_d = ((hx - self.charger_pose.x_mm).powi(2) + (hy - self.charger_pose.y_mm).powi(2)).sqrt();
        if dock_d < HAZARD_DOCK_KEEP_CLEAR_MM {
            return false;
        }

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
                return true;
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
        true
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
    /// Never stamps inside the charger dock keep-clear zone so the dock can never be walled off!
    pub fn stamp_cliff_barrier_ahead(&mut self, forward_offset_mm: f32, half_width_mm: f32) -> Option<KeepOutLine> {
        let cx = self.pose.x_mm + forward_offset_mm * self.pose.yaw_rad.cos();
        let cy = self.pose.y_mm + forward_offset_mm * self.pose.yaw_rad.sin();
        let dock_d = (cx - self.charger_pose.x_mm).hypot(cy - self.charger_pose.y_mm);
        if dock_d < HAZARD_DOCK_KEEP_CLEAR_MM {
            return None;
        }
        // Skip duplicating if an existing keep-out line is already right here
        if let Some(existing) = self
            .keepout_lines
            .iter()
            .find(|l| dist_point_to_segment(cx, cy, l.x1_mm, l.y1_mm, l.x2_mm, l.y2_mm) < 140.0)
            .cloned()
        {
            return Some(existing);
        }
        let perp_x = -self.pose.yaw_rad.sin();
        let perp_y = self.pose.yaw_rad.cos();
        Some(self.add_keepout_line(
            "Cliff Edge".to_string(),
            cx - perp_x * half_width_mm,
            cy - perp_y * half_width_mm,
            cx + perp_x * half_width_mm,
            cy + perp_y * half_width_mm,
            150.0,
            true,
        ))
    }

    pub fn is_near_keepout_line(&self, x_mm: f32, y_mm: f32) -> bool {
        self.keepout_lines
            .iter()
            .any(|l| dist_point_to_segment(x_mm, y_mm, l.x1_mm, l.y1_mm, l.x2_mm, l.y2_mm) <= l.margin_mm)
    }

    /// True if the straight corridor directly ahead of Vector out to `dist_mm` has no hard wall,
    /// no keep-out barrier, and leads into open or unexplored territory (`grid <= 0` at lookahead).
    /// Lets breadth-first exploration simply keep going straight whenever the path ahead is clear!
    pub fn is_open_corridor_ahead(&self, dist_mm: f32) -> bool {
        let steps = (dist_mm / 60.0).ceil().max(2.0) as usize;
        let mut touches_unknown = false;
        for s in 1..=steps {
            let d = dist_mm * (s as f32 / steps as f32);
            let px = self.pose.x_mm + d * self.pose.yaw_rad.cos();
            let py = self.pose.y_mm + d * self.pose.yaw_rad.sin();
            if self.is_in_hazard(px, py) {
                return false;
            }
            let Some((cx, cy)) = Self::world_to_cell(px, py) else {
                return false;
            };
            let v = self.grid[cy * GRID_W + cx];
            if v > OCC_THRESH {
                return false;
            }
            if v == 0 {
                touches_unknown = true;
            }
        }
        touches_unknown
    }

    /// Check the whole next straight movement. A new stall zone can
    /// contain the robot already. It may drive out if clearance never
    /// decreases and the endpoint clears the existing margin.
    pub(crate) fn hazard_ahead(&self, length: f32) -> bool {
        let (x, y) = (self.pose.x_mm, self.pose.y_mm);
        let (sin, cos) = self.pose.yaw_rad.sin_cos();
        let (ex, ey) = (x + length * cos, y + length * sin);
        if self.is_in_hazard(ex, ey) {
            return true;
        }
        let blocked = |ax, ay, bx, by, margin| {
            let (cx, cy) = closest_point(x, y, ax, ay, bx, by);
            if (cx - x).hypot(cy - y) <= margin {
                // Distance to a segment is convex along a ray. Moving
                // toward the nearest point would cut deeper through it.
                return (cx == x && cy == y) || (cx - x) * cos + (cy - y) * sin > 0.;
            }
            // For disjoint segments the shortest gap involves an
            // endpoint. Check the two barrier endpoints, then crossings.
            if dist_point_to_segment(ax, ay, x, y, ex, ey) <= margin
                || dist_point_to_segment(bx, by, x, y, ex, ey) <= margin
            {
                return true;
            }
            let cross_a = (ay - y) * cos - (ax - x) * sin;
            let cross_b = (by - y) * cos - (bx - x) * sin;
            if cross_a * cross_b >= 0. {
                return false;
            }
            let t = cross_a / (cross_a - cross_b);
            let d = (ax + t * (bx - ax) - x) * cos + (ay + t * (by - ay) - y) * sin;
            (0.0..=length).contains(&d)
        };
        self.keepout_lines.iter().any(|l| {
            blocked(l.x1_mm, l.y1_mm, l.x2_mm, l.y2_mm, l.margin_mm)
        }) || self.hazards.iter().any(|h| {
            blocked(h.x_mm, h.y_mm, h.x_mm, h.y_mm, h.radius_mm)
        })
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
    #[cfg(test)]
    pub fn find_best_frontier(&self) -> Option<(f32, f32)> {
        self.find_best_frontier_excluding(&[])
    }

    /// Like `find_best_frontier`, but skips frontiers near any `blacklist_mm` point and uses a
    /// two-phase **Breadth-First Macro → Fill-In** policy to sketch the coarse floorplan first.
    pub fn find_best_frontier_excluding(&self, blacklist_mm: &[(f32, f32)]) -> Option<(f32, f32)> {
        self.find_best_frontier_detailed(blacklist_mm).map(|p| (p.x_mm, p.y_mm))
    }

    /// Two-phase breadth-first frontier planner:
    /// 1. **Macro (breadth-first):** When any reachable wide opening (`>= 6` cells) exists, cast a
    ///    wide net by rewarding frontier width, outward reach from the charger, forward heading
    ///    momentum down open corridors, and unexplored compass sectors.
    /// 2. **Fill-In (resolution):** Once no reachable macro frontiers remain, switch to local
    ///    nearest-frontier cleanup to close small interior pockets and corners.
    pub fn find_best_frontier_detailed(&self, blacklist_mm: &[(f32, f32)]) -> Option<FrontierPick> {
        let mut is_frontier = vec![false; GRID_W * GRID_H];
        let mut count = 0usize;
        // Count already-explored free cells in 8 compass sectors (45 deg each) around the charger
        // so Vector naturally casts a wide radial net into unexplored directions of the house.
        let mut sector_explored = [0u32; 8];

        for y in 2..(GRID_H - 2) {
            for x in 2..(GRID_W - 2) {
                let idx = y * GRID_W + x;
                if self.grid[idx] >= -6 {
                    continue; // must be known-free
                }
                let (wx, wy) = Self::cell_to_world(x, y);
                let ang = (wy - self.charger_pose.y_mm).atan2(wx - self.charger_pose.x_mm);
                let sec = (((ang + std::f32::consts::PI) / std::f32::consts::TAU * 8.0).floor() as isize)
                    .rem_euclid(8) as usize;
                sector_explored[sec] += 1;

                // Must have at least one unknown neighbor and no immediate wall neighbor
                let neighbors = [
                    self.grid[idx - 1],
                    self.grid[idx + 1],
                    self.grid[idx - GRID_W],
                    self.grid[idx + GRID_W],
                ];
                let touches_unknown = neighbors.iter().any(|&v| v == 0);
                let touches_wall = neighbors.iter().any(|&v| v > 20);
                if touches_unknown && !touches_wall && !self.is_in_hazard(wx, wy) {
                    is_frontier[idx] = true;
                    count += 1;
                }
            }
        }

        if count < 2 {
            return None;
        }

        let reach = self.reachable_mask();

        // Cluster adjacent frontier cells within a 60° angular cone of the cluster seed around the
        // robot so a 360° open ring splits into directional wedges (never collapsing its centroid
        // onto the robot!) while straight doorways/corridors at ANY compass angle stay intact!
        let cell_ang = |x: usize, y: usize| -> f32 {
            let (wx, wy) = Self::cell_to_world(x, y);
            (wy - self.pose.y_mm).atan2(wx - self.pose.x_mm)
        };
        let mut visited = vec![false; GRID_W * GRID_H];
        let mut queue = VecDeque::new();
        let mut best_macro: Option<(f32, FrontierPick)> = None;
        let mut best_fill: Option<(f32, FrontierPick)> = None;

        for sy in 2..(GRID_H - 2) {
            for sx in 2..(GRID_W - 2) {
                let sidx = sy * GRID_W + sx;
                if !is_frontier[sidx] || visited[sidx] {
                    continue;
                }
                let seed_ang = cell_ang(sx, sy);
                visited[sidx] = true;
                queue.clear();
                queue.push_back((sx, sy));
                let mut cluster: Vec<(usize, usize)> = Vec::with_capacity(24);

                while let Some((x, y)) = queue.pop_front() {
                    cluster.push((x, y));
                    if cluster.len() >= FRONTIER_CLUSTER_MAX_CELLS {
                        break;
                    }
                    for (dx, dy) in [(-1isize, 0), (1, 0), (0, -1), (0, 1)] {
                        let nx = (x as isize + dx) as usize;
                        let ny = (y as isize + dy) as usize;
                        let nidx = ny * GRID_W + nx;
                        if is_frontier[nidx]
                            && !visited[nidx]
                            && normalize_angle(cell_ang(nx, ny) - seed_ang).abs() <= 0.95
                        {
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
                // Pick the actual frontier cell closest to this arc's centroid (stays centered in doorways!)
                let &(cx, cy) = cluster
                    .iter()
                    .min_by(|a, b| {
                        let da = (a.0 as f32 - mean_x).powi(2) + (a.1 as f32 - mean_y).powi(2);
                        let db = (b.0 as f32 - mean_x).powi(2) + (b.1 as f32 - mean_y).powi(2);
                        da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .unwrap();
                let (wx, wy) = Self::cell_to_world(cx, cy);
                let dx = wx - self.pose.x_mm;
                let dy = wy - self.pose.y_mm;
                let dist = dx.hypot(dy);
                if dist < 160.0 {
                    continue;
                }
                if blacklist_mm
                    .iter()
                    .any(|b| (b.0 - wx).hypot(b.1 - wy) < FRONTIER_BLACKLIST_RADIUS_MM)
                {
                    continue;
                }
                // Reachable if the flood from the robot gets within the goal soft zone of the cell.
                let reachable = reach.as_ref().map_or(true, |r| {
                    let mut any = false;
                    for ry in (cy - SOFT_ZONE_CELLS)..=(cy + SOFT_ZONE_CELLS) {
                        for rx in (cx - SOFT_ZONE_CELLS)..=(cx + SOFT_ZONE_CELLS) {
                            any |= r[ry * GRID_W + rx];
                        }
                    }
                    any
                });

                // Phase 1 (Macro / Breadth-First): wide reachable openings cast a wide net outward!
                if reachable && n >= MACRO_FRONTIER_MIN_CELLS && dist >= 220.0 {
                    let dock_dist = (wx - self.charger_pose.x_mm).hypot(wy - self.charger_pose.y_mm);
                    let ang_to_f = dy.atan2(dx);
                    let align = normalize_angle(ang_to_f - self.pose.yaw_rad).cos(); // -1 behind .. +1 ahead
                    let dock_ang = (wy - self.charger_pose.y_mm).atan2(wx - self.charger_pose.x_mm);
                    let sec = (((dock_ang + std::f32::consts::PI) / std::f32::consts::TAU * 8.0).floor() as isize)
                        .rem_euclid(8) as usize;
                    let sector_novelty = 1.0 / (1.0 + sector_explored[sec] as f32 / 140.0);

                    let size_gain = (n as f32).powf(0.85);
                    let outward_gain = 1.0 + (dock_dist / 900.0).min(2.8);
                    let momentum = 0.55 + 0.80 * ((align + 1.0) * 0.5);
                    let novelty = 0.70 + 0.65 * sector_novelty;
                    let dist_factor = 1.0 / (1.0 + dist / 3500.0);
                    let macro_score = size_gain * outward_gain * momentum * novelty * dist_factor;

                    if best_macro.map_or(true, |(s, _)| macro_score > s) {
                        best_macro = Some((
                            macro_score,
                            FrontierPick {
                                x_mm: wx,
                                y_mm: wy,
                                cells: n,
                                phase: ExplorePhase::Macro,
                            },
                        ));
                    }
                }

                // Phase 2 (Fill-In / Resolution): local-nearest cleanup fallback
                let mut fill_score = (n as f32).sqrt() / (dist + 400.0);
                if !reachable {
                    fill_score *= 0.02;
                }
                if best_fill.map_or(true, |(s, _)| fill_score > s) {
                    best_fill = Some((
                        fill_score,
                        FrontierPick {
                            x_mm: wx,
                            y_mm: wy,
                            cells: n,
                            phase: ExplorePhase::FillIn,
                        },
                    ));
                }
            }
        }

        best_macro.or(best_fill).map(|(_, pick)| pick)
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

    fn plan_grid(&self) -> PlanGrid {
        let mut occ = vec![false; GRID_W * GRID_H];
        let mut infl = vec![false; GRID_W * GRID_H];
        for y in 0..GRID_H {
            for x in 0..GRID_W {
                if self.grid[y * GRID_W + x] <= OCC_THRESH {
                    continue;
                }
                occ[y * GRID_W + x] = true;
                for dy in -INFLATE_CELLS..=INFLATE_CELLS {
                    for dx in -INFLATE_CELLS..=INFLATE_CELLS {
                        let nx = x as isize + dx;
                        let ny = y as isize + dy;
                        if nx >= 0 && ny >= 0 && (nx as usize) < GRID_W && (ny as usize) < GRID_H {
                            infl[ny as usize * GRID_W + nx as usize] = true;
                        }
                    }
                }
            }
        }

        // Hazard cell penalty mask for fast O(1) lookup inside A*
        let mut hazard = vec![0i32; GRID_W * GRID_H];
        for h in &self.hazards {
            if let Some((hcx, hcy)) = Self::world_to_cell(h.x_mm, h.y_mm) {
                let r_cells = (h.radius_mm / CELL_MM).ceil() as isize;
                for dy in -r_cells..=r_cells {
                    for dx in -r_cells..=r_cells {
                        if dx * dx + dy * dy <= r_cells * r_cells {
                            let nx = hcx as isize + dx;
                            let ny = hcy as isize + dy;
                            if nx >= 0 && ny >= 0 && (nx as usize) < GRID_W && (ny as usize) < GRID_H {
                                hazard[ny as usize * GRID_W + nx as usize] += 140;
                            }
                        }
                    }
                }
            }
        }
        // Virtual no-go walls: hard-blocked inside the margin, costly just outside it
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
                        occ[cy * GRID_W + cx] = true;
                    } else if d <= line.margin_mm + 90.0 {
                        hazard[cy * GRID_W + cx] += 180;
                    }
                }
            }
        }
        PlanGrid { occ, infl, hazard }
    }

    /// Traversal cost of entering `c`, or `None` if blocked. Occupied cells are always blocked
    /// (except the goal cell itself); inflated cells are blocked except near start/goal where
    /// they only cost extra.
    fn cell_cost(&self, pg: &PlanGrid, c: (usize, usize), start: (usize, usize), goal: (usize, usize)) -> Option<i32> {
        let idx = c.1 * GRID_W + c.0;
        let mut extra = (if self.grid[idx] >= 0 { 4 } else { 0 }) + pg.hazard[idx];
        if c == goal {
            return Some(extra);
        }
        if pg.occ[idx] {
            return None;
        }
        if pg.infl[idx] {
            if cheb(c, start) <= SOFT_ZONE_CELLS || cheb(c, goal) <= SOFT_ZONE_CELLS {
                extra += SOFT_ZONE_COST;
            } else {
                return None;
            }
        }
        Some(extra)
    }

    /// Cells the robot could plausibly drive to from its current pose (same rules as A*, without
    /// any goal-side exemptions). `None` if the pose is off-grid.
    fn reachable_mask(&self) -> Option<Vec<bool>> {
        let start = Self::world_to_cell(self.pose.x_mm, self.pose.y_mm)?;
        let pg = self.plan_grid();
        let mut seen = vec![false; GRID_W * GRID_H];
        let mut queue = VecDeque::new();
        seen[start.1 * GRID_W + start.0] = true;
        queue.push_back(start);
        while let Some((x, y)) = queue.pop_front() {
            for &(dx, dy, _) in &PLAN_DIRS {
                let nx = x as isize + dx;
                let ny = y as isize + dy;
                if nx < 1 || ny < 1 || nx >= (GRID_W as isize - 1) || ny >= (GRID_H as isize - 1) {
                    continue;
                }
                let n = (nx as usize, ny as usize);
                let n_idx = n.1 * GRID_W + n.0;
                if seen[n_idx] || pg.occ[n_idx] {
                    continue;
                }
                if pg.infl[n_idx] && cheb(n, start) > SOFT_ZONE_CELLS {
                    continue;
                }
                if dx != 0 && dy != 0 && (pg.occ[y * GRID_W + n.0] || pg.occ[n.1 * GRID_W + x]) {
                    continue;
                }
                seen[n_idx] = true;
                queue.push_back(n);
            }
        }
        Some(seen)
    }

    /// A* over the inflated grid. Returns the full cell path `start..=goal`, or `None` when the
    /// goal cannot be reached.
    fn astar_cells(&self, pg: &PlanGrid, start: (usize, usize), goal: (usize, usize)) -> Option<Vec<(usize, usize)>> {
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

        // The octile heuristic is consistent, so every cell is expanded at most once: a full-grid
        // budget makes "no path" an exact answer rather than a give-up.
        let mut expansions = 0usize;
        while let Some(cur) = open.pop() {
            let c_idx = cur.y * GRID_W + cur.x;
            if c_idx == g_idx {
                let mut rev = vec![goal];
                let mut p = c_idx;
                while p != s_idx {
                    p = came_from[p];
                    if p == usize::MAX {
                        return None;
                    }
                    rev.push((p % GRID_W, p / GRID_W));
                }
                rev.reverse();
                return Some(rev);
            }
            if cur.g > g_score[c_idx] {
                continue;
            }
            expansions += 1;
            if expansions > GRID_W * GRID_H {
                break;
            }
            for &(dx, dy, step_cost) in &PLAN_DIRS {
                let nx = cur.x as isize + dx;
                let ny = cur.y as isize + dy;
                if nx < 1 || ny < 1 || nx >= (GRID_W as isize - 1) || ny >= (GRID_H as isize - 1) {
                    continue;
                }
                let nxu = nx as usize;
                let nyu = ny as usize;
                let n_idx = nyu * GRID_W + nxu;
                let Some(extra) = self.cell_cost(pg, (nxu, nyu), start, goal) else {
                    continue;
                };
                // No diagonal corner cutting: both orthogonal neighbours must be free of obstacles.
                if dx != 0 && dy != 0 && (pg.occ[cur.y * GRID_W + nxu] || pg.occ[nyu * GRID_W + cur.x]) {
                    continue;
                }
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
        None
    }

    /// True if the straight segment `a -> b` only crosses traversable, hazard-free cells.
    fn line_clear(&self, pg: &PlanGrid, a: (usize, usize), b: (usize, usize), start: (usize, usize), goal: (usize, usize)) -> bool {
        let (ax, ay) = (a.0 as f32, a.1 as f32);
        let (bx, by) = (b.0 as f32, b.1 as f32);
        let n = (((bx - ax).abs().max((by - ay).abs())) * 4.0).ceil().max(1.0) as usize;
        for s in 0..=n {
            let t = s as f32 / n as f32;
            let (fx, fy) = (ax + (bx - ax) * t, ay + (by - ay) * t);
            // Check a small box around each sample so a segment can never clip the corner of a
            // blocked cell between samples.
            for (ox, oy) in [(-0.3f32, -0.3f32), (0.3, -0.3), (-0.3, 0.3), (0.3, 0.3)] {
                let c = ((fx + ox).round().max(0.0) as usize, (fy + oy).round().max(0.0) as usize);
                if c == a || c == b {
                    continue;
                }
                if c.0 >= GRID_W || c.1 >= GRID_H {
                    return false;
                }
                if self.cell_cost(pg, c, start, goal).is_none() || pg.hazard[c.1 * GRID_W + c.0] > 0 {
                    return false;
                }
            }
        }
        true
    }

    /// Look for a new mid-range obstruction on an active path using
    /// the planner's inflation radius. The first 130 mm are guarded by
    /// the live beam and recent returns, including during a sidestep.
    pub(crate) fn obstructed_ahead<'a>(
        &self,
        path: impl IntoIterator<Item = &'a (f32, f32)>,
    ) -> bool {
        let mut from = (self.pose.x_mm, self.pose.y_mm);
        let mut remaining: f32 = 650.;
        for &(x, y) in path {
            let (dx, dy) = (x - from.0, y - from.1);
            let length = dx.hypot(dy);
            if length <= f32::EPSILON {
                continue;
            }
            let scan = remaining.min(length);
            let n = (scan / (CELL_MM * 0.5)).ceil() as usize;
            for j in 1..=n {
                let fraction = scan * (j as f32 / n as f32) / length;
                let (u, v) = (from.0 + dx * fraction, from.1 + dy * fraction);
                if (u - self.pose.x_mm).hypot(v - self.pose.y_mm) <= 130. {
                    continue;
                }
                let Some((cx, cy)) = Self::world_to_cell(u, v) else {
                    return true;
                };
                for row in -INFLATE_CELLS..=INFLATE_CELLS {
                    for col in -INFLATE_CELLS..=INFLATE_CELLS {
                        let (a, b) = (cx as isize + col, cy as isize + row);
                        if a >= 0 && b >= 0 && a < GRID_W as isize && b < GRID_H as isize
                            && self.grid[b as usize * GRID_W + a as usize] > OCC_THRESH
                        {
                            return true;
                        }
                    }
                }
            }
            remaining -= length;
            if remaining <= 0. {
                break;
            }
            from = (x, y);
        }
        false
    }

    /// A* collision- and hazard-aware path from the current pose to `(goal_x_mm, goal_y_mm)`.
    /// Returns `None` when there is no route (enclosed goal, pose or goal off the grid): callers
    /// must treat that as a failure, never as "drive straight at the goal".
    pub fn try_plan_path_mm(&self, goal_x_mm: f32, goal_y_mm: f32) -> Option<Vec<(f32, f32)>> {
        let start = Self::world_to_cell(self.pose.x_mm, self.pose.y_mm)?;
        let goal = Self::world_to_cell(goal_x_mm, goal_y_mm)?;
        if start == goal {
            return Some(vec![(goal_x_mm, goal_y_mm)]);
        }

        let pg = self.plan_grid();
        let cells = self.astar_cells(&pg, start, goal)?;

        // Thin to sparse waypoints, keeping line-of-sight so no thinned segment crosses an
        // obstacle, an inflated cell or a hazard that the cell path went around.
        let mut out = Vec::new();
        let mut anchor = cells[0];
        let mut i = 1;
        while i < cells.len() {
            let mut j = (i + THIN_MAX_CELLS - 1).min(cells.len() - 1);
            while j > i && !self.line_clear(&pg, anchor, cells[j], start, goal) {
                j -= 1;
            }
            out.push(Self::cell_to_world(cells[j].0, cells[j].1));
            anchor = cells[j];
            i = j + 1;
        }
        Some(out)
    }

    /// Compatibility wrapper around `try_plan_path_mm`: an EMPTY path means planning failed
    /// (it no longer falls back to a straight line at an unreachable goal).
    pub fn plan_path_mm(&self, goal_x_mm: f32, goal_y_mm: f32) -> Vec<(f32, f32)> {
        self.try_plan_path_mm(goal_x_mm, goal_y_mm).unwrap_or_default()
    }

    /// Relaxed A* fallback for Return-Home when noisy floor speckles or tight doorways block the
    /// inflated grid: no inflation, treats uncertain cells (<= 65) as extra cost rather than walls,
    /// while STILL strictly respecting user-drawn `KeepOutLine` barriers!
    fn try_plan_relaxed_mm(&self, goal_x_mm: f32, goal_y_mm: f32) -> Option<Vec<(f32, f32)>> {
        let start = Self::world_to_cell(self.pose.x_mm, self.pose.y_mm)?;
        let goal = Self::world_to_cell(goal_x_mm, goal_y_mm)?;
        if start == goal {
            return Some(vec![(goal_x_mm, goal_y_mm)]);
        }

        let mut occ = vec![false; GRID_W * GRID_H];
        let infl = vec![false; GRID_W * GRID_H];
        let mut hazard = vec![0i32; GRID_W * GRID_H];

        for y in 0..GRID_H {
            for x in 0..GRID_W {
                let v = self.grid[y * GRID_W + x];
                if v > 65 {
                    occ[y * GRID_W + x] = true;
                } else if v > OCC_THRESH {
                    hazard[y * GRID_W + x] += 60;
                }
            }
        }
        // User-drawn no-go barriers remain strictly hard-blocked
        for line in &self.keepout_lines {
            if line.auto_learned {
                continue;
            }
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
                    if dist_point_to_segment(wx, wy, line.x1_mm, line.y1_mm, line.x2_mm, line.y2_mm) <= line.margin_mm {
                        occ[cy * GRID_W + cx] = true;
                    }
                }
            }
        }

        let pg = PlanGrid { occ, infl, hazard };
        let cells = self.astar_cells(&pg, start, goal)?;
        let mut out = Vec::new();
        for (i, &(cx, cy)) in cells.iter().enumerate().skip(1) {
            if i % 5 == 0 || i + 1 == cells.len() {
                out.push(Self::cell_to_world(cx, cy));
            }
        }
        Some(out)
    }

    /// Shortest path through Vector's own proven driven breadcrumbs back to the dock staging point.
    fn try_plan_breadcrumbs_home(&self, staging: (f32, f32)) -> Option<Vec<(f32, f32)>> {
        if self.breadcrumbs.len() < 2 {
            return None;
        }
        let n = self.breadcrumbs.len();
        let start_idx = self
            .breadcrumbs
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                let da = (a.0 - self.pose.x_mm).hypot(a.1 - self.pose.y_mm);
                let db = (b.0 - self.pose.x_mm).hypot(b.1 - self.pose.y_mm);
                da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
            })
            .map(|(i, _)| i)?;
        let goal_idx = self
            .breadcrumbs
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                let da = (a.0 - staging.0).hypot(a.1 - staging.1);
                let db = (b.0 - staging.0).hypot(b.1 - staging.1);
                da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
            })
            .map(|(i, _)| i)?;

        // BFS over breadcrumb graph (sequential neighbors + nearby < 280mm shortcuts)
        let mut prev = vec![usize::MAX; n];
        let mut visited = vec![false; n];
        let mut q = VecDeque::new();
        visited[start_idx] = true;
        q.push_back(start_idx);

        while let Some(u) = q.pop_front() {
            if u == goal_idx {
                let mut rev = Vec::new();
                let mut cur = u;
                while cur != start_idx && cur != usize::MAX {
                    rev.push(self.breadcrumbs[cur]);
                    cur = prev[cur];
                }
                rev.reverse();
                rev.push(staging);
                return Some(rev);
            }
            let (ux, uy) = self.breadcrumbs[u];
            for v in 0..n {
                if visited[v] {
                    continue;
                }
                let seq_neighbor = u.abs_diff(v) == 1;
                let (vx, vy) = self.breadcrumbs[v];
                let d = (ux - vx).hypot(uy - vy);
                if seq_neighbor || d <= 280.0 {
                    visited[v] = true;
                    prev[v] = u;
                    q.push_back(v);
                }
            }
        }
        None
    }

    /// True if at least 75% of sampled points along `path` lie in already-mapped free space
    /// (`grid < 0`) rather than unmapped unknown territory (`grid == 0`) that may hide a wall.
    fn path_mostly_known_free(&self, path: &[(f32, f32)]) -> bool {
        if path.is_empty() {
            return false;
        }
        let mut total = 0usize;
        let mut known_free = 0usize;
        let mut prev = (self.pose.x_mm, self.pose.y_mm);
        for &(wx, wy) in path {
            let d = (wx - prev.0).hypot(wy - prev.1);
            let steps = (d / 60.0).ceil().max(1.0) as usize;
            for s in 1..=steps {
                let t = s as f32 / steps as f32;
                let px = prev.0 + (wx - prev.0) * t;
                let py = prev.1 + (wy - prev.1) * t;
                total += 1;
                if let Some((cx, cy)) = Self::world_to_cell(px, py) {
                    if self.grid[cy * GRID_W + cx] < 0 {
                        known_free += 1;
                    }
                }
            }
            prev = (wx, wy);
        }
        total > 0 && known_free * 4 >= total * 3
    }

    /// 4-tier rock-solid Return-Home planner:
    /// 1. Clean inflated A* to on-axis Pre-Dock Staging Point (460mm in front of dock — clear of
    ///    narrow furniture/wicker alcoves!) when the corridor is already mapped free; otherwise
    ///    prefer Vector's proven driven `breadcrumbs` so he retraces doorways instead of cutting
    ///    through unmapped dividing walls!
    /// 2. Inflated A* across partially-unknown space (staging or dock)
    /// 3. Relaxed soft-cost A* (handles noisy floor speckles while respecting user No-Go walls)
    /// 4. Topological breadcrumb backtrack, or direct bearing homing with live ToF detours
    pub fn plan_home_path_mm(&self) -> (Vec<(f32, f32)>, &'static str) {
        let staging = self.pre_dock_staging_mm(460.0);
        let astar = self.try_plan_path_mm(staging.0, staging.1);
        if let Some(ref p) = astar {
            if self.path_mostly_known_free(p) {
                return (p.clone(), "astar_staging");
            }
        }
        // When A* would have to cut across unmapped space (possible wall/doorway divider),
        // prefer backtracking along our proven breadcrumb footsteps if the trail is continuous
        // (no huge unverified gaps > 780mm) and reasonably direct compared to straight-line distance!
        let near_crumb = self
            .breadcrumbs
            .iter()
            .any(|&(bx, by)| (bx - self.pose.x_mm).hypot(by - self.pose.y_mm) < 480.0);
        if near_crumb {
            if let Some(bc) = self.try_plan_breadcrumbs_home(staging) {
                let first_ok = bc.first().map_or(false, |&(fx, fy)| {
                    !self.is_near_keepout_line(fx, fy)
                        && Self::world_to_cell(fx, fy)
                            .map_or(true, |(cx, cy)| self.grid[cy * GRID_W + cx] <= OCC_THRESH)
                });
                let direct_dist = (staging.0 - self.pose.x_mm).hypot(staging.1 - self.pose.y_mm);
                let mut crumb_len = 0.0f32;
                let mut max_gap = 0.0f32;
                let mut prev = (self.pose.x_mm, self.pose.y_mm);
                for &(wx, wy) in &bc {
                    let seg = (wx - prev.0).hypot(wy - prev.1);
                    crumb_len += seg;
                    max_gap = max_gap.max(seg);
                    prev = (wx, wy);
                }
                let trail_sane = max_gap <= 780.0 && crumb_len <= direct_dist * 1.45 + 450.0;
                if first_ok && trail_sane {
                    return (bc, "breadcrumbs");
                }
            }
        }
        if let Some(p) = astar {
            return (p, "astar_staging");
        }
        if let Some(p) = self.try_plan_path_mm(self.charger_pose.x_mm, self.charger_pose.y_mm) {
            return (p, "astar_dock");
        }
        if let Some(p) = self.try_plan_relaxed_mm(staging.0, staging.1) {
            return (p, "astar_relaxed");
        }
        if let Some(p) = self.try_plan_breadcrumbs_home(staging) {
            return (p, "breadcrumbs");
        }
        (vec![staging], "bearing_homing")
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
            epoch: self.epoch,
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

const PLAN_DIRS: [(isize, isize, i32); 8] = [
    (1, 0, 10),
    (-1, 0, 10),
    (0, 1, 10),
    (0, -1, 10),
    (1, 1, 14),
    (1, -1, 14),
    (-1, 1, 14),
    (-1, -1, 14),
];

/// Octile distance: admissible and consistent with the 10 / 14 step costs.
fn heur(x0: usize, y0: usize, x1: usize, y1: usize) -> i32 {
    let dx = (x0 as isize - x1 as isize).abs() as i32;
    let dy = (y0 as isize - y1 as isize).abs() as i32;
    10 * dx.max(dy) + 4 * dx.min(dy)
}

/// Chebyshev distance in cells.
fn cheb(a: (usize, usize), b: (usize, usize)) -> usize {
    a.0.abs_diff(b.0).max(a.1.abs_diff(b.1))
}

pub fn dist_point_to_segment(px: f32, py: f32, x1: f32, y1: f32, x2: f32, y2: f32) -> f32 {
    let (cx, cy) = closest_point(px, py, x1, y1, x2, y2);
    (px - cx).hypot(py - cy)
}

fn closest_point(px: f32, py: f32, x1: f32, y1: f32, x2: f32, y2: f32) -> (f32, f32) {
    let vx = x2 - x1;
    let vy = y2 - y1;
    let len2 = vx * vx + vy * vy;
    if len2 < 1e-4 {
        return (x1, y1);
    }
    let t = (((px - x1) * vx + (py - y1) * vy) / len2).clamp(0.0, 1.0);
    (x1 + t * vx, y1 + t * vy)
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
        const C: usize = GRID_W / 2;
        for cy in (C - 10)..=(C + 10) {
            map.grid[cy * GRID_W + (C + 4)] = 90;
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
        let path = map.plan_path_mm(440.0, 0.0);
        assert!(!path.is_empty());
        for &(px, py) in &path {
            if let Some((cx, cy)) = SpatialMap::world_to_cell(px, py) {
                assert!(map.grid[cy * GRID_W + cx] <= 20, "path hit wall at ({}, {})", cx, cy);
            }
        }
        let last = path.last().unwrap();
        assert!((last.0 - 440.0).abs() < 70.0 && last.1.abs() < 70.0);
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
        const C: usize = GRID_W / 2;
        // Paint a 10x10 free patch around origin
        for cy in (C - 2)..=(C + 8) {
            for cx in (C - 2)..=(C + 8) {
                map.grid[cy * GRID_W + cx] = -40;
            }
        }
        let frontier = map.find_best_frontier();
        assert!(frontier.is_some(), "expected frontier on boundary of free patch");
        let (fx, fy) = frontier.unwrap();
        assert!(fx.hypot(fy) >= 180.0);
    }

    fn test_fp() -> VisualFingerprint {
        VisualFingerprint {
            patch: (0..192).map(|i| ((i % 7) as i8 - 3) * 30).collect(),
            color_hist: [10, 40, 80, 30, 15, 50, 70, 20, 20, 35, 65, 25],
        }
    }

    #[test]
    fn tag_free_visual_keyframe_relocalizes_pose() {
        let mut map = SpatialMap::default();
        let fp = test_fp();
        // Record keyframe at (0, 0) at t=1000
        assert!(map.process_visual_keyframe(&fp, 450, 1000, true).is_none());
        assert_eq!(map.visual_keyframes.len(), 1);

        // Simulate 200mm drift + a small heading error 15 seconds later
        map.pose.x_mm = 200.0;
        map.pose.yaw_rad = 0.2;
        let m = map.process_visual_keyframe(&fp, 440, 16_000, false);
        assert!(m.is_some(), "expected tag-free visual relocalization match");
        // Heading (observable) is corrected immediately...
        assert!(map.pose.yaw_rad < 0.2 && map.pose.yaw_rad > 0.0);
        // ...position only after several consecutive consistent matches, by a capped step.
        assert!(map.process_visual_keyframe(&fp, 440, 16_200, false).is_some());
        assert_eq!(map.pose.x_mm, 200.0);
        assert!(map.process_visual_keyframe(&fp, 440, 16_400, false).is_some());
        assert!(map.pose.x_mm < 200.0, "expected pose nudge toward 0, got {}", map.pose.x_mm);
        assert!(map.pose.x_mm >= 200.0 - KF_POS_MAX_STEP_MM - 0.01);
        // Rate limited: the very next matching frame must not move it again
        let x_after = map.pose.x_mm;
        assert!(map.process_visual_keyframe(&fp, 440, 16_600, false).is_some());
        assert_eq!(map.pose.x_mm, x_after);
    }

    #[test]
    fn keyframe_single_match_does_not_move_position() {
        let mut map = SpatialMap::default();
        let fp = test_fp();
        assert!(map.process_visual_keyframe(&fp, 450, 1000, true).is_none());
        map.pose.x_mm = 200.0;
        map.pose.y_mm = -80.0;
        assert!(map.process_visual_keyframe(&fp, 440, 16_000, false).is_some());
        assert_eq!(map.pose.x_mm, 200.0);
        assert_eq!(map.pose.y_mm, -80.0);

        // Never matches or corrects while picked up
        map.picked_up = true;
        map.pose.yaw_rad = 0.2;
        for k in 0..5u64 {
            assert!(map.process_visual_keyframe(&fp, 440, 17_000 + k * 200, true).is_none());
        }
        assert_eq!(map.pose.x_mm, 200.0);
        assert_eq!(map.pose.yaw_rad, 0.2);
        assert_eq!(map.visual_keyframes.len(), 1);
    }

    #[test]
    fn keyframes_recorded_on_yaw_change_and_evicted_when_full() {
        let mut map = SpatialMap::default();
        let fp = test_fp();
        map.process_visual_keyframe(&fp, 450, 1000, true);
        // Same spot, small turn: no new keyframe; large turn: new keyframe
        map.pose.yaw_rad = 0.3;
        map.process_visual_keyframe(&fp, 450, 1100, true);
        assert_eq!(map.visual_keyframes.len(), 1);
        map.pose.yaw_rad = 1.2;
        map.process_visual_keyframe(&fp, 450, 1200, true);
        assert_eq!(map.visual_keyframes.len(), 2);

        // Fill the store, then a new place must still be recorded (evicting one)
        let mut t = 2000u64;
        let mut x = 1000.0f32;
        while map.visual_keyframes.len() < MAX_VISUAL_KEYFRAMES {
            map.pose.x_mm = x;
            map.pose.y_mm = 3000.0;
            map.process_visual_keyframe(&fp, 0, t, true);
            // keep everything "brand new" (< 10 s) so nothing matches in this loop
            t += 1;
            x -= 400.0;
            if x < -3800.0 {
                break;
            }
        }
        while map.visual_keyframes.len() < MAX_VISUAL_KEYFRAMES {
            let id = map.next_kf_id;
            map.next_kf_id += 1;
            map.visual_keyframes.push(VisualKeyframe {
                id,
                x_mm: 9000.0,
                y_mm: 9000.0,
                yaw_rad: 0.0,
                tof_mm: 0,
                fingerprint: fp.clone(),
                created_ms: t,
                hits: 5,
            });
        }
        let last_id_before = map.next_kf_id;
        map.pose.x_mm = -3000.0;
        map.pose.y_mm = -3000.0;
        map.process_visual_keyframe(&fp, 0, t + 1, true);
        assert_eq!(map.visual_keyframes.len(), MAX_VISUAL_KEYFRAMES);
        assert!(map.visual_keyframes.iter().any(|k| k.id == last_id_before));
    }

    fn enclose_goal(map: &mut SpatialMap, gx: usize, gy: usize, r: isize) {
        for dy in -r..=r {
            for dx in -r..=r {
                if dx.abs().max(dy.abs()) == r {
                    let x = (gx as isize + dx) as usize;
                    let y = (gy as isize + dy) as usize;
                    map.grid[y * GRID_W + x] = 90;
                }
            }
        }
    }

    #[test]
    fn astar_reports_failure_for_enclosed_goal() {
        let mut map = SpatialMap::default();
        let (gx, gy) = SpatialMap::world_to_cell(440.0, 0.0).unwrap();
        enclose_goal(&mut map, gx, gy, 3);
        assert!(map.try_plan_path_mm(440.0, 0.0).is_none());
        assert!(map.plan_path_mm(440.0, 0.0).is_empty(), "failure must not look like a path");
        // Off-grid goal is a failure too
        assert!(map.try_plan_path_mm(1.0e6, 0.0).is_none());
        // Sanity: an open goal still plans
        assert!(map.try_plan_path_mm(0.0, 440.0).is_some());
    }

    #[test]
    fn astar_does_not_cut_corners() {
        let mut map = SpatialMap::default();
        const C: usize = GRID_W / 2;
        // Start (C,C), goal (C+1,C+1), obstacles on both orthogonal neighbours of the diagonal
        map.grid[C * GRID_W + (C + 1)] = 90;
        map.grid[(C + 1) * GRID_W + C] = 90;
        let pg = map.plan_grid();
        let cells = map.astar_cells(&pg, (C, C), (C + 1, C + 1)).expect("path around the corner");
        assert!(cells.len() > 2, "must not step straight through the corner");
        assert_eq!(cells[0], (C, C));
        assert_eq!(*cells.last().unwrap(), (C + 1, C + 1));
        for w in cells.windows(2) {
            let (a, b) = (w[0], w[1]);
            assert!(map.grid[b.1 * GRID_W + b.0] <= OCC_THRESH);
            if a.0 != b.0 && a.1 != b.1 {
                assert!(map.grid[a.1 * GRID_W + b.0] <= OCC_THRESH, "cut corner at {:?}->{:?}", a, b);
                assert!(map.grid[b.1 * GRID_W + a.0] <= OCC_THRESH, "cut corner at {:?}->{:?}", a, b);
            }
        }
    }

    #[test]
    fn astar_inflation_keeps_a_cell_of_clearance() {
        let mut map = SpatialMap::default();
        const C: usize = GRID_W / 2;
        for cy in (C - 10)..=(C + 10) {
            map.grid[cy * GRID_W + (C + 5)] = 90;
        }
        let (start, goal) = ((C, C), (C + 10, C));
        let pg = map.plan_grid();
        let cells = map.astar_cells(&pg, start, goal).expect("path around wall");
        for &(cx, cy) in &cells {
            for dy in -1isize..=1 {
                for dx in -1isize..=1 {
                    let x = (cx as isize + dx) as usize;
                    let y = (cy as isize + dy) as usize;
                    assert!(
                        map.grid[y * GRID_W + x] <= OCC_THRESH,
                        "path cell ({}, {}) touches obstacle ({}, {})",
                        cx,
                        cy,
                        x,
                        y
                    );
                }
            }
        }

        // Thinned waypoints keep line of sight: no segment crosses an occupied or inflated cell
        let gx = 10.0 * CELL_MM;
        let path = map.try_plan_path_mm(gx, 0.0).expect("thinned path");
        let mut prev = (0.0f32, 0.0f32);
        for &(px, py) in &path {
            for s in 0..=40 {
                let t = s as f32 / 40.0;
                let (x, y) = (prev.0 + (px - prev.0) * t, prev.1 + (py - prev.1) * t);
                let (cx, cy) = SpatialMap::world_to_cell(x, y).unwrap();
                assert!(!pg.infl[cy * GRID_W + cx], "segment crosses inflated cell ({}, {})", cx, cy);
            }
            prev = (px, py);
        }
        let last = path.last().unwrap();
        assert!((last.0 - gx).abs() < 1.0 && last.1.abs() < 1.0);
    }

    #[test]
    fn frontier_finder_skips_blacklisted_and_prefers_reachable() {
        let mut map = SpatialMap::default();
        const C: usize = GRID_W / 2;
        for cy in (C - 2)..=(C + 8) {
            for cx in (C - 2)..=(C + 8) {
                map.grid[cy * GRID_W + cx] = -40;
            }
        }
        let (fx, fy) = map.find_best_frontier().unwrap();
        let next = map.find_best_frontier_excluding(&[(fx, fy)]);
        if let Some((nx, ny)) = next {
            assert!(((nx - fx).powi(2) + (ny - fy).powi(2)).sqrt() >= FRONTIER_BLACKLIST_RADIUS_MM);
        }
    }

    #[test]
    fn safety_trips_use_the_same_clocks_and_direction_in_simulation_and_on_the_body() {
        let mut map = SpatialMap::default();
        let mut trips = TripRecorder::default();
        let mut t = TelemetryFrame {
            on_charger: true, safety_trip: SafetyTrip::Stall, ..Default::default()
        };
        map.pose.x_mm = 1500.;
        map.last_motion_sign = -1.;
        let clock = 1_000_000;
        assert!(trips.observe(&mut map, &t, 0, clock).is_none());
        t.on_charger = false;
        assert!(trips.observe(&mut map, &t, 0, clock).is_some());
        assert!(trips.observe(&mut map, &t, 1999, clock + 3500).is_none());
        assert_eq!(map.hazards.len(), 1);
        assert_eq!(map.hazards[0].x_mm, 1445.);
        assert_eq!(map.hazards[0].hits, 1);
        assert_eq!(map.hazards[0].last_seen_ms, clock);
        t.safety_trip = SafetyTrip::Cliff;
        t.cliff_mask = 0b11;
        assert!(trips.observe(&mut map, &t, 2000, clock + 4000).is_some());
        assert_eq!(map.hazards.len(), 2);
        assert_eq!(map.hazards[1].x_mm, 1565.);
        assert_eq!(map.keepout_lines.len(), 1);
    }

    #[test]
    fn hazard_not_stamped_near_dock_and_stamped_on_side_of_travel() {
        let mut map = SpatialMap::default();
        let now = 1_000_000_000u64;
        // Right in front of the dock: keep clear
        map.pose.x_mm = 100.0;
        assert!(!map.record_hazard("stall", 55.0, 130.0, now));
        assert!(map.hazards.is_empty());
        assert!(map.grid.iter().all(|&v| v == 0));

        // Far from the dock, reversing: hazard goes behind the robot
        map.pose.x_mm = 1000.0;
        assert!(map.record_hazard("stall", -55.0, 130.0, now));
        assert_eq!(map.hazards.len(), 1);
        assert!(map.hazards[0].x_mm < 1000.0);
        assert!(map.record_hazard("cliff", 65.0, 140.0, now));
        assert!(map.hazards[1].x_mm > 1000.0);

        // Stalls expire after a few hours, cliffs live much longer
        assert_eq!(map.prune_expired_hazards(now + STALL_HAZARD_TTL_MS + 1), 1);
        assert_eq!(map.hazards.len(), 1);
        assert_eq!(map.hazards[0].kind, "cliff");
        assert_eq!(map.prune_expired_hazards(now + CLIFF_HAZARD_TTL_MS + 1), 1);
        assert!(map.hazards.is_empty());
    }

    #[test]
    fn stationary_updates_only_clear_the_occupied_cell() {
        let mut m = SpatialMap::default();
        let idx = |x, y| {
            let (u, v) = SpatialMap::world_to_cell(x, y).unwrap();
            v * GRID_W + u
        };
        m.pose.x_mm = 550.;
        m.pose.y_mm = 275.;
        for _ in 0..2 {
            m.raycast_angle(0., 550., true, -5, 18, 100);
        }
        let leg = idx(1100., 275.);
        assert!(m.grid[leg] > OCC_THRESH);
        m.pose.x_mm = 1155.;
        m.pose.y_mm = 220.;
        let weak = idx(1100., 220.);
        m.grid[weak] = 14;
        let center = idx(1155., 220.);
        let mut expected = m.grid.clone();
        expected[center] = -100;
        for tick in 1..=25 {
            let t = TelemetryFrame {
                timestamp_ms: tick * 50, cliffs: [510; 4], ..Default::default()
            };
            m.update_from_telemetry(&t);
        }
        assert_eq!(m.grid[leg], 36);
        assert_eq!(m.grid[weak], 14);
        assert!(m.grid == expected);
        // A later measured ray may still contradict the old point.
        m.raycast_angle(3. * std::f32::consts::FRAC_PI_4, 300., true, -5, 18, 100);
        assert_eq!(m.grid[leg], 31);
    }

    #[test]
    fn a_single_ray_votes_once_in_each_cell_including_the_endpoint() {
        for (yaw, length) in [(0.0_f32, 221.), (0.73, 277.), (-2.18, 365.)] {
            let mut map = SpatialMap::default();
            map.raycast_angle(yaw, length, true, -5, 18, 100);
            let (x, y) = SpatialMap::world_to_cell(length * yaw.cos(), length * yaw.sin()).unwrap();
            assert_eq!(map.grid[y * GRID_W + x], 18);
            assert!(map.grid.iter().any(|&v| v == -5));
            assert!(map.grid.iter().all(|&v| matches!(v, -5 | 0 | 18)));
        }
    }

    #[test]
    fn missing_or_weak_ranges_do_not_qualify_unknown_floor_or_clear_soft_obstacles() {
        let mut map = SpatialMap::default();
        let index = |mm| {
            let (x, y) = SpatialMap::world_to_cell(mm, 0.).unwrap();
            y * GRID_W + x
        };
        map.grid[index(275.)] = 14;
        map.grid[index(385.)] = 62;
        let mut t = TelemetryFrame { cliffs: [520; 4], ..Default::default() };
        for (raw, signal) in [(0, 0), (36, 1750), (90, 2750), (245, 1800), (1350, 3400)] {
            t.prox.raw_range_mm = raw;
            t.prox.signal_rate_mcps = signal;
            assert_eq!(t.prox.filtered_range_mm(), None);
            for _ in 0..10 {
                t.timestamp_ms += 50;
                map.update_from_telemetry(&t);
            }
        }
        assert!(map.grid[index(0.)] < -5);
        assert_eq!(map.grid[index(165.)], 0);
        assert_eq!(map.grid[index(275.)], 14);
        assert_eq!(map.grid[index(385.)], 62);
        assert_eq!(map.grid[index(495.)], 0);

        t.prox.raw_range_mm = 330;
        t.prox.signal_rate_mcps = 3200;
        for _ in 0..4 {
            t.timestamp_ms += 50;
            map.update_from_telemetry(&t);
        }
        assert!(map.grid[index(165.)] < -5);
        assert!(map.grid[index(275.)] < 14);
        assert!(map.grid[index(330.)] > OCC_THRESH);
        assert_eq!(map.grid[index(385.)], 62);
    }

    #[test]
    fn ramp_sightline_is_neither_a_wall_nor_a_free_corridor() {
        let mut m = SpatialMap::default();
        let mut t = TelemetryFrame { cliffs: [644, 801, 233, 92], ..Default::default() };
        t.prox.raw_range_mm = 97;
        t.prox.signal_rate_mcps = 5700;
        let cell = |x| {
            let (col, row) = SpatialMap::world_to_cell(x, 0.).unwrap();
            row * GRID_W + col
        };
        let index = cell(110.);
        m.grid[index] = 12;
        for i in 1..=10 {
            t.timestamp_ms = i * 50;
            m.integrate_telemetry(&t, true);
        }
        assert_eq!(m.grid[index], 12);
        assert_eq!(t.prox.filtered_range_mm(), Some(97));
        t.prox.signal_rate_mcps = 1300;
        m.integrate_telemetry(&t, true);
        assert_eq!(m.grid[index], 12);
        assert_eq!(m.grid[cell(220.)], 0);

        // The same measurement away from the ramp still marks a hit.
        m.pose.x_mm = 330.;
        t.prox.signal_rate_mcps = 5700;
        m.integrate_telemetry(&t, true);
        assert!(m.grid[cell(440.)] > 0);
        // An actual crossing updates footprint evidence normally.
        m.pose.x_mm = 110.;
        m.integrate_telemetry(&t, true);
        assert!(m.grid[index] < 12);
    }

    #[test]
    fn a_trip_or_ambiguous_cliff_reading_cannot_write_free_space() {
        let mut m = SpatialMap::default();
        let mut t = TelemetryFrame::default();
        t.prox.raw_range_mm = 210;
        t.prox.signal_rate_mcps = 5600;
        for (trip, black, gray) in [
            (SafetyTrip::Stall, 0, 0),
            (SafetyTrip::Cliff, 0, 0),
            (SafetyTrip::None, 1, 0),
            (SafetyTrip::None, 0, 8),
        ] {
            t.safety_trip = trip;
            t.cliff_mask = black;
            t.cliff_gray_mask = gray;
            m.integrate_telemetry(&t, true);
        }
        assert!(m.grid.iter().all(|v| *v == 0));
        assert!(m.breadcrumbs.is_empty());
        t.cliff_gray_mask = 0;
        m.integrate_telemetry(&t, true);
        assert!(m.grid.iter().any(|v| *v > 0));
    }

    #[test]
    fn after_a_snag_track_motion_without_writing_the_floor_or_breadcrumbs() {
        let mut m = SpatialMap::default();
        let mut t = TelemetryFrame::default();
        t.prox.raw_range_mm = 210;
        t.prox.signal_rate_mcps = 5600;
        for i in 1..=20 {
            t.timestamp_ms = i * 100;
            t.encoders[0].pos += 90;
            t.encoders[1].pos -= 90;
            m.integrate_telemetry(&t, false);
        }
        assert!(m.pose.x_mm > 200.);
        assert!(m.breadcrumbs.is_empty());
        assert!(m.grid.iter().all(|v| *v == 0));
    }

    #[test]
    fn picked_up_telemetry_does_not_move_pose_or_carve_map() {
        let mut map = SpatialMap::default();
        let mut t = TelemetryFrame::default();
        t.timestamp_ms = 1000;
        t.prox.raw_range_mm = 300;
        t.prox.signal_rate_mcps = 3000;
        t.safety_trip = SafetyTrip::PickedUp;
        map.update_from_telemetry(&t);
        t.timestamp_ms = 1100;
        t.encoders[0].pos = 400;
        t.encoders[1].pos = -400;
        map.update_from_telemetry(&t);
        assert_eq!(map.pose.x_mm, 0.0);
        assert!(map.grid.iter().all(|&v| v == 0), "map carved while picked up");

        // Set down: the encoder jump accumulated in the air must not be integrated
        t.safety_trip = SafetyTrip::None;
        t.timestamp_ms = 1200;
        map.update_from_telemetry(&t);
        assert_eq!(map.pose.x_mm, 0.0);
        assert!(map.grid.iter().any(|&v| v != 0));
    }

    #[test]
    fn docked_pose_reset_also_corrects_yaw() {
        let mut map = SpatialMap::default();
        map.pose = Pose2D { x_mm: 120.0, y_mm: -60.0, yaw_rad: 0.8 };
        let mut t = TelemetryFrame::default();
        t.on_charger = true;
        for i in 0..40u64 {
            t.timestamp_ms = 1000 + i * 100;
            map.update_from_telemetry(&t);
        }
        assert!(map.pose.x_mm.abs() < 5.0 && map.pose.y_mm.abs() < 5.0);
        assert!(map.pose.yaw_rad.abs() < 0.02, "yaw not pulled to docked heading: {}", map.pose.yaw_rad);
    }

    #[test]
    fn save_load_round_trip_and_corrupt_fallback_to_bak() {
        let dir = std::env::temp_dir().join(format!(
            "vector-brain-map-test-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("spatial_map.json");
        let bak = dir.join("spatial_map.json.bak");

        // Missing file -> default
        assert_eq!(SpatialMap::load(&path).pose.x_mm, 0.0);

        let mut map = SpatialMap::default();
        map.pose.x_mm = 123.0;
        map.grid[5 * GRID_W + 7] = -33;
        map.process_visual_keyframe(&test_fp(), 450, 1000, true);
        map.save(&path);
        assert!(path.exists() && !bak.exists());
        assert!(!dir.join("spatial_map.json.tmp").exists());

        let loaded = SpatialMap::load(&path);
        assert_eq!(loaded.pose.x_mm, 123.0);
        assert_eq!(loaded.grid[5 * GRID_W + 7], -33);
        assert_eq!(loaded.visual_keyframes.len(), 1);
        assert_eq!(loaded.format_version, MAP_FORMAT_VERSION);

        // Second save keeps the previous good file as .bak
        map.pose.x_mm = 456.0;
        map.save(&path);
        assert!(bak.exists());
        assert_eq!(SpatialMap::load(&path).pose.x_mm, 456.0);

        // Corrupt main file -> falls back to .bak and moves the corrupt file aside
        std::fs::write(&path, b"{ this is not json").unwrap();
        let restored = SpatialMap::load(&path);
        assert_eq!(restored.pose.x_mm, 123.0);
        assert!(!path.exists(), "corrupt file must be renamed aside");
        let aside = std::fs::read_dir(&dir)
            .unwrap()
            .filter_map(|e| e.ok())
            .filter(|e| e.file_name().to_string_lossy().contains(".corrupt-"))
            .count();
        assert_eq!(aside, 1);

        // Both unreadable -> default map, nothing panics
        std::fs::write(&path, b"garbage").unwrap();
        std::fs::write(&bak, b"garbage").unwrap();
        assert_eq!(SpatialMap::load(&path).pose.x_mm, 0.0);
        assert!(!path.exists());

        // Old files without a format version still load
        let mut v = serde_json::to_value(&map).unwrap();
        v.as_object_mut().unwrap().remove("format_version");
        std::fs::write(&path, serde_json::to_string(&v).unwrap()).unwrap();
        let old = SpatialMap::load(&path);
        assert_eq!(old.pose.x_mm, 456.0);
        assert_eq!(old.format_version, MAP_FORMAT_VERSION);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_clear_endpoint_cannot_hide_a_barrier_between_samples() {
        let mut m = SpatialMap::default();
        m.pose.x_mm = 1000.;
        m.pose.y_mm = 0.;
        m.pose.yaw_rad = 0.;
        m.add_keepout_line("edge".into(), 1030., -300., 1030., 300., 80., false);
        assert!(!m.is_in_hazard(1130., 0.));
        assert!(m.hazard_ahead(130.));
        m.pose.yaw_rad = std::f32::consts::PI;
        assert!(!m.hazard_ahead(130.));
        m.pose.yaw_rad = 0.;
        m.pose.x_mm = 880.;
        assert!(m.hazard_ahead(300.));
        m.pose.x_mm = 965.;
        m.pose.y_mm = 370.;
        assert!(!m.is_in_hazard(965., 370.) && !m.is_in_hazard(1095., 370.));
        assert!(m.hazard_ahead(130.));
        m.pose.y_mm = 385.;
        assert!(!m.hazard_ahead(130.));
    }

    #[test]
    fn a_fresh_stall_allows_an_exit_but_no_shortcut_through_its_center() {
        let mut m = SpatialMap::default();
        m.pose.x_mm = 1200.;
        m.pose.yaw_rad = 0.;
        assert!(m.record_hazard("stall", 55., 130., 1));
        assert!(m.hazard_ahead(130.));
        assert!(m.hazard_ahead(240.));
        m.pose.yaw_rad = std::f32::consts::PI;
        assert!(m.hazard_ahead(55.));
        assert!(!m.hazard_ahead(130.));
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

    #[test]
    fn pre_dock_staging_and_charger_template_dedup() {
        let mut map = SpatialMap::default();
        map.charger_pose = Pose2D { x_mm: 100.0, y_mm: -50.0, yaw_rad: 0.0 };
        let (sx, sy) = map.pre_dock_staging_mm(260.0);
        assert!((sx - 360.0).abs() < 1e-2);
        assert!((sy - -50.0).abs() < 1e-2);

        let fp = VisualFingerprint {
            patch: (0..192).map(|i| ((i % 7) as i8 - 3) * 30).collect(),
            color_hist: [10, 40, 80, 30, 15, 50, 70, 20, 20, 35, 65, 25],
        };
        map.save_charger_template(fp.clone());
        map.save_charger_template(fp.clone());
        assert_eq!(map.charger_keyframes.len(), 1, "identical dock templates should deduplicate");
    }

    #[test]
    fn monocular_vision_never_creates_hard_walls_and_home_planner_uses_fallbacks() {
        let mut map = SpatialMap::default();
        // Repeatedly project noisy monocular rays -> must stay capped below OCC_THRESH (20)
        let rays = [Some(300.0f32); 16];
        for _ in 0..20 {
            map.project_vision_obstacles(&rays);
        }
        assert!(
            map.grid.iter().all(|&v| v <= OCC_THRESH),
            "monocular vision must never create hard walls > OCC_THRESH"
        );

        // Enclose charger + 460mm staging point with soft speckles (40) and no breadcrumbs -> relaxed A* kicks in!
        const C: usize = GRID_W / 2;
        map.pose = Pose2D { x_mm: -750.0, y_mm: -750.0, yaw_rad: 0.5 };
        map.breadcrumbs.clear();
        for cy in (C - 6)..=(C + 6) {
            for cx in (C - 6)..=(C + 12) {
                map.grid[cy * GRID_W + cx] = 40;
            }
        }
        let (path, strategy) = map.plan_home_path_mm();
        assert!(!path.is_empty(), "home planner must produce a relaxed fallback route");
        assert_eq!(strategy, "astar_relaxed");

        // Enclose with hard walls (90) and supply driven breadcrumbs -> topological breadcrumbs kick in!
        map.breadcrumbs = vec![(0.0, 0.0), (-250.0, -250.0), (-500.0, -500.0), (-750.0, -750.0)];
        for cy in (C - 6)..=(C + 6) {
            for cx in (C - 6)..=(C + 12) {
                map.grid[cy * GRID_W + cx] = 90;
            }
        }
        let (path_bc, strategy_bc) = map.plan_home_path_mm();
        assert!(!path_bc.is_empty(), "breadcrumb fallback must return a route home");
        assert_eq!(strategy_bc, "breadcrumbs");

        // Auto-learned cliff barriers must never be stamped over the charger dock
        map.pose = Pose2D { x_mm: -50.0, y_mm: 0.0, yaw_rad: 0.0 };
        assert!(map.stamp_cliff_barrier_ahead(50.0, 120.0).is_none());
    }

    #[test]
    fn bmi160_ccw_pivot_increases_yaw() {
        // Real captured Vector 2.0 CCW pivot (left=-0.50, right=+0.50):
        // left encoder decreases, right encoder decreases (inverted HAL -> right moves forward),
        // and BMI160 gyro points along accel (-X/-Z) -> yaw_rad MUST increase (+CCW)!
        let mut map = SpatialMap::default();
        let mut t0 = TelemetryFrame::default();
        t0.timestamp_ms = 1000;
        t0.encoders[0].pos = -295551;
        t0.encoders[1].pos = 263317;
        t0.imu.accel_g = [-0.91, -0.03, -0.37];
        map.update_from_telemetry(&t0);

        let mut t1 = t0.clone();
        t1.timestamp_ms = 1180;
        t1.encoders[0].pos = -295678;
        t1.encoders[1].pos = 263199;
        t1.imu.gyro_dps = [-97.4, 13.8, -46.8];
        t1.imu.accel_g = [-0.86, -0.04, -0.42];
        map.update_from_telemetry(&t1);

        let yaw_deg = map.pose.yaw_rad.to_degrees();
        assert!(
            yaw_deg > 12.0 && yaw_deg < 35.0,
            "CCW pivot must produce positive yaw (+15..25 deg in 180ms), got {:.2} deg",
            yaw_deg
        );
    }

    #[test]
    fn macro_frontier_prefers_distant_wide_corridor_over_nearby_small_pocket() {
        let mut map = SpatialMap::default();
        const C: usize = GRID_W / 2;
        // Carve an explored hallway from x=-440..+1760mm, y=-275..+275mm,
        // walled on top, bottom, and left EXCEPT a tiny 3-cell pocket behind Vector,
        // while the far right end is a wide 11-cell open corridor 1.7m ahead!
        for cy in (C - 6)..=(C + 6) {
            for cx in (C - 8)..=(C + 32) {
                let wall = cy == C - 6 || cy == C + 6 || (cx == C - 8 && !((C - 1)..=(C + 1)).contains(&cy));
                map.grid[cy * GRID_W + cx] = if wall { 80 } else { -40 };
            }
        }
        map.pose = Pose2D { x_mm: 0.0, y_mm: 0.0, yaw_rad: 0.0 };

        let pick = map.find_best_frontier_detailed(&[]).expect("expected macro frontier");
        assert_eq!(pick.phase, ExplorePhase::Macro);
        assert!(
            pick.x_mm > 1200.0,
            "breadth-first Macro phase must pick distant wide corridor, got ({:.0}, {:.0}) [{} cells]",
            pick.x_mm, pick.y_mm, pick.cells
        );
    }

    #[test]
    fn frontier_finder_falls_back_to_fill_in_when_no_macro_frontiers_remain() {
        let mut map = SpatialMap::default();
        const C: usize = GRID_W / 2;
        // Fully walled room except one small 4-cell gap (2 interior non-wall-adjacent frontier cells)
        for cy in (C - 4)..=(C + 4) {
            for cx in (C - 8)..=(C + 8) {
                let on_border = cy == C - 4 || cy == C + 4 || cx == C - 8 || cx == C + 8;
                let pocket = cx == C - 8 && ((C - 2)..=(C + 1)).contains(&cy);
                map.grid[cy * GRID_W + cx] = if on_border && !pocket { 80 } else { -40 };
            }
        }
        map.pose = Pose2D { x_mm: 150.0, y_mm: 0.0, yaw_rad: 0.0 };

        let pick = map.find_best_frontier_detailed(&[]).expect("expected fill-in frontier");
        assert_eq!(pick.phase, ExplorePhase::FillIn);
        assert!(pick.x_mm < -200.0, "Fill-In phase should clean up remaining small pocket, got ({:.0}, {:.0})", pick.x_mm, pick.y_mm);
    }
}
