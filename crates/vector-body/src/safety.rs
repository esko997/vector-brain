use crate::spine::SpineSnapshot;
use serde::{Deserialize, Serialize};
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};
use vector_proto::{CliffCalibStage, ImuSample, SafetyTrip};

const SAFETY_CONFIG_PATH: &str = "/data/dev/safety.json";

/// Floor/caps for cliff thresholds; also applied to remotely supplied and persisted values so a
/// bad `SetSafetyConfig` (e.g. zeros) can never disable cliff stops.
const CLIFF_THRESHOLD_MIN: u16 = 15;
const CLIFF_THRESHOLD_MAX: u16 = 95;
/// Cap once a two-point Air calibration exists.
const CLIFF_THRESHOLD_MAX_AIR_CALIBRATED: u16 = 115;
const LOW_BATTERY_VOLTS_MIN: f32 = 3.4;
const LOW_BATTERY_VOLTS_MAX: f32 = 4.0;
const LOW_BATTERY_VOLTS_DEFAULT: f32 = 3.65;

/// Spine sensor data older than this is treated as invalid (motors forced to zero).
const SENSOR_STALE_AFTER: Duration = Duration::from_millis(100);
/// Consecutive failed IMU reads before the IMU is considered faulted (motors forced to zero).
const IMU_FAULT_AFTER_FAILURES: u8 = 10;
/// |accel| at or below this (g) from a successful read counts as free-fall...
const FREEFALL_ACCEL_G: f32 = 0.1;
/// ...once seen on this many consecutive successful reads (rejects a single glitched sample).
const FREEFALL_FRAMES: u8 = 3;

fn default_air_baseline() -> [u16; 4] {
    // Typical Vector 2.0 open mid-air IR cliff readings [FL, FR, BL, BR]
    [45, 65, 38, 25]
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SafetyConfig {
    /// Per-sensor cliff thresholds [FL, FR, BL, BR]; reading below threshold triggers cliff stop
    pub cliff_thresholds: [u16; 4],
    /// Baseline dark-floor readings recorded during calibration
    pub cliff_baseline: [u16; 4],
    /// Baseline open mid-air readings recorded during two-point Air calibration
    #[serde(default = "default_air_baseline")]
    pub cliff_air: [u16; 4],
    #[serde(default)]
    pub air_calibrated: bool,
    pub low_battery_volts: f32,
    pub max_body_temp_c: i16,
    pub quiet_mode: bool,
}

impl Default for SafetyConfig {
    fn default() -> Self {
        Self {
            // Vector 2.0 real mid-air cliff readings are ~19..79; dark wood floors are 130..310+.
            // Conservative air-drop defaults prevent false trips on dark hardwood seams while stopping on real edges.
            cliff_thresholds: [60, 75, 55, 45],
            cliff_baseline: [240, 240, 240, 240],
            cliff_air: default_air_baseline(),
            air_calibrated: false,
            low_battery_volts: LOW_BATTERY_VOLTS_DEFAULT,
            max_body_temp_c: 62,
            quiet_mode: false,
        }
    }
}

impl SafetyConfig {
    pub fn load() -> Self {
        Self::load_from(Path::new(SAFETY_CONFIG_PATH))
    }

    fn load_from(path: &Path) -> Self {
        if path.exists() {
            if let Ok(text) = fs::read_to_string(path) {
                if let Ok(mut cfg) = serde_json::from_str::<Self>(&text) {
                    // Clamp legacy over-high thresholds and any out-of-range persisted values
                    cfg.sanitize();
                    return cfg;
                }
            }
        }
        Self::default()
    }

    fn threshold_cap(&self) -> u16 {
        if self.air_calibrated {
            CLIFF_THRESHOLD_MAX_AIR_CALIBRATED
        } else {
            CLIFF_THRESHOLD_MAX
        }
    }

    /// Clamp all remotely settable / persisted values into their safe ranges.
    pub fn sanitize(&mut self) {
        let cap = self.threshold_cap();
        for t in &mut self.cliff_thresholds {
            *t = (*t).clamp(CLIFF_THRESHOLD_MIN, cap);
        }
        self.low_battery_volts = if self.low_battery_volts.is_finite() {
            self.low_battery_volts
                .clamp(LOW_BATTERY_VOLTS_MIN, LOW_BATTERY_VOLTS_MAX)
        } else {
            LOW_BATTERY_VOLTS_DEFAULT
        };
    }

    /// Apply a (remote) partial config update; every value is clamped before use.
    pub fn apply_update(
        &mut self,
        cliff_thresholds: Option<[u16; 4]>,
        quiet_mode: Option<bool>,
        low_battery_volts: Option<f32>,
    ) {
        if let Some(t) = cliff_thresholds {
            self.cliff_thresholds = t;
        }
        if let Some(q) = quiet_mode {
            self.quiet_mode = q;
        }
        if let Some(v) = low_battery_volts {
            self.low_battery_volts = v;
        }
        self.sanitize();
    }

    pub fn save(&self) {
        if let Err(e) = self.save_to(Path::new(SAFETY_CONFIG_PATH)) {
            eprintln!("[safety] Failed to save {}: {}", SAFETY_CONFIG_PATH, e);
        }
    }

    /// Atomic save: write a temp file in the same directory, fsync, then rename over the target.
    fn save_to(&self, path: &Path) -> std::io::Result<()> {
        let json = serde_json::to_string_pretty(self)
            .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?;
        let mut tmp_name = path.as_os_str().to_os_string();
        tmp_name.push(".tmp");
        let tmp = PathBuf::from(tmp_name);
        let res = (|| -> std::io::Result<()> {
            let mut f = fs::File::create(&tmp)?;
            f.write_all(json.as_bytes())?;
            f.sync_all()?;
            fs::rename(&tmp, path)
        })();
        if res.is_err() {
            let _ = fs::remove_file(&tmp);
        }
        res
    }

    /// Compute optimal per-sensor thresholds from two-point (air, dark_floor) baselines.
    /// Places threshold at air + 35% of gap, capped at air + 55 and hard ceiling 115 so bright wood
    /// never pushes thresholds into adjacent dark wood grain while pitch-black rugs still stay safe.
    pub fn recompute_thresholds(&mut self) -> [u16; 4] {
        let mut thresh = [0u16; 4];
        let hard_cap = self.threshold_cap();
        for i in 0..4 {
            let air = self.cliff_air[i].min(95);
            let floor = self.cliff_baseline[i];
            if floor > air.saturating_add(24) {
                let gap = floor - air;
                let mid = air.saturating_add(((gap as f32) * 0.35).round() as u16);
                let upper = air
                    .saturating_add(55)
                    .min(floor.saturating_sub(18))
                    .min(hard_cap);
                let lower = air.saturating_add(10).min(upper);
                thresh[i] = mid.clamp(lower, upper);
            } else {
                // Dark floor very close to air or uncalibrated: stay safely just above air
                thresh[i] = air.saturating_add(12).clamp(15, hard_cap);
            }
        }
        self.cliff_thresholds = thresh;
        thresh
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct MotorRequest {
    pub left: f32,
    pub right: f32,
    pub lift: f32,
    pub head: f32,
}

pub struct SafetyGuardian {
    pub config: SafetyConfig,
    motor_req: MotorRequest,
    motor_deadline: Instant,
    last_brain_rx: Instant,
    stall_since: Option<Instant>,
    stall_anchor_enc: [i32; 2],
    stall_cmd_dir: (i8, i8),
    pub last_trip: SafetyTrip,
    pub last_trip_detail: String,
    pub cliff_mask: u8,
    /// Sensors currently in the uncertain gray zone [thresh..thresh+38] (used for single-sensor probe)
    pub cliff_gray_mask: u8,
    cliff_debounce: [u8; 4],
    /// 16-frame rolling cliff history (~250ms @ 60Hz) for clean Air/DarkFloor calibration & sudden-drop detection
    cliff_hist: [[u16; 4]; 16],
    cliff_hist_idx: usize,
    cliff_hist_filled: usize,
    /// Adaptive running EMA of known-good flat floor readings while driving
    floor_ema: [f32; 4],
    /// Head pitch baseline & stationary counter for BMI160 nose-drop cliff veto
    pitch_ema: Option<f32>,
    head_quiet_frames: u16,
    nose_drop_frames: u8,
    last_head_enc: Option<i32>,
    imu_fail_count: u8,
    freefall_count: u8,
    touch_baseline: f32,
    touch_active: bool,
    touch_held_ticks: u32,
}

impl SafetyGuardian {
    pub fn new() -> Self {
        Self::with_config(SafetyConfig::load())
    }

    fn with_config(config: SafetyConfig) -> Self {
        let now = Instant::now();
        let floor_ema = config.cliff_baseline.map(|v| v as f32);
        Self {
            config,
            motor_req: MotorRequest::default(),
            motor_deadline: now,
            last_brain_rx: now,
            stall_since: None,
            stall_anchor_enc: [0; 2],
            stall_cmd_dir: (0, 0),
            last_trip: SafetyTrip::None,
            last_trip_detail: String::new(),
            cliff_mask: 0,
            cliff_gray_mask: 0,
            cliff_debounce: [0; 4],
            cliff_hist: [[0; 4]; 16],
            cliff_hist_idx: 0,
            cliff_hist_filled: 0,
            floor_ema,
            pitch_ema: None,
            head_quiet_frames: 0,
            nose_drop_frames: 0,
            last_head_enc: None,
            imu_fail_count: 0,
            freefall_count: 0,
            touch_baseline: 0.0,
            touch_active: false,
            touch_held_ticks: 0,
        }
    }

    pub fn set_motor_request(&mut self, req: MotorRequest, ttl_ms: u32) {
        self.motor_req = req;
        let clamped_ttl = ttl_ms.clamp(50, 2500) as u64;
        self.motor_deadline = Instant::now() + Duration::from_millis(clamped_ttl);
    }

    pub fn emergency_stop(&mut self) {
        self.motor_req = MotorRequest::default();
        self.motor_deadline = Instant::now();
    }

    pub fn mark_brain_activity(&mut self) {
        self.last_brain_rx = Instant::now();
    }

    pub fn brain_offline_secs(&self) -> f32 {
        self.last_brain_rx.elapsed().as_secs_f32()
    }

    /// Guided two-point calibration (Air or DarkFloor) using the rolling 16-frame history window.
    /// Returns `(thresholds, dark_floor_baseline, air_baseline)`.
    pub fn calibrate_cliffs_stage(
        &mut self,
        stage: CliffCalibStage,
        current_cliffs: [u16; 4],
    ) -> ([u16; 4], [u16; 4], [u16; 4]) {
        let n = self.cliff_hist_filled.max(1);
        let mut sampled = current_cliffs;
        if self.cliff_hist_filled >= 3 {
            for s in 0..4 {
                let mut vals: Vec<u16> = (0..n).map(|k| self.cliff_hist[k][s]).collect();
                vals.sort_unstable();
                sampled[s] = match stage {
                    // For mid-air, take the 90th percentile (upper envelope of air noise)
                    CliffCalibStage::Air => vals[(n * 9 / 10).min(n - 1)],
                    // For darkest floor, take the 10th percentile (lower envelope of floor texture)
                    CliffCalibStage::DarkFloor => vals[(n / 10).min(n - 1)],
                };
            }
        }

        match stage {
            CliffCalibStage::Air => {
                self.config.cliff_air = sampled.map(|v| v.clamp(5, 95));
                self.config.air_calibrated = true;
            }
            CliffCalibStage::DarkFloor => {
                self.config.cliff_baseline = sampled;
                self.floor_ema = sampled.map(|v| v as f32);
            }
        }
        let thresh = self.config.recompute_thresholds();
        self.config.save();
        (thresh, self.config.cliff_baseline, self.config.cliff_air)
    }

    /// Adaptive capacitive touch detection (tracks slow drift, fires on a touch-sized rise).
    ///
    /// Measured on the back strip of a Vector 2.0 (2026-12-29): resting noise is about one count,
    /// a finger tap raises the reading by 8 to 15 counts. So a touch starts at +6 and ends at +3.
    /// A rise that lasts longer than `TOUCH_STUCK_TICKS` is a new resting level (for example
    /// after settling on the charger), not a hand, and becomes the baseline.
    pub fn is_touched(&mut self, touch_raw: u16) -> bool {
        const TOUCH_ON: f32 = 6.0;
        const TOUCH_OFF: f32 = 3.0;
        const TOUCH_STUCK_TICKS: u32 = 1200;
        let v = touch_raw as f32;
        if touch_raw == 0 {
            // No reading from the body board yet
            self.touch_active = false;
            return false;
        }
        if self.touch_baseline <= 1.0 {
            self.touch_baseline = v;
            return false;
        }
        let delta = v - self.touch_baseline;
        if self.touch_active {
            self.touch_held_ticks += 1;
            if delta < TOUCH_OFF {
                self.touch_active = false;
            } else if self.touch_held_ticks > TOUCH_STUCK_TICKS {
                self.touch_baseline = v;
                self.touch_active = false;
            }
        } else if delta >= TOUCH_ON {
            self.touch_active = true;
            self.touch_held_ticks = 0;
        } else if delta < TOUCH_OFF {
            self.touch_baseline = self.touch_baseline * 0.992 + v * 0.008;
        } else {
            // Between the two levels: drift slowly so a small step cannot pin the baseline
            self.touch_baseline = self.touch_baseline * 0.999 + v * 0.001;
        }
        self.touch_active
    }

    /// Evaluate all local <20ms safety reflexes and return safe motor outputs.
    /// `imu` is `None` when this tick's IMU read failed.
    pub fn evaluate(
        &mut self,
        spine: &SpineSnapshot,
        imu: Option<&ImuSample>,
        now: Instant,
    ) -> (MotorRequest, SafetyTrip) {
        // 0. Stale / missing Spine data: nothing below can be trusted, so stop everything.
        //    (Reported as LinkTimeout: the closest existing trip, here meaning the body-board link.)
        if !spine.is_fresh(now, SENSOR_STALE_AFTER) {
            self.stall_since = None;
            self.last_trip = SafetyTrip::LinkTimeout;
            self.last_trip_detail = match spine.rx_at {
                Some(t) => format!(
                    "spine sensor data stale ({} ms)",
                    now.saturating_duration_since(t).as_millis()
                ),
                None => "no spine sensor data".to_string(),
            };
            return (MotorRequest::default(), SafetyTrip::LinkTimeout);
        }

        let mut out = if now <= self.motor_deadline {
            self.motor_req
        } else {
            MotorRequest::default()
        };

        let mut trip = SafetyTrip::None;
        let mut detail = String::new();

        // Push current cliff readings into rolling 16-frame history
        let prev3_idx = (self.cliff_hist_idx + 16 - 3) % 16;
        let prev3 = if self.cliff_hist_filled >= 3 {
            self.cliff_hist[prev3_idx]
        } else {
            spine.cliffs
        };
        self.cliff_hist[self.cliff_hist_idx] = spine.cliffs;
        self.cliff_hist_idx = (self.cliff_hist_idx + 1) % 16;
        self.cliff_hist_filled = (self.cliff_hist_filled + 1).min(16);

        // 1. Thermal protection
        if spine.body_temp_c > self.config.max_body_temp_c {
            out = MotorRequest::default();
            trip = SafetyTrip::Thermal;
            detail = format!("body_temp={}C > {}C", spine.body_temp_c, self.config.max_body_temp_c);
        }

        // 2. Adaptive cliff evaluation:
        //    - Raw below threshold
        //    - Sudden-drop fast path: sharp drop (>= 150 in 48ms) landing near air (<= thresh + 22)
        //    - Multi-sensor instant halt (2+ sensors below threshold -> 0 debounce delay!)
        //    - Single-sensor 2-frame (~32ms) debounce to reject 1-frame grain glints
        //    - Gray-zone bitmask [thresh..thresh+38] reported to brain for single-sensor creep-and-verify
        let mut raw_below = 0u8;
        let mut sudden_drop = 0u8;
        let mut gray_mask = 0u8;

        for i in 0..4 {
            let cur = spine.cliffs[i];
            let th = self.config.cliff_thresholds[i];
            let drop_48ms = prev3[i].saturating_sub(cur);
            let drop_from_ema = (self.floor_ema[i] as u16).saturating_sub(cur);

            if cur < th {
                raw_below |= 1 << i;
                self.cliff_debounce[i] = self.cliff_debounce[i].saturating_add(1).min(10);
            } else if drop_48ms >= 150 && drop_from_ema >= 130 && cur <= th.saturating_add(22) {
                // Sharp step drop off an edge landing right above threshold -> treat as instant cliff!
                sudden_drop |= 1 << i;
                self.cliff_debounce[i] = 2;
            } else {
                self.cliff_debounce[i] = 0;
                if cur < th.saturating_add(38) {
                    gray_mask |= 1 << i;
                }
            }
        }

        // Multi-sensor instant halt: if 2+ sensors drop below threshold simultaneously, skip debounce!
        let multi_instant = raw_below.count_ones() >= 2;
        let mut mask = sudden_drop;
        for i in 0..4 {
            if self.cliff_debounce[i] >= 2 || (multi_instant && (raw_below & (1 << i)) != 0) {
                mask |= 1 << i;
            }
        }
        self.cliff_mask = mask;
        self.cliff_gray_mask = gray_mask & !mask;

        // Slowly adapt running flat-floor EMA when wheels are moving safely on clear floor
        let wheels_moving = out.left.abs().max(out.right.abs()) > 0.15;
        if wheels_moving && mask == 0 && gray_mask == 0 {
            for i in 0..4 {
                let c = spine.cliffs[i] as f32;
                if c > (self.config.cliff_thresholds[i] as f32 + 45.0) {
                    self.floor_ema[i] = self.floor_ema[i] * 0.985 + c * 0.015;
                }
            }
        }

        // 3. BMI160 IMU pitch-drop hard veto (detects nose tipping down over a stair/ledge!)
        let accel_mag = imu.map(|s| {
            (s.accel_g[0].powi(2) + s.accel_g[1].powi(2) + s.accel_g[2].powi(2)).sqrt()
        });
        match accel_mag {
            Some(a) => {
                self.imu_fail_count = 0;
                // Sustained near-zero |a| from a good read is true free-fall (or a dead sensor): either way stop.
                if a <= FREEFALL_ACCEL_G {
                    self.freefall_count = self.freefall_count.saturating_add(1);
                } else {
                    self.freefall_count = 0;
                }
            }
            None => {
                self.imu_fail_count = self.imu_fail_count.saturating_add(1);
            }
        }
        let imu_fault = self.imu_fail_count >= IMU_FAULT_AFTER_FAILURES;
        let freefall = self.freefall_count >= FREEFALL_FRAMES;
        let head_enc = spine.encoders[3].pos;
        let head_delta = self.last_head_enc.map(|p| (head_enc - p).abs()).unwrap_or(0);
        self.last_head_enc = Some(head_enc);
        if out.head.abs() > 0.05 || head_delta > 2 {
            self.head_quiet_frames = 0;
            self.pitch_ema = None;
        } else {
            self.head_quiet_frames = self.head_quiet_frames.saturating_add(1).min(1000);
        }

        let on_charger = (spine.battery_flags & 0x1) != 0 || spine.charger_volts > 3.5;
        let mut imu_nose_drop = false;
        let mut pitch_drop_deg = 0.0f32;
        if let (Some(imu), Some(accel_mag)) = (imu, accel_mag) {
            if !on_charger && accel_mag > 0.65 && accel_mag < 1.45 && self.head_quiet_frames >= 10 {
                // Level head: accel_g[0] ≈ -1g, accel_g[2] ≈ 0; nose dipping down makes pitch more negative.
                // Note: forward wheel acceleration alone can tilt the raw accelerometer 10-22° briefly on
                // flat hardwood, so we require EITHER corroborating front IR cliff weakness (low or sharp
                // drop from floor_ema) OR an extreme sustained (>28° for >=4 frames) physical ledge tip!
                let pitch_rad = imu.accel_g[2].atan2((-imu.accel_g[0]).max(0.1));
                match self.pitch_ema {
                    None => self.pitch_ema = Some(pitch_rad),
                    Some(base) => {
                        let delta_rad = pitch_rad - base;
                        pitch_drop_deg = (-delta_rad).to_degrees();
                        let net_fwd = out.left + out.right;
                        // Require an actual low front IR reading (near mid-air threshold, NEVER a
                        // wood-plank / black charger ramp reading of 120-140!) to corroborate a 5° pitch tilt.
                        let front_low = spine.cliffs[0]
                            < self.config.cliff_thresholds[0].saturating_add(25)
                            || spine.cliffs[1]
                                < self.config.cliff_thresholds[1].saturating_add(25);
                        if net_fwd > 0.10 && pitch_drop_deg > 28.0 {
                            self.nose_drop_frames = self.nose_drop_frames.saturating_add(1).min(20);
                        } else {
                            self.nose_drop_frames = 0;
                        }
                        if net_fwd > 0.10
                            && ((pitch_drop_deg > 5.2 && front_low) || self.nose_drop_frames >= 4)
                        {
                            imu_nose_drop = true;
                        } else if delta_rad.abs() < 0.07 {
                            self.pitch_ema = Some(base * 0.94 + pitch_rad * 0.06);
                        }
                    }
                }
            } else {
                self.nose_drop_frames = 0;
            }
        } else {
            self.nose_drop_frames = 0;
        }

        // 4. Pickup / severe tilt detection from IMU accel + all-4-cliff drop
        let all_cliffs_open = mask == 0b1111;
        let shock_or_tilt =
            matches!(accel_mag, Some(a) if a > FREEFALL_ACCEL_G && (a < 0.55 || a > 1.75));
        if imu_fault {
            // No pickup/tilt protection without the IMU: stop all motors.
            // (Reported as PickedUp: the closest existing trip variant.)
            out = MotorRequest::default();
            trip = SafetyTrip::PickedUp;
            detail = format!("imu fault: {} consecutive read failures", self.imu_fail_count);
        } else if all_cliffs_open || shock_or_tilt || freefall {
            out.left = 0.0;
            out.right = 0.0;
            trip = SafetyTrip::PickedUp;
            detail = match accel_mag {
                Some(a) => format!("picked_up cliffs={:?} |a|={:.2}g", spine.cliffs, a),
                None => format!("picked_up cliffs={:?} |a|=n/a", spine.cliffs),
            };
        } else if imu_nose_drop {
            out.left = 0.0;
            out.right = 0.0;
            self.cliff_mask |= 0b0011;
            trip = SafetyTrip::Cliff;
            detail = format!(
                "imu nose-drop veto {:.1}deg cliffs={:?}",
                pitch_drop_deg, spine.cliffs
            );
        } else {
            // Directional cliff blocking:
            // - Front cliffs (FL=bit0, FR=bit1) block NET FORWARD drive, but ALLOW reversing and pivoting!
            // - Rear cliffs (BL=bit2, BR=bit3) block NET REVERSE drive, but ALLOW pulling forward and pivoting!
            let front_cliff = (mask & 0b0011) != 0;
            let back_cliff = (mask & 0b1100) != 0;
            let net_fwd = out.left + out.right;

            if front_cliff && net_fwd > 0.05 {
                out.left = 0.0;
                out.right = 0.0;
                trip = SafetyTrip::Cliff;
                detail = if sudden_drop != 0 {
                    format!("sudden front cliff drop {:?}", spine.cliffs)
                } else {
                    format!("front cliff {:?} (mask=0b{:04b})", spine.cliffs, mask)
                };
            } else if back_cliff && net_fwd < -0.05 {
                out.left = 0.0;
                out.right = 0.0;
                trip = SafetyTrip::Cliff;
                detail = format!("rear cliff {:?} (mask=0b{:04b})", spine.cliffs, mask);
            }
        }

        // 5. Wheel stall protection: anchor encoder position when wheel motion begins,
        //    only trip if wheels fail to advance >= 8 ticks over 1100 ms.
        //    Crucially, changing wheel command direction (e.g. reversing or pivoting to escape
        //    an obstacle) immediately clears the stall latch so recovery can never deadlock!
        let wheels_cmd = out.left.abs().max(out.right.abs()) > 0.30;
        let cur_enc = [spine.encoders[0].pos, spine.encoders[1].pos];
        let cmd_dir = (
            if out.left > 0.15 { 1 } else if out.left < -0.15 { -1 } else { 0 },
            if out.right > 0.15 { 1 } else if out.right < -0.15 { -1 } else { 0 },
        );

        if wheels_cmd {
            if cmd_dir != self.stall_cmd_dir {
                self.stall_since = Some(now);
                self.stall_anchor_enc = cur_enc;
                self.stall_cmd_dir = cmd_dir;
            }
            match self.stall_since {
                None => {
                    self.stall_since = Some(now);
                    self.stall_anchor_enc = cur_enc;
                    self.stall_cmd_dir = cmd_dir;
                }
                Some(since) => {
                    let moved = (cur_enc[0] - self.stall_anchor_enc[0]).abs() >= 8
                        || (cur_enc[1] - self.stall_anchor_enc[1]).abs() >= 8;
                    if moved {
                        self.stall_since = Some(now);
                        self.stall_anchor_enc = cur_enc;
                    } else if now.duration_since(since) > Duration::from_millis(1100) {
                        out.left = 0.0;
                        out.right = 0.0;
                        trip = SafetyTrip::Stall;
                        detail = format!(
                            "wheel stall timeout (enc={:?}, tx={} nack={})",
                            cur_enc, spine.tx_frames, spine.nack_count
                        );
                    }
                }
            }
        } else {
            self.stall_since = None;
            self.stall_cmd_dir = (0, 0);
        }

        // 6. Low-battery advisory (still allows controlled docking!)
        let on_charger = spine.charger_volts > 4.0;
        if trip == SafetyTrip::None
            && !on_charger
            && spine.battery_volts > 2.5
            && spine.battery_volts <= self.config.low_battery_volts
        {
            trip = SafetyTrip::LowBattery;
            detail = format!("battery {:.2}V <= {:.2}V", spine.battery_volts, self.config.low_battery_volts);
        }

        // 7. LAN-drop advisory (>30s without brain heartbeat)
        if trip == SafetyTrip::None && self.brain_offline_secs() > 30.0 {
            trip = SafetyTrip::LinkTimeout;
            detail = "brain link offline >30s".to_string();
        }

        self.last_trip = trip;
        self.last_trip_detail = detail;
        (out, trip)
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_light_finger_tap_counts_as_a_touch() {
        let mut g = SafetyGuardian::new();
        for _ in 0..200 {
            assert!(!g.is_touched(665));
        }
        // Recorded tap: 665 665 666 670 674 678 676 672 668 666 665
        let tap = [666u16, 670, 674, 678, 676, 672, 668, 666, 665];
        let seen: Vec<bool> = tap.iter().map(|&v| g.is_touched(v)).collect();
        assert!(seen.iter().any(|&t| t), "tap not seen: {:?}", seen);
        assert!(!seen[0] && !seen[tap.len() - 1]);
        for _ in 0..50 {
            assert!(!g.is_touched(665));
        }
    }

    #[test]
    fn a_lasting_step_becomes_the_new_resting_level() {
        let mut g = SafetyGuardian::new();
        for _ in 0..200 {
            g.is_touched(665);
        }
        assert!((0..100).any(|_| g.is_touched(700)));
        for _ in 0..1300 {
            g.is_touched(700);
        }
        assert!(!g.is_touched(700));
        assert!(!g.is_touched(701));
        // A missing reading is never a touch
        assert!(!g.is_touched(0));
    }

    use super::*;

    const LEVEL: ImuSample = ImuSample {
        gyro_dps: [0.0; 3],
        accel_g: [-1.0, 0.0, 0.0],
    };

    fn good_snapshot(rx_at: Instant) -> SpineSnapshot {
        SpineSnapshot {
            valid: true,
            rx_at: Some(rx_at),
            cliffs: [400; 4],
            battery_volts: 4.0,
            body_temp_c: 30,
            ..SpineSnapshot::default()
        }
    }

    fn driving_guardian() -> SafetyGuardian {
        let mut g = SafetyGuardian::with_config(SafetyConfig::default());
        g.set_motor_request(
            MotorRequest {
                left: 0.2,
                right: 0.2,
                lift: 0.1,
                head: 0.1,
            },
            2000,
        );
        g
    }

    #[test]
    fn sanitize_clamps_thresholds_and_battery() {
        let mut cfg = SafetyConfig::default();
        cfg.apply_update(Some([0, 14, 96, 60_000]), Some(true), Some(0.0));
        assert_eq!(
            cfg.cliff_thresholds,
            [
                CLIFF_THRESHOLD_MIN,
                CLIFF_THRESHOLD_MIN,
                CLIFF_THRESHOLD_MAX,
                CLIFF_THRESHOLD_MAX
            ]
        );
        assert!(cfg.quiet_mode);
        assert_eq!(cfg.low_battery_volts, LOW_BATTERY_VOLTS_MIN);

        cfg.apply_update(None, None, Some(9.9));
        assert_eq!(cfg.low_battery_volts, LOW_BATTERY_VOLTS_MAX);
        cfg.apply_update(None, None, Some(f32::NAN));
        assert_eq!(cfg.low_battery_volts, LOW_BATTERY_VOLTS_DEFAULT);

        // In-range values pass through untouched
        cfg.apply_update(Some([20, 40, 60, 80]), Some(false), Some(3.7));
        assert_eq!(cfg.cliff_thresholds, [20, 40, 60, 80]);
        assert!(!cfg.quiet_mode);
        assert_eq!(cfg.low_battery_volts, 3.7);
    }

    #[test]
    fn save_is_atomic_and_load_clamps() {
        let dir = std::env::temp_dir().join(format!("vector-body-safety-test-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let path = dir.join("safety.json");

        // Missing file -> defaults
        assert_eq!(
            SafetyConfig::load_from(&path).cliff_thresholds,
            SafetyConfig::default().cliff_thresholds
        );

        // A persisted file with disabled cliff stops / absurd battery level is clamped on load
        let mut bad = SafetyConfig::default();
        bad.cliff_thresholds = [0, 0, 500, 0];
        bad.low_battery_volts = 1.0;
        bad.save_to(&path).unwrap();
        assert!(path.exists());
        assert!(!dir.join("safety.json.tmp").exists(), "temp file must be renamed away");

        let loaded = SafetyConfig::load_from(&path);
        assert_eq!(
            loaded.cliff_thresholds,
            [
                CLIFF_THRESHOLD_MIN,
                CLIFF_THRESHOLD_MIN,
                CLIFF_THRESHOLD_MAX,
                CLIFF_THRESHOLD_MIN
            ]
        );
        assert_eq!(loaded.low_battery_volts, LOW_BATTERY_VOLTS_MIN);

        // Overwriting an existing file works too
        SafetyConfig::default().save_to(&path).unwrap();
        assert_eq!(
            SafetyConfig::load_from(&path).cliff_thresholds,
            SafetyConfig::default().cliff_thresholds
        );

        // Corrupt file -> defaults
        fs::write(&path, b"{ not json").unwrap();
        assert_eq!(
            SafetyConfig::load_from(&path).cliff_thresholds,
            SafetyConfig::default().cliff_thresholds
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn fresh_data_passes_motor_request() {
        let mut g = driving_guardian();
        let now = Instant::now();
        let (out, trip) = g.evaluate(&good_snapshot(now), Some(&LEVEL), now);
        assert_eq!(trip, SafetyTrip::None);
        assert_eq!(out.left, 0.2);
        assert_eq!(out.right, 0.2);
        assert_eq!(out.lift, 0.1);
        assert_eq!(out.head, 0.1);
    }

    #[test]
    fn stale_spine_data_stops_all_motors() {
        let mut g = driving_guardian();
        let rx = Instant::now();

        let (out, trip) = g.evaluate(&good_snapshot(rx), Some(&LEVEL), rx + Duration::from_millis(90));
        assert_eq!(trip, SafetyTrip::None);
        assert_eq!(out.left, 0.2);

        let (out, trip) = g.evaluate(&good_snapshot(rx), Some(&LEVEL), rx + Duration::from_millis(150));
        assert_eq!(trip, SafetyTrip::LinkTimeout);
        assert_eq!((out.left, out.right, out.lift, out.head), (0.0, 0.0, 0.0, 0.0));
        assert!(g.last_trip_detail.contains("stale"));

        // Never-received snapshot is also invalid
        let (out, trip) = g.evaluate(&SpineSnapshot::default(), Some(&LEVEL), rx);
        assert_eq!(trip, SafetyTrip::LinkTimeout);
        assert_eq!((out.left, out.right, out.lift, out.head), (0.0, 0.0, 0.0, 0.0));

        // Recovers once data is fresh again
        let (out, trip) = g.evaluate(&good_snapshot(rx), Some(&LEVEL), rx);
        assert_eq!(trip, SafetyTrip::None);
        assert_eq!(out.left, 0.2);
    }

    #[test]
    fn repeated_imu_failures_stop_all_motors() {
        let mut g = driving_guardian();
        let now = Instant::now();
        let snap = good_snapshot(now);

        for _ in 0..(IMU_FAULT_AFTER_FAILURES - 1) {
            let (out, trip) = g.evaluate(&snap, None, now);
            assert_eq!(trip, SafetyTrip::None);
            assert_eq!(out.left, 0.2);
        }
        let (out, trip) = g.evaluate(&snap, None, now);
        assert_eq!(trip, SafetyTrip::PickedUp);
        assert_eq!((out.left, out.right, out.lift, out.head), (0.0, 0.0, 0.0, 0.0));
        assert!(g.last_trip_detail.contains("imu fault"));

        // A good read clears the fault
        let (out, trip) = g.evaluate(&snap, Some(&LEVEL), now);
        assert_eq!(trip, SafetyTrip::None);
        assert_eq!(out.left, 0.2);
    }

    #[test]
    fn sustained_zero_accel_is_freefall() {
        let mut g = driving_guardian();
        let now = Instant::now();
        let snap = good_snapshot(now);
        let zero = ImuSample::default();

        for _ in 0..(FREEFALL_FRAMES - 1) {
            let (out, trip) = g.evaluate(&snap, Some(&zero), now);
            assert_eq!(trip, SafetyTrip::None);
            assert_eq!(out.left, 0.2);
        }
        let (out, trip) = g.evaluate(&snap, Some(&zero), now);
        assert_eq!(trip, SafetyTrip::PickedUp);
        assert_eq!((out.left, out.right), (0.0, 0.0));

        let (_, trip) = g.evaluate(&snap, Some(&LEVEL), now);
        assert_eq!(trip, SafetyTrip::None);
    }

    #[test]
    fn low_or_high_accel_is_pickup() {
        let mut g = driving_guardian();
        let now = Instant::now();
        let snap = good_snapshot(now);
        for a in [0.3f32, 2.0] {
            let s = ImuSample {
                gyro_dps: [0.0; 3],
                accel_g: [a, 0.0, 0.0],
            };
            let (out, trip) = g.evaluate(&snap, Some(&s), now);
            assert_eq!(trip, SafetyTrip::PickedUp);
            assert_eq!((out.left, out.right), (0.0, 0.0));
        }
    }

    #[test]
    fn front_cliff_blocks_forward_after_debounce() {
        let mut g = driving_guardian();
        let now = Instant::now();
        let mut snap = good_snapshot(now);
        snap.cliffs = [10, 400, 400, 400];

        let (out, trip) = g.evaluate(&snap, Some(&LEVEL), now);
        assert_eq!(trip, SafetyTrip::None, "first frame is debounced");
        assert_eq!(out.left, 0.2);

        let (out, trip) = g.evaluate(&snap, Some(&LEVEL), now);
        assert_eq!(trip, SafetyTrip::Cliff);
        assert_eq!((out.left, out.right), (0.0, 0.0));
        assert_eq!(g.cliff_mask, 0b0001);
    }


    #[test]
    fn two_point_calibration_balances_air_and_dark_floors() {
        let mut cfg = SafetyConfig::default();
        cfg.cliff_air = [45, 65, 38, 25];
        cfg.air_calibrated = true;
        // Case A: bright/dark hardwood mix
        cfg.cliff_baseline = [690, 810, 228, 675];
        let t_wood = cfg.recompute_thresholds();
        assert!(t_wood[0] >= 55 && t_wood[0] <= 115);
        assert!(t_wood[1] >= 75 && t_wood[1] <= 115);
        assert!(t_wood[2] >= 48 && t_wood[2] <= 115 && t_wood[2] < 200);
        assert!(t_wood[3] >= 35 && t_wood[3] <= 115);

        // Case B: matte pitch-black rug reading ~105
        cfg.cliff_baseline = [105, 115, 98, 92];
        let t_rug = cfg.recompute_thresholds();
        for i in 0..4 {
            assert!(t_rug[i] > cfg.cliff_air[i], "threshold must sit above air");
            assert!(t_rug[i] < cfg.cliff_baseline[i], "threshold must sit below black rug");
        }
    }

    #[test]
    fn multi_sensor_cliff_halts_on_first_frame_while_single_debounces() {
        let mut g = SafetyGuardian::with_config(SafetyConfig::default());
        g.config.cliff_thresholds = [60, 75, 55, 45];
        let now = Instant::now();
        g.set_motor_request(MotorRequest { left: 0.5, right: 0.5, lift: 0.0, head: 0.0 }, 500);
        let imu = ImuSample { gyro_dps: [0.0; 3], accel_g: [-1.0, 0.0, 0.0] };

        // 1-frame single-sensor glitch -> tolerated (debounced)
        let mut snap = good_snapshot(now);
        snap.cliffs = [40, 600, 600, 600];
        let (m1, t1) = g.evaluate(&snap, Some(&imu), now);
        assert_eq!(t1, SafetyTrip::None);
        assert!(m1.left > 0.4);

        // 2nd consecutive frame on single sensor -> trips!
        let (m2, t2) = g.evaluate(&snap, Some(&imu), now);
        assert_eq!(t2, SafetyTrip::Cliff);
        assert_eq!(m2.left, 0.0);

        // Reset, then test 2-sensor simultaneous drop -> instant 1-frame halt!
        snap.cliffs = [600, 600, 600, 600];
        let _ = g.evaluate(&snap, Some(&imu), now);
        snap.cliffs = [40, 50, 600, 600];
        let (m3, t3) = g.evaluate(&snap, Some(&imu), now);
        assert_eq!(t3, SafetyTrip::Cliff);
        assert_eq!(m3.left, 0.0);
    }

    #[test]
    fn imu_nose_drop_triggers_cliff_veto() {
        let mut g = SafetyGuardian::with_config(SafetyConfig::default());
        let now = Instant::now();
        g.set_motor_request(MotorRequest { left: 0.45, right: 0.45, lift: 0.0, head: 0.0 }, 500);
        let mut snap = good_snapshot(now);
        snap.cliffs = [720, 840, 660, 700];
        let level = ImuSample { gyro_dps: [0.0; 3], accel_g: [-1.0, 0.0, 0.0] };
        for _ in 0..14 {
            let _ = g.evaluate(&snap, Some(&level), now);
        }
        // Forward acceleration jerk (15 deg apparent accel tilt) on solid hardwood MUST NOT false-trip!
        let accel_jerk = ImuSample { gyro_dps: [0.0; 3], accel_g: [-0.966, 0.0, -0.259] };
        let (m_ok, trip_ok) = g.evaluate(&snap, Some(&accel_jerk), now);
        assert_eq!(trip_ok, SafetyTrip::None);
        assert!(m_ok.left > 0.4);

        // Rolling from light hardwood (720) onto a darker plank/rug (474) with 6.5 deg accel pitch
        // MUST NOT false-trip (474 is still solidly on the floor, 7x above mid-air!).
        snap.cliffs = [474, 772, 599, 440];
        let plank_pitch = ImuSample { gyro_dps: [0.0; 3], accel_g: [-0.993, 0.0, -0.113] };
        let (m_plank, trip_plank) = g.evaluate(&snap, Some(&plank_pitch), now);
        assert_eq!(trip_plank, SafetyTrip::None, "solid dark plank/rug must NOT trigger IMU cliff veto");
        assert!(m_plank.left > 0.4);

        // Rolling down the black charger ramp (cliffs ~125-135, 8 deg nose tilt) MUST NOT false-trip!
        snap.cliffs = [125, 135, 175, 190];
        let pitched = ImuSample { gyro_dps: [0.0; 3], accel_g: [-0.990, 0.0, -0.140] };
        let (m_ramp, trip_ramp) = g.evaluate(&snap, Some(&pitched), now);
        assert_eq!(trip_ramp, SafetyTrip::None, "black charger ramp must NOT trigger IMU cliff veto");
        assert!(m_ramp.left > 0.4);

        // Real 8-degree nose-down pitch corroborated by near-air front IR (< thresh + 25) -> instant cliff veto!
        snap.cliffs = [78, 820, 660, 700];
        let (m, trip) = g.evaluate(&snap, Some(&pitched), now);
        assert_eq!(trip, SafetyTrip::Cliff);
        assert_eq!(m.left, 0.0);
    }

    #[test]
    fn stall_unlatches_when_direction_reverses() {
        let mut g = SafetyGuardian::with_config(SafetyConfig::default());
        let t0 = Instant::now();
        let imu = ImuSample { gyro_dps: [0.0; 3], accel_g: [-1.0, 0.0, 0.0] };

        // Command forward against an obstacle until stall trips (> 1100 ms)
        g.set_motor_request(MotorRequest { left: 0.5, right: 0.5, lift: 0.0, head: 0.0 }, 2000);
        let snap0 = good_snapshot(t0);
        let (_, tr0) = g.evaluate(&snap0, Some(&imu), t0);
        assert_eq!(tr0, SafetyTrip::None);

        let t1 = t0 + Duration::from_millis(1250);
        let snap1 = good_snapshot(t1);
        let (m1, tr1) = g.evaluate(&snap1, Some(&imu), t1);
        assert_eq!(tr1, SafetyTrip::Stall);
        assert_eq!(m1.left, 0.0);

        // Reversing away from the obstacle MUST immediately clear the stall latch!
        g.set_motor_request(MotorRequest { left: -0.45, right: -0.45, lift: 0.0, head: 0.0 }, 2000);
        let t2 = t1 + Duration::from_millis(50);
        let snap2 = good_snapshot(t2);
        let (m2, tr2) = g.evaluate(&snap2, Some(&imu), t2);
        assert_eq!(tr2, SafetyTrip::None);
        assert!(m2.left < -0.4 && m2.right < -0.4);
    }
}
