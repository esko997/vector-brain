use crate::spine::SpineSnapshot;
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::Path;
use std::time::{Duration, Instant};
use vector_proto::{CliffCalibStage, ImuSample, SafetyTrip};

const SAFETY_CONFIG_PATH: &str = "/data/dev/safety.json";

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
            low_battery_volts: 3.65,
            max_body_temp_c: 62,
            quiet_mode: false,
        }
    }
}

impl SafetyConfig {
    pub fn load() -> Self {
        if Path::new(SAFETY_CONFIG_PATH).exists() {
            if let Ok(text) = fs::read_to_string(SAFETY_CONFIG_PATH) {
                if let Ok(mut cfg) = serde_json::from_str::<Self>(&text) {
                    let cap = if cfg.air_calibrated { 115 } else { 95 };
                    for t in &mut cfg.cliff_thresholds {
                        *t = (*t).clamp(15, cap);
                    }
                    return cfg;
                }
            }
        }
        Self::default()
    }

    pub fn save(&self) {
        if let Ok(json) = serde_json::to_string_pretty(self) {
            let _ = fs::write(SAFETY_CONFIG_PATH, json);
        }
    }

    /// Compute optimal per-sensor thresholds from two-point (air, dark_floor) baselines.
    /// Places threshold at air + 35% of gap, capped at air + 55 and hard ceiling 115 so bright wood
    /// never pushes thresholds into adjacent dark wood grain while pitch-black rugs still stay safe.
    pub fn recompute_thresholds(&mut self) -> [u16; 4] {
        let mut thresh = [0u16; 4];
        let hard_cap = if self.air_calibrated { 115 } else { 95 };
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
    last_head_enc: Option<i32>,
    touch_baseline: f32,
}

impl SafetyGuardian {
    pub fn new() -> Self {
        let now = Instant::now();
        let config = SafetyConfig::load();
        let floor_ema = config.cliff_baseline.map(|v| v as f32);
        Self {
            config,
            motor_req: MotorRequest::default(),
            motor_deadline: now,
            last_brain_rx: now,
            stall_since: None,
            stall_anchor_enc: [0; 2],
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
            last_head_enc: None,
            touch_baseline: 0.0,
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

    /// Adaptive capacitive touch detection (tracks slow drift, fires on sharp touch delta).
    pub fn is_touched(&mut self, touch_raw: u16) -> bool {
        let v = touch_raw as f32;
        if self.touch_baseline <= 1.0 {
            self.touch_baseline = v;
            return false;
        }
        let delta = v - self.touch_baseline;
        if delta < 18.0 {
            self.touch_baseline = self.touch_baseline * 0.992 + v * 0.008;
            false
        } else {
            delta > 28.0
        }
    }

    /// Evaluate all local <20ms safety reflexes and return safe motor outputs.
    pub fn evaluate(&mut self, spine: &SpineSnapshot, imu: &ImuSample, now: Instant) -> (MotorRequest, SafetyTrip) {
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
        let accel_mag = (imu.accel_g[0].powi(2) + imu.accel_g[1].powi(2) + imu.accel_g[2].powi(2)).sqrt();
        let head_enc = spine.encoders[3].pos;
        let head_delta = self.last_head_enc.map(|p| (head_enc - p).abs()).unwrap_or(0);
        self.last_head_enc = Some(head_enc);
        if out.head.abs() > 0.05 || head_delta > 2 {
            self.head_quiet_frames = 0;
            self.pitch_ema = None;
        } else {
            self.head_quiet_frames = self.head_quiet_frames.saturating_add(1).min(1000);
        }

        let mut imu_nose_drop = false;
        let mut pitch_drop_deg = 0.0f32;
        if accel_mag > 0.65 && accel_mag < 1.45 && self.head_quiet_frames >= 10 {
            // Level head: accel_g[0] ≈ -1g, accel_g[2] ≈ 0; nose dipping down makes pitch more negative
            let pitch_rad = imu.accel_g[2].atan2((-imu.accel_g[0]).max(0.1));
            match self.pitch_ema {
                None => self.pitch_ema = Some(pitch_rad),
                Some(base) => {
                    let delta_rad = pitch_rad - base;
                    pitch_drop_deg = (-delta_rad).to_degrees();
                    let net_fwd = out.left + out.right;
                    let front_low = spine.cliffs[0] < self.config.cliff_thresholds[0].saturating_add(65)
                        || spine.cliffs[1] < self.config.cliff_thresholds[1].saturating_add(65);
                    if net_fwd > 0.10 && ((pitch_drop_deg > 4.8 && front_low) || pitch_drop_deg > 8.5) {
                        imu_nose_drop = true;
                    } else if delta_rad.abs() < 0.07 {
                        self.pitch_ema = Some(base * 0.94 + pitch_rad * 0.06);
                    }
                }
            }
        }

        // 4. Pickup / severe tilt detection from IMU accel + all-4-cliff drop
        let all_cliffs_open = mask == 0b1111;
        let shock_or_freefall = accel_mag > 0.1 && (accel_mag < 0.55 || accel_mag > 1.75);
        if all_cliffs_open || shock_or_freefall {
            out.left = 0.0;
            out.right = 0.0;
            trip = SafetyTrip::PickedUp;
            detail = format!("picked_up cliffs={:?} |a|={:.2}g", spine.cliffs, accel_mag);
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
        let wheels_cmd = out.left.abs().max(out.right.abs()) > 0.30;
        let cur_enc = [spine.encoders[0].pos, spine.encoders[1].pos];

        if wheels_cmd {
            match self.stall_since {
                None => {
                    self.stall_since = Some(now);
                    self.stall_anchor_enc = cur_enc;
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
    use super::*;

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
        let mut g = SafetyGuardian::new();
        g.config.cliff_thresholds = [60, 75, 55, 45];
        let now = Instant::now();
        g.set_motor_request(MotorRequest { left: 0.5, right: 0.5, lift: 0.0, head: 0.0 }, 500);
        let imu = ImuSample { gyro_dps: [0.0; 3], accel_g: [-1.0, 0.0, 0.0] };

        // 1-frame single-sensor glitch -> tolerated (debounced)
        let mut snap = SpineSnapshot::default();
        snap.cliffs = [40, 600, 600, 600];
        let (m1, t1) = g.evaluate(&snap, &imu, now);
        assert_eq!(t1, SafetyTrip::None);
        assert!(m1.left > 0.4);

        // 2nd consecutive frame on single sensor -> trips!
        let (m2, t2) = g.evaluate(&snap, &imu, now);
        assert_eq!(t2, SafetyTrip::Cliff);
        assert_eq!(m2.left, 0.0);

        // Reset, then test 2-sensor simultaneous drop -> instant 1-frame halt!
        snap.cliffs = [600, 600, 600, 600];
        let _ = g.evaluate(&snap, &imu, now);
        snap.cliffs = [40, 50, 600, 600];
        let (m3, t3) = g.evaluate(&snap, &imu, now);
        assert_eq!(t3, SafetyTrip::Cliff);
        assert_eq!(m3.left, 0.0);
    }

    #[test]
    fn imu_nose_drop_triggers_cliff_veto() {
        let mut g = SafetyGuardian::new();
        let now = Instant::now();
        g.set_motor_request(MotorRequest { left: 0.45, right: 0.45, lift: 0.0, head: 0.0 }, 500);
        let mut snap = SpineSnapshot::default();
        snap.cliffs = [450, 450, 450, 450];
        let level = ImuSample { gyro_dps: [0.0; 3], accel_g: [-1.0, 0.0, 0.0] };
        for _ in 0..14 {
            let _ = g.evaluate(&snap, &level, now);
        }
        // Sudden 10-degree nose-down pitch over stair edge
        let pitched = ImuSample { gyro_dps: [0.0; 3], accel_g: [-0.985, 0.0, -0.174] };
        let (m, trip) = g.evaluate(&snap, &pitched, now);
        assert_eq!(trip, SafetyTrip::Cliff);
        assert_eq!(m.left, 0.0);
    }
}
