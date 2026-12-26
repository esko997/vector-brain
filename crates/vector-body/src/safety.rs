use crate::spine::SpineSnapshot;
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::Path;
use std::time::{Duration, Instant};
use vector_proto::{ImuSample, SafetyTrip};

const SAFETY_CONFIG_PATH: &str = "/data/dev/safety.json";

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SafetyConfig {
    /// Per-sensor cliff thresholds [FL, FR, BL, BR]; reading below threshold triggers cliff stop
    pub cliff_thresholds: [u16; 4],
    /// Baseline floor readings recorded during calibration
    pub cliff_baseline: [u16; 4],
    pub low_battery_volts: f32,
    pub max_body_temp_c: i16,
    pub quiet_mode: bool,
}

impl Default for SafetyConfig {
    fn default() -> Self {
        Self {
            cliff_thresholds: [18, 18, 18, 18],
            cliff_baseline: [120, 120, 120, 120],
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
                if let Ok(cfg) = serde_json::from_str::<Self>(&text) {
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
    touch_baseline: f32,
}

impl SafetyGuardian {
    pub fn new() -> Self {
        let now = Instant::now();
        Self {
            config: SafetyConfig::load(),
            motor_req: MotorRequest::default(),
            motor_deadline: now,
            last_brain_rx: now,
            stall_since: None,
            stall_anchor_enc: [0; 2],
            last_trip: SafetyTrip::None,
            last_trip_detail: String::new(),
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

    /// Calibrate cliff thresholds to 45% of current floor readings (safe for dark hardwood floors/rugs).
    pub fn calibrate_cliffs(&mut self, current_cliffs: [u16; 4]) -> ([u16; 4], [u16; 4]) {
        let mut thresh = [0u16; 4];
        for i in 0..4 {
            let t = ((current_cliffs[i] as f32) * 0.45).round() as u16;
            thresh[i] = t.clamp(12, 400);
        }
        self.config.cliff_baseline = current_cliffs;
        self.config.cliff_thresholds = thresh;
        self.config.save();
        (thresh, current_cliffs)
    }

    /// Adaptive capacitive touch detection (tracks slow drift, fires on sharp touch delta).
    pub fn is_touched(&mut self, touch_raw: u16) -> bool {
        let v = touch_raw as f32;
        if self.touch_baseline <= 1.0 {
            self.touch_baseline = v;
            return false;
        }
        // Touch increases raw capacitance significantly on Vector (> +25..+80)
        let delta = v - self.touch_baseline;
        if delta < 18.0 {
            // Slowly adapt baseline when untouched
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

        // 1. Thermal protection
        if spine.body_temp_c > self.config.max_body_temp_c {
            out = MotorRequest::default();
            trip = SafetyTrip::Thermal;
            detail = format!("body_temp={}C > {}C", spine.body_temp_c, self.config.max_body_temp_c);
        }

        // 2. Pickup / severe tilt detection from IMU accel + all-4-cliff drop
        let accel_mag = (imu.accel_g[0].powi(2) + imu.accel_g[1].powi(2) + imu.accel_g[2].powi(2)).sqrt();
        // Vector's BMI160 gravity axis may be Z or X depending on board mounting; check deviation from 1g
        let all_cliffs_open = (0..4).all(|i| spine.cliffs[i] < self.config.cliff_thresholds[i]);
        let shock_or_freefall = accel_mag > 0.1 && (accel_mag < 0.55 || accel_mag > 1.75);
        if all_cliffs_open || shock_or_freefall {
            out.left = 0.0;
            out.right = 0.0;
            trip = SafetyTrip::PickedUp;
            detail = format!("picked_up cliffs={:?} |a|={:.2}g", spine.cliffs, accel_mag);
        } else {
            // 3. Individual cliff sensors: front = [0, 1], rear = [2, 3]
            let front_cliff = spine.cliffs[0] < self.config.cliff_thresholds[0]
                || spine.cliffs[1] < self.config.cliff_thresholds[1];
            let back_cliff = spine.cliffs[2] < self.config.cliff_thresholds[2]
                || spine.cliffs[3] < self.config.cliff_thresholds[3];

            if front_cliff && (out.left > 0.0 || out.right > 0.0) {
                out.left = 0.0;
                out.right = 0.0;
                trip = SafetyTrip::Cliff;
                detail = format!("front cliff {:?}", spine.cliffs);
            } else if back_cliff && (out.left < 0.0 || out.right < 0.0) {
                out.left = 0.0;
                out.right = 0.0;
                trip = SafetyTrip::Cliff;
                detail = format!("rear cliff {:?}", spine.cliffs);
            }
        }

        // 4. Wheel stall protection: anchor encoder position when wheel motion begins,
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
                        // Healthy motion: reset stall window & anchor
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

        // 5. Low-battery advisory (still allows controlled docking!)
        let on_charger = spine.charger_volts > 4.0;
        if trip == SafetyTrip::None
            && !on_charger
            && spine.battery_volts > 2.5
            && spine.battery_volts <= self.config.low_battery_volts
        {
            trip = SafetyTrip::LowBattery;
            detail = format!("battery {:.2}V <= {:.2}V", spine.battery_volts, self.config.low_battery_volts);
        }

        // 6. LAN-drop advisory (>30s without brain heartbeat)
        if trip == SafetyTrip::None && self.brain_offline_secs() > 30.0 {
            trip = SafetyTrip::LinkTimeout;
            detail = "brain link offline >30s".to_string();
        }

        self.last_trip = trip;
        self.last_trip_detail = detail;
        (out, trip)
    }
}
