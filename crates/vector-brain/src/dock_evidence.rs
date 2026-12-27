//! Evidence is updated by sensor samples. Controller ticks may reuse a sample,
//! but cannot turn it into a second observation.
use crate::charger_pose::ChargerPose3D;
use crate::state::VisionOverlay;
use vector_proto::{SafetyTrip, TelemetryFrame};

pub const DWELL_MS: u64 = 5_000;
const MAX_PACKET_GAP_MS: u64 = 350;
const MAX_POSE_AGE_MS: u64 = 700;

#[derive(Debug, Clone, Default)]
pub struct ContactDwell {
    first: Option<(u64, u64)>,
    last: Option<(u64, u64, u32)>,
}

impl ContactDwell {
    pub fn pending(&self) -> bool {
        self.first.is_some()
    }

    /// Require elapsed time on both clocks, with no gaps or duplicated packets
    /// extending the interval. A charging battery can be full (no current draw).
    pub fn update(&mut self, now: u64, t: &TelemetryFrame) -> bool {
        if !t.on_charger
            || !t.charger_volts.is_finite()
            || t.charger_volts <= 4.0
            || matches!(
                t.safety_trip,
                SafetyTrip::PickedUp | SafetyTrip::LinkTimeout
            )
        {
            *self = Self::default();
            return false;
        }
        if let Some((host, body, seq)) = self.last {
            if now < host
                || now - host > MAX_PACKET_GAP_MS
                || t.timestamp_ms < body
                || t.timestamp_ms - body > MAX_PACKET_GAP_MS
            {
                self.first = None;
            } else if t.timestamp_ms == body || t.seq == seq {
                return false;
            }
        }
        self.last = Some((now, t.timestamp_ms, t.seq));
        let (start, source_start) = *self.first.get_or_insert((now, t.timestamp_ms));
        now.saturating_sub(start) >= DWELL_MS
            && t.timestamp_ms.saturating_sub(source_start) >= DWELL_MS
    }
}

#[derive(Default, Debug, Clone)]
pub struct PoseEvidence {
    last_seq: Option<u64>,
    previous: Option<(u64, ChargerPose3D)>,
    agreed: bool,
}

impl PoseEvidence {
    pub fn update(&mut self, now: u64, v: &VisionOverlay, seen: bool) -> Option<ChargerPose3D> {
        let valid =
            seen && v.frame_seq != 0 && v.frame_ms <= now && now - v.frame_ms <= MAX_POSE_AGE_MS;
        let Some(pose) = v.charger_pose_3d.filter(|p| {
            valid
                && p.lateral_mm.is_finite()
                && p.forward_mm.is_finite()
                && p.reproj_err_px.is_finite()
        }) else {
            self.previous = None;
            self.agreed = false;
            self.last_seq = Some(self.last_seq.unwrap_or(0).max(v.frame_seq));
            return None;
        };
        if self.last_seq.is_some_and(|seq| seq > v.frame_seq) {
            self.previous = None;
            self.agreed = false;
            return None;
        }
        if self.last_seq != Some(v.frame_seq) {
            self.agreed = self.previous.is_some_and(|(ts, prev)| {
                v.frame_ms > ts
                    && v.frame_ms - ts <= MAX_POSE_AGE_MS
                    && prev.forward_mm <= 235.0
                    && pose.forward_mm <= 235.0
                    && prev.reproj_err_px <= 1.35
                    && pose.reproj_err_px <= 1.35
                    && (pose.lateral_mm - prev.lateral_mm).abs() <= 28.0
                    && pose.lateral_mm.signum() == prev.lateral_mm.signum()
            });
            self.previous = Some((v.frame_ms, pose));
            self.last_seq = Some(v.frame_seq);
        }
        self.agreed.then_some(self.previous?.1)
    }
}

/// Straight reverse through the rail mouth (x=34) to contacts (x=0),
/// aiming halfway between the two to minimize worst-case cross-track error.
/// Units and signs follow ChargerPose3D. These dimensions are hypotheses from
/// vector-sim, pending physical calibration of the pivot and camera offset.
pub fn rail_aim(p: ChargerPose3D) -> Option<f32> {
    const BACKPLATE_TO_CONTACT: f32 = 48.0;
    const HALF_RUN: f32 = 17.0;
    const HALF_WIDTH: f32 = 28.0;
    const HALF_OPENING: f32 = 38.0;
    const RESERVE: f32 = 4.0; // provisional allowance for pivot and sensing error
    let range = p.forward_mm - BACKPLATE_TO_CONTACT - HALF_RUN;
    if range <= HALF_RUN || !range.is_finite() || !p.lateral_mm.is_finite() {
        return None;
    }
    let slope = p.lateral_mm / range;
    let edge = HALF_RUN * slope.abs() + HALF_WIDTH * slope.hypot(1.0);
    (edge + RESERVE < HALF_OPENING).then(|| slope.atan() - p.lateral_mm.atan2(p.forward_mm))
}
