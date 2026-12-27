//! Evidence is updated by sensor samples. Controller ticks may reuse a sample,
//! but cannot turn it into a second observation.
mod confirmation;
pub use confirmation::ChargerFilter;
mod edges;
pub(crate) use edges::paired_direction;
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
                || t.seq.wrapping_sub(seq) > i32::MAX as u32
                || (t.timestamp_ms == body) != (t.seq == seq)
            {
                self.first = None;
            } else if t.timestamp_ms == body {
                return false;
            }
        }
        self.last = Some((now, t.timestamp_ms, t.seq));
        self.first.get_or_insert((now, t.timestamp_ms));
        self.verified_at(now)
    }

    /// Query the current witness without minting an extra sample.
    pub(crate) fn verified_at(&self, now: u64) -> bool {
        let (Some((start, source_start)), Some((host, body, _))) = (self.first, self.last) else {
            return false;
        };
        now.checked_sub(host).is_some_and(|age| age <= MAX_PACKET_GAP_MS)
            && host.saturating_sub(start) >= DWELL_MS
            && body.saturating_sub(source_start) >= DWELL_MS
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
        let Some(pose) = tray_pose(v).or(v.charger_pose_3d).filter(|p| {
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

/// Effective offset fitted from changes in bearing across paired stationary
/// views on either side of a pivot. It is specific to this camera model.
pub(crate) const LENS_AHEAD_MM: f32 = 34.0;

/// The measured pivot translated about 6-9 mm during a half turn. A
/// little lead also leaves room to steer before the rear reaches the ramp.
pub(crate) const STAGING_LEAD_MM: f32 = 10.0;
/// Include a centered approach plus a small measurement margin on either
/// side. Rejecting a centered tray causes repeated retreats on a straight run.
pub(crate) const STAGING_BAND_MM: f32 = 14.0;
pub(crate) fn pivot_error(p: ChargerPose3D) -> f32 {
    p.lateral_mm - LENS_AHEAD_MM * p.normal_yaw_rad.sin() - STAGING_LEAD_MM
}

/// Pin a point in the slot, then recompute the required heading after the
/// differential-drive pivot has moved the center of the chassis. Keep this
/// local to one turn so earlier map translation errors cancel.
#[derive(Debug, Clone, Copy)]
pub struct TurnAim {
    rail_midpoint: bool,
    origin: (f32, f32),
    target: (f32, f32),
}

impl TurnAim {
    pub fn from_plaque(
        origin: (f32, f32),
        yaw: f32,
        p: ChargerPose3D,
        use_normal: bool,
    ) -> Option<Self> {
        if !p.tx_mm.is_finite()
            || !(82.0..=320.0).contains(&p.tz_mm)
            || !p.normal_yaw_rad.is_finite()
            || rail_aim(p).is_none()
        {
            return None;
        }
        // The classifier measures from the lens. Use the midpoint of the
        // provisional rail travel only when successive plane estimates agree.
        let run = if use_normal { 48.0 + 17.0 } else { 0.0 };
        let fwd = p.tz_mm + LENS_AHEAD_MM - run * p.normal_yaw_rad.cos();
        let right = p.tx_mm + run * p.normal_yaw_rad.sin();
        let (s, c) = yaw.sin_cos();
        Some(Self {
            rail_midpoint: use_normal,
            origin,
            target: (
                origin.0 + c * fwd + s * right,
                origin.1 + s * fwd - c * right,
            ),
        })
    }

    /// Express the fixed target in the current chassis axes for the
    /// recorder. No world coordinates or headings are exported.
    pub(crate) fn relative(&self, pose: crate::map::Pose2D) -> (f32, f32, bool) {
        let (s, c) = pose.yaw_rad.sin_cos();
        let dx = self.target.0 - pose.x_mm;
        let dy = self.target.1 - pose.y_mm;
        (c * dx + s * dy, c * dy - s * dx, self.rail_midpoint)
    }

    pub fn outward_yaw(&self, x: f32, y: f32) -> Option<f32> {
        if (x - self.origin.0).hypot(y - self.origin.1) > 18.0 {
            return None;
        }
        let a = (y - self.target.1).atan2(x - self.target.0);
        a.is_finite().then_some(a)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Maneuver {
    Setback,
    Recenter,
    StripeTurn,
    PlaqueTurn,
    PairedTurn,
}

/// A second view must be distinct, later, and geometrically consistent with
/// the first. A small change of sign around zero lateral error is harmless.
#[derive(Debug, Default, Clone)]
pub struct StandoffViews(Option<Observation>);

#[derive(Debug, Clone, Copy)]
struct Observation {
    id: u64,
    time: u64,
    pose: ChargerPose3D,
    motion: Maneuver,
    edge_yaw: Option<f32>,
}

impl StandoffViews {
    pub(crate) fn accept(
        &mut self,
        v: &VisionOverlay,
        p: ChargerPose3D,
        motion: Maneuver,
    ) -> Option<ChargerPose3D> {
        let previous = self.0;
        if previous.is_some_and(|seen| v.frame_seq <= seen.id || v.frame_ms <= seen.time) {
            return None;
        }
        let edge_yaw = v.frame_pitch_rad
            .filter(|_| motion == Maneuver::PairedTurn)
            .and_then(|pitch| edges::estimate(v, p, pitch));
        self.0 = Some(Observation {
            id: v.frame_seq,
            time: v.frame_ms,
            pose: p,
            motion,
            edge_yaw,
        });
        let old = previous?;
        let q = old.pose;
        if motion != old.motion
            || v.frame_ms - old.time > 850
            || (matches!(motion, Maneuver::StripeTurn | Maneuver::Recenter)
                && (pivot_error(p) - pivot_error(q)).abs() > 9.0)
            || (p.tx_mm - q.tx_mm).abs() > 6.0
            || (p.tz_mm - q.tz_mm).abs() > 13.0
            || (p.lateral_mm - q.lateral_mm).abs() > 20.0
        {
            return None;
        }
        let pair = ChargerPose3D {
            tx_mm: 0.5 * (p.tx_mm + q.tx_mm),
            tz_mm: 0.5 * (p.tz_mm + q.tz_mm),
            lateral_mm: 0.5 * (p.lateral_mm + q.lateral_mm),
            forward_mm: 0.5 * (p.forward_mm + q.forward_mm),
            normal_yaw_rad: 0.5 * (p.normal_yaw_rad + q.normal_yaw_rad),
            reproj_err_px: p.reproj_err_px.max(q.reproj_err_px),
            ..p
        };
        Some(edges::refine(pair, old.edge_yaw, edge_yaw).unwrap_or(pair))
    }
}

/// The stripe constrains the surface normal where sub-pixel corner errors
/// can flip planar pose. Preserve the original plaque fit for telemetry.
/// Check that the projected stripe and plaque agree on the same centerline.
pub fn tray_pose(v: &VisionOverlay) -> Option<ChargerPose3D> {
    let p = v.charger_pose_3d?;
    let tray = v.tray?;
    if !(145.0..=310.0).contains(&p.dist_mm)
        || p.reproj_err_px > 2.5
        || tray.confidence < 0.65
        || tray.edge_rms_px > 0.70
        || tray.inlier_rows < 10
        || tray.lateral_mm.abs() > 100.0
        || !tray.lateral_mm.is_finite()
    {
        return None;
    }
    let bearing = p.tx_mm.atan2(p.tz_mm);
    let phi = -bearing - (tray.lateral_mm / p.dist_mm).asin();
    if !phi.is_finite()
        || !tray.normal_yaw_rad.is_finite()
        || (phi - tray.normal_yaw_rad).abs() > 0.10
        || phi.abs() > 0.80
    {
        return None;
    }
    Some(ChargerPose3D {
        forward_mm: p.tz_mm * phi.cos() - p.tx_mm * phi.sin(),
        lateral_mm: tray.lateral_mm,
        normal_yaw_rad: phi,
        ..p
    })
}

/// A crop can look like the dock when the whole camera is pointing into
/// the room. Allow up to 120 degrees of combined yaw drift, lateral error
/// and motion during frame delivery. Outside a short departure, the caller
/// leaves visual search independent of the map.
pub(crate) fn faces_away(robot: crate::map::Pose2D, base: crate::map::Pose2D, cx: f32) -> bool {
    let (s, c) = robot.yaw_rad.sin_cos();
    let (bs, bc) = base.yaw_rad.sin_cos();
    let dx = base.x_mm - 48. * bc - robot.x_mm - LENS_AHEAD_MM * c;
    let dy = base.y_mm - 48. * bs - robot.y_mm - LENS_AHEAD_MM * s;
    let d = dx.hypot(dy);
    let offset = (cx * (crate::charger_pose::POSE_HFOV_RAD * 0.5).tan()).atan();
    let (rs, rc) = (robot.yaw_rad - offset).sin_cos();
    (175.0..=720.0).contains(&d) && dx * rc + dy * rs < -0.5 * d
}

#[cfg(test)]
#[test]
fn reject_room_side_crop_only_within_the_short_approach_distance() {
    use crate::map::Pose2D;
    use std::f32::consts::PI;
    for h in [0., 1.23, -2.9] {
        let base = Pose2D {
            x_mm: 30.,
            y_mm: 80.,
            yaw_rad: h,
        };
        let stance = |d: f32, a: f32| Pose2D {
            x_mm: base.x_mm + d * h.cos(),
            y_mm: base.y_mm + d * h.sin(),
            yaw_rad: h + a,
        };
        assert!(faces_away(stance(454., -0.47), base, -0.76));
        assert!(!faces_away(stance(454., PI), base, -0.76));
        assert!(!faces_away(stance(454., PI / 2.), base, 0.));
        assert!(!faces_away(stance(1200., 0.), base, 0.));
        assert!(!faces_away(stance(42., 0.), base, 0.));
    }
}
