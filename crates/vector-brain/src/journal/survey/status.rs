//! Keep the endpoint error separate from sampling. The scan normally
//! ends at the first docking pivot. The return check then waits for
//! continuous contact without ever opening another scan.
use super::{Point, Pose2D, SafetyTrip, Survey, TelemetryFrame};
use serde::{Deserialize, Serialize};

#[derive(Clone, Serialize, Deserialize)]
pub(super) struct Status {
    pub(super) departed_ms: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    sampling_end: Option<Mark>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    return_check: Option<Mark>,
}

#[derive(Clone, Serialize, Deserialize)]
struct Mark {
    at_ms: u64,
    reason: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    residual: Option<Residual>,
}

/// Map-frame difference just before the first powered packet would pull
/// the estimate to the dock. It includes slip and the contact footprint.
#[derive(Clone, Copy, Serialize, Deserialize)]
struct Residual {
    contact_ms: u64,
    dx_mm: f32,
    dy_mm: f32,
    dyaw_rad: f32,
}

impl Residual {
    fn capture(ms: u64, (pose, dock): (Pose2D, Pose2D)) -> Option<Self> {
        let heading = |p: Pose2D| {
            Point::from(p).valid()
                && (-std::f32::consts::PI..=std::f32::consts::PI).contains(&p.yaw_rad)
        };
        if !(heading(pose) && heading(dock)) {
            return None;
        }
        Some(Self {
            contact_ms: ms,
            dx_mm: pose.x_mm - dock.x_mm,
            dy_mm: pose.y_mm - dock.y_mm,
            dyaw_rad: crate::map::normalize_angle(pose.yaw_rad - dock.yaw_rad),
        })
    }
}

impl Status {
    pub(super) fn new(departed_ms: u64) -> Self {
        Self {
            departed_ms,
            sampling_end: None,
            return_check: None,
        }
    }
}

impl Survey {
    fn pending(&mut self) -> Option<&mut Status> {
        self.trips
            .back_mut()?
            .status
            .as_mut()
            .filter(|s| s.return_check.is_none())
    }

    pub(in crate::journal) fn end_sampling(&mut self, at_ms: u64, reason: &str) -> bool {
        let Some(status) = self.pending().filter(|s| s.sampling_end.is_none()) else {
            return false;
        };
        status.sampling_end = Some(Mark {
            at_ms,
            reason: reason.into(),
            residual: None,
        });
        true
    }

    pub(in crate::journal) fn interrupt(&mut self, at_ms: u64, reason: &str) -> bool {
        self.complete(at_ms, reason, None)
    }

    fn complete(&mut self, at_ms: u64, reason: &str, residual: Option<Residual>) -> bool {
        self.end_sampling(at_ms, reason);
        let Some(status) = self.pending() else {
            return false;
        };
        status.return_check = Some(Mark {
            at_ms,
            reason: reason.into(),
            residual,
        });
        true
    }
}

#[derive(Default)]
pub(in crate::journal) struct Arrival {
    first: Option<Residual>,
}

impl Arrival {
    /// The capture is provisional until the normal journal power anchor
    /// settles. Never report a later, already corrected pose as the error.
    pub(in crate::journal) fn observe(
        &mut self,
        survey: &mut Survey,
        at: u64,
        t: &TelemetryFrame,
        before_snap: Option<(Pose2D, Pose2D)>,
        anchored: bool,
        settled: bool,
    ) -> bool {
        if survey.pending().is_none() {
            self.first = None;
            return false;
        }
        let lost = match t.safety_trip {
            SafetyTrip::PickedUp => Some("picked_up"),
            SafetyTrip::LinkTimeout => Some("link_timeout"),
            SafetyTrip::Stall => Some("stall"),
            SafetyTrip::Cliff => Some("cliff"),
            _ if t.safety_trip != SafetyTrip::None => Some("safety_trip"),
            _ if t.button_pressed => Some("button"),
            _ if !anchored => Some("position_lost"),
            _ if t.on_charger && !(4.5..=5.5).contains(&t.charger_volts) => Some("weak_contact"),
            _ if !t.on_charger && self.first.is_some() => Some("contact_lost"),
            _ => None,
        };
        if let Some(reason) = lost {
            self.first = None;
            return survey.interrupt(at, reason);
        }
        if !t.on_charger {
            return false;
        }
        let changed = survey.end_sampling(at, "contact");
        if self.first.is_none() {
            let Some(observation) = before_snap.and_then(|p| Residual::capture(at, p)) else {
                return survey.interrupt(at, "missing_pose");
            };
            self.first = Some(observation);
        }
        if settled {
            return survey.complete(at, "settled_contact", self.first.take());
        }
        changed
    }
}
