//! One last stationary check at a marked print. It starts only on
//! the tick which would otherwise end the run for lack of a backplate.
use super::{
    failed_stop, DockStage, DockingController, NavAction, PoseEvidence, SafetyTrip, StandoffViews,
    TelemetryFrame, VisionOverlay,
};

const EXTRA_MS: u64 = 1200;

#[derive(Debug, Clone, Copy)]
pub(super) struct Look {
    start: u64,
    packet_ms: u64,
    frame: u64,
    pos: [i32; 4],
    reason: &'static str,
}

fn still(t: &TelemetryFrame, view: &VisionOverlay) -> bool {
    !view.visual_slip
        && t.safety_trip == SafetyTrip::None
        && !t.on_charger
        && t.charger_volts < 0.6
        && !t.button_pressed
        && !t.touched
        && t.body_temp_c < 55
        && crate::power::reading(t, true).1.is_none()
        && t.cliff_mask == 0
        && t.cliff_gray_mask == 0
        && t.cliffs.iter().all(|&v| v > 300)
        && t.encoders.iter().all(|e| e.delta == 0)
        && t.imu.gyro_dps.iter().all(|v| v.abs() < 5.)
        && t.imu.accel_g[1].abs() < 0.10
}

fn brake() -> NavAction {
    NavAction {
        stop_motors: true,
        dock_stage: Some("checking_axis"),
        ..Default::default()
    }
}

impl DockingController {
    pub(super) fn missing_plate(
        &mut self,
        now: u64,
        t: &TelemetryFrame,
        view: &VisionOverlay,
        reason: &'static str,
    ) -> NavAction {
        if !self.used_extra_look
            && self.printed_id_required
            && self.tagged
            && self.stage == DockStage::Approaching
            && self.retries == 0
            && self.clearance_start.is_none()
            && self.rejected_since.is_some_and(|since| {
                self.waiting_for_plate == Some(since)
                    && since >= self.observe_after_ms
                    && since >= self.stage_since_ms
                    && (1201..=1500).contains(&now.saturating_sub(since))
            })
            && now.saturating_sub(self.stage_since_ms) < 18_000
            && still(t, view)
        {
            self.used_extra_look = true;
            self.extra_look = Some(Look {
                start: now,
                packet_ms: t.timestamp_ms,
                frame: view.frame_seq,
                pos: t.encoders.map(|e| e.pos),
                reason,
            });
            self.center_tag.clear();
            self.standoff = StandoffViews::default();
            self.evidence = PoseEvidence::default();
            return NavAction {
                log: Some((
                    "dock",
                    "Stopped at the print, checking once more for the backplate".into(),
                )),
                ..brake()
            };
        }
        self.reset();
        failed_stop(reason)
    }

    pub(super) fn in_extra_look(&self, now: u64) -> bool {
        self.extra_look.is_some_and(|l| {
            self.stage == DockStage::Approaching
                && (l.start..=l.start.saturating_add(EXTRA_MS)).contains(&now)
                && now.saturating_sub(self.stage_since_ms) < 18_000
        })
    }

    /// Ignore unpaired, pre-stop or delayed views throughout the hold.
    /// None resumes normal pose checks without issuing any command here.
    pub(super) fn wait_for_plate(
        &mut self,
        now: u64,
        t: &TelemetryFrame,
        view: &VisionOverlay,
        fresh_pair: bool,
    ) -> Option<NavAction> {
        let look = self.extra_look?;
        if !self.in_extra_look(now)
            || !still(t, view)
            || !matches!(t.timestamp_ms.checked_sub(look.packet_ms), Some(0..=1500))
            || look.pos != t.encoders.map(|e| e.pos)
        {
            self.reset();
            return Some(failed_stop(look.reason));
        }
        if !fresh_pair
            || view.frame_seq <= look.frame
            || view.frame_ms <= look.start
            || t.timestamp_ms == look.packet_ms
            || !view
                .charger_pose_3d
                .is_some_and(|p| (120.0..=300.0).contains(&p.forward_mm) && p.reproj_err_px <= 1.35)
        {
            return Some(brake());
        }
        self.extra_look = None;
        self.waiting_for_plate = None;
        self.rejected_since = None;
        None
    }
}
