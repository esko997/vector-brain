//! Recent motion, in memory only. Capture decisions separately from writes
//! accepted by the body socket. Neither proves the wheels turned.
//! No frames, sound, messages, room coordinates or face content.
use crate::nav_core::{DockStage, NavAction};
use crate::state::{now_ms, AutonomyMode, DetectedTagUi, VisionOverlay};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::sync::Mutex;
use std::time::{Duration, Instant};
use vector_proto::{frame_tag, TelemetryFrame};

const CAPACITY: usize = 8192;
const PAGE: usize = 128;
const SETTLE: Duration = Duration::from_secs(45);

#[derive(Clone, Copy, Serialize)]
pub(crate) struct Aim {
    pub source: &'static str,
    pub rail_midpoint: bool,
    pub forward_mm: f32,
    pub left_mm: f32,
    pub turn_remaining_rad: f32,
}

#[derive(Clone, Serialize)]
struct Row {
    id: u64,
    elapsed_us: u64,
    time_ms: u64,
    link: u64,
    #[serde(flatten)]
    event: Event,
}

#[derive(Clone, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum Event {
    Sample {
        mode: AutonomyMode,
        data: TelemetryFrame,
    },
    Sent {
        command: Drive,
    },
    Decision {
        packet: u32,
        body_ms: u64,
        frame: u64,
        frame_ms: u64,
        fresh: bool,
        pitch_rad: Option<f32>,
        seen: bool,
        source: String,
        marker: Option<DetectedTagUi>,
        plaque: Option<crate::charger_pose::ChargerPose3D>,
        stripe: Option<crate::tray_stripe::StripeEstimate>,
        aim: Option<Aim>,
        stage: &'static str,
        next: &'static str,
        stop: bool,
        snag: bool,
        visual_slip: bool,
        #[serde(skip_serializing_if = "Option::is_none")]
        ramp_guard: Option<&'static str>,
        failure: Option<&'static str>,
    },
}

// A closed allowlist. Do not put arbitrary JSON into the trace.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
enum Drive {
    SetMotors {
        left: f32,
        right: f32,
        lift: f32,
        head: f32,
        ttl_ms: u32,
    },
    EmergencyStop,
    #[serde(other)]
    Ignore,
}

struct Buffer {
    last: u64,
    active_until: Option<Instant>,
    rows: VecDeque<Row>,
}

pub(crate) struct Trace {
    started: Instant,
    start_ms: u64,
    buffer: Mutex<Buffer>,
}

impl Default for Trace {
    fn default() -> Self {
        Self {
            started: Instant::now(),
            start_ms: now_ms(),
            buffer: Mutex::new(Buffer {
                last: 0,
                active_until: None,
                rows: VecDeque::with_capacity(CAPACITY),
            }),
        }
    }
}

#[derive(Serialize)]
pub(crate) struct Page {
    version: u8,
    start_ms: u64,
    oldest: u64,
    newest: u64,
    rows: Vec<Row>,
}

impl Trace {
    fn append(&self, link: u64, wake: bool, event: impl FnOnce() -> Event) {
        let mut b = self.buffer.lock().unwrap_or_else(|e| e.into_inner());
        let now = Instant::now();
        if wake {
            b.active_until = Some(now + SETTLE);
        } else if !b.active_until.is_some_and(|deadline| now <= deadline) {
            return;
        }
        if b.rows.len() >= CAPACITY {
            b.rows.pop_front();
        }
        b.last += 1;
        let id = b.last;
        b.rows.push_back(Row {
            id,
            elapsed_us: now.duration_since(self.started).as_micros() as u64,
            time_ms: now_ms(),
            link,
            event: event(),
        });
    }

    pub(crate) fn sample(&self, link: u64, mode: AutonomyMode, data: &TelemetryFrame) {
        let active = matches!(
            mode,
            AutonomyMode::CuriousRoam
                | AutonomyMode::ReturningHome
                | AutonomyMode::VisualDocking
                | AutonomyMode::Navigating
                | AutonomyMode::FollowingRoute
                | AutonomyMode::Scan360
        ) || (mode == AutonomyMode::Charging && !data.on_charger);
        self.append(link, active, || Event::Sample {
            mode,
            data: data.clone(),
        });
    }

    pub(crate) fn sent(&self, link: u64, bytes: &[u8]) {
        let Some((&frame_tag::BODY_CMD_JSON, json)) = bytes.split_first() else {
            return;
        };
        let Ok(command) = serde_json::from_slice::<Drive>(json) else {
            return;
        };
        let active = match command {
            Drive::SetMotors { left, right, .. } => left != 0. || right != 0.,
            Drive::EmergencyStop => true,
            Drive::Ignore => return,
        };
        self.append(link, active, || Event::Sent { command });
    }

    pub(crate) fn decision(
        &self,
        link: u64,
        t: &TelemetryFrame,
        vis: &VisionOverlay,
        fresh: bool,
        before: DockStage,
        action: &NavAction,
        aim: Option<Aim>,
    ) {
        self.append(link, true, || Event::Decision {
            packet: t.seq,
            body_ms: t.timestamp_ms,
            frame: vis.frame_seq,
            frame_ms: vis.frame_ms,
            fresh,
            pitch_rad: vis.frame_pitch_rad,
            seen: vis.charger_detected,
            source: vis.charger_source.clone(),
            marker: vis.detected_tags.iter().find(|tag| tag.id == 0).cloned(),
            plaque: vis.charger_pose_3d,
            stripe: vis.tray,
            aim,
            stage: before.as_str(),
            next: action.dock_stage.unwrap_or(before.as_str()),
            stop: action.stop_motors,
            snag: action.dock_snag,
            visual_slip: vis.visual_slip,
            ramp_guard: action.ramp_guard,
            failure: action.dock_failed_reason,
        });
    }

    // Copy a bounded page, then unlock before serialization. A reader can
    // pin the first page's newest ID to export a finite range while moving.
    pub(crate) fn page(&self, after: u64, until: u64) -> Page {
        let b = self.buffer.lock().unwrap_or_else(|e| e.into_inner());
        let oldest = b.rows.front().map_or(0, |row| row.id);
        let skip = after
            .saturating_add(1)
            .saturating_sub(oldest)
            .min(CAPACITY as u64);
        let rows = b
            .rows
            .iter()
            .skip(skip as usize)
            .take(PAGE)
            .take_while(|r| r.id <= until)
            .cloned()
            .collect();
        Page {
            version: 1,
            start_ms: self.start_ms,
            oldest,
            newest: b.last,
            rows,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vector_proto::{BodyCommand, Emotion};

    fn write(trace: &Trace, drive: BodyCommand) {
        let mut bytes = vec![frame_tag::BODY_CMD_JSON];
        bytes.extend(serde_json::to_vec(&drive).unwrap());
        trace.sent(10, &bytes);
    }

    #[test]
    fn only_motion_and_the_settling_tail_are_retained() {
        let trace = Trace::default();
        let t = TelemetryFrame {
            seq: 345,
            ..Default::default()
        };
        trace.sample(10, AutonomyMode::QuietSleep, &t);
        trace.sent(10, &[frame_tag::MIC_PCM_16K, 0, 1]);
        trace.sent(10, &[frame_tag::BODY_CMD_JSON, 0, 1]);
        write(&trace, BodyCommand::ClearAudio);
        assert_eq!(trace.page(0, u64::MAX).newest, 0);
        write(
            &trace,
            BodyCommand::SetMotors {
                left: -0.46,
                right: -0.47,
                lift: 0.,
                head: 0.,
                ttl_ms: 102,
            },
        );
        write(
            &trace,
            BodyCommand::SetFace(vector_proto::FaceState {
                emotion: Emotion::Happy,
                overlay_text: Some("omit this".into()),
                ..Default::default()
            }),
        );
        trace.sample(10, AutonomyMode::Idle, &t);
        write(&trace, BodyCommand::EmergencyStop);
        trace.sample(11, AutonomyMode::Charging, &t);
        trace.buffer.lock().unwrap().active_until = Some(Instant::now() - Duration::from_secs(1));
        trace.sample(11, AutonomyMode::Idle, &t);
        let data = serde_json::to_value(trace.page(0, u64::MAX)).unwrap();
        let rows = &data["rows"];
        assert_eq!(rows.as_array().unwrap().len(), 4);
        assert!(!data.to_string().contains("omit this"));
        assert_eq!(rows[0]["command"]["ttl_ms"], 102);
        assert_eq!(rows[1]["data"]["seq"], 345);
        assert_eq!(rows[2]["command"]["type"], "emergency_stop");
        assert_eq!(rows[3]["link"], 11);
    }

    #[test]
    fn an_interruption_during_a_long_charge_reopens_the_trace() {
        let trace = Trace::default();
        let mut t = TelemetryFrame {
            on_charger: true,
            ..Default::default()
        };
        trace.sample(7, AutonomyMode::Charging, &t);
        assert_eq!(trace.page(0, u64::MAX).newest, 0);
        t.on_charger = false;
        trace.sample(7, AutonomyMode::Charging, &t);
        t.on_charger = true;
        trace.sample(7, AutonomyMode::Idle, &t);
        let data = serde_json::to_value(trace.page(0, u64::MAX)).unwrap();
        assert_eq!(data["rows"][0]["data"]["on_charger"], false);
        assert_eq!(data["rows"][1]["data"]["on_charger"], true);
    }

    #[test]
    fn paginated_range_stays_fixed_while_writing_and_exposes_loss() {
        let trace = Trace::default();
        let t = TelemetryFrame::default();
        for _ in 0..PAGE + 3 {
            trace.sample(7, AutonomyMode::ReturningHome, &t);
        }
        let start = trace.page(0, u64::MAX);
        assert_eq!(start.rows.len(), PAGE);
        assert_eq!(start.rows[0].id, 1);
        trace.sample(7, AutonomyMode::ReturningHome, &t);
        let end = trace.page(start.rows.last().unwrap().id, start.newest);
        assert_eq!(end.rows.len(), 3);
        assert_eq!(end.rows.last().unwrap().id, start.newest);
        assert!(trace.page(start.newest, start.newest).rows.is_empty());
        for _ in 0..CAPACITY {
            trace.sample(7, AutonomyMode::VisualDocking, &t);
        }
        let wrapped = trace.page(0, u64::MAX);
        assert_eq!(wrapped.oldest, start.newest + 2);
        assert_eq!(wrapped.rows[0].id, wrapped.oldest);
        assert_eq!(wrapped.newest - wrapped.oldest + 1, CAPACITY as u64);
        assert!(trace.page(0, start.newest).rows.is_empty());
        assert!(trace.page(u64::MAX, u64::MAX).rows.is_empty());
    }

    #[test]
    fn ramp_guard_and_camera_slip_are_separate_observations() {
        let trace = Trace::default();
        let action = NavAction {
            ramp_guard: Some("heading"),
            ..crate::nav_core::failed_stop("ramp_limit")
        };
        let vis = VisionOverlay {
            visual_slip: true,
            ..Default::default()
        };
        trace.decision(
            1,
            &TelemetryFrame::default(),
            &vis,
            true,
            DockStage::BackingOntoDock,
            &action,
            None,
        );
        let row = &serde_json::to_value(trace.page(0, 1)).unwrap()["rows"][0];
        assert_eq!(row["visual_slip"], true);
        assert_eq!(row["ramp_guard"], "heading");
        assert_eq!(row["failure"], "ramp_limit");
    }

    #[test]
    fn decisions_reference_an_exposure_and_sample_without_a_motor_write() {
        let trace = Trace::default();
        let t = TelemetryFrame {
            seq: 6,
            timestamp_ms: 9070,
            ..Default::default()
        };
        let vis = VisionOverlay {
            frame_seq: 15,
            frame_ms: 8812,
            ..Default::default()
        };
        let action = crate::nav_core::failed_stop("dock_tag_not_found");
        trace.decision(1, &t, &vis, false, DockStage::Searching, &action, None);
        let row = &serde_json::to_value(trace.page(0, 1)).unwrap()["rows"][0];
        assert_eq!(row["kind"], "decision");
        assert_eq!(row["packet"], 6);
        assert_eq!(row["frame_ms"], 8812);
        assert_eq!(row["fresh"], false);
        assert_eq!(row["stop"], true);
        assert_eq!(row["failure"], "dock_tag_not_found");
        assert_eq!(row["visual_slip"], false);
        assert!(row.get("ramp_guard").is_none());
        assert!(row.get("command").is_none());
    }
}
