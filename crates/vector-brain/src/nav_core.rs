//! Pure, deterministic virtual-time (`now_ms`) Homing & Visual Docking controllers.
//! Shared verbatim between the real `vector-brain` autonomy loop and the headless `vector-sim`
//! physics simulator so every improvement tested in simulation runs identically on the real robot.

mod center;
mod corridor;
mod lip;
mod pace;
mod plate;
mod ramp;
mod roll;
mod seat;
use roll::RollBrake;

use crate::dock_evidence::{
    pivot_error, rail_aim, tray_pose, ContactDwell, Maneuver, PoseEvidence, StandoffViews,
    TurnAim, LENS_AHEAD_MM, STAGING_BAND_MM, STAGING_LEAD_MM,
};
use crate::map::{normalize_angle, SpatialMap};
use crate::state::{AutonomyMode, VisionOverlay};
use crate::vision::VisualFingerprint;
use std::collections::VecDeque;
use vector_proto::{Emotion, SafetyTrip, TelemetryFrame};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DockStage {
    /// Lower lift & level head pitch so the camera has an unobstructed straight view of the charger icon
    PrePosture,
    /// Turn toward expected charger pose, then scan slowly 360° with docking light if dim
    Searching,
    /// Proportional visual alignment + tapered approach to ideal pre-spin standoff
    Approaching,
    /// Drift-free 3D centerline intercept: drive directly onto the charger's true normal axis
    /// `(forward ≈ 230mm, lateral = 0mm)` computed from 4-corner PnP BEFORE spinning 180°!
    AlignCenterline,
    /// Tight yaw-controlled 180° spin facing outward from the charger
    Spinning180,
    /// Yaw-locked straight reverse onto contacts with partial-contact wiggle & fast rail-snag detection
    BackingOntoDock,
    /// Non-blocking forward pullout with slight lateral shift before retrying
    RetryPullout,
}

impl DockStage {
    pub fn as_str(self) -> &'static str {
        match self {
            DockStage::PrePosture => "pre_posture",
            DockStage::Searching => "searching",
            DockStage::Approaching => "approaching",
            DockStage::AlignCenterline => "align_centerline",
            DockStage::Spinning180 => "spinning_180",
            DockStage::BackingOntoDock => "backing_in",
            DockStage::RetryPullout => "retry_pullout",
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct NavAction {
    /// Optional motor command: (left, right, lift, head, ttl_ms)
    pub motors: Option<(f32, f32, f32, f32, u32)>,
    pub stop_motors: bool,
    pub next_mode: Option<AutonomyMode>,
    pub log: Option<(&'static str, String)>,
    pub face: Option<(Emotion, Option<String>, (f32, f32))>,
    pub dock_stage: Option<&'static str>,
    pub dock_started: bool,
    /// A reverse rail snag can invalidate the pose even with turning encoders.
    pub dock_snag: bool,
    /// First limit hit on the ramp, separate from the stable terminal reason.
    pub ramp_guard: Option<&'static str>,
    /// A sustained speed change can mean slip. Record a loss of map
    /// confidence without inventing a physical obstacle or a stall.
    pub tread_slowdown: bool,
    pub docked_success_ms: Option<u64>,
    pub dock_failed_reason: Option<&'static str>,
    pub nav_failed_reason: Option<(&'static str, String, &'static str)>,
    pub arrived: bool,
}

pub(crate) fn failed_stop(reason: &'static str) -> NavAction {
    NavAction {
        stop_motors: true,
        next_mode: Some(AutonomyMode::Idle),
        dock_stage: Some(reason),
        dock_failed_reason: Some(reason),
        log: Some(("dock", format!("Dock stopped ({reason})"))),
        ..Default::default()
    }
}

fn verify_contact(dwell: &mut ContactDwell, now: u64, t: &TelemetryFrame, elapsed: Option<u64>) -> NavAction {
    let verified = dwell.update(now, t);
    if !dwell.pending() {
        return failed_stop("lost_contact");
    }
    let mut act = NavAction {
        stop_motors: true,
        dock_stage: Some("verifying_contact"),
        ..Default::default()
    };
    if verified {
        act.next_mode = Some(AutonomyMode::Charging);
        act.docked_success_ms = elapsed;
        act.dock_stage = Some(if elapsed.is_some() { "docked" } else { "already_on_power" });
        act.log = Some(("dock", "Charger power stable for five seconds".to_owned()));
    }
    act
}

const MAX_NAV_REPLANS: u8 = 10;
const NAV_TIMEOUT_MS: u64 = 180_000;
const RETURN_HOME_TIMEOUT_MS: u64 = 240_000;
const NAV_WAYPOINT_TIMEOUT_MS: u64 = 15_000;
const NAV_BLOCKED_REPLAN_MS: u64 = 700;

/// Deterministic waypoint-follower & 4-tier Return-Home navigator.
#[derive(Debug, Clone, Default)]
pub struct HomingController {
    active_mode: Option<AutonomyMode>,
    goal: Option<(f32, f32)>,
    started_at_ms: u64,
    wp_since_ms: u64,
    blocked_since_ms: Option<u64>,
    detour_until_ms: Option<u64>,
    detour_dir: f32,
    corridor: corridor::Corridor,
    pace: pace::Pace,
    brake_until_ms: u64,
    review_after_ms: u64,
    replans: u8,
    contact: ContactDwell,
}

impl HomingController {
    pub fn reset(&mut self) {
        self.active_mode = None;
        self.corridor = corridor::Corridor::default();
        self.pace = pace::Pace::default();
        self.brake_until_ms = 0;
        self.review_after_ms = 0;
        self.contact = ContactDwell::default();
        self.goal = None;
        self.blocked_since_ms = None;
        self.detour_until_ms = None;
        self.replans = 0;
    }

    pub fn step(
        &mut self,
        now_ms: u64,
        mode: AutonomyMode,
        telem: &TelemetryFrame,
        vis: &VisionOverlay,
        vision_fresh: bool,
        map: &mut SpatialMap,
        waypoints: &mut VecDeque<(f32, f32)>,
    ) -> NavAction {
        let mut act = NavAction::default();
        let returning = mode == AutonomyMode::ReturningHome;
        self.pace.begin_tick();

        if returning && telem.safety_trip == SafetyTrip::PickedUp {
            self.reset();
            return failed_stop("picked_up");
        }
        // Both entry modes use the same verification path. Keep the first
        // contact sample so a brief touch cannot launch a fresh search.
        if returning && (telem.on_charger || self.contact.pending()) {
            let already = self.active_mode.is_none();
            let new_contact = !already && !self.contact.pending();
            let mut result = verify_contact(&mut self.contact, now_ms, telem,
                (!already).then(|| now_ms.saturating_sub(self.started_at_ms)));
            result.dock_started = new_contact;
            if result.next_mode.is_some() {
                self.reset();
            }
            return result;
        }

        // If close to home (< 520mm where charger icon is rock-solid >= 7px) and ALREADY roughly
        // on the dock centerline (< 110mm off-axis), switch straight into precision VisualDocking!
        // Otherwise let HomingController finish driving to the on-axis staging point first.
        if returning && vision_fresh && vis.charger_detected && map.distance_to_charger_mm() < 520.0
            && !vis.visual_slip && telem.safety_trip == SafetyTrip::None && self.brake_until_ms == 0
        {
            let axis_off = (map.pose.y_mm - map.charger_pose.y_mm).abs();
            if axis_off < 110.0 {
                act.log = Some((
                    "dock",
                    "Charger locked visually on-axis -> entering precision visual docking".to_string(),
                ));
                act.stop_motors = true;
                act.next_mode = Some(AutonomyMode::VisualDocking);
                self.reset();
                return act;
            }
        }

        let pose = map.pose;
        let cur_goal = waypoints.back().copied();
        let goal_changed = match (cur_goal, self.goal) {
            (Some(c), Some(g)) => (c.0 - g.0).hypot(c.1 - g.1) > 60.0,
            _ => false,
        };
        if self.active_mode != Some(mode) || goal_changed {
            self.active_mode = Some(mode);
            self.corridor = corridor::Corridor::default();
            self.pace = pace::Pace::default();
            self.brake_until_ms = 0;
            self.review_after_ms = 0;
            self.goal = cur_goal;
            self.started_at_ms = now_ms;
            self.wp_since_ms = now_ms;
            self.blocked_since_ms = None;
            self.detour_until_ms = None;
            self.replans = 0;
            if cur_goal.is_none() {
                if returning {
                    let (path, strategy) = map.plan_home_path_mm();
                    let n = path.len();
                    self.goal = path.last().copied();
                    *waypoints = path.into();
                    act.log = Some((
                        "dock",
                        format!("Returning home via {} ({} waypoints)", strategy, n),
                    ));
                } else {
                    act.nav_failed_reason = Some((
                        "nav",
                        "No route to destination — not moving".to_string(),
                        "NO ROUTE",
                    ));
                    self.reset();
                    return act;
                }
            }
        }

        let limit = if returning {
            RETURN_HOME_TIMEOUT_MS
        } else {
            NAV_TIMEOUT_MS
        };
        if now_ms.saturating_sub(self.started_at_ms) > limit {
            act.nav_failed_reason = Some((
                "nav",
                format!("Navigation timed out after {} s — stopping", limit / 1000),
                "NAV TIMEOUT",
            ));
            self.reset();
            return act;
        }

        let range = telem.prox.filtered_range_mm();
        self.corridor.observe(now_ms, pose, range);
        // Even a single body stop is significant. Losing sight of a
        // corner, or the stall monitor clearing as the wheels stop,
        // must not immediately reissue the previous forward command.
        if matches!(telem.safety_trip, SafetyTrip::Cliff | SafetyTrip::Stall) {
            self.brake_until_ms = now_ms.saturating_add(NAV_BLOCKED_REPLAN_MS);
            self.blocked_since_ms.get_or_insert(now_ms);
            self.detour_until_ms = None;
            act.stop_motors = true;
            return act;
        }
        if now_ms < self.brake_until_ms {
            act.stop_motors = true;
            return act;
        }
        let retry = std::mem::take(&mut self.brake_until_ms) != 0;
        // Low texture can hide motion for one camera frame. Brake
        // immediately; require persistent optical slip to spend a replan.
        let slip = vision_fresh && vis.visual_slip;
        let front_blocked = range.is_some_and(|d| d < 115)
            || self.corridor.blocked(pose)
            || map.hazard_ahead(130.0);

        // Active reactive obstacle detour during ReturningHome (pivot around chair leg / wall)
        if let Some(until) = self.detour_until_ms {
            if now_ms < until {
                let rem_ms = until.saturating_sub(now_ms);
                if slip {
                    act.stop_motors = true;
                } else if rem_ms > 550 {
                    act.motors = Some((0.42 * self.detour_dir, -0.42 * self.detour_dir, 0.0, 0.0, 220));
                } else {
                    if !front_blocked {
                        act.motors = Some((0.40, 0.40, 0.0, 0.0, 220));
                    } else {
                        act.motors =
                            Some((0.42 * self.detour_dir, -0.42 * self.detour_dir, 0.0, 0.0, 220));
                    }
                }
                return act;
            } else {
                self.detour_until_ms = None;
                self.blocked_since_ms = None;
                self.wp_since_ms = now_ms;
            }
        }

        let next_wp = waypoints.front().copied();
        match next_wp {
            Some((wx, wy)) => {
                let dx = wx - pose.x_mm;
                let dy = wy - pose.y_mm;
                let dist = (dx * dx + dy * dy).sqrt();
                if dist < 95.0 && !retry {
                    waypoints.pop_front();
                    act.stop_motors = front_blocked || slip;
                    self.wp_since_ms = now_ms;
                    return act;
                }
                // A leg can become a confirmed obstacle during the first
                // pivot and leave the beam well before the robot reaches
                // it. Replace a stale route only with a clear A* prefix.
                if returning && !retry && !slip && !front_blocked
                    && self.replans < MAX_NAV_REPLANS
                    && now_ms >= self.review_after_ms
                    && map.distance_to_charger_mm() > 700.
                    && map.obstructed_ahead(&*waypoints)
                {
                    self.review_after_ms = now_ms.saturating_add(1000);
                    let goal = self.goal.unwrap_or((wx, wy));
                    if let Some(clear) = map.try_plan_path_mm(goal.0, goal.1)
                        .filter(|path| !path.is_empty() && !map.obstructed_ahead(path))
                    {
                        self.replans += 1;
                        self.wp_since_ms = now_ms;
                        self.blocked_since_ms = None;
                        self.goal = clear.last().copied();
                        *waypoints = clear.into();
                        act.stop_motors = true;
                        act.log = Some(("dock", "Rerouting around a newly mapped obstacle".into()));
                        return act;
                    }
                }
                let desired_yaw = dy.atan2(dx);
                let err = normalize_angle(desired_yaw - pose.yaw_rad);
                let blocked_now = retry || slip || (front_blocked && err.abs() <= 0.35);
                if blocked_now {
                    if self.blocked_since_ms.is_none() {
                        self.blocked_since_ms = Some(now_ms);
                    }
                } else {
                    self.blocked_since_ms = None;
                }
                let blocked = self
                    .blocked_since_ms
                    .map_or(false, |t| now_ms.saturating_sub(t) >= NAV_BLOCKED_REPLAN_MS);
                let wp_stuck = now_ms.saturating_sub(self.wp_since_ms) >= NAV_WAYPOINT_TIMEOUT_MS;
                if blocked || wp_stuck {
                    // Do not let the previous motor lease run through a replan.
                    act.stop_motors = true;
                    let goal = self.goal.unwrap_or((wx, wy));
                    if returning && !retry && !slip && blocked
                        && (goal.0 - pose.x_mm).hypot(goal.1 - pose.y_mm) < 250.0
                    {
                        waypoints.clear();
                        return act;
                    }
                    if returning && self.replans < MAX_NAV_REPLANS {
                        let (path, strategy) = map.plan_home_path_mm();
                        self.replans += 1;
                        self.wp_since_ms = now_ms;
                        self.blocked_since_ms = None;
                        self.goal = path.last().copied();
                        *waypoints = path.into();
                        if blocked {
                            self.detour_dir = corridor::turn_left_motor(pose, map.charger_pose, waypoints, self.replans);
                            self.detour_until_ms = Some(now_ms + 1150);
                        }
                        act.log = Some((
                            "dock",
                            format!(
                                "Return route blocked — replanned via {} ({}/{})",
                                strategy, self.replans, MAX_NAV_REPLANS
                            ),
                        ));
                        return act;
                    }
                    let plan = if !returning && self.replans < MAX_NAV_REPLANS {
                        map.try_plan_path_mm(goal.0, goal.1)
                    } else {
                        None
                    };
                    match plan {
                        Some(path) => {
                            self.replans += 1;
                            self.wp_since_ms = now_ms;
                            self.blocked_since_ms = None;
                            self.goal = path.last().copied();
                            *waypoints = path.into();
                            act.log = Some((
                                "nav",
                                format!("Route blocked — replanned ({}/{})", self.replans, MAX_NAV_REPLANS),
                            ));
                        }
                        None => {
                            let msg = if self.replans >= MAX_NAV_REPLANS {
                                format!("Still blocked after {} replans — stopping", MAX_NAV_REPLANS)
                            } else {
                                "No route around the obstacle — stopping".to_string()
                            };
                            act.nav_failed_reason = Some(("nav", msg, "NAV BLOCKED"));
                            self.reset();
                        }
                    }
                    return act;
                }
                if slip {
                    act.stop_motors = true;
                } else if err.abs() > 0.35 {
                    let s = err.signum();
                    act.motors = Some((-0.42 * s, 0.42 * s, 0.0, 0.0, 250));
                } else if front_blocked {
                    act.stop_motors = true;
                } else {
                    let turn = (err * 0.65).clamp(-0.22, 0.22);
                    if returning && turn.abs() <= 0.12 && self.pace.slow(telem) {
                        self.brake_until_ms = now_ms.saturating_add(NAV_BLOCKED_REPLAN_MS);
                        self.blocked_since_ms = Some(now_ms);
                        act.stop_motors = true;
                        act.tread_slowdown = true;
                        act.log = Some(("dock", "Treads slowed under steady drive, braking before replan".into()));
                        return act;
                    }
                    act.motors = Some((
                        (0.46 - turn).clamp(-0.65, 0.65),
                        (0.46 + turn).clamp(-0.65, 0.65),
                        0.0,
                        0.0,
                        250,
                    ));
                }
            }
            None => {
                act.stop_motors = true;
                if returning {
                    act.next_mode = Some(AutonomyMode::VisualDocking);
                    self.reset();
                } else {
                    act.arrived = true;
                    act.next_mode = Some(AutonomyMode::Idle);
                    self.reset();
                }
            }
        }
        act
    }
}

/// The saved dock axis only gives a coarse estimate. Once two images
/// establish a physical target we can steer closer before re-acquiring it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StagingSource {
    Axis,
    Plate,
    Tray,
}

impl StagingSource {
    fn tolerance_mm(self) -> f32 {
        match self {
            Self::Axis => 34.,
            Self::Plate | Self::Tray => 13.,
        }
    }
}

/// Deterministic 7-stage precision Visual Docking state machine with 4-corner 3D centerline intercept.
#[derive(Debug, Clone)]
pub struct DockingController {
    pub stage: DockStage,
    pub active: bool,
    pub retries: u8,
    stage_since_ms: u64,
    started_at_ms: u64,
    spin_target_yaw: f32,
    turn_aim: Option<TurnAim>,
    settle_after_ms: u64,
    still_at: Option<(u32, u64)>,
    observe_after_ms: u64,
    standoff: StandoffViews,
    clearance_start: Option<(u64, [i32; 2], f32)>,
    clearance_count: u8,
    level_floor: lip::Floor,
    pullout: lip::Pullout,
    next_head_ms: u64,
    last_head_pitch: Option<f32>,
    rev_start_enc: Option<[i32; 2]>,
    roll_brake: Option<RollBrake>,
    seating: Option<seat::Seating>,
    tagged: bool,
    printed_id_required: bool,
    center_tag: center::Center,
    confirmed_tray: bool,
    paired_turn: bool,
    ramp_entry: ramp::Entry,
    crossing: Option<ramp::Crossing>,
    checked_ramp_at: Option<(u64, [i32; 2])>,
    rev_max_mm: f32,
    rev_trim: f32,
    rev_trim_seq: Option<u32>,
    rev_anchor_enc: Option<[i32; 2]>,
    rev_l_progress_ms: u64,
    rev_r_progress_ms: u64,
    approach_lost_since_ms: Option<u64>,
    loss_nudged: bool,
    last_seen_cx: f32,
    last_seen_dist: f32,
    evidence: PoseEvidence,
    contact: ContactDwell,
    began_on_power: bool,
    partial_since: Option<u64>,
    rejected_since: Option<u64>,
    waiting_for_plate: Option<u64>,
    extra_look: Option<plate::Look>,
    used_extra_look: bool,
    align_goal_xy: (f32, f32),
    align_charger_xy: (f32, f32),
    align_turning_to_charger: bool,
    staging_source: StagingSource,
    visually_staged: bool,
    align_maneuvers: u8,
    search_relocates: u8,
    search_dir: f32,
    search_swept_rad: f32,
    search_last_yaw: Option<f32>,
    retry_shift_dir: f32,
    retry_anchor_yaw: f32,
    last_attempt_axis_err: Option<f32>,
}

impl Default for DockingController {
    fn default() -> Self {
        Self {
            stage: DockStage::PrePosture,
            active: false,
            retries: 0,
            stage_since_ms: 0,
            started_at_ms: 0,
            spin_target_yaw: 0.0,
            turn_aim: None,
            settle_after_ms: 0,
            still_at: None,
            observe_after_ms: 0,
            standoff: StandoffViews::default(),
            clearance_start: None,
            clearance_count: 0,
            level_floor: lip::Floor::default(),
            pullout: lip::Pullout::default(),
            next_head_ms: 0,
            last_head_pitch: None,
            rev_start_enc: None,
            roll_brake: None,
            seating: None,
            tagged: false,
            printed_id_required: false,
            center_tag: center::Center::default(),
            confirmed_tray: false,
            paired_turn: false,
            ramp_entry: ramp::Entry::default(),
            crossing: None,
            checked_ramp_at: None,
            rev_max_mm: 270.0,
            rev_trim: 0.0,
            rev_trim_seq: None,
            rev_anchor_enc: None,
            rev_l_progress_ms: 0,
            rev_r_progress_ms: 0,
            approach_lost_since_ms: None,
            loss_nudged: false,
            last_seen_cx: 0.0,
            last_seen_dist: 400.0,
            evidence: PoseEvidence::default(),
            contact: ContactDwell::default(),
            began_on_power: false,
            partial_since: None,
            rejected_since: None,
            waiting_for_plate: None,
            extra_look: None,
            used_extra_look: false,
            align_goal_xy: (0.0, 0.0),
            align_charger_xy: (0.0, 0.0),
            align_turning_to_charger: false,
            staging_source: StagingSource::Axis,
            visually_staged: false,
            align_maneuvers: 0,
            search_relocates: 0,
            search_dir: 1.0,
            search_swept_rad: 0.0,
            search_last_yaw: None,
            retry_shift_dir: 1.0,
            retry_anchor_yaw: 0.0,
            last_attempt_axis_err: None,
        }
    }
}

impl DockingController {
    pub(crate) fn relative_aim(&self, pose: crate::map::Pose2D) -> Option<crate::dock_trace::Aim> {
        if !matches!(self.stage, DockStage::Spinning180 | DockStage::BackingOntoDock) {
            return None;
        }
        let (forward_mm, left_mm, rail_midpoint) = self.turn_aim?.relative(pose);
        let (s, c) = (self.spin_target_yaw - pose.yaw_rad).sin_cos();
        let turn_remaining_rad = s.atan2(c);
        if !forward_mm.is_finite() || !left_mm.is_finite() || !turn_remaining_rad.is_finite() {
            return None;
        }
        Some(crate::dock_trace::Aim {
            source: if self.confirmed_tray {
                "stripe"
            } else if self.paired_turn {
                "paired"
            } else {
                "plaque"
            },
            rail_midpoint,
            forward_mm,
            left_mm,
            turn_remaining_rad,
        })
    }

    /// A decoded ID 0 identifies this dock for the rest of this return,
    /// including retries facing away from the charger.
    pub fn requires_tag(&self) -> bool {
        self.tagged || self.printed_id_required
    }

    /// Pin identity from the first observation of a marked short survey.
    /// A camera frame must still supply the marker and the physical plaque.
    pub fn require_printed_id(&mut self) {
        self.printed_id_required = true;
    }

    pub fn dim_retry(&self, now_ms: u64) -> crate::vision::DimRetry {
        use crate::vision::DimRetry;
        // A faint print can disappear as soon as a sweep finishes.
        // Permit the same read after braking at long range. Keep it out
        // of every close-range, clearance and recovery decision.
        let far = self.stage == DockStage::Approaching
            && self.tagged && self.approach_lost_since_ms.is_some()
            && self.last_seen_dist >= 290.
            && self.waiting_for_plate.is_none() && self.rejected_since.is_none()
            && self.clearance_start.is_none() && self.retries == 0
            && now_ms >= self.observe_after_ms;
        if self.printed_id_required && (self.stage == DockStage::Searching || far) {
            DimRetry::FindPrint
        } else if self.check_dim_plate(now_ms) {
            DimRetry::CheckPlate
        } else {
            DimRetry::None
        }
    }

    /// Allow a different exposure analysis only during a stopped,
    /// close-range check of an already identified, marked charger.
    /// Leave time for unmodified frames to arrive after braking.
    pub fn check_dim_plate(&self, now_ms: u64) -> bool {
        if self.extra_look.is_some() {
            return self.in_extra_look(now_ms);
        }
        self.printed_id_required && self.tagged && self.stage == DockStage::Approaching
            && self.waiting_for_plate.is_some_and(|t| {
                t >= self.observe_after_ms && t >= self.stage_since_ms
                    && (300..=1200).contains(&now_ms.saturating_sub(t))
            })
    }

    /// Signed yaw error from the commanded outward heading while reversing.
    /// A residual spin error is already present before either tread moves.
    pub fn reverse_heading_error(&self, yaw_rad: f32) -> f32 {
        normalize_angle(yaw_rad - self.spin_target_yaw)
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn step(
        &mut self,
        now_ms: u64,
        telem: &TelemetryFrame,
        vis: &VisionOverlay,
        vision_fresh: bool,
        head_pitch_rad: f32,
        latest_fp: Option<&VisualFingerprint>,
        map: &mut SpatialMap,
    ) -> NavAction {
        let mut act = NavAction::default();

        if !self.active {
            self.active = true;
            self.started_at_ms = now_ms;
            self.stage = DockStage::PrePosture;
            self.stage_since_ms = now_ms;
            self.retries = 0;
            self.rev_anchor_enc = None;
            self.approach_lost_since_ms = None;
            self.began_on_power = telem.on_charger;
            act.dock_started = !self.began_on_power;
            act.dock_stage = Some(self.stage.as_str());
        }

        let elapsed = now_ms.saturating_sub(self.started_at_ms);
        if elapsed >= 120_000 || telem.safety_trip == SafetyTrip::PickedUp {
            self.reset();
            return failed_stop(if elapsed >= 120_000 { "dock_deadline" } else { "picked_up" });
        }
        if telem.on_charger || self.contact.pending() {
            let result = verify_contact(&mut self.contact, now_ms, telem,
                (!self.began_on_power).then_some(elapsed));
            if result.next_mode.is_some() {
                self.reset();
            }
            return result;
        }

        if !vis.visual_slip && !matches!(self.stage, DockStage::BackingOntoDock | DockStage::RetryPullout) {
            self.level_floor.observe(telem);
        }

        let pose = map.pose;
        let charger_pose = map.charger_pose;
        // After a failed reverse the estimated position may be behind
        // the wall. The heading of that reverse is still a useful reference
        // during the short pullout. Reject a plausible-looking furniture
        // crop facing out into the room, regardless of the map origin.
        let range = telem.prox.filtered_range_mm();
        let wrong_way = self.retries > 0 && self.stage == DockStage::Searching
            && vis.charger_source != "apriltag" && {
                let bearing = (vis.charger_cx_norm * (crate::charger_pose::POSE_HFOV_RAD * 0.5).tan()).atan();
                let inward = self.retry_anchor_yaw + std::f32::consts::PI;
                normalize_angle(pose.yaw_rad - bearing - inward).abs() > 1.1
            };
        let inconsistent = wrong_way
            || range.is_some_and(|d| d < 190 && vis.charger_dist_mm > 330.)
            || (self.retries > 0 && vis.charger_dist_mm > 425.);
        let source_ok = if self.printed_id_required {
            vis.charger_source == "apriltag"
                && vis.detected_tags.iter().any(|t| t.id == 0 && t.bit_errors <= 1)
        } else {
            !self.tagged || vis.charger_source == "apriltag"
        };
        let charger_seen = if source_ok && vis.charger_detected && !inconsistent && vision_fresh && vis.frame_seq != 0
            && vis.frame_ms <= now_ms && now_ms - vis.frame_ms <= 700 {
            if vis.charger_source == "apriltag" {
                true
            } else if matches!(vis.charger_source.as_str(),
                "charger_cnn" | "native_chevron" | "visual_memory") {
                // Nearby furniture can fill a classifier box for multiple
                // exposures. Require a fitted plaque before a terminal maneuver.
                // Far crops can guide the initial approach when the map agrees.
                if let Some(p) = vis.charger_pose_3d {
                    p.reproj_err_px <= 2.5 && p.forward_mm > 0.0 && p.forward_mm.is_finite()
                        && p.lateral_mm.is_finite()
                        // Oblique furniture edges in two real scans fitted
                        // a plane whose lateral offset exceeded its depth.
                        && !(p.lateral_mm.abs() > 240.0 && p.lateral_mm.abs() > 1.2 * p.forward_mm)
                } else {
                    let dx = charger_pose.x_mm - pose.x_mm;
                    let dy = charger_pose.y_mm - pose.y_mm;
                    let seen_yaw = pose.yaw_rad - vis.charger_cx_norm.atan();
                    // A map that puts the body behind the backplate after
                    // slipping on the ramp cannot corroborate a distant crop.
                    let outward = -dx * charger_pose.yaw_rad.cos() - dy * charger_pose.yaw_rad.sin();
                    self.retries == 0 && outward >= 0.0
                        && vis.charger_dist_mm >= 270.0 && dx.hypot(dy) >= 60.0
                        && normalize_angle(seen_yaw - dy.atan2(dx)).abs() < 0.75
                }
            } else {
                false
            }
        } else {
            false
        };
        // Low-battery voltage torque compensation: at 3.66V LiPo sag (~0.78x torque), boost motor
        // commands proportionally so turns and one-wheel micro-pivots still break tread stiction!
        let batt_boost = if telem.battery_volts > 2.5 && telem.battery_volts < 3.76 {
            (3.92 / telem.battery_volts).clamp(1.0, 1.24)
        } else {
            1.0
        };

        if !self.tagged && charger_seen && vis.charger_source == "apriltag"
            && matches!(self.stage, DockStage::Searching | DockStage::Approaching) {
            self.tagged = true;
            // A classifier crop must not serve as the first of two tag views.
            self.standoff = StandoffViews::default();
            self.evidence = PoseEvidence::default();
        }
        // Paper is a search landmark. Even an accurate pose can describe
        // a displaced mount rather than the axis of the physical rails.
        // Only the backplate beneath the ID can authorize a close maneuver.
        let is_tag = vis.charger_source == "apriltag";
        let paired = is_tag && vis.detected_tags.iter()
            .any(|t| t.id == 0 && t.bit_errors <= 1 && t.paired);
        let rail_reference = charger_seen && (!is_tag || paired);
        if let Some(action) = self.wait_for_plate(now_ms, telem, vis, paired && charger_seen) {
            return action;
        }
        let agreed_pose = self.evidence.update(now_ms, vis, rail_reference);
        let stripe = tray_pose(vis).filter(|_| rail_reference);
        let fresh_pose_3d = stripe.or(vis.charger_pose_3d).filter(|_| {
            rail_reference && vis.frame_seq != 0 && vis.frame_ms <= now_ms && now_ms - vis.frame_ms <= 700
        });

        if !charger_seen || fresh_pose_3d.is_some() || self.stage != DockStage::Approaching {
            self.center_tag.clear();
        }

        // A single 65 ms pulse changed resting pitch by 0.26 rad.
        // Do not chase transient acceleration while turning or on the ramp.
        let head_level_cmd = 0.0;
        match self.stage {
            DockStage::PrePosture => {
                let head_err = 0.20 - head_pitch_rad;
                let age = now_ms.saturating_sub(self.stage_since_ms);
                let at_target = head_err.abs() <= 0.12;
                let settled = now_ms >= self.next_head_ms;
                act.face = Some((Emotion::Docking, Some("LEVELING".to_string()), (0.0, 0.0)));
                if !at_target && settled && age < 4600 && head_err.is_finite() {
                    // A second short observation distinguishes slow heads from
                    // fast ones. Never increase the pulse against a stuck head.
                    let slow = self.last_head_pitch.is_some_and(|prev| {
                        let delta = (head_pitch_rad - prev) * head_err.signum();
                        (0.015..0.095).contains(&delta)
                    });
                    let (ttl, wait) = if slow && head_err.abs() > 0.17 {
                        (90, 400)
                    } else if head_err.abs() > 0.21 {
                        (65, 620)
                    } else {
                        (50, 620)
                    };
                    self.last_head_pitch = Some(head_pitch_rad);
                    self.next_head_ms = now_ms + wait;
                    act.motors = Some((0.0, 0.0, -0.70, 0.48 * head_err.signum(), ttl));
                } else {
                    act.motors = Some((0.0, 0.0, -0.70, 0.0, 220));
                }
                if settled && ((at_target && age >= 450) || age >= 4600) {
                    let dx = charger_pose.x_mm - pose.x_mm;
                    let dy = charger_pose.y_mm - pose.y_mm;
                    // After encoder slip, the map may put the chassis behind
                    // the plaque. Bias just the first sweep by the dock normal.
                    let behind = dx * charger_pose.yaw_rad.cos() + dy * charger_pose.yaw_rad.sin();
                    let bear = if behind > 60.0 && dx.hypot(dy) < 800.0 {
                        charger_pose.yaw_rad + std::f32::consts::PI
                    } else {
                        dy.atan2(dx)
                    };
                    let err = normalize_angle(bear - pose.yaw_rad);
                    self.search_dir = if err.abs() > 0.12 { err.signum() } else { 1.0 };
                    self.stage = DockStage::Searching;
                    self.stage_since_ms = now_ms;
                    act.dock_stage = Some(self.stage.as_str());
                }
            }
            DockStage::Searching => {
                act.face = Some((Emotion::Docking, Some("FINDING DOCK".to_string()), (0.0, 0.0)));
                let elapsed = now_ms.saturating_sub(self.stage_since_ms);
                if elapsed < 200 || self.search_last_yaw.is_none() {
                    self.search_swept_rad = 0.0;
                    self.search_last_yaw = Some(pose.yaw_rad);
                } else if let Some(prev_y) = self.search_last_yaw {
                    self.search_swept_rad += normalize_angle(pose.yaw_rad - prev_y).abs();
                    self.search_last_yaw = Some(pose.yaw_rad);
                }

                let full_360_done = self.search_swept_rad >= std::f32::consts::TAU + 0.30
                    || elapsed > 22_000
                    || (elapsed > 9000 && self.search_swept_rad < 0.70);

                if charger_seen {
                    act.stop_motors = true;
                    // A move to the staging point can outlast a previous
                    // rail rejection. A newly paired exposure from this
                    // search starts a fresh stationary verification window.
                    // Keep the tag-only brake and never extend on a repeat.
                    if self.rejected_since.is_some() && paired
                        && fresh_pose_3d.is_some() && vis.frame_ms >= self.stage_since_ms {
                        self.rejected_since = Some(now_ms);
                    }
                    self.stage = DockStage::Approaching;
                    self.stage_since_ms = now_ms;
                    self.approach_lost_since_ms = None;
                    self.search_last_yaw = None;
                    self.last_seen_cx = vis.charger_cx_norm;
                    self.standoff = StandoffViews::default();
                    self.observe_after_ms = now_ms + 70;
                    act.dock_stage = Some(self.stage.as_str());
                    act.log = Some((
                        "dock",
                        format!(
                            "Charger locked via {} (cx={:.2}, dist={:.0}mm) -> approaching",
                            vis.charger_source, vis.charger_cx_norm, vis.charger_dist_mm
                        ),
                    ));
                } else if full_360_done && self.printed_id_required {
                    self.reset();
                    return failed_stop("dock_tag_not_found");
                } else if full_360_done && self.search_relocates < 4 {
                    // Finished a true gyro-verified 360° step-scan (or snagged mid-spin) without
                    // seeing the dock: relocate to a clearer vantage!
                    self.search_relocates += 1;
                    self.search_last_yaw = None;
                    self.stage = DockStage::RetryPullout;
                    self.stage_since_ms = now_ms;
                    act.dock_stage = Some(self.stage.as_str());
                    act.log = Some((
                        "dock",
                        format!(
                            "360° scan ({:.0}deg) missed dock -> relocating to clearer vantage ({}/4)",
                            self.search_swept_rad.to_degrees(),
                            self.search_relocates
                        ),
                    ));
                } else if full_360_done || elapsed > 26_000 {
                    act.log = Some(("dock", "Dock not found in 360 scan; pausing".to_string()));
                    act.stop_motors = true;
                    act.next_mode = Some(AutonomyMode::Idle);
                    act.dock_stage = Some("search_timeout");
                    act.dock_failed_reason = Some("not_found");
                    act.face = Some((Emotion::Curious, Some("NO DOCK SEEN".to_string()), (0.0, 0.0)));
                    self.reset();
                } else {
                    // STILL-FIRST latency & blur-safe pulsed step-scan (800ms cycle):
                    // 1) Freeze immediately on single-frame glimpse (`vis.charger_glimpse`) so Frame #2 confirms!
                    // 2) Wait 600ms DEAD STILL FIRST (> 200ms post-turn frame + 300ms camera lag),
                    //    then fire a 200ms @ +-0.50*batt_boost pulse (~18-20 deg on real skid-steer hardwood!).
                    let phase_ms = elapsed % 800;
                    // A verified tray lies behind us after the pullout. On
                    // bare floor the first part of the turn cannot put the
                    // plaque near the center of view. Return to still-frame
                    // scanning well before reaching the expected bearing.
                    let facing_out = self.confirmed_tray && self.retries > 0
                        && elapsed < 1200 && self.search_swept_rad < 1.24
                        && normalize_angle(pose.yaw_rad - self.retry_anchor_yaw).abs() < 1.24
                        && telem.cliffs.iter().all(|&c| c > 300)
                        && telem.cliff_mask == 0 && telem.cliff_gray_mask == 0
                        && telem.safety_trip == SafetyTrip::None
                        && range.is_none_or(|d| d > 130) && !vis.visual_slip;
                    if source_ok && vis.charger_glimpse && !vis.charger_detected && vision_fresh {
                        act.motors = Some((0.0, 0.0, 0.0, head_level_cmd, 220));
                    } else if facing_out {
                        let speed = self.search_dir * 0.46;
                        act.motors = Some((-speed, speed, 0.0, head_level_cmd, 155));
                    } else if phase_ms >= 600 {
                        let spd = (0.50 * batt_boost).min(0.64);
                        act.motors = Some((-spd * self.search_dir, spd * self.search_dir, 0.0, head_level_cmd, 210));
                    } else {
                        act.motors = Some((0.0, 0.0, 0.0, head_level_cmd, 220));
                    }
                }
            }
            DockStage::Approaching => {
                // Reposition only after a close plaque and the proximity
                // sensor agree. Keep each reverse pulse short and demand a
                // new view before extending it. Never pivot against a tray.
                if let Some((start, origin, yaw)) = self.clearance_start {
                    let left = origin[0].abs_diff(telem.encoders[0].pos) as f32 * 0.1269;
                    let right = origin[1].abs_diff(telem.encoders[1].pos) as f32 * 0.1269;
                    let err = normalize_angle(yaw - pose.yaw_rad);
                    let floor = telem.cliffs[2..].iter().all(|&v| v > 300)
                        && telem.cliff_mask == 0 && telem.cliff_gray_mask == 0;
                    let done = left.max(right) >= 85.0
                        || range.is_some_and(|d| d >= 193)
                        || fresh_pose_3d.is_some_and(|p| p.forward_mm >= 177.0);
                    let expired = now_ms.saturating_sub(start) > 5800;
                    if !floor || err.abs() > 0.23 || (left-right).abs() > 22.0
                        || telem.safety_trip != SafetyTrip::None || vis.visual_slip
                        || telem.imu.accel_g[1].abs() > 0.2 {
                        self.reset();
                        return failed_stop("clearance_blocked");
                    }
                    if done || expired {
                        self.clearance_start = None;
                        self.standoff = StandoffViews::default();
                        self.observe_after_ms = now_ms + 90;
                        self.approach_lost_since_ms = None;
                        act.stop_motors = true;
                        act.dock_stage = Some(self.stage.as_str());
                        act.log = Some(("dock",format!("Standoff reset after {:.0}mm", (left+right)*0.5)));
                    } else if vis.frame_ms >= self.observe_after_ms && charger_seen
                        && fresh_pose_3d.is_some_and(|p| p.dist_mm < 225.)
                        && range.is_some_and(|d| (65..195).contains(&d)) {
                        let corr = (err*0.7).clamp(-0.09,0.09);
                        self.observe_after_ms = now_ms + 285;
                        act.motors = Some((-0.45-corr,-0.45+corr,0.,0.,180));
                    } else if now_ms.saturating_add(95) > self.observe_after_ms {
                        act.stop_motors = true;
                    }
                    return act;
                }
                // A delayed image from before the last turn must never
                // trigger another pulse or a blind reverse.
                if charger_seen && vis.frame_ms < self.observe_after_ms {
                    act.stop_motors = true;
                    return act;
                }
                if !charger_seen {
                    self.standoff = StandoffViews::default();
                    let lost_since = *self.approach_lost_since_ms.get_or_insert(now_ms);
                    let lost_ms = now_ms.saturating_sub(lost_since);
                    // Hold DEAD STILL while crisp frames flush the 300ms camera pipeline; if the
                    // charger was near the edge (`|last_seen_cx| > 0.42`) and still missing after
                    // 1000ms, fire one gentle nudge toward `last_seen_cx` to pull it back in view!
                    if self.tagged && self.rejected_since.is_some() {
                        // Do not fall back to a blind search nudge when a close
                        // ID-only observation vanishes or becomes stale.
                        if self.rejected_since.is_some_and(|ms| now_ms.saturating_sub(ms)>1200) {
                            return self.missing_plate(now_ms, telem, vis, "tag_pose_missing");
                        }
                        act.stop_motors = true;
                        return act;
                    }
                    if !self.tagged && vision_fresh && (!source_ok || !vis.charger_glimpse) && !self.loss_nudged
                        && self.last_seen_cx.abs() > 0.42
                        && (1000..1500).contains(&lost_ms)
                    {
                        self.loss_nudged = true;
                        self.observe_after_ms = now_ms + 200;
                        let s = self.last_seen_cx.signum();
                        let p = (0.42 * batt_boost).min(0.56);
                        act.motors = Some((p * s, -p * s, 0.0, head_level_cmd, 120));
                    } else if self.tagged {
                        act.stop_motors = true;
                    } else {
                        act.motors = Some((0.0, 0.0, 0.0, head_level_cmd, 220));
                    }
                    if lost_ms > 2800 {
                        self.search_dir = if self.last_seen_cx.abs() > 0.1 {
                            -self.last_seen_cx.signum()
                        } else {
                            1.0
                        };
                        self.stage = DockStage::Searching;
                        self.stage_since_ms = now_ms;
                        self.approach_lost_since_ms = None;
                        self.evidence = PoseEvidence::default();
                        act.dock_stage = Some(self.stage.as_str());
                        act.log = Some(("dock", format!("Approach lock lost for {lost_ms}ms, entering search")));
                    }
                    return act;
                }
                // RetryPullout assumes that the back of the robot faces
                // the dock. It drives forward, so never enter it while facing
                // a close plaque on a repeat approach.
                if vis.visual_slip || now_ms.saturating_sub(self.stage_since_ms) > 18_000 {
                    act.stop_motors = true;
                    self.stage = DockStage::Searching;
                    self.stage_since_ms = now_ms;
                    self.search_last_yaw = None;
                    self.standoff = StandoffViews::default();
                    self.evidence = PoseEvidence::default();
                    act.dock_stage = Some(self.stage.as_str());
                    act.log = Some(("dock", "Approach stalled, stopping for a new view".into()));
                    return act;
                }
                self.approach_lost_since_ms = None;
                self.loss_nudged = false;
                // The fitted plaque corners locate the bearing more precisely
                // than the classifier's winning crop, especially near saturation.
                let cx = fresh_pose_3d.filter(|p| {
                    p.tz_mm > 0.0 && p.tx_mm.is_finite() && p.reproj_err_px <= 1.35
                        && p.forward_mm <= 300.0
                }).map_or(vis.charger_cx_norm, |p| {
                    p.tx_mm / (p.tz_mm * (crate::charger_pose::POSE_HFOV_RAD * 0.5).tan())
                });
                let est_dist = if let Some(p3) = fresh_pose_3d {
                    p3.forward_mm
                } else if vis.charger_dist_mm > 30.0 {
                    vis.charger_dist_mm
                } else if let Some(d) = telem.prox.filtered_range_mm() {
                    d as f32
                } else {
                    400.0
                };
                self.last_seen_cx = cx;
                self.last_seen_dist = est_dist;

                // An ID is useful for search even if a partly visible or
                // distorted square cannot provide a safe reverse pose.
                if is_tag && fresh_pose_3d.is_none() && (est_dist < 255.
                    || range.is_some_and(|mm| mm < 185)) {
                    self.standoff = StandoffViews::default();
                    if let Some(correction) = self.center_tag.observe(now_ms, telem, vis) {
                        self.observe_after_ms = now_ms + 330;
                        self.rejected_since = None;
                        self.evidence = PoseEvidence::default();
                        return correction;
                    }
                    act.stop_motors = true;
                    act.dock_stage = Some("checking_axis");
                    let start = *self.rejected_since.get_or_insert(now_ms);
                    if !paired && self.printed_id_required {
                        self.waiting_for_plate = Some(start);
                    }
                    if now_ms.saturating_sub(start) > 1200 {
                        return self.missing_plate(now_ms, telem, vis, if vis.charger_pose_3d.is_some() && !paired {
                            "tag_house_missing"
                        } else {
                            "tag_pose_missing"
                        });
                    }
                    return act;
                }

                if est_dist < 145. && cx.abs() < 0.36 && self.clearance_count < 2
                    && range.is_some_and(|d| (65..165).contains(&d))
                    && fresh_pose_3d.is_some_and(|p| p.dist_mm < 165. && p.tz_mm > 60.) {
                    act.stop_motors = true;
                    act.dock_stage = Some("confirming_standoff");
                    if self.standoff.accept(vis, fresh_pose_3d.unwrap(), Maneuver::Setback).is_some() {
                        self.clearance_start = Some((now_ms,
                            [telem.encoders[0].pos, telem.encoders[1].pos], pose.yaw_rad));
                        self.clearance_count += 1;
                        self.observe_after_ms = now_ms;
                        self.standoff = StandoffViews::default();
                        act.log = Some(("dock",format!("Too close to pivot at {est_dist:.0}mm, restoring standoff")));
                    }
                    return act;
                }

                // TRUE CENTERLINE INTERCEPT (mirror-flip-safe!):
                // 1) Primary (zero +-phi ambiguity at ALL distances!): when `retries == 0` and
                //    BMI160 gyro shows Vector approaching at 11..44 deg off the charger's normal
                //    (`|ray_axis_err| in 0.19..0.78`), compute the position-drift-immune staging
                //    point `210mm` out along `charger_pose.yaw_rad` from the live visual charger ray!
                // 2) Secondary (for kidnapped/high-drift retries): only trust 4-corner planar-PnP
                //    `lateral_mm` when close (`forward_mm <= 235mm` where foreshortening SNR > 1.5px),
                //    centered (`|cx| <= 0.20`, low barrel distortion), tight fit (`err <= 1.3px`),
                //    AND 2 consecutive frames agree on `lateral_mm` within 28mm (kills +-phi flips!).
                let dock_in_yaw = normalize_angle(charger_pose.yaw_rad + std::f32::consts::PI);
                let axis_err = normalize_angle(pose.yaw_rad - dock_in_yaw);
                let ray_yaw = pose.yaw_rad - (cx * (crate::charger_pose::POSE_HFOV_RAD * 0.5).tan()).atan();
                let ray_axis_err = normalize_angle(ray_yaw - dock_in_yaw);

                // A small accumulated gyro error is enough to trigger a blind
                // lateral maneuver at the dock. A well-centered close plaque
                // with a feasible rail entry should retain visual control.
                let viable_close_pose = fresh_pose_3d.is_some_and(|p| {
                    p.forward_mm <= 245.0 && p.lateral_mm.abs() <= 20.0
                        && (p.reproj_err_px <= 1.35 || (paired && p.forward_mm <= 215.
                            && p.reproj_err_px <= 1.60)) && rail_aim(p).is_some()
                });
                // Require agreement on the maneuver as well as the pose.
                // Alternating stripe and plaque fits can place the robot on
                // opposite sides of the entry window on successive frames.
                if let Some(p) = stripe.filter(|_| cx.abs() <= 0.21 && est_dist <= 246.0) {
                    let off = pivot_error(p);
                    if off.abs() > STAGING_BAND_MM {
                        if self.align_maneuvers >= 3 {
                            self.reset();
                            return failed_stop("tray_off_axis");
                        }
                        let Some(pair) = self.standoff.accept(vis, p, Maneuver::Recenter) else {
                            act.stop_motors = true;
                            act.dock_stage = Some("checking_axis");
                            return act;
                        };
                        let (sn,cn) = pair.normal_yaw_rad.sin_cos();
                        let (s,c) = pose.yaw_rad.sin_cos();
                        let point = |fwd:f32, right:f32| (
                            pose.x_mm + fwd*c + right*s,
                            pose.y_mm + fwd*s - right*c,
                        );
                        // Leave enough longitudinal room for a diagonal
                        // setback instead of trying to turn nearly sideways
                        // while hemmed in by the sides of the alcove.
                        let fwd = pair.tz_mm + LENS_AHEAD_MM;
                        let gap = (55.0 + 0.55 * pivot_error(pair).abs()).min(92.0);
                        let stand = (pair.forward_mm + LENS_AHEAD_MM * cn + gap).clamp(240.0, 328.0);
                        self.align_charger_xy = point(fwd, pair.tx_mm);
                        self.align_goal_xy = point(
                            fwd - stand * cn + STAGING_LEAD_MM * sn,
                            pair.tx_mm + stand * sn + STAGING_LEAD_MM * cn,
                        );
                        self.align_turning_to_charger=false;
                        self.staging_source = StagingSource::Tray;
                        self.align_maneuvers+=1;
                        self.stage=DockStage::AlignCenterline;
                        self.stage_since_ms=now_ms;
                        self.evidence=PoseEvidence::default();
                        self.standoff=StandoffViews::default();
                        act.stop_motors=true;
                        act.dock_stage=Some(self.stage.as_str());
                        act.log=Some(("dock",format!("Tray off-center by {off:+.0}mm, staging for pivot")));
                        return act;
                    }
                }
                if self.align_maneuvers < 3 && est_dist < 420.0 && cx.abs() <= 0.24
                    && !viable_close_pose && stripe.is_none() {
                    // After a measured plate or tray intercept, the saved dock
                    // axis can point across the lane we just centered on. Keep
                    // visual corrections, without undoing them between frames.
                    if self.retries == 0 && !self.visually_staged
                        && est_dist < 320.0
                        && ray_axis_err.abs() > 0.19
                        && ray_axis_err.abs() <= 0.78
                    {
                        // Position-drift-immune centerline intercept using live visual distance + BMI160 yaw!
                        act.stop_motors = true;
                        self.staging_source = StagingSource::Axis;
                        let d = est_dist.clamp(120.0, 320.0);
                        let chg_x = pose.x_mm + d * ray_yaw.cos();
                        let chg_y = pose.y_mm + d * ray_yaw.sin();
                        let goal_x = chg_x + 210.0 * charger_pose.yaw_rad.cos();
                        let goal_y = chg_y + 210.0 * charger_pose.yaw_rad.sin();
                        self.align_goal_xy = (goal_x, goal_y);
                        self.align_charger_xy = (chg_x, chg_y);
                        self.align_turning_to_charger = false;
                        self.align_maneuvers += 1;
                        self.stage = DockStage::AlignCenterline;
                        self.stage_since_ms = now_ms;
                        self.evidence = PoseEvidence::default();
                        act.dock_stage = Some(self.stage.as_str());
                        act.face = Some((Emotion::Docking, Some("CENTERLINE".to_string()), (0.0, 0.0)));
                        act.log = Some((
                            "dock",
                            format!(
                                "Axis off-center (dist={:.0}mm, ray_axis_err={:+.0}deg) -> sliding onto straight-in centerline",
                                d,
                                ray_axis_err.to_degrees()
                            ),
                        ));
                        return act;
                    } else if cx.abs() <= 0.20 {
                        if let Some(p3) = agreed_pose.filter(|p| {
                            p.forward_mm <= 235.0
                                && p.lateral_mm.abs() > 38.0
                                && p.reproj_err_px <= 1.35
                        }) {
                            act.stop_motors = true;
                            self.staging_source = StagingSource::Plate;
                            let (fwd_mm, right_mm) = p3.stage_point_robot_frame(210.0);
                            let c = pose.yaw_rad.cos();
                            let s = pose.yaw_rad.sin();
                            self.align_goal_xy = (
                                pose.x_mm + fwd_mm * c + right_mm * s,
                                pose.y_mm + fwd_mm * s - right_mm * c,
                            );
                            self.align_charger_xy = (
                                pose.x_mm + p3.tz_mm * c + p3.tx_mm * s,
                                pose.y_mm + p3.tz_mm * s - p3.tx_mm * c,
                            );
                            self.align_turning_to_charger = false;
                            self.align_maneuvers += 1;
                            self.stage = DockStage::AlignCenterline;
                            self.stage_since_ms = now_ms;
                            self.evidence = PoseEvidence::default();
                            act.dock_stage = Some(self.stage.as_str());
                            act.face = Some((Emotion::Docking, Some("CENTERLINE".to_string()), (0.0, 0.0)));
                            act.log = Some((
                                "dock",
                                format!(
                                    "3D consensus off-axis (fwd={:.0}mm lat={:+.0}mm phi={:+.1}deg) -> steering to centerline ({:+.0}mm fwd, {:+.0}mm right)",
                                    p3.forward_mm,
                                    p3.lateral_mm,
                                    p3.normal_yaw_rad.to_degrees(),
                                    fwd_mm,
                                    right_mm
                                ),
                            ));
                            return act;
                        }
                    }
                }

                // All detectors have the same terminal requirement. A crop,
                // bright island or saved room image may help the far approach,
                // but none can locate the rails without a physical pose.
                let close_enough = fresh_pose_3d.is_some_and(|p| p.forward_mm < 225.
                    || (p.forward_mm < 240. && range.is_some_and(|mm| mm < 185)));

                // Image centering alone cannot override an off-axis pose. Hold
                // for a new observation; never relax this veto after retries.
                let spin_candidate = close_enough && cx.abs() < 0.16;
                if !spin_candidate {
                    self.standoff = StandoffViews::default();
                }
                if spin_candidate && fresh_pose_3d.and_then(rail_aim).is_none() {
                    self.standoff = StandoffViews::default();
                    let start = *self.rejected_since.get_or_insert(now_ms);
                    if now_ms.saturating_sub(start) >= 1200 {
                        self.reset();
                        return failed_stop("off_axis");
                    }
                    if start == now_ms {
                        act.log = Some(("dock", format!("Checking rail entry at {est_dist:.0}mm, lateral {:?}",
                            fresh_pose_3d.map(|p| p.lateral_mm))));
                    }
                    act.stop_motors = true;
                    act.dock_stage = Some("checking_axis");
                    return act;
                }
                self.rejected_since = None;
                if let Some(p) = fresh_pose_3d.filter(|_| spin_candidate) {
                    let motion = if stripe.is_some() {
                        Maneuver::StripeTurn
                    } else if paired {
                        Maneuver::PairedTurn
                    } else {
                        Maneuver::PlaqueTurn
                    };
                    let Some(pair) = self.standoff.accept(vis, p, motion) else {
                        act.stop_motors = true;
                        act.dock_stage = Some("confirming_standoff");
                        return act;
                    };
                    // The paired marker identifies the backplate. Without
                    // a stripe, require a separate floor transition before
                    // attempting individual seating pulses.
                    let origin = (pose.x_mm, pose.y_mm);
                    let Some(aim) = TurnAim::from_plaque(
                        origin, pose.yaw_rad, pair, pair.reproj_err_px <= 1.6,
                    ) else {
                        act.stop_motors = true;
                        return act;
                    };
                    let Some(target) = aim.outward_yaw(origin.0, origin.1) else {
                        self.reset();
                        return failed_stop("off_axis");
                    };
                    self.confirmed_tray = motion == Maneuver::StripeTurn;
                    self.paired_turn = motion == Maneuver::PairedTurn;
                    self.turn_aim = Some(aim);
                    if let Some(fp) = latest_fp {
                        map.save_charger_template(fp.clone());
                    }
                    self.spin_target_yaw = target;
                    self.settle_after_ms = 0;
                    self.still_at = None;
                    act.stop_motors = true;
                    self.visually_staged = false;
                    self.stage = DockStage::Spinning180;
                    self.stage_since_ms = now_ms;
                    act.dock_stage = Some(self.stage.as_str());
                    let lat_note = fresh_pose_3d
                        .map(|p| format!(", {}={:+.0}mm", if stripe.is_some() {"tray"} else {"lat3d"}, p.lateral_mm))
                        .unwrap_or_default();
                    act.log = Some((
                        "dock",
                        format!(
                            "Centered at dock standoff (dist={:.0}mm, cx={:+.2}{}, axis_err={:.0}deg) -> turning 180°",
                            est_dist,
                            cx,
                            lat_note,
                            axis_err.to_degrees()
                        ),
                    ));
                    act.face = Some((Emotion::Docking, Some("ALIGNING 180".to_string()), (0.0, 0.0)));
                } else if close_enough && est_dist < 105.0 {
                    // Too close to charger backplate to pivot cleanly: back up gently while centering
                    if (now_ms % 600) < 160 {
                        let s = cx.signum();
                        let b = (0.38 * batt_boost).min(0.52);
                        act.motors = Some((-b + 0.06 * s, -b - 0.06 * s, 0.0, head_level_cmd, 160));
                    } else {
                        act.motors = Some((0.0, 0.0, 0.0, head_level_cmd, 220));
                    }
                } else if close_enough || cx.abs() > 0.34 {
                    // One motion per settled observation. A 110 ms phase
                    // sampled every 100 ms used to issue two full turns.
                    let pulse_ms = if cx.abs() > 0.55 { 175 } else if cx.abs() >= 0.36 { 130 } else { 95 };
                    self.observe_after_ms = now_ms + pulse_ms + 90;
                    let p = (0.48 * batt_boost).min(0.60);
                    let (ml, mr) = if cx.abs() < 0.36 {
                        if cx > 0.0 { (0.0, -p) } else { (-p, 0.0) }
                    } else {
                        (p * cx.signum(), -p * cx.signum())
                    };
                    act.motors = Some((ml, mr, 0.0, head_level_cmd, pulse_ms as u32));
                } else {
                    // Closed-loop approach: if 3D pose is available, steer smoothly toward lateral=0;
                    // otherwise fall back to gentle odometry axis-centering only when fresh (<= 36 deg).
                    let cx_target = if let Some(p3) = agreed_pose {
                        ((p3.lateral_mm / 220.0) * 0.24).clamp(-0.22, 0.22)
                    } else {
                        let axis_weight = if self.retries == 0 && axis_err.abs() <= 0.63 {
                            ((est_dist - 175.0) / 160.0).clamp(0.0, 1.0)
                        } else {
                            0.0
                        };
                        (axis_err * 0.95 * axis_weight).clamp(-0.26, 0.26)
                    };
                    let cx_err = cx - cx_target;
                    let steer = (cx_err * 0.32).clamp(-0.13, 0.13);
                    // Latency-safe step-advance when close (< 360mm): 180ms move + 540ms crisp look
                    let near_pause = est_dist < 360.0 && (now_ms.saturating_sub(self.stage_since_ms) % 720) >= 180;
                    if range.is_some_and(|d| d < 130) {
                        act.stop_motors = true;
                    } else if near_pause {
                        act.motors = Some((0.0, 0.0, 0.0, head_level_cmd, 220));
                    } else {
                        if est_dist < 360.0 {
                            self.observe_after_ms = now_ms + 210;
                        }
                        let base_fwd = (0.44 * batt_boost).min(0.56);
                        act.motors = Some((
                            (base_fwd + steer).clamp(0.32, 0.62),
                            (base_fwd - steer).clamp(0.32, 0.62),
                            0.0,
                            head_level_cmd,
                            200,
                        ));
                    }
                }
            }
            DockStage::AlignCenterline => {
                let elapsed = now_ms.saturating_sub(self.stage_since_ms);
                let blocked_fwd = !self.align_turning_to_charger
                    && telem.prox.filtered_range_mm().map_or(false, |d| d < 95);
                if elapsed > 7500 || vis.visual_slip || blocked_fwd {
                    act.stop_motors = true;
                    // Abort centerline slide safely and re-acquire charger
                    self.stage = DockStage::Searching;
                    self.stage_since_ms = now_ms;
                    let bear = (self.align_charger_xy.1 - pose.y_mm)
                        .atan2(self.align_charger_xy.0 - pose.x_mm);
                    let err = normalize_angle(bear - pose.yaw_rad);
                    self.search_dir = if err.abs() > 0.12 { err.signum() } else { 1.0 };
                    act.dock_stage = Some(self.stage.as_str());
                    act.log = Some((
                        "dock",
                        if vis.visual_slip {
                            "Centerline slide hit snag -> re-acquiring dock".to_string()
                        } else {
                            "Centerline slide complete/bounded -> re-acquiring dock".to_string()
                        },
                    ));
                } else if !self.align_turning_to_charger {
                    let dx = self.align_goal_xy.0 - pose.x_mm;
                    let dy = self.align_goal_xy.1 - pose.y_mm;
                    let dist = dx.hypot(dy);
                    if dist < self.staging_source.tolerance_mm() {
                        self.align_turning_to_charger = true;
                        act.stop_motors = true;
                    } else {
                        let des_yaw = dy.atan2(dx);
                        let err = normalize_angle(des_yaw - pose.yaw_rad);
                        // If staging point is mostly behind us (< 180mm back), reverse cleanly!
                        let rev_err = normalize_angle(des_yaw + std::f32::consts::PI - pose.yaw_rad);
                        if self.staging_source == StagingSource::Tray && dist < 155. && rev_err.abs() < 1.25
                            && rev_err.abs() > 0.22 {
                            let spd = 0.46 * rev_err.signum();
                            act.motors = Some((-spd, spd, 0.0, 0.0, 110));
                        } else if dist < 200.0 && rev_err.abs() < 0.55 {
                            if telem.cliff_mask != 0 || telem.cliff_gray_mask != 0
                                || telem.cliffs[2..].iter().any(|&v| v<300) {
                                self.reset();
                                return failed_stop("staging_blocked");
                            }
                            let corr = (rev_err * 0.45).clamp(-0.10, 0.10);
                            let base = if self.staging_source == StagingSource::Tray { 0.47 } else { 0.42 };
                            let spd = (base * batt_boost).min(0.54);
                            act.motors = Some((
                                (-spd - corr).clamp(-0.60, -0.32),
                                (-spd + corr).clamp(-0.60, -0.32),
                                0.0,
                                head_level_cmd,
                                200,
                            ));
                        } else if err.abs() > 0.26 {
                            let s = err.signum();
                            let spd = (0.42 * batt_boost).min(0.56);
                            act.motors = Some((-spd * s, spd * s, 0.0, head_level_cmd, 200));
                        } else {
                            let turn = (err * 0.55).clamp(-0.14, 0.14);
                            let spd = (0.44 * batt_boost).min(0.56);
                            act.motors = Some((
                                (spd - turn).clamp(0.32, 0.62),
                                (spd + turn).clamp(0.32, 0.62),
                                0.0,
                                head_level_cmd,
                                200,
                            ));
                        }
                    }
                } else {
                    // Turn straight back toward the charger backplate and enter Approaching cleanly!
                    let des_yaw = (self.align_charger_xy.1 - pose.y_mm)
                        .atan2(self.align_charger_xy.0 - pose.x_mm);
                    let err = normalize_angle(des_yaw - pose.yaw_rad);
                    if err.abs() < 0.16 {
                        self.visually_staged |= self.staging_source != StagingSource::Axis;
                        act.stop_motors = true;
                        self.stage = DockStage::Searching;
                        self.stage_since_ms = now_ms;
                        self.search_dir = if err.abs() > 0.05 { err.signum() } else { 1.0 };
                        act.dock_stage = Some(self.stage.as_str());
                        act.log = Some((
                            "dock",
                            "Reached 3D centerline staging point -> re-locking charger straight-on".to_string(),
                        ));
                    } else {
                        let s = err.signum();
                        let spd = (0.42 * batt_boost).min(0.56);
                        act.motors = Some((-spd * s, spd * s, 0.0, head_level_cmd, 200));
                    }
                }
            }
            DockStage::Spinning180 => {
                if let Some(aim) = self.turn_aim {
                    let Some(adjusted) = aim.outward_yaw(pose.x_mm, pose.y_mm) else {
                        self.reset();
                        return failed_stop("pivot_displaced");
                    };
                    self.spin_target_yaw = adjusted;
                }
                let err = normalize_angle(self.spin_target_yaw - pose.yaw_rad);
                let timed_out = now_ms.saturating_sub(self.stage_since_ms) > 6500;
                if timed_out {
                    self.reset();
                    return failed_stop("pivot_timeout");
                }
                let stopped = telem.imu.gyro_dps[0].abs() < 6.0;
                if now_ms < self.settle_after_ms || (err.abs() < 0.23 && !stopped) {
                    self.still_at = None;
                    act.stop_motors = true;
                    return act;
                }
                if err.abs() < 0.047 {
                    // Confirm at rest on a different body packet. Never trade
                    // an approaching deadline for extra heading tolerance.
                    let (seq, ts) = *self.still_at.get_or_insert((telem.seq, telem.timestamp_ms));
                    if seq == telem.seq || telem.timestamp_ms.saturating_sub(ts) < 70 {
                        act.stop_motors = true;
                        return act;
                    }
                    act.stop_motors = true;
                    self.stage = DockStage::BackingOntoDock;
                    self.stage_since_ms = now_ms;
                    let enc_now = [telem.encoders[0].pos, telem.encoders[1].pos];
                    self.rev_start_enc = Some(enc_now);
                    self.rev_trim = 0.0;
                    self.rev_trim_seq = None;
                    self.roll_brake = None;
                    self.checked_ramp_at = None;
                    self.ramp_entry = ramp::Entry::default();
                    self.crossing = None;
                    // Cap blind reverse travel tightly to standoff + 85mm (max 300mm) so a
                    // missed dock entry NEVER backs 20cm past the charger under nearby furniture!
                    self.rev_max_mm = (self.last_seen_dist + 85.0).clamp(215.0, 300.0);
                    self.rev_anchor_enc = Some(enc_now);
                    self.rev_l_progress_ms = now_ms;
                    self.rev_r_progress_ms = now_ms;
                    act.dock_stage = Some(self.stage.as_str());
                    act.face = Some((Emotion::Docking, Some("REVERSING IN".to_string()), (0.0, 0.0)));
                    act.log = Some(("dock", format!(
                        "Settled turn at {:+.1}deg, target {:+.1}deg, residual {:+.1}deg",
                        pose.yaw_rad.to_degrees(), self.spin_target_yaw.to_degrees(), err.to_degrees()
                    )));
                } else if err.abs() < 0.30 {
                    self.still_at = None;
                    let s = err.signum();
                    // The fine pulse needs to span less than twice the
                    // acceptance angle, or the controller oscillates across it.
                    let fine = err.abs() < 0.135;
                    let ttl = if fine { 50 } else { 90 };
                    let spd = (if fine { 0.375 } else { 0.415 } * batt_boost).min(0.53);
                    act.motors = Some((-spd * s, spd * s, 0.0, 0.0, ttl));
                    self.settle_after_ms = now_ms + 180;
                } else {
                    self.still_at = None;
                    let s = err.signum();
                    let spd = ((0.43 + err.abs() * 0.05) * batt_boost).clamp(0.43, 0.60);
                    act.motors = Some((-spd * s, spd * s, 0.0, 0.0, 220));
                }
            }
            DockStage::BackingOntoDock => {
                let rev_yaw_deflect = self.reverse_heading_error(pose.yaw_rad);
                if let Some(crossing) = &mut self.crossing {
                    let out = crossing.step(now_ms, telem, rev_yaw_deflect, vis.visual_slip);
                    if out.dock_failed_reason.is_some() {
                        self.reset();
                    }
                    return out;
                }
                if let Some(ref mut seating) = self.seating {
                    let out = seating.step(now_ms, telem, pose.yaw_rad, vis.visual_slip);
                    if out.dock_failed_reason.is_some() {
                        self.reset();
                    }
                    return out;
                }
                let cur_enc = [telem.encoders[0].pos, telem.encoders[1].pos];
                if let Some(mut anchor) = self.rev_anchor_enc {
                    // Track LEFT and RIGHT treads INDEPENDENTLY! If one rear corner catches a
                    // dock side rail, that tread stops dead while the other spins freely in air.
                    if (cur_enc[0] - anchor[0]).abs() >= 6 {
                        anchor[0] = cur_enc[0];
                        self.rev_l_progress_ms = now_ms;
                    }
                    if (cur_enc[1] - anchor[1]).abs() >= 6 {
                        anchor[1] = cur_enc[1];
                        self.rev_r_progress_ms = now_ms;
                    }
                    self.rev_anchor_enc = Some(anchor);
                } else {
                    self.rev_anchor_enc = Some(cur_enc);
                    self.rev_l_progress_ms = now_ms;
                    self.rev_r_progress_ms = now_ms;
                }

                let partial_contact = telem.charger_volts > 0.8 && !telem.on_charger;
                let rev_traveled_mm = self.rev_start_enc.map_or(0.0, |s| {
                    0.5 * ((cur_enc[0] - s[0]).abs() + (cur_enc[1] - s[1]).abs()) as f32 * 0.1269
                });
                let overshot_dock = rev_traveled_mm >= self.rev_max_mm;
                if partial_contact {
                    self.partial_since.get_or_insert(now_ms);
                }
                let left_stalled = now_ms.saturating_sub(self.rev_l_progress_ms) >= 650;
                let right_stalled = now_ms.saturating_sub(self.rev_r_progress_ms) >= 650;
                // A moving lateral acceleration can be a brief impact. Brake even on wood.
                let roll = telem.imu.accel_g[1].abs();
                let rail_climb_roll = roll > 0.20;
                // A single tread climbing the rail can leave the other
                // sensor over a bright strip while both encoders advance.
                let ramp_twist = telem.cliffs[2..].iter().any(|&r| (1..=210).contains(&r))
                    && rev_yaw_deflect.abs() > 0.14;
                let rail_snag = rail_climb_roll || ramp_twist || (now_ms.saturating_sub(self.stage_since_ms) > 650
                    && (left_stalled
                        || right_stalled
                        || rev_yaw_deflect.abs() > 0.26
                        || telem.safety_trip == SafetyTrip::Stall
                        || vis.visual_slip));
                let timed_out = overshot_dock || now_ms.saturating_sub(self.stage_since_ms) > 6500;

                if self.partial_since.is_some_and(|start| {
                    rail_snag || timed_out || self.roll_brake.is_some() || now_ms.saturating_sub(start) >= 500
                }) {
                    self.reset();
                    return failed_stop("partial_contact_limit");
                }
                if self.paired_turn && self.turn_aim.is_some() && !timed_out
                    && !left_stalled && !right_stalled && !vis.visual_slip
                    && self.partial_since.is_none() {
                    if let Some(origin) = self.rev_start_enc {
                        if let Some(crossing) = self.ramp_entry.observe(now_ms, telem, origin,
                            self.last_seen_dist, rev_yaw_deflect) {
                            self.roll_brake = None;
                            self.crossing = Some(crossing);
                            return crossing.brake();
                        }
                    }
                }
                // On wood the lateral accelerometer can spike in either direction with
                // both treads still advancing. Brake immediately and sample at rest
                // before committing to a long pullout. Never defer another limit.
                let clear_floor = telem.cliffs[2..].iter().all(|&r| r > 300)
                    && telem.cliff_mask == 0 && telem.cliff_gray_mask == 0;
                // At this standoff both rear sensors first see the ramp
                // about 100 mm before the observed lens-to-plaque distance.
                // A second bump is possible as the chassis pitches onto
                // the level pad. Do not resume on a single dark channel,
                // an unconfirmed turn, or a wheel dragging against a rail.
                // A stopped body can rock from the ramp onto the tray for
                // another 100–200 ms. Keep the brakes on during this motion.
                // A drop at the front is only expected near the upper lip,
                // after both rear sensors already confirmed the ramp.
                let continuing_ramp = self.roll_brake.is_some_and(|b| b.ramp);
                let near_apron = continuing_ramp
                    && (24.0..=62.0).contains(&(self.last_seen_dist - rev_traveled_mm));
                let min_front = if near_apron { 100 } else { 300 };
                let on_tray = self.confirmed_tray && self.turn_aim.is_some()
                    && (55.0..=225.0).contains(&rev_traveled_mm)
                    && (24.0..=120.0).contains(&(self.last_seen_dist - rev_traveled_mm))
                    && rev_yaw_deflect.abs() < 0.08
                    && telem.cliff_mask == 0 && telem.cliff_gray_mask == 0
                    && telem.cliffs[..2].iter().all(|&v| v > min_front)
                    && telem.cliffs[2..].iter().all(|&v| (80..=300).contains(&v))
                    && self.rev_start_enc.is_some_and(|origin| {
                        let dl = origin[0].abs_diff(cur_enc[0]);
                        let dr = origin[1].abs_diff(cur_enc[1]);
                        dl.abs_diff(dr) as f32 * 0.1269 < 14.0
                    });
                let ramp = self.checked_ramp_at.is_none() && on_tray;
                // The upper lip can produce a single prolonged pitch oscillation
                // or a distinct second bump well after a level lower ramp check.
                // Never reuse the old check at the same obstruction. Both treads
                // must have reversed independently since that stationary sample.
                let pitching = near_apron && ramp && (0.12..0.48).contains(&roll)
                    && telem.imu.gyro_dps[1].abs() > 15.0
                    && self.roll_brake.is_some_and(|b| (180..400).contains(&now_ms.saturating_sub(b.start_ms)));
                let second_lip = on_tray && rail_climb_roll && roll < 0.42
                    && self.roll_brake.is_none()
                    && (24.0..=62.0).contains(&(self.last_seen_dist - rev_traveled_mm))
                    && self.checked_ramp_at.is_some_and(|(ms, at)| {
                        let [l, r] = seat::reverse_mm(at, cur_enc);
                        (250..=2500).contains(&telem.timestamp_ms.saturating_sub(ms))
                            && l.min(r) >= 22. && (l - r).abs() < 8.
                    });
                // Entry only brakes. Seating requires new, stationary, level
                // telemetry before every individual motor command.
                if (pitching || second_lip) && !timed_out && !left_stalled && !right_stalled
                    && self.partial_since.is_none() && telem.charger_volts < 0.6
                    && rev_traveled_mm >= 145. && !vis.visual_slip
                    && telem.safety_trip == SafetyTrip::None
                    && !telem.button_pressed && telem.battery_flags & 0x8078 == 0
                {
                    self.seating = Some(seat::Seating::new(now_ms, telem, pose.yaw_rad,
                        (self.last_seen_dist.min(self.rev_max_mm) - rev_traveled_mm).max(0.)));
                    act.stop_motors = true;
                    act.dock_stage = Some("settling_apron");
                    let reason = if second_lip { "second lip" } else { "pitch" };
                    act.log = Some(("dock", format!("Holding for {reason} to settle at {rev_traveled_mm:.0}mm")));
                    return act;
                }
                let rocking = ramp && self.roll_brake.is_some_and(|b| now_ms.saturating_sub(b.start_ms) < 200);
                // The head IMU briefly reached 0.43–0.46 g while
                // both treads were still on bright floor. Require all four
                // reflectance channels and a straight heading for this case.
                let wood_impact = clear_floor && !continuing_ramp
                    && telem.cliffs[..2].iter().all(|&r| r > 300)
                    && rev_yaw_deflect.abs() < 0.08 && roll < 0.50
                    && !telem.button_pressed && telem.battery_flags & 0x8078 == 0;

                let can_settle = !timed_out && self.partial_since.is_none()
                    && (ramp || (clear_floor && !continuing_ramp
                        && range.is_none_or(|d| d >= 120)))
                    && (roll < 0.32 || wood_impact || (rocking && roll < 0.55)) && rev_yaw_deflect.abs() < 0.14
                    && !left_stalled && !right_stalled && !vis.visual_slip
                    && telem.safety_trip == SafetyTrip::None;
                let mut unresolved_roll = false;
                if self.roll_brake.is_some() || (can_settle && rail_climb_roll) {
                    let brake = self.roll_brake.get_or_insert_with(|| RollBrake::new(now_ms, telem));
                    brake.ramp |= ramp;
                    let elapsed = now_ms.saturating_sub(brake.start_ms);
                    let level = if can_settle { brake.level(now_ms, telem) } else { Some(false) };
                    if level.is_none() && elapsed < 450 {
                        act.stop_motors = true;
                        act.dock_stage = Some("checking_roll");
                        if elapsed == 0 {
                            act.log = Some(("dock", format!(
                                "Braking to check roll at {rev_traveled_mm:.0}mm ({roll:.2}g)"
                            )));
                        }
                        return act;
                    }
                    if level.is_none() {
                        self.reset();
                        return failed_stop("roll_sample_timeout");
                    }
                    self.roll_brake = None;
                    unresolved_roll = level != Some(true);
                    if !unresolved_roll {
                        act.dock_stage = Some(self.stage.as_str());
                        if ramp {
                            self.checked_ramp_at = Some((telem.timestamp_ms, cur_enc));
                            self.rev_max_mm = self.rev_max_mm.min(self.last_seen_dist + 8.0);
                            act.log = Some(("dock", "Level at rest on ramp, continuing reverse".into()));
                        } else {
                            act.log = Some(("dock", "Level at rest, continuing reverse".into()));
                        }
                    }
                }
                if rail_snag || timed_out || unresolved_roll {
                    act.dock_snag = rail_snag || unresolved_roll;
                    act.stop_motors = true;
                    self.retries += 1;
                    let snag_reason = if right_stalled && !left_stalled {
                        "snagged right rail (shift left)"
                    } else if left_stalled && !right_stalled {
                        "snagged left rail (shift right)"
                    } else if ramp_twist {
                        "twisted on ramp"
                    } else if rev_yaw_deflect.abs() > 0.26 {
                        "lost reverse heading"
                    } else if rail_climb_roll {
                        "lateral impact or tilt"
                    } else if unresolved_roll {
                        "could not confirm level chassis"
                    } else if rail_snag {
                        "snagged rail"
                    } else {
                        "missed contacts"
                    };
                    if self.retries >= 5 {
                        act.log = Some((
                            "dock",
                            format!("Docking retry limit (5) reached, {snag_reason} at {rev_traveled_mm:.0}mm (roll={:+.2}g yaw={:+.1}deg IR={:?})",
                                telem.imu.accel_g[1], rev_yaw_deflect.to_degrees(), telem.cliffs),
                        ));
                        act.stop_motors = true;
                        act.next_mode = Some(AutonomyMode::Idle);
                        act.dock_stage = Some("retry_exhausted");
                        act.dock_failed_reason = Some("failed");
                        act.face = Some((Emotion::Alert, Some("DOCK RETRY".to_string()), (0.0, 0.0)));
                        self.reset();
                    } else {
                        self.retry_anchor_yaw = self.spin_target_yaw;
                        // In reverse, a pinned left tread and a moving right
                        // tread produce negative yaw. Shift right on pullout.
                        // A pinned right tread gives the opposite response.
                        let known_side = if right_stalled && !left_stalled {
                            Some(-1.0f32)
                        } else if left_stalled && !right_stalled {
                            Some(1.0f32)
                        } else if rev_yaw_deflect.abs() > 0.14 {
                            Some(-rev_yaw_deflect.signum())
                        } else {
                            None
                        };
                        let snag_yaw_err = normalize_angle(pose.yaw_rad - charger_pose.yaw_rad);
                        let abs_err = snag_yaw_err.abs();
                        if let Some(dir) = known_side {
                            self.retry_shift_dir = dir;
                        } else if self.retries == 1 {
                            self.retry_shift_dir = if abs_err > 0.06 {
                                snag_yaw_err.signum()
                            } else {
                                1.0
                            };
                        } else {
                            let improved = self
                                .last_attempt_axis_err
                                .map_or(false, |prev| abs_err + 0.10 < prev);
                            if !improved {
                                self.retry_shift_dir = -self.retry_shift_dir;
                            }
                        }
                        self.last_attempt_axis_err = Some(abs_err);
                        self.align_maneuvers = 0; // Fresh centerline budget on retry!
                        act.log = Some((
                            "dock",
                            format!(
                                "Dock attempt {}/5 {} at {:.0}mm (roll={:+.2}g yaw={:+.1}deg IR={:?}) -> checking pullout",
                                self.retries, snag_reason, rev_traveled_mm, telem.imu.accel_g[1],
                                rev_yaw_deflect.to_degrees(), telem.cliffs
                            ),
                        ));
                        self.stage = DockStage::RetryPullout;
                        self.stage_since_ms = now_ms;
                        // Only a substantial, straight reverse toward a fitted
                        // dock permits even considering a ramp-floor return.
                        let near_ramp = self.turn_aim.is_some() && !timed_out
                            && !left_stalled && !right_stalled && self.partial_since.is_none()
                            && !vis.visual_slip && rev_yaw_deflect.abs() < 0.14
                            && self.rev_start_enc.is_some_and(|origin| {
                                let [l, r] = seat::reverse_mm(origin, cur_enc);
                                l.min(r) >= 90. && l.max(r) < 235. && (l - r).abs() < 14.
                            });
                        self.pullout = lip::Pullout::new(near_ramp);
                        act.dock_stage = Some(self.stage.as_str());
                    }
                } else if partial_contact {
                    let wig = if (now_ms / 160) % 2 == 0 { 1.0 } else { -1.0 };
                    let b = (0.42 * batt_boost).min(0.55);
                    act.motors = Some((-b + 0.07 * wig, -b - 0.07 * wig, 0.0, 0.0, 200));
                } else {
                    let yaw_err = normalize_angle(self.spin_target_yaw - pose.yaw_rad);
                    // Unequal treads create steady-state yaw error under
                    // proportional steering alone. Learn a bounded correction
                    // from distinct moving samples before either rear sensor
                    // reaches the tray. Freeze the estimate on the ramp.
                    if self.rev_trim_seq != Some(telem.seq) && clear_floor
                        && rev_traveled_mm > 3.0 && !left_stalled && !right_stalled
                        && yaw_err.abs() < 0.13 {
                        self.rev_trim_seq = Some(telem.seq);
                        self.rev_trim = (self.rev_trim + 0.14 * yaw_err).clamp(-0.062, 0.062);
                    }
                    let yaw_corr = (yaw_err * 1.10 + self.rev_trim).clamp(-0.10, 0.10);
                    // Firm reverse (-0.52) to climb the charger's front ramp lip cleanly!
                    let base_rev = (0.52 * batt_boost).min(0.62);
                    act.motors = Some((
                        (-base_rev - yaw_corr).clamp(-0.66, -0.36),
                        (-base_rev + yaw_corr).clamp(-0.66, -0.36),
                        0.0,
                        0.0,
                        240,
                    ));
                }
            }
            DockStage::RetryPullout => {
                let elapsed = now_ms.saturating_sub(self.stage_since_ms);
                if self.retries == 0 {
                    // Lock on immediately if the charger enters view while relocating!
                    if charger_seen && elapsed > 300 {
                        self.stage = DockStage::Approaching;
                        self.stage_since_ms = now_ms;
                        self.approach_lost_since_ms = None;
                        act.dock_stage = Some(self.stage.as_str());
                        act.log = Some((
                            "dock",
                            format!(
                                "Charger spotted during vantage move (cx={:.2}, dist={:.0}mm) -> approaching",
                                vis.charger_cx_norm, vis.charger_dist_mm
                            ),
                        ));
                        return act;
                    }
                    // Alcove-aware 4-point vantage sweep: stays centered in narrow dock corridors
                    // first (460mm mouth, then 340mm deeper inside, then mild ±170mm lateral offsets
                    // outside the alcove mouth so Vector never slams into flanking furniture!).
                    let target = match self.search_relocates {
                        1 => (charger_pose.x_mm + 460.0, charger_pose.y_mm),
                        2 => (charger_pose.x_mm + 340.0, charger_pose.y_mm),
                        3 => (charger_pose.x_mm + 560.0, charger_pose.y_mm - 170.0),
                        _ => (charger_pose.x_mm + 560.0, charger_pose.y_mm + 170.0),
                    };
                    let dist = (target.0 - pose.x_mm).hypot(target.1 - pose.y_mm);
                    let blocked = telem.prox.filtered_range_mm().map_or(false, |d| d < 115);
                    if dist < 95.0 || elapsed >= 4500 || (blocked && elapsed > 800) {
                        let bear = (charger_pose.y_mm - pose.y_mm).atan2(charger_pose.x_mm - pose.x_mm);
                        let err = normalize_angle(bear - pose.yaw_rad);
                        self.search_dir = if err.abs() > 0.12 { err.signum() } else { 1.0 };
                        self.stage = DockStage::Searching;
                        self.stage_since_ms = now_ms;
                        act.dock_stage = Some(self.stage.as_str());
                    } else {
                        let des_yaw = (target.1 - pose.y_mm).atan2(target.0 - pose.x_mm);
                        let err = normalize_angle(des_yaw - pose.yaw_rad);
                        if err.abs() > 0.32 {
                            let s = err.signum();
                            act.motors = Some((-0.42 * s, 0.42 * s, 0.0, head_level_cmd, 240));
                        } else {
                            let turn = (err * 0.40).clamp(-0.10, 0.10);
                            act.motors = Some((
                                (0.42 - turn).clamp(0.32, 0.56),
                                (0.42 + turn).clamp(0.32, 0.56),
                                0.0,
                                head_level_cmd,
                                240,
                            ));
                        }
                    }
                } else {
                    if let Some(out) = self.pullout.step(now_ms, telem, &mut self.stage_since_ms,
                        normalize_angle(pose.yaw_rad - self.retry_anchor_yaw),
                        self.level_floor.recent(telem), vis.visual_slip) {
                        if out.dock_failed_reason.is_some() {
                            self.reset();
                        }
                        return out;
                    }
                    let elapsed = now_ms.saturating_sub(self.stage_since_ms);
                    act.dock_stage = Some(self.stage.as_str());
                    // Drift-immune, alcove-safe relative lane-change pullout anchored to `retry_anchor_yaw`!
                    // Pulls DEAD STRAIGHT forward off the rails first (0..550ms), then executes a
                    // controlled 18-26 deg lateral nudge away from the snagged rail (550..1300ms)
                    // and straightens (1300..1650ms) -> always lands ~210mm squarely in front of
                    // the charger in clear line of sight without carving behind alcove furniture!
                    let shift_angle = match self.retries {
                        1 => 0.30f32, // ~17 deg (~28mm lateral shift)
                        2 => 0.36,    // ~21 deg
                        3 => 0.42,    // ~24 deg
                        _ => 0.46,    // ~26 deg
                    };
                    let target_yaw = if elapsed < 550 {
                        self.retry_anchor_yaw
                    } else if elapsed < 1300 {
                        normalize_angle(self.retry_anchor_yaw - self.retry_shift_dir * shift_angle)
                    } else {
                        self.retry_anchor_yaw
                    };
                    let yaw_err = normalize_angle(target_yaw - pose.yaw_rad);
                    let turn = (yaw_err * 0.48).clamp(-0.20, 0.20);
                    act.motors = Some((
                        (0.50 - turn).clamp(0.32, 0.70),
                        (0.50 + turn).clamp(0.32, 0.70),
                        0.0,
                        head_level_cmd,
                        250,
                    ));
                    if now_ms.saturating_sub(self.stage_since_ms) >= 1650 {
                        act.motors = None;
                        act.stop_motors = true;
                        let bear = (charger_pose.y_mm - pose.y_mm).atan2(charger_pose.x_mm - pose.x_mm);
                        let err = normalize_angle(bear - pose.yaw_rad);
                        self.search_dir = if err.abs() > 0.12 { err.signum() } else { 1.0 };
                        self.stage = DockStage::Searching;
                        self.stage_since_ms = now_ms;
                        act.dock_stage = Some(self.stage.as_str());
                    }
                }
            }
        }

        act
    }
}

#[cfg(test)]
mod tests;
