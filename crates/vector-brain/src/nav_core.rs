//! Pure, deterministic virtual-time (`now_ms`) Homing & Visual Docking controllers.
//! Shared verbatim between the real `vector-brain` autonomy loop and the headless `vector-sim`
//! physics simulator so every improvement tested in simulation runs identically on the real robot.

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
    pub docked_success_ms: Option<u64>,
    pub dock_failed_reason: Option<&'static str>,
    pub nav_failed_reason: Option<(&'static str, String, &'static str)>,
    pub arrived: bool,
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
    replans: u8,
}

impl HomingController {
    pub fn reset(&mut self) {
        self.active_mode = None;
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

        if returning && telem.on_charger {
            act.stop_motors = true;
            act.next_mode = Some(AutonomyMode::Charging);
            act.docked_success_ms = Some(now_ms.saturating_sub(self.started_at_ms));
            act.dock_stage = Some("docked");
            self.reset();
            return act;
        }

        // If close to home (< 520mm where charger icon is rock-solid >= 7px) and ALREADY roughly
        // on the dock centerline (< 110mm off-axis), switch straight into precision VisualDocking!
        // Otherwise let HomingController finish driving to the on-axis staging point first.
        if returning && vision_fresh && vis.charger_detected && map.distance_to_charger_mm() < 520.0 {
            let axis_off = (map.pose.y_mm - map.charger_pose.y_mm).abs();
            if axis_off < 110.0 {
                act.log = Some((
                    "dock",
                    "Charger locked visually on-axis -> entering precision visual docking".to_string(),
                ));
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

        // Active reactive obstacle detour during ReturningHome (pivot around chair leg / wall)
        if let Some(until) = self.detour_until_ms {
            if now_ms < until {
                let rem_ms = until.saturating_sub(now_ms);
                if rem_ms > 550 {
                    act.motors = Some((0.42 * self.detour_dir, -0.42 * self.detour_dir, 0.0, 0.0, 220));
                } else {
                    let clear = !telem.prox.filtered_range_mm().map_or(false, |d| d < 115);
                    if clear {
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
                if dist < 95.0 {
                    waypoints.pop_front();
                    self.wp_since_ms = now_ms;
                    return act;
                }
                let desired_yaw = dy.atan2(dx);
                let err = normalize_angle(desired_yaw - pose.yaw_rad);
                let look_x = pose.x_mm + 130.0 * pose.yaw_rad.cos();
                let look_y = pose.y_mm + 130.0 * pose.yaw_rad.sin();
                let barrier_ahead = map.is_near_keepout_line(look_x, look_y);
                let obstacle = barrier_ahead
                    || telem.prox.filtered_range_mm().map_or(false, |d| d < 115);
                let blocked_now = (obstacle && err.abs() <= 0.35)
                    || matches!(telem.safety_trip, SafetyTrip::Cliff | SafetyTrip::Stall);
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
                    let goal = self.goal.unwrap_or((wx, wy));
                    if blocked && (goal.0 - pose.x_mm).hypot(goal.1 - pose.y_mm) < 250.0 {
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
                            // Prefer detouring toward the charger side rather than blindly alternating
                            // into a long dividing wall; flip every 3rd replan if still stuck.
                            let bear_home = (map.charger_pose.y_mm - pose.y_mm)
                                .atan2(map.charger_pose.x_mm - pose.x_mm);
                            let home_err = normalize_angle(bear_home - pose.yaw_rad);
                            let pref = if home_err.abs() > 0.15 {
                                home_err.signum()
                            } else if self.replans % 2 == 1 {
                                1.0
                            } else {
                                -1.0
                            };
                            self.detour_dir = if self.replans % 3 == 0 { -pref } else { pref };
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
                if err.abs() > 0.35 {
                    let s = err.signum();
                    act.motors = Some((-0.42 * s, 0.42 * s, 0.0, 0.0, 250));
                } else if obstacle {
                    act.stop_motors = true;
                } else {
                    let turn = (err * 0.65).clamp(-0.22, 0.22);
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

/// Deterministic 6-stage precision Visual Docking state machine.
#[derive(Debug, Clone)]
pub struct DockingController {
    pub stage: DockStage,
    pub active: bool,
    pub retries: u8,
    stage_since_ms: u64,
    started_at_ms: u64,
    spin_target_yaw: f32,
    rev_anchor_enc: Option<[i32; 2]>,
    rev_progress_at_ms: u64,
    approach_lost_since_ms: Option<u64>,
    last_seen_cx: f32,
    last_seen_dist: f32,
    search_relocates: u8,
    search_dir: f32,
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
            rev_anchor_enc: None,
            rev_progress_at_ms: 0,
            approach_lost_since_ms: None,
            last_seen_cx: 0.0,
            last_seen_dist: 400.0,
            search_relocates: 0,
            search_dir: 1.0,
            retry_shift_dir: 1.0,
            retry_anchor_yaw: 0.0,
            last_attempt_axis_err: None,
        }
    }
}

impl DockingController {
    pub fn reset(&mut self) {
        self.stage = DockStage::PrePosture;
        self.active = false;
        self.retries = 0;
        self.rev_anchor_enc = None;
        self.approach_lost_since_ms = None;
        self.search_relocates = 0;
        self.search_dir = 1.0;
        self.last_attempt_axis_err = None;
        self.retry_shift_dir = 1.0;
        self.retry_anchor_yaw = 0.0;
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
            act.dock_started = true;
            act.dock_stage = Some(self.stage.as_str());
        }

        if telem.on_charger {
            let dur_ms = now_ms.saturating_sub(self.started_at_ms);
            act.stop_motors = true;
            act.next_mode = Some(AutonomyMode::Charging);
            act.docked_success_ms = Some(dur_ms);
            act.dock_stage = Some("docked");
            act.log = Some((
                "dock",
                format!("Successfully docked on charger in {:.1}s!", dur_ms as f32 / 1000.0),
            ));
            self.reset();
            return act;
        }

        let pose = map.pose;
        let charger_pose = map.charger_pose;
        // ToF + Odometry-Bearing Consistency Gate:
        // Reject sunlit living-room / furniture false locks that wildly contradict active ToF or
        // the known dock direction right after ReturningHome arrives at the alcove mouth!
        // (AprilTag ID 0 always bypasses; bearing gate automatically relaxes after 5.5s or on
        // vantage relocate so kidnapped/carried robots still recover across 360°!)
        let charger_seen = if vis.charger_detected && vision_fresh {
            if vis.charger_source == "apriltag" || vis.charger_source == "charger_cnn" {
                true
            } else {
                let tof_contradicts = telem.prox.filtered_range_mm().map_or(false, |d| d > 380)
                    && vis.charger_dist_mm > 20.0
                    && vis.charger_dist_mm < 175.0;
                let dist_to_dock = (pose.x_mm - charger_pose.x_mm).hypot(pose.y_mm - charger_pose.y_mm);
                let bearing_gate_active = self.stage == DockStage::Searching
                    && self.search_relocates == 0
                    && dist_to_dock < 900.0
                    && now_ms.saturating_sub(self.stage_since_ms) < 5500;
                let bearing_contradicts = if bearing_gate_active {
                    let expected_yaw = (charger_pose.y_mm - pose.y_mm)
                        .atan2(charger_pose.x_mm - pose.x_mm);
                    let seen_yaw = normalize_angle(pose.yaw_rad - vis.charger_cx_norm * 0.90);
                    normalize_angle(seen_yaw - expected_yaw).abs() > 1.15
                } else {
                    false
                };
                !tof_contradicts && !bearing_contradicts
            }
        } else {
            false
        };
        // Real Vector 2.0 BMI160 is tilted ~+17° (+0.30 rad) relative to the camera horizon,
        // and the head motor has ~0.45 PWM stiction. Use a wide ±10° deadband with a slow
        // 100ms ON / 500ms OFF ±0.50 nudge so the head settles cleanly and stays rock-steady
        // without bang-bang bobbing during Searching/Approaching!
        let head_err = 0.20 - head_pitch_rad;
        let head_period = if self.stage == DockStage::PrePosture { 240 } else { 600 };
        let head_level_cmd = if head_err.abs() > 0.16 {
            if (now_ms % head_period) < 100 {
                0.52 * head_err.signum()
            } else {
                0.0
            }
        } else {
            0.0
        };

        match self.stage {
            DockStage::PrePosture => {
                act.face = Some((Emotion::Docking, Some("LEVELING".to_string()), (0.0, 0.0)));
                act.motors = Some((0.0, 0.0, -0.70, head_level_cmd, 250));
                if (head_err.abs() <= 0.16 && now_ms.saturating_sub(self.stage_since_ms) >= 450)
                    || now_ms.saturating_sub(self.stage_since_ms) >= 1300
                {
                    let bear = (charger_pose.y_mm - pose.y_mm).atan2(charger_pose.x_mm - pose.x_mm);
                    let err = normalize_angle(bear - pose.yaw_rad);
                    self.search_dir = if err.abs() > 0.12 { err.signum() } else { 1.0 };
                    self.stage = DockStage::Searching;
                    self.stage_since_ms = now_ms;
                    act.dock_stage = Some(self.stage.as_str());
                }
            }
            DockStage::Searching => {
                act.face = Some((Emotion::Docking, Some("FINDING DOCK".to_string()), (0.0, 0.0)));
                if charger_seen {
                    self.stage = DockStage::Approaching;
                    self.stage_since_ms = now_ms;
                    self.approach_lost_since_ms = None;
                    act.dock_stage = Some(self.stage.as_str());
                    act.log = Some((
                        "dock",
                        format!(
                            "Charger locked via {} (cx={:.2}, dist={:.0}mm) -> approaching",
                            vis.charger_source, vis.charger_cx_norm, vis.charger_dist_mm
                        ),
                    ));
                } else if now_ms.saturating_sub(self.stage_since_ms) > 8400 && self.search_relocates < 4 {
                    // Finished a full monotonic 360° blur-free step-scan without seeing the dock:
                    // relocate systematically across the front of the charger!
                    self.search_relocates += 1;
                    self.stage = DockStage::RetryPullout;
                    self.stage_since_ms = now_ms;
                    act.dock_stage = Some(self.stage.as_str());
                    act.log = Some((
                        "dock",
                        format!(
                            "360° scan missed dock -> relocating to clearer vantage ({}/4)",
                            self.search_relocates
                        ),
                    ));
                } else if now_ms.saturating_sub(self.stage_since_ms) > 16_000 {
                    act.log = Some(("dock", "Dock not found in 360 scan; pausing".to_string()));
                    act.stop_motors = true;
                    act.next_mode = Some(AutonomyMode::Idle);
                    act.dock_stage = Some("search_timeout");
                    act.dock_failed_reason = Some("not_found");
                    act.face = Some((Emotion::Curious, Some("NO DOCK SEEN".to_string()), (0.0, 0.0)));
                    self.reset();
                } else {
                    // Blur-free pulsed step-scan: 180ms @ +-0.44 (clears real tread stiction ~0.28!)
                    // followed by 320ms DEAD STILL (> 200ms frame period + 90ms night exposure) so
                    // every ~22° heading step yields a crisp, zero-motion-blur frame!
                    let phase_ms = now_ms.saturating_sub(self.stage_since_ms) % 500;
                    if phase_ms < 180 {
                        act.motors = Some((-0.44 * self.search_dir, 0.44 * self.search_dir, 0.0, head_level_cmd, 220));
                    } else {
                        act.motors = Some((0.0, 0.0, 0.0, head_level_cmd, 220));
                    }
                }
            }
            DockStage::Approaching => {
                if !charger_seen {
                    let lost_since = *self.approach_lost_since_ms.get_or_insert(now_ms);
                    let lost_ms = now_ms.saturating_sub(lost_since);
                    // If we lost a far-away lock (> 360mm), creep gently above tread stiction (>=0.32)
                    // toward the last-seen bearing so the icon grows larger!
                    if self.last_seen_dist > 360.0 && lost_ms < 1200 {
                        let steer = (self.last_seen_cx * 0.16).clamp(-0.07, 0.07);
                        act.motors = Some((
                            (0.39 + steer).clamp(0.32, 0.48),
                            (0.39 - steer).clamp(0.32, 0.48),
                            0.0,
                            head_level_cmd,
                            220,
                        ));
                    } else {
                        act.stop_motors = true;
                    }
                    if lost_ms > 1800 {
                        self.stage = DockStage::Searching;
                        self.stage_since_ms = now_ms;
                        self.approach_lost_since_ms = None;
                        act.dock_stage = Some(self.stage.as_str());
                    }
                    return act;
                }
                // Snag escape: if we spend >18s in Approaching without reaching standoff (e.g. a
                // tread hooked a table leg and slipped on smooth hardwood), back clear to re-align!
                if now_ms.saturating_sub(self.stage_since_ms) > 18_000 {
                    self.retry_anchor_yaw = pose.yaw_rad;
                    self.stage = DockStage::RetryPullout;
                    self.stage_since_ms = now_ms;
                    act.dock_stage = Some(self.stage.as_str());
                    act.log = Some((
                        "dock",
                        "Approach stalled (>18s) -> backing clear to re-align".to_string(),
                    ));
                    return act;
                }
                self.approach_lost_since_ms = None;
                let cx = vis.charger_cx_norm;
                let est_dist = if vis.charger_dist_mm > 30.0 {
                    vis.charger_dist_mm
                } else if let Some(d) = telem.prox.filtered_range_mm() {
                    d as f32
                } else {
                    400.0
                };
                self.last_seen_cx = cx;
                self.last_seen_dist = est_dist;
                let is_cnn = vis.charger_source == "charger_cnn";
                // When ChargerCnn is active, never let flanking furniture (basket/table leg) hitting
                // ToF < 185mm trigger an early 180° spin while CNN still reports > 175mm standoff!
                // Calibrated on real Vector 2.0: ChargerCnn d=194mm corresponds to ~255-263mm real
                // ToF range, so target d < 150mm (~165-195mm true standoff) before Spinning180!
                let prox_close = telem.prox.filtered_range_mm().map_or(false, |d| d < 185)
                    && (!is_cnn || vis.charger_dist_mm < 175.0);
                let vision_close = if is_cnn {
                    vis.charger_dist_mm > 20.0 && vis.charger_dist_mm < 150.0
                } else {
                    vis.charger_size_norm >= 0.21
                        || (vis.charger_dist_mm > 20.0 && vis.charger_dist_mm < 215.0)
                };
                let close_enough = vision_close || prox_close;

                // Angular offset from the charger's straight-in centerline (charger_yaw + PI):
                // Positive axis_err means Vector is on the +Y (left) side; curve smoothly onto y=0
                // while > 195mm out so he arrives dead-straight before Spinning180!
                let dock_in_yaw = normalize_angle(charger_pose.yaw_rad + std::f32::consts::PI);
                let axis_err = normalize_angle(pose.yaw_rad - dock_in_yaw);

                if close_enough && cx.abs() < 0.14 {
                    if let Some(fp) = latest_fp {
                        map.save_charger_template(fp.clone());
                    }
                    // Spin 180° opposite current visually-centered heading (immune to odometry yaw drift!)
                    self.spin_target_yaw = normalize_angle(pose.yaw_rad + std::f32::consts::PI);
                    self.stage = DockStage::Spinning180;
                    self.stage_since_ms = now_ms;
                    act.dock_stage = Some(self.stage.as_str());
                    act.log = Some((
                        "dock",
                        format!(
                            "Centered at dock standoff (dist={:.0}mm, axis_err={:.0}deg) -> turning 180°",
                            est_dist,
                            axis_err.to_degrees()
                        ),
                    ));
                    act.face = Some((Emotion::Docking, Some("ALIGNING 180".to_string()), (0.0, 0.0)));
                } else if close_enough && est_dist < 100.0 {
                    // Already too close to the charger backplate to pivot cleanly: back up gently
                    // while nudging cx toward center so we re-enter the 160-200mm sweet spot.
                    if (now_ms % 400) < 160 {
                        let s = cx.signum();
                        act.motors = Some((-0.36 + 0.06 * s, -0.36 - 0.06 * s, 0.0, head_level_cmd, 180));
                    } else {
                        act.motors = Some((0.0, 0.0, 0.0, head_level_cmd, 220));
                    }
                } else if close_enough || cx.abs() > 0.34 {
                    // At standoff distance (close_enough) or large bearing error: NEVER drive closer
                    // into the charger!
                    // - For fine centering (|cx| < 0.36): use a ONE-WHEEL backward micro-pivot
                    //   (-0.31 on the inside tread, 0.0 on the other). That stays cleanly above
                    //   Vector's ~0.27 tread stiction deadband while turning only ~8.8 deg/pulse
                    //   (Δcx ≈ 0.19 < 0.28 deadband width -> mathematically oscillation-free!) and
                    //   stepping ~3.7mm away from the charger backplate.
                    // - For large |cx| >= 0.36: two-wheel blur-free pulse (~16-20 deg/pulse).
                    if (now_ms % 400) < 110 {
                        if cx.abs() < 0.36 {
                            let (ml, mr) = if cx > 0.0 { (0.0, -0.42) } else { (-0.42, 0.0) };
                            act.motors = Some((ml, mr, 0.0, head_level_cmd, 110));
                        } else {
                            let s = cx.signum();
                            act.motors = Some((0.40 * s, -0.40 * s, 0.0, head_level_cmd, 130));
                        }
                    } else {
                        act.motors = Some((0.0, 0.0, 0.0, head_level_cmd, 200));
                    }
                } else {
                    // Only apply gentle odometry axis-centering S-curve when odometry yaw is
                    // reasonably fresh (`|axis_err| <= 36 deg`). If odometry yaw has drifted
                    // larger than 36 deg (e.g. after a rail bump), trust the live visual lock 100%
                    // and drive straight at cx = 0.0 so stale odometry can never steer the charger
                    // out of the camera FOV!
                    let axis_weight = if self.retries == 0 && axis_err.abs() <= 0.63 {
                        ((est_dist - 175.0) / 160.0).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let cx_target = (axis_err * 0.95 * axis_weight).clamp(-0.26, 0.26);
                    let cx_err = cx - cx_target;
                    let steer = (cx_err * 0.34).clamp(-0.14, 0.14);
                    let near_pause = est_dist < 340.0 && (now_ms % 400) >= 200;
                    if near_pause {
                        act.motors = Some((0.0, 0.0, 0.0, head_level_cmd, 220));
                    } else {
                        let base_fwd = 0.44;
                        act.motors = Some((
                            (base_fwd + steer).clamp(0.30, 0.58),
                            (base_fwd - steer).clamp(0.30, 0.58),
                            0.0,
                            head_level_cmd,
                            240,
                        ));
                    }
                }
            }
            DockStage::Spinning180 => {
                let err = normalize_angle(self.spin_target_yaw - pose.yaw_rad);
                let timed_out = now_ms.saturating_sub(self.stage_since_ms) > 6500;
                if err.abs() < 0.08 || (timed_out && err.abs() < 0.32) {
                    self.stage = DockStage::BackingOntoDock;
                    self.stage_since_ms = now_ms;
                    self.rev_anchor_enc = Some([telem.encoders[0].pos, telem.encoders[1].pos]);
                    self.rev_progress_at_ms = now_ms;
                    act.dock_stage = Some(self.stage.as_str());
                    act.face = Some((Emotion::Docking, Some("REVERSING IN".to_string()), (0.0, 0.0)));
                } else if timed_out {
                    // Snagged against alcove furniture mid-spin: pull forward instead of reversing
                    // blindly at the wrong angle!
                    self.retry_anchor_yaw = pose.yaw_rad;
                    self.stage = DockStage::RetryPullout;
                    self.stage_since_ms = now_ms;
                    act.dock_stage = Some(self.stage.as_str());
                    act.log = Some(("dock", "180° spin obstructed -> pulling clear to re-align".to_string()));
                } else if err.abs() < 0.28 {
                    // Fine pulsed trim above low-battery stiction so we land within 4.5° cleanly!
                    let s = err.signum();
                    if (now_ms % 200) < 100 {
                        act.motors = Some((-0.42 * s, 0.42 * s, 0.0, 0.0, 180));
                    } else {
                        act.motors = Some((0.0, 0.0, 0.0, 0.0, 180));
                    }
                } else {
                    let s = err.signum();
                    // Enough torque to finish 180° briskly even on a 3.60-3.66V low battery!
                    let spd = (0.42 + err.abs() * 0.05).clamp(0.42, 0.52);
                    act.motors = Some((-spd * s, spd * s, 0.0, 0.0, 220));
                }
            }
            DockStage::BackingOntoDock => {
                let cur_enc = [telem.encoders[0].pos, telem.encoders[1].pos];
                if let Some(anchor) = self.rev_anchor_enc {
                    if (cur_enc[0] - anchor[0]).abs() >= 6 || (cur_enc[1] - anchor[1]).abs() >= 6 {
                        self.rev_anchor_enc = Some(cur_enc);
                        self.rev_progress_at_ms = now_ms;
                    }
                } else {
                    self.rev_anchor_enc = Some(cur_enc);
                    self.rev_progress_at_ms = now_ms;
                }

                let partial_contact = telem.charger_volts > 0.8 && !telem.on_charger;
                let rail_snag = !partial_contact
                    && now_ms.saturating_sub(self.stage_since_ms) > 650
                    && (now_ms.saturating_sub(self.rev_progress_at_ms) > 950
                        || telem.safety_trip == SafetyTrip::Stall);
                let timed_out = now_ms.saturating_sub(self.stage_since_ms) > 7500;

                if rail_snag || timed_out {
                    self.retries += 1;
                    if self.retries >= 5 {
                        act.log = Some((
                            "dock",
                            "Docking retry limit (5) reached; stopping safely".to_string(),
                        ));
                        act.stop_motors = true;
                        act.next_mode = Some(AutonomyMode::Idle);
                        act.dock_stage = Some("retry_exhausted");
                        act.dock_failed_reason = Some("failed");
                        act.face = Some((Emotion::Alert, Some("DOCK RETRY".to_string()), (0.0, 0.0)));
                        self.reset();
                    } else {
                        // Capture the snag heading directly (immune to accumulated gyro yaw drift!)
                        // and pick lateral shift direction: +1.0 curves RIGHT (-yaw -> -Y).
                        // If the previous shift strictly reduced |axis_err| by >= 6 deg, keep
                        // shifting in the SAME direction instead of blindly oscillating back!
                        self.retry_anchor_yaw = pose.yaw_rad;
                        let snag_yaw_err = normalize_angle(pose.yaw_rad - charger_pose.yaw_rad);
                        let abs_err = snag_yaw_err.abs();
                        if self.retries == 1 {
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
                        act.log = Some((
                            "dock",
                            format!(
                                "Dock attempt {}/4 {} -> pulling forward to re-align",
                                self.retries,
                                if rail_snag { "snagged rail" } else { "missed contacts" }
                            ),
                        ));
                        self.stage = DockStage::RetryPullout;
                        self.stage_since_ms = now_ms;
                        act.dock_stage = Some(self.stage.as_str());
                    }
                } else if partial_contact {
                    let wig = if (now_ms / 160) % 2 == 0 { 1.0 } else { -1.0 };
                    act.motors = Some((-0.37 + 0.06 * wig, -0.37 - 0.06 * wig, 0.0, 0.0, 200));
                } else {
                    let yaw_err = normalize_angle(self.spin_target_yaw - pose.yaw_rad);
                    let yaw_corr = (yaw_err * 0.45).clamp(-0.10, 0.10);
                    act.motors = Some((
                        (-0.45 - yaw_corr).clamp(-0.56, -0.33),
                        (-0.45 + yaw_corr).clamp(-0.56, -0.33),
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
                    // Drift-immune relative lane-change pullout anchored to `retry_anchor_yaw`!
                    // Pulls straight out slightly longer first (0..480ms) so inside narrow ~35cm
                    // alcoves Vector clears the dock rails cleanly before carving laterally!
                    let in_alcove = (pose.x_mm - charger_pose.x_mm) < 280.0
                        && (pose.y_mm - charger_pose.y_mm).abs() < 160.0;
                    let shift_angle = if in_alcove {
                        match self.retries {
                            1 => 0.48f32,
                            2 => 0.56,
                            _ => 0.64,
                        }
                    } else {
                        match self.retries {
                            1 => 0.78f32,
                            2 => 0.85,
                            3 => 0.98,
                            _ => 1.05,
                        }
                    };
                    let target_yaw = if elapsed < 440 {
                        self.retry_anchor_yaw
                    } else if elapsed < 1450 {
                        normalize_angle(self.retry_anchor_yaw - self.retry_shift_dir * shift_angle)
                    } else {
                        normalize_angle(self.retry_anchor_yaw - self.retry_shift_dir * 0.20)
                    };
                    let yaw_err = normalize_angle(target_yaw - pose.yaw_rad);
                    let turn = (yaw_err * 0.48).clamp(-0.20, 0.20);
                    act.motors = Some((
                        (0.52 - turn).clamp(0.32, 0.72),
                        (0.52 + turn).clamp(0.32, 0.72),
                        0.0,
                        head_level_cmd,
                        250,
                    ));
                    if elapsed >= 1750 {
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
