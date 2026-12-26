use crate::map::normalize_angle;
use crate::state::{now_ms, AutonomyMode, BrainState, FlashlightPolicy};
use crate::vision::{self, VisualFingerprint};
use std::sync::Arc;
use std::time::{Duration, Instant};
use vector_proto::{BodyCommand, ChirpPreset, Emotion, FlashlightMode, SafetyTrip};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DockStage {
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
    fn as_str(self) -> &'static str {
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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RoamSubState {
    /// Just rolled off charger & no charger template saved yet: pull out 240mm, spin 180°, snap charger reference
    CaptureChargerTurn,
    CaptureChargerSnap,
    /// Drive along frontier A* waypoints (or open-space forward cruise)
    Explore,
    /// Single-sensor gray-zone dip: pause and gently nudge ~10deg to verify real edge vs dark floor stripe
    CliffProbe,
    /// Back away briefly from close obstacle/cliff/stall
    BackAway,
    /// Pivot away from immediate obstacle
    PivotClear,
    /// Active ±42° ToF laser fan sweep to paint crisp 2D walls & doorways into the grid
    LaserFanLeft,
    LaserFanRight,
    LaserFanCenter,
}

/// Telemetry / vision older than this is not acted on.
const TELEMETRY_STALE: Duration = Duration::from_millis(1000);
const VISION_STALE: Duration = Duration::from_millis(1000);
/// Unreachable frontiers are skipped for a while; reached ones briefly (so a frontier that cannot
/// be resolved from where it is does not attract the robot back immediately).
const FRONTIER_UNREACHABLE_TTL: Duration = Duration::from_secs(180);
const FRONTIER_VISITED_TTL: Duration = Duration::from_secs(60);
const FRONTIER_BLACKLIST_MAX: usize = 16;
const FRONTIER_MAX_ABORTS: u8 = 3;
/// With no usable frontier: creep forward this long, then pivot, then call exploration done.
const NO_FRONTIER_CRUISE: Duration = Duration::from_millis(2500);
const NO_FRONTIER_GRACE: Duration = Duration::from_secs(12);
/// Navigation limits (Navigating / ReturningHome).
const MAX_NAV_REPLANS: u8 = 5;
const NAV_TIMEOUT: Duration = Duration::from_secs(180);
const RETURN_HOME_TIMEOUT: Duration = Duration::from_secs(240);
const NAV_WAYPOINT_TIMEOUT: Duration = Duration::from_secs(15);
const NAV_BLOCKED_REPLAN: Duration = Duration::from_millis(700);
/// Automatic (low battery / quiet hours) return-home attempts before the robot stays put.
const MAX_HOME_ATTEMPTS: u8 = 3;
/// Battery must stay healthy (and quiet hours over) this long before failed attempts are forgotten.
const HOME_ATTEMPT_RESET: Duration = Duration::from_secs(600);

/// Cooldown after the n-th failed return-home attempt: 60 s, 120 s, 240 s...
fn home_backoff(fails: u8) -> Duration {
    Duration::from_secs(60u64 << fails.saturating_sub(1).min(4))
}

fn blacklist_frontier(list: &mut Vec<(f32, f32, Instant)>, f: (f32, f32), until: Instant) {
    if list.len() >= FRONTIER_BLACKLIST_MAX {
        list.remove(0);
    }
    list.push((f.0, f.1, until));
}

/// Zero-motor command (does not clear audio like `EmergencyStop` does).
async fn stop_motors(state: &Arc<BrainState>) {
    state
        .send_body_cmd(BodyCommand::SetMotors { left: 0.0, right: 0.0, lift: 0.0, head: 0.0, ttl_ms: 200 })
        .await;
}

/// Stop driving, drop the route, report via log + face, and go Idle.
async fn stop_with_report(state: &Arc<BrainState>, kind: &str, msg: String, caption: &str) {
    stop_motors(state).await;
    state.nav_waypoints.write().await.clear();
    state.log(kind, msg).await;
    state.play_chirp(ChirpPreset::Error).await;
    state.set_face(Emotion::Alert, Some(caption.to_string()), (0.0, 0.0)).await;
    state.set_mode(AutonomyMode::Idle).await;
}

/// Runs the autonomous behavior, frontier exploration, active ToF laser sweeps,
/// tag-free visual place recognition, hazard mapping, visual docking, VLM curiosity,
/// and SIDE2 attention loop @ 10 Hz.
pub async fn run_autonomy_loop(state: Arc<BrainState>) {
    let mut last_jpeg_seq = 0u64;
    let mut last_vlm = Instant::now() - Duration::from_secs(60);
    let mut last_attention_poll = Instant::now();
    let mut last_map_save = Instant::now();
    let mut seen_attention_titles: Vec<String> = Vec::new();
    let mut attention_task: Option<tokio::task::JoinHandle<Vec<crate::familiar::AttentionItem>>> = None;
    let mut latest_fp: Option<VisualFingerprint> = None;

    // Telemetry / vision freshness
    let mut last_telem_key = (0u32, 0u64);
    let mut last_telem_at = Instant::now();
    let mut telem_stale = false;
    let mut head_pitch_filt: Option<f32> = None;
    let mut vision_task: Option<(tokio::task::JoinHandle<Option<vision::VisionResult>>, Instant)> = None;
    let mut vision_frame_at = Instant::now() - Duration::from_secs(60);
    let mut vision_stale_marked = true;
    // 2-frame temporal confirmation for native_chevron to kill 1-frame flicker false positives
    let mut charger_confirm: Option<(f32, u8)> = None;

    // Frontier bookkeeping
    let mut frontier_blacklist: Vec<(f32, f32, Instant)> = Vec::new();
    let mut roam_frontier: Option<(f32, f32)> = None;
    let mut roam_frontier_aborts = 0u8;
    let mut no_frontier_since: Option<Instant> = None;

    // Navigation limits
    let mut nav_active_mode: Option<AutonomyMode> = None;
    let mut nav_goal: Option<(f32, f32)> = None;
    let mut nav_started_at = Instant::now();
    let mut nav_wp_since = Instant::now();
    let mut nav_blocked_since: Option<Instant> = None;
    let mut nav_detour_until: Option<Instant> = None;
    let mut nav_detour_dir = 1.0f32;
    let mut nav_replans = 0u8;

    // Automatic return-home attempts (low battery / quiet hours)
    let mut home_fail_count = 0u8;
    let mut home_backoff_until = Instant::now();
    let mut home_ok_since: Option<Instant> = None;
    let mut quiet_return_pending = false;
    let mut last_stranded_notice = Instant::now() - Duration::from_secs(120);

    // Roam & laser sweep state
    let mut roam_sub = RoamSubState::Explore;
    let mut roam_turn_dir = 1.0f32;
    let mut roam_state_until = Instant::now();
    let mut sweep_anchor_yaw = 0.0f32;
    let mut next_sweep_at = Instant::now() + Duration::from_secs(6);
    let mut last_hazard_trip_at = Instant::now() - Duration::from_secs(10);
    let mut charger_rollout_start: Option<Instant> = None;
    let mut active_flashlight = FlashlightMode::Off;
    let mut cliff_escape_fwd = false;
    let mut cliff_probe_dir = 1.0f32;
    let mut last_probe_at = Instant::now() - Duration::from_secs(10);
    let mut last_keepout_log_at = Instant::now() - Duration::from_secs(10);

    // Full 360° scan state
    let mut scan360_accum_rad = 0.0f32;
    let mut scan360_last_yaw: Option<f32> = None;
    let mut scan360_started_at = Instant::now();

    // Visual docking & scheduled patrol state
    let mut dock_stage = DockStage::PrePosture;
    let mut dock_spin_target_yaw = 0.0f32;
    let mut dock_stage_since = Instant::now();
    let mut dock_started_at = Instant::now();
    let mut dock_retries = 0u8;
    let mut dock_rev_anchor_enc: Option<[i32; 2]> = None;
    let mut dock_rev_progress_at = Instant::now();
    let mut dock_active_attempt = false;
    let mut scheduled_run_deadline: Option<Instant> = None;
    let mut scheduled_silent = false;

    let mut tick = tokio::time::interval(Duration::from_millis(100));

    loop {
        tick.tick().await;

        let connected = state.robot.read().await.connected;
        if !connected {
            last_telem_at = Instant::now();
            continue;
        }

        let telem = state.telemetry.read().await.clone();

        // 0. Telemetry age: never act on a frozen snapshot of the world
        let telem_key = (telem.seq, telem.timestamp_ms);
        if telem_key != last_telem_key {
            last_telem_key = telem_key;
            last_telem_at = Instant::now();
            if telem_stale {
                telem_stale = false;
                state.log("safety", "Telemetry resumed").await;
            }
        }
        if last_telem_at.elapsed() > TELEMETRY_STALE {
            if !telem_stale {
                telem_stale = true;
                state.log("safety", "Telemetry stale (>1 s): holding still").await;
            }
            stop_motors(&state).await;
            continue;
        }

        // Compute head pitch from BMI160 gravity vector (level: ax ≈ -1g, az ≈ 0; looking up tilts az),
        // low-passed so accelerations while driving do not jerk the horizon around
        let head_pitch_raw = telem.imu.accel_g[2].atan2(-telem.imu.accel_g[0].min(-0.1)).clamp(-0.6, 0.7);
        let head_pitch_rad = match head_pitch_filt {
            Some(prev) => prev * 0.8 + head_pitch_raw * 0.2,
            None => head_pitch_raw,
        };
        head_pitch_filt = Some(head_pitch_rad);

        // 1. Run local pure-Rust vision pipeline on new JPEGs (decoded on the blocking pool, one
        //    frame at a time, so a slow decode can never stall this loop):
        //    - Tag-free VisualFingerprint extraction + relocalization
        //    - Wide-FOV 16-column floor-obstacle boundary scan -> soft occupancy projection
        //    - Charger detection (optional Tag 0 -> native chevron -> saved visual charger memory)
        if vision_task.as_ref().map_or(false, |(h, _)| h.is_finished()) {
            if let Some((handle, frame_at)) = vision_task.take() {
                if let Ok(Some(vres)) = handle.await {
                    let ts = now_ms();
                    let mut reloc_kf = None;
                    let mut reloc_score = 0.0f32;
                    let picked_up = telem.safety_trip == SafetyTrip::PickedUp;

                    {
                        let mut map = state.map.write().await;
                        // Optional AprilTag relocalization if any tags happen to be visible
                        if !picked_up {
                            for t in &vres.tags {
                                map.observe_apriltag(t.id, t.dist_mm, t.bearing_rad, ts);
                            }
                        }
                        // Dark-room vision guard: below cam_luma < 14 (pitch dark without flashlight),
                        // skip noisy monocular floor projection & visual keyframes and trust active IR ToF + IMU!
                        let vision_usable = telem.cam_luma >= 14.0 || telem.flashlight != FlashlightMode::Off;
                        if vision_usable && !telem.on_charger && !picked_up {
                            map.project_vision_obstacles(&vres.obstacle_rays_mm);
                        }
                        // Tag-free visual keyframe place recognition & memory recording
                        let allow_record = vision_usable && !telem.on_charger && telem.safety_trip == SafetyTrip::None;
                        if vision_usable && !picked_up {
                            if let Some((kf_id, score)) = map.process_visual_keyframe(
                                &vres.fingerprint,
                                telem.prox.raw_range_mm,
                                ts,
                                allow_record,
                            ) {
                                reloc_kf = Some(kf_id);
                                reloc_score = score;
                            }
                        }
                    }

                    latest_fp = Some(vres.fingerprint);
                    vision_frame_at = frame_at;
                    vision_stale_marked = false;

                    // Require usable lighting (luma >= 10 or flashlight on) and 2 consecutive
                    // spatially consistent frames for native_chevron to eliminate floor-glare flicker!
                    let dark_noisy = telem.cam_luma < 10.0 && telem.flashlight == FlashlightMode::Off;
                    let confirmed_charger = if !vres.charger_detected || dark_noisy {
                        charger_confirm = None;
                        false
                    } else if vres.charger_source == "apriltag" {
                        charger_confirm = Some((vres.charger_cx_norm, 2));
                        true
                    } else {
                        let streak = match charger_confirm {
                            Some((prev_cx, n)) if (prev_cx - vres.charger_cx_norm).abs() < 0.18 => {
                                n.saturating_add(1)
                            }
                            _ => 1,
                        };
                        charger_confirm = Some((vres.charger_cx_norm, streak));
                        streak >= 2
                    };

                    let mut vis = state.vision.write().await;
                    vis.charger_detected = confirmed_charger;
                    vis.charger_cx_norm = if confirmed_charger { vres.charger_cx_norm } else { 0.0 };
                    vis.charger_size_norm = if confirmed_charger { vres.charger_size_norm } else { 0.0 };
                    vis.charger_dist_mm = if confirmed_charger { vres.charger_dist_mm } else { 0.0 };
                    vis.charger_source = if confirmed_charger {
                        vres.charger_source.to_string()
                    } else {
                        "none".to_string()
                    };
                    vis.detected_tags = vres.tags.iter().map(|t| t.to_ui()).collect();
                    if reloc_kf.is_some() {
                        vis.visual_reloc_kf = reloc_kf;
                        vis.visual_reloc_score = reloc_score;
                    }
                }
            }
        }
        if vision_task.is_none() {
            let (jpg_seq, jpg_bytes) = {
                let g = state.latest_jpeg.read().await;
                (g.0, if g.0 > last_jpeg_seq { g.1.clone() } else { Vec::new() })
            };
            if jpg_seq > last_jpeg_seq && !jpg_bytes.is_empty() {
                last_jpeg_seq = jpg_seq;
                let charger_tpls = state.map.read().await.charger_keyframes.clone();
                let handle = tokio::task::spawn_blocking(move || {
                    vision::analyze_jpeg(&jpg_bytes, head_pitch_rad, &charger_tpls)
                });
                vision_task = Some((handle, Instant::now()));
            }
        }
        // A charger detection is only as fresh as the frame it came from
        let vision_fresh = vision_frame_at.elapsed() < VISION_STALE;
        if !vision_fresh && !vision_stale_marked {
            vision_stale_marked = true;
            let mut vis = state.vision.write().await;
            vis.charger_detected = false;
            vis.charger_source = "none".to_string();
        }

        // 2. Automatically stamp permanent Hazard Keep-Out Zones (and virtual cliff barriers on confirmed 2-sensor edges!)
        if matches!(telem.safety_trip, SafetyTrip::Cliff | SafetyTrip::Stall)
            && !telem.on_charger
            && last_hazard_trip_at.elapsed() >= Duration::from_secs(2)
        {
            last_hazard_trip_at = Instant::now();
            if telem.safety_trip == SafetyTrip::Cliff {
                let both_front = (telem.cliff_mask & 0b0011) == 0b0011;
                let mut map = state.map.write().await;
                map.record_hazard("cliff", 65.0, 145.0, now_ms());
                if both_front {
                    if let Some(line) = map.stamp_cliff_barrier_ahead(70.0, 130.0) {
                        drop(map);
                        state
                            .log(
                                "map",
                                format!(
                                    "Confirmed multi-sensor cliff edge -> stamped virtual barrier #{}",
                                    line.id
                                ),
                            )
                            .await;
                    } else {
                        drop(map);
                    }
                } else {
                    drop(map);
                    state.log("map", "Learned cliff hazard keep-out zone on map").await;
                }
            } else {
                let stamped = {
                    let mut map = state.map.write().await;
                    // Stamp on the side of travel (reversing in BackAway / BackingOntoDock)
                    let side = map.travel_sign();
                    map.record_hazard("stall", 55.0 * side, 130.0, now_ms())
                };
                if stamped {
                    state.log("map", "Learned stall hazard keep-out zone on map").await;
                }
            }
        }

        // 3. Periodic map auto-save every 25s
        if last_map_save.elapsed() >= Duration::from_secs(25) {
            let expired = state.map.write().await.prune_expired_hazards(now_ms());
            if expired > 0 {
                state.log("map", format!("Forgot {} expired hazard zone(s)", expired)).await;
            }
            state.save_map().await;
            last_map_save = Instant::now();
        }

        let cfg = state.cfg.read().await.clone();
        let mode = *state.mode.read().await;
        let quiet = cfg.is_quiet_hours_now();
        let fl_policy = *state.flashlight_policy.read().await;

        // Auto / Manual Flashlight Mode controller:
        // - VisualDocking ALWAYS gets FullWhite in dim light (< 38 luma), even during quiet hours /
        //   scheduled silent night patrols, so the charger backplate icon is crisp in pitch dark!
        // - Silent night mapping keeps cruise headlight Off (trusts active IR ToF + IMU + cliffs).
        let is_scheduled_active = scheduled_run_deadline.is_some();
        let desired_fl = match fl_policy {
            FlashlightPolicy::Off => FlashlightMode::Off,
            FlashlightPolicy::Visor => FlashlightMode::Visor,
            FlashlightPolicy::FullWhite => FlashlightMode::FullWhite,
            FlashlightPolicy::Auto => {
                if mode == AutonomyMode::VisualDocking {
                    if telem.cam_luma < 38.0 {
                        FlashlightMode::FullWhite
                    } else if telem.cam_luma > 58.0 {
                        FlashlightMode::Off
                    } else {
                        active_flashlight
                    }
                } else {
                    let active_nav = matches!(
                        mode,
                        AutonomyMode::CuriousRoam
                            | AutonomyMode::Scan360
                            | AutonomyMode::ReturningHome
                            | AutonomyMode::Navigating
                    );
                    if quiet || !active_nav || (is_scheduled_active && scheduled_silent) {
                        FlashlightMode::Off
                    } else if telem.cam_luma < 26.0 {
                        FlashlightMode::Visor
                    } else if telem.cam_luma > 46.0 {
                        FlashlightMode::Off
                    } else {
                        active_flashlight
                    }
                }
            }
        };
        if desired_fl != active_flashlight {
            active_flashlight = desired_fl;
            state
                .send_body_cmd(BodyCommand::SetFlashlight { mode: active_flashlight })
                .await;
            state
                .log(
                    "light",
                    format!(
                        "Flashlight -> {:?} (luma={:.1}, policy={:?})",
                        active_flashlight, telem.cam_luma, fl_policy
                    ),
                )
                .await;
        }

        // 4. Poll Familiar SIDE2 attention every 25s (honoring quiet hours). The HTTP request runs
        //    in its own task so a slow endpoint can never stall the guards below.
        if attention_task.as_ref().map_or(false, |h| h.is_finished()) {
            if let Some(handle) = attention_task.take() {
                let items = handle.await.unwrap_or_default();
                if !quiet {
                    for item in items {
                        if !seen_attention_titles.contains(&item.title) {
                            seen_attention_titles.push(item.title.clone());
                            if seen_attention_titles.len() > 20 {
                                seen_attention_titles.remove(0);
                            }
                            state.log("alert", format!("SIDE2/Familiar alert: {} — {}", item.title, item.detail)).await;
                            state.set_face(Emotion::Alert, Some(item.title.chars().take(20).collect()), (0.0, -0.15)).await;
                            state.play_chirp(ChirpPreset::Alert).await;
                            state.send_body_cmd(BodyCommand::SetLeds {
                                front: [255, 160, 0],
                                middle: [255, 120, 0],
                                back: [180, 60, 0],
                            }).await;
                            break;
                        }
                    }
                }
            }
        }
        if !quiet
            && attention_task.is_none()
            && last_attention_poll.elapsed() >= Duration::from_secs(25)
            && matches!(mode, AutonomyMode::Idle | AutonomyMode::CuriousRoam | AutonomyMode::Charging)
        {
            last_attention_poll = Instant::now();
            let st = Arc::clone(&state);
            attention_task = Some(tokio::spawn(async move {
                match tokio::time::timeout(Duration::from_secs(8), st.ai.poll_familiar_attention()).await {
                    Ok(Ok(items)) => items,
                    _ => Vec::new(),
                }
            }));
        }

        // Automatic return-home & distance-aware battery bookkeeping
        let picked_up = telem.safety_trip == SafetyTrip::PickedUp;
        let dist_home_m = state.map.read().await.distance_to_charger_mm() / 1000.0;
        let effective_low_batt_v =
            (cfg.low_battery_volts + (dist_home_m * 0.04).min(0.14)).clamp(3.65, 3.82);
        let low_batt = !telem.on_charger
            && telem.battery_volts > 2.5
            && telem.battery_volts <= effective_low_batt_v;
        if telem.on_charger {
            home_fail_count = 0;
            quiet_return_pending = false;
            home_ok_since = None;
            // Being docked resets any scheduled-dock failure circuit breaker
            let mut sched = state.schedule.write().await;
            if sched.consecutive_dock_failures > 0 {
                sched.consecutive_dock_failures = 0;
                drop(sched);
                state.save_schedule().await;
                state.broadcast_schedule().await;
            }
        } else if !low_batt && !quiet {
            quiet_return_pending = false;
            let since = *home_ok_since.get_or_insert_with(Instant::now);
            if since.elapsed() >= HOME_ATTEMPT_RESET {
                home_fail_count = 0;
            }
        } else {
            home_ok_since = None;
        }
        let home_attempt_allowed =
            !picked_up && home_fail_count < MAX_HOME_ATTEMPTS && Instant::now() >= home_backoff_until;

        // 4b. Scheduled autonomous mapping patrol launcher & run-time cap
        if matches!(
            mode,
            AutonomyMode::Charging | AutonomyMode::Idle | AutonomyMode::QuietSleep
        ) && !picked_up
            && scheduled_run_deadline.is_none()
        {
            let local_hour = chrono::Local::now()
                .format("%H")
                .to_string()
                .parse::<u8>()
                .unwrap_or(12);
            let now_epoch = now_ms();
            let launch = {
                let mut sched = state.schedule.write().await;
                if sched.due_to_launch(now_epoch, local_hour, telem.on_charger, telem.battery_volts) {
                    sched.last_run_ms = now_epoch;
                    Some((sched.max_run_mins, sched.silent_night_mode))
                } else {
                    None
                }
            };
            if let Some((max_mins, silent)) = launch {
                scheduled_run_deadline = Some(Instant::now() + Duration::from_secs(max_mins as u64 * 60));
                scheduled_silent = silent;
                {
                    let mut ds = state.dock_stats.write().await;
                    ds.active_run_scheduled = true;
                }
                state.save_schedule().await;
                state.broadcast_schedule().await;
                state
                    .log(
                        "schedule",
                        format!(
                            "Launching scheduled mapping patrol (max {}m, silent={})",
                            max_mins, silent
                        ),
                    )
                    .await;
                state
                    .set_face(Emotion::Curious, Some("NIGHT MAP".to_string()), (0.0, 0.0))
                    .await;
                state.set_mode(AutonomyMode::CuriousRoam).await;
                continue;
            }
        }
        if let Some(deadline) = scheduled_run_deadline {
            if mode == AutonomyMode::CuriousRoam && Instant::now() >= deadline {
                state
                    .log(
                        "schedule",
                        "Scheduled mapping patrol time reached -> returning to charger",
                    )
                    .await;
                state
                    .set_face(Emotion::Docking, Some("MAP -> DOCK".to_string()), (0.0, 0.0))
                    .await;
                state.nav_waypoints.write().await.clear();
                state.set_mode(AutonomyMode::ReturningHome).await;
                dock_stage = DockStage::PrePosture;
                dock_retries = 0;
                continue;
            }
        }

        // 5. Quiet hours guard: a roaming robot (unless on an active scheduled night patrol!)
        //    first goes home to the charger (bounded attempts), and only sleeps where it stands if
        //    it was idle or could not get there
        if quiet
            && scheduled_run_deadline.is_none()
            && matches!(
                mode,
                AutonomyMode::CuriousRoam | AutonomyMode::Scan360 | AutonomyMode::Idle | AutonomyMode::QuietSleep
            )
        {
            if matches!(mode, AutonomyMode::CuriousRoam | AutonomyMode::Scan360) && !telem.on_charger {
                quiet_return_pending = true;
            }
            if quiet_return_pending && !telem.on_charger && home_attempt_allowed {
                state.log("quiet", "Quiet hours — returning to the charger before sleeping").await;
                state.set_face(Emotion::Docking, Some("QUIET -> DOCK".to_string()), (0.0, 0.0)).await;
                state.nav_waypoints.write().await.clear();
                state.set_mode(AutonomyMode::ReturningHome).await;
                dock_stage = DockStage::PrePosture;
                dock_retries = 0;
                continue;
            }
            if mode != AutonomyMode::QuietSleep {
                state.nav_waypoints.write().await.clear();
                state.set_mode(AutonomyMode::QuietSleep).await;
                state.send_body_cmd(BodyCommand::SetMotors { left: 0.0, right: 0.0, lift: 0.0, head: -0.35, ttl_ms: 350 }).await;
                state.set_face(Emotion::Sleepy, Some("QUIET HOURS".to_string()), (0.0, 0.25)).await;
                state.send_body_cmd(BodyCommand::SetLeds { front: [0, 0, 12], middle: [0, 0, 8], back: [0, 0, 4] }).await;
                continue;
            }
        }
        if !quiet && mode == AutonomyMode::QuietSleep {
            state.set_mode(AutonomyMode::Idle).await;
            state.set_face(Emotion::Happy, None, (0.0, 0.0)).await;
        }

        // 6. Low battery guard -> head home to dock (distance-aware voltage threshold!)
        if low_batt
            && matches!(
                mode,
                AutonomyMode::CuriousRoam
                    | AutonomyMode::Scan360
                    | AutonomyMode::Navigating
                    | AutonomyMode::Idle
                    | AutonomyMode::QuietSleep
            )
        {
            let driving = matches!(
                mode,
                AutonomyMode::CuriousRoam | AutonomyMode::Scan360 | AutonomyMode::Navigating
            );
            if home_attempt_allowed {
                state.log("battery", format!(
                    "Low battery ({:.2}V <= {:.2}V @ {:.1}m home) — returning to charger (attempt {}/{})",
                    telem.battery_volts, effective_low_batt_v, dist_home_m, home_fail_count + 1, MAX_HOME_ATTEMPTS
                )).await;
                if !(scheduled_run_deadline.is_some() && scheduled_silent) {
                    state.play_chirp(ChirpPreset::Dock).await;
                }
                state.set_face(Emotion::Docking, Some("LOW BATT -> DOCK".to_string()), (0.0, 0.0)).await;
                state.nav_waypoints.write().await.clear();
                state.set_mode(AutonomyMode::ReturningHome).await;
                dock_stage = DockStage::PrePosture;
                dock_retries = 0;
                continue;
            }
            // Cooling down, picked up, or out of attempts: conserve what is left and stay put
            if driving {
                stop_motors(&state).await;
                state.nav_waypoints.write().await.clear();
                state.set_mode(AutonomyMode::Idle).await;
            }
            if home_fail_count >= MAX_HOME_ATTEMPTS && last_stranded_notice.elapsed() >= Duration::from_secs(60) {
                last_stranded_notice = Instant::now();
                state.log("battery", format!(
                    "Low battery ({:.2}V) and the charger could not be reached after {} attempts — staying put, please dock me",
                    telem.battery_volts, MAX_HOME_ATTEMPTS
                )).await;
                state.play_chirp(ChirpPreset::Error).await;
                state.set_face(Emotion::Alert, Some("LOW BATT: HELP".to_string()), (0.0, 0.0)).await;
                state.send_body_cmd(BodyCommand::SetLeds { front: [40, 0, 0], middle: [20, 0, 0], back: [8, 0, 0] }).await;
            }
            continue;
        }

        // Per-mode state that must not survive leaving the mode
        if mode != AutonomyMode::Scan360 {
            // An interrupted scan must not leave a stale anchor that ends the next one instantly
            scan360_last_yaw = None;
        }
        if !matches!(mode, AutonomyMode::Navigating | AutonomyMode::ReturningHome) {
            nav_active_mode = None;
            nav_goal = None;
        }
        if mode != AutonomyMode::CuriousRoam {
            no_frontier_since = None;
        }

        // 7. Execute active autonomy state machine
        match mode {
            AutonomyMode::Idle
            | AutonomyMode::QuietSleep
            | AutonomyMode::Listening
            | AutonomyMode::Thinking
            | AutonomyMode::Speaking
            | AutonomyMode::Alerting => {
                scan360_last_yaw = None;
                charger_rollout_start = None;
            }

            AutonomyMode::Charging => {
                if !telem.on_charger {
                    state.set_mode(AutonomyMode::Idle).await;
                }
            }

            AutonomyMode::Scan360 => {
                let pose = state.map.read().await.pose;
                if scan360_last_yaw.is_none() {
                    scan360_accum_rad = 0.0;
                    scan360_last_yaw = Some(pose.yaw_rad);
                    scan360_started_at = Instant::now();
                    state.set_face(Emotion::Curious, Some("SCANNING 360°".to_string()), (0.3, -0.1)).await;
                    state.play_chirp(ChirpPreset::Curious).await;
                } else if let Some(prev) = scan360_last_yaw {
                    let step = normalize_angle(pose.yaw_rad - prev).abs();
                    scan360_accum_rad += step;
                    scan360_last_yaw = Some(pose.yaw_rad);
                }

                // Trigger a VLM curiosity snapshot halfway through the 360° sweep
                if scan360_accum_rad > std::f32::consts::PI * 0.9
                    && scan360_accum_rad < std::f32::consts::PI * 1.15
                    && state.ai.is_vlm_configured()
                    && last_vlm.elapsed() >= Duration::from_secs(12)
                {
                    last_vlm = Instant::now();
                    let st = Arc::clone(&state);
                    tokio::spawn(async move { run_vlm_curiosity(st).await });
                }

                if scan360_accum_rad >= std::f32::consts::TAU - 0.15
                    || scan360_started_at.elapsed() > Duration::from_secs(12)
                {
                    stop_motors(&state).await;
                    scan360_last_yaw = None;
                    state.save_map().await;
                    state.log("map", "Completed 360° ToF + vision sweep scan").await;
                    state.play_chirp(ChirpPreset::Happy).await;
                    state.set_face(Emotion::Happy, Some("SCAN DONE!".to_string()), (0.0, 0.0)).await;
                    state.set_mode(AutonomyMode::Idle).await;
                } else {
                    // Steady slow pivot so ToF paints dense 360° walls + keyframes cover all angles
                    state.send_body_cmd(BodyCommand::SetMotors {
                        left: -0.34,
                        right: 0.34,
                        lift: 0.0,
                        head: 0.0,
                        ttl_ms: 240,
                    }).await;
                }
            }

            AutonomyMode::CuriousRoam => {
                // Roll cleanly off the charger first!
                if telem.on_charger {
                    if charger_rollout_start.is_none() {
                        charger_rollout_start = Some(Instant::now());
                    }
                    state.set_face(Emotion::Happy, Some("ROLLING OUT!".to_string()), (0.0, 0.0)).await;
                    state.send_body_cmd(BodyCommand::SetMotors {
                        left: 0.50,
                        right: 0.50,
                        lift: 0.0,
                        head: 0.0,
                        ttl_ms: 400,
                    }).await;
                    continue;
                }

                // Right after rolling off charger for the very first time, learn our charger's visual template (tag-free!)
                if let Some(started) = charger_rollout_start {
                    let need_charger_tpl = state.map.read().await.charger_keyframes.is_empty();
                    if need_charger_tpl && started.elapsed() >= Duration::from_millis(900) {
                        charger_rollout_start = None;
                        let pose = state.map.read().await.pose;
                        sweep_anchor_yaw = normalize_angle(pose.yaw_rad + std::f32::consts::PI);
                        roam_sub = RoamSubState::CaptureChargerTurn;
                        roam_state_until = Instant::now() + Duration::from_millis(2600);
                        state.log("dock", "Learning tag-free visual memory of charger dock...").await;
                        state.set_face(Emotion::Curious, Some("LEARNING DOCK".to_string()), (0.0, 0.0)).await;
                    } else if !need_charger_tpl {
                        charger_rollout_start = None;
                    }
                }

                let obstacle_mm = telem.prox.raw_range_mm;
                let prox_valid = telem.prox.signal_rate_mcps > 1200 && obstacle_mm > 20;
                let too_close = prox_valid && obstacle_mm < 155;
                let cliff_or_stall = matches!(telem.safety_trip, SafetyTrip::Cliff | SafetyTrip::Stall);

                let now = Instant::now();
                let pose = state.map.read().await.pose;
                // 130mm look-ahead geofence check against permanent virtual cliff/stair barriers
                let look_x = pose.x_mm + 130.0 * pose.yaw_rad.cos();
                let look_y = pose.y_mm + 130.0 * pose.yaw_rad.sin();
                let near_keepout = state.map.read().await.is_near_keepout_line(look_x, look_y);

                if (too_close || cliff_or_stall || near_keepout) && roam_sub == RoamSubState::Explore {
                    roam_sub = RoamSubState::BackAway;
                    roam_state_until = now + Duration::from_millis(550);
                    roam_turn_dir = if (now_ms() / 1000) % 2 == 0 { 1.0 } else { -1.0 };
                    // If ONLY a rear cliff tripped (not front), pull forward away from the rear edge instead of reversing!
                    let rear_only = (telem.cliff_mask & 0b1100) != 0
                        && (telem.cliff_mask & 0b0011) == 0
                        && !too_close
                        && !near_keepout;
                    cliff_escape_fwd = rear_only;
                    if near_keepout && last_keepout_log_at.elapsed() >= Duration::from_secs(4) {
                        last_keepout_log_at = now;
                        state.log("safety", "Virtual cliff/no-go barrier ahead -> steering clear").await;
                    }
                    state.nav_waypoints.write().await.clear();
                    state.map.write().await.active_frontier = None;
                    // A frontier we keep bouncing off is not worth another try for a while
                    if let Some(f) = roam_frontier {
                        roam_frontier_aborts += 1;
                        if roam_frontier_aborts >= FRONTIER_MAX_ABORTS {
                            blacklist_frontier(&mut frontier_blacklist, f, now + FRONTIER_UNREACHABLE_TTL);
                            roam_frontier = None;
                            roam_frontier_aborts = 0;
                        }
                    }
                    state.set_face(Emotion::Curious, None, (roam_turn_dir * 0.5, 0.0)).await;
                } else if roam_sub == RoamSubState::Explore
                    && last_probe_at.elapsed() >= Duration::from_secs(3)
                {
                    // Single-sensor "Creep & Verify": exactly one front sensor in gray zone [thresh..thresh+38]
                    let front_gray = telem.cliff_gray_mask & 0b0011;
                    if front_gray == 0b0001 || front_gray == 0b0010 {
                        roam_sub = RoamSubState::CliffProbe;
                        roam_state_until = now + Duration::from_millis(620);
                        cliff_probe_dir = if front_gray == 0b0001 { 1.0 } else { -1.0 };
                        last_probe_at = now;
                        state
                            .set_face(Emotion::Curious, Some("CHECKING EDGE".to_string()), (0.0, 0.3))
                            .await;
                    }
                }

                match roam_sub {
                    RoamSubState::CaptureChargerTurn => {
                        let err = normalize_angle(sweep_anchor_yaw - pose.yaw_rad);
                        if err.abs() < 0.18 || now >= roam_state_until {
                            roam_sub = RoamSubState::CaptureChargerSnap;
                            roam_state_until = now + Duration::from_millis(550);
                            stop_motors(&state).await;
                        } else {
                            let s = err.signum();
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: -0.36 * s,
                                right: 0.36 * s,
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 220,
                            }).await;
                        }
                    }
                    RoamSubState::CaptureChargerSnap => {
                        if now >= roam_state_until {
                            if let Some(ref fp) = latest_fp {
                                state.map.write().await.save_charger_template(fp.clone());
                                state.save_map().await;
                                state.log("dock", "Saved tag-free visual charger memory!").await;
                                state.play_chirp(ChirpPreset::Ack).await;
                            }
                            // Turn back out into the room & start exploring
                            roam_sub = RoamSubState::PivotClear;
                            roam_turn_dir = 1.0;
                            roam_state_until = now + Duration::from_millis(1200);
                        }
                    }
                    RoamSubState::Explore => {
                        // Periodic ±42° active laser fan sweep to paint sharp walls & doorways
                        if now >= next_sweep_at {
                            sweep_anchor_yaw = pose.yaw_rad;
                            roam_sub = RoamSubState::LaserFanLeft;
                            roam_state_until = now + Duration::from_millis(1100);
                            state.set_face(Emotion::Curious, Some("SCANNING".to_string()), (-0.5, -0.1)).await;
                            continue;
                        }

                        // Frontier-driven A* planning: if no active waypoints, pick best unexplored frontier!
                        let mut next_wp = state.nav_waypoints.read().await.front().copied();
                        if next_wp.is_none() {
                            frontier_blacklist.retain(|b| b.2 > now);
                            let avoid: Vec<(f32, f32)> = frontier_blacklist.iter().map(|b| (b.0, b.1)).collect();
                            // Plan under a map read lock only, then store the result: never hold
                            // nav_waypoints across map locking + A*
                            let (target, plan) = {
                                let map = state.map.read().await;
                                match map.find_best_frontier_excluding(&avoid) {
                                    Some((fx, fy)) => (Some((fx, fy)), map.try_plan_path_mm(fx, fy)),
                                    None => (None, None),
                                }
                            };
                            match (target, plan) {
                                (Some(f), Some(path)) => {
                                    state.map.write().await.active_frontier = Some(f);
                                    let same = roam_frontier.map_or(false, |p| (p.0 - f.0).hypot(p.1 - f.1) < 250.0);
                                    if !same {
                                        roam_frontier_aborts = 0;
                                    }
                                    roam_frontier = Some(f);
                                    no_frontier_since = None;
                                    next_wp = path.first().copied();
                                    *state.nav_waypoints.write().await = path.into();
                                }
                                (Some(f), None) => {
                                    // No route: skip this frontier for a while and pick another next tick
                                    blacklist_frontier(&mut frontier_blacklist, f, now + FRONTIER_UNREACHABLE_TTL);
                                    state.map.write().await.active_frontier = None;
                                    state.log("map", format!(
                                        "No route to frontier ({:.0}, {:.0}) mm — skipping it for a while", f.0, f.1
                                    )).await;
                                    continue;
                                }
                                (None, _) => {
                                    state.map.write().await.active_frontier = None;
                                    roam_frontier = None;
                                    let since = *no_frontier_since.get_or_insert(now);
                                    if now.duration_since(since) >= NO_FRONTIER_GRACE {
                                        // Nothing left to explore: end cleanly instead of cruising forever
                                        no_frontier_since = None;
                                        stop_motors(&state).await;
                                        state.log("map", "Exploration complete: no reachable unexplored frontier left").await;
                                        state.save_map().await;
                                        let home = state.map.read().await.charger_pose;
                                        if (pose.x_mm - home.x_mm).hypot(pose.y_mm - home.y_mm) > 250.0 {
                                            state.set_face(Emotion::Docking, Some("EXPLORED -> HOME".to_string()), (0.0, 0.0)).await;
                                            state.nav_waypoints.write().await.clear();
                                            state.set_mode(AutonomyMode::ReturningHome).await;
                                            dock_stage = DockStage::Searching;
                                            dock_retries = 0;
                                        } else {
                                            state.set_face(Emotion::Happy, Some("EXPLORED!".to_string()), (0.0, 0.0)).await;
                                            state.set_mode(AutonomyMode::Idle).await;
                                        }
                                        continue;
                                    }
                                }
                            }
                        }

                        if let Some((wx, wy)) = next_wp {
                            let dx = wx - pose.x_mm;
                            let dy = wy - pose.y_mm;
                            let dist = (dx * dx + dy * dy).sqrt();
                            if dist < 110.0 {
                                state.nav_waypoints.write().await.pop_front();
                                if state.nav_waypoints.read().await.is_empty() {
                                    // Reached frontier -> trigger immediate laser fan sweep + VLM observation!
                                    next_sweep_at = now;
                                    if let Some(f) = roam_frontier.take() {
                                        blacklist_frontier(&mut frontier_blacklist, f, now + FRONTIER_VISITED_TTL);
                                    }
                                }
                            } else {
                                let desired_yaw = dy.atan2(dx);
                                let err = normalize_angle(desired_yaw - pose.yaw_rad);
                                if err.abs() > 0.40 {
                                    let s = err.signum();
                                    state.send_body_cmd(BodyCommand::SetMotors {
                                        left: -0.44 * s,
                                        right: 0.44 * s,
                                        lift: 0.0,
                                        head: 0.0,
                                        ttl_ms: 260,
                                    }).await;
                                } else {
                                    let turn = (err * 0.65).clamp(-0.22, 0.22);
                                    state.send_body_cmd(BodyCommand::SetMotors {
                                        left: (0.46 - turn).clamp(-0.65, 0.65),
                                        right: (0.46 + turn).clamp(-0.65, 0.65),
                                        lift: 0.0,
                                        head: 0.0,
                                        ttl_ms: 260,
                                    }).await;
                                }
                            }
                        } else if no_frontier_since.map_or(true, |t| now.duration_since(t) < NO_FRONTIER_CRUISE) {
                            // Short open-floor creep while the initial frontier builds
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: 0.46,
                                right: 0.46,
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 280,
                            }).await;
                        } else {
                            // Still nothing: pivot on the spot so the ToF paints the surroundings
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: -0.34,
                                right: 0.34,
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 240,
                            }).await;
                        }
                    }
                    RoamSubState::CliffProbe => {
                        // Gentle ~10deg probe toward suspect side to confirm real edge vs narrow dark floor stripe
                        let both_front_gray = (telem.cliff_gray_mask & 0b0011) == 0b0011;
                        if cliff_or_stall || both_front_gray {
                            state
                                .map
                                .write()
                                .await
                                .record_hazard("cliff", 65.0, 145.0, now_ms());
                            state
                                .log("safety", "Single-sensor probe confirmed edge -> backing away")
                                .await;
                            roam_sub = RoamSubState::BackAway;
                            roam_state_until = now + Duration::from_millis(600);
                            roam_turn_dir = -cliff_probe_dir;
                            cliff_escape_fwd = false;
                            state.nav_waypoints.write().await.clear();
                        } else if now >= roam_state_until {
                            // Did not confirm as cliff -> dark grain/stripe; resume exploring cleanly!
                            roam_sub = RoamSubState::Explore;
                            state.set_face(Emotion::Neutral, None, (0.0, 0.0)).await;
                        } else {
                            state
                                .send_body_cmd(BodyCommand::SetMotors {
                                    left: -0.22 * cliff_probe_dir,
                                    right: 0.22 * cliff_probe_dir,
                                    lift: 0.0,
                                    head: 0.0,
                                    ttl_ms: 180,
                                })
                                .await;
                        }
                    }
                    RoamSubState::BackAway => {
                        let spd = if cliff_escape_fwd { 0.45 } else { -0.45 };
                        state.send_body_cmd(BodyCommand::SetMotors {
                            left: spd,
                            right: spd,
                            lift: 0.0,
                            head: 0.0,
                            ttl_ms: 250,
                        }).await;
                        if now >= roam_state_until {
                            cliff_escape_fwd = false;
                            roam_sub = RoamSubState::PivotClear;
                            roam_state_until = now + Duration::from_millis(800);
                        }
                    }
                    RoamSubState::PivotClear => {
                        state.send_body_cmd(BodyCommand::SetMotors {
                            left: 0.48 * roam_turn_dir,
                            right: -0.48 * roam_turn_dir,
                            lift: 0.0,
                            head: 0.0,
                            ttl_ms: 250,
                        }).await;
                        if now >= roam_state_until {
                            roam_sub = RoamSubState::Explore;
                            state.set_face(Emotion::Neutral, None, (0.0, 0.0)).await;
                        }
                    }
                    RoamSubState::LaserFanLeft => {
                        let target = normalize_angle(sweep_anchor_yaw + 0.72); // +41° CCW
                        let err = normalize_angle(target - pose.yaw_rad);
                        if err.abs() < 0.14 || now >= roam_state_until {
                            roam_sub = RoamSubState::LaserFanRight;
                            roam_state_until = now + Duration::from_millis(1600);
                            state.set_face(Emotion::Curious, Some("SCANNING".to_string()), (0.5, -0.1)).await;
                        } else {
                            let s = err.signum();
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: -0.34 * s,
                                right: 0.34 * s,
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 220,
                            }).await;
                        }
                    }
                    RoamSubState::LaserFanRight => {
                        let target = normalize_angle(sweep_anchor_yaw - 0.72); // -41° CW
                        let err = normalize_angle(target - pose.yaw_rad);
                        if err.abs() < 0.14 || now >= roam_state_until {
                            roam_sub = RoamSubState::LaserFanCenter;
                            roam_state_until = now + Duration::from_millis(1000);
                            // Run VLM curiosity snapshot to label room & remembered objects
                            if cfg.vlm_curiosity_secs > 0
                                && state.ai.is_vlm_configured()
                                && last_vlm.elapsed() >= Duration::from_secs(cfg.vlm_curiosity_secs)
                            {
                                last_vlm = Instant::now();
                                let st = Arc::clone(&state);
                                tokio::spawn(async move { run_vlm_curiosity(st).await });
                            }
                        } else {
                            let s = err.signum();
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: -0.34 * s,
                                right: 0.34 * s,
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 220,
                            }).await;
                        }
                    }
                    RoamSubState::LaserFanCenter => {
                        let err = normalize_angle(sweep_anchor_yaw - pose.yaw_rad);
                        if err.abs() < 0.16 || now >= roam_state_until {
                            roam_sub = RoamSubState::Explore;
                            next_sweep_at = now + Duration::from_secs(8);
                            state.set_face(Emotion::Neutral, None, (0.0, 0.0)).await;
                        } else {
                            let s = err.signum();
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: -0.34 * s,
                                right: 0.34 * s,
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 220,
                            }).await;
                        }
                    }
                }
            }

            AutonomyMode::Navigating | AutonomyMode::ReturningHome => {
                let returning = mode == AutonomyMode::ReturningHome;
                if returning && telem.on_charger {
                    stop_motors(&state).await;
                    state.set_mode(AutonomyMode::Charging).await;
                    let silent = scheduled_run_deadline.is_some() && scheduled_silent;
                    if !silent {
                        state.play_chirp(ChirpPreset::Happy).await;
                    }
                    state.set_face(Emotion::Charging, Some("DOCKED!".to_string()), (0.0, 0.0)).await;
                    if scheduled_run_deadline.take().is_some() {
                        let mut sched = state.schedule.write().await;
                        sched.completed_runs += 1;
                        sched.consecutive_dock_failures = 0;
                        drop(sched);
                        state.save_schedule().await;
                    }
                    {
                        let mut ds = state.dock_stats.write().await;
                        ds.successes += 1;
                        ds.last_stage = "docked".to_string();
                        ds.last_result = "docked".to_string();
                        ds.active_run_scheduled = false;
                    }
                    state.broadcast_schedule().await;
                    state.save_map().await;
                    dock_active_attempt = false;
                    continue;
                }

                // If close to home and charger is visually locked, transition straight into precision VisualDocking!
                if returning && vision_fresh && state.vision.read().await.charger_detected {
                    let close_enough_to_dock = state.map.read().await.distance_to_charger_mm() < 950.0;
                    if close_enough_to_dock {
                        state.log("dock", "Charger locked visually -> entering precision visual docking").await;
                        state.set_mode(AutonomyMode::VisualDocking).await;
                        dock_stage = DockStage::PrePosture;
                        dock_stage_since = Instant::now();
                        dock_started_at = Instant::now();
                        dock_retries = 0;
                        dock_active_attempt = false;
                        continue;
                    }
                }

                let now = Instant::now();
                let pose = state.map.read().await.pose;

                // (Re)arm the per-trip limits when a trip starts or its goal is replaced
                let cur_goal = state.nav_waypoints.read().await.back().copied();
                let goal_changed = match (cur_goal, nav_goal) {
                    (Some(c), Some(g)) => (c.0 - g.0).hypot(c.1 - g.1) > 60.0,
                    _ => false,
                };
                if nav_active_mode != Some(mode) || goal_changed {
                    nav_active_mode = Some(mode);
                    nav_goal = cur_goal;
                    nav_started_at = now;
                    nav_wp_since = now;
                    nav_blocked_since = None;
                    nav_replans = 0;
                    if cur_goal.is_none() {
                        if returning {
                            // 4-tier rock-solid homing: A* staging -> A* dock -> relaxed A* -> breadcrumbs -> bearing homing!
                            let (path, strategy) = state.map.read().await.plan_home_path_mm();
                            let n = path.len();
                            nav_goal = path.last().copied();
                            *state.nav_waypoints.write().await = path.into();
                            nav_detour_until = None;
                            state
                                .log(
                                    "dock",
                                    format!("Returning home via {} ({} waypoints)", strategy, n),
                                )
                                .await;
                        } else {
                            stop_with_report(
                                &state,
                                "nav",
                                "No route to destination — not moving".to_string(),
                                "NO ROUTE",
                            ).await;
                            continue;
                        }
                    }
                }

                let limit = if returning { RETURN_HOME_TIMEOUT } else { NAV_TIMEOUT };
                if now.duration_since(nav_started_at) > limit {
                    if returning {
                        home_fail_count = home_fail_count.saturating_add(1);
                        home_backoff_until = now + home_backoff(home_fail_count);
                    }
                    stop_with_report(
                        &state,
                        "nav",
                        format!("Navigation timed out after {} s — stopping", limit.as_secs()),
                        "NAV TIMEOUT",
                    ).await;
                    continue;
                }

                // Active reactive obstacle detour during ReturningHome (pivot around unexpected chair leg/wall)
                if let Some(until) = nav_detour_until {
                    if now < until {
                        let rem_ms = until.duration_since(now).as_millis();
                        if rem_ms > 550 {
                            // First 550ms: pivot away from the blocking object
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: 0.42 * nav_detour_dir,
                                right: -0.42 * nav_detour_dir,
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 220,
                            }).await;
                        } else {
                            // Next 550ms: step forward clear of obstacle (unless ToF still sees obstacle)
                            let clear = !(telem.prox.signal_rate_mcps > 1200 && telem.prox.raw_range_mm < 115);
                            if clear {
                                state.send_body_cmd(BodyCommand::SetMotors {
                                    left: 0.40,
                                    right: 0.40,
                                    lift: 0.0,
                                    head: 0.0,
                                    ttl_ms: 220,
                                }).await;
                            } else {
                                state.send_body_cmd(BodyCommand::SetMotors {
                                    left: 0.42 * nav_detour_dir,
                                    right: -0.42 * nav_detour_dir,
                                    lift: 0.0,
                                    head: 0.0,
                                    ttl_ms: 220,
                                }).await;
                            }
                        }
                        continue;
                    } else {
                        nav_detour_until = None;
                        nav_blocked_since = None;
                        nav_wp_since = now;
                    }
                }

                let next_wp = state.nav_waypoints.read().await.front().copied();
                match next_wp {
                    Some((wx, wy)) => {
                        let dx = wx - pose.x_mm;
                        let dy = wy - pose.y_mm;
                        let dist = (dx * dx + dy * dy).sqrt();
                        if dist < 95.0 {
                            state.nav_waypoints.write().await.pop_front();
                            nav_wp_since = now;
                            continue;
                        }
                        let desired_yaw = dy.atan2(dx);
                        let err = normalize_angle(desired_yaw - pose.yaw_rad);
                        let look_x = pose.x_mm + 130.0 * pose.yaw_rad.cos();
                        let look_y = pose.y_mm + 130.0 * pose.yaw_rad.sin();
                        let barrier_ahead = state.map.read().await.is_near_keepout_line(look_x, look_y);
                        let obstacle = barrier_ahead
                            || (telem.prox.signal_rate_mcps > 1200 && telem.prox.raw_range_mm < 115);
                        // Only an obstacle in the direction of travel blocks the route
                        let blocked_now = (obstacle && err.abs() <= 0.35)
                            || matches!(telem.safety_trip, SafetyTrip::Cliff | SafetyTrip::Stall);
                        if blocked_now {
                            if nav_blocked_since.is_none() {
                                nav_blocked_since = Some(now);
                            }
                        } else {
                            nav_blocked_since = None;
                        }
                        let blocked = nav_blocked_since.map_or(false, |t| now.duration_since(t) >= NAV_BLOCKED_REPLAN);
                        let wp_stuck = now.duration_since(nav_wp_since) >= NAV_WAYPOINT_TIMEOUT;
                        if blocked || wp_stuck {
                            let goal = nav_goal.unwrap_or((wx, wy));
                            if blocked && (goal.0 - pose.x_mm).hypot(goal.1 - pose.y_mm) < 250.0 {
                                // The thing in the way is the destination itself (dock, furniture): close enough
                                state.nav_waypoints.write().await.clear();
                                continue;
                            }
                            // Bounded replanning around what the ToF has painted into the map by now
                            if returning && nav_replans < MAX_NAV_REPLANS {
                                let (path, strategy) = state.map.read().await.plan_home_path_mm();
                                nav_replans += 1;
                                nav_wp_since = now;
                                nav_blocked_since = None;
                                nav_goal = path.last().copied();
                                *state.nav_waypoints.write().await = path.into();
                                // Also execute a short local pivot-and-step detour if physically blocked!
                                if blocked {
                                    nav_detour_dir = if nav_replans % 2 == 1 { 1.0 } else { -1.0 };
                                    nav_detour_until = Some(now + Duration::from_millis(1100));
                                }
                                state.log("dock", format!(
                                    "Return route blocked — replanned via {} ({}/{})",
                                    strategy, nav_replans, MAX_NAV_REPLANS
                                )).await;
                                continue;
                            }
                            let plan = if !returning && nav_replans < MAX_NAV_REPLANS {
                                state.map.read().await.try_plan_path_mm(goal.0, goal.1)
                            } else {
                                None
                            };
                            match plan {
                                Some(path) => {
                                    nav_replans += 1;
                                    nav_wp_since = now;
                                    nav_blocked_since = None;
                                    nav_goal = path.last().copied();
                                    *state.nav_waypoints.write().await = path.into();
                                    state.log("nav", format!(
                                        "Route blocked — replanned ({}/{})", nav_replans, MAX_NAV_REPLANS
                                    )).await;
                                }
                                None => {
                                    let msg = if nav_replans >= MAX_NAV_REPLANS {
                                        format!("Still blocked after {} replans — stopping", MAX_NAV_REPLANS)
                                    } else {
                                        "No route around the obstacle — stopping".to_string()
                                    };
                                    if returning {
                                        home_fail_count = home_fail_count.saturating_add(1);
                                        home_backoff_until = now + home_backoff(home_fail_count);
                                    }
                                    stop_with_report(&state, "nav", msg, "NAV BLOCKED").await;
                                }
                            }
                            continue;
                        }
                        if err.abs() > 0.35 {
                            let s = err.signum();
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: -0.42 * s,
                                right: 0.42 * s,
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 250,
                            }).await;
                        } else if obstacle {
                            // Hold still while the ToF confirms the obstacle; the replan above takes over
                            stop_motors(&state).await;
                        } else {
                            let turn = (err * 0.65).clamp(-0.22, 0.22);
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: (0.46 - turn).clamp(-0.65, 0.65),
                                right: (0.46 + turn).clamp(-0.65, 0.65),
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 250,
                            }).await;
                        }
                    }
                    None => {
                        if returning {
                            state.set_mode(AutonomyMode::VisualDocking).await;
                            dock_stage = DockStage::PrePosture;
                            dock_stage_since = Instant::now();
                            dock_started_at = Instant::now();
                            dock_retries = 0;
                            dock_active_attempt = false;
                        } else {
                            state.log("nav", "Arrived at destination").await;
                            state.play_chirp(ChirpPreset::Happy).await;
                            state.set_face(Emotion::Happy, Some("ARRIVED!".to_string()), (0.0, 0.0)).await;
                            state.set_mode(AutonomyMode::Idle).await;
                        }
                    }
                }
            }

            AutonomyMode::VisualDocking => {
                if !dock_active_attempt {
                    dock_active_attempt = true;
                    dock_started_at = Instant::now();
                    dock_stage = DockStage::PrePosture;
                    dock_stage_since = Instant::now();
                    dock_rev_anchor_enc = None;
                    {
                        let mut ds = state.dock_stats.write().await;
                        ds.attempts += 1;
                        ds.last_stage = dock_stage.as_str().to_string();
                        ds.last_result = "in_progress".to_string();
                    }
                    state.broadcast_schedule().await;
                }

                if telem.on_charger {
                    stop_motors(&state).await;
                    state.set_mode(AutonomyMode::Charging).await;
                    let silent = scheduled_run_deadline.is_some() && scheduled_silent;
                    if !silent {
                        state.play_chirp(ChirpPreset::Happy).await;
                    }
                    state.set_face(Emotion::Charging, Some("DOCKED!".to_string()), (0.0, 0.0)).await;
                    state.send_body_cmd(BodyCommand::SetLeds {
                        front: [0, 220, 80],
                        middle: [0, 140, 50],
                        back: [0, 60, 20],
                    }).await;
                    let dur_ms = dock_started_at.elapsed().as_millis() as u64;
                    if scheduled_run_deadline.take().is_some() {
                        let mut sched = state.schedule.write().await;
                        sched.completed_runs += 1;
                        sched.consecutive_dock_failures = 0;
                        drop(sched);
                        state.save_schedule().await;
                    }
                    {
                        let mut ds = state.dock_stats.write().await;
                        ds.successes += 1;
                        ds.last_stage = "docked".to_string();
                        ds.last_result = "docked".to_string();
                        ds.last_duration_ms = dur_ms;
                        ds.active_run_scheduled = false;
                    }
                    state.broadcast_schedule().await;
                    state.save_map().await;
                    state
                        .log(
                            "dock",
                            format!("Successfully docked on charger in {:.1}s!", dur_ms as f32 / 1000.0),
                        )
                        .await;
                    dock_retries = 0;
                    dock_active_attempt = false;
                    continue;
                }

                let vis = state.vision.read().await.clone();
                let (pose, charger_pose) = {
                    let m = state.map.read().await;
                    (m.pose, m.charger_pose)
                };
                // A detection older than ~1 s (no new decoded frame) counts as "not detected"
                let charger_seen = vis.charger_detected && vision_fresh;
                // Gentle closed-loop head pitch controller targeting level (+0.04 rad) so camera sees charger icon!
                let head_err = 0.04 - head_pitch_rad;
                let head_level_cmd = if head_err.abs() > 0.08 {
                    (head_err * 1.4).clamp(-0.35, 0.35)
                } else {
                    0.0
                };

                match dock_stage {
                    DockStage::PrePosture => {
                        state.set_face(Emotion::Docking, Some("LEVELING".to_string()), (0.0, 0.0)).await;
                        state.send_body_cmd(BodyCommand::SetMotors {
                            left: 0.0,
                            right: 0.0,
                            lift: -0.55,
                            head: head_level_cmd,
                            ttl_ms: 250,
                        }).await;
                        if dock_stage_since.elapsed() >= Duration::from_millis(550) {
                            dock_stage = DockStage::Searching;
                            dock_stage_since = Instant::now();
                            state.dock_stats.write().await.last_stage = dock_stage.as_str().to_string();
                        }
                    }
                    DockStage::Searching => {
                        state.set_face(Emotion::Docking, Some("FINDING DOCK".to_string()), (0.0, 0.0)).await;
                        if charger_seen {
                            dock_stage = DockStage::Approaching;
                            dock_stage_since = Instant::now();
                            state.dock_stats.write().await.last_stage = dock_stage.as_str().to_string();
                            state
                                .log(
                                    "dock",
                                    format!(
                                        "Charger locked via {} (cx={:.2}, dist={:.0}mm) -> approaching",
                                        vis.charger_source, vis.charger_cx_norm, vis.charger_dist_mm
                                    ),
                                )
                                .await;
                        } else if dock_stage_since.elapsed() > Duration::from_secs(20) {
                            state.log("dock", "Dock not found in 360 scan; pausing").await;
                            home_fail_count = home_fail_count.saturating_add(1);
                            home_backoff_until = Instant::now() + home_backoff(home_fail_count);
                            if scheduled_run_deadline.take().is_some() {
                                let mut sched = state.schedule.write().await;
                                sched.consecutive_dock_failures = sched.consecutive_dock_failures.saturating_add(1);
                                drop(sched);
                                state.save_schedule().await;
                            }
                            {
                                let mut ds = state.dock_stats.write().await;
                                ds.last_stage = "search_timeout".to_string();
                                ds.last_result = "not_found".to_string();
                                ds.active_run_scheduled = false;
                            }
                            state.broadcast_schedule().await;
                            dock_active_attempt = false;
                            stop_motors(&state).await;
                            state.set_mode(AutonomyMode::Idle).await;
                            state.set_face(Emotion::Curious, Some("NO DOCK SEEN".to_string()), (0.0, 0.0)).await;
                        } else {
                            // First ~2.5s turn toward expected charger bearing from odometry, then steady 360° scan
                            let turn_sign = if dock_stage_since.elapsed() < Duration::from_millis(2500) {
                                let bear = (charger_pose.y_mm - pose.y_mm)
                                    .atan2(charger_pose.x_mm - pose.x_mm);
                                let err = normalize_angle(bear - pose.yaw_rad);
                                if err.abs() > 0.25 { err.signum() } else { 1.0 }
                            } else {
                                1.0
                            };
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: -0.30 * turn_sign,
                                right: 0.30 * turn_sign,
                                lift: 0.0,
                                head: head_level_cmd,
                                ttl_ms: 250,
                            }).await;
                        }
                    }
                    DockStage::Approaching => {
                        if !charger_seen {
                            if dock_stage_since.elapsed() > Duration::from_secs(3) {
                                dock_stage = DockStage::Searching;
                                dock_stage_since = Instant::now();
                                state.dock_stats.write().await.last_stage = dock_stage.as_str().to_string();
                            }
                            continue;
                        }
                        dock_stage_since = Instant::now();
                        let cx = vis.charger_cx_norm;
                        let prox_close = telem.prox.signal_rate_mcps > 1800 && telem.prox.raw_range_mm < 175;
                        let vision_close = vis.charger_size_norm >= 0.22
                            || (vis.charger_dist_mm > 20.0 && vis.charger_dist_mm < 195.0);
                        let close_enough = vision_close || prox_close;

                        if close_enough && cx.abs() < 0.14 {
                            // Opportunistically learn current lighting view (day or flashlight night!) as charger template
                            if let Some(ref fp) = latest_fp {
                                state.map.write().await.save_charger_template(fp.clone());
                            }
                            dock_spin_target_yaw = normalize_angle(pose.yaw_rad + std::f32::consts::PI);
                            dock_stage = DockStage::Spinning180;
                            dock_stage_since = Instant::now();
                            state.dock_stats.write().await.last_stage = dock_stage.as_str().to_string();
                            state.log("dock", "Centered at dock standoff -> turning 180° to reverse in").await;
                            state.set_face(Emotion::Docking, Some("ALIGNING 180".to_string()), (0.0, 0.0)).await;
                        } else {
                            let steer = (cx * 0.42).clamp(-0.28, 0.28);
                            // Taper forward speed as we close in so Vector centers smoothly without overshooting
                            let base_fwd = if cx.abs() > 0.28 {
                                0.08
                            } else if vis.charger_size_norm > 0.15 {
                                0.24
                            } else {
                                0.36
                            };
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: (base_fwd + steer).clamp(-0.52, 0.52),
                                right: (base_fwd - steer).clamp(-0.52, 0.52),
                                lift: 0.0,
                                head: head_level_cmd,
                                ttl_ms: 250,
                            }).await;
                        }
                    }
                    DockStage::Spinning180 => {
                        let err = normalize_angle(dock_spin_target_yaw - pose.yaw_rad);
                        if err.abs() < 0.10 || dock_stage_since.elapsed() > Duration::from_millis(2800) {
                            dock_stage = DockStage::BackingOntoDock;
                            dock_stage_since = Instant::now();
                            dock_rev_anchor_enc = Some([telem.encoders[0].pos, telem.encoders[1].pos]);
                            dock_rev_progress_at = Instant::now();
                            state.dock_stats.write().await.last_stage = dock_stage.as_str().to_string();
                            state.set_face(Emotion::Docking, Some("REVERSING IN".to_string()), (0.0, 0.0)).await;
                        } else {
                            let s = err.signum();
                            let spd = (0.24 + err.abs() * 0.18).clamp(0.24, 0.38);
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: -spd * s,
                                right: spd * s,
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 220,
                            }).await;
                        }
                    }
                    DockStage::BackingOntoDock => {
                        // Track wheel encoder progress to detect side-rail snags immediately (don't grind 4s!)
                        let cur_enc = [telem.encoders[0].pos, telem.encoders[1].pos];
                        if let Some(anchor) = dock_rev_anchor_enc {
                            if (cur_enc[0] - anchor[0]).abs() >= 6 || (cur_enc[1] - anchor[1]).abs() >= 6 {
                                dock_rev_anchor_enc = Some(cur_enc);
                                dock_rev_progress_at = Instant::now();
                            }
                        } else {
                            dock_rev_anchor_enc = Some(cur_enc);
                            dock_rev_progress_at = Instant::now();
                        }

                        // Partial contact (charger_volts > 0.8V): gentle micro-wiggle to seat gold pins!
                        let partial_contact = telem.charger_volts > 0.8 && !telem.on_charger;
                        let rail_snag = !partial_contact
                            && dock_stage_since.elapsed() > Duration::from_millis(650)
                            && (dock_rev_progress_at.elapsed() > Duration::from_millis(900)
                                || telem.safety_trip == SafetyTrip::Stall);
                        let timed_out = dock_stage_since.elapsed() > Duration::from_millis(3800);

                        if rail_snag || timed_out {
                            dock_retries += 1;
                            if dock_retries >= 4 {
                                state.log("dock", "Docking retry limit (4) reached; stopping safely").await;
                                home_fail_count = home_fail_count.saturating_add(1);
                                home_backoff_until = Instant::now() + home_backoff(home_fail_count);
                                if scheduled_run_deadline.take().is_some() {
                                    let mut sched = state.schedule.write().await;
                                    sched.consecutive_dock_failures = sched.consecutive_dock_failures.saturating_add(1);
                                    drop(sched);
                                    state.save_schedule().await;
                                }
                                {
                                    let mut ds = state.dock_stats.write().await;
                                    ds.last_stage = "retry_exhausted".to_string();
                                    ds.last_result = "failed".to_string();
                                    ds.active_run_scheduled = false;
                                }
                                state.broadcast_schedule().await;
                                dock_active_attempt = false;
                                stop_motors(&state).await;
                                state.set_mode(AutonomyMode::Idle).await;
                                state.set_face(Emotion::Alert, Some("DOCK RETRY".to_string()), (0.0, 0.0)).await;
                            } else {
                                state
                                    .log(
                                        "dock",
                                        format!(
                                            "Dock attempt {}/4 {} -> pulling forward to re-align",
                                            dock_retries,
                                            if rail_snag { "snagged rail" } else { "missed contacts" }
                                        ),
                                    )
                                    .await;
                                dock_stage = DockStage::RetryPullout;
                                dock_stage_since = Instant::now();
                                state.dock_stats.write().await.last_stage = dock_stage.as_str().to_string();
                            }
                        } else if partial_contact {
                            // Micro-wiggle alternating treads to seat squarely on the charging contacts
                            let wig = if (now_ms() / 160) % 2 == 0 { 1.0 } else { -1.0 };
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: -0.22 + 0.12 * wig,
                                right: -0.22 - 0.12 * wig,
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 200,
                            }).await;
                        } else {
                            // Closed-loop yaw-locked straight reverse (resists floor grain / carpet pull!)
                            let yaw_err = normalize_angle(dock_spin_target_yaw - pose.yaw_rad);
                            let yaw_corr = (yaw_err * 0.55).clamp(-0.14, 0.14);
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: (-0.38 - yaw_corr).clamp(-0.50, -0.20),
                                right: (-0.38 + yaw_corr).clamp(-0.50, -0.20),
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 240,
                            }).await;
                        }
                    }
                    DockStage::RetryPullout => {
                        // Non-blocking forward pullout with slight alternating bias to clear side rails
                        let bias = if dock_retries % 2 == 1 { 0.08 } else { -0.08 };
                        state.send_body_cmd(BodyCommand::SetMotors {
                            left: 0.42 + bias,
                            right: 0.42 - bias,
                            lift: 0.0,
                            head: head_level_cmd,
                            ttl_ms: 250,
                        }).await;
                        if dock_stage_since.elapsed() >= Duration::from_millis(850) {
                            dock_stage = DockStage::Searching;
                            dock_stage_since = Instant::now();
                            state.dock_stats.write().await.last_stage = dock_stage.as_str().to_string();
                        }
                    }
                }
            }
        }
    }
}

async fn run_vlm_curiosity(state: Arc<BrainState>) {
    // If dim & auto-flashlight allowed, briefly pulse FullWhite floodlight so VLM sees a crisp frame!
    let telem = state.telemetry.read().await.clone();
    let policy = *state.flashlight_policy.read().await;
    let quiet = state.cfg.read().await.is_quiet_hours_now();
    let mut pulsed = false;
    if !quiet && policy == FlashlightPolicy::Auto && telem.cam_luma < 32.0 {
        state
            .send_body_cmd(BodyCommand::SetFlashlight {
                mode: FlashlightMode::FullWhite,
            })
            .await;
        pulsed = true;
        tokio::time::sleep(Duration::from_millis(650)).await;
    }

    let jpeg = state.latest_jpeg.read().await.1.clone();
    if pulsed {
        state
            .send_body_cmd(BodyCommand::SetFlashlight {
                mode: telem.flashlight,
            })
            .await;
    }
    if jpeg.is_empty() {
        return;
    }
    match state.ai.describe_scene(&jpeg).await {
        Ok(obs) => {
            state
                .log(
                    "vlm",
                    format!("Saw: {} (room={:?}, objects={:?})", obs.caption, obs.room, obs.objects),
                )
                .await;
            let ts = now_ms();
            {
                let mut vis = state.vision.write().await;
                vis.last_vlm_caption = Some(obs.caption.clone());
                vis.last_vlm_room = obs.room.clone();
                vis.last_vlm_objects = obs.objects.clone();
            }
            {
                let mut map = state.map.write().await;
                if let Some(ref r) = obs.room {
                    map.add_room_annotation(r.clone(), obs.caption.clone(), ts);
                }
                for obj in &obs.objects {
                    map.record_object(obj.clone(), obs.room.clone(), ts);
                }
            }
            state.save_map().await;
            state
                .set_face(obs.emotion, Some(obs.caption.chars().take(20).collect()), (0.0, -0.1))
                .await;
            state.play_chirp(ChirpPreset::Curious).await;
        }
        Err(e) => {
            tracing::debug!("VLM curiosity skipped: {:#}", e);
        }
    }
}
