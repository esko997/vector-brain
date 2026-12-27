mod departure;
use crate::map::normalize_angle;
use crate::nav_core::{DockingController, HomingController, NavAction};
use crate::state::{now_ms, AutonomyMode, BrainState, FlashlightPolicy};
use crate::vision::{self, VisualFingerprint};
use std::sync::Arc;
use std::time::{Duration, Instant};
use vector_proto::{BodyCommand, ChirpPreset, Emotion, FlashlightMode, SafetyTrip};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RoamSubState {
    /// Clean straight rollout (~450mm along yaw=0) to clear narrow dock alcoves before planning
    DockRollout,
    /// Just rolled off charger & no charger template saved yet: spin 180°, snap charger reference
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
    let mut stable_power = crate::dock_evidence::ContactDwell::default();
    let mut last_dock_fix: Option<Instant> = None;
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
    let mut vision_task: Option<(tokio::task::JoinHandle<Option<vision::VisionResult>>, Instant, f32)> = None;
    let mut vision_frame_at = Instant::now() - Duration::from_secs(60);
    let mut vision_stale_marked = true;
    // Stationary multi-frame burst stacker ("Night Sight") for dark-room SNR boost
    let frame_stacker = Arc::new(std::sync::Mutex::new(vision::FrameStacker::default()));
    let mut last_stack_enc: Option<[i32; 4]> = None;
    let mut last_stack_light = None;
    // Multi-signal optical-flow wheel-slip detector (catches table-leg/rug snags in < 1s!)
    let mut slip_detector = vision::VisualSlipDetector::default();
    // 2-frame temporal confirmation for native_chevron to kill 1-frame flicker false positives
    let mut charger_confirm: Option<(f32, u8)> = None;

    // Frontier bookkeeping
    let mut frontier_blacklist: Vec<(f32, f32, Instant)> = Vec::new();
    let mut roam_frontier: Option<(f32, f32)> = None;
    let mut roam_phase = crate::map::ExplorePhase::Macro;
    let mut roam_frontier_aborts = 0u8;
    let mut no_frontier_since: Option<Instant> = None;

    // Shared deterministic homing & docking controllers (also exercised directly by `vector-sim`)
    let mut homing = HomingController::default();
    let mut docking = DockingController::default();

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
    let mut corridor_yaw: Option<f32> = None;
    let mut next_sweep_at = Instant::now() + Duration::from_secs(14);
    let mut last_hazard_trip_at = Instant::now() - Duration::from_secs(10);
    let mut departure: Option<(Instant, departure::Departure)> = None;
    let mut exploring = false;
    let mut active_flashlight = FlashlightMode::Off;
    let mut cliff_escape_fwd = false;
    let mut cliff_probe_dir = 1.0f32;
    let mut last_probe_at = Instant::now() - Duration::from_secs(10);
    let mut last_keepout_log_at = Instant::now() - Duration::from_secs(10);

    // Full 360° scan state
    let mut scan360_accum_rad = 0.0f32;
    let mut scan360_last_yaw: Option<f32> = None;
    let mut scan360_started_at = Instant::now();

    // Scheduled patrol state
    let mut scheduled_run_deadline: Option<Instant> = None;
    let mut scheduled_silent = false;
    let mut short_revision = None;
    let mut recharge = None;

    let mut tick = tokio::time::interval(Duration::from_millis(100));

    loop {
        tick.tick().await;

        let connected = state.robot.read().await.connected;
        if !connected {
            recharge = None;
            last_dock_fix = None;
            last_stack_enc = None;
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
            recharge = None;
            last_dock_fix = None;
            last_stack_enc = None;
            state.stop_active_route("Stale telemetry").await;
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
        if vision_task.as_ref().map_or(false, |(h, _, _)| h.is_finished()) {
            if let Some((handle, frame_at, image_pitch)) = vision_task.take() {
                if let Ok(Some(vres)) = handle.await {
                    let ts = now_ms();
                    let mut reloc_kf = None;
                    let mut reloc_score = 0.0f32;
                    let picked_up = telem.safety_trip == SafetyTrip::PickedUp;
                    let trusted = state.journal.survey_epoch(&telem).await;
                    let points_away;
                    {
                        let mut map = state.map.write().await;
                        let survey = trusted == Some(map.epoch) && !map.on_dock_slope(&telem);
                        // Only veto a gross direction contradiction just after
                        // verified departure. Never authorize a turn from odometry.
                        points_away = survey && vres.charger_detected
                            && vres.charger_source != "apriltag"
                            && last_dock_fix.is_some_and(|t| t.elapsed() <= Duration::from_secs(30))
                            && crate::dock_evidence::faces_away(
                                map.pose, map.charger_pose, vres.charger_cx_norm,
                            );
                        // Optional AprilTag relocalization if any tags happen to be visible
                        if !picked_up {
                            for t in &vres.tags {
                                // ID 0 is attached to the charger. Correcting
                                // the pose from its own previous estimate would
                                // move the pivot while the wheels are stopped.
                                if t.id != 0 && survey {
                                    map.observe_apriltag(t.id, t.dist_mm, t.bearing_rad, ts);
                                }
                            }
                        }
                        // Dark-room vision guard: below cam_luma < 14 (pitch dark without flashlight),
                        // skip noisy monocular floor projection & visual keyframes and trust active IR ToF + IMU!
                        let vision_usable = telem.cam_luma >= 14.0 || telem.flashlight != FlashlightMode::Off;
                        if survey && vision_usable && !telem.on_charger && !picked_up {
                            map.project_vision_obstacles(&vres.obstacle_rays_mm);
                        }
                        // Tag-free visual keyframe place recognition & memory recording.
                        // NEVER run coarse keyframe relocalization during `VisualDocking`: stale
                        // alcove keyframes can teleport `map.pose` & yank `yaw_rad` mid-180° spin
                        // or mid-reverse! During docking, pure BMI160 gyro + 3D charger PnP wins.
                        let in_visual_docking = matches!(*state.mode.read().await,
                            AutonomyMode::VisualDocking | AutonomyMode::FollowingRoute);
                        let allow_record = survey && vision_usable
                            && !in_visual_docking
                            && !telem.on_charger
                            && telem.safety_trip == SafetyTrip::None;
                        if survey && vision_usable && !picked_up && !in_visual_docking {
                            if let Some((kf_id, score)) = map.process_visual_keyframe(
                                &vres.fingerprint,
                                telem.prox.filtered_range_mm().unwrap_or(0),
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

                    // Gate charger detections by actual camera brightness:
                    // - `visual_memory` requires real room illumination (`cam_luma >= 12.0`) so pitch-black
                    //   frames with `Visor` on can NEVER false-match a dark charger template!
                    // - `native_chevron` works down to `cam_luma >= 1.5` when `FullWhite` headlamp +
                    //   10-bit shadow boost illuminates the charger icon in dim corners, or `>= 8.0` passively.
                    let dark_noisy = if vres.charger_source == "visual_memory" {
                        telem.cam_luma < 12.0
                    } else if vres.charger_source == "apriltag" {
                        false
                    } else {
                        telem.cam_luma < 8.0
                            && !(telem.flashlight == FlashlightMode::FullWhite && telem.cam_luma >= 1.5)
                    };
                    let eligible = vres.charger_detected && !dark_noisy && !points_away
                        && (!docking.requires_tag() || vres.charger_source == "apriltag");
                    let confirmed_charger = if !eligible {
                        charger_confirm = None;
                        false
                    } else if vres.charger_source == "apriltag" {
                        charger_confirm = None;
                        true
                    } else {
                        let streak = match charger_confirm {
                            // Allow up to 0.40 cx shift between 5 FPS frames while spinning slowly during Searching
                            Some((prev_cx, n)) if (prev_cx - vres.charger_cx_norm).abs() < 0.40 => {
                                n.saturating_add(1)
                            }
                            _ => 1,
                        };
                        charger_confirm = Some((vres.charger_cx_norm, streak));
                        streak >= 2
                    };

                    let active_drive_mode = matches!(
                        *state.mode.read().await,
                        AutonomyMode::CuriousRoam
                            | AutonomyMode::ReturningHome
                            | AutonomyMode::VisualDocking
                            | AutonomyMode::FollowingRoute
                            | AutonomyMode::Navigating
                    );
                    let visual_slip = slip_detector.update(
                        ts,
                        &vres.flow_thumb,
                        telem.cam_luma,
                        [telem.encoders[0].pos, telem.encoders[1].pos],
                        active_drive_mode && !telem.on_charger,
                    );
                    let center_floor_mm = if telem.cam_luma >= 20.0 {
                        vision::center_floor_blocked_mm(&vres.obstacle_rays_mm, 240.0)
                    } else {
                        None
                    };

                    let mut vis = state.vision.write().await;
                    vis.frame_seq = last_jpeg_seq;
                    vis.frame_pitch_rad = Some(image_pitch);
                    vis.frame_ms = ts.saturating_sub(frame_at.elapsed().as_millis() as u64);
                    vis.charger_detected = confirmed_charger;
                    vis.charger_glimpse = eligible;
                    vis.charger_cx_norm = if confirmed_charger { vres.charger_cx_norm } else { 0.0 };
                    vis.charger_size_norm = if confirmed_charger { vres.charger_size_norm } else { 0.0 };
                    vis.charger_dist_mm = if confirmed_charger { vres.charger_dist_mm } else { 0.0 };
                    vis.charger_pose_3d = if confirmed_charger { vres.charger_pose_3d } else { None };
                    vis.tray = if confirmed_charger { vres.tray } else { None };
                    vis.visual_slip = visual_slip;
                    vis.center_floor_blocked_mm = center_floor_mm;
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
            let (jpg_seq, jpg_bytes, received_at) = {
                let g = state.latest_jpeg.read().await;
                (g.0, if g.0 > last_jpeg_seq { g.1.clone() } else { Vec::new() }, g.2)
            };
            if jpg_seq > last_jpeg_seq && !jpg_bytes.is_empty() {
                last_jpeg_seq = jpg_seq;
                // Compare timestamps only within one clock domain. Legacy bodies
                // have no APP15 segment, so receive time is the best lower bound.
                let age = vector_proto::camera_stamp::CameraStamp::from_jpeg(&jpg_bytes)
                    .map(|s| Duration::from_millis(telem.timestamp_ms.saturating_sub(s.acquired_ms)))
                    .unwrap_or_default().max(received_at.elapsed());
                let captured = Instant::now() - age.min(Duration::from_secs(60));
                let cur_enc = [
                    telem.encoders[0].pos,
                    telem.encoders[1].pos,
                    telem.encoders[2].pos,
                    telem.encoders[3].pos,
                ];
                let enc_still = last_stack_enc.map_or(false, |prev| {
                    (0..4).all(|i| cur_enc[i].abs_diff(prev[i]) <= 2)
                });
                last_stack_enc = Some(cur_enc);
                let gyro_mag = (telem.imu.gyro_dps[0].powi(2)
                    + telem.imu.gyro_dps[1].powi(2)
                    + telem.imu.gyro_dps[2].powi(2))
                .sqrt();
                // Break the burst when the visor changes, even if the
                // wheels do not. Reject motion and delayed pre-turn images.
                let same_light = last_stack_light.replace(telem.flashlight) == Some(telem.flashlight);
                let stationary = enc_still && gyro_mag < 4.5 && same_light
                    && age < Duration::from_millis(350)
                    && telem.safety_trip == SafetyTrip::None
                    && telem.encoders.iter().all(|e| e.delta == 0);
                let charger_tpls = state.map.read().await.charger_keyframes.clone();
                let stacker = Arc::clone(&frame_stacker);
                let handle = tokio::task::spawn_blocking(move || {
                    let mut guard = stacker.lock().unwrap_or_else(|e| e.into_inner());
                    vision::analyze_jpeg_stacked(
                        &jpg_bytes,
                        head_pitch_rad,
                        &charger_tpls,
                        Some(&mut *guard),
                        stationary,
                    )
                });
                vision_task = Some((handle, captured, head_pitch_rad));
            }
        }
        // A charger detection is only as fresh as the frame it came from
        let vision_fresh = vision_frame_at.elapsed() < VISION_STALE;
        if !vision_fresh && !vision_stale_marked {
            vision_stale_marked = true;
            let mut vis = state.vision.write().await;
            charger_confirm = None;
            vis.charger_detected = false;
            vis.charger_glimpse = false;
            vis.tray = None;
            vis.detected_tags.clear();
            vis.charger_pose_3d = None;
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
        let mission_ticket = state.journal.stop_count.load(std::sync::atomic::Ordering::SeqCst);
        let mode = *state.mode.read().await;
        // Even the early exits below (quiet hours, faults and new launches)
        // must discard an interrupted departure and its schedule exemption.
        if mode != AutonomyMode::CuriousRoam {
            no_frontier_since = None;
            exploring = false;
            departure = None;
        }
        if scheduled_run_deadline.is_some() && !state.dock_stats.read().await.active_run_scheduled {
            scheduled_run_deadline = None;
            scheduled_silent = false;
            short_revision = None;
        }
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
                            | AutonomyMode::FollowingRoute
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

        if mode == AutonomyMode::VisualDocking && !state.check_route_docking().await {
            continue;
        }
        // A low battery warning can still allow a controlled return. A
        // shutdown or thermal fault must interrupt any autonomous drive.
        if mode != AutonomyMode::Charging || telem.safety_trip != SafetyTrip::None {
            recharge = None;
        }
        if crate::power::motion_inhibited(&telem) {
            if matches!(mode, AutonomyMode::CuriousRoam | AutonomyMode::Scan360
                | AutonomyMode::FollowingRoute | AutonomyMode::Navigating | AutonomyMode::ReturningHome | AutonomyMode::VisualDocking) {
                state.nav_waypoints.write().await.clear();
                homing.reset();
                docking.reset();
                quiet_return_pending = false;
                let home = matches!(mode, AutonomyMode::ReturningHome | AutonomyMode::VisualDocking);
                apply_nav_action(
                    &state, mode,
                    NavAction {
                        stop_motors: true,
                        next_mode: Some(AutonomyMode::Idle),
                        dock_failed_reason: (home || scheduled_run_deadline.is_some()).then_some("power_fault"),
                        log: Some(("battery", format!("Autonomy stopped, syscon flags {:#06x}", telem.battery_flags))),
                        ..Default::default()
                    },
                    &mut home_fail_count, &mut home_backoff_until, &mut scheduled_run_deadline,
                    scheduled_silent,
                ).await;
            }
            recharge = None;
            stable_power = crate::dock_evidence::ContactDwell::default();
            continue;
        }

        // Automatic return-home & distance-aware battery bookkeeping
        let picked_up = telem.safety_trip == SafetyTrip::PickedUp;
        let dist_home_m = state.map.read().await.distance_to_charger_mm() / 1000.0;
        let effective_low_batt_v =
            (cfg.low_battery_volts + (dist_home_m * 0.04).min(0.14)).clamp(3.65, 3.82);
        let syscon_low = crate::power::low_warning(&telem);
        let low_batt = !telem.on_charger && (syscon_low
            || (telem.battery_volts > 2.5 && telem.battery_volts <= effective_low_batt_v));
        let power_verified = stable_power.update(now_ms(), &telem);
        if power_verified {
            last_dock_fix = Some(Instant::now());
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
        } else if !telem.on_charger && !low_batt && !quiet {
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
                // Serialize the decision and mode transition with manual stop.
                // A completed schedule write must never restart a canceled exit.
                let guard = state.journal.mission.lock().await;
                let mut sched = state.schedule.write().await;
                let measured = crate::power::recharge::Recharge::measured(
                    &mut recharge, &sched, mission_ticket, now_epoch, &telem,
                );
                sched.last_charge = recharge.as_ref().and_then(|watch| watch.progress(&sched));
                let voltage = crate::power::schedule_voltage(&telem).or(measured);
                if guard.is_none()
                    && *state.mode.read().await == mode
                    && state.journal.stop_count.load(std::sync::atomic::Ordering::SeqCst) == mission_ticket
                    && voltage.is_some_and(|v| {
                        sched.due_to_launch(now_epoch, local_hour, power_verified, v)
                    }) {
                    sched.last_run_ms = now_epoch;
                    sched.last_charge = None;
                    let timing = (sched.max_run_mins, sched.silent_night_mode,
                        sched.short_survey.then_some(sched.revision));
                    drop(sched);
                    state.journal.stop_count.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                    state.dock_stats.write().await.active_run_scheduled = true;
                    state.set_mode_locked(AutonomyMode::CuriousRoam).await;
                    Some(timing)
                } else {
                    None
                }
            };
            if let Some((max_mins, silent, revision)) = launch {
                let short = revision.is_some();
                let recharged = crate::power::schedule_voltage(&telem).is_none();
                recharge = None;
                // Capture the starting packet here. A contact dropout between
                // selecting the run and the next tick must never skip rollout.
                exploring = true;
                departure = Some((Instant::now(), departure::Departure::new(&telem)));
                roam_sub = RoamSubState::DockRollout;
                short_revision = revision;
                scheduled_run_deadline = Some(Instant::now() + Duration::from_secs(max_mins as u64 * 60));
                scheduled_silent = silent;
                state.save_schedule().await;
                state.broadcast_schedule().await;
                state
                    .log(
                        "schedule",
                        format!(
                            "Launching scheduled mapping patrol (max {}m, silent={}, short={}, verified recharge={})",
                            max_mins, silent, short, recharged
                        ),
                    )
                    .await;
                state
                    .set_face(Emotion::Curious, Some("NIGHT MAP".to_string()), (0.0, 0.0))
                    .await;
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
                docking.reset();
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
                docking.reset();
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
            // Do not start a stationary robot on a syscon warning. Allow
            // an active mission to return, with the usual retry bounds.
            if home_attempt_allowed && (driving || !syscon_low) {
                state.log("battery", format!(
                    "Low battery (flags {:#06x}, reported {:.2}V, return {:.2}V @ {:.1}m home) returning to charger (attempt {}/{})",
                    telem.battery_flags, telem.battery_volts, effective_low_batt_v, dist_home_m, home_fail_count + 1, MAX_HOME_ATTEMPTS
                )).await;
                if !(scheduled_run_deadline.is_some() && scheduled_silent) {
                    state.play_chirp(ChirpPreset::Dock).await;
                }
                state.set_face(Emotion::Docking, Some("LOW BATT -> DOCK".to_string()), (0.0, 0.0)).await;
                state.nav_waypoints.write().await.clear();
                state.set_mode(AutonomyMode::ReturningHome).await;
                docking.reset();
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
            homing.reset();
        }
        if mode != AutonomyMode::VisualDocking {
            docking.reset();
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
            }

            AutonomyMode::FollowingRoute => state.tick_route().await,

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
                if !exploring {
                    exploring = true;
                    roam_sub = RoamSubState::Explore;
                    if telem.on_charger {
                        roam_sub = RoamSubState::DockRollout;
                        departure = Some((Instant::now(), departure::Departure::new(&telem)));
                        state.set_face(Emotion::Happy, Some("ROLLING OUT!".to_string()), (0.0, 0.0)).await;
                    }
                }
                let filtered_prox = telem.prox.filtered_range_mm();
                let (visual_slip_now, center_floor_blocked) = {
                    let v = state.vision.read().await;
                    (v.visual_slip && vision_fresh, v.center_floor_blocked_mm.is_some() && vision_fresh)
                };
                let too_close = filtered_prox.map_or(false, |d| d < 155) || center_floor_blocked;
                let cliff_or_stall = matches!(telem.safety_trip, SafetyTrip::Cliff | SafetyTrip::Stall)
                    || visual_slip_now;

                let now = Instant::now();
                let pose = state.map.read().await.pose;
                // 130mm look-ahead geofence check against permanent virtual cliff/stair barriers
                let look_x = pose.x_mm + 130.0 * pose.yaw_rad.cos();
                let look_y = pose.y_mm + 130.0 * pose.yaw_rad.sin();
                let near_keepout = state.map.read().await.is_near_keepout_line(look_x, look_y);

                // An unexpected contact during exploration is a stop, not
                // an invitation to drive off the dock a second time.
                if departure.is_some() || telem.on_charger {
                    use departure::Decision;
                    let base = state.map.read().await.charger_pose;
                    let decision = match &mut departure {
                        Some((start, control)) => {
                            let age = start.elapsed().as_millis() as u64;
                            let blocked = near_keepout || (age >= 1200 && center_floor_blocked);
                            control.step(age, &telem, pose, base, visual_slip_now, blocked)
                        }
                        None => Decision::Stop("unexpected_power"),
                    };
                    let mut action = NavAction::default();
                    match decision {
                        Decision::Drive(left, right) => {
                            // Keep lift and head unpowered through the initial
                            // current spike. Never renew past a stale packet.
                            action.motors = Some((left, right, 0., 0., 220));
                        }
                        Decision::Brake => action.stop_motors = true,
                        Decision::Stop(reason) => {
                            departure = None;
                            action.stop_motors = true;
                            action.dock_failed_reason = Some(reason);
                            action.next_mode = Some(AutonomyMode::Idle);
                            action.log = Some(("dock", format!("Departure stopped ({reason})")));
                        }
                        Decision::Clear(dist) => {
                            departure = None;
                            action.stop_motors = true;
                            action.log = Some(("map", format!("Cleared charger after {dist:.0}mm")));
                            if short_revision.is_some() && scheduled_run_deadline.is_some() {
                                action.log = Some(("schedule", format!(
                                    "Short survey cleared the dock after {dist:.0}mm, returning home"
                                )));
                                action.next_mode = Some(AutonomyMode::ReturningHome);
                            } else if state.map.read().await.charger_keyframes.is_empty() {
                                sweep_anchor_yaw = normalize_angle(pose.yaw_rad + std::f32::consts::PI);
                                roam_sub = RoamSubState::CaptureChargerTurn;
                                roam_state_until = Instant::now() + Duration::from_millis(2600);
                            } else {
                                roam_sub = RoamSubState::Explore;
                                corridor_yaw = Some(base.yaw_rad);
                                next_sweep_at = now + Duration::from_secs(18);
                            }
                        }
                    }
                    apply_nav_action(&state, mode, action, &mut home_fail_count,
                        &mut home_backoff_until, &mut scheduled_run_deadline, scheduled_silent).await;
                    continue;
                }

                if (too_close || cliff_or_stall || near_keepout) && roam_sub == RoamSubState::Explore {
                    // Explicit 0,0 stop pulse unlatches any wheel-stall timer before reversing/pivoting
                    if telem.safety_trip == SafetyTrip::Stall || visual_slip_now {
                        stop_motors(&state).await;
                    }
                    if visual_slip_now {
                        slip_detector.reset();
                        state.map.write().await.record_hazard("snag", 60.0, 145.0, now_ms());
                        state.log("safety", "Optical-flow wheel slip detected (leg/rug snag) -> backing clear").await;
                    }
                    corridor_yaw = None;
                    roam_sub = RoamSubState::BackAway;
                    roam_state_until = now + Duration::from_millis(550);
                    // Prefer turning away from the charger/origin (or rightward off a left-side rug)
                    // rather than reversing straight back into the dock alcove!
                    let to_dock = {
                        let cp = state.map.read().await.charger_pose;
                        (cp.y_mm - pose.y_mm).atan2(cp.x_mm - pose.x_mm)
                    };
                    let dock_rel = normalize_angle(to_dock - pose.yaw_rad);
                    roam_turn_dir = if dock_rel.abs() > 0.25 {
                        // Turn away from the dock bearing (positive roam_turn_dir turns right/CW)
                        if dock_rel > 0.0 { 1.0 } else { -1.0 }
                    } else if (now_ms() / 1000) % 2 == 0 {
                        1.0
                    } else {
                        -1.0
                    };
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
                    RoamSubState::DockRollout => {}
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
                        // Direct-path forward momentum: if the path straight ahead is physically
                        // clear on live ToF (> 340mm or open space) and leads into unexplored floor
                        // (no hard wall or virtual cliff barrier), just keep going straight!
                        let live_clear_ahead = !too_close
                            && !cliff_or_stall
                            && !near_keepout
                            && filtered_prox.map_or(true, |d| d > 340);
                        let open_unexplored_ahead = live_clear_ahead
                            && state.map.read().await.is_open_corridor_ahead(600.0);

                        // Periodic ±42° active laser fan sweep to paint sharp walls & doorways
                        if now >= next_sweep_at {
                            corridor_yaw = None;
                            sweep_anchor_yaw = pose.yaw_rad;
                            roam_sub = RoamSubState::LaserFanLeft;
                            roam_state_until = now + Duration::from_millis(1100);
                            state.set_face(Emotion::Curious, Some("SCANNING".to_string()), (-0.5, -0.1)).await;
                            continue;
                        }

                        if open_unexplored_ahead && roam_phase == crate::map::ExplorePhase::Macro {
                            no_frontier_since = None;
                            // Closed-loop IMU yaw-hold keeps Vector driving dead-straight down
                            // open hallways instead of curving into rugs/furniture from tread asymmetry!
                            let anchor = *corridor_yaw.get_or_insert(pose.yaw_rad);
                            let yaw_err = normalize_angle(anchor - pose.yaw_rad);
                            let corr = (yaw_err * 0.55).clamp(-0.14, 0.14);
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: (0.50 - corr).clamp(0.34, 0.64),
                                right: (0.50 + corr).clamp(0.34, 0.64),
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 280,
                            }).await;
                            continue;
                        }
                        corridor_yaw = None;

                        // Frontier-driven A* planning: two-phase Breadth-First Macro -> Fill-In!
                        let mut next_wp = state.nav_waypoints.read().await.front().copied();
                        if next_wp.is_none() {
                            frontier_blacklist.retain(|b| b.2 > now);
                            let avoid: Vec<(f32, f32)> = frontier_blacklist.iter().map(|b| (b.0, b.1)).collect();
                            // Plan under a map read lock only, then store the result: never hold
                            // nav_waypoints across map locking + A*
                            let (pick, plan) = {
                                let map = state.map.read().await;
                                match map.find_best_frontier_detailed(&avoid) {
                                    Some(p) => (Some(p), map.try_plan_path_mm(p.x_mm, p.y_mm)),
                                    None => (None, None),
                                }
                            };
                            match (pick, plan) {
                                (Some(p), Some(path)) => {
                                    let f = (p.x_mm, p.y_mm);
                                    state.map.write().await.active_frontier = Some(f);
                                    let same = roam_frontier.map_or(false, |prev| (prev.0 - f.0).hypot(prev.1 - f.1) < 250.0);
                                    if !same {
                                        roam_frontier_aborts = 0;
                                        let dist_m = (f.0 - pose.x_mm).hypot(f.1 - pose.y_mm) / 1000.0;
                                        let tag = match p.phase {
                                            crate::map::ExplorePhase::Macro => "Macro explore",
                                            crate::map::ExplorePhase::FillIn => "Fill-in explore",
                                        };
                                        state.log("map", format!(
                                            "{} -> ({:.0}, {:.0}) mm ({:.1}m away, {}-cell opening)",
                                            tag, f.0, f.1, dist_m, p.cells
                                        )).await;
                                    }
                                    roam_phase = p.phase;
                                    roam_frontier = Some(f);
                                    no_frontier_since = None;
                                    next_wp = path.first().copied();
                                    *state.nav_waypoints.write().await = path.into();
                                }
                                (Some(p), None) => {
                                    // No route: skip this frontier for a while and pick another next tick
                                    let f = (p.x_mm, p.y_mm);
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
                                            docking.reset();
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
                                if err.abs() > 0.44 {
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
                                        left: (0.48 - turn).clamp(-0.65, 0.65),
                                        right: (0.48 + turn).clamp(-0.65, 0.65),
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
                            // Longer straight corridor legs in Macro phase; tighter sweeps during Fill-In
                            let sweep_secs = match roam_phase {
                                crate::map::ExplorePhase::Macro => 16,
                                crate::map::ExplorePhase::FillIn => 10,
                            };
                            next_sweep_at = now + Duration::from_secs(sweep_secs);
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
                let vis = state.vision.read().await.clone();
                let act = {
                    let mut map = state.map.write().await;
                    let mut wps = state.nav_waypoints.write().await;
                    homing.step(now_ms(), mode, &telem, &vis, vision_fresh, &mut map, &mut wps)
                };
                apply_nav_action(
                    &state,
                    mode,
                    act,
                    &mut home_fail_count,
                    &mut home_backoff_until,
                    &mut scheduled_run_deadline,
                    scheduled_silent,
                )
                .await;
            }

            AutonomyMode::VisualDocking => {
                let vis = state.vision.read().await.clone();
                let act = {
                    let mut map = state.map.write().await;
                    let before = docking.stage;
                    let now = now_ms();
                    let action = docking.step(
                        now,
                        &telem,
                        &vis,
                        vision_fresh,
                        head_pitch_rad,
                        latest_fp.as_ref(),
                        &mut map,
                    );
                    // Opt-in at 10 Hz. Retain sensor provenance and the exact
                    // decision inputs without recording camera or microphone data.
                    tracing::debug!(
                        target: "vector_brain::dock_trace",
                        now, packet = telem.seq, body_ms = telem.timestamp_ms,
                        frame = vis.frame_seq, age_ms = now.saturating_sub(vis.frame_ms),
                        stage = before.as_str(), next = action.dock_stage.unwrap_or(before.as_str()),
                        detected = vis.charger_detected, source = %vis.charger_source,
                        cx = vis.charger_cx_norm, pose = ?vis.charger_pose_3d,
                        yaw = map.pose.yaw_rad, luma = telem.cam_luma,
                        enc_l = telem.encoders[0].pos, enc_r = telem.encoders[1].pos,
                        gyro = ?telem.imu.gyro_dps, roll_g = telem.imu.accel_g[1],
                        charger_v = telem.charger_volts, trip = ?telem.safety_trip,
                        requested = ?action.motors, stop = action.stop_motors,
                        "dock decision"
                    );
                    action
                };
                let short_return = short_revision.filter(|_| act.docked_success_ms.is_some()
                    && scheduled_run_deadline.is_some());
                apply_nav_action(
                    &state,
                    mode,
                    act,
                    &mut home_fail_count,
                    &mut home_backoff_until,
                    &mut scheduled_run_deadline,
                    scheduled_silent,
                )
                .await;
                if let Some(revision) = short_return {
                    if *state.mode.read().await == AutonomyMode::Charging {
                        // The dock transition takes one ticket. Any extra mode
                        // change, even a rapid stop and restore, voids the watch.
                        recharge = Some(crate::power::recharge::Recharge::arm(
                            revision, mission_ticket.wrapping_add(1),
                        ));
                    }
                }
            }
        }
    }
}

async fn apply_nav_action(
    state: &Arc<BrainState>,
    source: AutonomyMode,
    act: NavAction,
    home_fail_count: &mut u8,
    home_backoff_until: &mut Instant,
    scheduled_run_deadline: &mut Option<Instant>,
    scheduled_silent: bool,
) {
    let is_home_flow = matches!(source, AutonomyMode::ReturningHome | AutonomyMode::VisualDocking);
    // Publish each result before any await on speech, storage or a change of
    // control. A stop racing this frame can close the attempt only once.
    {
        let _guard = state.journal.mission.lock().await;
        if *state.mode.read().await != source {
            return;
        }
        if act.dock_snag {
            state.journal.event("rail_contact", "Reverse interrupted by a possible ramp snag").await;
        }
        if act.dock_started {
            state.journal.event("dock_attempt", "Docking started off power").await;
            let mut ds = state.dock_stats.write().await;
            ds.attempts += 1;
            ds.last_result = "in_progress".to_string();
        }
        if let Some(st) = act.dock_stage {
            state.dock_stats.write().await.last_stage = st.to_string();
        }
        if let Some(dur_ms) = act.docked_success_ms {
            let mut ds = state.dock_stats.write().await;
            if ds.last_result == "in_progress" {
                ds.successes += 1;
                ds.last_result = "docked".into();
                ds.last_duration_ms = dur_ms;
                ds.active_run_scheduled = false;
                drop(ds);
                state.journal.event("dock_success", &format!("Powered after {dur_ms} ms")).await;
            }
        } else if let Some(reason) = act.dock_failed_reason {
            let mut ds = state.dock_stats.write().await;
            let kind = if source == AutonomyMode::CuriousRoam {
                // A blocked launch is not a failed return. Preserve the most
                // recent real docking result and attempt count.
                "departure_failed"
            } else {
                let started = ds.last_result == "in_progress";
                ds.last_result = reason.into();
                if started { "dock_failed" } else { "navigation_failed" }
            };
            ds.active_run_scheduled = false;
            drop(ds);
            state.journal.event(kind, reason).await;
        }
    }
    if act.dock_started {
        state.broadcast_schedule().await;
    }

    if let Some((kind, msg)) = act.log {
        state.log(kind, msg).await;
    }

    if let Some((left, right, lift, head, ttl_ms)) = act.motors {
        // Do not re-arm a route that was stopped while the dock step ran.
        let _guard=state.journal.mission.lock().await;
        if *state.mode.read().await != source {
            return;
        }
        state
            .send_body_cmd(BodyCommand::SetMotors {
                left,
                right,
                lift,
                head,
                ttl_ms,
            })
            .await;
    } else if act.stop_motors {
        stop_motors(state).await;
    }

    if let Some((em, cap, gaze)) = act.face {
        state.set_face(em, cap, gaze).await;
    }

    if act.docked_success_ms.is_some() {
        let silent = scheduled_run_deadline.is_some() && scheduled_silent;
        if !silent {
            state.play_chirp(ChirpPreset::Happy).await;
        }
        state
            .set_face(Emotion::Charging, Some("DOCKED!".to_string()), (0.0, 0.0))
            .await;
        state
            .send_body_cmd(BodyCommand::SetLeds {
                front: [0, 220, 80],
                middle: [0, 140, 50],
                back: [0, 60, 20],
            })
            .await;
        if scheduled_run_deadline.take().is_some() {
            let mut sched = state.schedule.write().await;
            sched.completed_runs += 1;
            sched.consecutive_dock_failures = 0;
            drop(sched);
            state.save_schedule().await;
        }
        state.broadcast_schedule().await;
        state.save_map().await;
    } else if let Some(reason) = act.dock_failed_reason {
        if reason == "pullout_blocked" {
            state.journal.event("blocked", "Proximity stopped the forward pullout").await;
        }
        if is_home_flow {
            *home_fail_count = home_fail_count.saturating_add(1);
            *home_backoff_until = Instant::now() + home_backoff(*home_fail_count);
        }
        if scheduled_run_deadline.take().is_some() {
            let mut sched = state.schedule.write().await;
            sched.consecutive_dock_failures = sched.consecutive_dock_failures.saturating_add(1);
            drop(sched);
            state.save_schedule().await;
        }
        state.broadcast_schedule().await;
    } else if let Some((kind, msg, cap)) = act.nav_failed_reason {
        state.journal.event("navigation_failed", &msg).await;
        if is_home_flow {
            *home_fail_count = home_fail_count.saturating_add(1);
            *home_backoff_until = Instant::now() + home_backoff(*home_fail_count);
            if scheduled_run_deadline.take().is_some() {
                let mut sched = state.schedule.write().await;
                sched.consecutive_dock_failures = sched.consecutive_dock_failures.saturating_add(1);
                drop(sched);
                state.save_schedule().await;
            }
            {
                let mut ds = state.dock_stats.write().await;
                ds.last_result = "nav_failed".to_string();
                ds.active_run_scheduled = false;
            }
            state.broadcast_schedule().await;
        }
        stop_with_report(state, kind, msg, cap).await;
        return;
    } else if act.arrived {
        state.log("nav", "Arrived at destination").await;
        state.play_chirp(ChirpPreset::Happy).await;
        state
            .set_face(Emotion::Happy, Some("ARRIVED!".to_string()), (0.0, 0.0))
            .await;
    }

    if let Some(next) = act.next_mode {
        let mut guard = state.journal.mission.lock().await;
        if *state.mode.read().await == source {
            state.journal.stop_count.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            state.cancel_route_locked(&mut guard, next).await;
            if source == AutonomyMode::CuriousRoam && next == AutonomyMode::ReturningHome {
                state.nav_waypoints.write().await.clear();
            }
            state.set_mode_locked(next).await;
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
