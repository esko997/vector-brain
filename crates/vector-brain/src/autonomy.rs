use crate::map::normalize_angle;
use crate::state::{now_ms, AutonomyMode, BrainState};
use crate::vision;
use std::sync::Arc;
use std::time::{Duration, Instant};
use vector_proto::{BodyCommand, ChirpPreset, Emotion};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DockStage {
    Searching,
    Approaching,
    Spinning180,
    BackingOntoDock,
}

/// Runs the autonomous behavior, visual docking, VLM curiosity, and SIDE2 attention loop @ 10 Hz.
pub async fn run_autonomy_loop(state: Arc<BrainState>) {
    let mut last_jpeg_seq = 0u64;
    let mut last_vlm = Instant::now() - Duration::from_secs(60);
    let mut last_attention_poll = Instant::now();
    let mut last_map_save = Instant::now();
    let mut seen_attention_titles: Vec<String> = Vec::new();

    // Roam & dock state
    let mut roam_turn_dir = 1.0f32;
    let mut roam_action_until = Instant::now();
    let mut roam_state = 0u8; // 0 = drive forward, 1 = backup, 2 = turn, 3 = inspect/pause
    let mut dock_stage = DockStage::Searching;
    let mut dock_spin_target_yaw = 0.0f32;
    let mut dock_stage_since = Instant::now();
    let mut dock_retries = 0u8;

    let mut tick = tokio::time::interval(Duration::from_millis(100));

    loop {
        tick.tick().await;

        let connected = state.robot.read().await.connected;
        if !connected {
            continue;
        }

        // 1. Run local pure-Rust vision detector whenever a new camera JPEG arrives
        let (jpg_seq, jpg_bytes) = {
            let g = state.latest_jpeg.read().await;
            (g.0, if g.0 > last_jpeg_seq { g.1.clone() } else { Vec::new() })
        };
        if jpg_seq > last_jpeg_seq && !jpg_bytes.is_empty() {
            last_jpeg_seq = jpg_seq;
            if let Some(vres) = vision::analyze_jpeg(&jpg_bytes) {
                let ts = now_ms();
                if !vres.tags.is_empty() {
                    let mut map = state.map.write().await;
                    for t in &vres.tags {
                        map.observe_apriltag(t.id, t.dist_mm, t.bearing_rad, ts);
                    }
                }
                let mut vis = state.vision.write().await;
                vis.charger_detected = vres.charger_detected;
                vis.charger_cx_norm = vres.charger_cx_norm;
                vis.charger_size_norm = vres.charger_size_norm;
                vis.detected_tags = vres.tags.iter().map(|t| t.to_ui()).collect();
            }
        }

        // 2. Periodic map auto-save every 30s
        if last_map_save.elapsed() >= Duration::from_secs(30) {
            state.save_map().await;
            last_map_save = Instant::now();
        }

        let telem = state.telemetry.read().await.clone();
        let cfg = state.cfg.read().await.clone();
        let mode = *state.mode.read().await;
        let quiet = cfg.is_quiet_hours_now();

        // 3. Poll Familiar SIDE2 attention every 25s (when idle or roaming, honoring quiet hours)
        if !quiet
            && last_attention_poll.elapsed() >= Duration::from_secs(25)
            && matches!(mode, AutonomyMode::Idle | AutonomyMode::CuriousRoam | AutonomyMode::Charging)
        {
            last_attention_poll = Instant::now();
            if let Ok(items) = state.ai.poll_familiar_attention().await {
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

        // 4. Quiet hours guard (auto-sleep when on charger or idle)
        if quiet && matches!(mode, AutonomyMode::CuriousRoam | AutonomyMode::Idle) {
            state.set_mode(AutonomyMode::QuietSleep).await;
            state.send_body_cmd(BodyCommand::SetMotors { left: 0.0, right: 0.0, lift: 0.0, head: -0.25, ttl_ms: 400 }).await;
            state.set_face(Emotion::Sleepy, Some("QUIET HOURS".to_string()), (0.0, 0.25)).await;
            state.send_body_cmd(BodyCommand::SetLeds { front: [0, 0, 12], middle: [0, 0, 8], back: [0, 0, 4] }).await;
            continue;
        }
        if !quiet && mode == AutonomyMode::QuietSleep {
            state.set_mode(AutonomyMode::Idle).await;
            state.set_face(Emotion::Happy, None, (0.0, 0.0)).await;
        }

        // 5. Low battery guard -> automatically head home to dock!
        if !telem.on_charger
            && telem.battery_volts > 2.5
            && telem.battery_volts <= cfg.low_battery_volts
            && matches!(mode, AutonomyMode::CuriousRoam | AutonomyMode::Navigating | AutonomyMode::Idle)
        {
            state.log("battery", format!("Low battery ({:.2}V) — returning to charger", telem.battery_volts)).await;
            state.play_chirp(ChirpPreset::Dock).await;
            state.set_face(Emotion::Docking, Some("LOW BATT -> DOCK".to_string()), (0.0, 0.0)).await;
            let path = state.map.read().await.plan_path_mm(0.0, 0.0);
            *state.nav_waypoints.write().await = path.into();
            state.set_mode(AutonomyMode::ReturningHome).await;
            dock_stage = DockStage::Searching;
            dock_retries = 0;
            continue;
        }

        // 6. Execute active autonomy state machine
        match mode {
            AutonomyMode::Idle
            | AutonomyMode::QuietSleep
            | AutonomyMode::Listening
            | AutonomyMode::Thinking
            | AutonomyMode::Speaking
            | AutonomyMode::Alerting => {}

            AutonomyMode::Charging => {
                if !telem.on_charger {
                    state.set_mode(AutonomyMode::Idle).await;
                }
            }

            AutonomyMode::CuriousRoam => {
                // If still sitting on charger, gently drive straight forward off the dock first!
                if telem.on_charger {
                    state.set_face(Emotion::Happy, Some("ROLLING OUT!".to_string()), (0.0, 0.0)).await;
                    state.send_body_cmd(BodyCommand::SetMotors {
                        left: 0.48,
                        right: 0.48,
                        lift: 0.0,
                        head: 0.0,
                        ttl_ms: 450,
                    }).await;
                    continue;
                }

                let obstacle_mm = telem.prox.raw_range_mm;
                let prox_valid = telem.prox.signal_rate_mcps > 1200 && obstacle_mm > 20;
                let too_close = prox_valid && obstacle_mm < 150;
                let cliff_hit = telem.safety_trip == vector_proto::SafetyTrip::Cliff
                    || telem.safety_trip == vector_proto::SafetyTrip::Stall;

                let now = Instant::now();
                if (too_close || cliff_hit) && roam_state == 0 {
                    roam_state = 1; // back up briefly
                    roam_action_until = now + Duration::from_millis(550);
                    roam_turn_dir = if (now_ms() / 1000) % 2 == 0 { 1.0 } else { -1.0 };
                    state.set_face(Emotion::Curious, None, (roam_turn_dir * 0.5, 0.0)).await;
                }

                match roam_state {
                    0 => {
                        // Gentle forward cruise
                        state.send_body_cmd(BodyCommand::SetMotors {
                            left: 0.36,
                            right: 0.36,
                            lift: 0.0,
                            head: 0.0,
                            ttl_ms: 280,
                        }).await;
                        if now >= roam_action_until {
                            // Periodically pause to look around & run VLM curiosity
                            roam_state = 3;
                            roam_action_until = now + Duration::from_millis(2200);
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: 0.0,
                                right: 0.0,
                                lift: 0.0,
                                head: 0.25,
                                ttl_ms: 350,
                            }).await;
                            state.set_face(Emotion::Curious, None, (0.35, -0.2)).await;

                            if cfg.vlm_curiosity_secs > 0
                                && state.ai.is_vlm_configured()
                                && last_vlm.elapsed() >= Duration::from_secs(cfg.vlm_curiosity_secs)
                            {
                                last_vlm = Instant::now();
                                let st = Arc::clone(&state);
                                tokio::spawn(async move { run_vlm_curiosity(st).await });
                            }
                        }
                    }
                    1 => {
                        // Back away safely
                        state.send_body_cmd(BodyCommand::SetMotors {
                            left: -0.35,
                            right: -0.35,
                            lift: 0.0,
                            head: 0.0,
                            ttl_ms: 250,
                        }).await;
                        if now >= roam_action_until {
                            roam_state = 2;
                            roam_action_until = now + Duration::from_millis(850);
                        }
                    }
                    2 => {
                        // Pivot to open corridor
                        state.send_body_cmd(BodyCommand::SetMotors {
                            left: 0.40 * roam_turn_dir,
                            right: -0.40 * roam_turn_dir,
                            lift: 0.0,
                            head: 0.0,
                            ttl_ms: 250,
                        }).await;
                        if now >= roam_action_until {
                            roam_state = 0;
                            roam_action_until = now + Duration::from_secs(5);
                            state.set_face(Emotion::Neutral, None, (0.0, 0.0)).await;
                        }
                    }
                    _ => {
                        // Inspecting pause
                        if now >= roam_action_until {
                            roam_state = 2;
                            roam_turn_dir = -roam_turn_dir;
                            roam_action_until = now + Duration::from_millis(450);
                        }
                    }
                }
            }

            AutonomyMode::Navigating | AutonomyMode::ReturningHome => {
                if mode == AutonomyMode::ReturningHome && telem.on_charger {
                    state.set_mode(AutonomyMode::Charging).await;
                    state.play_chirp(ChirpPreset::Happy).await;
                    state.set_face(Emotion::Charging, Some("DOCKED!".to_string()), (0.0, 0.0)).await;
                    continue;
                }

                // If returning home and charger marker is already visible, switch immediately to VisualDocking!
                if mode == AutonomyMode::ReturningHome && state.vision.read().await.charger_detected {
                    state.log("dock", "Charger marker spotted! Entering visual docking").await;
                    state.set_mode(AutonomyMode::VisualDocking).await;
                    dock_stage = DockStage::Approaching;
                    dock_stage_since = Instant::now();
                    continue;
                }

                let pose = state.map.read().await.pose;
                let next_wp = state.nav_waypoints.read().await.front().copied();
                match next_wp {
                    Some((wx, wy)) => {
                        let dx = wx - pose.x_mm;
                        let dy = wy - pose.y_mm;
                        let dist = (dx * dx + dy * dy).sqrt();
                        if dist < 95.0 {
                            state.nav_waypoints.write().await.pop_front();
                            continue;
                        }
                        let desired_yaw = dy.atan2(dx);
                        let err = normalize_angle(desired_yaw - pose.yaw_rad);
                        let obstacle = telem.prox.signal_rate_mcps > 1200 && telem.prox.raw_range_mm < 110;
                        if obstacle {
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: -0.30,
                                right: 0.30,
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 250,
                            }).await;
                        } else if err.abs() > 0.35 {
                            let s = err.signum();
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: -0.36 * s,
                                right: 0.36 * s,
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 250,
                            }).await;
                        } else {
                            let turn = (err * 0.65).clamp(-0.22, 0.22);
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: (0.40 - turn).clamp(-0.6, 0.6),
                                right: (0.40 + turn).clamp(-0.6, 0.6),
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 250,
                            }).await;
                        }
                    }
                    None => {
                        if mode == AutonomyMode::ReturningHome {
                            // Reached charger neighborhood -> transition to visual docking search!
                            state.set_mode(AutonomyMode::VisualDocking).await;
                            dock_stage = DockStage::Searching;
                            dock_stage_since = Instant::now();
                        } else {
                            state.log("nav", "Arrived at waypoint").await;
                            state.play_chirp(ChirpPreset::Happy).await;
                            state.set_face(Emotion::Happy, Some("ARRIVED!".to_string()), (0.0, 0.0)).await;
                            state.set_mode(AutonomyMode::Idle).await;
                        }
                    }
                }
            }

            AutonomyMode::VisualDocking => {
                if telem.on_charger {
                    state.send_body_cmd(BodyCommand::EmergencyStop).await;
                    state.set_mode(AutonomyMode::Charging).await;
                    state.play_chirp(ChirpPreset::Happy).await;
                    state.set_face(Emotion::Charging, Some("DOCKED!".to_string()), (0.0, 0.0)).await;
                    state.send_body_cmd(BodyCommand::SetLeds {
                        front: [0, 220, 80],
                        middle: [0, 140, 50],
                        back: [0, 60, 20],
                    }).await;
                    state.log("dock", "Successfully docked on charger!").await;
                    dock_retries = 0;
                    continue;
                }

                let vis = state.vision.read().await.clone();
                let pose = state.map.read().await.pose;

                match dock_stage {
                    DockStage::Searching => {
                        state.set_face(Emotion::Docking, Some("FINDING DOCK".to_string()), (0.0, 0.0)).await;
                        if vis.charger_detected {
                            dock_stage = DockStage::Approaching;
                            dock_stage_since = Instant::now();
                            state.log("dock", "Charger locked -> approaching").await;
                        } else if dock_stage_since.elapsed() > Duration::from_secs(18) {
                            state.log("dock", "Dock not found in 360 scan; pausing").await;
                            state.set_mode(AutonomyMode::Idle).await;
                            state.set_face(Emotion::Curious, Some("NO DOCK SEEN".to_string()), (0.0, 0.0)).await;
                        } else {
                            // Slow 360 degree scan
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: -0.26,
                                right: 0.26,
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 250,
                            }).await;
                        }
                    }
                    DockStage::Approaching => {
                        if !vis.charger_detected {
                            if dock_stage_since.elapsed() > Duration::from_secs(3) {
                                dock_stage = DockStage::Searching;
                                dock_stage_since = Instant::now();
                            }
                            continue;
                        }
                        dock_stage_since = Instant::now();
                        let cx = vis.charger_cx_norm; // -1 left .. +1 right
                        let close_enough = vis.charger_size_norm >= 0.24
                            || (telem.prox.signal_rate_mcps > 2000 && telem.prox.raw_range_mm < 155);

                        if close_enough && cx.abs() < 0.18 {
                            // Aligned right in front of charger -> spin 180 deg to back in!
                            dock_spin_target_yaw = normalize_angle(pose.yaw_rad + std::f32::consts::PI);
                            dock_stage = DockStage::Spinning180;
                            dock_stage_since = Instant::now();
                            state.log("dock", "Aligned with charger -> turning 180° to reverse in").await;
                            state.set_face(Emotion::Docking, Some("ALIGNING 180".to_string()), (0.0, 0.0)).await;
                        } else {
                            let steer = (cx * 0.42).clamp(-0.28, 0.28);
                            let fwd = if cx.abs() > 0.30 { 0.05 } else { 0.28 };
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: (fwd + steer).clamp(-0.5, 0.5),
                                right: (fwd - steer).clamp(-0.5, 0.5),
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 250,
                            }).await;
                        }
                    }
                    DockStage::Spinning180 => {
                        let err = normalize_angle(dock_spin_target_yaw - pose.yaw_rad);
                        if err.abs() < 0.16 || dock_stage_since.elapsed() > Duration::from_millis(2400) {
                            dock_stage = DockStage::BackingOntoDock;
                            dock_stage_since = Instant::now();
                            state.set_face(Emotion::Docking, Some("REVERSING IN".to_string()), (0.0, 0.0)).await;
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
                    DockStage::BackingOntoDock => {
                        if dock_stage_since.elapsed() > Duration::from_secs(4) {
                            dock_retries += 1;
                            if dock_retries >= 3 {
                                state.log("dock", "Docking retry limit reached; stopping safely").await;
                                state.set_mode(AutonomyMode::Idle).await;
                                state.set_face(Emotion::Alert, Some("DOCK RETRY".to_string()), (0.0, 0.0)).await;
                            } else {
                                // Pull forward and re-align
                                state.log("dock", format!("Docking attempt {} missed contacts; pulling forward to retry", dock_retries)).await;
                                state.send_body_cmd(BodyCommand::SetMotors {
                                    left: 0.40,
                                    right: 0.40,
                                    lift: 0.0,
                                    head: 0.0,
                                    ttl_ms: 700,
                                }).await;
                                tokio::time::sleep(Duration::from_millis(750)).await;
                                dock_stage = DockStage::Searching;
                                dock_stage_since = Instant::now();
                            }
                        } else {
                            state.send_body_cmd(BodyCommand::SetMotors {
                                left: -0.34,
                                right: -0.34,
                                lift: 0.0,
                                head: 0.0,
                                ttl_ms: 250,
                            }).await;
                        }
                    }
                }
            }
        }
    }
}

async fn run_vlm_curiosity(state: Arc<BrainState>) {
    let jpeg = state.latest_jpeg.read().await.1.clone();
    if jpeg.is_empty() {
        return;
    }
    match state.ai.describe_scene(&jpeg).await {
        Ok((caption, emotion, room)) => {
            state.log("vlm", format!("Curiosity saw: {} (room={:?})", caption, room)).await;
            {
                let mut vis = state.vision.write().await;
                vis.last_vlm_caption = Some(caption.clone());
                vis.last_vlm_room = room.clone();
            }
            if let Some(ref r) = room {
                state.map.write().await.add_room_annotation(r.clone(), caption.clone(), now_ms());
                state.save_map().await;
            }
            state.set_face(emotion, Some(caption.chars().take(20).collect()), (0.0, -0.1)).await;
            state.play_chirp(ChirpPreset::Curious).await;
        }
        Err(e) => {
            tracing::debug!("VLM curiosity skipped: {:#}", e);
        }
    }
}
