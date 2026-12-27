//! Headless differential-drive physics + sensor simulation driving the real `vector-brain` code.

use crate::render::{render_camera, SimpleRng, SIM_H, SIM_W};
use crate::world::{DockContact, World};
use std::collections::VecDeque;
use vector_brain::map::{normalize_angle, Pose2D, SpatialMap};
use vector_brain::nav_core::{DockingController, HomingController};
use vector_brain::state::{AutonomyMode, VisionOverlay};
use vector_brain::vision;
use vector_proto::{FlashlightMode, ImuSample, MotorEncoder, ProxSample, SafetyTrip, TelemetryFrame};

const WHEEL_MM_PER_TICK: f32 = 0.1269;
/// Effective skid-steer wheelbase on real Vector 2.0 rubber treads (~1.9x geometric 48mm width,
/// empirically measured at ~85-95 deg/s @ +-0.45 PWM on hardwood!).
const WHEELBASE_MM: f32 = 90.0;
/// Vector max tread speed at normalized command 1.0 (~185 mm/s)
const MAX_WHEEL_MM_S: f32 = 185.0;

#[derive(Debug, Clone)]
pub struct SimConfig {
    pub scenario: String,
    pub seed: u64,
    pub start_x_mm: f32,
    pub start_y_mm: f32,
    pub start_yaw_rad: f32,
    /// Simulated accumulated odometry error relative to true pose when Return Home starts!
    pub odom_err_x_mm: f32,
    pub odom_err_y_mm: f32,
    pub odom_err_yaw_rad: f32,
    /// Realistic tread asymmetry (e.g. 0.96 vs 1.04)
    pub left_wheel_scale: f32,
    pub right_wheel_scale: f32,
    /// BMI160 gyro drift bias (deg/s)
    pub gyro_bias_dps: f32,
    /// Starting head pitch (rad) and lift height [0..1]
    pub start_head_pitch_rad: f32,
    pub start_lift: f32,
    /// Optional breadcrumbs recorded on the way out from the charger
    pub breadcrumbs: Vec<(f32, f32)>,
    /// Max simulated seconds before timeout
    pub max_sim_secs: f32,
    /// Camera pipeline delay in 100ms ticks (2..3 = 200-300ms real JPEG capture+WiFi+decode lag!)
    pub camera_delay_ticks: usize,
    /// Simulated battery voltage (3.92 = healthy; 3.66 = low battery with ~0.78x torque sag!)
    pub battery_volts: f32,
    /// Higher static friction when one tread is stationary (dragging rubber tread on hardwood ~0.35)
    pub one_wheel_stiction: f32,
    /// Inject real Vector 2.0 VL53L0X lowered lift-bar crosstalk (38mm @ 1750 MCPS in open space)
    pub tof_lift_crosstalk: bool,
    /// Realistic tread slip on collisions: wheel encoders keep spinning (~65%) while body is pinned!
    pub tread_slip_on_collision: bool,
    /// Optional diagnostic tick trace printed to stdout
    pub direct_dock: bool,
    pub trace: bool,
}

#[derive(Debug, Clone, serde::Serialize)]
pub struct TrialResult {
    pub scenario: String,
    pub seed: u64,
    pub docked: bool,
    pub initial_search_ms: u64,
    pub reacquisition_ms: u64,
    pub spins: u32,
    pub approach_losses: u32,
    pub sim_secs: f32,
    pub retries: u8,
    #[allow(dead_code)]
    pub cliff_trips: u32,
    pub stall_trips: u32,
    pub final_stage: String,
    pub final_x_mm: f32,
    pub final_y_mm: f32,
    pub final_yaw_deg: f32,
    pub last_log: String,
    #[serde(skip_serializing)]
    pub trajectory: Vec<(f32, f32)>,
}

/// Run one full headless Return-Home -> Visual-Docking trial against the real `vector-brain`
/// `SpatialMap`, `vision::analyze_rgb_gray`, `HomingController`, and `DockingController`.
pub fn run_homing_dock_trial(world: &World, cfg: &SimConfig) -> TrialResult {
    let mut rng = SimpleRng::new(cfg.seed);

    // True physical state of simulated Vector
    let mut true_x = cfg.start_x_mm;
    let mut true_y = cfg.start_y_mm;
    let mut true_yaw = normalize_angle(cfg.start_yaw_rad);
    let mut head_pitch = cfg.start_head_pitch_rad;
    let mut lift = cfg.start_lift;
    let mut enc_l = 0.0f32;
    let mut enc_r = 0.0f32;

    // Brain state (starts with simulated odometry drift relative to truth!)
    let mut map = SpatialMap::default();
    map.pose = Pose2D {
        x_mm: cfg.start_x_mm + cfg.odom_err_x_mm,
        y_mm: cfg.start_y_mm + cfg.odom_err_y_mm,
        yaw_rad: normalize_angle(cfg.start_yaw_rad + cfg.odom_err_yaw_rad),
    };
    map.breadcrumbs = cfg.breadcrumbs.clone();

    let mut waypoints: VecDeque<(f32, f32)> = VecDeque::new();
    let mut homing = HomingController::default();
    let mut docking = DockingController::default();
    let mut mode = if cfg.direct_dock { AutonomyMode::VisualDocking } else { AutonomyMode::ReturningHome };
    let mut initial_search_ms = 0;
    let mut reacquisition_ms = 0;
    let mut spins = 0;
    let mut approach_losses = 0;
    let mut had_lock = false;
    let mut vis = VisionOverlay::default();
    let mut flashlight = FlashlightMode::Off;
    let mut charger_confirm: Option<(f32, u8)> = None;
    let mut slip_detector = vision::VisualSlipDetector::default();
    let mut latest_fp = None;
    // Camera pipeline latency queue: `(deliver_tick, rgb, gray, luma, cam_pitch)`
    let mut cam_queue: VecDeque<(u64, Vec<u8>, Vec<u8>, f32, f32)> = VecDeque::new();
    let mut last_omega_rad_s = 0.0f32;

    // Active motor command (left, right, lift, head, deadline_ms)
    let mut cmd = (0.0f32, 0.0f32, 0.0f32, 0.0f32, 0u64);
    let mut cliff_trips = 0u32;
    let mut stall_trips = 0u32;
    let mut max_retries = 0u8;
    let mut final_stage = "homing".to_string();
    let mut last_log = String::new();
    let mut trajectory = Vec::with_capacity(400);
    trajectory.push((true_x, true_y));

    let total_ticks = (cfg.max_sim_secs * 10.0) as u64;
    let mut seq = 1u32;
    let mut elapsed_ms = 0;

    for tick in 0..total_ticks {
        let now_ms = tick * 100;
        elapsed_ms = now_ms;

        // 1. Sub-step physics @ 50 Hz (5 x 20 ms per 100 ms brain tick)
        let mut last_yaw_dps = 0.0f32;
        let mut collided_this_tick = false;
        let mut cliff_this_tick = false;

        for _ in 0..5 {
            let dt = 0.02f32;
            let (mut ml, mut mr, mlift, mhead, deadline) = cmd;
            if now_ms > deadline {
                ml = 0.0;
                mr = 0.0;
            }

            // Head & lift kinematics (real Vector head motor has ~0.45 PWM stiction!)
            let eff_head = if mhead.abs() < 0.45 { 0.0 } else { mhead };
            head_pitch = (head_pitch + eff_head * 1.4 * dt).clamp(-0.38, 0.75);
            lift = (lift + mlift * 1.6 * dt).clamp(0.0, 1.0);

            // Check 4 corner IR cliffs before moving
            let cos = true_yaw.cos();
            let sin = true_yaw.sin();
            let fl = (true_x + 28.0 * cos - 22.0 * sin, true_y + 28.0 * sin + 22.0 * cos);
            let fr = (true_x + 28.0 * cos + 22.0 * sin, true_y + 28.0 * sin - 22.0 * cos);
            let front_cliff = world.is_cliff(fl.0, fl.1) || world.is_cliff(fr.0, fr.1);
            if front_cliff && (ml + mr) > 0.05 {
                ml = 0.0;
                mr = 0.0;
                cliff_this_tick = true;
            }

            // Differential-drive motion with realistic tread static-friction deadband (~0.27 dual-wheel,
            // higher `one_wheel_stiction` when dragging one stationary tread on hardwood) + battery torque sag!
            let batt_torque = if cfg.battery_volts < 3.72 {
                (0.76 + (cfg.battery_volts - 3.60).max(0.0) * 1.8).clamp(0.72, 1.0)
            } else {
                1.0
            };
            let one_wheel_drag = (ml.abs() < 0.05) ^ (mr.abs() < 0.05);
            let stic = if one_wheel_drag { cfg.one_wheel_stiction } else { 0.27 };
            let eff_l = if ml.abs() * batt_torque < stic { 0.0 } else { ml * batt_torque };
            let eff_r = if mr.abs() * batt_torque < stic { 0.0 } else { mr * batt_torque };
            let vl = eff_l * MAX_WHEEL_MM_S * cfg.left_wheel_scale;
            let vr = eff_r * MAX_WHEEL_MM_S * cfg.right_wheel_scale;
            // Shag rug / slip zone attenuates true body motion while wheel encoders keep spinning!
            let slip = world.slip_factor(true_x, true_y);
            let traction = 1.0 - slip;
            let v_lin = 0.5 * (vl + vr) * traction;
            let omega = ((vr - vl) / WHEELBASE_MM) * (1.0 - slip * 0.65);
            let nx = true_x + v_lin * dt * (true_yaw + 0.5 * omega * dt).cos();
            let ny = true_y + v_lin * dt * (true_yaw + 0.5 * omega * dt).sin();
            let nyaw = normalize_angle(true_yaw + omega * dt);

            if !world.collides(nx, ny, nyaw) {
                true_x = nx;
                true_y = ny;
                true_yaw = nyaw;
                enc_l += (vl * dt) / WHEEL_MM_PER_TICK;
                enc_r += (vr * dt) / WHEEL_MM_PER_TICK;
                last_omega_rad_s = omega;
                last_yaw_dps = omega.to_degrees() + cfg.gyro_bias_dps + rng.signed() * 0.4;
            } else {
                // Blocked by wall / table leg / dock side rail! Allow pure rotation if not penetrating.
                if !world.collides(true_x, true_y, nyaw) {
                    true_yaw = nyaw;
                    last_omega_rad_s = omega;
                    last_yaw_dps = omega.to_degrees() + cfg.gyro_bias_dps;
                } else {
                    last_omega_rad_s = 0.0;
                    last_yaw_dps = cfg.gyro_bias_dps;
                }
                // Realistic hardwood tread-slip: encoders keep advancing (~65%) while hooked on a leg/rail!
                if cfg.tread_slip_on_collision {
                    enc_l += (vl * 0.65 * dt) / WHEEL_MM_PER_TICK;
                    enc_r += (vr * 0.65 * dt) / WHEEL_MM_PER_TICK;
                }
                if ml.abs().max(mr.abs()) > 0.15 {
                    collided_this_tick = true;
                }
            }
        }

        if cliff_this_tick {
            cliff_trips += 1;
        }
        if collided_this_tick {
            stall_trips += 1;
        }
        if tick % 3 == 0 {
            trajectory.push((true_x, true_y));
        }

        // 2. Synthesize realistic sensors: ToF, cliffs, dock contacts, IMU, and 320x240 camera!
        let contact = world.dock.contact_state(true_x, true_y, true_yaw);
        let on_charger = contact == DockContact::Full;
        let charger_volts = match contact {
            DockContact::Full => 5.0,
            DockContact::Partial => 2.2,
            DockContact::None => 0.0,
        };

        let (tof_raw, _, _) = world.raycast(true_x, true_y, true_yaw);
        let (tof_mm, tof_signal_mcps) = if cfg.tof_lift_crosstalk && lift < 0.25 && tof_raw > 1150.0 {
            // Real Vector 2.0 VL53L0X lowered lift-bar crosstalk: 38mm @ ~1750 milli-MCPS!
            (38u16, 1750u16)
        } else {
            ((tof_raw + rng.signed() * 6.0).clamp(25.0, 1200.0) as u16, 4200u16)
        };

        // Capture synthetic camera @ 5 Hz (every 2 ticks) into a latency ring buffer so frames
        // arrive `camera_delay_ticks` (200-300ms) late — matching real Vector JPEG+WiFi+decode lag!
        let cam_pitch = head_pitch - 0.20;
        let mut cam_luma = world.ambient_luma;
        // Deterministic camera delivery gaps in the stress suite only.
        if tick % 2 == 0 && !(cfg.direct_dock && (40..=46).contains(&(tick % 110))) {
            let (rgb, gray, luma) = render_camera(
                world,
                true_x,
                true_y,
                true_yaw,
                cam_pitch,
                lift,
                last_omega_rad_s,
                flashlight,
                cfg.direct_dock.then_some(11.0),
                &mut rng,
            );
            cam_queue.push_back((tick + cfg.camera_delay_ticks as u64, rgb, gray, luma, cam_pitch));
        }

        if cam_queue.front().map_or(false, |f| f.0 <= tick) {
            let (delivery, rgb, gray, luma, frame_pitch) = cam_queue.pop_front().unwrap();
            vis.frame_seq += 1;
            vis.frame_ms = (delivery - cfg.camera_delay_ticks as u64) * 100;
            cam_luma = luma;
            let vres = vision::analyze_rgb_gray(
                &rgb,
                &gray,
                SIM_W,
                SIM_H,
                frame_pitch,
                &map.charger_keyframes,
            );
            let dark_noisy = cam_luma < 10.0 && flashlight == FlashlightMode::Off;
            let confirmed = if !vres.charger_detected || dark_noisy {
                charger_confirm = None;
                false
            } else if vres.charger_source == "apriltag" {
                charger_confirm = Some((vres.charger_cx_norm, 2));
                true
            } else {
                let streak = match charger_confirm {
                    Some((prev_cx, n)) if (prev_cx - vres.charger_cx_norm).abs() < 0.40 => {
                        n.saturating_add(1)
                    }
                    _ => 1,
                };
                charger_confirm = Some((vres.charger_cx_norm, streak));
                streak >= 2
            };

            let wheels_active = cmd.0.abs() + cmd.1.abs() >= 0.45 && now_ms <= cmd.4;
            let visual_slip = slip_detector.update(
                now_ms,
                &vres.flow_thumb,
                cam_luma,
                [enc_l.round() as i32, -(enc_r.round() as i32)],
                wheels_active && !on_charger,
            );

            vis.charger_detected = confirmed;
            vis.charger_glimpse = vres.charger_detected && !dark_noisy;
            vis.charger_cx_norm = if confirmed { vres.charger_cx_norm } else { 0.0 };
            vis.charger_size_norm = if confirmed { vres.charger_size_norm } else { 0.0 };
            vis.charger_dist_mm = if confirmed { vres.charger_dist_mm } else { 0.0 };
            vis.charger_pose_3d = if confirmed { vres.charger_pose_3d } else { None };
            vis.visual_slip = visual_slip;
            vis.charger_source = if confirmed {
                vres.charger_source.to_string()
            } else {
                "none".to_string()
            };
            latest_fp = Some(vres.fingerprint);
        }

        // Auto-flashlight matches `autonomy.rs`: VisualDocking gets FullWhite in dim light (< 38 luma)!
        flashlight = if mode == AutonomyMode::VisualDocking {
            if cam_luma < 38.0 {
                FlashlightMode::FullWhite
            } else {
                FlashlightMode::Off
            }
        } else if cam_luma < 26.0 {
            FlashlightMode::Visor
        } else {
            FlashlightMode::Off
        };

        let telem = TelemetryFrame {
            seq,
            timestamp_ms: now_ms,
            encoders: [
                MotorEncoder { pos: enc_l.round() as i32, delta: 0, timestamp: now_ms as u32 },
                // Right encoder is inverted in Anki HAL!
                MotorEncoder { pos: -(enc_r.round() as i32), delta: 0, timestamp: now_ms as u32 },
                MotorEncoder { pos: (lift * 300.0) as i32, delta: 0, timestamp: now_ms as u32 },
                MotorEncoder { pos: (head_pitch * 500.0) as i32, delta: 0, timestamp: now_ms as u32 },
            ],
            cliffs: if cliff_this_tick { [35, 35, 500, 500] } else { [550, 550, 550, 550] },
            battery_volts: cfg.battery_volts,
            charger_volts,
            on_charger,
            battery_flags: 0,
            body_temp_c: 34,
            touch_raw: 650,
            touched: false,
            button_pressed: false,
            prox: ProxSample {
                raw_range_mm: tof_mm,
                sigma_mm: 2,
                signal_rate_mcps: tof_signal_mcps,
                ambient: 1000,
                spad_count: 1280,
            },
            imu: ImuSample {
                // Real Vector 2.0 BMI160: accel along -X when level; CCW (+yaw) produces -gyro along -X
                // so `(gyro · accel) / |accel| = +last_yaw_dps`!
                gyro_dps: [-last_yaw_dps, 0.0, 0.0],
                accel_g: [-head_pitch.cos(), 0.0, head_pitch.sin()],
            },
            safety_trip: if cliff_this_tick {
                SafetyTrip::Cliff
            } else if collided_this_tick && stall_trips % 6 == 0 {
                SafetyTrip::Stall
            } else {
                SafetyTrip::None
            },
            emotion: vector_proto::Emotion::Docking,
            cam_luma,
            flashlight,
            cliff_mask: if cliff_this_tick { 0b0011 } else { 0 },
            cliff_gray_mask: 0,
        };
        seq += 1;

        // 3. Feed telemetry into the REAL `SpatialMap` + `HomingController` / `DockingController`!
        map.update_from_telemetry(&telem);

        let vision_fresh = vis.frame_seq != 0 && now_ms.saturating_sub(vis.frame_ms) < 1000;
        let act = match mode {
            AutonomyMode::ReturningHome => homing.step(
                now_ms,
                mode,
                &telem,
                &vis,
                vision_fresh,
                &mut map,
                &mut waypoints,
            ),
            AutonomyMode::VisualDocking => {
                use vector_brain::nav_core::DockStage;
                let before = docking.stage;
                if before == DockStage::Searching {
                    if had_lock { reacquisition_ms += 100; } else { initial_search_ms += 100; }
                }
                let a = docking.step(
                    now_ms,
                    &telem,
                    &vis,
                    vision_fresh,
                    head_pitch,
                    latest_fp.as_ref(),
                    &mut map,
                );
                had_lock |= docking.stage == DockStage::Approaching;
                if before == DockStage::Approaching && docking.stage == DockStage::Searching {
                    approach_losses += 1;
                }
                if before != DockStage::Spinning180 && docking.stage == DockStage::Spinning180 {
                    spins += 1;
                }
                max_retries = max_retries.max(docking.retries);
                a
            }
            AutonomyMode::Charging => {
                trajectory.push((true_x, true_y));
                return TrialResult {
                    scenario: cfg.scenario.clone(),
                initial_search_ms, reacquisition_ms, spins, approach_losses,
                    seed: cfg.seed,
                    docked: true,
                    sim_secs: now_ms as f32 / 1000.0,
                    retries: max_retries,
                    cliff_trips,
                    stall_trips,
                    final_stage: "docked".to_string(),
                    final_x_mm: true_x,
                    final_y_mm: true_y,
                    final_yaw_deg: true_yaw.to_degrees(),
                    last_log,
                    trajectory,
                };
            }
            _ => {
                break;
            }
        };

        if cfg.trace && (tick % 5 == 0 || act.log.is_some()) {
            println!(
                "t={:4.1}s mode={:?} stg={} pos=({:.0},{:.0}) yaw={:+.0}deg det={} gl={} src={} cx={:+.2} d={:.0} p3={} slip={} cmd=({:+.2},{:+.2}) log={:?}",
                now_ms as f32 / 1000.0,
                mode,
                final_stage,
                true_x,
                true_y,
                true_yaw.to_degrees(),
                vis.charger_detected,
                vis.charger_glimpse,
                vis.charger_source,
                vis.charger_cx_norm,
                vis.charger_dist_mm,
                vis.charger_pose_3d.map(|p| format!("({:.0},{:+.0})", p.forward_mm, p.lateral_mm)).unwrap_or_else(|| "-".into()),
                vis.visual_slip,
                cmd.0,
                cmd.1,
                act.log.as_ref().map(|l| l.1.as_str()).unwrap_or("")
            );
        }
        if let Some((_, msg)) = act.log {
            last_log = msg;
        }
        if let Some(st) = act.dock_stage {
            final_stage = st.to_string();
        }
        if let Some((l, r, lf, hd, ttl)) = act.motors {
            cmd = (l, r, lf, hd, now_ms + ttl as u64);
        } else if act.stop_motors {
            cmd = (0.0, 0.0, 0.0, 0.0, now_ms);
        }
        if let Some(next) = act.next_mode {
            if next != mode {
                if next == AutonomyMode::VisualDocking {
                    docking.reset();
                }
                mode = next;
            }
        }
        if act.docked_success_ms.is_some() {
            trajectory.push((true_x, true_y));
            return TrialResult {
                scenario: cfg.scenario.clone(),
                initial_search_ms, reacquisition_ms, spins, approach_losses,
                seed: cfg.seed,
                docked: true,
                sim_secs: now_ms as f32 / 1000.0,
                retries: max_retries,
                cliff_trips,
                stall_trips,
                final_stage: "docked".to_string(),
                final_x_mm: true_x,
                final_y_mm: true_y,
                final_yaw_deg: true_yaw.to_degrees(),
                last_log,
                trajectory,
            };
        }
        if act.dock_failed_reason.is_some() || act.nav_failed_reason.is_some() {
            break;
        }
    }

    trajectory.push((true_x, true_y));
    TrialResult {
        scenario: cfg.scenario.clone(),
                initial_search_ms, reacquisition_ms, spins, approach_losses,
        seed: cfg.seed,
        docked: false,
        sim_secs: elapsed_ms as f32 / 1000.0,
        retries: max_retries,
        cliff_trips,
        stall_trips,
        final_stage,
        final_x_mm: true_x,
        final_y_mm: true_y,
        final_yaw_deg: true_yaw.to_degrees(),
        last_log,
        trajectory,
    }
}
