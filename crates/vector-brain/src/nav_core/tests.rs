use super::*;
use crate::charger_pose::ChargerPose3D;

fn image(seq: u64, t: u64, lat: f32) -> VisionOverlay {
    VisionOverlay {
        frame_seq: seq,
        frame_ms: t,
        charger_detected: true,
        charger_source: "charger_cnn".into(),
        charger_dist_mm: 200.0,
        charger_pose_3d: Some(ChargerPose3D {
            lateral_mm: lat,
            forward_mm: 200.0,
            reproj_err_px: 0.7,
            ..Default::default()
        }),
        ..Default::default()
    }
}

#[test]
fn distinct_exposures_only_and_disagreement_invalidates_the_vote() {
    let mut e = PoseEvidence::default();
    let first = image(41, 0, 56.0);
    assert!(e.update(0, &first, true).is_none());
    assert!(e.update(100, &first, true).is_none());
    assert!(e.update(200, &image(42, 200, -56.0), true).is_none());
    let next = image(43, 400, -52.0);
    assert!(e.update(400, &next, true).is_some());
    assert!(e.update(500, &next, true).is_some());
    assert!(e.update(600, &image(44, 600, 56.0), true).is_none());
}

#[test]
fn stale_out_of_order_or_low_quality_frames_never_confirm() {
    let mut e = PoseEvidence::default();
    let candidate = image(2, 200, 50.0);
    e.update(200, &candidate, true);
    assert!(e.update(300, &image(1, 0, 50.0), true).is_none());
    assert!(e.update(400, &image(3, 400, 50.0), true).is_none());
    let mut bad = image(4, 600, 50.0);
    bad.charger_pose_3d.as_mut().unwrap().reproj_err_px = 6.26;
    assert!(e.update(600, &bad, true).is_none());
    assert!(e.update(800, &image(5, 800, 50.0), true).is_none());
    let last = image(6, 1000, 50.0);
    assert!(e.update(1000, &last, true).is_some());
    assert!(e.update(1701, &last, true).is_none());
}

fn contact(ms: u64) -> TelemetryFrame {
    TelemetryFrame {
        seq: ms as u32 + 1,
        timestamp_ms: ms,
        on_charger: true,
        charger_volts: 4.98,
        ..Default::default()
    }
}

fn step(c: &mut DockingController, ms: u64, t: &TelemetryFrame, v: &VisionOverlay) -> NavAction {
    c.step(ms, t, v, true, 0.2, None, &mut SpatialMap::default())
}

#[test]
fn charging_needs_five_seconds_of_fresh_telemetry_and_does_not_score_an_existing_contact() {
    for already in [false, true] {
        let mut c = DockingController::default();
        if !already {
            step(
                &mut c,
                0,
                &TelemetryFrame::default(),
                &VisionOverlay::default(),
            );
        }
        for i in 1..=51 {
            let a = step(
                &mut c,
                i * 100,
                &contact(i * 100),
                &VisionOverlay::default(),
            );
            assert!(a.stop_motors && a.motors.is_none());
            assert_eq!(a.docked_success_ms.is_some(), i == 51 && !already);
            assert_eq!(a.next_mode, (i == 51).then_some(AutonomyMode::Charging));
        }
    }
}

#[test]
fn duplicate_packets_gaps_and_bounce_cannot_score() {
    let mut dwell = ContactDwell::default();
    for t in (0..6000).step_by(100) {
        assert!(!dwell.update(t, &contact(0)));
    }
    assert!(!dwell.update(6000, &contact(6000)));
    let mut c = DockingController::default();
    step(&mut c, 0, &contact(0), &VisionOverlay::default());
    let a = step(
        &mut c,
        100,
        &TelemetryFrame::default(),
        &VisionOverlay::default(),
    );
    assert!(a.stop_motors && a.docked_success_ms.is_none());
    assert_eq!(a.dock_failed_reason, Some("lost_contact"));
}

#[test]
fn returning_home_cannot_short_circuit_contact_verification() {
    let mut c = HomingController::default();
    let mut map = SpatialMap::default();
    let mut path = VecDeque::new();
    for i in 0..=50 {
        let a = c.step(
            i * 100,
            AutonomyMode::ReturningHome,
            &contact(i * 100),
            &VisionOverlay::default(),
            false,
            &mut map,
            &mut path,
        );
        assert!(a.stop_motors && a.docked_success_ms.is_none());
        assert_eq!(a.next_mode, (i == 50).then_some(AutonomyMode::Charging));
    }
}

#[test]
fn partial_power_cannot_override_reverse_limits() {
    for (elapsed, ticks, roll) in [(100, 2000, 0.0), (100, 0, 0.25), (700, 0, 0.0)] {
        let mut c = DockingController {
            active: true,
            stage: DockStage::BackingOntoDock,
            rev_start_enc: Some([0, 0]),
            rev_anchor_enc: Some([0, 0]),
            rev_max_mm: 220.0,
            ..Default::default()
        };
        let mut t = TelemetryFrame {
            charger_volts: 2.2,
            ..Default::default()
        };
        t.encoders[0].pos = ticks;
        t.encoders[1].pos = -ticks;
        t.imu.accel_g[1] = roll;
        let a = step(&mut c, elapsed, &t, &VisionOverlay::default());
        assert!(a.stop_motors && a.motors.is_none());
        assert_eq!(a.dock_failed_reason, Some("partial_contact_limit"));
    }
}

#[test]
fn task_3258_off_axis_estimates_veto_spin_even_when_alignment_budget_is_exhausted() {
    // Logged estimates only. No ground truth for actual pose or fit at decision time.
    for (distance, cx, lat, axis) in [(164.0, 0.13, 29.0, 13.0_f32), (117.0, 0.14, -54.0, 17.0)] {
        let mut map = SpatialMap::default();
        map.pose.yaw_rad = std::f32::consts::PI + axis.to_radians();
        let mut c = DockingController {
            active: true,
            stage: DockStage::Approaching,
            align_maneuvers: 3,
            ..Default::default()
        };
        for i in 0..=6 {
            let mut v = image(i + 1, i * 200, lat);
            v.charger_cx_norm = cx;
            v.charger_dist_mm = distance;
            v.charger_pose_3d.as_mut().unwrap().forward_mm = distance;
            let a = c.step(
                i * 200,
                &TelemetryFrame::default(),
                &v,
                true,
                0.2,
                None,
                &mut map,
            );
            assert!(a.stop_motors && a.motors.is_none());
            assert_ne!(c.stage, DockStage::Spinning180);
            assert_eq!(a.dock_failed_reason, (i == 6).then_some("off_axis"));
        }
    }
}

#[test]
fn task_3196_pinned_tread_stops_before_retry_and_shifts_away() {
    // 30.9–31.7s from the diagnostic trace. Hold yaw/roll neutral to
    // isolate the per-tread detector, then mirror the pinned side.
    for mirror in [false, true] {
        let mut c = DockingController {
            active: true,
            stage: DockStage::BackingOntoDock,
            ..Default::default()
        };
        for (ms, left) in [(0, 94831), (400, 94626), (800, 94415)] {
            let mut t = TelemetryFrame::default();
            t.encoders[mirror as usize].pos = left;
            t.encoders[(!mirror) as usize].pos = -144930;
            let a = step(&mut c, ms, &t, &VisionOverlay::default());
            if ms == 800 {
                assert!(a.stop_motors && a.motors.is_none());
                assert_eq!(c.stage, DockStage::RetryPullout);
                assert_eq!(c.retry_shift_dir, if mirror { 1.0 } else { -1.0 });
            } else {
                assert_eq!(c.stage, DockStage::BackingOntoDock);
            }
        }
    }
}

#[test]
fn intermittent_partial_contact_has_a_fixed_seating_deadline() {
    let mut c = DockingController {
        active: true,
        stage: DockStage::BackingOntoDock,
        ..Default::default()
    };
    for i in 0..=5 {
        let mut t = TelemetryFrame {
            charger_volts: if i % 2 == 0 { 2.2 } else { 0.0 },
            ..Default::default()
        };
        t.encoders[0].pos = -40 * i;
        t.encoders[1].pos = 40 * i;
        let a = step(&mut c, i as u64 * 100, &t, &VisionOverlay::default());
        assert_eq!(
            a.dock_failed_reason,
            (i == 5).then_some("partial_contact_limit")
        );
        assert_eq!(a.stop_motors, i == 5);
    }
}

#[test]
fn sensor_age_and_mission_deadline_bound_reacquisition() {
    let mut c = DockingController {
        active: true,
        stage: DockStage::Searching,
        ..Default::default()
    };
    let old = image(1, 0, 0.0);
    step(&mut c, 850, &TelemetryFrame::default(), &old);
    assert_eq!(c.stage, DockStage::Searching);
    let a = step(&mut c, 120_000, &TelemetryFrame::default(), &old);
    assert_eq!(a.dock_failed_reason, Some("dock_deadline"));
    assert!(a.stop_motors && a.motors.is_none());
}

#[test]
fn dropout_nudge_fires_once_even_when_ticks_skip_the_old_window() {
    let mut c = DockingController {
        active: true,
        stage: DockStage::Approaching,
        last_seen_cx: 0.6,
        ..Default::default()
    };
    for ms in [0, 990, 1100, 1210, 1350, 1700, 2850] {
        let act = step(
            &mut c,
            ms,
            &TelemetryFrame::default(),
            &VisionOverlay::default(),
        );
        assert_eq!(
            act.motors.is_some_and(|m| m.0 > 0.0 && m.1 < 0.0),
            ms == 1100
        );
    }
    assert_eq!(c.stage, DockStage::Searching);
}

#[test]
fn contact_verification_resets_after_telemetry_outage_or_pickup() {
    let mut d = ContactDwell::default();
    for i in 0..50 {
        assert!(!d.update(i * 100, &contact(i * 100)));
    }
    assert!(!d.update(5500, &contact(5500)));
    let mut t = contact(5600);
    t.safety_trip = SafetyTrip::PickedUp;
    assert!(!d.update(5600, &t));
    assert!(!d.pending());
}

#[test]
fn rail_envelope_checks_both_sides_and_depends_on_range() {
    let aim = |forward_mm, lateral_mm| {
        rail_aim(ChargerPose3D {
            forward_mm,
            lateral_mm,
            ..Default::default()
        })
    };
    assert_eq!(aim(200., 0.), Some(0.));
    assert_eq!(aim(164., 29.), None);
    assert_eq!(aim(117., -54.), None);
    assert_eq!(aim(82., 0.), None);
    assert_eq!(aim(200., f32::NAN), None);
    assert!(aim(220., 29.).unwrap() > 0.);
    assert_eq!(aim(220., 29.), aim(220., -29.).map(|x| -x));
}

#[test]
fn reverse_brakes_on_impact_and_resumes_only_after_fresh_level_samples() {
    for (rear, after, seq, expected) in [
        (620, 0.04, 3, DockStage::BackingOntoDock),
        (620, 0.22, 3, DockStage::RetryPullout),
        (620, 0.04, 1, DockStage::PrePosture),
        (110, 0.04, 3, DockStage::RetryPullout),
    ] {
        let mut c = DockingController {
            active: true,
            stage: DockStage::BackingOntoDock,
            rev_start_enc: Some([0, 0]),
            ..Default::default()
        };
        let mut t = TelemetryFrame {
            seq: 1,
            timestamp_ms: 100,
            cliffs: [750, 870, rear, 565],
            ..Default::default()
        };
        let v = VisionOverlay::default();
        t.imu.accel_g = [-0.99, -0.24, 0.01];
        let a = step(&mut c, 100, &t, &v);
        assert!(a.stop_motors && a.motors.is_none());
        if rear > 300 {
            assert_eq!(a.dock_stage, Some("checking_roll"));
            assert_eq!(c.retries, 0);
            t.imu.accel_g[1] = after;
            assert!(step(&mut c, 200, &t, &v).stop_motors);
            t.seq = seq;
            t.timestamp_ms = if seq == 1 { 100 } else { 300 };
            let b = step(&mut c, if seq == 1 { 560 } else { 300 }, &t, &v);
            if expected == DockStage::BackingOntoDock {
                assert!(b.stop_motors && b.motors.is_none());
                t.seq += 1;
                t.timestamp_ms += 100;
                let b = step(&mut c, 400, &t, &v);
                assert!(b.motors.is_some_and(|(l, r, ..)| l < 0. && r < 0.));
            } else {
                assert!(b.stop_motors && b.motors.is_none());
                if seq == 1 {
                    assert_eq!(b.dock_failed_reason, Some("roll_sample_timeout"));
                }
            }
        }
        assert_eq!(c.stage, expected);
    }
}

#[test]
fn a_close_centered_plaque_keeps_visual_control_despite_gyro_drift() {
    for side in [-1., 1.] {
        let mut c = DockingController {
            active: true,
            stage: DockStage::Approaching,
            ..Default::default()
        };
        let mut m = SpatialMap::default();
        m.pose.yaw_rad = side * 170_f32.to_radians();
        let mut v = image(1, 100, 9.0 * side);
        let p = v.charger_pose_3d.as_mut().unwrap();
        p.forward_mm = 226.0;
        p.tz_mm = 226.0;
        p.tx_mm = 4.8 * side;
        v.charger_cx_norm = 0.09 * side;
        let t = TelemetryFrame::default();
        c.step(100, &t, &v, true, 0.2, None, &mut m);
        assert_eq!(c.stage, DockStage::Approaching);
        assert_eq!(c.align_maneuvers, 0);
    }
}

#[test]
fn saturated_unposed_cnn_crop_cannot_trigger_docking_or_freeze_scan() {
    let mut c = DockingController {
        active: true,
        stage: DockStage::Searching,
        search_dir: 1.0,
        ..Default::default()
    };
    let mut v = image(1, 650, 0.);
    v.charger_pose_3d = None;
    v.charger_dist_mm = 75.0;
    v.charger_glimpse = true;
    v.charger_cx_norm = -0.32;
    let a = step(&mut c, 650, &TelemetryFrame::default(), &v);
    assert_eq!(c.stage, DockStage::Searching);
    assert!(a.motors.is_some_and(|(l, r, ..)| l < 0.0 && r > 0.0));
}

#[test]
fn furniture_matches_cannot_authorize_an_unposed_close_approach() {
    for source in ["charger_cnn", "native_chevron", "visual_memory"] {
        for (range, yaw, accept) in [
            (83., 180_f32, false),
            (233., 180., false),
            (406., 0., false),
            (406., 180., true),
        ] {
            let mut c = DockingController {
                active: true,
                stage: DockStage::Searching,
                ..Default::default()
            };
            let mut map = SpatialMap::default();
            map.pose.x_mm = 240.;
            map.pose.yaw_rad = yaw.to_radians();
            let mut v = image(2, 500, 0.);
            v.charger_dist_mm = range;
            v.charger_source = source.into();
            v.charger_pose_3d = None;
            c.step(
                500,
                &TelemetryFrame::default(),
                &v,
                true,
                0.2,
                None,
                &mut map,
            );
            assert_eq!(c.stage == DockStage::Approaching, accept);
        }
    }
}

#[test]
fn ramp_twist_stops_reverse_with_both_encoders_running() {
    for (rear, angle, snag) in [
        ([119, 105], 12_f32, true),
        ([112, 132], -11., true),
        ([141, 239], 3., false),
        ([610, 581], 10., false),
    ] {
        let mut c = DockingController {
            active: true,
            stage: DockStage::BackingOntoDock,
            rev_anchor_enc: Some([0, 0]),
            ..Default::default()
        };
        let mut t = TelemetryFrame::default();
        t.cliffs[2..].copy_from_slice(&rear);
        t.encoders[0].pos = -30;
        t.encoders[1].pos = 70;
        let mut m = SpatialMap::default();
        m.pose.yaw_rad = angle.to_radians();
        let a = c.step(900, &t, &VisionOverlay::default(), true, 0.2, None, &mut m);
        assert_eq!(a.stop_motors, snag);
        assert_eq!(a.motors.is_none(), snag);
        assert_eq!(c.stage == DockStage::RetryPullout, snag);
        if snag {
            assert_eq!(c.retry_shift_dir, -angle.signum());
            t.prox.raw_range_mm = 80;
            t.prox.signal_rate_mcps = 4600;
            let b = step(&mut c, 1000, &t, &VisionOverlay::default());
            assert!(b.stop_motors && b.motors.is_none());
        }
    }
}

#[test]
fn relative_target_tracks_the_chassis_through_a_turn_without_world_coordinates() {
    use crate::map::Pose2D;
    let p = ChargerPose3D {
        forward_mm: 220.,
        tz_mm: 220.,
        tx_mm: 15.,
        lateral_mm: -15.,
        ..Default::default()
    };
    let pi = std::f32::consts::PI;
    for (x, y) in [(0., 0.), (500., -915.)] {
        let aim = TurnAim::from_plaque((x, y), pi, p, true).unwrap();
        let mut c = DockingController {
            stage: DockStage::Spinning180,
            turn_aim: Some(aim),
            spin_target_yaw: aim.outward_yaw(x, y).unwrap(),
            paired_turn: true,
            ..Default::default()
        };
        let mut pose = Pose2D { x_mm: x, y_mm: y, yaw_rad: pi };
        let a = c.relative_aim(pose).unwrap();
        assert_eq!(a.source, "paired");
        assert!(a.rail_midpoint && (a.forward_mm - 189.).abs() < 0.001);
        assert!((a.left_mm + 15.).abs() < 0.001);
        c.stage = DockStage::BackingOntoDock;
        pose.yaw_rad = c.spin_target_yaw;
        let b = c.relative_aim(pose).unwrap();
        assert!(b.forward_mm < -189. && b.left_mm.abs() < 0.001);
        assert!(b.turn_remaining_rad.abs() < 0.0001);
        pose.yaw_rad = 0.;
        let d = c.relative_aim(pose).unwrap();
        assert!((d.left_mm - 15.).abs() < 0.001);
        assert!((d.turn_remaining_rad + 15_f32.atan2(189.)).abs() < 0.0001);
        c.stage = DockStage::RetryPullout;
        assert!(c.relative_aim(pose).is_none());
        c.stage = DockStage::BackingOntoDock;
        pose.yaw_rad = f32::INFINITY;
        assert!(c.relative_aim(pose).is_none());
    }
}

#[test]
fn lens_offset_and_measured_pivot_motion_change_the_reverse_heading() {
    let p = ChargerPose3D {
        forward_mm: 220.,
        tz_mm: 220.,
        tx_mm: 15.,
        lateral_mm: -15.,
        ..Default::default()
    };
    let aim = TurnAim::from_plaque((100., 50.), std::f32::consts::PI, p, true).unwrap();
    assert!((aim.outward_yaw(100., 50.).unwrap() + 15_f32.atan2(189.)).abs() < 0.0001);
    assert!((aim.outward_yaw(100., 45.).unwrap() + 20_f32.atan2(189.)).abs() < 0.0001);
    assert!(aim.outward_yaw(100., 10.).is_none());
}

#[test]
fn require_two_independent_standoff_views_after_motion() {
    let mut c = DockingController {
        active: true,
        stage: DockStage::Approaching,
        observe_after_ms: 240,
        ..Default::default()
    };
    let mut map = SpatialMap::default();
    map.pose.yaw_rad = std::f32::consts::PI;
    for (now, seq, stamp, tx) in [
        (300, 1, 200, 0.),
        (400, 2, 310, 15.),
        (500, 2, 310, 15.),
        (600, 3, 520, 1.),
        (800, 4, 710, 1.),
    ] {
        let mut v = image(seq, stamp, 1.);
        let p = v.charger_pose_3d.as_mut().unwrap();
        p.tz_mm = 200.;
        p.tx_mm = tx;
        let a = c.step(
            now,
            &TelemetryFrame::default(),
            &v,
            true,
            0.2,
            None,
            &mut map,
        );
        assert!(a.stop_motors && a.motors.is_none());
        assert_eq!(c.stage == DockStage::Spinning180, now == 800);
    }
}

#[test]
fn spin_waits_for_two_fresh_quiet_packets_and_fails_closed_on_timeout() {
    let mut c = DockingController {
        active: true,
        stage: DockStage::Spinning180,
        ..Default::default()
    };
    let mut timeout = c.clone();
    timeout.spin_target_yaw = 0.20;
    let mut t = TelemetryFrame::default();
    let v = VisionOverlay::default();
    let a = step(&mut timeout, 6600, &t, &v);
    assert!(a.stop_motors && a.dock_failed_reason == Some("pivot_timeout"));
    t.imu.gyro_dps[0] = -21.;
    assert!(step(&mut c, 200, &t, &v).stop_motors);
    t.imu.gyro_dps[0] = 0.;
    t.seq = 1;
    t.timestamp_ms = 310;
    step(&mut c, 310, &t, &v);
    step(&mut c, 420, &t, &v);
    assert_eq!(c.stage, DockStage::Spinning180);
    t.seq = 2;
    t.timestamp_ms = 530;
    step(&mut c, 530, &t, &v);
    assert_eq!(c.stage, DockStage::BackingOntoDock);
}

#[test]
fn reverse_trim_only_learns_on_new_moving_floor_samples() {
    let mut c = DockingController {
        active: true,
        stage: DockStage::BackingOntoDock,
        spin_target_yaw: 0.065,
        rev_start_enc: Some([0, 0]),
        ..Default::default()
    };
    let mut t = TelemetryFrame::default();
    t.cliffs = [600; 4];
    t.encoders[0].pos = -100;
    t.encoders[1].pos = 100;
    let v = VisionOverlay::default();
    for i in 1..=15 {
        t.seq = i;
        t.encoders[0].pos -= 45;
        t.encoders[1].pos += 45;
        let a = step(&mut c, i as u64 * 100, &t, &v);
        let (l, r, ..) = a.motors.unwrap();
        assert!(l < r);
        let saved = c.rev_trim;
        assert!(saved > 0. && saved <= 0.062);
        step(&mut c, i as u64 * 100 + 2, &t, &v);
        assert_eq!(saved, c.rev_trim);
    }
    assert_eq!(c.rev_trim, 0.062);
    t.seq += 1;
    t.cliffs[2] = 125;
    c.spin_target_yaw = -0.04;
    step(&mut c, 1600, &t, &v);
    assert_eq!(c.rev_trim, 0.062);
}

#[test]
fn far_fitted_hit_cannot_overrule_near_tof_or_reacquire_far_on_retry() {
    for (range, retries) in [(135, 0), (810, 1)] {
        let mut c = DockingController {
            active: true,
            stage: DockStage::Searching,
            retries,
            ..Default::default()
        };
        let mut t = TelemetryFrame::default();
        t.prox.raw_range_mm = range;
        t.prox.signal_rate_mcps = 14000;
        let mut v = image(1, 500, -134.);
        v.charger_dist_mm = 912.;
        let p = v.charger_pose_3d.as_mut().unwrap();
        p.forward_mm = 902.;
        p.reproj_err_px = 0.2;
        let a = step(&mut c, 500, &t, &v);
        assert_eq!(c.stage, DockStage::Searching);
        assert!(a.motors.is_none_or(|(l, r, ..)| l + r <= 0.));
    }
}

#[test]
fn close_clearance_needs_new_views_and_stops_on_dark_rear() {
    let mut c = DockingController {
        active: true,
        stage: DockStage::Approaching,
        ..Default::default()
    };
    let mut t = TelemetryFrame::default();
    t.cliffs = [600; 4];
    t.prox.raw_range_mm = 109;
    t.prox.signal_rate_mcps = 6000;
    let mut v = image(1, 400, 4.);
    let p = v.charger_pose_3d.as_mut().unwrap();
    v.charger_dist_mm = 115.;
    p.forward_mm = 115.;
    p.dist_mm = 115.;
    p.tz_mm = 115.;
    assert!(step(&mut c, 400, &t, &v).stop_motors);
    assert!(step(&mut c, 500, &t, &v).stop_motors);
    assert!(c.clearance_start.is_none());
    v.frame_seq = 2;
    v.frame_ms = 600;
    assert!(step(&mut c, 600, &t, &v).stop_motors);
    v.frame_seq = 3;
    v.frame_ms = 700;
    assert!(step(&mut c, 700, &t, &v)
        .motors
        .is_some_and(|(l, r, _, _, ttl)| l < 0. && r < 0. && ttl <= 180));
    assert!(step(&mut c, 900, &t, &v).motors.is_none());
    t.cliffs[3] = 55;
    let a = step(&mut c, 1000, &t, &v);
    assert!(a.stop_motors && a.motors.is_none());
    assert_eq!(a.dock_failed_reason, Some("clearance_blocked"));
}

#[test]
fn stationary_head_probe_is_short_and_never_retriggers_while_scanning() {
    let mut c = DockingController::default();
    let mut map = SpatialMap::default();
    for (ms, angle, pulse) in [
        (100, -0.08, true),
        (200, -0.05, false),
        (720, 0.18, false),
        (800, -0.11, false),
    ] {
        let a = c.step(
            ms,
            &TelemetryFrame::default(),
            &VisionOverlay::default(),
            true,
            angle,
            None,
            &mut map,
        );
        assert_eq!(
            a.motors
                .is_some_and(|(_, _, _, h, ttl)| h > 0. && ttl == 65),
            pulse
        );
        if !pulse {
            assert!(a.motors.is_none_or(|(_, _, _, h, _)| h == 0.));
        }
    }
    assert_eq!(c.stage, DockStage::Searching);
}

#[test]
fn blocked_pullout_never_spins_on_rail() {
    let mut c = DockingController {
        active: true,
        stage: DockStage::RetryPullout,
        retries: 1,
        ..Default::default()
    };
    let mut t = TelemetryFrame::default();
    t.prox.raw_range_mm = 92;
    t.prox.signal_rate_mcps = 4100;
    let v = VisionOverlay::default();
    let a = step(&mut c, 50, &t, &v);
    assert!(a.stop_motors && a.motors.is_none());
    assert_eq!(c.stage, DockStage::RetryPullout);
    let b = step(&mut c, 900, &t, &v);
    assert!(b.stop_motors && b.motors.is_none());
    assert_eq!(b.dock_failed_reason, Some("pullout_blocked"));
}

#[test]
fn independent_stripe_corrects_subpixel_pose_only_for_matching_geometry() {
    use crate::tray_stripe::StripeEstimate;
    let mut m = SpatialMap::default();
    m.pose.yaw_rad = -171_f32.to_radians();
    let mut c = DockingController {
        active: true,
        stage: DockStage::Approaching,
        ..Default::default()
    };
    let mut v = image(1, 100, 0.3);
    let p = v.charger_pose_3d.as_mut().unwrap();
    p.tx_mm = 16.2;
    p.tz_mm = 222.7;
    p.dist_mm = 223.3;
    p.forward_mm = 223.3;
    p.normal_yaw_rad = -0.074;
    v.tray = Some(StripeEstimate {
        lateral_mm: 31.1,
        normal_yaw_rad: -0.201,
        lateral_half_widths: 1.94,
        vp_px: (194., 125.),
        inlier_rows: 24,
        span_ratio: 0.6,
        edge_rms_px: 0.36,
        contrast_gray: 48.,
        width_slope: 0.43,
        confidence: 0.97,
    });
    assert_eq!(tray_pose(&v).unwrap().lateral_mm, 31.1);
    let t = TelemetryFrame::default();
    let a = c.step(100, &t, &v, true, 0.2, None, &mut m);
    assert!(a.stop_motors && c.stage == DockStage::Approaching);
    c.step(200, &t, &v, true, 0.2, None, &mut m);
    assert_eq!(c.stage, DockStage::Approaching);
    v.frame_seq += 1;
    v.frame_ms = 355;
    let b = c.step(355, &t, &v, true, 0.2, None, &mut m);
    assert!(b.stop_motors && c.stage == DockStage::AlignCenterline);
    assert!(c.staging_source == StagingSource::Tray && c.align_goal_xy.1 < m.pose.y_mm);
    v.tray.as_mut().unwrap().normal_yaw_rad = 0.21;
    assert!(tray_pose(&v).is_none());
}

#[test]
fn stationary_head_leveling_adapts_before_search_with_no_pulses_while_driving() {
    for speed in [1.4_f32, 8.2, 0.0] {
        let mut controller = DockingController::default();
        let mut map = SpatialMap::default();
        let mut pitch = -0.35;
        let mut filtered = pitch;
        let mut found_at = None;
        let mut pulses = 0;
        for ms in (0..=6000).step_by(100) {
            filtered = 0.8 * filtered + 0.2 * pitch;
            let act = controller.step(
                ms,
                &TelemetryFrame::default(),
                &VisionOverlay::default(),
                true,
                filtered,
                None,
                &mut map,
            );
            if controller.stage == DockStage::Searching {
                found_at.get_or_insert(ms);
            }
            if let Some((l, r, _, h, ttl)) = act.motors {
                if h != 0.0 {
                    assert_eq!((l, r), (0.0, 0.0));
                    assert!(found_at.is_none());
                    assert!(ttl <= if speed == 1.4 { 90 } else { 65 });
                    pulses += 1;
                    pitch += h * speed * ttl as f32 / 1000.0;
                }
            }
        }
        assert!(found_at.is_some_and(|ms| ms <= 5300));
        if speed != 0.0 {
            assert!((pitch - 0.2).abs() < 0.15, "speed {speed}, pitch {pitch}");
        }
        if speed == 8.2 {
            assert_eq!(pulses, 2);
        }
    }
}

#[test]
fn reject_distant_side_on_furniture_fits_without_moving_towards_them() {
    for (dist, fwd, lat, cx) in [(354., 171., -310., 0.06), (517., 279., -435., 0.82)] {
        let mut c = DockingController {
            active: true,
            stage: DockStage::Searching,
            ..Default::default()
        };
        let mut v = image(1, 300, lat);
        v.charger_dist_mm = dist;
        v.charger_cx_norm = cx;
        let p = v.charger_pose_3d.as_mut().unwrap();
        p.dist_mm = dist;
        p.forward_mm = fwd;
        let a = step(&mut c, 300, &TelemetryFrame::default(), &v);
        assert!(a.motors.is_none_or(|(l, r, ..)| l + r <= 0.0));
        assert_eq!(c.stage, DockStage::Searching);
    }
}

#[test]
fn slipping_on_a_second_approach_cannot_drive_toward_the_plaque() {
    let mut c = DockingController {
        active: true,
        retries: 1,
        stage: DockStage::Approaching,
        ..Default::default()
    };
    let mut v = image(1, 300, 1.0);
    v.visual_slip = true;
    let a = step(&mut c, 300, &TelemetryFrame::default(), &v);
    assert!(a.stop_motors && a.motors.is_none());
    assert_eq!(c.stage, DockStage::Searching);
}

#[test]
fn agreeing_images_must_also_support_the_same_maneuver() {
    let mut views = StandoffViews::default();
    let mut p = ChargerPose3D {
        tx_mm: 10.,
        tz_mm: 200.,
        lateral_mm: 14.,
        ..Default::default()
    };
    for (seq, action, lat, ok) in [
        (1, Maneuver::PlaqueTurn, 14., false),
        (2, Maneuver::StripeTurn, 14., false),
        (3, Maneuver::Recenter, 24., false),
        (4, Maneuver::Recenter, 36., false),
        (5, Maneuver::Recenter, 32., true),
    ] {
        p.lateral_mm = lat;
        let v = image(seq, 200 * seq, lat);
        assert_eq!(views.accept(&v, p, action).is_some(), ok);
    }
}

#[test]
fn fitted_tray_at_real_standoffs_distinguishes_the_two_entries() {
    for (tx, tz, lat, phi, expected) in [
        (0.0, 218.0, 0.0, 0.0, DockStage::Spinning180),
        (32.0, 218.6, -12.5, -0.10, DockStage::AlignCenterline),
        (24.9, 178.2, 10.9, -0.20, DockStage::Spinning180),
    ] {
        let mut c = DockingController {
            active: true,
            stage: DockStage::Approaching,
            ..Default::default()
        };
        let mut m = SpatialMap::default();
        m.pose.yaw_rad = std::f32::consts::PI;
        for seq in [1, 2] {
            let mut v = image(seq, 200 * seq, 0.);
            let p = v.charger_pose_3d.as_mut().unwrap();
            p.tx_mm = tx;
            p.tz_mm = tz;
            p.dist_mm = tx.hypot(tz);
            p.forward_mm = tz;
            v.tray = Some(crate::tray_stripe::StripeEstimate {
                lateral_mm: lat,
                normal_yaw_rad: phi,
                lateral_half_widths: lat / 16.,
                vp_px: (180., 125.),
                inlier_rows: 24,
                span_ratio: 0.6,
                edge_rms_px: 0.36,
                contrast_gray: 48.,
                width_slope: 0.43,
                confidence: 0.85,
            });
            c.step(
                200 * seq,
                &TelemetryFrame::default(),
                &v,
                true,
                0.2,
                None,
                &mut m,
            );
            assert_eq!(
                c.stage,
                if seq == 1 {
                    DockStage::Approaching
                } else {
                    expected
                }
            );
        }
        if expected == DockStage::AlignCenterline {
            assert!(c.align_goal_xy.0 > 45. && c.align_goal_xy.1 > 0.);
        }
    }
}

#[test]
fn retry_search_rejects_outward_rays_after_encoder_slip() {
    use std::f32::consts::PI;
    for anchor in [0.02, -2.5, PI - 0.03] {
        for (relative, cx, accepted) in [
            (5_f32.to_radians(), -0.54, false),
            (58_f32.to_radians(), 0.43, false),
            (174_f32.to_radians(), 0.08, true),
            (112_f32.to_radians(), -0.48, true),
        ] {
            let mut c = DockingController {
                active: true,
                stage: DockStage::Searching,
                retries: 1,
                retry_anchor_yaw: anchor,
                ..Default::default()
            };
            let mut m = SpatialMap::default();
            m.pose.x_mm = -54.0;
            m.pose.yaw_rad = normalize_angle(anchor + relative);
            let mut v = image(1, 300, 35.);
            v.charger_dist_mm = 353.;
            v.charger_cx_norm = cx;
            let a = c.step(300, &TelemetryFrame::default(), &v, true, 0.2, None, &mut m);
            assert_eq!(c.stage == DockStage::Approaching, accepted);
            assert!(accepted || a.motors.is_none_or(|(l, r, ..)| l + r <= 0.0));
        }
    }
}

fn known_ramp(distance: f32, travel: f32, rear: [u16; 2]) -> (DockingController, TelemetryFrame) {
    let plaque = ChargerPose3D {
        tz_mm: distance,
        forward_mm: distance,
        ..Default::default()
    };
    let c = DockingController {
        active: true,
        stage: DockStage::BackingOntoDock,
        turn_aim: TurnAim::from_plaque((0., 0.), 0., plaque, true),
        last_seen_dist: distance,
        confirmed_tray: true,
        rev_start_enc: Some([0, 0]),
        ..Default::default()
    };
    let mut t = TelemetryFrame {
        seq: 9,
        timestamp_ms: 800,
        cliffs: [585, 800, rear[0], rear[1]],
        ..Default::default()
    };
    t.encoders[0].pos = -(travel / 0.1269) as i32;
    t.encoders[1].pos = -t.encoders[0].pos;
    t.imu.accel_g = [-0.98, 0.23, -0.04];
    (c, t)
}

#[test]
fn a_bump_at_either_lip_needs_two_stationary_packets_after_braking() {
    let v = VisionOverlay::default();
    for (distance, travel, rear) in [(188., 96., [257, 110]), (222., 171., [263, 82])] {
        let (mut c, mut t) = known_ramp(distance, travel, rear);
        if distance < 200. {
            t.cliffs[2..].copy_from_slice(&[656, 722]);
        }
        for ms in [800, 900, 1000, 1050, 1100] {
            if ms > 800 {
                t.cliffs[2..].copy_from_slice(&rear);
                t.imu.accel_g[1] = -0.03;
                t.seq += 1;
                t.timestamp_ms = ms;
            }
            let a = step(&mut c, ms, &t, &v);
            if ms < 1100 {
                assert!(a.stop_motors && a.motors.is_none());
                assert_eq!(a.dock_stage, Some("checking_roll"));
            } else {
                assert!(a.motors.is_some_and(|(l, r, ..)| l < 0. && r < 0.));
                assert!(c.checked_ramp_at.is_some());
                assert!(c.rev_max_mm <= distance + 8.);
            }
        }
        t.imu.accel_g[1] = 0.23;
        let b = step(&mut c, 1200, &t, &v);
        assert!(b.stop_motors && b.motors.is_none());
        assert_eq!(c.stage, DockStage::RetryPullout);
    }
}

#[test]
fn ambiguous_ramp_impact_must_never_resume_reverse() {
    for case in 0..15 {
        let (mut c, mut t) = known_ramp(222., 171., [263, 100]);
        let mut v = VisionOverlay::default();
        let a = step(&mut c, 800, &t, &v);
        assert!(a.stop_motors && a.motors.is_none());
        for ms in [1000, 1100, 1200, 1300] {
            t.seq += 1;
            t.timestamp_ms = ms;
            t.imu.accel_g[1] = 0.01;
            match case {
                0 => t.imu.accel_g[1] = 0.13,
                1 => t.imu.gyro_dps[1] = 18.,
                2 => t.imu.accel_g[0] = 0.,
                3 => t.cliffs[2] = 422,
                4 => t.cliff_gray_mask = 4,
                5 => t.encoders[0].pos -= 8,
                6 => c.spin_target_yaw = 0.12,
                7 => v.visual_slip = true,
                8 => c.turn_aim = None,
                9 => t.charger_volts = 1.3,
                10 => t.seq = 10,
                11 => t.timestamp_ms = 1000,
                12 => c.last_seen_dist = 305.,
                13 => c.confirmed_tray = false,
                _ => t.cliff_mask = 8,
            }
            let a = step(&mut c, ms, &t, &v);
            assert!(a.stop_motors && a.motors.is_none(), "case {case}, {ms}");
            if c.stage != DockStage::BackingOntoDock {
                break;
            }
        }
        assert_ne!(c.stage, DockStage::BackingOntoDock);
    }
}

#[test]
fn sustained_rail_tilt_requests_guarded_pullout_instead_of_waiting_for_level() {
    for roll in [-0.26, 0.26] {
        let (mut c, mut t) = known_ramp(220., 159., [145, 205]);
        t.imu.accel_g[1] = roll;
        let v = VisionOverlay::default();
        for ms in [800, 900, 1000] {
            t.timestamp_ms = ms;
            t.seq += 1;
            let a = step(&mut c, ms, &t, &v);
            assert!(a.stop_motors && a.motors.is_none());
            assert!(a.dock_failed_reason.is_none());
        }
        assert_eq!(c.stage, DockStage::RetryPullout);
        assert_eq!(c.retries, 1);
        t.prox.raw_range_mm = 98;
        t.prox.signal_rate_mcps = 5406;
        let a = step(&mut c, 1100, &t, &v);
        assert!(a.stop_motors && a.motors.is_none());
    }
}

#[test]
fn plaque_alone_cannot_authorize_a_reverse_restart_on_dark_ground() {
    let (mut c, t) = known_ramp(218., 142., [152, 134]);
    c.confirmed_tray = false;
    let a = step(&mut c, 800, &t, &VisionOverlay::default());
    assert!(a.stop_motors && a.motors.is_none());
    assert_eq!(c.stage, DockStage::RetryPullout);
}

#[test]
fn braked_upper_lip_rocks_onto_apron_before_the_stationary_check() {
    for distance in [219., 250.] {
        let (mut c, mut t) = known_ramp(distance, 171., [231, 148]);
        let v = VisionOverlay::default();
        t.cliffs = [368, 431, 231, 148];
        assert!(step(&mut c, 800, &t, &v).stop_motors);
        t.cliffs = [130, 228, 235, 140];
        t.imu.accel_g[1] = -0.47;
        t.imu.gyro_dps[1] = 24.;
        t.seq += 1;
        t.timestamp_ms = 900;
        let a = step(&mut c, 900, &t, &v);
        assert!(a.stop_motors && a.motors.is_none());
        if distance > 220. {
            assert_eq!(c.stage, DockStage::RetryPullout);
            continue;
        }
        assert_eq!(a.dock_stage, Some("checking_roll"));
        t.imu.accel_g[1] = 0.04;
        t.imu.gyro_dps[1] = 1.;
        for ms in [1000, 1100] {
            t.seq += 1;
            t.timestamp_ms = ms;
            let a = step(&mut c, ms, &t, &v);
            if ms == 1000 {
                assert!(a.stop_motors && a.motors.is_none());
            } else {
                assert!(a.motors.is_some_and(|(l, r, ..)| l < 0. && r < 0.));
            }
        }
    }
}

#[test]
fn continuous_search_only_while_facing_out_on_clear_floor_after_retry() {
    for (retry, tray, floor, yaw, visible, spin) in [
        (1, true, 640, 0.1, false, true),
        (0, true, 640, 0.1, false, false),
        (1, false, 640, 0.1, false, false),
        (1, true, 138, 0.1, false, false),
        (1, true, 640, 1.3, false, false),
        (1, true, 640, 0.1, true, false),
    ] {
        let mut c = DockingController {
            active: true,
            retries: retry,
            confirmed_tray: tray,
            stage: DockStage::Searching,
            ..Default::default()
        };
        let mut m = SpatialMap::default();
        m.pose.yaw_rad = yaw;
        let mut t = TelemetryFrame::default();
        t.cliffs = [640, 733, 672, floor];
        let mut v = VisionOverlay::default();
        v.charger_glimpse = visible;
        let a = c.step(200, &t, &v, true, 0.2, None, &mut m);
        assert_eq!(a.motors.is_some_and(|(l, r, ..)| l * r < 0.), spin);
    }
}

fn apron_brake() -> (DockingController, TelemetryFrame) {
    let (mut c, mut t) = known_ramp(223., 171., [96, 223]);
    let v = VisionOverlay::default();
    t.imu.accel_g[1] = 0.26;
    assert!(step(&mut c, 800, &t, &v).stop_motors);
    for (ms, roll, pitch_rate) in [(900, 0.41, 62.), (1000, -0.21, -42.)] {
        t.seq += 1;
        t.timestamp_ms = ms;
        t.imu.accel_g[1] = roll;
        t.imu.gyro_dps[1] = pitch_rate;
        t.cliffs = [417, 424, 132, 244];
        t.encoders[0].pos = -1403;
        t.encoders[1].pos = 1403;
        let a = step(&mut c, ms, &t, &v);
        assert!(a.stop_motors && a.motors.is_none());
    }
    assert!(c.seating.is_some());
    (c, t)
}

#[test]
fn late_rock_after_brake_waits_for_rest_then_seats_in_short_pulses() {
    let (mut c, mut t) = apron_brake();
    let v = VisionOverlay::default();
    for ms in (1100..=2600).step_by(100) {
        t.seq += 1;
        t.timestamp_ms = ms;
        t.imu.accel_g = [-0.98, -0.04, 0.02];
        t.imu.gyro_dps[1] = if ms < 1400 { 19. } else { 1. };
        let a = step(&mut c, ms, &t, &v);
        if [1600, 2100, 2600].contains(&ms) {
            assert_eq!(a.motors, Some((-0.475, -0.475, 0., 0., 100)));
            t.encoders[0].pos -= 50;
            t.encoders[1].pos += 50;
        } else {
            assert!(a.stop_motors && a.motors.is_none());
            assert!(a.dock_failed_reason.is_none());
        }
    }
    t.on_charger = true;
    t.charger_volts = 5.;
    t.seq += 1;
    t.timestamp_ms = 2700;
    let a = step(&mut c, 2700, &t, &v);
    assert!(a.stop_motors && a.motors.is_none() && a.docked_success_ms.is_none());
}

#[test]
fn settling_on_tray_never_retries_bad_or_stationary_wheels() {
    for case in 0..11 {
        let (mut c, mut t) = apron_brake();
        let mut v = VisionOverlay::default();
        let mut failed = false;
        for ms in (1100..=3200).step_by(100) {
            t.seq += 1;
            t.timestamp_ms = ms;
            t.imu.accel_g = [-0.98, -0.04, 0.02];
            t.imu.gyro_dps[1] = 1.;
            match case {
                0 => t.safety_trip = SafetyTrip::Stall,
                1 => t.cliffs[2] = 385,
                2 => t.cliffs[3] = 72,
                3 => t.cliff_gray_mask = 1,
                4 => t.imu.accel_g[1] = 0.21,
                5 => v.visual_slip = true,
                6 => t.charger_volts = 1.4,
                7 => t.encoders[1].pos += 18,
                8 => t.timestamp_ms = 1000,
                9 => t.imu.gyro_dps[1] = 21.,
                _ => {}
            }
            let a = step(&mut c, ms, &t, &v);
            if let Some((l, r, ..)) = a.motors {
                assert!(case == 10 && ms == 1500 && l < 0. && r < 0.);
            }
            if a.dock_failed_reason.is_some() {
                assert!(a.stop_motors && a.motors.is_none());
                failed = true;
                break;
            }
        }
        assert!(failed, "case {case}");
    }
}

#[test]
fn distinct_second_lip_after_lower_ramp_check_requires_new_level_readings() {
    for case in 0..15 {
        let (mut c, mut t) = known_ramp(223., 115., [233, 102]);
        let mut v = VisionOverlay::default();
        for ms in [800, 900, 1000, 1100] {
            if ms > 800 {
                t.imu.accel_g[1] = -0.03;
                t.seq += 1;
                t.timestamp_ms = ms;
            }
            let a = step(&mut c, ms, &t, &v);
            assert_eq!(a.motors.is_some(), ms == 1100);
        }
        assert!(c.checked_ramp_at.is_some());
        t.seq += 8;
        t.timestamp_ms = 1900;
        t.encoders[0].pos = -1418;
        t.encoders[1].pos = 1418;
        t.cliffs = [596, 788, 235, 83];
        t.imu.accel_g[1] = -0.28;
        match case {
            0 | 1 => (),
            2 => t.encoders[1].pos = 906,
            3 => t.timestamp_ms = 3900,
            4 => t.timestamp_ms = 1100,
            5 => t.cliffs[2] = 416,
            6 => t.cliff_mask = 4,
            7 => t.cliff_gray_mask = 8,
            8 => t.imu.accel_g[1] = -0.44,
            9 => v.visual_slip = true,
            10 => t.encoders[0].pos = 1418,
            11 => t.charger_volts = 1.5,
            12 => t.encoders[0].pos += 80,
            13 => c.last_seen_dist = 260.,
            _ => c.confirmed_tray = false,
        }
        let a = step(&mut c, 1900, &t, &v);
        assert!(a.stop_motors && a.motors.is_none(), "case {case}");
        if case > 1 {
            assert!(c.seating.is_none(), "case {case}");
            continue;
        }
        assert_eq!(a.dock_stage, Some("settling_apron"));
        t.cliffs = [380, 440, 198, 170];
        for ms in [2000, 2100, 2200, 2300, 2400] {
            t.seq += 1;
            t.timestamp_ms = ms;
            t.imu.accel_g[1] = if case == 0 { 0.03 } else { 0.19 };
            t.imu.gyro_dps[1] = if ms == 2000 { 40. } else { 0. };
            let b = step(&mut c, ms, &t, &v);
            if ms == 2400 && case == 0 {
                assert_eq!(b.motors, Some((-0.475, -0.475, 0., 0., 100)));
            } else {
                assert!(b.stop_motors && b.motors.is_none());
                if b.dock_failed_reason.is_some() {
                    assert_eq!(
                        (case, ms, b.dock_failed_reason),
                        (1, 2300, Some("apron_limit"))
                    );
                    break;
                }
            }
        }
    }
}

#[test]
fn a_measured_plate_gets_a_tighter_target_than_the_saved_axis() {
    for (yaw_error, source) in [(0., StagingSource::Plate), (0.31, StagingSource::Axis)] {
        let mut m = SpatialMap::default();
        m.pose.yaw_rad = std::f32::consts::PI + yaw_error;
        let mut c = DockingController {
            active: true,
            stage: DockStage::Approaching,
            ..Default::default()
        };
        let t = TelemetryFrame::default();
        for seq in [1, 2] {
            let mut v = image(seq, 200 * seq, 46.);
            let p = v.charger_pose_3d.as_mut().unwrap();
            p.tz_mm = 200.;
            p.normal_yaw_rad = 0.23;
            let a = c.step(200 * seq, &t, &v, true, 0.2, None, &mut m);
            if c.stage == DockStage::AlignCenterline {
                assert!(a.stop_motors && a.motors.is_none());
                break;
            }
        }
        assert_eq!(c.stage, DockStage::AlignCenterline);
        assert_eq!(c.staging_source, source);
        c.align_goal_xy = (20., 0.);
        let a = step(&mut c, 500, &t, &VisionOverlay::default());
        let coarse = source == StagingSource::Axis;
        assert_eq!(a.stop_motors, coarse);
        assert_eq!(c.align_turning_to_charger, coarse);
        assert_eq!(a.motors.is_some(), !coarse);
        if !coarse {
            c.align_goal_xy = (12., 0.);
            let b = step(&mut c, 600, &t, &VisionOverlay::default());
            assert!(b.stop_motors && b.motors.is_none() && c.align_turning_to_charger);
        }
    }
}

#[test]
fn interrupting_a_slide_brakes_before_searching() {
    for (ms, slipped) in [(7501, false), (200, true)] {
        let mut c = DockingController {
            active: true,
            stage: DockStage::AlignCenterline,
            staging_source: StagingSource::Plate,
            align_goal_xy: (50., 0.),
            ..Default::default()
        };
        let v = VisionOverlay {
            visual_slip: slipped,
            ..Default::default()
        };
        let a = step(&mut c, ms, &TelemetryFrame::default(), &v);
        assert!(a.stop_motors && a.motors.is_none());
        assert_eq!(c.stage, DockStage::Searching);
        assert!(!c.visually_staged);
    }
}

#[test]
fn measured_alignment_is_not_undone_by_a_drifted_axis_on_reacquisition() {
    use StagingSource::*;
    for (source, slipped) in [(Tray, false), (Tray, true), (Plate, false), (Plate, true), (Axis, false)] {
        let mut m = SpatialMap::default();
        m.pose.yaw_rad = 2.90;
        let mut c = DockingController {
            active: true,
            stage: DockStage::AlignCenterline,
            staging_source: source,
            align_turning_to_charger: true,
            align_charger_xy: (-260., 64.),
            align_maneuvers: 1,
            ..Default::default()
        };
        let t = TelemetryFrame::default();
        let mut v = VisionOverlay {
            visual_slip: slipped,
            ..Default::default()
        };
        c.step(100, &t, &v, true, 0.2, None, &mut m);
        assert_eq!(c.stage, DockStage::Searching);
        let completed = source != Axis && !slipped;
        assert_eq!(c.visually_staged, completed);
        v = image(2, 300, 8.);
        v.charger_pose_3d.as_mut().unwrap().forward_mm = 280.;
        v.charger_dist_mm = 280.;
        c.step(300, &t, &v, true, 0.2, None, &mut m);
        assert_eq!(c.stage, DockStage::Approaching);
        v.frame_seq += 1;
        v.frame_ms = 500;
        c.step(500, &t, &v, true, 0.2, None, &mut m);
        assert_eq!(c.stage == DockStage::AlignCenterline, !completed);
        assert_eq!(c.align_maneuvers, if completed { 1 } else { 2 });
    }
}

// A range reading on the pitched charger ramp is ambiguous. These fixtures
// move the head independently of the body and use the signed tread encoders.
fn floor_echo() -> (DockingController, TelemetryFrame) {
    let (mut c, mut t) = known_ramp(200., 150., [335, 96]);
    let mut flat = t.clone();
    flat.cliffs = [580, 791, 642, 712];
    flat.encoders[3].pos = -100;
    flat.imu.accel_g = [-1., 0., 0.];
    for ms in [100, 200, 300] {
        flat.timestamp_ms = ms;
        flat.seq += 1;
        c.level_floor.observe(&flat);
    }
    t.imu.accel_g[1] = -0.45;
    let a = step(&mut c, 800, &t, &VisionOverlay::default());
    assert!(a.stop_motors && a.motors.is_none());
    assert_eq!(c.stage, DockStage::RetryPullout);
    // Raw pitch is zero again, but moving the head up by 90 ticks
    // while the chassis went down means the nose points down by 11 deg.
    t.imu.accel_g = [-1., 0., 0.];
    t.encoders[3].pos = -10;
    t.prox.raw_range_mm = 93;
    t.prox.signal_rate_mcps = 6000;
    t.prox.spad_count = 183;
    (c, t)
}

fn echo_tick(c: &mut DockingController, t: &mut TelemetryFrame, ms: u64) -> NavAction {
    t.seq += 1;
    t.timestamp_ms = ms;
    step(c, ms, t, &VisionOverlay::default())
}

fn first_exit_pulse() -> (DockingController, TelemetryFrame) {
    let (mut c, mut t) = floor_echo();
    for ms in (900..=1200).step_by(100) {
        let a = echo_tick(&mut c, &mut t, ms);
        assert!(a.stop_motors && a.motors.is_none(), "{ms}");
    }
    let a = echo_tick(&mut c, &mut t, 1300);
    assert_eq!(a.motors, Some((0.43, 0.43, 0., 0., 165)));
    let a = echo_tick(&mut c, &mut t, 1400);
    assert!(a.motors.is_none() && !a.stop_motors);
    (c, t)
}

#[test]
fn advancing_away_from_ramp_takes_two_stable_samples_then_resumes_straight() {
    for weak in [true, false] {
        let (mut c, mut t) = first_exit_pulse();
        t.encoders[0].pos += 78;
        t.encoders[1].pos -= 78;
        t.prox.raw_range_mm = if weak { 98 } else { 122 };
        t.prox.signal_rate_mcps = if weak { 1950 } else { 3500 };
        for ms in [1500, 1600, 1700] {
            let a = echo_tick(&mut c, &mut t, ms);
            assert!(a.stop_motors && a.motors.is_none() && a.dock_failed_reason.is_none());
        }
        // Wall clock is in the steering phase. Actual drive time is still
        // below 550 ms, including the 165 ms pulse.
        let a = echo_tick(&mut c, &mut t, 1800);
        assert_eq!(a.dock_stage, Some("retry_pullout"));
        assert!(a.motors.is_some_and(|(l, r, ..)| l == r && l == 0.5));
        t.prox.raw_range_mm = 93;
        t.prox.signal_rate_mcps = 6000;
        for ms in (1900..=2700).step_by(100) {
            let a = echo_tick(&mut c, &mut t, ms);
            assert!(a.stop_motors && a.motors.is_none());
            assert_eq!(a.dock_failed_reason.is_some(), ms == 2700);
        }
    }
}

#[test]
fn ramp_exit_never_probes_a_flat_floor_stale_packet_or_unsafe_chassis() {
    for case in 0..20 {
        let (mut c, mut t) = floor_echo();
        let mut v = VisionOverlay::default();
        for ms in (900..=1700).step_by(100) {
            t.seq += 1;
            t.timestamp_ms = ms;
            match case {
                0 => t.encoders[3].pos = -100, // genuine obstacle on the level
                1 => t.cliffs[0] = 251,
                2 => t.cliffs[2..].copy_from_slice(&[450, 421]),
                3 => t.cliff_gray_mask = 1,
                4 => t.prox.spad_count = 43,
                5 => t.prox.signal_rate_mcps = 11800,
                6 => t.prox.raw_range_mm = 79,
                7 => t.imu.accel_g[1] = 0.13,
                8 => t.seq = 120,
                9 => t.timestamp_ms = 1401,
                10 => c.level_floor = Default::default(),
                11 => t.timestamp_ms += 13_000,
                12 => v.visual_slip = true,
                13 => t.cliff_mask = 2,
                14 => t.button_pressed = true,
                15 => c.retry_anchor_yaw = 0.17,
                16 => t.encoders[0].pos += 4,
                17 => t.battery_flags = 0x20,
                18 => t.safety_trip = SafetyTrip::Stall,
                _ if ms == 900 => c.pullout = lip::Pullout::new(false),
                _ => (),
            }
            let a = step(&mut c, ms, &t, &v);
            assert!(a.stop_motors && a.motors.is_none(), "case {case} t={ms}");
            if a.dock_failed_reason.is_some() {
                assert_eq!(a.dock_failed_reason, Some("pullout_blocked"));
                break;
            }
        }
        assert!(!c.active, "case {case}");
    }
}

#[test]
fn no_second_probe_after_a_closing_obstacle_stall_sensor_loss_or_plateau() {
    for case in 0..13 {
        let (mut c, mut t) = first_exit_pulse();
        t.encoders[0].pos += 80;
        t.encoders[1].pos -= 80;
        match case {
            0 => t.prox.raw_range_mm = 83,
            1 => t.prox.signal_rate_mcps = 7399,
            2 => t.prox.raw_range_mm = 0,
            3 => t.prox.signal_rate_mcps = 0,
            4 => t.imu.accel_g[1] = 0.33,
            5 => t.cliff_mask = 1,
            6 => t.cliff_gray_mask = 1,
            7 => t.encoders[0].pos -= 80,
            8 => {
                t.encoders[0].pos -= 80;
                t.encoders[1].pos += 80;
            }
            9 => t.encoders[1].pos -= 100,
            10 => c.retry_anchor_yaw = 0.1,
            11 => t.battery_flags = 8,
            _ => (), // 10 mm of motion with unchanged pitch, distance and signal
        }
        for ms in (1500..=2100).step_by(100) {
            let a = echo_tick(&mut c, &mut t, ms);
            assert!(a.stop_motors && a.motors.is_none(), "case {case} t={ms}");
            if a.dock_failed_reason.is_some() {
                assert_eq!(a.dock_failed_reason, Some("pullout_blocked"));
                break;
            }
        }
        assert!(!c.active, "case {case}");
    }
}

#[test]
fn improving_floor_echo_cannot_renew_forever() {
    let (mut c, mut t) = first_exit_pulse();
    for (i, signal) in [4900, 4000, 3300].into_iter().enumerate() {
        t.prox.signal_rate_mcps = signal;
        t.encoders[0].pos += 70;
        t.encoders[1].pos -= 70;
        for delta in [200, 300, 400] {
            let a = echo_tick(&mut c, &mut t, 1300 + 400 * i as u64 + delta);
            if delta < 400 {
                assert!(a.stop_motors && a.motors.is_none());
            } else if i < 2 {
                assert_eq!(a.motors, Some((0.43, 0.43, 0., 0., 165)));
            } else {
                assert!(a.stop_motors && a.motors.is_none());
                assert_eq!(a.dock_failed_reason, Some("pullout_blocked"));
            }
        }
    }
}

#[test]
fn cumulative_forward_limit_reserves_a_full_next_pulse() {
    let (mut c, mut t) = first_exit_pulse();
    // Each pulse advances ~14 mm. Two fit, a third might exceed 40 mm.
    for (i, signal) in [4900, 4000].into_iter().enumerate() {
        t.prox.signal_rate_mcps = signal;
        t.encoders[0].pos += 110;
        t.encoders[1].pos -= 110;
        for delta in [200, 300, 400] {
            let a = echo_tick(&mut c, &mut t, 1300 + 400 * i as u64 + delta);
            if delta < 400 {
                assert!(a.stop_motors && a.motors.is_none());
            } else if i == 0 {
                assert_eq!(a.motors, Some((0.43, 0.43, 0., 0., 165)));
            } else {
                assert!(a.stop_motors && a.motors.is_none());
                assert_eq!(a.dock_failed_reason, Some("pullout_blocked"));
            }
        }
    }
}

#[test]
fn loss_of_return_is_not_clearance_after_a_close_reading() {
    let (mut c, mut t) = floor_echo();
    assert!(echo_tick(&mut c, &mut t, 900).stop_motors);
    t.prox.raw_range_mm = 0;
    let a = echo_tick(&mut c, &mut t, 1000);
    assert!(a.stop_motors && a.motors.is_none());
    assert_eq!(a.dock_failed_reason, Some("pullout_blocked"));
}

#[test]
fn a_decoded_id_without_a_close_pose_never_authorizes_a_pivot() {
    let mut c = DockingController {
        active: true,
        stage: DockStage::Approaching,
        ..Default::default()
    };
    let mut m = SpatialMap::default();
    m.pose.yaw_rad = std::f32::consts::PI;
    let mut v = image(1, 100, 0.);
    v.charger_source = "apriltag".into();
    // A previous code path could turn into an alignment maneuver
    // before checking the ID-only sighting.
    m.pose.yaw_rad -= 0.29;
    v.charger_pose_3d = None;
    for ms in (100..=1500).step_by(100) {
        v.frame_ms = ms;
        v.frame_seq += 1;
        let a = c.step(ms, &TelemetryFrame::default(), &v, true, 0.2, None, &mut m);
        assert!(a.stop_motors && a.motors.is_none());
        assert_ne!(c.stage, DockStage::Spinning180);
        if let Some(why) = a.dock_failed_reason {
            assert_eq!(why, "tag_pose_missing");
            return;
        }
    }
    panic!("missing pose must time out");
}

#[test]
fn a_fitted_tag_locks_the_attempt_and_requires_two_matching_tag_frames() {
    let mut c = DockingController {
        active: true,
        stage: DockStage::Approaching,
        ..Default::default()
    };
    let t = TelemetryFrame::default();
    let mut m = SpatialMap::default();
    m.pose.yaw_rad = std::f32::consts::PI;
    for (seq, src) in [(1, "charger_cnn"), (2, "apriltag"), (3, "native_chevron"),
                       (4, "charger_cnn"), (5, "apriltag"), (6, "apriltag")] {
        let ms = seq * 200;
        let mut v = image(seq, ms, 0.);
        v.charger_pose_3d.as_mut().unwrap().tz_mm = 200.;
        v.charger_source = src.into();
        if src == "apriltag" {
            v.detected_tags.push(crate::state::DetectedTagUi {
                id: 0, bit_errors: 0, paired: true, exposures: 1, contrast_recovered: false,
                cx_norm: 0., cy_norm: -0.2, dist_mm: 220., quad: None,
            });
        }
        let a = c.step(ms, &t, &v, true, 0.2, None, &mut m);
        assert_eq!(c.requires_tag(), seq >= 2);
        if seq < 6 {
            assert_eq!(c.stage, DockStage::Approaching, "frame {seq}");
            assert!(a.motors.is_none_or(|(l, r, ..)| l == 0. && r == 0.));
        } else {
            assert_eq!(c.stage, DockStage::Spinning180);
        }
    }
    c.reset();
    assert!(!c.requires_tag());
}

#[test]
fn hard_floor_shock_needs_clear_ir_and_two_independent_stationary_packets() {
    for case in 0..9 {
        let (mut c, mut t) = known_ramp(220., 17., [643, 706]);
        t.cliffs = [672, 806, 643, 706];
        t.imu.accel_g[1] = -0.43;
        match case {
            1 => t.cliffs[0] = 170,
            2 => t.cliffs[3] = 129,
            3 => c.spin_target_yaw = 0.10,
            4 => t.imu.accel_g[1] = 0.55,
            8 => {
                t.prox.raw_range_mm = 93;
                t.prox.signal_rate_mcps = 6000;
                t.prox.spad_count = 183;
            },
            _ => {}
        }
        for ms in [800, 900, 1000, 1100, 1200, 1300] {
            if ms == 900 {
                t.imu.accel_g[1] = 0.46;
            } else if ms >= 1000 {
                t.imu.accel_g[1] = if case == 5 { 0.18 } else { 0.02 };
            }
            if case == 6 {
                t.encoders[1].pos += 4;
            }
            if case != 7 || ms <= 1000 {
                t.timestamp_ms = ms;
                t.seq += 1;
            }
            let a = step(&mut c, ms, &t, &VisionOverlay::default());
            if case == 0 && ms == 1100 {
                assert!(a.motors.is_some_and(|(l, r, ..)| l < 0. && r < 0.));
                break;
            }
            assert!(a.stop_motors && a.motors.is_none(), "case {case} at {ms}");
            if c.stage != DockStage::BackingOntoDock {
                assert_ne!(case, 0);
                break;
            }
        }
        assert_eq!(c.stage == DockStage::BackingOntoDock, case == 0);
    }
}

mod paired;

#[test]
fn an_axis_rejection_before_staging_cannot_expire_a_new_paired_check() {
    for case in ["fresh", "old", "unpaired", "times_out"] {
        let mut c = DockingController {
            active: true,
            stage: DockStage::Searching,
            stage_since_ms: 3000,
            rejected_since: Some(1100),
            tagged: true,
            ..Default::default()
        };
        let t = TelemetryFrame::default();
        let mut m = SpatialMap::default();
        m.pose.yaw_rad = std::f32::consts::PI;
        let mut v = image(42, if case == "old" { 2900 } else { 3100 }, 0.);
        v.charger_pose_3d.as_mut().unwrap().tz_mm = 200.;
        v.charger_source = "apriltag".into();
        v.detected_tags.push(crate::state::DetectedTagUi {
            id: 0, bit_errors: 0, paired: case != "unpaired", exposures: 1, contrast_recovered: false,
            cx_norm: 0., cy_norm: -0.2, dist_mm: 220., quad: None,
        });
        let step = |c: &mut DockingController, m: &mut SpatialMap, ms, view: &VisionOverlay| {
            c.step(ms, &t, view, true, 0.2, None, m)
        };
        let lock = step(&mut c, &mut m, 3200, &v);
        assert!(lock.stop_motors && lock.motors.is_none());
        assert_eq!(c.stage, DockStage::Approaching);
        let blank = VisionOverlay::default();
        let lost = step(&mut c, &mut m, 3400, &blank);
        assert!(lost.stop_motors && lost.motors.is_none());
        if matches!(case, "old" | "unpaired") {
            assert_eq!(lost.dock_failed_reason, Some("tag_pose_missing"));
            continue;
        }
        assert!(lost.dock_failed_reason.is_none());
        if case == "times_out" {
            for ms in [3500, 4000, 4400, 4500] {
                let a = step(&mut c, &mut m, ms, &blank);
                assert!(a.stop_motors && a.motors.is_none());
                assert_eq!(a.dock_failed_reason, (ms > 4400).then_some("tag_pose_missing"));
            }
        } else {
            for seq in [43, 43, 44] {
                v.frame_ms = 3500 + (seq - 43) * 200;
                v.frame_seq = seq;
                let a = step(&mut c, &mut m, v.frame_ms + 25, &v);
                assert!(a.stop_motors && a.motors.is_none());
                assert_eq!(c.stage, if seq == 43 { DockStage::Approaching } else { DockStage::Spinning180 });
            }
        }
    }
}

#[test]
fn exposure_retry_requires_a_close_stopped_marked_approach_and_expires() {
    let t = TelemetryFrame::default();
    for (marked, range, paired, retry) in [
        (false, 200., false, false), (true, 400., false, false),
        (true, 200., true, false), (true, 200., false, true),
    ] {
        let mut c = DockingController {
            active: true, stage: DockStage::Approaching, ..Default::default()
        };
        let mut map = SpatialMap::default();
        map.pose.yaw_rad = std::f32::consts::PI;
        if marked { c.require_printed_id(); }
        let mut v = image(1, 1000, 0.);
        v.charger_source = "apriltag".into();
        v.charger_dist_mm = range;
        v.charger_pose_3d.as_mut().unwrap().tz_mm = range;
        v.detected_tags.push(crate::state::DetectedTagUi {
            id: 0, bit_errors: 0, paired, exposures: 1, contrast_recovered: false,
            cx_norm: 0., cy_norm: -0.2, dist_mm: range, quad: None,
        });
        let a = c.step(1000, &t, &v, true, 0.2, None, &mut map);
        if retry { assert!(a.stop_motors && a.motors.is_none()); }
        assert!(!c.check_dim_plate(1299));
        assert_eq!(c.check_dim_plate(1300), retry);
        assert!(!c.check_dim_plate(2201));
        c.stage = DockStage::Searching;
        assert!(!c.check_dim_plate(1400));
        c.stage = DockStage::Approaching;
        c.observe_after_ms = 1150;
        assert!(!c.check_dim_plate(1400));
        c.reset();
        assert!(!c.check_dim_plate(1450));
    }
}

#[test]
fn a_marked_survey_rejects_lookalikes_before_the_first_tag_and_after_loss() {
    let mut m = SpatialMap::default();
    m.pose.yaw_rad = std::f32::consts::PI;
    let t = TelemetryFrame::default();
    for (source, id, bit_errors, acquire) in [
        ("charger_cnn", Some(0), 0, false),
        ("native_chevron", None, 0, false),
        ("visual_memory", None, 0, false),
        ("apriltag", None, 0, false),
        ("apriltag", Some(3), 0, false),
        ("apriltag", Some(0), 2, false),
        ("apriltag", Some(0), 1, true),
        ("apriltag", Some(0), 0, true),
    ] {
        let mut c = DockingController {
            active: true, stage: DockStage::Searching, ..Default::default()
        };
        c.require_printed_id();
        let mut v = image(41, 1000, 0.);
        v.charger_source = source.into();
        if let Some(id) = id {
            v.detected_tags.push(crate::state::DetectedTagUi {
                id, bit_errors, paired: false, exposures: 1, contrast_recovered: false,
                cx_norm: 0., cy_norm: -0.2, dist_mm: 220., quad: None,
            });
        }
        let a = c.step(1000, &t, &v, true, 0.2, None, &mut m);
        assert!(c.requires_tag());
        assert_eq!(c.tagged, acquire, "{source} {id:?} {bit_errors}");
        if acquire {
            assert!(a.stop_motors);
            assert_eq!(c.stage, DockStage::Approaching);
            let other = image(42, 1100, 0.);
            let lost = c.step(1100, &t, &other, true, 0.2, None, &mut m);
            assert!(lost.stop_motors && lost.motors.is_none());
            assert!(c.requires_tag());
        } else {
            assert_eq!(c.stage, DockStage::Searching);
            assert!(a.motors.is_none_or(|(l, r, ..)| (l+r).abs() < 0.001));
        }
    }
}

#[test]
fn a_marked_search_stops_without_relocating_and_resets_the_next_attempt() {
    let mut c = DockingController {
        active: true, stage: DockStage::Searching, ..Default::default()
    };
    c.require_printed_id();
    let t = TelemetryFrame::default();
    let a = step(&mut c, 23_000, &t, &image(41, 23_000, 0.));
    assert!(a.stop_motors && a.motors.is_none());
    assert_eq!(a.next_mode, Some(AutonomyMode::Idle));
    assert_eq!(a.dock_failed_reason, Some("dock_tag_not_found"));
    assert!(!c.requires_tag() && !c.active);
    assert!(step(&mut c, 24_000, &t, &VisionOverlay::default()).dock_started);
    assert!(!c.requires_tag());
}

#[test]
fn body_stop_interrupts_detour_and_latches_through_the_first_clear_packet() {
    for trip in [SafetyTrip::Stall, SafetyTrip::Cliff] {
        let mut c = HomingController::default();
        let mut map = SpatialMap::default();
        map.pose.x_mm = 1200.;
        map.pose.yaw_rad = std::f32::consts::PI;
        let mut path = VecDeque::from([(460., 0.)]);
        let mut packet = TelemetryFrame::default();
        let vis = VisionOverlay::default();
        let mut tick = |c: &mut HomingController, now, t: &TelemetryFrame| {
            c.step(now, AutonomyMode::ReturningHome, t, &vis, true, &mut map, &mut path)
        };
        assert!(tick(&mut c, 0, &packet).motors.is_some());
        c.detour_until_ms = Some(500);
        packet.safety_trip = trip;
        let halt = tick(&mut c, 50, &packet);
        assert!(halt.stop_motors && halt.motors.is_none() && c.detour_until_ms.is_none());
        packet.safety_trip = SafetyTrip::None;
        let held = tick(&mut c, 49 + NAV_BLOCKED_REPLAN_MS, &packet);
        assert!(held.stop_motors && held.motors.is_none());
        let retry = tick(&mut c, 50 + NAV_BLOCKED_REPLAN_MS, &packet);
        assert!(retry.motors.is_none() && retry.log.is_some());
        assert_eq!(c.replans, 1);
        let (l, r, ..) = tick(&mut c, 150 + NAV_BLOCKED_REPLAN_MS, &packet).motors.unwrap();
        assert_eq!(l, -r);
    }
}

#[test]
fn sustained_relative_slowdown_brakes_only_during_returning_home() {
    for mode in [AutonomyMode::ReturningHome, AutonomyMode::Navigating] {
        let mut c = HomingController::default();
        let mut m = SpatialMap::default();
        m.pose.x_mm = 1250.;
        m.pose.yaw_rad = std::f32::consts::PI;
        let mut path = VecDeque::from([(460., 0.)]);
        let mut t = TelemetryFrame::default();
        let v = VisionOverlay::default();
        for i in 0..=8 {
            let ticks = if i <= 4 { 45 } else { 28 };
            t.timestamp_ms = 100 * i;
            t.encoders[0].pos += ticks;
            t.encoders[1].pos -= ticks;
            let a = c.step(t.timestamp_ms, mode, &t, &v, true, &mut m, &mut path);
            assert_eq!(a.tread_slowdown, i == 8 && mode == AutonomyMode::ReturningHome);
            if a.tread_slowdown {
                assert!(a.stop_motors && a.motors.is_none() && a.log.is_some());
                assert!(c.brake_until_ms > t.timestamp_ms);
            } else {
                assert!(a.motors.is_some() && !a.stop_motors);
            }
        }
        assert!(m.hazards.is_empty());
    }
}

#[test]
fn one_optical_slip_brakes_without_committing_to_a_detour() {
    let mut c = HomingController::default();
    let mut map = SpatialMap::default();
    map.pose.x_mm = 950.;
    map.pose.yaw_rad = std::f32::consts::PI;
    let mut path = VecDeque::from([(460., 0.)]);
    let t = TelemetryFrame::default();
    let mut v = VisionOverlay::default();
    v.visual_slip = true;
    let a = c.step(0, AutonomyMode::ReturningHome, &t, &v, true, &mut map, &mut path);
    assert!(a.stop_motors && a.motors.is_none());
    v.visual_slip = false;
    let b = c.step(250, AutonomyMode::ReturningHome, &t, &v, true, &mut map, &mut path);
    let (l, r, ..) = b.motors.unwrap();
    assert!(l > 0. && r > 0.);
    assert_eq!(c.replans, 0);
}

#[test]
fn sidestep_cannot_drive_over_a_virtual_barrier_or_a_recent_range_hit() {
    for barrier in [true, false] {
        let mut c = HomingController::default();
        let mut map = SpatialMap::default();
        map.pose.x_mm = 1200.;
        map.pose.yaw_rad = std::f32::consts::PI;
        let mut path = VecDeque::from([(460., 0.)]);
        let mut t = TelemetryFrame::default();
        let v = VisionOverlay::default();
        if barrier {
            map.add_keepout_line("edge".into(), 1070., -100., 1070., 100., 80., false);
        } else {
            t.prox.raw_range_mm = 101;
            t.prox.signal_rate_mcps = 4000;
        }
        let a = c.step(0, AutonomyMode::ReturningHome, &t, &v, true, &mut map, &mut path);
        assert!(a.stop_motors && a.motors.is_none());
        c.detour_until_ms = Some(550);
        c.detour_dir = 1.;
        t.prox.signal_rate_mcps = 0;
        let b = c.step(150, AutonomyMode::ReturningHome, &t, &v, true, &mut map, &mut path);
        let (l, r, ..) = b.motors.unwrap();
        assert!(l > 0. && r == -l);
        c.reset();
        assert!(!c.corridor.blocked(map.pose));
    }
}

#[test]
fn a_newly_mapped_corner_replaces_a_stale_route_before_a_close_range_stop() {
    let mut c = HomingController::default();
    let mut map = SpatialMap::default();
    map.pose.x_mm = 1595.;
    map.pose.yaw_rad = std::f32::consts::PI;
    let mut path = VecDeque::from([(1375., 0.), (1155., 0.), (935., 0.), (460., 0.)]);
    let goal = *path.back().unwrap();
    let t = TelemetryFrame::default();
    let v = VisionOverlay::default();
    let (u, vcell) = SpatialMap::world_to_cell(1100., 55.).unwrap();
    let index = vcell * crate::map::GRID_W + u;
    // First sighting is weak. A second range return confirms a leg
    // beside the old path, beyond the next waypoint and outside the beam.
    map.grid[index] = 18;
    assert!(!map.obstructed_ahead(&path));
    let start = c.step(0, AutonomyMode::ReturningHome, &t, &v, true, &mut map, &mut path);
    assert!(start.motors.is_some() && c.replans == 0);
    map.grid[index] = 36;
    assert!(map.obstructed_ahead(&path));
    let reroute = c.step(100, AutonomyMode::ReturningHome, &t, &v, true, &mut map, &mut path);
    assert!(reroute.stop_motors && reroute.motors.is_none());
    assert_eq!(c.replans, 1);
    assert!(c.detour_until_ms.is_none() && !map.obstructed_ahead(&path));
    let last = *path.back().unwrap();
    assert!((last.0 - goal.0).hypot(last.1 - goal.1) <= 40.);
}

#[test]
fn a_midrange_review_ignores_other_aisles_and_checks_only_the_next_650_mm() {
    let mut m = SpatialMap::default();
    m.pose.x_mm = 1540.;
    let path = [(1540., 0.), (1320., 0.), (1320., 500.), (460., 500.)];
    for (x, y, expected) in [(1100., 0., false), (1320., 220., true), (1320., 605., false)] {
        let (cx, cy) = SpatialMap::world_to_cell(x, y).unwrap();
        m.grid[cy * crate::map::GRID_W + cx] = 50;
        assert_eq!(m.obstructed_ahead(&path), expected);
        m.grid[cy * crate::map::GRID_W + cx] = 0;
    }
}

#[test]
fn a_distant_dim_print_is_only_checked_during_a_marked_sweep() {
    use crate::vision::DimRetry;
    let mut c = DockingController::default();
    c.stage = DockStage::Searching;
    assert_eq!(c.dim_retry(0), DimRetry::None);
    c.require_printed_id();
    assert_eq!(c.dim_retry(400), DimRetry::FindPrint);
    for stage in [DockStage::Approaching, DockStage::Spinning180, DockStage::BackingOntoDock] {
        c.stage = stage;
        assert_eq!(c.dim_retry(700), DimRetry::None);
    }
}

#[test]
fn a_second_look_at_a_distant_print_is_excluded_from_close_maneuvers() {
    use crate::vision::DimRetry;
    let mut c = DockingController::default();
    c.require_printed_id();
    c.stage = DockStage::Approaching;
    c.tagged = true;
    c.last_seen_dist = 410.;
    c.observe_after_ms = 1300;
    assert_eq!(c.dim_retry(1350), DimRetry::None);
    c.approach_lost_since_ms = Some(1100);
    assert_eq!(c.dim_retry(1200), DimRetry::None);
    assert_eq!(c.dim_retry(1350), DimRetry::FindPrint);
    c.last_seen_dist = 270.;
    assert_eq!(c.dim_retry(1350), DimRetry::None);
    c.last_seen_dist = 410.;
    c.retries = 1;
    assert_eq!(c.dim_retry(1350), DimRetry::None);
    c.retries = 0;
    c.rejected_since = Some(1300);
    assert_eq!(c.dim_retry(1350), DimRetry::None);
    c.rejected_since = None;
    c.waiting_for_plate = Some(1300);
    assert_eq!(c.dim_retry(1350), DimRetry::None);
    assert_eq!(c.dim_retry(1650), DimRetry::CheckPlate);
}
