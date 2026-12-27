use super::*;
fn drive(t: &mut TelemetryFrame, l: f32, r: f32) {
    t.encoders[0].pos = -(l / 0.1269).round() as i32;
    t.encoders[1].pos = (r / 0.1269).round() as i32;
}
fn tick(c: &mut DockingController, t: &mut TelemetryFrame, ms: u64, yaw: f32) -> NavAction {
    t.seq += 1;
    t.timestamp_ms = ms;
    c.spin_target_yaw = -yaw;
    step(c, ms, t, &VisionOverlay::default())
}

fn lower_lip() -> (DockingController, TelemetryFrame) {
    let (mut c, mut t) = known_ramp(188., 79., [633, 629]);
    c.confirmed_tray = false;
    c.paired_turn = true;
    t.imu.accel_g = [-0.98, 0., 0.08];
    assert!(tick(&mut c, &mut t, 800, 0.).motors.is_some());
    t.imu.accel_g[1] = 0.34;
    assert_eq!(
        tick(&mut c, &mut t, 900, 0.).dock_stage,
        Some("checking_roll")
    );
    t.cliffs = [688, 833, 109, 103];
    t.imu.accel_g[1] = -0.15;
    drive(&mut t, 87., 87.);
    let a = tick(&mut c, &mut t, 1000, -0.024);
    assert_eq!(a.dock_stage, Some("checking_ramp"));
    assert!(a.stop_motors && a.motors.is_none());
    t.imu.accel_g = [-0.98, -0.02, 0.1];
    (c, t)
}

#[test]
fn measured_sequence_from_wood_across_bright_strip_to_contact() {
    // Rounded encoder and IR observations at rest on a supervised return.
    // Synthetic timing tests decisions at 10 Hz, not the effect of commands.
    let steps = [
        (0.0, -0.0, [709, 854, 110, 105], 0.000),
        (4.8, 7.6, [770, 903, 155, 459], -0.026),
        (11.0, 14.1, [755, 906, 101, 474], -0.014),
        (17.8, 21.1, [720, 906, 130, 456], -0.021),
        (23.5, 27.5, [699, 890, 134, 437], -0.020),
        (29.2, 33.4, [683, 899, 129, 442], -0.017),
        (35.5, 38.1, [637, 868, 113, 415], -0.004),
        (41.5, 43.0, [632, 853, 99, 348], 0.007),
        (47.2, 47.5, [589, 725, 92, 227], 0.030),
        (53.4, 51.3, [353, 537, 133, 209], 0.078),
        (58.6, 55.5, [112, 320, 199, 162], 0.109),
        (62.8, 59.4, [146, 137, 234, 147], 0.104),
        (66.6, 64.2, [221, 413, 219, 148], 0.094),
        (71.4, 69.5, [126, 505, 219, 146], 0.084),
        (76.4, 75.0, [150, 545, 227, 146], 0.079),
    ];
    let (mut c, mut t) = lower_lip();
    let mut ms = 1000;
    for (n, (l, r, ir, yaw)) in steps.into_iter().enumerate() {
        drive(&mut t, 87. + l, 87. + r);
        for k in 1..=5 {
            ms += 100;
            t.cliffs = ir;
            t.cliff_gray_mask = if n == 8 && k == 1 { 4 } else { 0 };
            let a = tick(&mut c, &mut t, ms, yaw - 0.024);
            if k == 5 {
                let (l, r, _, _, ttl) = a.motors.unwrap_or_else(|| panic!("step {n}: {a:?}"));
                assert!(l < 0. && r < 0. && (l - r).abs() < 0.07 && ttl <= 102);
            } else {
                assert!(a.stop_motors && a.motors.is_none(), "{n} {k}: {a:?}");
            }
        }
    }
    t.on_charger = true;
    t.charger_volts = 4.96;
    for k in 0..=50 {
        ms += 100;
        let a = tick(&mut c, &mut t, ms, 0.);
        assert!(a.stop_motors && a.motors.is_none());
        assert_eq!(a.docked_success_ms.is_some(), k == 50);
    }
}

#[test]
fn asymmetric_rear_and_twist_demands_brakes_even_when_both_wheels_turn() {
    let (mut c, mut t) = known_ramp(178., 112., [397, 102]);
    c.paired_turn = true;
    t.imu.accel_g[1] = 0.02;
    let a = tick(&mut c, &mut t, 800, 0.16);
    assert!(a.dock_snag && a.stop_motors && a.motors.is_none());
    assert_eq!(c.stage, DockStage::RetryPullout);
}
#[test]
fn require_recent_straight_travel_from_wood_to_both_rear_sensors() {
    for case in 0..10 {
        let (mut c, mut t) = known_ramp(188., 78., [619, 633]);
        t.imu.accel_g[1] = 0.;
        c.confirmed_tray = false;
        c.paired_turn = true;
        if case != 0 {
            tick(&mut c, &mut t, 800, 0.);
        }
        drive(&mut t, 88., 88.);
        t.cliffs = [682, 801, 111, 135];
        t.imu.accel_g[1] = 0.24;
        let mut ms = 900;
        let mut yaw = 0.;
        match case {
            0 => (),
            1 => t.cliffs[2] = 435,
            2 => t.cliffs[0] = 285,
            3 => t.cliff_gray_mask = 8,
            4 => drive(&mut t, 98., 78.),
            5 => c.paired_turn = false,
            6 => c.turn_aim = None,
            7 => ms = 1300,
            8 => yaw = 0.11,
            9 => c.last_seen_dist = 220.,
            _ => unreachable!(),
        }
        let a = tick(&mut c, &mut t, ms, yaw);
        assert!(
            a.stop_motors && a.motors.is_none() && c.crossing.is_none(),
            "{case} {a:?}"
        );
    }
}
#[test]
fn a_stale_tilted_or_stalled_apron_cannot_issue_another_pulse() {
    for case in 0..17 {
        let (mut c, mut t) = lower_lip();
        tick(&mut c, &mut t, 1200, 0.);
        tick(&mut c, &mut t, 1300, 0.);
        assert!(tick(&mut c, &mut t, 1500, 0.).motors.is_some());
        drive(&mut t, 93., 93.);
        let mut ms = 1700;
        let mut yaw = 0.;
        let mut v = VisionOverlay::default();
        match case {
            0 => t.cliff_mask = 1,
            1 => t.cliff_gray_mask = 4,
            2 => t.button_pressed = true,
            3 => t.battery_flags = 8,
            4 => t.imu.accel_g[1] = 0.16,
            5 => t.charger_volts = 0.8,
            6 => t.safety_trip = SafetyTrip::Stall,
            7 => drive(&mut t, 87., 93.),
            8 => drive(&mut t, 87., 87.),
            9 => t.body_temp_c = 55,
            10 => ms = 1900,
            11 => yaw = 0.142,
            12 => t.cliffs[3] = 610,
            13 => t.cliffs[0] = 130,
            14 => v.visual_slip = true,
            15 => t.imu.gyro_dps[0] = 9.,
            16 => drive(&mut t, 100., 100.),
            _ => unreachable!(),
        }
        c.spin_target_yaw = -yaw;
        loop {
            t.seq += 1;
            t.timestamp_ms = ms;
            let a = step(&mut c, ms, &t, &v);
            assert!(a.stop_motors && a.motors.is_none(), "{case} {a:?}");
            if a.dock_failed_reason.is_some() {
                break;
            }
            ms += 100;
            assert!(ms < 3300);
        }
    }
}

fn unposed(cx: f32) -> (DockingController, TelemetryFrame, VisionOverlay) {
    let c = DockingController {
        active: true,
        stage: DockStage::Approaching,
        ..Default::default()
    };
    let mut t = TelemetryFrame {
        cliffs: [712, 849, 606, 672],
        ..Default::default()
    };
    t.imu.accel_g = [-0.96, -0.047, 0.21];
    t.prox.raw_range_mm = 207;
    t.prox.signal_rate_mcps = 8640;
    let mut v = image(1, 100, 0.);
    v.charger_source = "apriltag".into();
    v.charger_pose_3d = None;
    v.charger_cx_norm = cx;
    v.detected_tags.push(crate::state::DetectedTagUi {
        id: 0,
        bit_errors: 0,
        contrast_recovered: false,
        exposures: 1,
        paired: false,
        quad: Some([(0.59, 0.34), (0.71, 0.33), (0.71, 0.48), (0.59, 0.48)]),
        cx_norm: cx,
        cy_norm: -0.18,
        dist_mm: 206.5,
    });
    (c, t, v)
}
#[test]
fn off_center_id_can_only_turn_in_place_after_three_still_views() {
    for cx in [0.297, -0.181] {
        let (mut c, mut t, mut v) = unposed(cx);
        for i in 1..=3 {
            t.seq += 1;
            t.timestamp_ms = i * 210;
            v.frame_seq = i;
            v.frame_ms = t.timestamp_ms;
            let a = step(&mut c, t.timestamp_ms, &t, &v);
            if i < 3 {
                assert!(a.stop_motors && a.motors.is_none());
                assert!(step(&mut c, t.timestamp_ms + 100, &t, &v).motors.is_none());
            } else {
                let (l, r, _, _, ttl) = a.motors.unwrap();
                assert_eq!(l, -r);
                assert!(l * cx > 0. && ttl <= 125);
            }
        }
        assert_eq!(c.stage, DockStage::Approaching);
        // A delayed sighting from the turn cannot be the next observation.
        v.frame_ms = 820;
        v.frame_seq += 1;
        assert!(step(&mut c, 990, &t, &v).motors.is_none());
    }
}
#[test]
fn off_center_id_rejects_stale_unreliable_or_unsafe_turns() {
    for case in 0..15 {
        let (mut c, mut t, mut v) = unposed(0.297);
        for i in 1..=6 {
            t.seq += 1;
            t.timestamp_ms = i * 200;
            v.frame_seq = i;
            v.frame_ms = t.timestamp_ms;
            match case {
                0 => t.prox.raw_range_mm = 95,
                1 => t.cliffs[1] = 230,
                2 => t.cliff_gray_mask = 4,
                3 => t.imu.gyro_dps[2] = 18.,
                4 => t.battery_flags = 8,
                5 => t.charger_volts = 1.,
                6 => v.detected_tags[0].bit_errors = 1,
                7 => v.detected_tags[0].dist_mm = 149.,
                8 => v.detected_tags[0].id = 1,
                9 => v.frame_seq = 1,
                10 => v.frame_ms = 100,
                11 => t.encoders[2].pos += 3,
                12 => t.safety_trip = SafetyTrip::Cliff,
                13 => t.button_pressed = true,
                14 => v.center_floor_blocked_mm = Some(90.),
                _ => unreachable!(),
            }
            let a = step(&mut c, t.timestamp_ms, &t, &v);
            assert!(a.motors.is_none() && a.stop_motors, "{case} {i} {a:?}");
        }
    }
}

#[test]
fn a_paper_pose_alone_cannot_define_the_axis_of_the_rails() {
    for (paired, errors) in [(false, 0), (true, 2)] {
        let (mut c, t, mut v) = unposed(0.);
        let mut m = SpatialMap::default();
        m.pose.yaw_rad = std::f32::consts::PI;
        v.charger_pose_3d = image(1, 100, 0.).charger_pose_3d;
        v.charger_pose_3d.as_mut().unwrap().tz_mm = 200.;
        v.detected_tags[0].paired = paired;
        v.detected_tags[0].bit_errors = errors;
        let mut stopped = false;
        for seq in 1..=10 {
            let ms = seq * 200;
            v.frame_ms = ms;
            v.frame_seq = seq;
            let a = c.step(ms, &t, &v, true, 0.2, None, &mut m);
            assert!(a.stop_motors && a.motors.is_none());
            assert_ne!(c.stage, DockStage::Spinning180);
            if let Some(reason) = a.dock_failed_reason {
                assert_eq!(reason, "tag_house_missing");
                stopped = true;
                break;
            }
        }
        assert!(stopped);
    }
}

fn waiting_at_print() -> (DockingController, TelemetryFrame, VisionOverlay) {
    let (mut c, mut t, mut v) = unposed(0.);
    c.require_printed_id();
    for ms in (100..=1400).step_by(100) {
        t.seq += 1;
        t.timestamp_ms = ms;
        v.frame_ms = ms;
        v.frame_seq += 1;
        let a = step(&mut c, ms, &t, &v);
        assert!(a.stop_motors && a.motors.is_none() && a.dock_failed_reason.is_none());
        assert_eq!(c.extra_look.is_some(), ms == 1400);
    }
    (c, t, v)
}

#[test]
fn a_final_check_stays_braked_on_a_print_alone_or_delayed_pose() {
    for condition in [
        "print",
        "empty",
        "old",
        "reused",
        "errors",
        "wrong",
        "uncertain",
        "far",
    ] {
        let (mut c, mut t, mut v) = waiting_at_print();
        for ms in (1500..=2700).step_by(100) {
            t.timestamp_ms = ms;
            t.seq += 1;
            let mut frame = v.clone();
            frame.frame_ms = ms - 20;
            if condition != "reused" {
                v.frame_seq += 1;
                frame.frame_seq = v.frame_seq;
            }
            if condition != "print" {
                frame.detected_tags[0].paired = true;
                frame.charger_pose_3d = image(2, ms - 20, 0.).charger_pose_3d;
                match condition {
                    "empty" => frame = VisionOverlay::default(),
                    "old" => frame.frame_ms = 1400,
                    "errors" => frame.detected_tags[0].bit_errors = 2,
                    "wrong" => frame.detected_tags[0].id = 1,
                    "uncertain" => frame.charger_pose_3d.as_mut().unwrap().reproj_err_px = 1.36,
                    "far" => frame.charger_pose_3d.as_mut().unwrap().forward_mm = 301.,
                    _ => (),
                }
            }
            let a = step(&mut c, ms, &t, &frame);
            assert!(a.stop_motors && a.motors.is_none(), "{condition}: {a:?}");
            assert_eq!(
                a.dock_failed_reason,
                (ms == 2700).then_some("tag_pose_missing")
            );
        }
    }
}

#[test]
fn a_stopped_marked_miss_can_recover_one_fresh_pose_but_still_needs_two_to_turn() {
    let (mut c, mut t, mut v) = waiting_at_print();
    let mut map = SpatialMap::default();
    map.pose.yaw_rad = std::f32::consts::PI;
    v.charger_pose_3d = image(42, 1510, 0.).charger_pose_3d;
    v.charger_pose_3d.as_mut().unwrap().tz_mm = 200.;
    v.detected_tags[0].paired = true;
    v.detected_tags[0].quad = None;
    for (ms, seq) in [(1600, 42), (1700, 42), (1800, 43)] {
        t.seq += 1;
        t.timestamp_ms = ms;
        v.frame_seq = seq;
        v.frame_ms = if seq == 42 { 1510 } else { 1710 };
        let a = c.step(ms, &t, &v, true, 0.2, None, &mut map);
        assert!(a.stop_motors && a.motors.is_none(), "{a:?}");
        assert!(c.extra_look.is_none() && c.used_extra_look);
        assert_eq!(
            c.stage,
            if seq == 42 {
                DockStage::Approaching
            } else {
                DockStage::Spinning180
            }
        );
    }
}

#[test]
fn a_final_check_stops_on_interrupted_stationarity_and_cannot_restart() {
    for fault in 0..10 {
        let (mut c, mut t, mut v) = waiting_at_print();
        t.timestamp_ms += 100;
        t.seq += 1;
        match fault {
            0 => t.encoders[1].pos -= 1,
            1 => t.encoders[3].delta = 2,
            2 => t.imu.gyro_dps[0] = f32::NAN,
            3 => v.visual_slip = true,
            4 => t.cliffs[1] = 220,
            5 => t.safety_trip = SafetyTrip::Cliff,
            6 => t.timestamp_ms -= 200,
            7 => t.charger_volts = 1.5,
            8 => t.body_temp_c = 55,
            _ => t.button_pressed = true,
        }
        let a = step(&mut c, 1500, &t, &v);
        assert!(a.stop_motors && a.motors.is_none());
        assert_eq!(a.dock_failed_reason, Some("tag_pose_missing"));
        assert!(!c.active && c.extra_look.is_none());
    }
    let (mut c, t, v) = waiting_at_print();
    c.extra_look = None;
    assert_eq!(
        c.missing_plate(1450, &t, &v, "tag_house_missing")
            .dock_failed_reason,
        Some("tag_house_missing")
    );
}
