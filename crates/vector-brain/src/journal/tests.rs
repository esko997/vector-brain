use super::*;
use crate::config::BrainConfig;
use crate::familiar::AiBridge;
use tokio::sync::mpsc;

fn pt(x_mm: f32, y_mm: f32) -> Point {
    Point { x_mm, y_mm }
}
fn floor() -> SpatialMap {
    let mut map = SpatialMap::default();
    map.grid.fill(-80);
    map
}
fn reading(stamp: u64, ticks: i32) -> TelemetryFrame {
    let mut t = TelemetryFrame {
        timestamp_ms: stamp,
        seq: stamp as u32,
        battery_volts: 4.01,
        cliffs: [500; 4],
        ..Default::default()
    };
    t.imu.accel_g = [-1., 0., 0.];
    t.encoders[0].pos = ticks;
    t.encoders[1].pos = -ticks;
    t
}

#[test]
fn ordered_plan_exits_straight_and_retraces_waypoints() {
    let mut map = floor();
    let path = [pt(360., 80.), pt(350., 240.)];
    let p = route::Plan::build(&map, true, &path, true, &[]).unwrap();
    assert_eq!(
        p.path,
        vec![
            pt(0., 0.),
            pt(210., 0.),
            path[0],
            path[1],
            path[0],
            pt(210., 0.)
        ]
    );
    map.add_keepout_line("Boundary".into(), 310., 110., 400., 110., 45., false);
    assert!(route::Plan::build(&map, true, &path, true, &[])
        .unwrap_err()
        .contains("hazard"));
}

#[test]
fn rejects_unknown_shoulders_stairs_shortcuts_and_out_of_bounds() {
    let mut m = floor();
    let points = [pt(560., 0.)];
    let (x, y) = SpatialMap::world_to_cell(330., 55.).unwrap();
    m.grid[y * crate::map::GRID_W + x] = 0;
    assert!(route::Plan::build(&m, true, &points, false, &[])
        .unwrap_err()
        .contains("evidence"));
    m.grid[y * crate::map::GRID_W + x] = 100;
    assert!(route::Plan::build(&m, true, &points, false, &[])
        .unwrap_err()
        .contains("occupied"));
    let m = floor();
    assert!(route::Plan::build(&m, true, &points, false, &[pt(340., 270.)]).is_err());
    for p in [
        pt(-500., 0.),
        pt(f32::NAN, 0.),
        pt(0., 12000.),
        pt(2500., 0.),
    ] {
        assert!(route::Plan::build(&m, true, &[p], false, &[]).is_err());
    }
}

#[test]
fn travel_filters_jitter_pickup_relocalization_and_stationary_turns() {
    let mut h = History::default();
    let mut s = Sampler::default();
    let at = history::HOUR * 172;
    for i in 0..6 {
        let step = i * 100;
        s.sample(
            &mut h,
            at + 200 * i as u64,
            pt(step as f32 * 0.1269, 0.),
            &reading(1000 + i as u64 * 200, step),
        );
    }
    let measured = h.stats().travel_mm;
    assert!((measured - 63.45).abs() < 0.1);
    assert_eq!(h.window(0).cells.values().map(|c| c.visits).sum::<u64>(), 1);
    s.sample(&mut h, at + 1300, pt(820., 0.), &reading(2300, 500));
    let mut t = reading(2500, 500);
    t.safety_trip = SafetyTrip::PickedUp;
    s.sample(&mut h, at + 1500, pt(830., 0.), &t);
    s.sample(&mut h, at + 1700, pt(1800., 0.), &reading(2700, 700));

    let mut turn = reading(2900, 790);
    turn.encoders[1].pos = -610;
    s.sample(&mut h, at + 1900, pt(1800., 0.), &turn);
    assert_eq!(measured, h.stats().travel_mm);
    s.sample(&mut h, at + 2100, pt(1825., 0.), &reading(3100, 900));
    assert_eq!(h.trail.iter().filter(|t| t.break_before).count(), 2);
    assert!((h.stats().travel_mm - measured - 25.).abs() < 0.1);
}

#[test]
fn coalesces_chattering_stalls_and_expires_only_rolling_buckets() {
    let mut h = History::default();
    let mut s = Sampler::default();
    let p = pt(-1., -100.);
    for i in 1..13 {
        let mut t = reading(i * 200, 0);
        if i % 3 != 0 {
            t.safety_trip = SafetyTrip::Stall
        }
        s.sample(&mut h, history::HOUR + i * 200, p, &t);
    }
    h.event(history::HOUR * 2, p, "dock_attempt", "new");
    h.event(history::HOUR * 2 + 1000, p, "dock_failed", "no power");
    assert_eq!(h.stats().stuck, 1);
    assert_eq!(h.stats().dock_failures, 1);
    assert_eq!(h.window(history::HOUR * 2).stats.stuck, 0);
    let (id, c) = h.window(0).cells.into_iter().next().unwrap();
    assert_eq!(history::centre(id), pt(-40., -120.));
    assert_eq!(c.stuck, 1);
    h.event(history::HOUR * 190, p, "dock_success", "verified");
    assert_eq!(h.window(history::HOUR).stats.dock_attempts, 0);
    assert_eq!(h.stats().stuck, 1);
    assert_eq!(h.stats().dock_attempts, 1);
    assert_eq!(h.stats().dock_successes, 1);
    assert_eq!(h.stats().travel_mm, 0.);
}

fn scratch() -> PathBuf {
    static SEQ: AtomicU64 = AtomicU64::new(1);
    let dir = std::env::temp_dir().join(format!(
        "journey-test-{}-{}",
        std::process::id(),
        SEQ.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn state(dir: &Path) -> Arc<BrainState> {
    let mut cfg = BrainConfig::load();
    cfg.data_dir = dir.into();
    cfg.quiet_enabled = false;
    let ai = AiBridge::new(cfg.clone()).unwrap();
    BrainState::new(cfg, ai, mpsc::channel(4).0, mpsc::channel(4).0)
}

fn route() -> Route {
    Route {
        id: 1,
        revision: 1,
        name: "Morning round".into(),
        points: vec![pt(410., 0.)],
        return_home: false,
    }
}

#[tokio::test]
async fn journal_survives_restart_and_does_not_mix_origins() {
    let dir = scratch();
    let state = state(&dir);
    let epoch = state.map.read().await.epoch;
    state.save_map().await;
    let j = &state.journal;
    j.event("stall", "wheel stall").await;
    j.edit(epoch, |c| {
        c.routes.push(route());
        c.next_id = 1;
        Ok(json!({}))
    })
    .await
    .unwrap();
    let reopened = Journal::open(&dir, epoch);
    let read = reopened.live.read().await;
    assert_eq!(read.data.history.stats().stuck, 1);
    assert_eq!(read.data.catalog.saved(1, 1).unwrap().name, "Morning round");
    assert!(read.data.catalog.saved(1, 2).is_err());
    assert!(reopened.mission.lock().await.is_none());
    assert!(j.edit(epoch + 1, |_| Ok(json!({}))).await.is_err());
    state.reset_map_and_journal().await.unwrap();
    let current = j.live.read().await;
    assert_ne!(current.data.epoch, epoch);
    assert!(current.data.catalog.routes.is_empty());
    assert!(current.data.history.events.is_empty());
    assert!(path(&dir, epoch).exists());
    assert_eq!(
        SpatialMap::load(&dir.join("spatial_map.json")).epoch,
        current.data.epoch
    );
    std::fs::remove_dir_all(dir).unwrap();
}

#[tokio::test]
async fn corrupt_file_is_preserved() {
    let dir = scratch();
    std::fs::write(path(&dir, 3), b"{bad").unwrap();
    let j = Journal::open(&dir, 3);
    j.event("stall", "evidence").await;
    assert!(j.flush().await.is_err());
    assert!(j.edit(3, |_| Ok(json!({}))).await.is_err());
    assert_eq!(std::fs::read(path(&dir, 3)).unwrap(), b"{bad");
    std::fs::remove_dir_all(dir).unwrap();
}

#[tokio::test]
async fn stops_and_mode_overrides_do_not_resume_routes_after_voice() {
    let dir = scratch();
    let state = state(&dir);
    let m = floor();
    let r = route();
    for manual in [true, false] {
        let plan = route::Plan::build(&m, true, &r.points, false, &[]).unwrap();
        *state.journal.mission.lock().await = Some(Mission::new(
            r.clone(),
            plan,
            vec![],
            m.pose,
            Instant::now(),
        ));
        state.set_mode_locked(AutonomyMode::FollowingRoute).await;
        if manual {
            state.manual_command(BodyCommand::EmergencyStop).await;
        } else {
            state.enter_transient_mode(AutonomyMode::Listening).await;
            state.restore_mode().await;
        }
        state.tick_route().await;
        assert!(state.journal.mission.lock().await.is_none());
        assert_eq!(*state.mode.read().await, AutonomyMode::Idle);
    }
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn unlocated_motion_counts_but_cannot_draw_a_path_between_maps() {
    let mut h = History::default();
    let mut s = Sampler::default();
    for n in 0..8 {
        let at = 1_000_000_000 + n * 200;
        s.measure(
            &mut h,
            at,
            pt(n as f32 * 12.69, 0.),
            &reading(at, n as i32 * 100),
            n <= 1 || n >= 6,
        );
    }
    h.record(1_000_002_000, pt(-400., 90.), false, "stall", "slipping");
    for window in [0, 1_000_000_000] {
        let b = h.window(window);
        assert_eq!(b.stats.stuck, 1);
        assert_eq!(b.stats.unlocated_stuck, 1);
        assert!((b.stats.travel_mm - 7. * 12.69).abs() < 0.1);
        assert!((b.stats.unlocated_travel_mm - 5. * 12.69).abs() < 0.1);
        assert_eq!(b.cells.values().map(|c| c.stuck).sum::<u64>(), 0);
        assert!((b.cells.values().map(|c| c.travel_mm).sum::<f64>() - 25.38).abs() < 0.1);
    }
    assert_eq!(h.trail.iter().filter(|r| r.break_before).count(), 2);
}

#[tokio::test]
async fn a_failed_save_is_visible_and_retried_without_publishing_uncommitted_edits() {
    let dir = scratch();
    let j = Journal::open(&dir, 1);
    let denied = path(&dir, 1).with_extension("json.new");
    std::fs::create_dir(&denied).unwrap();
    j.event("stall", "obstruction").await;
    assert!(j
        .edit(1, |c| {
            c.routes.push(route());
            Ok(json!({}))
        })
        .await
        .is_err());
    assert!(j.live.read().await.write_error.is_some());
    assert!(j.live.read().await.data.catalog.routes.is_empty());
    assert!(j.flush().await.is_err());
    std::fs::remove_dir(denied).unwrap();
    j.flush().await.unwrap();
    assert!(j.live.read().await.write_error.is_none());
    assert_eq!(
        Journal::open(&dir, 1)
            .live
            .read()
            .await
            .data
            .history
            .stats()
            .stuck,
        1
    );
    std::fs::remove_dir_all(dir).unwrap();
}

#[tokio::test]
async fn rail_contact_invalidates_position_and_only_the_immediate_pullout_shares_it() {
    let dir = scratch();
    let j = Journal::open(&dir, 1);
    {
        let mut l = j.live.write().await;
        l.tracking.last_pose = pt(20., 30.);
        l.tracking.anchored = true;
    }
    j.event("rail_contact", "snag").await;
    assert!(!j.live.read().await.tracking.anchored);
    j.event("blocked", "pullout").await;
    j.event("blocked", "elsewhere").await;
    let l = j.live.read().await;
    assert_eq!(l.data.history.stats().stuck, 2);
    assert_eq!(l.data.history.stats().unlocated_stuck, 1);
    assert!(l.data.history.events[1].located);
    assert!(!l.data.history.events[2].located);
    std::fs::remove_dir_all(dir).unwrap();
}

#[tokio::test]
async fn a_tread_slowdown_ends_survey_trust_without_counting_a_stall() {
    let dir = scratch();
    let j = Journal::open(&dir, 1);
    {
        let mut l = j.live.write().await;
        l.tracking.last_pose = pt(400., 20.);
        l.tracking.anchored = true;
        l.tracking.powered_since = Some(Instant::now());
    }
    j.event("tread_slowdown", "recheck route").await;
    j.event("dock_attempt", "reacquired").await;
    let l = j.live.read().await;
    assert!(!l.tracking.anchored && l.tracking.powered_since.is_none());
    assert!(l.data.history.events[0].located);
    assert!(!l.data.history.events[1].located);
    assert_eq!(l.data.history.stats().stuck, 0);
    std::fs::remove_dir_all(dir).unwrap();
}

#[tokio::test]
async fn grid_and_replay_share_the_anchor_and_the_first_packet_after_a_gap_is_excluded() {
    let dir = scratch();
    let j = Journal::open(&dir, 7);
    let p = Pose2D::default();
    let mut t = reading(100, 0);
    assert_eq!(j.survey_epoch(&t).await, None);
    t.on_charger = true;
    t.charger_volts = 5.;
    j.observe(7, p, &t, None).await;
    j.live.write().await.tracking.powered_since = Some(Instant::now() - Duration::from_secs(3));
    t.seq += 1;
    t.timestamp_ms += 100;
    j.observe(7, p, &t, None).await;
    let mut fresh = reading(300, 10);
    assert_eq!(j.survey_epoch(&fresh).await, Some(7));
    assert_eq!(j.survey_epoch(&reading(450, 10)).await, Some(7));
    assert_eq!(j.survey_epoch(&reading(451, 10)).await, None);
    assert_eq!(j.survey_epoch(&reading(250, 946)).await, None);
    assert_eq!(j.survey_epoch(&reading(250, 945)).await, Some(7));
    assert_eq!(j.survey_epoch(&reading(1000, 10)).await, None);
    fresh.cliff_gray_mask = 1;
    assert_eq!(j.survey_epoch(&fresh).await, None);
    fresh.cliff_gray_mask = 0;
    j.event("rail_contact", "rail").await;
    assert_eq!(j.survey_epoch(&fresh).await, None);
    std::fs::remove_dir_all(dir).unwrap();
}

#[tokio::test]
async fn canceled_dock_is_counted_once_and_does_not_become_a_failure() {
    let dir = scratch();
    let state = state(&dir);
    for result in ["in_progress", "in_progress", "docked", "off_axis"] {
        state.set_mode(AutonomyMode::VisualDocking).await;
        state.journal.event("dock_attempt", "start").await;
        state.dock_stats.write().await.last_result = result.into();
        if result == "in_progress"
            && state
                .journal
                .live
                .read()
                .await
                .data
                .history
                .stats()
                .dock_interruptions
                == 0
        {
            state.enter_transient_mode(AutonomyMode::Listening).await;
            state.enter_transient_mode(AutonomyMode::Thinking).await;
        }
        state.set_mode(AutonomyMode::Idle).await;
        state.set_mode(AutonomyMode::Idle).await;
        if result == "in_progress" {
            assert_eq!(state.dock_stats.read().await.last_result, "interrupted");
        }
    }
    let l = state.journal.live.read().await;
    let h = &l.data.history;
    assert_eq!(h.stats().dock_interruptions, 2);
    assert_eq!(h.window(0).stats.dock_interruptions, 2);
    assert_eq!(h.stats().dock_failures, 0);
    assert_eq!(h.stats().dock_attempts, 4);
    let mut old = serde_json::to_value(h.stats()).unwrap();
    old.as_object_mut().unwrap().remove("dock_interruptions");
    assert_eq!(
        serde_json::from_value::<history::Stats>(old)
            .unwrap()
            .dock_interruptions,
        0
    );
    drop(l);
    std::fs::remove_dir_all(dir).unwrap();
}

#[tokio::test]
async fn canceled_patrol_cannot_resume_from_voice_or_manual_control() {
    let dir = scratch();
    let state = state(&dir);
    for voice in [false, true] {
        state.set_mode(AutonomyMode::CuriousRoam).await;
        state.dock_stats.write().await.active_run_scheduled = true;
        state.set_mode(AutonomyMode::ReturningHome).await;
        assert!(state.dock_stats.read().await.active_run_scheduled);
        state.set_mode(AutonomyMode::VisualDocking).await;
        assert!(state.dock_stats.read().await.active_run_scheduled);
        if voice {
            state.enter_transient_mode(AutonomyMode::Listening).await;
            state.restore_mode().await;
        } else {
            state.manual_command(BodyCommand::EmergencyStop).await;
        }
        assert_eq!(*state.mode.read().await, AutonomyMode::Idle);
        assert!(!state.dock_stats.read().await.active_run_scheduled);
        assert_eq!(state.schedule.read().await.completed_runs, 0);
    }
    std::fs::remove_dir_all(dir).unwrap();
}

#[tokio::test]
async fn saved_ranges_are_scoped_to_one_powered_departure_and_never_resume_midway() {
    let dir = scratch();
    let j = Journal::open(&dir, 1);
    let mut t = reading(10, 0);
    let mut p = Pose2D::default();
    t.on_charger = true;
    t.charger_volts = 5.05;
    j.observe(1, p, &t, None).await;
    j.live.write().await.tracking.powered_since = Some(Instant::now() - Duration::from_secs(3));
    t.timestamp_ms += 50;
    j.observe(1, p, &t, None).await;
    p.x_mm = 220.;
    for t in [100, 150, 200] {
        let mut r = reading(t, 700);
        r.prox.raw_range_mm = t as u16 + 48;
        r.prox.signal_rate_mcps = 3000;
        j.observe(1, p, &r, None).await;
        j.observe(1, p, &r, None).await;
    }
    let before = serde_json::to_value(&j.live.read().await.data.survey).unwrap();
    assert_eq!(before["trips"][0]["views"][0]["samples"], 2);
    j.finish_survey().await;
    for t in [250, 300] {
        let mut r = reading(t, 700);
        r.prox.raw_range_mm = t as u16;
        r.prox.signal_rate_mcps = 3000;
        j.observe(1, p, &r, None).await;
    }
    j.flush().await.unwrap();
    let restored = Journal::open(&dir, 1);
    let l = restored.live.read().await;
    let after = serde_json::to_value(&l.data.survey).unwrap();
    assert_eq!(after["trips"][0]["views"], before["trips"][0]["views"]);
    let status = &after["trips"][0]["status"];
    assert_eq!(status["sampling_end"]["reason"], "docking_turn");
    assert_eq!(status["return_check"]["reason"], "restart");
    assert!(status["return_check"].get("residual").is_none());
    assert!(!l.tracking.anchored);
    assert!(Journal::open(&dir, 2)
        .live
        .read()
        .await
        .data
        .survey
        .is_empty());
    std::fs::remove_dir_all(dir).unwrap();
}

async fn begin_survey(j: &Journal) {
    let mut p = Pose2D::default();
    let mut t = reading(1, 0);
    t.on_charger = true;
    t.charger_volts = 5.;
    j.observe(1, p, &t, None).await;
    j.live.write().await.tracking.powered_since = Some(Instant::now() - Duration::from_secs(3));
    t.timestamp_ms += 50;
    j.observe(1, p, &t, None).await;
    for i in 1..=18 {
        let mut r = reading(51 + i * 100, 80 * i as i32);
        p.x_mm = 10. * i as f32;
        r.prox.raw_range_mm = 380 - 10 * i as u16;
        r.prox.signal_rate_mcps = 3000;
        j.observe(1, p, &r, None).await;
    }
    // A stationary reading after the approach should open a range group.
    let mut r = reading(1951, 1440);
    r.prox.raw_range_mm = 201;
    r.prox.signal_rate_mcps = 3000;
    j.observe(1, p, &r, None).await;
    assert!(!j.live.read().await.data.survey.is_empty());
}

#[tokio::test]
async fn retain_the_pre_correction_pose_through_the_turn_and_first_settled_contact() {
    let dir = scratch();
    let j = Journal::open(&dir, 1);
    begin_survey(&j).await;
    j.finish_survey().await;
    let dock = Pose2D {
        x_mm: 120.,
        y_mm: 15.,
        yaw_rad: 179_f32.to_radians(),
    };
    let mut p = Pose2D {
        x_mm: 36.,
        y_mm: 88.,
        yaw_rad: (-178_f32).to_radians(),
    };
    let mut t = reading(2001, 1440);
    t.on_charger = true;
    t.charger_volts = 5.;
    j.observe(1, dock, &t, Some((p, dock))).await;
    let pending = serde_json::to_value(&j.live.read().await.data.survey).unwrap();
    assert!(pending["trips"][0]["status"].get("return_check").is_none());
    p = dock;
    j.live.write().await.tracking.powered_since = Some(Instant::now() - Duration::from_secs(3));
    for _ in 0..2 {
        t.timestamp_ms += 50;
        j.observe(1, dock, &t, Some((p, dock))).await;
    }
    j.flush().await.unwrap();
    let copy = Journal::open(&dir, 1);
    let h = serde_json::to_value(&copy.live.read().await.data.survey).unwrap();
    let s = &h["trips"][0]["status"];
    assert_eq!(s["sampling_end"]["reason"], "docking_turn");
    assert_eq!(s["return_check"]["reason"], "settled_contact");
    let r = &s["return_check"]["residual"];
    assert_eq!(r["dx_mm"].as_f64(), Some(-84.));
    assert_eq!(r["dy_mm"].as_f64(), Some(73.));
    assert!((r["dyaw_rad"].as_f64().unwrap().to_degrees() - 3.).abs() < 0.001);
    std::fs::remove_dir_all(dir).unwrap();
}

#[tokio::test]
async fn never_use_a_later_successful_dock_to_rate_interrupted_travel() {
    for reason in [
        "body_gap",
        "encoder_jump",
        "contact_lost",
        "stall",
        "rail_contact",
        "tread_slowdown",
        "dock_interrupted",
        "weak_contact",
        "button",
    ] {
        let dir = scratch();
        let j = Journal::open(&dir, 1);
        begin_survey(&j).await;
        let p = Pose2D::default();
        let mut t = reading(2001, 1440);
        match reason {
            "body_gap" => t.timestamp_ms = 2202,
            "encoder_jump" => t.encoders[1].pos += 946,
            "contact_lost" => {
                t.on_charger = true;
                t.charger_volts = 5.;
                j.observe(1, p, &t, Some((p, p))).await;
                t.on_charger = false;
                t.timestamp_ms += 50;
            }
            "weak_contact" => {
                t.on_charger = true;
                t.charger_volts = 4.1;
            }
            "stall" => t.safety_trip = SafetyTrip::Stall,
            "button" => t.button_pressed = true,
            event => j.event(event, "interrupted").await,
        }
        j.observe(1, p, &t, None).await;
        if matches!(
            reason,
            "encoder_jump" | "body_gap" | "stall" | "tread_slowdown"
        ) {
            assert!(!j.live.read().await.tracking.anchored);
        }
        t = reading(t.timestamp_ms + 50, 1440);
        t.on_charger = true;
        t.charger_volts = 5.;
        j.observe(1, p, &t, Some((p, p))).await;
        j.live.write().await.tracking.powered_since = Some(Instant::now() - Duration::from_secs(3));
        t.timestamp_ms += 50;
        j.observe(1, p, &t, Some((p, p))).await;
        let h = serde_json::to_value(&j.live.read().await.data.survey).unwrap();
        let end = &h["trips"][0]["status"]["return_check"];
        assert_eq!(end["reason"], reason);
        assert!(end.get("residual").is_none());
        std::fs::remove_dir_all(dir).unwrap();
    }
}

#[tokio::test]
async fn an_autosave_skips_a_busy_writer_and_explicit_saves_report_recovery() {
    use std::sync::atomic::Ordering;
    let dir = scratch();
    let brain = state(&dir);
    let path = dir.join("spatial_map.json");
    // Force the autosave to wait on the snapshot without freezing this task.
    let mut map = brain.map.write().await;
    assert!(brain.try_autosave());
    assert!(!brain.try_autosave());
    map.pose.x_mm = 321.;
    drop(map);
    brain.save_map().await;
    assert_eq!(SpatialMap::load(&path).pose.x_mm, 321.);
    assert!(!brain.map_save_failed.load(Ordering::Relaxed));

    // Fail before rotation. An I/O error must preserve the last good file.
    let tmp = dir.join("spatial_map.json.tmp");
    std::fs::create_dir(&tmp).unwrap();
    brain.map.write().await.pose.x_mm = 456.;
    brain.save_map().await;
    assert!(brain.map_save_failed.load(Ordering::Relaxed));
    assert_eq!(SpatialMap::load(&path).pose.x_mm, 321.);
    std::fs::remove_dir(tmp).unwrap();
    brain.save_map().await;
    assert_eq!(SpatialMap::load(&path).pose.x_mm, 456.);
    assert!(!brain.map_save_failed.load(Ordering::Relaxed));
    std::fs::remove_dir_all(dir).unwrap();
}
