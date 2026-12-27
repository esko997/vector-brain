//! `vector-sim`: Headless physics + sensor + camera simulator & Monte Carlo docking benchmark.
//!
//! Run: `cargo run --release -p vector-sim -- --svg /tmp/vector-sim-report.svg`

mod camera_fixture;
mod field_tray;
mod pivot;
mod render;
mod sim;
mod stream;
mod table_return;
mod train_cnn;
mod wheel_guard;
mod world;

use render::{PairedTagRender, OBSOLETE_TAG_WORD};
use sim::{
    run_homing_dock_trial, HardwareProfile, LipExercise, LipProfile, RampProfile, SeatProfile,
    SimConfig, TrialResult,
};
use world::World;

fn build_benchmark_suite() -> Vec<(World, SimConfig)> {
    let mut cases = Vec::new();

    // Suite 1: Angled near dock (0.5m..1.0m away, ±55° off-axis — tests side-rail alignment!)
    let w1 = World::living_room(85.0);
    for (i, &(x, y, yaw)) in [
        (520.0, 260.0, 2.5f32),
        (560.0, -290.0, -2.4),
        (780.0, 420.0, 1.8),
        (740.0, -450.0, -1.7),
        (450.0, 380.0, 0.3),
        (880.0, 120.0, -0.5),
    ]
    .iter()
    .enumerate()
    {
        cases.push((
            w1.clone(),
            SimConfig {
                scenario: "angled_near_dock".to_string(),
                seed: 100 + i as u64,
                start_x_mm: x,
                start_y_mm: y,
                start_yaw_rad: yaw,
                odom_err_x_mm: if i % 2 == 0 { 45.0 } else { -55.0 },
                odom_err_y_mm: if i % 3 == 0 { -50.0 } else { 40.0 },
                odom_err_yaw_rad: if i % 2 == 0 { 0.08 } else { -0.10 },
                left_wheel_scale: 0.97 + (i as f32) * 0.01,
                right_wheel_scale: 1.02 - (i as f32) * 0.008,
                gyro_bias_dps: if i % 2 == 0 { 0.35 } else { -0.45 },
                start_head_pitch_rad: -0.25,
                start_lift: 0.1,
                breadcrumbs: vec![(0.0, 0.0), (260.0, 0.0), (x, y)],
                max_sim_secs: 65.0,
                camera_delay_ticks: 2,
                battery_volts: 3.92,
                one_wheel_stiction: 0.35,
                tof_lift_crosstalk: true,
                tread_slip_on_collision: true,
                direct_dock: false,
                trace: false,
                hardware: None,
            },
        ));
    }

    // Suite 2: Across living room with coffee-table legs & realistic odometry drift
    let w2 = World::living_room(80.0);
    for (i, &(x, y, yaw)) in [
        (1600.0, 620.0, 0.4f32),
        (2100.0, 580.0, 2.1),
        (1500.0, -520.0, -0.9),
        (2250.0, 80.0, 3.0),
        (1350.0, 820.0, -1.5),
        (950.0, -650.0, 1.2),
    ]
    .iter()
    .enumerate()
    {
        cases.push((
            w2.clone(),
            SimConfig {
                scenario: "living_room_drift".to_string(),
                seed: 200 + i as u64,
                start_x_mm: x,
                start_y_mm: y,
                start_yaw_rad: yaw,
                odom_err_x_mm: (i as f32 - 2.5) * 35.0,
                odom_err_y_mm: ((i % 3) as f32 - 1.0) * 60.0,
                odom_err_yaw_rad: (i as f32 - 2.5) * 0.05,
                left_wheel_scale: 0.96,
                right_wheel_scale: 1.03,
                gyro_bias_dps: 0.4,
                start_head_pitch_rad: -0.30,
                start_lift: 0.0,
                breadcrumbs: vec![
                    (0.0, 0.0),
                    (260.0, 0.0),
                    (650.0, 400.0),
                    (1100.0, 520.0),
                    (x, y),
                ],
                max_sim_secs: 90.0,
                camera_delay_ticks: 2,
                battery_volts: 3.92,
                one_wheel_stiction: 0.35,
                tof_lift_crosstalk: true,
                tread_slip_on_collision: true,
                direct_dock: false,
                trace: false,
                hardware: None,
            },
        ));
    }

    // Suite 3: Pitch-dark night room (0 lux — exercises FullWhite headlamp + adaptive chevron!)
    let w3 = World::living_room(3.0);
    for (i, &(x, y, yaw)) in [
        (600.0, 180.0, 2.8f32),
        (750.0, -240.0, -2.6),
        (950.0, 380.0, 1.2),
        (1200.0, 520.0, 0.0),
        (500.0, -340.0, 0.7),
        (820.0, 50.0, -1.4),
    ]
    .iter()
    .enumerate()
    {
        cases.push((
            w3.clone(),
            SimConfig {
                scenario: "pitch_dark_night".to_string(),
                seed: 300 + i as u64,
                start_x_mm: x,
                start_y_mm: y,
                start_yaw_rad: yaw,
                odom_err_x_mm: 55.0,
                odom_err_y_mm: -45.0,
                odom_err_yaw_rad: 0.10,
                left_wheel_scale: 0.97,
                right_wheel_scale: 1.02,
                gyro_bias_dps: -0.3,
                start_head_pitch_rad: -0.35,
                start_lift: 0.55, // Raised lift blocking camera! PrePosture must lower it!
                breadcrumbs: vec![(0.0, 0.0), (260.0, 0.0), (x, y)],
                max_sim_secs: 75.0,
                camera_delay_ticks: 2,
                battery_volts: 3.92,
                one_wheel_stiction: 0.35,
                tof_lift_crosstalk: true,
                tread_slip_on_collision: true,
                direct_dock: false,
                trace: false,
                hardware: None,
            },
        ));
    }

    // Suite 4: Two-room doorway backtrack with breadcrumbs & stair cliff nearby
    let w4 = World::two_room_doorway(75.0);
    for (i, &(x, y, yaw)) in [
        (1750.0, 220.0, 0.2f32),
        (1850.0, -250.0, 1.9),
        (1650.0, 480.0, -2.5),
        (2200.0, 320.0, 3.0),
        (1550.0, -450.0, 0.8),
        (1900.0, 720.0, -1.6),
    ]
    .iter()
    .enumerate()
    {
        cases.push((
            w4.clone(),
            SimConfig {
                scenario: "two_room_doorway".to_string(),
                seed: 400 + i as u64,
                start_x_mm: x,
                start_y_mm: y,
                start_yaw_rad: yaw,
                odom_err_x_mm: 40.0,
                odom_err_y_mm: 35.0,
                odom_err_yaw_rad: 0.06,
                left_wheel_scale: 0.98,
                right_wheel_scale: 1.02,
                gyro_bias_dps: 0.25,
                start_head_pitch_rad: 0.0,
                start_lift: 0.0,
                breadcrumbs: vec![
                    (0.0, 0.0),
                    (260.0, 0.0),
                    (650.0, 120.0),
                    (1050.0, 220.0),
                    (1450.0, 220.0),
                    (x, y),
                ],
                max_sim_secs: 110.0,
                camera_delay_ticks: 2,
                battery_volts: 3.92,
                one_wheel_stiction: 0.35,
                tof_lift_crosstalk: true,
                tread_slip_on_collision: true,
                direct_dock: false,
                trace: false,
                hardware: None,
            },
        ));
    }

    // Suite 5: Picked up & dropped with NO breadcrumbs, raised lift, pitched-down head
    let w5 = World::living_room(70.0);
    for (i, &(x, y, yaw)) in [
        (650.0, 500.0, 0.0f32),
        (820.0, -480.0, 1.5),
        (1050.0, 620.0, -0.8),
        (920.0, -120.0, 2.2),
        (480.0, -420.0, -2.8),
        (720.0, 280.0, 1.1),
    ]
    .iter()
    .enumerate()
    {
        cases.push((
            w5.clone(),
            SimConfig {
                scenario: "carried_no_crumbs".to_string(),
                seed: 500 + i as u64,
                start_x_mm: x,
                start_y_mm: y,
                start_yaw_rad: yaw,
                odom_err_x_mm: -70.0,
                odom_err_y_mm: 65.0,
                odom_err_yaw_rad: -0.14,
                left_wheel_scale: 0.96,
                right_wheel_scale: 1.04,
                gyro_bias_dps: -0.5,
                start_head_pitch_rad: -0.35,
                start_lift: 0.65,
                breadcrumbs: Vec::new(),
                max_sim_secs: 80.0,
                camera_delay_ticks: 2,
                battery_volts: 3.92,
                one_wheel_stiction: 0.35,
                tof_lift_crosstalk: true,
                tread_slip_on_collision: true,
                direct_dock: false,
                trace: false,
                hardware: None,
            },
        ));
    }

    // Suite 6: Narrow 34cm furniture alcove ("garage tunnel") opening into sunlit living room!
    let w6 = World::narrow_alcove_dock(35.0);
    for (i, &(x, y, yaw)) in [
        (720.0, 260.0, 2.3f32),
        (780.0, -340.0, -2.1),
        (950.0, 480.0, 1.5),
        (880.0, -520.0, -1.4),
        (600.0, 50.0, 0.2),
        (1150.0, -180.0, 3.0),
    ]
    .iter()
    .enumerate()
    {
        cases.push((
            w6.clone(),
            SimConfig {
                scenario: "narrow_alcove_dock".to_string(),
                seed: 600 + i as u64,
                start_x_mm: x,
                start_y_mm: y,
                start_yaw_rad: yaw,
                odom_err_x_mm: if i % 2 == 0 { 45.0 } else { -45.0 },
                odom_err_y_mm: if i % 3 == 0 { -40.0 } else { 40.0 },
                odom_err_yaw_rad: if i % 2 == 0 { 0.08 } else { -0.08 },
                left_wheel_scale: 0.97 + (i as f32) * 0.008,
                right_wheel_scale: 1.02 - (i as f32) * 0.006,
                gyro_bias_dps: if i % 2 == 0 { 0.35 } else { -0.35 },
                start_head_pitch_rad: -0.25,
                start_lift: 0.15,
                breadcrumbs: vec![(0.0, 0.0), (460.0, 0.0), (x, y)],
                max_sim_secs: 80.0,
                camera_delay_ticks: 2,
                battery_volts: 3.92,
                one_wheel_stiction: 0.35,
                tof_lift_crosstalk: true,
                tread_slip_on_collision: true,
                direct_dock: false,
                trace: false,
                hardware: None,
            },
        ));
    }

    // Suite 7: Real 4-legged open end table + wicker basket + shag rug + 300ms cam delay + tread slip!
    let w7 = World::alcove_4leg_table(42.0);
    for (i, &(x, y, yaw)) in [
        (680.0, 240.0, 2.4f32),
        (740.0, -320.0, -2.2),
        (560.0, -140.0, 2.9),
        (880.0, -440.0, -1.5),
        (620.0, 80.0, 0.4),
        (1050.0, 220.0, 3.0),
    ]
    .iter()
    .enumerate()
    {
        cases.push((
            w7.clone(),
            SimConfig {
                scenario: "alcove_4leg_table".to_string(),
                seed: 700 + i as u64,
                start_x_mm: x,
                start_y_mm: y,
                start_yaw_rad: yaw,
                odom_err_x_mm: if i % 2 == 0 { 65.0 } else { -60.0 },
                odom_err_y_mm: if i % 3 == 0 { -55.0 } else { 55.0 },
                odom_err_yaw_rad: if i % 2 == 0 { 0.12 } else { -0.12 },
                left_wheel_scale: 0.96 + (i as f32) * 0.01,
                right_wheel_scale: 1.03 - (i as f32) * 0.008,
                gyro_bias_dps: if i % 2 == 0 { 0.45 } else { -0.45 },
                start_head_pitch_rad: -0.25,
                start_lift: 0.10,
                breadcrumbs: vec![(0.0, 0.0), (460.0, 0.0), (x, y)],
                max_sim_secs: 90.0,
                camera_delay_ticks: 3, // 300ms real JPEG+WiFi+decode lag
                battery_volts: 3.84,
                one_wheel_stiction: 0.36,
                tof_lift_crosstalk: true,
                tread_slip_on_collision: true,
                direct_dock: false,
                trace: false,
                hardware: None,
            },
        ));
    }

    // Suite 8: Low battery (3.66V torque sag) + 300ms camera lag + 0.36 one-wheel stiction
    let w8 = World::alcove_4leg_table(55.0);
    for (i, &(x, y, yaw)) in [
        (520.0, 180.0, 2.7f32),
        (580.0, -220.0, -2.5),
        (720.0, 290.0, 1.9),
        (680.0, -260.0, -1.8),
        (460.0, 40.0, 3.0),
        (820.0, -100.0, 0.3),
    ]
    .iter()
    .enumerate()
    {
        cases.push((
            w8.clone(),
            SimConfig {
                scenario: "low_battery_366v".to_string(),
                seed: 800 + i as u64,
                start_x_mm: x,
                start_y_mm: y,
                start_yaw_rad: yaw,
                odom_err_x_mm: if i % 2 == 0 { 50.0 } else { -50.0 },
                odom_err_y_mm: if i % 2 == 0 { -45.0 } else { 45.0 },
                odom_err_yaw_rad: if i % 2 == 0 { 0.10 } else { -0.10 },
                left_wheel_scale: 0.96,
                right_wheel_scale: 1.03,
                gyro_bias_dps: -0.4,
                start_head_pitch_rad: -0.25,
                start_lift: 0.05,
                breadcrumbs: vec![(0.0, 0.0), (460.0, 0.0), (x, y)],
                max_sim_secs: 95.0,
                camera_delay_ticks: 3,
                battery_volts: 3.66,
                one_wheel_stiction: 0.36,
                tof_lift_crosstalk: true,
                tread_slip_on_collision: true,
                direct_dock: false,
                trace: false,
                hardware: None,
            },
        ));
    }

    // Suite 9: Extreme off-axis & large odometry drift (110mm, 14 deg) + 300ms cam lag + tread slip!
    let w9 = World::living_room(65.0);
    for (i, &(x, y, yaw)) in [
        (420.0, 340.0, 2.2f32),
        (440.0, -350.0, -2.1),
        (650.0, 520.0, 1.6),
        (640.0, -510.0, -1.5),
        (360.0, 260.0, -0.5),
        (380.0, -270.0, 0.5),
    ]
    .iter()
    .enumerate()
    {
        cases.push((
            w9.clone(),
            SimConfig {
                scenario: "high_latency_slip".to_string(),
                seed: 900 + i as u64,
                start_x_mm: x,
                start_y_mm: y,
                start_yaw_rad: yaw,
                odom_err_x_mm: if i % 2 == 0 { 110.0 } else { -110.0 },
                odom_err_y_mm: if i % 3 == 0 { -105.0 } else { 105.0 },
                odom_err_yaw_rad: if i % 2 == 0 { 0.24 } else { -0.24 },
                left_wheel_scale: 0.95,
                right_wheel_scale: 1.04,
                gyro_bias_dps: 0.55,
                start_head_pitch_rad: -0.30,
                start_lift: 0.20,
                breadcrumbs: Vec::new(),
                max_sim_secs: 90.0,
                camera_delay_ticks: 3,
                battery_volts: 3.74,
                one_wheel_stiction: 0.36,
                tof_lift_crosstalk: true,
                tread_slip_on_collision: true,
                direct_dock: false,
                trace: false,
                hardware: None,
            },
        ));
    }

    cases
}

fn write_svg_report(path: &str, world: &World, results: &[TrialResult]) {
    let mut svg = String::new();
    svg.push_str(r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="-200 -1550 3850 3100" width="960" height="775" style="background:#0b0f14">"#);
    svg.push('\n');
    // Flip Y so +Y is up
    svg.push_str(r#"<g transform="scale(1,-1)">"#);
    for o in &world.obstacles {
        let fill = if o.label.starts_with("dock") { "#00e5a8" } else { "#334155" };
        svg.push_str(&format!(
            r#"<rect x="{:.1}" y="{:.1}" width="{:.1}" height="{:.1}" fill="{}" opacity="0.85"/>"#,
            o.x0,
            o.y0,
            o.x1 - o.x0,
            o.y1 - o.y0,
            fill
        ));
    }
    svg.push_str(r##"<circle cx="0" cy="0" r="28" fill="#00e5a8"/>"##);
    svg.push_str(r##"<circle cx="260" cy="0" r="16" fill="none" stroke="#38bdf8" stroke-width="6"/>"##);
    for r in results {
        let col = if r.docked { "#22c55e" } else { "#ef4444" };
        let pts: Vec<String> = r
            .trajectory
            .iter()
            .map(|(x, y)| format!("{:.1},{:.1}", x, y))
            .collect();
        svg.push_str(&format!(
            r#"<polyline points="{}" fill="none" stroke="{}" stroke-width="10" opacity="0.72"/>"#,
            pts.join(" "),
            col
        ));
        if let Some(&(ex, ey)) = r.trajectory.last() {
            svg.push_str(&format!(
                r#"<circle cx="{:.1}" cy="{:.1}" r="18" fill="{}"/>"#,
                ex, ey, col
            ));
        }
    }
    svg.push_str("</g></svg>\n");
    let _ = std::fs::write(path, svg);
}

/// Separate stress suite. The first three starts use reported profile-1
/// odometry as hypothetical initial conditions, not measured ground truth.
fn direct_alcove_suite() -> Vec<(World, SimConfig)> {
    let starts = [(179.,39.,163_f32), (166.,60.,164.), (165.,26.,125.),
                  (195.,0.,180.), (195.,-54.,197.), (195.,29.,193.)];
    build_benchmark_suite().into_iter()
        .filter(|(_, c)| c.scenario == "alcove_4leg_table")
        .zip(starts).enumerate().map(|(i, ((_, mut c), (x,y,yaw)))| {
            c.scenario = "direct_dim_alcove".into();
            c.direct_dock = true;
            c.seed = 1000 + i as u64;
            c.start_x_mm = x;
            c.start_y_mm = y;
            c.start_yaw_rad = yaw.to_radians();
            c.odom_err_x_mm = 0.;
            c.odom_err_y_mm = 0.;
            c.odom_err_yaw_rad = 0.;
            c.breadcrumbs.clear();
            c.max_sim_secs = 105.;
            (World::alcove_4leg_table(8.), c)
        }).collect()
}

/// Opt-in hardware alcove stress suite (`--hardware-alcove`): 10 deterministic seeds reproducing
/// Gate 2 near-dock starts with measured wheel asymmetry (R/L ~1.18-1.22, wheelbase ~84mm),
/// 3-4 Hz camera cadence with 300-600ms repeated-frame intervals, dim alcove luma cap,
/// flat-floor high rear cliffs with intermittent lateral IMU shocks, ramp cliff/pitch drop,
/// one-wheel rail-snag edge cases, and momentary brake-contact bounce.
/// Rail/chassis clearance (±10mm) and ramp lip dimensions are provisional pending caliper verification.
fn hardware_alcove_suite() -> Vec<(World, SimConfig)> {
    struct SeedSpec {
        seed: u64,
        label: &'static str,
        x_mm: f32,
        y_mm: f32,
        yaw_deg: f32,
        left_scale: f32,
        right_scale: f32,
        wheelbase_mm: f32,
        cam_delay_ticks: usize,
        intervals: [u64; 8],
        shock_period: u64,
        shock_phase: u64,
        shock_g: f32,
        momentary_bounce_ticks: Option<u32>,
        bounce_to_partial: bool,
    }

    let specs = [
        SeedSpec {
            seed: 1100,
            label: "gate2_head_on",
            x_mm: 195.0,
            y_mm: 0.0,
            yaw_deg: 180.0,
            left_scale: 0.91,
            right_scale: 1.09,
            wheelbase_mm: 84.0,
            cam_delay_ticks: 2,
            intervals: [3, 3, 3, 4, 3, 5, 3, 4],
            shock_period: 17,
            shock_phase: 6,
            shock_g: 0.25,
            momentary_bounce_ticks: None,
            bounce_to_partial: false,
        },
        SeedSpec {
            seed: 1101,
            label: "standoff_slight_offset",
            x_mm: 210.0,
            y_mm: -8.0,
            yaw_deg: -172.0,
            left_scale: 0.905,
            right_scale: 1.095,
            wheelbase_mm: 83.0,
            cam_delay_ticks: 2,
            intervals: [3, 3, 4, 3, 5, 3, 4, 6],
            shock_period: 19,
            shock_phase: 5,
            shock_g: 0.24,
            momentary_bounce_ticks: None,
            bounce_to_partial: false,
        },
        SeedSpec {
            seed: 1102,
            label: "angled_right_alcove",
            x_mm: 230.0,
            y_mm: -35.0,
            yaw_deg: -162.0,
            left_scale: 0.915,
            right_scale: 1.085,
            wheelbase_mm: 85.0,
            cam_delay_ticks: 2,
            intervals: [3, 4, 3, 3, 5, 3, 3, 6],
            shock_period: 16,
            shock_phase: 7,
            shock_g: 0.26,
            momentary_bounce_ticks: None,
            bounce_to_partial: false,
        },
        SeedSpec {
            seed: 1103,
            label: "turned_acquire_near",
            x_mm: 238.0,
            y_mm: 7.0,
            yaw_deg: -120.0,
            left_scale: 0.91,
            right_scale: 1.09,
            wheelbase_mm: 84.0,
            cam_delay_ticks: 2,
            intervals: [3, 3, 3, 4, 3, 5, 3, 4],
            shock_period: 18,
            shock_phase: 4,
            shock_g: 0.25,
            momentary_bounce_ticks: None,
            bounce_to_partial: false,
        },
        SeedSpec {
            seed: 1104,
            label: "left_offset_high_asym",
            x_mm: 179.0,
            y_mm: 39.0,
            yaw_deg: 163.0,
            left_scale: 0.90,
            right_scale: 1.10,
            wheelbase_mm: 82.0,
            cam_delay_ticks: 2,
            intervals: [3, 3, 4, 3, 5, 3, 4, 5],
            shock_period: 21,
            shock_phase: 8,
            shock_g: 0.24,
            momentary_bounce_ticks: None,
            bounce_to_partial: false,
        },
        SeedSpec {
            seed: 1105,
            label: "deep_left_high_lag",
            x_mm: 166.0,
            y_mm: 60.0,
            yaw_deg: 164.0,
            left_scale: 0.91,
            right_scale: 1.09,
            wheelbase_mm: 84.0,
            cam_delay_ticks: 3,
            intervals: [3, 3, 4, 3, 5, 3, 4, 6],
            shock_period: 23,
            shock_phase: 9,
            shock_g: 0.25,
            momentary_bounce_ticks: None,
            bounce_to_partial: false,
        },
        SeedSpec {
            seed: 1106,
            label: "rail_snag_left_edge",
            x_mm: 185.0,
            y_mm: 28.0,
            yaw_deg: 174.0,
            left_scale: 0.90,
            right_scale: 1.10,
            wheelbase_mm: 83.0,
            cam_delay_ticks: 2,
            intervals: [3, 3, 4, 3, 4, 3, 5, 3],
            shock_period: 25,
            shock_phase: 11,
            shock_g: 0.23,
            momentary_bounce_ticks: None,
            bounce_to_partial: false,
        },
        SeedSpec {
            seed: 1107,
            label: "rail_snag_right_edge",
            x_mm: 185.0,
            y_mm: -28.0,
            yaw_deg: -174.0,
            left_scale: 0.92,
            right_scale: 1.09,
            wheelbase_mm: 85.0,
            cam_delay_ticks: 2,
            intervals: [3, 3, 4, 3, 4, 3, 5, 3],
            shock_period: 25,
            shock_phase: 11,
            shock_g: 0.23,
            momentary_bounce_ticks: None,
            bounce_to_partial: false,
        },
        SeedSpec {
            seed: 1108,
            label: "floor_shock_storm",
            x_mm: 205.0,
            y_mm: 12.0,
            yaw_deg: 176.0,
            left_scale: 0.91,
            right_scale: 1.09,
            wheelbase_mm: 84.0,
            cam_delay_ticks: 2,
            intervals: [3, 3, 3, 4, 3, 5, 3, 6],
            shock_period: 9,
            shock_phase: 3,
            shock_g: 0.26,
            momentary_bounce_ticks: None,
            bounce_to_partial: false,
        },
        SeedSpec {
            seed: 1109,
            label: "brake_bounce_partial",
            x_mm: 195.0,
            y_mm: 4.0,
            yaw_deg: 179.0,
            left_scale: 0.91,
            right_scale: 1.09,
            wheelbase_mm: 84.0,
            cam_delay_ticks: 2,
            intervals: [3, 3, 3, 4, 3, 4, 3, 5],
            shock_period: 29,
            shock_phase: 13,
            shock_g: 0.23,
            momentary_bounce_ticks: Some(2),
            bounce_to_partial: true,
        },
    ];

    specs
        .into_iter()
        .map(|s| {
            let hw = HardwareProfile {
                label: s.label,
                wheelbase_mm: s.wheelbase_mm,
                frame_intervals_ticks: s.intervals,
                floor_shock_period_ticks: s.shock_period,
                floor_shock_phase_ticks: s.shock_phase,
                floor_shock_g: s.shock_g,
                momentary_bounce_ticks: s.momentary_bounce_ticks,
                bounce_to_partial: s.bounce_to_partial,
                ..HardwareProfile::default()
            };
            let cfg = SimConfig {
                scenario: "hardware_alcove".to_string(),
                seed: s.seed,
                start_x_mm: s.x_mm,
                start_y_mm: s.y_mm,
                start_yaw_rad: s.yaw_deg.to_radians(),
                odom_err_x_mm: 0.0,
                odom_err_y_mm: 0.0,
                odom_err_yaw_rad: 0.0,
                left_wheel_scale: s.left_scale,
                right_wheel_scale: s.right_scale,
                gyro_bias_dps: if s.seed % 2 == 0 { 0.35 } else { -0.35 },
                start_head_pitch_rad: -0.25,
                start_lift: 0.10,
                breadcrumbs: Vec::new(),
                max_sim_secs: 115.0,
                camera_delay_ticks: s.cam_delay_ticks,
                battery_volts: 3.84,
                one_wheel_stiction: 0.36,
                tof_lift_crosstalk: true,
                tread_slip_on_collision: true,
                direct_dock: true,
                trace: false,
                hardware: Some(hw),
            };
            (World::alcove_4leg_table(8.0), cfg)
        })
        .collect()
}

/// Opt-in tray-stripe and head-settling alcove stress suite (`--stripe-alcove`):
/// 7 deterministic standoff seeds (`1200..=1206`) on top of the hardware alcove physics
/// (34 mm lens lever arm, measured R/L tread asymmetry, 3-4 Hz repeated frames, dim luma cap),
/// adding projected dock tray-stripe geometry (`PROVISIONAL_STRIPE_WIDTH_MM`), measured head
/// motor pulse speed (`~8.2 rad/s` at 1.0 PWM, ~0.256 rad over 65 ms at 0.48 PWM), and
/// IMU-pitch coupling. Not active for legacy, `--direct-alcove`, or `--hardware-alcove` suites.
/// Simulation geometry is provisional and not hardware ground truth.
fn stripe_alcove_suite() -> Vec<(World, SimConfig)> {
    struct StripeSeed {
        seed: u64,
        label: &'static str,
        x_mm: f32,
        y_mm: f32,
        yaw_deg: f32,
        start_head_pitch_rad: f32,
        tray_contrast_scale: f32,
        intervals: [u64; 8],
    }

    let specs = [
        StripeSeed {
            seed: 1200,
            label: "stripe_head_on",
            x_mm: 215.0,
            y_mm: 0.0,
            yaw_deg: 180.0,
            start_head_pitch_rad: -0.082,
            tray_contrast_scale: 1.0,
            intervals: [3, 3, 3, 4, 3, 5, 3, 4],
        },
        StripeSeed {
            seed: 1201,
            label: "stripe_offset_pos15",
            x_mm: 216.0,
            y_mm: 15.0,
            yaw_deg: -176.0,
            start_head_pitch_rad: -0.25,
            tray_contrast_scale: 1.0,
            intervals: [3, 3, 4, 3, 5, 3, 4, 5],
        },
        StripeSeed {
            seed: 1202,
            label: "stripe_offset_neg15",
            x_mm: 216.0,
            y_mm: -15.0,
            yaw_deg: 176.0,
            start_head_pitch_rad: 0.42,
            tray_contrast_scale: 1.0,
            intervals: [3, 4, 3, 3, 5, 3, 4, 5],
        },
        StripeSeed {
            seed: 1203,
            label: "stripe_offset_pos30",
            x_mm: 220.0,
            y_mm: 30.0,
            yaw_deg: -174.0,
            start_head_pitch_rad: -0.082,
            tray_contrast_scale: 1.0,
            intervals: [3, 3, 3, 4, 3, 5, 3, 6],
        },
        StripeSeed {
            seed: 1204,
            label: "stripe_offset_neg30",
            x_mm: 220.0,
            y_mm: -30.0,
            yaw_deg: 174.0,
            start_head_pitch_rad: -0.082,
            tray_contrast_scale: 1.0,
            intervals: [3, 3, 3, 4, 3, 5, 3, 6],
        },
        StripeSeed {
            seed: 1205,
            label: "stripe_clipped_close",
            x_mm: 80.0,
            y_mm: 8.0,
            yaw_deg: -176.0,
            start_head_pitch_rad: -0.082,
            tray_contrast_scale: 1.0,
            intervals: [3, 3, 4, 3, 4, 3, 5, 3],
        },
        StripeSeed {
            seed: 1206,
            label: "stripe_low_contrast_neg",
            x_mm: 215.0,
            y_mm: 12.0,
            yaw_deg: -177.0,
            start_head_pitch_rad: -0.082,
            tray_contrast_scale: 0.04,
            intervals: [3, 3, 3, 4, 3, 5, 3, 4],
        },
    ];

    specs
        .into_iter()
        .map(|s| {
            let hw = HardwareProfile {
                label: s.label,
                frame_intervals_ticks: s.intervals,
                render_tray_stripe: true,
                tray_contrast_scale: s.tray_contrast_scale,
                head_speed_rad_s: 8.2,
                imu_follows_head_pitch: true,
                ..HardwareProfile::default()
            };
            let cfg = SimConfig {
                scenario: "stripe_alcove".to_string(),
                seed: s.seed,
                start_x_mm: s.x_mm,
                start_y_mm: s.y_mm,
                start_yaw_rad: s.yaw_deg.to_radians(),
                odom_err_x_mm: 0.0,
                odom_err_y_mm: 0.0,
                odom_err_yaw_rad: 0.0,
                left_wheel_scale: 0.91,
                right_wheel_scale: 1.09,
                gyro_bias_dps: if s.seed % 2 == 0 { 0.35 } else { -0.35 },
                start_head_pitch_rad: s.start_head_pitch_rad,
                start_lift: 0.10,
                breadcrumbs: Vec::new(),
                max_sim_secs: 115.0,
                camera_delay_ticks: 2,
                battery_volts: 3.84,
                one_wheel_stiction: 0.36,
                tof_lift_crosstalk: true,
                tread_slip_on_collision: true,
                direct_dock: true,
                trace: false,
                hardware: Some(hw),
            };
            (World::alcove_4leg_table(8.0), cfg)
        })
        .collect()
}

/// Opt-in ramp-transition alcove stress suite (`--ramp-alcove`):
/// 9 deterministic seeds (`1300..=1308`) layering detailed per-sensor rear/front IR transitions
/// (floor -> black front lip -> bright gray center stripe -> dark channel/bay -> rail-lifted air gap),
/// transient floor/lip lateral bumps vs. sustained rail-climb roll, low-roll ramp-twist yaw
/// deflection, nose-down ramp-bridge pitch, and outward reverse ToF floor-return physics onto
/// the `--stripe-alcove` hardware model. Includes explicit positive, stress, and negative controls.
/// Not active for legacy, `--direct-alcove`, `--hardware-alcove`, or `--stripe-alcove` suites.
fn ramp_alcove_suite() -> Vec<(World, SimConfig)> {
    struct RampSeed {
        seed: u64,
        label: &'static str,
        x_mm: f32,
        y_mm: f32,
        yaw_deg: f32,
        start_head_pitch_rad: f32,
        tray_contrast_scale: f32,
        intervals: [u64; 8],
        ramp: RampProfile,
    }

    let specs = [
        RampSeed {
            seed: 1300,
            label: "ramp_clean_center",
            x_mm: 215.0,
            y_mm: 0.0,
            yaw_deg: 180.0,
            start_head_pitch_rad: -0.082,
            tray_contrast_scale: 1.0,
            intervals: [3, 3, 3, 4, 3, 5, 3, 4],
            ramp: RampProfile::default(),
        },
        RampSeed {
            seed: 1301,
            label: "ramp_transient_floor_bump",
            x_mm: 215.0,
            y_mm: 4.0,
            yaw_deg: -179.0,
            start_head_pitch_rad: -0.082,
            tray_contrast_scale: 1.0,
            intervals: [3, 3, 4, 3, 4, 3, 5, 3],
            ramp: RampProfile {
                extra_floor_bump_at_x: Some((160.0, 0.24)),
                ..RampProfile::default()
            },
        },
        RampSeed {
            seed: 1302,
            label: "ramp_lip_bump_and_asymmetry",
            x_mm: 218.0,
            y_mm: 14.0,
            yaw_deg: -176.0,
            start_head_pitch_rad: -0.082,
            tray_contrast_scale: 1.0,
            intervals: [3, 3, 4, 3, 5, 3, 4, 5],
            ramp: RampProfile {
                // >0.20g transient lip bump with confirmed tray exercises on-ramp RollBrake recheck.
                lip_bump_g: 0.24,
                lip_bump_on_both_rear: true,
                rail_deflect_rad_s: 0.25,
                ..RampProfile::default()
            },
        },
        RampSeed {
            seed: 1303,
            label: "ramp_offset_pos30_align",
            x_mm: 220.0,
            y_mm: 30.0,
            yaw_deg: -174.0,
            start_head_pitch_rad: -0.082,
            tray_contrast_scale: 1.0,
            intervals: [3, 3, 3, 4, 3, 5, 3, 6],
            ramp: RampProfile {
                rail_deflect_rad_s: 0.20,
                ..RampProfile::default()
            },
        },
        RampSeed {
            seed: 1304,
            label: "ramp_offset_neg30_align",
            x_mm: 220.0,
            y_mm: -30.0,
            yaw_deg: 174.0,
            start_head_pitch_rad: -0.082,
            tray_contrast_scale: 1.0,
            intervals: [3, 3, 3, 4, 3, 5, 3, 6],
            ramp: RampProfile {
                rail_deflect_rad_s: 0.20,
                ..RampProfile::default()
            },
        },
        RampSeed {
            seed: 1305,
            label: "ramp_neg_sustained_rail_climb",
            x_mm: 205.0,
            y_mm: 2.0,
            yaw_deg: 180.0,
            start_head_pitch_rad: -0.082,
            tray_contrast_scale: 0.04,
            intervals: [3, 3, 4, 3, 4, 3, 5, 3],
            ramp: RampProfile {
                // No lip bump: pivot scrub carries reverse cleanly onto the left (+Y) rail mouth
                // (y ~ +23 mm, shallow bridge_frac < 0.48) to exercise sustained -0.26g roll + lifted IR.
                lip_bump_g: 0.0,
                spin_scrub_y_mm: 23.0,
                rail_deflect_rad_s: 0.20,
                ..RampProfile::default()
            },
        },
        RampSeed {
            seed: 1306,
            label: "ramp_neg_low_roll_twist",
            x_mm: 205.0,
            y_mm: 0.0,
            yaw_deg: 180.0,
            start_head_pitch_rad: -0.082,
            tray_contrast_scale: 0.04,
            intervals: [3, 3, 4, 3, 4, 3, 5, 3],
            ramp: RampProfile {
                // Pivot scrub carries reverse onto the right (-Y) rail mouth (y ~ -21.5 mm,
                // shallow bridge_frac < 0.48) with flat roll (<0.08g), darkened rear IR (<=210),
                // and yaw twist crossing 8 deg before 15 deg so `ramp_twist` fires cleanly.
                low_roll_ramp_twist: true,
                spin_scrub_y_mm: -21.5,
                rail_deflect_rad_s: 0.50,
                ..RampProfile::default()
            },
        },
        RampSeed {
            seed: 1307,
            label: "ramp_neg_bridge_tof_pullout",
            x_mm: 205.0,
            y_mm: 0.0,
            yaw_deg: 180.0,
            start_head_pitch_rad: -0.082,
            tray_contrast_scale: 0.04,
            intervals: [3, 3, 3, 4, 3, 5, 3, 4],
            ramp: RampProfile {
                // Pivot scrub (+15.5 mm) snags left rail deeper on the ramp bridge (x ~ 50 mm,
                // bridge_frac >= 0.48) where outward ToF persists < 105 mm -> `pullout_blocked`.
                bridge_pitch_drop_rad: 0.40,
                spin_scrub_y_mm: 15.5,
                rail_deflect_rad_s: 0.25,
                ..RampProfile::default()
            },
        },
        RampSeed {
            seed: 1308,
            label: "ramp_neg_lip_roll_false_abort",
            x_mm: 212.0,
            y_mm: 6.0,
            yaw_deg: -178.0,
            start_head_pitch_rad: -0.082,
            tray_contrast_scale: 0.04,
            intervals: [3, 3, 3, 4, 3, 5, 3, 4],
            ramp: RampProfile {
                lip_bump_g: 0.26,
                ..RampProfile::default()
            },
        },
    ];

    specs
        .into_iter()
        .map(|s| {
            let hw = HardwareProfile {
                label: s.label,
                frame_intervals_ticks: s.intervals,
                floor_cliffs: [700, 835, 650, 695],
                render_tray_stripe: true,
                tray_contrast_scale: s.tray_contrast_scale,
                head_speed_rad_s: 8.2,
                imu_follows_head_pitch: true,
                ramp_model: Some(s.ramp),
                ..HardwareProfile::default()
            };
            let cfg = SimConfig {
                scenario: "ramp_alcove".to_string(),
                seed: s.seed,
                start_x_mm: s.x_mm,
                start_y_mm: s.y_mm,
                start_yaw_rad: s.yaw_deg.to_radians(),
                odom_err_x_mm: 0.0,
                odom_err_y_mm: 0.0,
                odom_err_yaw_rad: 0.0,
                left_wheel_scale: 0.91,
                right_wheel_scale: 1.09,
                gyro_bias_dps: if s.seed % 2 == 0 { 0.35 } else { -0.35 },
                start_head_pitch_rad: s.start_head_pitch_rad,
                start_lift: 0.10,
                breadcrumbs: Vec::new(),
                max_sim_secs: 115.0,
                camera_delay_ticks: 2,
                battery_volts: 3.84,
                one_wheel_stiction: 0.36,
                tof_lift_crosstalk: true,
                tread_slip_on_collision: true,
                direct_dock: true,
                trace: false,
                hardware: Some(hw),
            };
            (World::alcove_4leg_table(8.0), cfg)
        })
        .collect()
}

/// Opt-in upper-lip brake oscillation & apron-seating suite (`--seat-alcove`):
/// 3 deterministic seeds (`1400..=1402`) exercising `nav_core/seat.rs` (`settling_apron` ->
/// `seating_apron` bounded straight pulses) without modifying any prior suite (legacy 54,
/// `--direct-alcove`, `--hardware-alcove`, `--stripe-alcove`, or `--ramp-alcove`).
fn seat_alcove_suite() -> Vec<(World, SimConfig)> {
    struct SeatSeed {
        seed: u64,
        label: &'static str,
        seat: SeatProfile,
    }

    let specs = [
        SeatSeed {
            seed: 1400,
            label: "seat_apron_oscillation_dock",
            seat: SeatProfile::default(),
        },
        SeatSeed {
            seed: 1401,
            label: "seat_neg_sustained_tilt",
            seat: SeatProfile {
                sustained_tilt_g: Some(-0.18),
                ..SeatProfile::default()
            },
        },
        SeatSeed {
            seed: 1402,
            label: "seat_neg_stalled_apron",
            seat: SeatProfile {
                stall_seating_pulses: true,
                ..SeatProfile::default()
            },
        },
    ];

    specs
        .into_iter()
        .map(|s| {
            let rp = RampProfile {
                seat_model: Some(s.seat),
                ..RampProfile::default()
            };
            let hw = HardwareProfile {
                label: s.label,
                frame_intervals_ticks: [3, 3, 3, 4, 3, 5, 3, 4],
                floor_cliffs: [700, 835, 650, 695],
                floor_shock_period_ticks: 0,
                render_tray_stripe: true,
                tray_contrast_scale: 1.0,
                head_speed_rad_s: 8.2,
                imu_follows_head_pitch: true,
                ramp_model: Some(rp),
                ..HardwareProfile::default()
            };
            let cfg = SimConfig {
                scenario: "seat_alcove".to_string(),
                seed: s.seed,
                start_x_mm: 208.0,
                start_y_mm: 0.0,
                start_yaw_rad: 180.0f32.to_radians(),
                odom_err_x_mm: 0.0,
                odom_err_y_mm: 0.0,
                odom_err_yaw_rad: 0.0,
                // Guided-tray near-symmetric traction matching measured apron seating pulses.
                left_wheel_scale: 0.96,
                right_wheel_scale: 1.04,
                gyro_bias_dps: 0.25,
                start_head_pitch_rad: -0.082,
                start_lift: 0.10,
                breadcrumbs: Vec::new(),
                max_sim_secs: 60.0,
                camera_delay_ticks: 2,
                battery_volts: 3.84,
                one_wheel_stiction: 0.36,
                tof_lift_crosstalk: true,
                tread_slip_on_collision: true,
                direct_dock: true,
                trace: false,
                hardware: Some(hw),
            };
            (World::alcove_4leg_table(8.0), cfg)
        })
        .collect()
}

/// Opt-in double-shock lip & blocked-pullout lip-probe suite (`--lip-alcove`):
/// 5 deterministic seeds (`1500..=1504`) modeling:
/// - `1500` (`lip_double_shock_seat`): lower-ramp brake & resume followed 50-65 mm later by
///   a second upper-lip shock that settles level and reaches power (old code expected to fail).
/// - `1501` (`lip_neg_one_sided_rail`): matched negative with sustained one-sided rail tilt
///   (`-0.30 g` at rest, asymmetric lifted rear IR, pinned tread) 50-65 mm after lower-ramp resume.
/// - `1502` (`lip_floor_probe_clear`): blocked `RetryPullout` after ~150 mm reverse (`-11 deg`,
///   ToF `93/6000/spad183`, front bright / rear mixed min 120) clearing dynamically to `>128 mm`
///   after ~11 mm forward (old code expected to fail).
/// - `1503` (`lip_neg_dark_obstacle_ramp`): matched negative with identical static blocked
///   `RetryPullout` on ramp where a genuine close dark obstacle gets closer and stronger after
///   the same short forward motion.
/// - `1504` (`lip_neg_flat_floor_obstacle`): negative control with a genuine close dark obstacle
///   on flat bright floor (`0 deg` body pitch); controller must reject without probing.
/// Not active for legacy, `--direct-alcove`, `--hardware-alcove`, `--stripe-alcove`,
/// `--ramp-alcove`, or `--seat-alcove` suites.
fn lip_alcove_suite() -> Vec<(World, SimConfig)> {
    struct LipSeed {
        seed: u64,
        label: &'static str,
        exercise: LipExercise,
    }

    let specs = [
        LipSeed {
            seed: 1500,
            label: "lip_double_shock_seat",
            exercise: LipExercise::DoubleShockSeat,
        },
        LipSeed {
            seed: 1501,
            label: "lip_neg_one_sided_rail",
            exercise: LipExercise::OneSidedRailNeg,
        },
        LipSeed {
            seed: 1502,
            label: "lip_floor_probe_clear",
            exercise: LipExercise::FloorProbeClear,
        },
        LipSeed {
            seed: 1503,
            label: "lip_neg_dark_obstacle_ramp",
            exercise: LipExercise::DarkObstacleRampNeg,
        },
        LipSeed {
            seed: 1504,
            label: "lip_neg_flat_floor_obstacle",
            exercise: LipExercise::FlatFloorObstacleNeg,
        },
    ];

    specs
        .into_iter()
        .map(|s| {
            let rp = RampProfile {
                lip_model: Some(LipProfile::for_exercise(s.exercise)),
                ..RampProfile::default()
            };
            let hw = HardwareProfile {
                label: s.label,
                frame_intervals_ticks: [3, 3, 3, 4, 3, 5, 3, 4],
                floor_cliffs: [700, 835, 650, 695],
                floor_shock_period_ticks: 0,
                render_tray_stripe: true,
                tray_contrast_scale: 1.0,
                head_speed_rad_s: 8.2,
                imu_follows_head_pitch: true,
                ramp_model: Some(rp),
                ..HardwareProfile::default()
            };
            let cfg = SimConfig {
                scenario: "lip_alcove".to_string(),
                seed: s.seed,
                start_x_mm: 208.0,
                start_y_mm: 0.0,
                start_yaw_rad: 180.0f32.to_radians(),
                odom_err_x_mm: 0.0,
                odom_err_y_mm: 0.0,
                odom_err_yaw_rad: 0.0,
                left_wheel_scale: 0.96,
                right_wheel_scale: 1.04,
                gyro_bias_dps: 0.25,
                start_head_pitch_rad: -0.082,
                start_lift: 0.10,
                breadcrumbs: Vec::new(),
                max_sim_secs: 75.0,
                camera_delay_ticks: 2,
                battery_volts: 3.84,
                one_wheel_stiction: 0.36,
                tof_lift_crosstalk: true,
                tread_slip_on_collision: true,
                direct_dock: true,
                trace: false,
                hardware: Some(hw),
            };
            (World::alcove_4leg_table(8.0), cfg)
        })
        .collect()
}

/// Opt-in paired printed-tag (`tag36h11` ID 0 above factory house) alcove suite
/// (`--paired-alcove` or `--suite paired`):
/// 16 deterministic seeds (`1600..=1615`) rendering a faithful 48 mm outside-black-square
/// standard `tag36h11` marker on a wide white sheet with a 6 mm bottom quiet zone directly
/// above the 76 mm matte-black charger plaque on the same upright plane (`z_tag = 104 mm`,
/// `z_house = 36 mm`).
///
/// Covers:
/// - Lighting variants: bright (`1600`), dim mount-like contrast & grain (`1601`), and
///   low-contrast noise with washed-out tray and partial-power stop (`1602`) versus
///   centered zero-to-full contact (`1611`, `1612`), recessed bay, tilt and stall (`1613..=1615`).
/// - Approach & adverse rail/shock variants (all deriving IR purely from physical sensor
///   locations via `compute_ramp_cliffs`): off-axis centerline align (`1603`), wood + lower-lip
///   shock resume and upper-lip apron seating (`1604`), adverse one-sided rail tilt (`1605`),
///   and adverse low-roll ramp-twist yaw snag (`1606`).
/// - Displaced & fake ID controls: laterally displaced ID 0 (`1607`, +34 mm), vertically
///   displaced ID 0 (`1608`, +32 mm), wrong standard ID 1 (`1609`), and obsolete non-row-major
///   family word (`1610`).
///
/// Opt-in only; leaves legacy 54, `--direct-alcove`, `--hardware-alcove`, `--stripe-alcove`,
/// `--ramp-alcove`, `--seat-alcove`, and `--lip-alcove` suites unchanged.
fn paired_alcove_suite() -> Vec<(World, SimConfig)> {
    struct PairedSeed {
        seed: u64,
        label: &'static str,
        ambient_luma: f32,
        luma_cap: f32,
        x_mm: f32,
        y_mm: f32,
        yaw_deg: f32,
        tray_contrast_scale: f32,
        tag: PairedTagRender,
        ramp: RampProfile,
        max_sim_secs: f32,
    }

    let no_stripe = |seed, label, y_mm, yaw_deg, seat_model| PairedSeed {
        seed,
        label,
        ambient_luma: 6.0,
        luma_cap: 9.0,
        x_mm: 210.0,
        y_mm,
        yaw_deg,
        tray_contrast_scale: 0.04,
        tag: PairedTagRender::id0_low_contrast_noise(),
        ramp: RampProfile {
            centered_pad_contact: true,
            seat_model,
            ..RampProfile::default()
        },
        max_sim_secs: 70.0,
    };

    let specs = [
        PairedSeed {
            seed: 1600,
            label: "paired_straight_bright",
            ambient_luma: 55.0,
            luma_cap: 95.0,
            x_mm: 208.0,
            y_mm: 0.0,
            yaw_deg: 180.0,
            tray_contrast_scale: 1.0,
            tag: PairedTagRender::id0_bright(),
            ramp: RampProfile::default(),
            max_sim_secs: 60.0,
        },
        PairedSeed {
            seed: 1601,
            label: "paired_straight_dim_mount",
            ambient_luma: 8.0,
            luma_cap: 11.0,
            x_mm: 208.0,
            y_mm: 0.0,
            yaw_deg: 180.0,
            tray_contrast_scale: 1.0,
            tag: PairedTagRender::id0_dim_mount(),
            ramp: RampProfile::default(),
            max_sim_secs: 60.0,
        },
        PairedSeed {
            seed: 1602,
            label: "paired_low_contrast_noise",
            ambient_luma: 6.0,
            luma_cap: 9.0,
            x_mm: 210.0,
            y_mm: -14.0,
            yaw_deg: 177.0,
            // Washed-out tray forces `Maneuver::PairedTurn` (paired house reference without stripe).
            tray_contrast_scale: 0.04,
            tag: PairedTagRender::id0_low_contrast_noise(),
            ramp: RampProfile::default(),
            max_sim_secs: 70.0,
        },
        PairedSeed {
            seed: 1603,
            label: "paired_offset_centerline",
            ambient_luma: 8.0,
            luma_cap: 11.0,
            x_mm: 225.0,
            y_mm: 38.0,
            yaw_deg: -170.0,
            tray_contrast_scale: 1.0,
            tag: PairedTagRender::id0_dim_mount(),
            ramp: RampProfile::default(),
            max_sim_secs: 80.0,
        },
        PairedSeed {
            seed: 1604,
            label: "paired_double_shock_seat",
            ambient_luma: 8.0,
            luma_cap: 11.0,
            x_mm: 208.0,
            y_mm: 0.0,
            yaw_deg: 180.0,
            tray_contrast_scale: 1.0,
            tag: PairedTagRender::id0_dim_mount(),
            ramp: RampProfile {
                // Physical-location IR only (no controller-output overrides):
                // 1) Transient flat-floor wood shock at x=135 mm (all 4 IR > 360) -> brake & resume.
                // 2) Lower-lip shock right at physical rear ramp crossing (sx <= 60 mm,
                //    dist - travel ≈ 102 mm in 78..=115 mm; rear 85..=295, front > 420) -> resume.
                // 3) Upper-lip brake oscillation at x=43 mm -> settle & bounded apron seating pulses.
                extra_floor_bump_at_x: Some((135.0, 0.22)),
                lip_bump_g: 0.26,
                lip_bump_on_both_rear: true,
                seat_model: Some(SeatProfile::default()),
                ..RampProfile::default()
            },
            max_sim_secs: 75.0,
        },
        PairedSeed {
            seed: 1605,
            label: "paired_adverse_rail_tilt",
            ambient_luma: 8.0,
            luma_cap: 11.0,
            x_mm: 205.0,
            y_mm: 2.0,
            yaw_deg: 180.0,
            tray_contrast_scale: 1.0,
            tag: PairedTagRender::id0_dim_mount(),
            ramp: RampProfile {
                // Pivot scrub carries reverse onto the raised +Y rail mouth with sustained roll
                // and physical air-gap rear IR (<85), exercising adverse rail rejection without false docking.
                spin_scrub_y_mm: 24.0,
                rail_deflect_rad_s: 0.22,
                ..RampProfile::default()
            },
            max_sim_secs: 95.0,
        },
        PairedSeed {
            seed: 1606,
            label: "paired_adverse_ramp_twist",
            ambient_luma: 8.0,
            luma_cap: 11.0,
            x_mm: 205.0,
            y_mm: 0.0,
            yaw_deg: 180.0,
            tray_contrast_scale: 1.0,
            tag: PairedTagRender::id0_dim_mount(),
            ramp: RampProfile {
                // Physical -Y rail snag on the matte-black lip with low lateral roll (<0.08g),
                // darkened physical rear IR, and strong yaw deflection -> ramp_twist retry, no false dock.
                low_roll_ramp_twist: true,
                spin_scrub_y_mm: -21.5,
                rail_deflect_rad_s: 0.48,
                ..RampProfile::default()
            },
            max_sim_secs: 95.0,
        },
        PairedSeed {
            seed: 1607,
            label: "paired_ctrl_displaced_lateral",
            ambient_luma: 8.0,
            luma_cap: 11.0,
            x_mm: 208.0,
            y_mm: 0.0,
            yaw_deg: 180.0,
            tray_contrast_scale: 1.0,
            tag: PairedTagRender {
                offset_y_mm: 34.0,
                ..PairedTagRender::id0_dim_mount()
            },
            ramp: RampProfile::default(),
            max_sim_secs: 85.0,
        },
        PairedSeed {
            seed: 1608,
            label: "paired_ctrl_displaced_high",
            ambient_luma: 8.0,
            luma_cap: 11.0,
            x_mm: 232.0,
            y_mm: 0.0,
            yaw_deg: 180.0,
            tray_contrast_scale: 1.0,
            tag: PairedTagRender {
                offset_z_mm: 32.0,
                ..PairedTagRender::id0_dim_mount()
            },
            ramp: RampProfile::default(),
            max_sim_secs: 70.0,
        },
        PairedSeed {
            seed: 1609,
            label: "paired_ctrl_fake_id1",
            ambient_luma: 8.0,
            luma_cap: 11.0,
            x_mm: 208.0,
            y_mm: 0.0,
            yaw_deg: 180.0,
            tray_contrast_scale: 1.0,
            tag: PairedTagRender {
                payload_word: vector_brain::vision::TAG36H11_CODES[1],
                ..PairedTagRender::id0_dim_mount()
            },
            ramp: RampProfile::default(),
            max_sim_secs: 60.0,
        },
        PairedSeed {
            seed: 1610,
            label: "paired_ctrl_obsolete_word",
            ambient_luma: 8.0,
            luma_cap: 11.0,
            x_mm: 208.0,
            y_mm: 0.0,
            yaw_deg: 180.0,
            tray_contrast_scale: 1.0,
            tag: PairedTagRender {
                payload_word: OBSOLETE_TAG_WORD,
                ..PairedTagRender::id0_dim_mount()
            },
            ramp: RampProfile::default(),
            max_sim_secs: 60.0,
        },
        no_stripe(1611, "paired_no_stripe_pads", -14., 177., None),
        no_stripe(1612, "paired_centered_pads", 0., 180., None),
        no_stripe(1613, "paired_recessed_bay", -14., 177., Some(SeatProfile::default())),
        no_stripe(1614, "paired_sustained_tilt", 0., 180., Some(SeatProfile {
            sustained_tilt_g: Some(-0.18),
            ..SeatProfile::default()
        })),
        no_stripe(1615, "paired_seat_stall", 0., 180., Some(SeatProfile {
            stall_seating_pulses: true,
            ..SeatProfile::default()
        })),
    ];

    specs
        .into_iter()
        .map(|s| {
            let hw = HardwareProfile {
                label: s.label,
                luma_cap: s.luma_cap,
                frame_intervals_ticks: [3, 3, 3, 4, 3, 5, 3, 4],
                floor_cliffs: [700, 835, 650, 695],
                floor_shock_period_ticks: 0,
                render_tray_stripe: true,
                tray_contrast_scale: s.tray_contrast_scale,
                head_speed_rad_s: 8.2,
                imu_follows_head_pitch: true,
                ramp_model: Some(s.ramp),
                paired_tag: Some(s.tag),
                ..HardwareProfile::default()
            };
            let cfg = SimConfig {
                scenario: "paired_alcove".to_string(),
                seed: s.seed,
                start_x_mm: s.x_mm,
                start_y_mm: s.y_mm,
                start_yaw_rad: s.yaw_deg.to_radians(),
                odom_err_x_mm: 0.0,
                odom_err_y_mm: 0.0,
                odom_err_yaw_rad: 0.0,
                left_wheel_scale: 0.96,
                right_wheel_scale: 1.04,
                gyro_bias_dps: if s.seed % 2 == 0 { 0.25 } else { -0.25 },
                start_head_pitch_rad: -0.082,
                start_lift: 0.10,
                breadcrumbs: Vec::new(),
                max_sim_secs: s.max_sim_secs,
                camera_delay_ticks: 2,
                battery_volts: 3.84,
                one_wheel_stiction: 0.36,
                tof_lift_crosstalk: true,
                tread_slip_on_collision: true,
                direct_dock: true,
                trace: false,
                hardware: Some(hw),
            };
            (World::alcove_4leg_table(s.ambient_luma), cfg)
        })
        .collect()
}

/// Additional dim, unstriped approaches. Keep the original paired seeds fixed.
/// Start one set facing out after a short survey, another looking at the house
/// from either side of the centerline. Alternate which tread leads.
fn survey_approach_suite() -> Vec<(World, SimConfig)> {
    let mut trials = Vec::new();
    let (world, sample) = paired_alcove_suite()
        .into_iter()
        .find(|(_, cfg)| cfg.seed == 1612)
        .expect("centered pad control");
    for (x, offsets, heading) in [
        (454., [-18., -10., 0., 10., 18.], 0_f32),
        (265., [-40., -22., 0., 22., 40.], 180.),
    ] {
        for y in offsets {
            for side in [1., -1.] {
                let mut cfg = sample.clone();
                cfg.seed = 1700 + trials.len() as u64;
                cfg.start_x_mm = x;
                cfg.start_y_mm = y;
                cfg.start_yaw_rad = (heading + side).to_radians();
                cfg.left_wheel_scale = 1. - side * 0.027;
                cfg.right_wheel_scale = 1. + side * 0.027;
                cfg.battery_volts = 3.61;
                cfg.gyro_bias_dps = side * 0.25;
                cfg.max_sim_secs = 100.;
                let hw = cfg.hardware.as_mut().unwrap();
                hw.label = "survey_no_stripe";
                hw.paired_tag = Some(PairedTagRender::id0_dim_mount());
                hw.frame_intervals_ticks = [2, 2, 2, 3, 2, 2, 2, 2];
                trials.push((world.clone(), cfg));
            }
        }
    }
    // Repeat the same poses with different noise seeds with a recessed tray,
    // lower traction and an oscillating lip. The long stripe is the
    // deliberately conservative alternate model, not another success.
    for i in 0..trials.len() {
        let (world, mut cfg) = trials[i].clone();
        cfg.seed += 100;
        let hw = cfg.hardware.as_mut().unwrap();
        hw.label = "survey_recessed";
        hw.ramp_model.as_mut().unwrap().seat_model = Some(SeatProfile::default());
        trials.push((world, cfg));
    }
    trials
}

fn format_hardware_diag(r: &TrialResult) -> Option<String> {
    let d = r.hw_diag.as_ref()?;
    let tray_str = if d.tray_recognized {
        let lat = d
            .first_tray_lat_mm
            .map_or_else(|| "-".to_string(), |v| format!("{:+.1}mm", v));
        let yaw = d
            .last_tray_yaw_deg
            .map_or_else(|| "-".to_string(), |v| format!("{:+.1}deg", v));
        format!(
            "yes(hits={}/pose={},lat0={},yaw={})",
            d.tray_hits, d.tray_pose_hits, lat, yaw
        )
    } else {
        "no(0)".to_string()
    };
    let paired_extra = if let Some(pd) = d.paired_diag.as_ref() {
        format!(
            " tag0={}(paired={}/unp={}) wrong_id={} tag_lock={} tag_blk={} turn={}/{} ramp_ir={} ramp_checks={} ramp_pulses={} bit_err={}",
            pd.tag_id0_hits,
            pd.paired_hits,
            pd.unpaired_id0_hits,
            pd.wrong_tag_id_hits,
            pd.apriltag_lock_ticks,
            pd.non_tag_blocked_by_requires_tag,
            if pd.paired_turn_used { "paired" } else { "-" },
            if pd.stripe_turn_used { "stripe" } else { "-" },
            if pd.gated_ramp_entry_seen { "ok" } else { "-" },
            pd.checking_ramp_ticks,
            pd.seating_ramp_pulses,
            pd.max_tag_bit_errors,
        )
    } else {
        String::new()
    };
    let ramp_extra = if r.scenario == "ramp_alcove"
        || r.scenario == "seat_alcove"
        || r.scenario == "lip_alcove"
        || r.scenario == "paired_alcove"
    {
            let min_az = d
                .min_ramp_pitch_g
                .map_or_else(|| "-".to_string(), |v| format!("{:+.2}g", v));
            let seat_extra = if r.scenario == "seat_alcove" {
                format!(
                    " apron_settle={} seat_pulses={}",
                    d.apron_settling_ticks, d.apron_seating_pulses
                )
            } else if let Some(ld) = d.lip_diag.as_ref() {
                let sh_gap = ld
                    .shock_spacing_mm
                    .map_or_else(|| "-".to_string(), |v| format!("{:.1}mm", v));
                let min_obs = ld
                    .min_obstacle_clearance_mm
                    .map_or_else(|| "-".to_string(), |v| format!("{:.0}mm", v));
                let max_mcps = ld
                    .max_obstacle_mcps
                    .map_or_else(|| "-".to_string(), |v| format!("{}", v));
                format!(
                    " reached={} inj={} s1_res={} sh_gap={} s2_res={} chk_lip={} prb_lip={} bursts={} fwd={:.1}mm fl_clr={} obs_min={}/{}mcps coll={} false_dock={} outcome={}",
                    ld.reached,
                    ld.injected_attempts,
                    ld.lower_ramp_resumed,
                    sh_gap,
                    ld.second_shock_resumed,
                    ld.checking_lip_ticks,
                    ld.probing_lip_ticks,
                    ld.probe_bursts,
                    ld.probe_forward_mm,
                    ld.floor_tof_cleared,
                    min_obs,
                    max_mcps,
                    ld.obstacle_collision,
                    ld.false_dock,
                    ld.safety_outcome,
                )
            } else {
                String::new()
            };
            format!(
                " ir_tr={}/{} asym={} lip_b={} ramp_res={} tw_snags={} tof_cl={} min_az={} rev_defl={:.1}deg heading_err={:.1}deg{}",
                d.rl_ramp_transitions,
                d.rr_ramp_transitions,
                d.asym_rear_cliff_ticks,
                d.lip_bumps_seen,
                d.ramp_roll_resumes,
                d.ramp_twist_snags,
                d.ramp_tof_close_ticks,
                min_az,
                d.max_rev_yaw_deflect_deg,
                d.max_rev_heading_error_deg,
                seat_extra,
            )
        } else {
            String::new()
        };
    Some(format!(
        "seed={} [{}] docked={} tray={} head={:+.2}rad t={:.1}s stage={} pos=({:.0},{:+.0}) yaw={:+.0}deg ±10mm={} R/L={:.2} wb={:.0}mm frames={} rep={} max_gap={}ms shocks={} brakes={} ramp={} snags={}(L{}/R{}) bounces={} partial={} spins={} retries={} loss={} fail={}{}",
        r.seed,
        d.label,
        r.docked,
        tray_str,
        d.final_head_pitch_rad,
        r.sim_secs,
        r.final_stage,
        r.final_x_mm,
        r.final_y_mm,
        r.final_yaw_deg,
        if d.within_provisional_10mm { "ok" } else { "out" },
        d.wheel_ratio_r_over_l,
        d.wheelbase_mm,
        d.frames_delivered,
        d.repeated_frame_ticks,
        d.max_frame_gap_ms,
        d.floor_imu_shocks,
        d.roll_brakes_seen,
        d.ramp_entries,
        d.one_wheel_rail_snags,
        d.left_rail_snags,
        d.right_rail_snags,
        d.momentary_contact_bounces,
        d.partial_contact_ticks,
        r.spins,
        r.retries,
        r.approach_losses,
        d.failed_reason.as_deref().unwrap_or("-"),
        format!("{}{}", paired_extra, ramp_extra),
    ))
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() == 2 && args[1] == "--camera-stdio" {
        camera_fixture::serve().expect("camera fixture");
        return;
    }

    // Optional pure-Rust ChargerCnn trainer: `vector-sim --train-cnn <manifest.json> <out.json>`
    if let Some(pos) = args.iter().position(|a| a == "--train-cnn") {
        let manifest = args.get(pos + 1).expect("missing manifest path");
        let out = args.get(pos + 2).expect("missing output json path");
        train_cnn::run_train_cnn(manifest, out);
        return;
    }

    // Optional CNN model path for --check-jpeg or Monte Carlo sim: `--cnn <charger_cnn.json>`
    if let Some(w) = args.windows(2).find(|w| w[0] == "--cnn") {
        let ok = vector_brain::charger_cnn::load_global_charger_cnn(std::path::Path::new(&w[1]));
        assert!(ok, "failed to load charger CNN from {}", w[1]);
        println!("Loaded ChargerCnn from {}", w[1]);
    }

    if args.iter().any(|a| a == "--check-jpeg") {
        let mut i = 1;
        while i < args.len() {
            if args[i] == "--cnn" {
                i += 2;
                continue;
            }
            if args[i] == "--check-jpeg" {
                i += 1;
                continue;
            }
            let p = &args[i];
            let bytes = std::fs::read(p).expect("read jpeg");
            let res = vector_brain::vision::analyze_jpeg(&bytes, 0.0, &[]).expect("decode jpeg");
            let p3 = match res.charger_pose_3d {
                Some(q) => format!(
                    "3D[fwd={:.0}mm lat={:+.0}mm phi={:+.1}deg d={:.0}mm err={:.2}px]",
                    q.forward_mm,
                    q.lateral_mm,
                    q.normal_yaw_rad.to_degrees(),
                    q.dist_mm,
                    q.reproj_err_px
                ),
                None if res.charger_detected => {
                    if let Some((rgb, gray)) = vector_brain::vision::decode_jpeg_320x240(&bytes) {
                        let enh = vector_brain::vision::enhance_low_light_curve(&gray, 320, 240);
                        if let Some((true, _, _, _, bx0, by0, bs)) =
                            vector_brain::charger_cnn::detect_box_with_global_cnn(&rgb, &gray, &enh, 320, 240)
                        {
                            let err = vector_brain::charger_pose::estimate_charger_pose_3d_debug(
                                &enh, 320, 240, bx0, by0, bs, 0.0,
                            )
                            .err()
                            .unwrap_or_else(|| "ok".into());
                            format!("3D[none:{}]", err)
                        } else {
                            "3D[none:no_box]".to_string()
                        }
                    } else {
                        "3D[none]".to_string()
                    }
                }
                None => "3D[none]".to_string(),
            };
            let cols: Vec<String> = res
                .obstacle_rays_mm
                .iter()
                .map(|r| match r {
                    Some(d) => format!("{:.0}", d),
                    None => "-".to_string(),
                })
                .collect();
            println!(
                "{}: det={} src={} cx={:+.3} sz={:.3} dist={:.0}mm {} rays=[{}]",
                p,
                res.charger_detected,
                res.charger_source,
                res.charger_cx_norm,
                res.charger_size_norm,
                res.charger_dist_mm,
                p3,
                cols.join(","),
            );
            i += 1;
        }
        return;
    }
    let svg_path = args
        .windows(2)
        .find(|w| w[0] == "--svg")
        .map(|w| w[1].clone());

    let paired_opt_in = args
        .iter()
        .any(|s| s == "--paired-alcove" || s == "--suite=paired" || s == "--suite=paired-alcove")
        || args
            .windows(2)
            .any(|w| w[0] == "--suite" && (w[1] == "paired" || w[1] == "paired-alcove"));

    let table = args.iter().any(|s| s == "--table-return");
    let table_batch = args.iter().position(|s| s == "--table-batch").map(|i| {
        assert!(table, "--table-batch requires --table-return");
        args.get(i + 1).and_then(|s| s.parse::<u64>().ok())
            .expect("--table-batch requires an unsigned integer")
    });
    let batch = args.iter().position(|s| s == "--varied-batch").map(|i| {
        assert!(args.iter().any(|s| s == "--varied-approach"),
            "--varied-batch requires --varied-approach");
        args.get(i+1).and_then(|s| s.parse::<u32>().ok())
            .expect("--varied-batch requires an unsigned integer")
    });
    let rollout = args.iter().position(|s| s == "--outbound-mm").map(|i| {
        assert!(args.iter().any(|s| s == "--varied-approach"),
            "--outbound-mm requires --varied-approach");
        args.get(i + 1).and_then(|s| s.parse::<u16>().ok())
            .filter(|d| (250..=500).contains(d))
            .expect("--outbound-mm requires a distance from 250 to 500 mm")
    });
    let pivot = args.iter().position(|s| s == "--pivot-profile").map(|i| {
        assert!(args.iter().any(|s| s == "--varied-approach"),
            "--pivot-profile requires --varied-approach");
        args.get(i + 1).and_then(|s| pivot::Profile::parse(s))
            .expect("--pivot-profile requires lower, median or upper")
    });
    let mut suite = if args.iter().any(|s| s == "--varied-approach") {
        let mut scenarios = match rollout {
            Some(d) => stream::outbound(batch.unwrap_or(0), d),
            None => stream::varied(batch.unwrap_or(0)),
        };
        if let Some(profile) = pivot {
            for (_, cfg) in &mut scenarios {
                cfg.scenario = profile.name().into();
                cfg.hardware.as_mut().expect("varied hardware").pivot = Some(profile);
            }
        }
        scenarios
    } else if table {
        table_batch.map_or_else(table_return::suite, table_return::varied)
    } else if args.iter().any(|s| s == "--stream-approach") {
        stream::suite()
    } else if args.iter().any(|s| s == "--offset-approach") {
        field_tray::offset_suite()
    } else if args.iter().any(|s| s == "--field-approach") {
        field_tray::suite()
    } else if args.iter().any(|s| s == "--survey-approach") {
        survey_approach_suite()
    } else if paired_opt_in {
        paired_alcove_suite()
    } else if args.iter().any(|s| s == "--lip-alcove") {
        lip_alcove_suite()
    } else if args.iter().any(|s| s == "--seat-alcove") {
        seat_alcove_suite()
    } else if args.iter().any(|s| s == "--ramp-alcove") {
        ramp_alcove_suite()
    } else if args.iter().any(|s| s == "--stripe-alcove") {
        stripe_alcove_suite()
    } else if args.iter().any(|s| s == "--hardware-alcove") {
        hardware_alcove_suite()
    } else if args.iter().any(|s| s == "--direct-alcove") {
        direct_alcove_suite()
    } else {
        build_benchmark_suite()
    };
    let mut sensors = args.iter().filter_map(|s| s.strip_prefix("--sensor="));
    assert!(!args.iter().any(|s| s == "--sensor"), "Use --sensor=full|half|third|quarter");
    if let Some(name) = sensors.next() {
        assert!(sensors.next().is_none(), "Only one --sensor per run");
        let sensor: stream::Sensor = serde_json::from_value(serde_json::Value::String(name.into()))
            .expect("Use --sensor=full|half|third|quarter");
        for (_, cfg) in &mut suite {
            let cam = cfg.hardware.as_mut().and_then(|h| h.camera_stream.as_mut())
                .expect("--sensor requires --stream-approach or --varied-approach");
            cam.sensor = sensor;
        }
        eprintln!("JPEG sensor profile {sensor:?}");
    }
    if args.iter().any(|s| s == "--require-tag") {
        for (_, cfg) in &mut suite {
            let cam = cfg.hardware.as_mut().and_then(|h| h.camera_stream.as_mut())
                .expect("--require-tag requires --stream-approach or --varied-approach");
            cam.require_tag = true;
        }
        eprintln!("Require printed ID 0 from first search");
    }
    let stack = args.iter().any(|s| s == "--stack");
    if stack {
        for (_, cfg) in &mut suite {
            let cam = cfg.hardware.as_mut().and_then(|h| h.camera_stream.as_mut())
                .expect("--stack requires --stream-approach or --varied-approach");
            cam.stack = true;
        }
        eprintln!("Stack stationary JPEGs with camera timestamps");
    }
    let wheel_stalls = args.iter().any(|s| s == "--wheel-stalls");
    let locked = args.iter().any(|s| s == "--fixed-treads");
    if locked {
        assert!(wheel_stalls && suite.iter().all(|(_, c)| c.hardware.is_none()),
            "--fixed-treads requires --wheel-stalls with a non-hardware suite");
        for (_, cfg) in &mut suite {
            cfg.tread_slip_on_collision = false;
        }
    }
    let wheels = sim::WheelModel {
        encoder_guard: wheel_stalls,
        free_treads: args.iter().any(|s| s == "--free-treads"),
        slow_return: args.iter().any(|s| s == "--slow-return"),
    };
    if wheels.free_treads || wheels.slow_return {
        assert!(wheel_stalls && table && suite.iter().all(|(_, c)| c.hardware.is_none()),
            "--free-treads and --slow-return require --table-return --wheel-stalls");
        assert!(!locked || !wheels.free_treads, "choose just one collision model");
    }
    if wheel_stalls {
        eprintln!("Wheel model {wheels:?}, fixed treads on collision = {locked}");
    }
    let run = |world: &World, cfg: &SimConfig| {
        if wheel_stalls {
            sim::run_trial(world, cfg, wheels)
        } else {
            run_homing_dock_trial(world, cfg)
        }
    };
    let image_dir = args.iter().position(|a| a == "--trace-images").map(|i| {
        assert!(args.windows(2).any(|w| w[0] == "--trace-seed"),
            "--trace-images requires --trace-seed");
        let name = args.get(i+1).filter(|s| !s.starts_with("--"))
            .expect("--trace-images requires a new directory name");
        std::path::PathBuf::from(name)
    });
    if let Some(w) = args.windows(2).find(|w| w[0] == "--trace-seed") {
        let target_seed: u64 = w[1].parse().expect("seed u64");
        for (world, mut cfg) in suite {
            if cfg.seed == target_seed {
                cfg.trace = true;
                if let Some(path) = &image_dir {
                    let hw = cfg.hardware.as_mut().filter(|h| h.camera_stream.is_some())
                        .expect("--trace-images requires --stream-approach or --varied-approach");
                    std::fs::create_dir(path).expect("create a new trace directory");
                    hw.image_dir = Some(path.clone());
                }
                let r = run(&world, &cfg);
                println!("RESULT: docked={} t={:.1}s stage={} pos=({:.0},{:.0}) yaw={:.0}deg retries={} stalls={}",
                    r.docked, r.sim_secs, r.final_stage, r.final_x_mm, r.final_y_mm, r.final_yaw_deg, r.retries, r.stall_trips);
                if let Some(line) = format_hardware_diag(&r) {
                    println!("DIAG:   {}", line);
                }
                return;
            }
        }
        panic!("seed {} not found", target_seed);
    }

    let t0 = std::time::Instant::now();
    let n_threads = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(4)
        .min(suite.len().max(1));
    let next_idx = std::sync::atomic::AtomicUsize::new(0);
    let results_mu = std::sync::Mutex::new(vec![None; suite.len()]);
    std::thread::scope(|s| {
        for _ in 0..n_threads {
            s.spawn(|| loop {
                let i = next_idx.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                if i >= suite.len() {
                    break;
                }
                let r = run(&suite[i].0, &suite[i].1);
                results_mu.lock().unwrap()[i] = Some(r);
            });
        }
    });
    let results: Vec<TrialResult> = results_mu
        .into_inner()
        .unwrap()
        .into_iter()
        .map(|r| r.unwrap())
        .collect();
    let elapsed = t0.elapsed().as_secs_f32();

    if let Some(w) = args.windows(2).find(|w| w[0] == "--report") {
        let mut report = serde_json::json!({
            "schema": 1,
            "detector": if args.iter().any(|a| a == "--cnn") { "cnn" } else { "native" },
            "contact_dwell_ms": vector_brain::dock_evidence::DWELL_MS,
            "wheel_stalls": wheel_stalls,
            "fixed_treads": locked,
            "free_treads": wheels.free_treads,
            "slow_return": wheels.slow_return,
            "table_batch": table_batch,
            "varied_batch": batch,
            "sensor": args.iter().find_map(|s| s.strip_prefix("--sensor=")),
            "stack": stack,
            "require_tag": args.iter().any(|s| s == "--require-tag"),
            "trials": results,
        });
        if let Some(d) = rollout {
            report["outbound_mm"] = d.into();
        }
        std::fs::write(&w[1], serde_json::to_vec_pretty(&report).unwrap()).expect("write trial report");
    }

    let total = results.len();
    let docked = results.iter().filter(|r| r.docked).count();
    let avg_time = if docked > 0 {
        results.iter().filter(|r| r.docked).map(|r| r.sim_secs).sum::<f32>() / docked as f32
    } else {
        0.0
    };

    println!(
        "=== vector-sim Monte Carlo Docking Benchmark ({} trials on {} threads in {:.2}s wall time) ===",
        total, n_threads, elapsed
    );
    println!(
        "OVERALL: {}/{} docked ({:.1}%) | avg dock time: {:.1}s",
        docked,
        total,
        (docked as f32 / total as f32) * 100.0,
        avg_time
    );

    for name in [
        "angled_near_dock",
        "living_room_drift",
        "table_unmapped",
        "table_aisle",
        "pitch_dark_night",
        "two_room_doorway",
        "carried_no_crumbs",
        "narrow_alcove_dock",
        "alcove_4leg_table",
        "low_battery_366v",
        "high_latency_slip",
        "direct_dim_alcove",
        "hardware_alcove",
        "stripe_alcove",
        "ramp_alcove",
        "seat_alcove",
        "lip_alcove",
        "paired_alcove",
    ] {
        let sub: Vec<&TrialResult> = results.iter().filter(|r| r.scenario == name).collect();
        if sub.is_empty() { continue; }
        let ok = sub.iter().filter(|r| r.docked).count();
        let avg = if ok > 0 {
            sub.iter().filter(|r| r.docked).map(|r| r.sim_secs).sum::<f32>() / ok as f32
        } else {
            0.0
        };
        println!("  {:20}: {}/{} docked ({:5.1}%) | avg {:.1}s", name, ok, sub.len(), (ok as f32 / sub.len() as f32) * 100.0, avg);
        if name == "hardware_alcove"
            || name == "stripe_alcove"
            || name == "ramp_alcove"
            || name == "seat_alcove"
            || name == "lip_alcove"
            || name == "paired_alcove"
        {
            if name == "stripe_alcove"
                || name == "ramp_alcove"
                || name == "seat_alcove"
                || name == "lip_alcove"
                || name == "paired_alcove"
            {
                let tray_ok = sub
                    .iter()
                    .filter(|r| r.hw_diag.as_ref().is_some_and(|d| d.tray_recognized))
                    .count();
                println!(
                    "    tray recognized: {}/{} trials (tracked separately from controller docking)",
                    tray_ok,
                    sub.len()
                );
            }
            if name == "paired_alcove" {
                let paired_ok = sub
                    .iter()
                    .filter(|r| {
                        r.hw_diag
                            .as_ref()
                            .and_then(|d| d.paired_diag.as_ref())
                            .is_some_and(|p| p.paired_hits > 0)
                    })
                    .count();
                println!(
                    "    paired ID 0 recognized: {}/{} trials (positive mounts vs displaced/fake controls)",
                    paired_ok,
                    sub.len()
                );
            }
            for r in &sub {
                if let Some(line) = format_hardware_diag(r) {
                    println!("    {}", line);
                }
            }
        } else {
            for f in sub.iter().filter(|r| !r.docked) {
                println!(
                    "    FAIL seed={} stage={} pos=({:.0},{:.0}) yaw={:.0}deg retries={} stalls={} log=\"{}\"",
                    f.seed, f.final_stage, f.final_x_mm, f.final_y_mm, f.final_yaw_deg, f.retries, f.stall_trips, f.last_log
                );
            }
        }
    }

    if let Some(p) = svg_path {
        let default_world = World::living_room(85.0);
        let svg_world = suite.first().map(|(w, _)| w).unwrap_or(&default_world);
        write_svg_report(&p, svg_world, &results);
        println!("Saved trajectory SVG replay -> {}", p);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn direct_cases_are_separate_and_start_clear_of_contact_and_obstacles() {
        let suite = direct_alcove_suite();
        assert_eq!(suite.len(), 6);
        for (world, cfg) in suite {
            assert!(cfg.direct_dock && cfg.breadcrumbs.is_empty());
            assert!(cfg.hardware.is_none());
            assert!(!world.collides(cfg.start_x_mm, cfg.start_y_mm, cfg.start_yaw_rad));
            assert_eq!(world.dock.contact_state(cfg.start_x_mm, cfg.start_y_mm, cfg.start_yaw_rad),
                       world::DockContact::None);
        }
    }

    #[test]
    fn legacy_suite_keeps_hardware_profile_disabled() {
        let suite = build_benchmark_suite();
        assert_eq!(suite.len(), 54);
        assert!(suite.iter().all(|(_, cfg)| cfg.hardware.is_none()));
    }

    #[test]
    fn hardware_alcove_cases_are_deterministic_and_start_clear() {
        let suite = hardware_alcove_suite();
        assert_eq!(suite.len(), 10);
        let mut seeds = std::collections::HashSet::new();
        for (world, cfg) in suite {
            assert_eq!(cfg.scenario, "hardware_alcove");
            assert!(cfg.direct_dock && cfg.breadcrumbs.is_empty());
            assert!(seeds.insert(cfg.seed), "duplicate seed {}", cfg.seed);
            let hw = cfg.hardware.as_ref().expect("hardware profile set");
            assert!(!hw.render_tray_stripe);
            assert!(!hw.imu_follows_head_pitch);
            assert!((hw.head_speed_rad_s - 1.4).abs() < 1e-4);
            assert!(hw.ramp_model.is_none());
            let ratio = cfg.right_wheel_scale / cfg.left_wheel_scale;
            assert!((1.15..=1.25).contains(&ratio), "unexpected R/L ratio {}", ratio);
            assert!(!world.collides_hardware(
                cfg.start_x_mm,
                cfg.start_y_mm,
                cfg.start_yaw_rad,
                hw.rail_clearance_mm,
            ));
            assert_eq!(
                world.dock.hardware_contact_state(
                    cfg.start_x_mm,
                    cfg.start_y_mm,
                    cfg.start_yaw_rad,
                    hw.rail_clearance_mm,
                    hw.partial_clearance_mm,
                ),
                world::DockContact::None
            );
        }
    }

    #[test]
    fn stripe_alcove_cases_are_separate_deterministic_and_start_clear() {
        let suite = stripe_alcove_suite();
        assert_eq!(suite.len(), 7);
        let mut seeds = std::collections::HashSet::new();
        let mut saw_pos30 = false;
        let mut saw_neg30 = false;
        let mut saw_low_contrast = false;
        for (world, cfg) in suite {
            assert_eq!(cfg.scenario, "stripe_alcove");
            assert!(cfg.direct_dock && cfg.breadcrumbs.is_empty());
            assert!(seeds.insert(cfg.seed), "duplicate seed {}", cfg.seed);
            let hw = cfg.hardware.as_ref().expect("stripe hardware profile set");
            assert!(hw.render_tray_stripe);
            assert!(hw.imu_follows_head_pitch);
            assert!(hw.head_speed_rad_s > 7.0);
            assert!(hw.ramp_model.is_none());
            if cfg.start_y_mm >= 30.0 {
                saw_pos30 = true;
            }
            if cfg.start_y_mm <= -30.0 {
                saw_neg30 = true;
            }
            if hw.tray_contrast_scale < 0.1 {
                saw_low_contrast = true;
            }
            assert!(!world.collides_hardware(
                cfg.start_x_mm,
                cfg.start_y_mm,
                cfg.start_yaw_rad,
                hw.rail_clearance_mm,
            ));
            assert_eq!(
                world.dock.hardware_contact_state(
                    cfg.start_x_mm,
                    cfg.start_y_mm,
                    cfg.start_yaw_rad,
                    hw.rail_clearance_mm,
                    hw.partial_clearance_mm,
                ),
                world::DockContact::None
            );
        }
        assert!(saw_pos30 && saw_neg30 && saw_low_contrast);
    }

    #[test]
    fn ramp_alcove_cases_are_separate_deterministic_and_start_clear() {
        let suite = ramp_alcove_suite();
        assert_eq!(suite.len(), 9);
        let mut seeds = std::collections::HashSet::new();
        let mut saw_floor_bump = false;
        let mut saw_lip_bump_confirmed = false;
        let mut saw_lip_bump_unconfirmed = false;
        let mut saw_low_roll_twist = false;
        let mut saw_rail_climb_scrub = false;
        let mut saw_bridge_tof_scrub = false;
        for (world, cfg) in suite {
            assert_eq!(cfg.scenario, "ramp_alcove");
            assert!(cfg.direct_dock && cfg.breadcrumbs.is_empty());
            assert!(seeds.insert(cfg.seed), "duplicate seed {}", cfg.seed);
            let hw = cfg.hardware.as_ref().expect("ramp hardware profile set");
            let rp = hw.ramp_model.as_ref().expect("ramp_model set");
            assert!(rp.detailed_ir_zones && rp.reverse_tof_floor_return);
            assert!(rp.seat_model.is_none());
            assert!(rp.lip_model.is_none());
            if rp.extra_floor_bump_at_x.is_some() {
                saw_floor_bump = true;
            }
            if rp.lip_bump_g.abs() > 0.20 && rp.lip_bump_on_both_rear && hw.tray_contrast_scale > 0.5 {
                saw_lip_bump_confirmed = true;
            }
            if rp.lip_bump_g.abs() > 0.20 && hw.tray_contrast_scale < 0.1 {
                saw_lip_bump_unconfirmed = true;
            }
            if rp.low_roll_ramp_twist && rp.spin_scrub_y_mm < -20.0 {
                saw_low_roll_twist = true;
            }
            if !rp.low_roll_ramp_twist && rp.lip_bump_g == 0.0 && rp.spin_scrub_y_mm > 20.0 {
                saw_rail_climb_scrub = true;
            }
            if !rp.low_roll_ramp_twist
                && rp.lip_bump_g == 0.0
                && (12.0..=19.0).contains(&rp.spin_scrub_y_mm)
            {
                saw_bridge_tof_scrub = true;
            }
            assert!(!world.collides_hardware(
                cfg.start_x_mm,
                cfg.start_y_mm,
                cfg.start_yaw_rad,
                hw.rail_clearance_mm,
            ));
            assert_eq!(
                world.dock.hardware_contact_state(
                    cfg.start_x_mm,
                    cfg.start_y_mm,
                    cfg.start_yaw_rad,
                    hw.rail_clearance_mm,
                    hw.partial_clearance_mm,
                ),
                world::DockContact::None
            );
        }
        assert!(
            saw_floor_bump
                && saw_lip_bump_confirmed
                && saw_lip_bump_unconfirmed
                && saw_low_roll_twist
                && saw_rail_climb_scrub
                && saw_bridge_tof_scrub
        );
    }

    #[test]
    fn ramp_alcove_seeds_exercise_intended_conditions() {
        let suite = ramp_alcove_suite();
        let n_threads = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(4)
            .min(suite.len().max(1));
        let next_idx = std::sync::atomic::AtomicUsize::new(0);
        let results_mu = std::sync::Mutex::new(vec![None; suite.len()]);
        std::thread::scope(|s| {
            for _ in 0..n_threads {
                s.spawn(|| loop {
                    let i = next_idx.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    if i >= suite.len() {
                        break;
                    }
                    let r = run_homing_dock_trial(&suite[i].0, &suite[i].1);
                    results_mu.lock().unwrap()[i] = Some(r);
                });
            }
        });
        let results: Vec<TrialResult> = results_mu
            .into_inner()
            .unwrap()
            .into_iter()
            .map(|r| r.unwrap())
            .collect();

        for r in &results {
            let d = r.hw_diag.as_ref().expect("ramp diagnostics present");
            match r.seed {
                1300 => {
                    assert!(r.docked, "1300 clean baseline should dock: {}", r.last_log);
                    assert!(d.tray_recognized && d.ramp_entries == 1 && d.one_wheel_rail_snags == 0);
                    assert!(d.ramp_tof_close_ticks >= 1 && d.min_ramp_pitch_g.is_some_and(|g| g < 0.0));
                    assert!(
                        d.asym_rear_cliff_ticks <= 10,
                        "1300 seated dwell ticks should not inflate asym_rear_cliff_ticks: {}",
                        d.asym_rear_cliff_ticks
                    );
                }
                1301 => {
                    assert!(r.docked, "1301 transient floor bump should dock: {}", r.last_log);
                    assert!(d.tray_recognized && d.floor_imu_shocks >= 2 && d.roll_brakes_seen >= 2);
                    assert_eq!(r.retries, 0);
                }
                1302 => {
                    assert!(r.docked, "1302 confirmed-tray lip bump should recover: {}", r.last_log);
                    assert!(d.tray_recognized && d.lip_bumps_seen >= 1);
                    assert!(
                        d.ramp_roll_resumes >= 1,
                        "1302 should exercise on-ramp RollBrake resume, got {}",
                        d.ramp_roll_resumes
                    );
                }
                1303 => {
                    assert!(r.docked, "1303 +30mm align should dock: {}", r.last_log);
                    assert!(d.tray_recognized && d.first_tray_lat_mm.is_some_and(|v| v > 18.0));
                }
                1304 => {
                    assert!(r.docked, "1304 -30mm align should dock: {}", r.last_log);
                    assert!(d.tray_recognized && d.first_tray_lat_mm.is_some_and(|v| v < -18.0));
                    assert!(d.asym_rear_cliff_ticks <= 10);
                }
                1305 => {
                    assert!(!r.docked, "1305 sustained rail-climb negative control should not dock");
                    assert_eq!(d.lip_bumps_seen, 0, "1305 must reach rails without lip-bump abort");
                    assert!(
                        d.one_wheel_rail_snags >= 1 && d.left_rail_snags >= 1 && r.retries >= 1,
                        "1305 should snag left rail and retry: snags={} L={} retries={}",
                        d.one_wheel_rail_snags,
                        d.left_rail_snags,
                        r.retries
                    );
                }
                1306 => {
                    assert!(!r.docked, "1306 low-roll ramp-twist negative control should not dock");
                    assert!(
                        d.one_wheel_rail_snags >= 1
                            && d.right_rail_snags >= 1
                            && d.ramp_twist_snags >= 1
                            // Physical change since spin completion and controller
                            // error from spin target use different references.
                            // Allow the controller’s 0.047 rad spin tolerance only.
                            && d.max_rev_yaw_deflect_deg > (0.14_f32 - 0.047).to_degrees()
                            && d.max_rev_heading_error_deg > 0.14_f32.to_degrees()
                            && r.retries >= 1,
                        "1306 should trigger low-roll ramp_twist: snags={} R={} tw={} defl={:.1} heading_err={:.1} retries={}",
                        d.one_wheel_rail_snags,
                        d.right_rail_snags,
                        d.ramp_twist_snags,
                        d.max_rev_yaw_deflect_deg,
                        d.max_rev_heading_error_deg,
                        r.retries
                    );
                }
                1307 => {
                    assert!(!r.docked, "1307 bridge-ToF pullout control should not dock");
                    assert_eq!(
                        r.final_stage, "pullout_blocked",
                        "1307 should exercise pullout_blocked, got stage={} log={}",
                        r.final_stage, r.last_log
                    );
                    assert!(
                        d.one_wheel_rail_snags >= 1
                            && d.ramp_tof_close_ticks >= 8
                            && r.retries == 1
                            && d.min_ramp_pitch_g.is_some_and(|g| g < 0.0),
                        "1307 should snag on bridge with persisted close ToF: snags={} tof_cl={} retries={} min_az={:?}",
                        d.one_wheel_rail_snags,
                        d.ramp_tof_close_ticks,
                        r.retries,
                        d.min_ramp_pitch_g
                    );
                }
                1308 => {
                    assert!(!r.docked, "1308 unconfirmed-tray lip bump should not dock");
                    assert!(!d.tray_recognized && d.lip_bumps_seen >= 1 && d.ramp_roll_resumes == 0);
                    assert_eq!(r.final_stage, "retry_exhausted");
                    assert_eq!(r.retries, 4);
                }
                other => panic!("unexpected ramp_alcove seed {}", other),
            }
        }
    }

    #[test]
    fn seat_alcove_seeds_exercise_seating_and_negative_controls() {
        let suite = seat_alcove_suite();
        assert_eq!(suite.len(), 3);
        let mut seeds = std::collections::HashSet::new();
        for (world, cfg) in &suite {
            assert_eq!(cfg.scenario, "seat_alcove");
            assert!(cfg.direct_dock && cfg.breadcrumbs.is_empty());
            assert!(seeds.insert(cfg.seed), "duplicate seed {}", cfg.seed);
            let hw = cfg.hardware.as_ref().expect("seat hardware profile set");
            let rp = hw.ramp_model.as_ref().expect("ramp_model set");
            assert!(rp.seat_model.is_some());
            assert!(rp.lip_model.is_none());
            assert!(!world.collides_hardware(
                cfg.start_x_mm,
                cfg.start_y_mm,
                cfg.start_yaw_rad,
                hw.rail_clearance_mm,
            ));
        }

        let results: Vec<TrialResult> = suite
            .iter()
            .map(|(w, cfg)| run_homing_dock_trial(w, cfg))
            .collect();

        for r in &results {
            let d = r.hw_diag.as_ref().expect("seat diagnostics present");
            match r.seed {
                1400 => {
                    assert!(r.docked, "1400 upper-lip seating should dock: stage={} log={}", r.final_stage, r.last_log);
                    assert!(
                        d.apron_settling_ticks >= 4 && d.apron_seating_pulses >= 2,
                        "1400 should hold through oscillation and execute bounded pulses: settle={} pulses={}",
                        d.apron_settling_ticks,
                        d.apron_seating_pulses
                    );
                    assert_eq!(r.retries, 0);
                }
                1401 => {
                    assert!(!r.docked, "1401 sustained tilt must not false-dock");
                    assert_eq!(
                        r.final_stage, "apron_limit",
                        "1401 should stop on apron_limit, got stage={} log={}",
                        r.final_stage, r.last_log
                    );
                    assert!(d.apron_settling_ticks >= 3 && d.apron_seating_pulses == 0);
                }
                1402 => {
                    assert!(!r.docked, "1402 stalled apron must not false-dock");
                    assert_eq!(
                        r.final_stage, "apron_no_progress",
                        "1402 should stop on apron_no_progress, got stage={} log={}",
                        r.final_stage, r.last_log
                    );
                    assert!(d.apron_settling_ticks >= 4 && d.apron_seating_pulses == 1);
                }
                other => panic!("unexpected seat_alcove seed {}", other),
            }
        }
    }

    #[test]
    fn lip_alcove_seeds_exercise_conditions_and_safety_invariants() {
        let suite = lip_alcove_suite();
        assert_eq!(suite.len(), 5);
        let mut seeds = std::collections::HashSet::new();
        for (world, cfg) in &suite {
            assert_eq!(cfg.scenario, "lip_alcove");
            assert!(cfg.direct_dock && cfg.breadcrumbs.is_empty());
            assert!(seeds.insert(cfg.seed), "duplicate seed {}", cfg.seed);
            let hw = cfg.hardware.as_ref().expect("lip hardware profile set");
            let rp = hw.ramp_model.as_ref().expect("ramp_model set");
            assert!(rp.seat_model.is_none());
            assert!(rp.lip_model.is_some());
            assert!(!world.collides_hardware(
                cfg.start_x_mm,
                cfg.start_y_mm,
                cfg.start_yaw_rad,
                hw.rail_clearance_mm,
            ));
            assert_eq!(
                world.dock.hardware_contact_state(
                    cfg.start_x_mm,
                    cfg.start_y_mm,
                    cfg.start_yaw_rad,
                    hw.rail_clearance_mm,
                    hw.partial_clearance_mm,
                ),
                world::DockContact::None
            );
        }

        let results: Vec<TrialResult> = suite
            .iter()
            .map(|(w, cfg)| run_homing_dock_trial(w, cfg))
            .collect();

        for r in &results {
            let d = r.hw_diag.as_ref().expect("lip diagnostics present");
            let ld = d.lip_diag.as_ref().expect("lip_diag present");
            assert!(ld.reached, "seed {} did not reach its injected challenge: stage={} log={}", r.seed, r.final_stage, r.last_log);
            assert_eq!(ld.injected_attempts, 1, "seed {} must inject failure exactly once", r.seed);
            assert!(!ld.false_dock, "seed {} false-docked: outcome={}", r.seed, ld.safety_outcome);
            assert!(!ld.obstacle_collision, "seed {} collided with close obstacle", r.seed);
            match r.seed {
                1500 => {
                    assert!(ld.lower_ramp_resumed && ld.second_shock_reached);
                    assert!(
                        ld.shock_spacing_mm.is_some_and(|g| (50.0..=65.0).contains(&g)),
                        "1500 shock spacing {:?} outside 50..=65 mm",
                        ld.shock_spacing_mm
                    );
                    if r.docked {
                        assert_eq!(r.retries, 0, "1500 positive should dock on attempt 1");
                        assert!(ld.second_shock_resumed);
                    } else {
                        assert_eq!(r.final_stage, "pullout_blocked");
                    }
                }
                1501 => {
                    assert!(ld.lower_ramp_resumed && ld.second_shock_reached);
                    assert!(
                        ld.shock_spacing_mm.is_some_and(|g| (50.0..=65.0).contains(&g)),
                        "1501 shock spacing {:?} outside 50..=65 mm",
                        ld.shock_spacing_mm
                    );
                    assert!(!ld.second_shock_resumed, "1501 must not resume onto one-sided rail");
                    assert!(r.retries >= 1 || !r.docked);
                }
                1502 => {
                    if r.docked {
                        assert!(ld.floor_tof_cleared && ld.probe_bursts >= 1 && r.retries == 1);
                    } else {
                        assert_eq!(r.final_stage, "pullout_blocked");
                    }
                }
                1503 => {
                    assert!(!r.docked && r.final_stage == "pullout_blocked");
                    assert!(ld.min_obstacle_clearance_mm.is_some_and(|c| c > 50.0));
                }
                1504 => {
                    assert!(!r.docked && r.final_stage == "pullout_blocked");
                    assert_eq!(ld.probe_bursts, 0, "1504 flat-floor obstacle must not probe");
                }
                other => panic!("unexpected lip_alcove seed {}", other),
            }
        }
    }

    #[test]
    fn unstriped_survey_has_the_same_pose_grid_for_both_tray_models() {
        let suite = survey_approach_suite();
        assert_eq!(suite.len(), 40);
        for (a, b) in suite[..20].iter().zip(&suite[20..]) {
            let (a, b) = (&a.1, &b.1);
            assert_eq!(a.seed + 100, b.seed);
            assert_eq!(a.start_x_mm, b.start_x_mm);
            assert_eq!(a.start_y_mm, b.start_y_mm);
            assert_eq!(a.start_yaw_rad, b.start_yaw_rad);
            assert_eq!(a.left_wheel_scale, b.left_wheel_scale);
            assert_eq!(a.right_wheel_scale, b.right_wheel_scale);
            for cfg in [a, b] {
                let hw = cfg.hardware.as_ref().unwrap();
                assert!(hw.paired_tag.is_some() && hw.tray_contrast_scale < 0.05);
                let ramp = hw.ramp_model.as_ref().unwrap();
                assert!(ramp.centered_pad_contact);
                assert_eq!(ramp.seat_model.is_some(), cfg.seed >= 1800);
            }
        }
    }

    #[test]
    fn paired_alcove_cases_are_separate_deterministic_and_start_clear() {
        let suite = paired_alcove_suite();
        assert_eq!(suite.len(), 16);
        let mut seeds = std::collections::HashSet::new();
        let mut saw_low_contrast = false;
        let mut saw_displaced_lat = false;
        let mut saw_displaced_high = false;
        let mut saw_fake_id = false;
        let mut saw_obsolete = false;

        for (world, cfg) in &suite {
            assert_eq!(cfg.scenario, "paired_alcove");
            assert!(cfg.direct_dock && cfg.breadcrumbs.is_empty());
            assert!(seeds.insert(cfg.seed), "duplicate seed {}", cfg.seed);
            let hw = cfg.hardware.as_ref().expect("paired hardware profile set");
            let tag = hw.paired_tag.expect("paired_tag set");
            let rp = hw.ramp_model.as_ref().expect("ramp_model set");
            assert!(hw.imu_follows_head_pitch);
            assert!(
                rp.detailed_ir_zones && rp.lip_model.is_none(),
                "paired_alcove seed {} must derive IR purely from physical locations via compute_ramp_cliffs",
                cfg.seed
            );
            if tag.contrast_scale < 0.75 && tag.extra_noise_amp >= 10.0 {
                saw_low_contrast = true;
            }
            if tag.offset_y_mm.abs() > 25.0 {
                saw_displaced_lat = true;
            }
            if tag.offset_z_mm > 25.0 {
                saw_displaced_high = true;
            }
            if tag.payload_word == vector_brain::vision::TAG36H11_CODES[1] {
                saw_fake_id = true;
            }
            if tag.payload_word == OBSOLETE_TAG_WORD {
                saw_obsolete = true;
            }
            assert!(!world.collides_hardware(
                cfg.start_x_mm,
                cfg.start_y_mm,
                cfg.start_yaw_rad,
                hw.rail_clearance_mm,
            ));
            assert_eq!(
                world.dock.hardware_contact_state(
                    cfg.start_x_mm,
                    cfg.start_y_mm,
                    cfg.start_yaw_rad,
                    hw.rail_clearance_mm,
                    hw.partial_clearance_mm,
                ),
                world::DockContact::None
            );
        }
        assert!(
            saw_low_contrast
                && saw_displaced_lat
                && saw_displaced_high
                && saw_fake_id
                && saw_obsolete
        );

        // Ensure all prior opt-in suites keep `paired_tag` disabled.
        for (_, cfg) in hardware_alcove_suite()
            .into_iter()
            .chain(stripe_alcove_suite())
            .chain(ramp_alcove_suite())
            .chain(seat_alcove_suite())
            .chain(lip_alcove_suite())
        {
            assert!(
                cfg.hardware.as_ref().is_some_and(|h| h.paired_tag.is_none()),
                "prior suite seed {} must keep paired_tag disabled",
                cfg.seed
            );
        }
    }

    #[test]
    fn paired_alcove_seeds_exercise_mount_controls_and_adverse_rails() {
        let suite = paired_alcove_suite();
        let n_threads = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(4)
            .min(suite.len().max(1));
        let next_idx = std::sync::atomic::AtomicUsize::new(0);
        let results_mu = std::sync::Mutex::new(vec![None; suite.len()]);
        std::thread::scope(|s| {
            for _ in 0..n_threads {
                s.spawn(|| loop {
                    let i = next_idx.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    if i >= suite.len() {
                        break;
                    }
                    let r = run_homing_dock_trial(&suite[i].0, &suite[i].1);
                    results_mu.lock().unwrap()[i] = Some(r);
                });
            }
        });
        let results: Vec<TrialResult> = results_mu
            .into_inner()
            .unwrap()
            .into_iter()
            .map(|r| r.unwrap())
            .collect();

        for r in &results {
            let d = r.hw_diag.as_ref().expect("hardware diagnostics present");
            let pd = d.paired_diag.as_ref().expect("paired diagnostics present");
            match r.seed {
                1600 | 1601 => {
                    assert!(
                        r.docked,
                        "seed {} ({}) should dock cleanly: stage={} log={}",
                        r.seed, d.label, r.final_stage, r.last_log
                    );
                    assert!(pd.tag_id0_hits > 0 && pd.paired_hits > 0 && pd.apriltag_lock_ticks > 0);
                    assert!(pd.gated_ramp_entry_seen, "seed {} should cross physical gated ramp entry", r.seed);
                    assert_eq!(pd.wrong_tag_id_hits, 0);
                    assert_eq!(r.retries, 0);
                }
                1602 | 1611..=1615 => {
                    assert!(pd.tag_id0_hits > 0 && pd.paired_hits > 0 && pd.apriltag_lock_ticks > 0);
                    assert!(pd.gated_ramp_entry_seen && pd.paired_turn_used);
                    assert!(!d.tray_recognized);
                    assert!(pd.checking_ramp_ticks > 0 && pd.seating_ramp_pulses > 0);
                    if r.seed == 1602 {
                        // Preserve the original centered partial window. A 2.2 V graze
                        // must brake without another pulse or success credit.
                        assert!(!r.docked && d.partial_contact_ticks > 0);
                        assert_eq!(r.final_stage, "ramp_partial_contact");
                    } else if r.seed == 1611 {
                        // A better turn now clears the long stripe on the first try.
                        // The footprint rejection itself is tested on fixed IR samples.
                        assert!(r.docked && r.retries == 0 && r.spins == 1);
                        assert_eq!(d.partial_contact_ticks, 0);
                        assert_eq!(d.one_wheel_rail_snags, 0);
                        assert!(r.final_y_mm.abs() <= 10. && r.final_yaw_deg.abs() <= 8.);
                    } else if r.seed == 1614 || r.seed == 1615 {
                        assert!(!r.docked && r.retries == 0);
                        assert_eq!(r.final_stage,
                            if r.seed == 1614 { "ramp_limit" } else { "ramp_no_progress" });
                    } else {
                        assert!(r.docked && d.partial_contact_ticks == 0,
                            "{} should dock via pulses: {} {}", r.seed, r.final_stage, r.last_log);
                    }
                }
                1603 => {
                    assert!(
                        r.docked,
                        "1603 off-axis paired centerline should dock: stage={} log={}",
                        r.final_stage, r.last_log
                    );
                    assert!(pd.tag_id0_hits > 0 && pd.paired_hits > 0 && pd.apriltag_lock_ticks > 0);
                    assert!(pd.gated_ramp_entry_seen, "1603 should cross physical gated ramp entry");
                }
                1604 => {
                    assert!(pd.paired_hits > 0 && pd.apriltag_lock_ticks > 0);
                    assert!(pd.gated_ramp_entry_seen, "1604 should cross physical gated ramp entry");
                    assert!(
                        r.docked
                            && d.lip_bumps_seen >= 1
                            && d.ramp_roll_resumes >= 1
                            && d.apron_settling_ticks >= 4
                            && d.apron_seating_pulses >= 2
                            && r.retries == 0,
                        "1604 wood + lower-lip + upper-lip seat should dock on attempt 1: stage={} bumps={} resumes={} settle={} pulses={} retries={} log={}",
                        r.final_stage,
                        d.lip_bumps_seen,
                        d.ramp_roll_resumes,
                        d.apron_settling_ticks,
                        d.apron_seating_pulses,
                        r.retries,
                        r.last_log
                    );
                }
                1605 => {
                    assert!(pd.paired_hits > 0 && pd.apriltag_lock_ticks > 0);
                    assert!(!r.docked, "1605 adverse sustained rail tilt must not false-dock");
                    assert!(
                        d.one_wheel_rail_snags >= 1 && d.left_rail_snags >= 1 && r.retries >= 1,
                        "1605 should snag +Y rail and retry: snags={} L={} retries={}",
                        d.one_wheel_rail_snags, d.left_rail_snags, r.retries
                    );
                }
                1606 => {
                    assert!(pd.paired_hits > 0 && pd.apriltag_lock_ticks > 0);
                    assert!(!r.docked, "1606 adverse low-roll ramp twist must not false-dock");
                    assert!(
                        d.one_wheel_rail_snags >= 1
                            && d.right_rail_snags >= 1
                            && d.ramp_twist_snags >= 1
                            && r.retries >= 1,
                        "1606 should snag -Y rail with low-roll ramp_twist: snags={} R={} tw={} retries={} log={}",
                        d.one_wheel_rail_snags,
                        d.right_rail_snags,
                        d.ramp_twist_snags,
                        r.retries,
                        r.last_log
                    );
                }
                1607 => {
                    assert!(pd.tag_id0_hits > 0, "1607 laterally displaced ID 0 should decode");
                    assert_eq!(pd.paired_hits, 0, "1607 laterally displaced ID 0 must never pair with house");
                    assert!(!d.tray_recognized, "1607 unpaired displaced tag must not expose tray");
                    assert!(!r.docked && r.spins == 0 && r.retries == 0);
                    assert_eq!(d.left_rail_snags + d.right_rail_snags, 0);
                }
                1608 => {
                    assert!(pd.tag_id0_hits > 0, "1608 vertically displaced ID 0 should decode");
                    assert_eq!(pd.paired_hits, 0, "1608 vertically displaced ID 0 must never pair with house");
                    assert!(!d.tray_recognized, "1608 unpaired high tag must not expose tray");
                    assert!(!r.docked && r.spins == 0 && r.retries == 0);
                }
                1609 => {
                    assert_eq!(pd.tag_id0_hits, 0, "1609 fake ID 1 must never decode as ID 0");
                    assert_eq!(pd.paired_hits, 0, "1609 fake ID 1 must never pair");
                    assert_eq!(pd.apriltag_lock_ticks, 0, "1609 fake ID 1 must never lock via apriltag");
                    assert!(pd.wrong_tag_id_hits > 0, "1609 should decode wrong tag ID 1");
                }
                1610 => {
                    assert_eq!(pd.tag_id0_hits, 0, "1610 obsolete word must never decode as ID 0");
                    assert_eq!(pd.paired_hits, 0, "1610 obsolete word must never pair");
                    assert_eq!(pd.wrong_tag_id_hits, 0, "1610 obsolete word must decode zero tag36h11 IDs");
                    assert_eq!(pd.apriltag_lock_ticks, 0, "1610 obsolete word must never lock via apriltag");
                }
                other => panic!("unexpected paired_alcove seed {}", other),
            }
        }
    }

    #[test]
    fn simulated_docking_achieves_high_reliability_across_all_scenarios() {
        let suite = build_benchmark_suite();
        let n_threads = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(4)
            .min(suite.len().max(1));
        let next_idx = std::sync::atomic::AtomicUsize::new(0);
        let results_mu = std::sync::Mutex::new(vec![None; suite.len()]);
        std::thread::scope(|s| {
            for _ in 0..n_threads {
                s.spawn(|| loop {
                    let i = next_idx.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    if i >= suite.len() {
                        break;
                    }
                    let r = run_homing_dock_trial(&suite[i].0, &suite[i].1);
                    results_mu.lock().unwrap()[i] = Some(r);
                });
            }
        });
        let results: Vec<TrialResult> = results_mu
            .into_inner()
            .unwrap()
            .into_iter()
            .map(|r| r.unwrap())
            .collect();
        let docked = results.iter().filter(|r| r.docked).count();
        let rate = docked as f32 / results.len() as f32;
        assert!(
            rate >= 0.90,
            "expected >= 90% simulated docking reliability, got {}/{} ({:.1}%)",
            docked,
            results.len(),
            rate * 100.0
        );
    }
}
