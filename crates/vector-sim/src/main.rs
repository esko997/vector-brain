//! `vector-sim`: Headless physics + sensor + camera simulator & Monte Carlo docking benchmark.
//!
//! Run: `cargo run --release -p vector-sim -- --svg /tmp/vector-sim-report.svg`

mod render;
mod sim;
mod train_cnn;
mod world;

use sim::{run_homing_dock_trial, SimConfig, TrialResult};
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

fn main() {
    let args: Vec<String> = std::env::args().collect();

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
            println!(
                "{}: det={} src={} cx={:+.3} sz={:.3} dist={:.0}mm",
                p,
                res.charger_detected,
                res.charger_source,
                res.charger_cx_norm,
                res.charger_size_norm,
                res.charger_dist_mm
            );
            i += 1;
        }
        return;
    }
    let svg_path = args
        .windows(2)
        .find(|w| w[0] == "--svg")
        .map(|w| w[1].clone());

    let suite = build_benchmark_suite();
    let mut results = Vec::with_capacity(suite.len());

    let t0 = std::time::Instant::now();
    for (world, cfg) in &suite {
        results.push(run_homing_dock_trial(world, cfg));
    }
    let elapsed = t0.elapsed().as_secs_f32();

    let total = results.len();
    let docked = results.iter().filter(|r| r.docked).count();
    let avg_time = if docked > 0 {
        results.iter().filter(|r| r.docked).map(|r| r.sim_secs).sum::<f32>() / docked as f32
    } else {
        0.0
    };

    println!(
        "=== vector-sim Monte Carlo Docking Benchmark ({} trials in {:.2}s wall time) ===",
        total, elapsed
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
        "pitch_dark_night",
        "two_room_doorway",
        "carried_no_crumbs",
        "narrow_alcove_dock",
    ] {
        let sub: Vec<&TrialResult> = results.iter().filter(|r| r.scenario == name).collect();
        let ok = sub.iter().filter(|r| r.docked).count();
        let avg = if ok > 0 {
            sub.iter().filter(|r| r.docked).map(|r| r.sim_secs).sum::<f32>() / ok as f32
        } else {
            0.0
        };
        println!("  {:20}: {}/{} docked ({:5.1}%) | avg {:.1}s", name, ok, sub.len(), (ok as f32 / sub.len() as f32) * 100.0, avg);
        for f in sub.iter().filter(|r| !r.docked) {
            println!(
                "    FAIL seed={} stage={} pos=({:.0},{:.0}) yaw={:.0}deg retries={} stalls={} log=\"{}\"",
                f.seed, f.final_stage, f.final_x_mm, f.final_y_mm, f.final_yaw_deg, f.retries, f.stall_trips, f.last_log
            );
        }
    }

    if let Some(p) = svg_path {
        write_svg_report(&p, &World::living_room(85.0), &results);
        println!("Saved trajectory SVG replay -> {}", p);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn simulated_docking_achieves_high_reliability_across_all_scenarios() {
        let suite = build_benchmark_suite();
        let results: Vec<TrialResult> = suite
            .iter()
            .map(|(w, c)| run_homing_dock_trial(w, c))
            .collect();
        let docked = results.iter().filter(|r| r.docked).count();
        let rate = docked as f32 / results.len() as f32;
        assert!(
            rate >= 0.95,
            "expected >= 95% simulated docking reliability, got {}/{} ({:.1}%)",
            docked,
            results.len(),
            rate * 100.0
        );
    }
}
