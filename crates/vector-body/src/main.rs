mod audio;
mod camera;
mod face;
mod imu;
mod lcd;
mod safety;
mod spine;

use anyhow::Result;
use audio::AudioEngine;
use camera::VectorCamera;
use face::FaceRenderer;
use imu::Bmi160Imu;
use lcd::{read_esn, read_hw_version, VectorLcd};
use safety::SafetyGuardian;
use spine::SpineBus;
use std::time::{Duration, Instant};
use vector_proto::{ChirpPreset, Emotion, FaceState};

fn main() -> Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let esn = read_esn();
    let hw = read_hw_version();
    eprintln!("vector-body starting: ESN={} HW=0x{:x} ({})", esn, hw, hw);

    if args.iter().any(|a| a == "--demo") {
        return run_demo(&esn);
    }
    if args.iter().any(|a| a == "--probe") {
        return run_probe(&esn);
    }

    eprintln!("Usage:");
    eprintln!("  vector-body --demo    Run M1 expressive face & chirp demo");
    eprintln!("  vector-body --probe   Verify M2 Spine, IMU, Camera, Safety, LCD & Audio");
    Ok(())
}

fn run_probe(esn: &str) -> Result<()> {
    let mut lcd = VectorLcd::init()?;
    let w = lcd.kind.width();
    let h = lcd.kind.height();
    eprintln!("[probe] LCD OK: {:?} ({}x{})", lcd.kind, w, h);

    let audio = AudioEngine::start();
    let mut face = FaceRenderer::new(w, h);
    audio.play_chirp(ChirpPreset::Ack);

    let spine = SpineBus::start()?;
    spine.set_leds([0, 180, 140], [0, 100, 180], [0, 40, 120]);
    eprintln!("[probe] Spine UART OK");

    let mut imu_dev = Bmi160Imu::open()?;
    eprintln!("[probe] BMI160 IMU OK: chip_id=0x{:02x}", imu_dev.chip_id);
    imu_dev.calibrate_gyro_bias();
    eprintln!(
        "[probe] IMU gyro bias: [{:.2}, {:.2}, {:.2}] deg/s",
        imu_dev.gyro_bias_dps[0], imu_dev.gyro_bias_dps[1], imu_dev.gyro_bias_dps[2]
    );

    let cam = VectorCamera::start(5)?;
    eprintln!("[probe] Camera IPC started, waiting for frames...");

    let mut guardian = SafetyGuardian::new();
    let start = Instant::now();
    let mut last_tick = Instant::now();
    let mut last_print = Instant::now() - Duration::from_secs(1);
    let mut last_cam_seq = 0u64;
    let mut saved_jpg = false;
    let mut total_mic_samples = 0usize;
    let mut mic_scratch = Vec::new();

    let state = FaceState {
        emotion: Emotion::Curious,
        gaze_x: 0.0,
        gaze_y: 0.0,
        accent_rgb: None,
        overlay_text: Some(format!("PROBE {}", esn)),
        brightness: None,
    };

    while start.elapsed() < Duration::from_secs(4) {
        let now = Instant::now();
        let dt = now.duration_since(last_tick).as_secs_f32();
        last_tick = now;

        let snap = spine.snapshot();
        let imu_sample = imu_dev.read_sample().unwrap_or_default();
        let (_safe_motors, trip) = guardian.evaluate(&snap, &imu_sample, now);
        // Never move motors during --probe
        spine.stop_motors();

        mic_scratch.clear();
        spine.drain_mic_pcm(&mut mic_scratch, 2048);
        total_mic_samples += mic_scratch.len();

        if let Some((seq, jpeg, meta)) = cam.take_newer_jpeg(last_cam_seq) {
            last_cam_seq = seq;
            if !saved_jpg && seq >= 7 {
                if std::fs::write("/data/dev/probe.jpg", &jpeg).is_ok() {
                    saved_jpg = true;
                    eprintln!(
                        "[probe] Saved /data/dev/probe.jpg ({} bytes, raw {}x{} bpr={} fmt={}, out {}x{}, luma={:.1}, exp={}ms gain={:.2})",
                        jpeg.len(),
                        meta.raw_width,
                        meta.raw_height,
                        meta.bytes_per_row,
                        meta.format,
                        meta.out_width,
                        meta.out_height,
                        meta.mean_luma,
                        meta.exposure_ms,
                        meta.gain
                    );
                }
            }
        }

        if last_print.elapsed() >= Duration::from_millis(750) {
            eprintln!(
                "[probe] rx={} crc_err={} batt={:.2}V chg={:.2}V temp={}C cliffs={:?} prox={}mm(sig={}) touch={} btn={} imu_a=[{:.2},{:.2},{:.2}]g imu_g=[{:.1},{:.1},{:.1}]dps mic_rms={:.4} trip={:?}",
                snap.rx_frames,
                snap.crc_errors,
                snap.battery_volts,
                snap.charger_volts,
                snap.body_temp_c,
                snap.cliffs,
                snap.prox.raw_range_mm,
                snap.prox.signal_rate_mcps,
                snap.touch_raw,
                snap.button_pressed,
                imu_sample.accel_g[0],
                imu_sample.accel_g[1],
                imu_sample.accel_g[2],
                imu_sample.gyro_dps[0],
                imu_sample.gyro_dps[1],
                imu_sample.gyro_dps[2],
                snap.mic_rms,
                trip
            );
            last_print = Instant::now();
        }

        let pixels = face.render(&state, dt, audio.current_rms());
        lcd.draw_rgb565(pixels);
        std::thread::sleep(Duration::from_millis(16));
    }

    eprintln!(
        "[probe] Done: cam_frames={} saved_jpg={} mic_samples={} (~{:.0} Hz)",
        last_cam_seq,
        saved_jpg,
        total_mic_samples,
        (total_mic_samples as f32) / 4.0
    );
    audio.play_chirp(ChirpPreset::Happy);
    std::thread::sleep(Duration::from_millis(350));
    lcd.clear();
    Ok(())
}

fn run_demo(esn: &str) -> Result<()> {
    let mut lcd = VectorLcd::init()?;
    let w = lcd.kind.width();
    let h = lcd.kind.height();
    eprintln!("LCD initialized: {:?} ({}x{})", lcd.kind, w, h);

    let audio = AudioEngine::start();
    let mut face = FaceRenderer::new(w, h);

    let sequence: &[(Emotion, ChirpPreset, f32, f32, &str, f32)] = &[
        (Emotion::Neutral, ChirpPreset::Hello, 0.0, 0.0, "VECTOR RUST M1", 1.8),
        (Emotion::Curious, ChirpPreset::Curious, 0.55, -0.25, "CURIOUS", 1.6),
        (Emotion::Happy, ChirpPreset::Happy, 0.0, 0.0, "HAPPY!", 1.6),
        (Emotion::Listening, ChirpPreset::Listening, -0.35, -0.15, "LISTENING", 1.6),
        (Emotion::Thinking, ChirpPreset::Thinking, 0.25, -0.40, "THINKING", 1.5),
        (Emotion::Alert, ChirpPreset::Alert, 0.0, 0.0, "ALERT", 1.4),
        (Emotion::Sleepy, ChirpPreset::Sleepy, 0.0, 0.20, esn, 1.5),
    ];

    let frame_period = Duration::from_micros(16_667); // 60 Hz
    let mut total_frames = 0u64;
    let demo_start = Instant::now();

    for &(emotion, chirp, gx, gy, label, dur_s) in sequence {
        audio.play_chirp(chirp);
        let state = FaceState {
            emotion,
            gaze_x: gx,
            gaze_y: gy,
            accent_rgb: None,
            overlay_text: Some(label.to_string()),
            brightness: None,
        };
        let step_start = Instant::now();
        let mut last = Instant::now();
        while step_start.elapsed().as_secs_f32() < dur_s {
            let now = Instant::now();
            let dt = now.duration_since(last).as_secs_f32();
            last = now;
            let rms = audio.current_rms();
            let pixels = face.render(&state, dt, rms);
            lcd.draw_rgb565(pixels);
            total_frames += 1;
            let spent = now.elapsed();
            if spent < frame_period {
                std::thread::sleep(frame_period - spent);
            }
        }
    }

    let elapsed = demo_start.elapsed().as_secs_f32();
    eprintln!(
        "M1 demo complete: {} frames in {:.2}s ({:.1} FPS)",
        total_frames,
        elapsed,
        (total_frames as f32) / elapsed
    );
    lcd.clear();
    Ok(())
}
