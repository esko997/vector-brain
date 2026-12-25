mod audio;
mod face;
mod lcd;

use anyhow::Result;
use audio::AudioEngine;
use face::FaceRenderer;
use lcd::{read_esn, read_hw_version, VectorLcd};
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

    eprintln!("Usage: vector-body --demo");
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
