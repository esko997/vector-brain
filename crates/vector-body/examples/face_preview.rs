//! Renders every face layout to PPM files for review on a desk.
//! `cargo run -p vector-body --example face_preview -- OUT_DIR`

#[allow(dead_code)]
#[path = "../src/face.rs"]
mod face;

use std::io::Write;
use vector_proto::{Emotion, FaceState, Screen};

fn main() -> std::io::Result<()> {
    let dir = std::env::args().nth(1).unwrap_or_else(|| ".".into());
    let shot = |name: &str, emotion: Emotion, screen: Option<Screen>, battery_pct: Option<u8>| {
        let state = FaceState {
            emotion,
            screen,
            battery_pct,
            ..Default::default()
        };
        let mut renderer = face::FaceRenderer::new(160, 80);
        let mut out = Vec::new();
        // Let the eyes settle into the layout, then stop between blinks.
        for _ in 0..70 {
            let voice = if matches!(state.screen, Some(Screen::InCall { .. })) { 0.12 } else { 0.0 };
            out = renderer.render(&state, 1.0 / 60.0, voice).to_vec();
        }
        let mut file = std::fs::File::create(format!("{dir}/{name}.ppm"))?;
        writeln!(file, "P6 160 80 255")?;
        for px in out {
            let (r, g, b) = ((px >> 11) as u8, ((px >> 5) & 0x3f) as u8, (px & 0x1f) as u8);
            file.write_all(&[r << 3 | r >> 2, g << 2 | g >> 4, b << 3 | b >> 2])?;
        }
        Ok::<(), std::io::Error>(())
    };
    let name = || "SAM".to_string();
    shot("neutral", Emotion::Neutral, None, Some(70))?;
    shot("listening", Emotion::Listening, None, None)?;
    shot("thinking", Emotion::Thinking, None, None)?;
    shot("greeting", Emotion::Happy, Some(Screen::Caption { text: "HI ALEX!".into() }), None)?;
    shot("caption", Emotion::Speaking, Some(Screen::Caption { text: "A GREY CAT! IS THAT MISO?".into() }), None)?;
    shot(
        "caption-long",
        Emotion::Speaking,
        Some(Screen::Caption { text: "I CAN SEE A SOFA, A LAMP AND SOMETHING SMALL AND GREY THAT MIGHT BE A CAT.".into() }),
        None,
    )?;
    shot("hearts", Emotion::Happy, Some(Screen::Hearts), None)?;
    shot("cat", Emotion::Curious, Some(Screen::Cat { name: "MISO!".into() }), None)?;
    shot("going-home", Emotion::Docking, Some(Screen::GoingHome), Some(18))?;
    shot("ringing", Emotion::Happy, Some(Screen::Ringing { name: name() }), None)?;
    shot("in-call", Emotion::Happy, Some(Screen::InCall { name: name(), seconds: 42 }), None)?;
    shot("night", Emotion::Sleepy, Some(Screen::Night), None)?;
    Ok(())
}
