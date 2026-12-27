//! Camera side of the loopback body fixture. This process only reads stdin
//! and writes framed JPEGs to stdout. It has no device or network endpoint.
use crate::render::{
    render_camera_with_options, PairedTagRender, SimpleRng, TrayStripeRender, SIM_H, SIM_W,
};
use crate::stream::{Sensor, HEIGHT, WIDTH};
use crate::world::World;
use jpeg_encoder::{ColorType, Encoder};
use std::io::{self, BufRead, Write};
use vector_proto::{camera_stamp::CameraStamp, FlashlightMode};

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Sample {
    x: f32,
    y: f32,
    yaw: f32,
    pitch: f32,
    omega: f32,
    frame: u32,
    acquired_ms: u64,
    light: FlashlightMode,
    stripe: bool,
    #[serde(default)]
    hide_tag: bool,
    #[serde(default)]
    sensor: Option<Sensor>,
}

fn snap(world: &World, sample: Sample) -> Result<Vec<u8>, Box<dyn std::error::Error>> {
    let mut rng = SimpleRng::new(sample.frame as u64 + 1600);
    let stripe = TrayStripeRender {
        enabled: true,
        contrast_scale: if sample.stripe { 1. } else { 0.04 },
    };
    // The body sends axle coordinates. At a short standoff, rendering
    // the camera at the axle adds 34 mm of phantom rail clearance.
    let (sin, cos) = sample.yaw.sin_cos();
    // In stationary close-ups, the house center falls about 0.056 rad
    // above the pitch prediction in pixel coordinates (smaller image y).
    // The renderer already places the house 2 mm below the camera.
    let render = if sample.sensor.is_some() {
        crate::render::render_at::<WIDTH, HEIGHT>
    } else {
        render_camera_with_options
    };
    let (mut rgb, _, _) = render(
        world,
        sample.x + 34.0 * cos,
        sample.y + 34.0 * sin,
        sample.yaw,
        sample.pitch - 0.067,
        0.1,
        sample.omega,
        sample.light,
        Some(9.),
        Some(stripe),
        (!sample.hide_tag).then(PairedTagRender::id0_dim_mount),
        &mut rng,
    );
    let (width, height) = if let Some(sensor) = sample.sensor {
        sensor.expose(&mut rgb, sample.frame as u64);
        (WIDTH, HEIGHT)
    } else {
        (SIM_W, SIM_H)
    };
    let stamp = CameraStamp {
        frame_id: sample.frame,
        sensor_timestamp: sample.acquired_ms,
        acquired_ms: sample.acquired_ms,
    };
    let mut out = Vec::new();
    let mut enc = Encoder::new(&mut out, 62);
    enc.add_app_segment(15, &stamp.encode())?;
    enc.encode(&rgb, width as u16, height as u16, ColorType::Rgb)?;
    Ok(out)
}

pub(super) fn serve() -> Result<(), Box<dyn std::error::Error>> {
    let world = World::alcove_4leg_table(7.0);
    let mut out = io::stdout().lock();
    for line in io::stdin().lock().lines() {
        let image = snap(&world, serde_json::from_str(&line?)?)?;
        out.write_all(&(image.len() as u32).to_le_bytes())?;
        out.write_all(&image)?;
        out.flush()?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn native_sensor_uses_one_full_size_jpeg_and_preserves_the_capture_stamp() {
        let room = World::alcove_4leg_table(7.);
        for profile in ["full", "half", "third", "quarter"] {
            let sample = serde_json::json!({
                "x":210., "y":0., "yaw":std::f32::consts::PI, "pitch":0.17, "omega":0.,
                "frame":13, "acquired_ms":2489, "light":"full_white", "stripe":false,
                "sensor":profile,
            });
            let bytes = snap(&room, serde_json::from_value(sample).unwrap()).unwrap();
            let stamp = CameraStamp::from_jpeg(&bytes).unwrap();
            assert_eq!((stamp.frame_id, stamp.acquired_ms), (13, 2489));
            // Baseline SOF, 8-bit samples, H=0x012c W=0x0190.
            assert!(bytes
                .windows(9)
                .any(|w| w[..2] == [0xff, 0xc0] && w[4..] == [8, 1, 44, 1, 144]));
            let result = vector_brain::vision::analyze_jpeg(&bytes, 0.17, &[]).unwrap();
            if profile == "full" {
                assert!(result.tags.iter().any(|t| t.id == 0));
            }
        }
    }

    #[test]
    fn delayed_body_frame_is_a_decodable_tag_with_its_original_timestamp() {
        let bytes = snap(
            &World::alcove_4leg_table(7.),
            Sample {
                x: 210.,
                y: 0.,
                yaw: std::f32::consts::PI,
                pitch: 0.17,
                omega: 0.,
                frame: 13,
                acquired_ms: 2489,
                light: FlashlightMode::FullWhite,
                stripe: false,
                hide_tag: false,
                sensor: None,
            },
        )
        .unwrap();
        let stamp = CameraStamp::from_jpeg(&bytes).unwrap();
        assert_eq!((stamp.frame_id, stamp.acquired_ms), (13, 2489));
        let (rgb, gray) = vector_brain::vision::decode_jpeg_320x240(&bytes).unwrap();
        let v = vector_brain::vision::analyze_rgb_gray(&rgb, &gray, SIM_W, SIM_H, 0.17, &[]);
        assert!(v.tags.iter().any(|t| t.id == 0 && t.paired));
        let p = v.charger_pose_3d.expect("physical plaque");
        let range = 210.0 + 48.0 - 34.0;
        assert!((p.tz_mm - range).abs() < 12.0, "{p:?}");
    }
}
