//! Replay one camera view, with or without the optional model.
//! Usage: dock_replay MODEL_OR_DASH [--stationary] [--dim-plate|--dim-search] [--pitch RADIANS] JPEG...
//! Use --stationary only on one fixed, ordered burst. Restart after movement
//! or a change of illumination. By default every image is decoded separately.
//! --dim-search models a marked sweep or a stopped check at long range.
//! --dim-plate models a stopped check after a close unpaired ID.
//! No saved templates, motion or confirmation filter is simulated.
use anyhow::{ensure, Context, Result};
use serde_json::json;
use std::{env, fs, path::Path, time::Instant};
use vector_brain::{charger_cnn, vision};
use vector_proto::camera_stamp::CameraStamp;

fn main() -> Result<()> {
    let mut args = env::args_os().skip(1);
    let model = args
        .next()
        .context("expected a model path or '-' for native")?;
    if model != "-" {
        ensure!(
            charger_cnn::load_global_charger_cnn(Path::new(&model)),
            "invalid model"
        );
    }
    let mut stack = None;
    let mut retry = vision::DimRetry::None;
    let mut pitch = 0.2f32;
    let mut args = args.peekable();
    loop {
        match args.peek().and_then(|s| s.to_str()) {
            Some("--stationary") => {
                args.next();
                stack = Some(vision::FrameStacker::default());
            }
            Some(mode @ ("--dim-plate" | "--dim-search")) => {
                ensure!(retry == vision::DimRetry::None, "choose one retry mode");
                retry = if mode == "--dim-search" {
                    vision::DimRetry::FindPrint
                } else {
                    vision::DimRetry::CheckPlate
                };
                args.next();
            }
            Some("--pitch") => {
                args.next();
                pitch = args
                    .next()
                    .context("missing pitch")?
                    .to_string_lossy()
                    .parse()?;
                ensure!((-0.7..=0.7).contains(&pitch), "invalid camera pitch");
            }
            _ => break,
        }
    }
    let mut last = None;
    let mut count = 0;
    for path in args {
        let bytes = fs::read(&path).with_context(|| format!("reading {path:?}"))?;
        let stamp = CameraStamp::from_jpeg(&bytes);
        let identity = stamp.map(|s| (s.frame_id, s.sensor_timestamp));
        if identity.is_some() && last == identity {
            continue;
        }
        last = identity;
        let start = Instant::now();
        let v = vision::analyze_docking_jpeg(&bytes, pitch, &[], stack.as_mut(), true, retry)
            .with_context(|| format!("decoding {path:?}"))?;
        let us = start.elapsed().as_micros() as u64;
        println!(
            "{}",
            json!({"index":count, "file":Path::new(&path).file_name().and_then(|s| s.to_str()),
            "frame_id":stamp.map(|s|s.frame_id), "acquired_ms":stamp.map(|s|s.acquired_ms),
             "exposures": stack.as_ref().map_or(1, vision::FrameStacker::depth),
            "print_read":stack.as_ref().map(vision::FrameStacker::print_read),
            "pitch":pitch,
            "tags":v.tags.iter().map(|t|json!({"id":t.id,"errors":t.bit_errors,"exposures":t.exposures,"boosted":t.contrast_recovered,"paired":t.paired,"quad":t.corners_px})).collect::<Vec<_>>(),
            "vision_us":us, "hit":v.charger_detected,"source":v.charger_source,
            "cx":v.charger_cx_norm,"range":v.charger_dist_mm,"pose":v.charger_pose_3d,
            "tray":v.tray.map(|t|json!({"lat":t.lateral_mm,"normal":t.normal_yaw_rad,
                "confidence":t.confidence,"rms":t.edge_rms_px, "width_slope":t.width_slope}))})
        );
        count += 1;
    }
    ensure!(count > 0, "no input frames");
    Ok(())
}
