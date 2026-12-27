//! Opt-in camera benchmark. Existing uncompressed renderings stay fixed.
//! Render at the body output size, compress once, then go through the
//! production JPEG decoder, sampling and single-exposure fallback paths.
use crate::{sim::SimConfig, world::World};
use jpeg_encoder::{ColorType, Encoder};

pub const WIDTH: usize = 400;
pub const HEIGHT: usize = 300;

#[derive(Debug, Clone, Copy)]
pub struct Camera {
    /// Difference between the rendering and fit pitches. This models
    /// observed image height, not a calibration of the physical head.
    pub drop_rad: f32,
    pub sensor: Sensor,
    pub require_tag: bool,
    pub stack: bool,
}

/// Stress the JPEG input independently from motion, floor and lighting
/// telemetry. These are digital signal fractions, not measurements of lux.
/// Use separate random streams to keep the physics identical across settings.
#[derive(Clone, Copy, Debug, Default, serde::Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Sensor {
    #[default]
    Full,
    Half,
    Third,
    Quarter,
}

impl Sensor {
    pub fn expose(self, rgb: &mut [u8], frame: u64) {
        use crate::render::SimpleRng;
        let (scale, read, pattern) = match self {
            Self::Full => return,
            Self::Half => (0.50, 7.6, 2.4),
            Self::Third => (0.33, 7.2, 2.6),
            Self::Quarter => (0.25, 6.6, 2.7),
        };
        // Four centered uniform deviates, standardized to unit variance.
        // A fixed offset repeats at the same photosite on every exposure.
        let unit =
            |g: &mut SimpleRng| (g.signed() + g.signed() + g.signed() + g.signed()) * 0.8660254;
        let mut temporal = SimpleRng::new(frame.wrapping_mul(0xa2c79ba3));
        let mut fixed = SimpleRng::new(81737109);
        for pixel in rgb.chunks_exact_mut(3) {
            let offset = unit(&mut temporal) * read + unit(&mut fixed) * pattern;
            for v in pixel {
                *v = (*v as f32 * scale + offset).round().clamp(0., 255.) as u8;
            }
        }
    }
}

pub fn encode(rgb: &[u8]) -> Vec<u8> {
    assert_eq!(rgb.len(), WIDTH * HEIGHT * 3);
    let mut jpeg = Vec::new();
    Encoder::new(&mut jpeg, 62)
        .encode(rgb, WIDTH as u16, HEIGHT as u16, ColorType::Rgb)
        .expect("valid synthetic sensor frame");
    jpeg
}

pub fn suite() -> Vec<(World, SimConfig)> {
    let base = crate::field_tray::suite();
    let mut result = Vec::new();
    // Same starting poses but two distinct sources of image error. One
    // approximates the observed mount, the second stresses dimmer images
    // with the opposite sign of print roll and a larger optical offset.
    for (start, label, drop_rad, roll_deg) in [
        (2400, "jpeg_mount", 0.067, 1.0_f32),
        (2500, "jpeg_shadow", 0.105, -1.4_f32),
    ] {
        for (i, (world, original)) in base[..20].iter().enumerate() {
            let mut cfg = original.clone();
            cfg.seed = start + i as u64;
            cfg.scenario = "stream_approach".into();
            cfg.start_x_mm = if i < 10 { 444. } else { 297. };
            cfg.start_y_mm = [-23., -9., 0., 9., 23.][i / 2 % 5];
            let h = cfg.hardware.as_mut().unwrap();
            h.label = label;
            h.camera_stream = Some(Camera {
                drop_rad,
                sensor: Sensor::Full,
                require_tag: false,
                stack: false,
            });
            let tag = h.paired_tag.as_mut().unwrap();
            tag.offset_y_mm = 6.;
            tag.recess_mm = 15.;
            tag.roll_rad = roll_deg.to_radians();
            if start == 2500 {
                tag.plaque_illum_scale = 0.27;
                tag.contrast_scale = 0.70;
                h.luma_cap = 5.;
            }
            result.push((world.clone(), cfg));
        }
    }
    result
}

/// Blind comparison grid. Vary turn direction, individual wheel strengths,
/// gyro bias, the installation of the marker and image delivery separately.
/// The matched-pose suites intentionally correlate several of these terms.
pub fn varied(batch: u32) -> Vec<(World, SimConfig)> {
    starts(batch, None)
}

/// Keep the outward-facing half of the varied grid. Generate the other
/// half too so all jitter, yaw and hardware draws retain their old seeds.
pub fn outbound(batch: u32, target_mm: u16) -> Vec<(World, SimConfig)> {
    assert!((250..=500).contains(&target_mm));
    starts(batch, Some(target_mm))
}

fn starts(batch: u32, target_mm: Option<u16>) -> Vec<(World, SimConfig)> {
    use crate::render::SimpleRng;
    let base = crate::field_tray::suite();
    // Preserve the published batch zero. Keep any additional groups
    // disjoint in both sensor seed and initial-condition sequence.
    let first_seed = if batch == 0 {
        2600
    } else {
        10_000 + u64::from(batch) * 100
    };
    let offset = u64::from(batch).wrapping_mul(0xd1b5_4a32_d192_ed03);
    let mut rng = SimpleRng::new(74_109 ^ offset);
    let mut tests = Vec::new();
    for i in 0..72 {
        let (world, mut cfg) = base[20 * (i % 3)].clone();
        cfg.seed = first_seed + i as u64;
        cfg.scenario = "varied_approach".into();
        let departing = i % 2 == 0;
        // The original 444 mm starts model a 440 mm rollout with
        // 4 mm of coast. Hold the same offset at shorter distances.
        let start = if departing { f32::from(target_mm.unwrap_or(440)) + 4. } else { 298. };
        cfg.start_x_mm = start + 18. * rng.signed();
        cfg.start_y_mm = 32. * rng.signed();
        cfg.start_yaw_rad = (if departing { 0. } else { 180. } + 5. * rng.signed()).to_radians();
        cfg.left_wheel_scale = 1. + 0.04 * rng.signed();
        cfg.right_wheel_scale = 1. + 0.04 * rng.signed();
        cfg.gyro_bias_dps = 0.35 * rng.signed();
        cfg.battery_volts = 3.93 + 0.16 * rng.signed();
        cfg.camera_delay_ticks = if rng.signed() < -0.35 { 3 } else { 2 };
        let hw = cfg.hardware.as_mut().unwrap();
        hw.camera_stream = Some(Camera {
            drop_rad: 0.067 + 0.035 * rng.signed(),
            sensor: Sensor::Full,
            require_tag: false,
            stack: false,
        });
        hw.luma_cap = 7. + 3. * rng.signed();
        let tag = hw.paired_tag.as_mut().unwrap();
        tag.offset_y_mm = 8. * rng.signed();
        tag.recess_mm = 12. + 6. * rng.signed();
        tag.offset_z_mm = 3. * rng.signed();
        tag.roll_rad = (1.5 * rng.signed()).to_radians();
        tag.plaque_illum_scale = 0.36 + 0.10 * rng.signed();
        tag.contrast_scale = 0.8 + 0.12 * rng.signed();
        if departing || target_mm.is_none() {
            tests.push((world, cfg));
        }
    }
    tests
}

#[derive(Default)]
pub(crate) struct Burst {
    pub stack: vector_brain::vision::FrameStacker,
    pub capture: vector_brain::vision::CaptureHistory,
    previous: Option<([i32; 4], vector_proto::FlashlightMode)>,
}

impl Burst {
    /// Approximate the controller's motion gate at JPEG delivery. The
    /// simulator samples encoders every 100 ms and models only yaw rate.
    pub fn still(
        &mut self,
        enc: [i32; 4],
        light: vector_proto::FlashlightMode,
        quiet: bool,
        age_ms: u64,
    ) -> bool {
        let prev = self.previous.replace((enc, light));
        quiet && age_ms < 350 && prev.is_some_and(|(before, l)| {
            l == light && (0..4).all(|i| enc[i].abs_diff(before[i]) <= 2)
        })
    }
}

pub(crate) fn stamp(jpeg: &mut Vec<u8>, seq: u64, acquired_ms: u64) {
    let header = vector_proto::camera_stamp::CameraStamp {
        frame_id: seq as u32,
        sensor_timestamp: acquired_ms,
        acquired_ms,
    };
    jpeg.splice(2..2, [0xff, 0xef, 0, 26].into_iter().chain(header.encode()));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shorter_outbound_poses_preserve_heading_noise_and_drivetrain() {
        let all = varied(91);
        let old = outbound(91, 440);
        let near = outbound(91, 300);
        assert_eq!((all.len(), old.len(), near.len()), (72, 36, 36));
        for ((a, b), c) in all.iter().step_by(2).zip(&old).zip(&near) {
            let (a, b, c) = (&a.1, &b.1, &c.1);
            assert_eq!(a.start_x_mm, b.start_x_mm);
            assert!((b.start_x_mm - c.start_x_mm - 140.).abs() < 0.001);
            for p in [b, c] {
                assert_eq!(p.seed, a.seed);
                assert_eq!(p.start_y_mm, a.start_y_mm);
                assert_eq!(p.start_yaw_rad, a.start_yaw_rad);
                assert!(p.start_yaw_rad.abs() < 0.09);
                assert_eq!(p.left_wheel_scale, a.left_wheel_scale);
                assert_eq!(p.right_wheel_scale, a.right_wheel_scale);
                assert_eq!(p.gyro_bias_dps, a.gyro_bias_dps);
                assert_eq!(p.camera_delay_ticks, a.camera_delay_ticks);
                assert_eq!(p.hardware.as_ref().unwrap().luma_cap, a.hardware.as_ref().unwrap().luma_cap);
            }
        }
    }

    #[test]
    fn stacking_requires_quiet_encoders_a_recent_frame_and_the_same_light() {
        use vector_proto::FlashlightMode::{Off, FullWhite};
        let mut burst = Burst::default();
        assert!(!burst.still([0; 4], Off, true, 200));
        assert!(burst.still([0; 4], Off, true, 200));
        assert!(!burst.still([0; 4], FullWhite, true, 200));
        assert!(!burst.still([0, 0, 0, 5], FullWhite, true, 200));
        assert!(!burst.still([0; 4], FullWhite, true, 200));
        assert!(!burst.still([0; 4], FullWhite, true, 350));
        assert!(!burst.still([0; 4], FullWhite, false, 200));
        assert!(burst.still([0; 4], FullWhite, true, 300));
    }

    #[test]
    fn a_gap_resets_the_same_production_stacker_used_for_camera_data() {
        use vector_brain::vision::{analyze_jpeg_stacked, FrameStacker};
        let image = encode(&vec![12; WIDTH * HEIGHT * 3]);
        let mut stack = FrameStacker::default();
        for (seq, ms, depth) in [(1, 0, 1), (2, 200, 2), (3, 400, 3), (4, 1000, 1)] {
            let mut jpeg = image.clone();
            stamp(&mut jpeg, seq, ms);
            assert!(analyze_jpeg_stacked(&jpeg, 0., &[], Some(&mut stack), true).is_some());
            assert_eq!(stack.depth(), depth);
            assert!(analyze_jpeg_stacked(&jpeg, 0., &[], Some(&mut stack), true).is_none());
        }
    }


    #[test]
    fn sensor_changes_with_exposure_but_never_with_thread_order() {
        let observe = |s: Sensor, tick| {
            let mut patch = vec![128; 3 * 4096];
            s.expose(&mut patch, tick);
            assert!(patch.chunks_exact(3).all(|p| p[0] == p[1] && p[1] == p[2]));
            patch
        };
        assert_eq!(observe(Sensor::Full, 9), vec![128; 3 * 4096]);
        for (s, target) in [
            (Sensor::Half, 64.),
            (Sensor::Third, 42.24),
            (Sensor::Quarter, 32.),
        ] {
            let frame = observe(s, 9);
            assert_ne!(frame, observe(s, 10));
            assert_eq!(frame, observe(s, 9));
            let mean = frame.iter().map(|&p| p as f32).sum::<f32>() / frame.len() as f32;
            assert!((mean - target).abs() < 0.7);
        }
    }

    #[test]
    fn varied_grid_breaks_bias_correlation() {
        let all = varied(0);
        assert_eq!(all.len(), 72);
        for chunk in all.chunks(24) {
            let mut directions = [false; 4];
            for (_, c) in chunk {
                let side = usize::from(c.left_wheel_scale > c.right_wheel_scale);
                let bias = usize::from(c.gyro_bias_dps > 0.);
                directions[side + 2 * bias] = true;
                assert!((280.0..=462.).contains(&c.start_x_mm));
                assert!(c.start_y_mm.abs() <= 32.);
            }
            assert!(directions.iter().all(|v| *v));
        }
    }

    #[test]
    fn batches_reproduce_and_separate_experiments() {
        let base = varied(0);
        assert_eq!((base[0].1.seed, base[71].1.seed), (2600, 2671));
        let other = varied(1);
        assert_eq!(other[0].1.seed, 10100);
        assert_ne!(other[0].1.start_y_mm, base[0].1.start_y_mm);
        assert_eq!(other[23].1.start_x_mm, varied(1)[23].1.start_x_mm);
        assert!(other.last().unwrap().1.seed < varied(2)[0].1.seed);
    }

    #[test]
    fn stream_round_trip_and_legacy_isolation() {
        let image = encode(&vec![7; WIDTH * HEIGHT * 3]);
        let result = vector_brain::vision::analyze_jpeg(&image, 0.17, &[]).unwrap();
        assert!(result.tags.is_empty() && !result.charger_detected);
        let s = suite();
        assert_eq!(s.len(), 40);
        for i in 0..20 {
            let (left, right) = (&s[i].1, &s[20 + i].1);
            assert_eq!(left.start_y_mm, right.start_y_mm);
            assert_eq!(left.start_yaw_rad, right.start_yaw_rad);
            assert!(left.hardware.as_ref().unwrap().camera_stream.is_some());
            assert!(right.hardware.as_ref().unwrap().camera_stream.is_some());
        }
        assert!(crate::field_tray::suite().iter().all(|(_, c)| c
            .hardware
            .as_ref()
            .unwrap()
            .camera_stream
            .is_none()));
    }
}
