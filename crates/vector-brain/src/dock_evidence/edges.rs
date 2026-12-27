//! Estimate a shared vanishing direction from the horizontal edges of
//! the printed square and the factory backplate. No printed dimensions,
//! center offset or coplanarity assumption enters the range or bearing.
use super::{rail_aim, ChargerPose3D, VisionOverlay};
use crate::charger_pose::{POSE_HFOV_RAD, POSE_VFOV_RAD};

/// After removing pitch, a horizontal edge has v = m*u + b in normalized
/// image coordinates. Parallel edges have m = -b*tan(phi). Allow a small
/// common slope offset for roll. Reject observations with poor leverage.
pub(super) fn estimate(v: &VisionOverlay, p: ChargerPose3D, pitch: f32) -> Option<f32> {
    let paper = v
        .detected_tags
        .iter()
        .find(|t| t.id == 0 && t.paired && t.bit_errors <= 1)?
        .quad?;
    paired_direction(paper, p, pitch)
}

/// A second way to sample one exposure can recover the code on a
/// house whose individual outline fits the wrong viewing direction.
/// Check all four horizontal edges before accepting such a close pair.
pub(crate) fn paired_direction(
    paper: [(f32, f32); 4],
    p: ChargerPose3D,
    pitch: f32,
) -> Option<f32> {
    if !(-0.5..=0.6).contains(&pitch) || !(110.0..=265.).contains(&p.tz_mm) {
        return None;
    }
    let house = p.corners_px.map(|(x, y)| (x / 320., y / 240.));
    let (s, c) = pitch.sin_cos();
    let project = |(x, y): (f32, f32)| {
        let u = (2. * x - 1.) * (POSE_HFOV_RAD * 0.5).tan();
        let v = (2. * y - 1.) * (POSE_VFOV_RAD * 0.5).tan();
        (u / (v * s + c), (v * c - s) / (v * s + c))
    };
    let mut samples = [(0., 0.); 4];
    let mut lean = [0.; 2];
    for (i, quad) in [paper, house].into_iter().enumerate() {
        let q = quad.map(project);
        // A tilted sheet changes the slope of both of its horizontal
        // edges. Its two vertical edges give an independent, opposite
        // signed roll estimate in the same pitch-corrected frame.
        for (top, bottom) in [(0, 3), (1, 2)] {
            let (x, y) = q[top];
            let (u, v) = q[bottom];
            if !(0.115..0.65).contains(&(v - y)) {
                return None;
            }
            lean[i] += 0.5 * (u - x) / (v - y);
        }
        if !(-0.065..=0.065).contains(&lean[i]) {
            return None;
        }
        for (j, (left, right)) in [(0, 1), (3, 2)].into_iter().enumerate() {
            let (u, v) = q[left];
            let (x, y) = q[right];
            if !(0.115..0.65).contains(&(x - u)) {
                return None;
            }
            let m = (y - v) / (x - u);
            samples[2 * i + j] = (v - m * u, m);
        }
    }
    if !(0.27..=1.15).contains(&(samples[3].0 - samples[0].0)) {
        return None;
    }
    let b0 = samples.iter().map(|(b, _)| b).sum::<f32>() * 0.25;
    let m0 = samples.iter().map(|(_, m)| m).sum::<f32>() * 0.25;
    let slope = samples
        .iter()
        .map(|(b, m)| (b - b0) * (m - m0))
        .sum::<f32>()
        / samples.iter().map(|(b, _)| (b - b0).powi(2)).sum::<f32>();
    let roll = m0 - slope * b0;
    let error = samples
        .iter()
        .map(|(b, m)| (m - roll - slope * b).powi(2))
        .sum::<f32>();
    // Keep the four-line fit as a consistency check. Shrink each
    // vertical-edge correction toward zero because a pixel of corner
    // noise on a small tag can resemble the slope of a tilted sheet.
    let moment = samples
        .iter()
        .enumerate()
        .map(|(i, (b, m))| b * (m + 0.75 * lean[i / 2]))
        .sum::<f32>();
    let lever = samples.iter().map(|(b, _)| b * b).sum::<f32>();
    let phi = (-moment / lever).atan();
    (phi.abs() <= 0.45
        && (phi + slope.atan()).abs() <= 0.15
        && roll.abs() <= 0.045
        && error <= 0.0036
        && (phi - p.normal_yaw_rad).abs() <= 0.23)
        .then_some(phi)
}

/// The original two views must agree first, including the rail veto.
/// Limit the change in the aim point at the rail to less than 5 mm.
pub(super) fn refine(
    p: ChargerPose3D,
    first: Option<f32>,
    second: Option<f32>,
) -> Option<ChargerPose3D> {
    let (a, b) = (first?, second?);
    if !(-0.45..=0.45).contains(&a)
        || !(-0.45..=0.45).contains(&b)
        || (a - b).abs() > 0.085
        || !p.normal_yaw_rad.is_finite()
        || !p.tx_mm.is_finite()
        || !(110.0..=265.).contains(&p.tz_mm)
        || !(0.0..=1.6).contains(&p.reproj_err_px)
    {
        return None;
    }
    rail_aim(p)?;
    let delta = (0.5 * (a + b) - p.normal_yaw_rad).clamp(-0.075, 0.075);
    let phi = p.normal_yaw_rad + delta;
    let (s, c) = phi.sin_cos();
    let corrected = ChargerPose3D {
        normal_yaw_rad: phi,
        lateral_mm: -(p.tx_mm * c + p.tz_mm * s),
        forward_mm: p.tz_mm * c - p.tx_mm * s,
        ..p
    };
    rail_aim(corrected)?;
    Some(corrected)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dock_evidence::{Maneuver, StandoffViews};
    use crate::state::DetectedTagUi;

    // Project exact parallel edges. The upper square is both recessed
    // and shifted sideways. Its absolute centre must not steer the turn.
    fn view(phi: f32, pitch: f32) -> (VisionOverlay, ChargerPose3D) {
        rotated(phi, pitch, 0.)
    }

    fn rotated(phi: f32, pitch: f32, tilt: f32) -> (VisionOverlay, ChargerPose3D) {
        let (s, c) = pitch.sin_cos();
        let square = |x0: f32, y0: f32, z0: f32, half: f32, rotation: f32| {
            [(-half, -half), (half, -half), (half, half), (-half, half)].map(|(u, v)| {
                let (sr, cr) = rotation.sin_cos();
                let (u, v) = (cr * u - sr * v, sr * u + cr * v);
                let x = x0 + u * phi.cos();
                let z = z0 + u * phi.sin();
                let y = y0 + v;
                let depth = z * c - y * s;
                (
                    0.5 + 0.5 * x / depth / (0.5 * POSE_HFOV_RAD).tan(),
                    0.5 + 0.5 * (y * c + z * s) / depth / (0.5 * POSE_VFOV_RAD).tan(),
                )
            })
        };
        let pose = ChargerPose3D {
            forward_mm: 210.,
            tz_mm: 210.,
            dist_mm: 210.,
            corners_px: square(0., -15., 210., 26., 0.).map(|(u, v)| (320. * u, 240. * v)),
            ..Default::default()
        };
        let tag = DetectedTagUi {
            id: 0,
            bit_errors: 1,
            contrast_recovered: false,
            exposures: 1,
            paired: true,
            quad: Some(square(7., -78., 225., 24., tilt)),
            cx_norm: 0.,
            cy_norm: 0.,
            dist_mm: 225.,
        };
        (
            VisionOverlay {
                frame_seq: 7,
                frame_ms: 1200,
                frame_pitch_rad: Some(pitch),
                detected_tags: vec![tag],
                charger_source: "apriltag".to_owned(),
                charger_pose_3d: Some(pose),
                ..Default::default()
            },
            pose,
        )
    }

    #[test]
    fn inconsistent_outline_normal_cannot_confirm_a_recovered_code() {
        let (v, mut p) = view(0., 0.17);
        let q = v.detected_tags[0].quad.unwrap();
        assert!(paired_direction(q, p, 0.17).is_some());
        p.normal_yaw_rad = 0.34;
        assert!(paired_direction(q, p, 0.17).is_none());
    }

    #[test]
    fn recovers_either_sign_at_different_head_angles() {
        for phi in [-0.10, 0.0, 0.10] {
            for pitch in [-0.12, 0.09, 0.24] {
                let (v, p) = view(phi, pitch);
                assert!((estimate(&v, p, pitch).unwrap() - phi).abs() < 1e-5);
            }
        }
    }

    #[test]
    fn small_sheet_roll_keeps_the_yaw_sign_and_large_roll_disables_refinement() {
        for phi in [-0.08, 0.08] {
            for rotation in [-0.025, 0.025] {
                let (v, p) = rotated(phi, 0.09, rotation);
                let measured = estimate(&v, p, 0.09).unwrap();
                assert!((measured - phi).abs() < 0.025);
            }
            let (v, p) = rotated(phi, 0.09, 0.09);
            assert_eq!(estimate(&v, p, 0.09), None);
        }
    }

    #[test]
    fn absent_frame_pitch_preserves_the_original_direction() {
        let (mut v, p) = view(0.05, 0.1);
        let mut history = StandoffViews::default();
        assert!(history.accept(&v, p, Maneuver::PairedTurn).is_none());
        v.frame_seq += 1;
        v.frame_ms += 200;
        v.frame_pitch_rad = None;
        let fixed = history.accept(&v, p, Maneuver::PairedTurn).unwrap();
        assert_eq!(fixed.normal_yaw_rad, p.normal_yaw_rad);
    }

    #[test]
    fn requires_associated_id_and_well_ordered_edges() {
        let (mut v, p) = view(0.07, 0.12);
        v.detected_tags[0].paired = false;
        assert_eq!(estimate(&v, p, 0.12), None);
        v.detected_tags[0].paired = true;
        v.detected_tags[0].id = 1;
        assert_eq!(estimate(&v, p, 0.12), None);
        v.detected_tags[0].id = 0;
        v.detected_tags[0].quad.as_mut().unwrap().swap(0, 1);
        assert_eq!(estimate(&v, p, 0.12), None);
        assert_eq!(estimate(&v, p, f32::NAN), None);
    }

    #[test]
    fn retains_original_and_new_rail_vetoes_and_limits_displacement() {
        let (_, p) = view(-0.12, 0.12);
        let apply = |p| refine(p, Some(-0.12), Some(-0.1));
        let fixed = apply(p).unwrap();
        assert_eq!(fixed.normal_yaw_rad, -0.075);
        assert_eq!((fixed.tx_mm, fixed.tz_mm), (p.tx_mm, p.tz_mm));
        assert!(fixed.lateral_mm > 0.);
        assert!(65. * fixed.normal_yaw_rad.sin().abs() < 5.);
        assert!(apply(ChargerPose3D {
            lateral_mm: 51.,
            ..p
        })
        .is_none());
        let blocked = ChargerPose3D {
            lateral_mm: 35.,
            tx_mm: -35.,
            ..p
        };
        assert!(rail_aim(blocked).is_some() && apply(blocked).is_none());
        assert!(refine(p, None, Some(0.)).is_none());
        assert!(refine(p, Some(-0.1), Some(0.1)).is_none());
        assert!(refine(p, Some(f32::NAN), Some(0.)).is_none());
        assert!(apply(ChargerPose3D {
            reproj_err_px: 1.7,
            ..p
        })
        .is_none());
    }

    #[test]
    fn changes_only_a_fresh_paired_turn() {
        for motion in [
            Maneuver::PairedTurn,
            Maneuver::StripeTurn,
            Maneuver::PlaqueTurn,
            Maneuver::Recenter,
            Maneuver::Setback,
        ] {
            let (mut v, p) = view(0.04, 0.1);
            let mut history = StandoffViews::default();
            for _ in 0..2 {
                assert!(history.accept(&v, p, motion).is_none());
            }
            v.frame_seq += 1;
            v.frame_ms += 200;
            let fixed = history.accept(&v, p, motion).unwrap();
            let target = if motion == Maneuver::PairedTurn {
                0.04
            } else {
                0.
            };
            assert!((fixed.normal_yaw_rad - target).abs() < 1e-5);
            v.frame_seq += 1;
            v.frame_ms += 900;
            assert!(history.accept(&v, p, motion).is_none());
        }
    }
}
