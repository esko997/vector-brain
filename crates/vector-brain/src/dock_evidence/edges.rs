//! Estimate a shared vanishing direction from the horizontal edges of
//! the printed square and the factory backplate. No printed dimensions,
//! center offset or coplanarity assumption enters the range or bearing.
use super::{rail_aim, ChargerPose3D, VisionOverlay};
use crate::charger_pose::{POSE_HFOV_RAD, POSE_VFOV_RAD};

/// After removing pitch, a horizontal edge has v = m*u + b in normalized
/// image coordinates. Parallel edges have m = -b*tan(phi). Allow a small
/// common slope offset for roll. Reject observations with poor leverage.
pub(super) fn estimate(v: &VisionOverlay, p: ChargerPose3D, pitch: f32) -> Option<f32> {
    if !(-0.5..=0.6).contains(&pitch) || !(110.0..=265.).contains(&p.tz_mm) {
        return None;
    }
    let paper = v
        .detected_tags
        .iter()
        .find(|t| t.id == 0 && t.paired && t.bit_errors <= 1)?
        .quad?;
    let house = p.corners_px.map(|(x, y)| (x / 320., y / 240.));
    let (s, c) = pitch.sin_cos();
    let project = |(x, y): (f32, f32)| {
        let u = (2. * x - 1.) * (POSE_HFOV_RAD * 0.5).tan();
        let v = (2. * y - 1.) * (POSE_VFOV_RAD * 0.5).tan();
        (u / (v * s + c), (v * c - s) / (v * s + c))
    };
    let mut samples = [(0., 0.); 4];
    for (i, quad) in [paper, house].into_iter().enumerate() {
        let q = quad.map(project);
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
    let phi = (-slope).atan();
    (phi.abs() <= 0.45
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
    if (a - b).abs() > 0.085 || p.reproj_err_px > 1.6 {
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
