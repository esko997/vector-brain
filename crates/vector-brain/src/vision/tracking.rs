//! A small motion can merge the dark border with the charger backing
//! during component extraction. Use the previous outline as a search box
//! for one exposure. Every corner, bit and house point must be measured
//! again in the current image before the observation can be used.
use super::{tag, DetectedTag, VisionResult, TAG_PHYSICAL_MM};
use crate::charger_pose::solve_upright_square_pose;
use image::DynamicImage;
use vector_proto::camera_stamp::CameraStamp;

pub(super) type Corners = [(f32, f32); 4];

pub(super) fn follows(previous: Option<CameraStamp>, next: Option<CameraStamp>) -> bool {
    let (Some(a), Some(b)) = (previous, next) else {
        return false;
    };
    b.acquired_ms > a.acquired_ms
        && b.acquired_ms - a.acquired_ms <= 450
        && b.sensor_timestamp > a.sensor_timestamp
        && (1..=i32::MAX as u32).contains(&b.frame_id.wrapping_sub(a.frame_id))
}

pub(super) fn hint(view: &VisionResult) -> Option<Corners> {
    if view.charger_source != "apriltag" || view.charger_pose_3d?.reproj_err_px > 1.6 {
        return None;
    }
    let t = view
        .tags
        .iter()
        .find(|t| t.id == 0 && t.paired && t.bit_errors <= 1)?;
    (0.066..=0.25)
        .contains(&t.width_norm)
        .then_some(t.corners_px)
}

pub(super) fn recover(
    view: &mut VisionResult,
    img: &DynamicImage,
    gray: &[u8],
    pitch: f32,
    prior: Corners,
) -> Option<()> {
    if (img.width(), img.height()) != (400, 300) || !view.tags.is_empty() {
        return None;
    }
    let pixels = img.to_luma8();
    let initial = prior.map(|(x, y)| (x * 1.25, y * 1.25));
    let (0, measured, 0) = tag::decode(&pixels, 400, 300, initial)? else {
        return None;
    };
    let q = measured.map(|(x, y)| (0.8 * x, 0.8 * y));
    if q.iter()
        .zip(prior)
        .any(|(&(x, y), (u, v))| (x - u).hypot(y - v) > 4.)
    {
        return None;
    }
    let paper = solve_upright_square_pose(q, 320, 240, pitch, TAG_PHYSICAL_MM)
        .filter(|p| p.reproj_err_px <= 1.35 && p.normal_yaw_rad.abs() < 0.83)?;
    let mut p = tag::guided_house(&pixels, 400, 300, pitch, measured, paper.dist_mm)?;
    p.corners_px = p.corners_px.map(|(x, y)| (0.8 * x, 0.8 * y));
    p.reproj_err_px *= 0.8;
    if !(0.0..=1.35).contains(&p.reproj_err_px) || !tag::paired_house(q, paper.dist_mm, p) {
        return None;
    }
    let width = (q[1].0 - q[0].0 + q[2].0 - q[3].0) / 640.;
    view.tags.push(DetectedTag {
        id: 0,
        corners_px: q,
        quad: q.map(|(x, y)| (x / 320., y / 240.)),
        bit_errors: 0,
        contrast_recovered: false,
        exposures: 1,
        paired: true,
        cx_norm: q.iter().map(|v| v.0).sum::<f32>() / 640. - 1.,
        cy_norm: q.iter().map(|v| v.1).sum::<f32>() / 480. - 1.,
        width_norm: width,
        dist_mm: paper.dist_mm,
        bearing_rad: -paper.tx_mm.atan2(paper.tz_mm),
    });
    view.charger_detected = true;
    view.charger_source = "apriltag";
    view.charger_cx_norm = p.corners_px.iter().map(|v| v.0).sum::<f32>() / 640. - 1.;
    view.charger_size_norm = width;
    view.charger_dist_mm = p.dist_mm;
    view.charger_pose_3d = Some(p);
    view.tray = crate::tray_stripe::estimate(gray, 320, 240, p.corners_px);
    Some(())
}
