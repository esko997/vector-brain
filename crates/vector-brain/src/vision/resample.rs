//! A single frame can lose the thin white ridges or a black data cell
//! under nearest-neighbor sampling. Read the same square a second way.
//! This is still ONE observation. Never add a vote, ID or room feature.
use super::{detect_apriltags, downscale_rgb_gray, tag, DetectedTag};
use crate::charger_pose::ChargerPose3D;
use image::{imageops, DynamicImage};

fn same_print(original: &DetectedTag, other: &DetectedTag) -> bool {
    original.id == 0
        && !original.paired
        && other.id == 0
        && other.bit_errors == 0
        && original
            .corners_px
            .iter()
            .zip(other.corners_px)
            .all(|(&(x, y), (u, v))| (x - u).abs() <= 3.0 && (y - v).abs() <= 3.0)
}

pub(super) fn house(
    img: &DynamicImage,
    original: &DetectedTag,
    pitch: f32,
) -> Option<(DetectedTag, ChargerPose3D)> {
    if (img.width(), img.height()) != (400, 300)
        || original.id != 0
        || original.paired
        || !(14.0..=82.0).contains(&(original.width_norm * 320.0))
    {
        return None;
    }
    let rgb = imageops::resize(&img.to_rgb8(), 320, 240, imageops::FilterType::Triangle);
    let (_, gray) = downscale_rgb_gray(&DynamicImage::ImageRgb8(rgb), 320, 240);
    let mut exact = detect_apriltags(&gray, 320, 240)
        .into_iter()
        .find(|t| same_print(original, t))?;
    if let Some(p) = crate::charger_pose::solve_upright_square_pose(
        exact.corners_px,
        320,
        240,
        pitch,
        super::TAG_PHYSICAL_MM,
    )
    .filter(|p| p.reproj_err_px <= 1.60 && p.normal_yaw_rad.abs() < 0.93)
    {
        exact.dist_mm = p.dist_mm;
        exact.bearing_rad = -p.tx_mm.atan2(p.tz_mm);
    }
    // Require the physical plaque to agree with both measurements of the
    // paper. Reject noisy fits here, before they can affect approach or yaw.
    let valid = |p: &ChargerPose3D| {
        p.reproj_err_px <= 1.35
            && tag::paired_house(exact.corners_px, exact.dist_mm, *p)
            && tag::paired_house(original.corners_px, original.dist_mm, *p)
    };
    let p = crate::charger_outline::localize(&gray, 320, 240, pitch)
        .filter(valid)
        .or_else(|| {
            tag::guided_house(&gray, 320, 240, pitch, exact.corners_px, exact.dist_mm).filter(valid)
        })?;
    Some((exact, p))
}
