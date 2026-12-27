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

/// Reverse the lookup if we already measured the four corners and
/// pictogram of the factory marker, but did not find a code. Use the
/// centre of each output pixel instead of its top left to break ties
/// between the print border and the dark background. Require all 36
/// cells and the two physical scales to agree in this single exposure.
pub(super) fn print(
    img: &DynamicImage,
    gray: &[u8],
    pitch: f32,
    house: ChargerPose3D,
) -> Option<DetectedTag> {
    if !(0.0..=1.35).contains(&house.reproj_err_px)
        || !(165.0..=330.0).contains(&house.dist_mm)
        || !house.forward_mm.is_finite()
    {
        return None;
    }
    // The fallback blob detector can report the same source label.
    // Verify that the pose is specifically the outlined factory symbol.
    let outline = crate::charger_outline::localize(gray, 320, 240, pitch)?;
    if outline.corners_px != house.corners_px {
        return None;
    }
    let rgb = imageops::resize(&img.to_rgb8(), 320, 240, imageops::FilterType::Nearest);
    let (_, centered) = downscale_rgb_gray(&DynamicImage::ImageRgb8(rgb), 320, 240);
    let read = |data: &[u8]| {
        detect_apriltags(data, 320, 240)
            .into_iter()
            .find(|t| t.id == 0 && t.bit_errors == 0)
    };
    let mut t = read(&centered).or_else(|| {
        let mut exact = read(&super::contrast::dim_retry(&centered, 320, 240)?)?;
        exact.contrast_recovered = true;
        Some(exact)
    })?;
    let p = crate::charger_pose::solve_upright_square_pose(
        t.corners_px,
        320,
        240,
        pitch,
        super::TAG_PHYSICAL_MM,
    )
    .filter(|p| p.reproj_err_px <= 1.35 && p.normal_yaw_rad.abs() < 0.83)?;
    if !tag::paired_house(t.corners_px, p.dist_mm, house) {
        return None;
    }
    // Inside the staging band an inconsistent normal could send Vector
    // sideways. Require the existing shared-direction check as well.
    if house.forward_mm <= 246.0 {
        crate::dock_evidence::paired_direction(t.quad, house, pitch)?;
    }
    t.dist_mm = p.dist_mm;
    t.bearing_rad = -p.tx_mm.atan2(p.tz_mm);
    t.paired = true;
    Some(t)
}

/// A contrast-enhanced decode of the print can leave the underlying
/// factory symbol too dark for the ridge detector. Retry that symbol
/// using the print as a local white reference. Discard these pixels.
pub(super) fn dim_house(
    img: &DynamicImage,
    gray: &[u8],
    original: &DetectedTag,
    pitch: f32,
) -> Option<(DetectedTag, ChargerPose3D)> {
    if original.id != 0
        || original.paired
        || original.bit_errors > 1
        || !(16.0..=82.0).contains(&(original.width_norm * 320.0))
    {
        return None;
    }
    let gain = tag::paper_gain(gray, 320, 240, original.corners_px)?;
    let raised = gray
        .iter()
        .map(|&v| (v as f32 * gain).round() as u8)
        .collect::<Vec<_>>();
    let mut exact = detect_apriltags(&raised, 320, 240)
        .into_iter()
        .find(|t| same_print(original, t))?;
    // The paper can lean back. As for the unscaled image, use a
    // reliable upright fit if available and its measured width otherwise.
    // All wheel geometry must come from the separate plastic plaque.
    if let Some(square) = crate::charger_pose::solve_upright_square_pose(
        exact.corners_px,
        320,
        240,
        pitch,
        super::TAG_PHYSICAL_MM,
    )
    .filter(|p| p.reproj_err_px <= 1.60 && p.normal_yaw_rad.abs() < 0.93)
    {
        exact.dist_mm = square.dist_mm;
        exact.bearing_rad = -square.tx_mm.atan2(square.tz_mm);
    }
    let valid = |p: &ChargerPose3D| {
        p.reproj_err_px <= 1.35
            && (150.0..=330.0).contains(&p.dist_mm)
            && tag::paired_house(exact.corners_px, exact.dist_mm, *p)
            && tag::paired_house(original.corners_px, original.dist_mm, *p)
            && (p.forward_mm > 246.
                || crate::dock_evidence::paired_direction(exact.quad, *p, pitch).is_some())
    };
    let house = crate::charger_outline::localize(&raised, 320, 240, pitch)
        .filter(valid)
        .or_else(|| {
            tag::guided_house(&raised, 320, 240, pitch, exact.corners_px, exact.dist_mm)
                .filter(valid)
        })
        .or_else(|| {
            if (img.width(), img.height()) != (400, 300) {
                return None;
            }
            let mut raw = img.to_luma8();
            for v in raw.as_mut() {
                *v = (*v as f32 * gain).round() as u8;
            }
            let q = exact.corners_px.map(|(x, y)| (1.25 * x, 1.25 * y));
            let mut p = tag::guided_house(&raw, 400, 300, pitch, q, exact.dist_mm)?;
            p.corners_px = p.corners_px.map(|(x, y)| (0.8 * x, 0.8 * y));
            p.reproj_err_px *= 0.8;
            valid(&p).then_some(p)
        })?;
    exact.contrast_recovered = true;
    Some((exact, house))
}

/// Resample before restoring the dark level. Check the decoded cells
/// again against the unfiltered pixels. The denoised square can propose
/// a region, never an independent observation.
pub(super) fn shadow_pair(
    img: &DynamicImage,
    gray: &[u8],
    known: Option<&DetectedTag>,
    pitch: f32,
) -> Option<(DetectedTag, ChargerPose3D)> {
    if (img.width(), img.height()) != (400, 300)
        || gray.len() != 320 * 240
        || known.is_some_and(|t| t.id != 0 || t.paired || t.bit_errors > 1)
        || gray.iter().step_by(17).filter(|&&v| v > 64).count() * 20 * 17 > gray.len()
    {
        return None;
    }
    let mut avg = imageops::resize(&img.to_luma8(), 320, 240, imageops::FilterType::Triangle);
    for v in avg.as_mut() {
        *v = v.saturating_mul(4);
    }
    let mut t = detect_apriltags(&avg, 320, 240)
        .into_iter()
        .find(|q| q.id == 0 && q.bit_errors == 0)?;
    if !(23.0..=82.0).contains(&(320. * t.width_norm)) || known.is_some_and(|k| !same_print(k, &t))
    {
        return None;
    }
    let gain = tag::paper_gain(gray, 320, 240, t.corners_px)?;
    let raised = gray
        .iter()
        .map(|&v| (v as f32 * gain).round() as u8)
        .collect::<Vec<_>>();
    let (0, measured, 0) = tag::decode(&raised, 320, 240, t.corners_px)? else {
        return None;
    };
    if t.corners_px
        .iter()
        .zip(measured)
        .any(|(&(x, y), (u, v))| (x - u).abs() > 3. || (y - v).abs() > 3.)
    {
        return None;
    }
    let valid = |p: &ChargerPose3D| {
        p.reproj_err_px <= 1.35
            && (150.0..=330.0).contains(&p.dist_mm)
            && tag::paired_house(t.corners_px, t.dist_mm, *p)
            && tag::paired_house(measured, t.dist_mm, *p)
            && known.is_none_or(|k| tag::paired_house(k.corners_px, k.dist_mm, *p))
            && (p.forward_mm > 246.
                || crate::dock_evidence::paired_direction(t.quad, *p, pitch).is_some())
    };
    // Compare independent resamplings of the same exposure. They must
    // agree on where the backplate is, but cannot vote twice for a turn.
    let p = tag::guided_house(&avg, 320, 240, pitch, t.corners_px, t.dist_mm).filter(valid)?;
    let other = tag::guided_house(&raised, 320, 240, pitch, t.corners_px, t.dist_mm)
        .filter(valid)
        .or_else(|| {
            let mut raw = img.to_luma8();
            for v in raw.as_mut() {
                *v = (*v as f32 * gain).round() as u8;
            }
            let q = measured.map(|(x, y)| (1.25 * x, 1.25 * y));
            let mut p = tag::guided_house(&raw, 400, 300, pitch, q, t.dist_mm)?;
            p.corners_px = p.corners_px.map(|(x, y)| (0.8 * x, 0.8 * y));
            p.reproj_err_px *= 0.8;
            valid(&p).then_some(p)
        })?;
    if (p.tx_mm - other.tx_mm).abs() > 3.
        || (p.tz_mm - other.tz_mm).abs() > 7.
        || (p.lateral_mm - other.lateral_mm).abs() > 11.
        || (p.normal_yaw_rad - other.normal_yaw_rad).abs() > 0.065
    {
        return None;
    }
    t.contrast_recovered = true;
    t.paired = true;
    Some((t, p))
}

/// At long range a cell can cover barely two pixels in the body JPEG.
/// Locate a candidate before shrinking. The proposal and the original
/// pixels must both read ID 0, and at least one read must be exact.
pub(super) fn small_print(raw: &image::GrayImage, pitch: f32, fused: bool) -> Option<DetectedTag> {
    if raw.dimensions() != (400, 300) {
        return None;
    }
    if raw.iter().step_by(17).filter(|&&v| v > 64).count() * 20 * 17 > raw.len() {
        return None;
    }
    let mut soft = imageops::blur(raw, 0.77);
    for v in soft.as_mut() {
        *v = v.saturating_mul(4);
    }
    // A 15-pixel window limits bleed from the wall outside the margin
    // on a 20-pixel distant print. Keep the single-view detector intact.
    let mut t = super::detect_with_radius(&soft, 400, 300, if fused { 7 } else { 9 })
        .into_iter()
        .find(|t| t.id == 0 && t.bit_errors <= 1)?;
    if !(18.0..=34.0).contains(&(t.width_norm * 400.)) {
        return None;
    }
    tag::paper_gain(raw, 400, 300, t.corners_px)?;
    let mut raised = raw.clone();
    for v in raised.as_mut() {
        *v = v.saturating_mul(4);
    }
    let (0, q, err) = tag::decode(&raised, 400, 300, t.corners_px)? else {
        return None;
    };
    if (fused && err != 0)
        || err + t.bit_errors > 1
        || t.corners_px
            .iter()
            .zip(q)
            .any(|(&(x, y), (u, v))| (x - u).abs() > 2. || (y - v).abs() > 2.)
    {
        return None;
    }
    t.corners_px = t
        .corners_px
        .map(|(u, v)| ((u + 0.5) * 0.8 - 0.5, (v + 0.5) * 0.8 - 0.5));
    let p = crate::charger_pose::solve_upright_square_pose(
        t.corners_px,
        320,
        240,
        pitch,
        super::TAG_PHYSICAL_MM,
    )
    .filter(|p| {
        p.reproj_err_px <= 1.35
            && p.normal_yaw_rad.abs() < 0.93
            && (300.0..=650.0).contains(&p.dist_mm)
    })?;
    t.quad = t.corners_px.map(|(x, y)| (x / 320., y / 240.));
    t.cx_norm = t.quad.iter().map(|p| p.0).sum::<f32>() * 0.5 - 1.;
    t.cy_norm = t.quad.iter().map(|p| p.1).sum::<f32>() * 0.5 - 1.;
    t.dist_mm = p.dist_mm;
    t.bearing_rad = -p.tx_mm.atan2(p.tz_mm);
    t.contrast_recovered = true;
    t.bit_errors = t.bit_errors.max(err);
    Some(t)
}

/// Native luma before the 320 x 240 resize. A pair supplies one
/// unpaired search bearing. The plaque always needs a fresh image.
#[derive(Debug)]
pub(super) struct PrintFrame {
    raw: image::GrayImage,
    pitch: f32,
    stamp: vector_proto::camera_stamp::CameraStamp,
}

impl PrintFrame {
    pub(super) fn new(
        raw: image::GrayImage,
        pitch: f32,
        stamp: vector_proto::camera_stamp::CameraStamp,
    ) -> Self {
        Self { raw, pitch, stamp }
    }

    pub(super) fn acquired_ms(&self) -> u64 {
        self.stamp.acquired_ms
    }

    // An external light change, moving foreground or long exposure
    // can escape the encoder and lamp checks. Compare 40 x 30 block
    // means to avoid treating individual noisy photosites as motion.
    fn consistent(&self, earlier: &Self) -> bool {
        let mut blocks = [0i32; 1200];
        let mut a = 0u32;
        let mut b = 0u32;
        for (y, (row, old)) in self
            .raw
            .as_raw()
            .chunks_exact(400)
            .zip(earlier.raw.as_raw().chunks_exact(400))
            .enumerate()
        {
            for (x, (&p, &q)) in row.iter().zip(old).enumerate() {
                blocks[(y / 10) * 40 + x / 10] += i32::from(p) - i32::from(q);
                a += u32::from(p);
                b += u32::from(q);
            }
        }
        if a.abs_diff(b) > 300_000u32.max(a.max(b) / 10) {
            return false;
        }
        let offset = (a as f32 - b as f32) / 1200.;
        blocks
            .iter()
            .map(|&v| (v as f32 - offset).abs())
            .sum::<f32>()
            <= 300_000.
    }

    pub(super) fn combine(&self, earlier: Self) -> Option<DetectedTag> {
        let dt = self
            .stamp
            .acquired_ms
            .checked_sub(earlier.stamp.acquired_ms)?;
        let step = self.stamp.frame_id.wrapping_sub(earlier.stamp.frame_id);
        if !(1..=350).contains(&dt)
            || !(1..=i32::MAX as u32).contains(&step)
            || self.stamp.sensor_timestamp <= earlier.stamp.sensor_timestamp
            || !((self.pitch - earlier.pitch).abs() <= 0.015)
            || self.raw.dimensions() != (400, 300)
            || earlier.raw.dimensions() != (400, 300)
        {
            return None;
        }
        if !self.consistent(&earlier) {
            return None;
        }
        let mut pair = self.raw.clone();
        for (a, &b) in pair.as_mut().iter_mut().zip(earlier.raw.as_raw()) {
            *a = (*a as u16 + b as u16).div_ceil(2) as u8;
        }
        let mut t = small_print(&pair, self.pitch, true)?;
        let q = t
            .corners_px
            .map(|(x, y)| ((x + 0.5) / 0.8 - 0.5, (y + 0.5) / 0.8 - 0.5));
        tag::paper_gain(&self.raw, 400, 300, q)?;
        tag::paper_gain(&earlier.raw, 400, 300, q)?;
        t.exposures = 2;
        Some(t)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vector_proto::camera_stamp::CameraStamp;

    #[test]
    fn texture_check_rejects_lighting_and_foreground_steps() {
        let make = |left, right| {
            PrintFrame::new(
                image::GrayImage::from_fn(400, 300, |x, _| {
                    image::Luma([if x < 200 { left } else { right }])
                }),
                0.,
                CameraStamp {
                    frame_id: 1,
                    sensor_timestamp: 1,
                    acquired_ms: 600,
                },
            )
        };
        let a = make(17, 23);
        assert!(a.consistent(&make(18, 25)));
        assert!(!a.consistent(&make(21, 27)));
        assert!(!a.consistent(&make(23, 17)));
    }
}
