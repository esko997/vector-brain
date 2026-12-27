//! Localize a near charger even when it fills the classifier crop.
//! The four bright edges must separate a dark background and inner moat.
//! An empty picture frame must also fail the inner roof and post checks.
use crate::charger_pose::{estimate_charger_pose_3d, ChargerPose3D};

#[derive(Clone, Copy)]
struct Candidate {
    x: usize,
    y: usize,
    width: usize,
    height: usize,
    score: f32,
}

impl Candidate {
    fn score(self, gray: &[u8], w: usize) -> Option<f32> {
        let sample = |u: f32, v: f32| {
            let x = (self.x as f32 + self.width as f32 * u) as usize;
            let y = (self.y as f32 + self.height as f32 * v) as usize;
            gray[y * w + x] as f32
        };
        let mut edge = [0.0; 20];
        let mut dark = [0.0; 40];
        for (j, t) in [0.25, 0.39, 0.5, 0.61, 0.75].into_iter().enumerate() {
            for (i, b) in [0.05, 0.95].into_iter().enumerate() {
                edge[4 * j + 2 * i] = sample(b, t);
                edge[4 * j + 2 * i + 1] = sample(t, b);
            }
            for (i, b) in [-0.065, 0.17, 0.83, 1.065].into_iter().enumerate() {
                dark[8 * j + 2 * i] = sample(b, t);
                dark[8 * j + 2 * i + 1] = sample(t, b);
            }
        }
        let stats = |v: &[f32]| {
            let m = v.iter().sum::<f32>() / v.len() as f32;
            let var = v.iter().map(|x| (x - m) * (x - m)).sum::<f32>() / v.len() as f32;
            (m, var.sqrt())
        };
        let (e, es) = stats(&edge);
        let (d, ds) = stats(&dark);
        let contrast = e - d;
        let score = contrast / (es + ds + 5.0);
        if contrast < 32.0 || score < 1.15 {
            return None;
        }
        let bright = |x, y| sample(x, y) > d + 0.43 * contrast;
        if !bright(0.50, 0.32) && !bright(0.50, 0.37) {
            return None;
        }
        for x in [0.365, 0.635] {
            if [0.51, 0.58, 0.64].iter().filter(|&&y| bright(x, y)).count() < 2 {
                return None;
            }
        }
        Some(score)
    }
}

pub(crate) fn localize(gray: &[u8], w: usize, h: usize, pitch: f32) -> Option<ChargerPose3D> {
    if w < 64 || h < 48 || gray.len() != w.checked_mul(h)? {
        return None;
    }
    // Glare can wash out just one corner. Recover local contrast against
    // a box twice the width of a close stroke, keeping edges in place.
    detect(gray, w, h, pitch, false).or_else(|| {
        let integral = crate::charger_cnn::build_integral(gray, w, h);
        let mut local = Vec::with_capacity(gray.len());
        let stride = w + 1;
        for y in 0..h {
            let y0 = y.saturating_sub(12);
            let y1 = (y + 13).min(h);
            for x in 0..w {
                let x0 = x.saturating_sub(12);
                let x1 = (x + 13).min(w);
                let right = integral[y1 * stride + x1] - integral[y0 * stride + x1];
                let left = integral[y1 * stride + x0] - integral[y0 * stride + x0];
                let mean = ((right - left) as usize / ((x1 - x0) * (y1 - y0))) as i32;
                let delta = gray[y * w + x] as i32 - mean;
                local.push((128 + 3 * delta / 2).clamp(0, 255) as u8);
            }
        }
        detect(&local, w, h, pitch, true)
    })
}

fn detect(gray: &[u8], w: usize, h: usize, pitch: f32, corrected: bool) -> Option<ChargerPose3D> {
    let mut visited = vec![false; gray.len()];
    let mut pending = Vec::with_capacity(1000);
    let mut best: Option<Candidate> = None;
    let levels: &[u8] = if corrected {
        &[145, 160, 175, 190]
    } else {
        &[50, 70, 90, 110, 130, 150, 170, 190]
    };
    for &threshold in levels {
        visited.fill(false);
        for (index, &g) in gray.iter().enumerate() {
            if g <= threshold || visited[index] {
                continue;
            }
            pending.push(index);
            visited[index] = true;
            let (mut x0, mut y0, mut x1, mut y1) = (w, h, 0, 0);
            let mut count = 0;
            while let Some(i) = pending.pop() {
                let (x, y) = (i % w, i / w);
                x0 = x0.min(x);
                x1 = x1.max(x);
                y0 = y0.min(y);
                y1 = y1.max(y);
                count += 1;
                let mut push = |j: usize| {
                    if gray[j] > threshold && !visited[j] {
                        visited[j] = true;
                        pending.push(j);
                    }
                };
                if x > 0 {
                    push(i - 1);
                }
                if x + 1 < w {
                    push(i + 1);
                }
                if y > 0 {
                    push(i - w);
                }
                if y + 1 < h {
                    push(i + w);
                }
            }
            let width = x1 - x0 + 1;
            let height = y1 - y0 + 1;
            let size = width.max(height);
            let pad = size / 10 + 2;
            if width.min(height) < (if corrected { 42 } else { 22 })
                || size > 110
                || x0 < pad
                || y0 < pad
                || x1 + pad >= w
                || y1 + pad >= h
                || !(0.74..=1.25).contains(&(width as f32 / height as f32))
                || !(0.13..=0.49).contains(&(count as f32 / (width * height) as f32))
            {
                continue;
            }
            let mut c = Candidate {
                x: x0,
                y: y0,
                width,
                height,
                score: 0.,
            };
            if let Some(score) = c.score(gray, w) {
                if best.is_none_or(|b| b.score < score) {
                    c.score = score;
                    best = Some(c);
                }
            }
        }
    }
    let c = best?;
    let size = c.width.max(c.height);
    let s = (size + size / 4).min(w).min(h);
    let x = (c.x + c.width / 2).saturating_sub(s / 2).min(w - s);
    let y = (c.y + c.height / 2).saturating_sub(s / 2).min(h - s);
    let pose = estimate_charger_pose_3d(gray, w, h, x, y, s, pitch)?;
    let center_x = pose.corners_px.iter().map(|p| p.0).sum::<f32>() / 4.;
    let center_y = pose.corners_px.iter().map(|p| p.1).sum::<f32>() / 4.;
    let center_err =
        (center_x - (c.x + c.width / 2) as f32).hypot(center_y - (c.y + c.height / 2) as f32);
    (center_err < 0.10 * size as f32
        && pose.reproj_err_px <= 2.5
        && (90.0..=360.0).contains(&pose.dist_mm))
    .then_some(pose)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wide_close_frame_needs_both_posts_and_roof() {
        let (w, h) = (320, 240);
        let mut gray = vec![44; w * h];
        for y in 0..80 {
            for x in 0..80 {
                if !(8..72).contains(&x) || !(8..72).contains(&y) {
                    gray[(80 + y) * w + 120 + x] = 180;
                }
            }
        }
        assert!(localize(&gray, w, h, 0.).is_none());
        for y in 40..54 {
            for x in (26..33).chain(48..55) {
                gray[(80 + y) * w + 120 + x] = 180;
            }
        }
        assert!(localize(&gray, w, h, 0.).is_none());
        for y in 21..40 {
            for x in (61 - y)..(20 + y) {
                gray[(80 + y) * w + 120 + x] = 180;
            }
        }
        let pose = localize(&gray, w, h, 0.).expect("outlined house");
        assert!(pose.tx_mm.abs() < 2.0 && pose.dist_mm < 125.0);
    }

    #[test]
    fn clipped_components_and_bad_buffers_fail_closed() {
        assert!(localize(&[200; 100], 320, 240, 0.).is_none());
        assert!(localize(&vec![230; 320 * 240], 320, 240, 0.).is_none());
    }
}
