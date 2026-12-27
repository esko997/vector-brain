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

struct CandidateMetrics {
    edge_mean: f32,
    edge_max: f32,
    dark_mean: f32,
    contrast: f32,
    score: f32,
    roof: bool,
    left_posts: usize,
    right_posts: usize,
}

impl Candidate {
    fn metrics(self, gray: &[u8], w: usize) -> CandidateMetrics {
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
        let edge_max = edge.iter().copied().fold(0.0f32, f32::max);
        let contrast = e - d;
        let score = contrast / (es + ds + 5.0);
        let bright = |x, y| sample(x, y) > d + 0.43 * contrast;
        let roof = bright(0.50, 0.32) || bright(0.50, 0.37);
        let left_posts = [0.51, 0.58, 0.64]
            .iter()
            .filter(|&&y| bright(0.365, y))
            .count();
        let right_posts = [0.51, 0.58, 0.64]
            .iter()
            .filter(|&&y| bright(0.635, y))
            .count();
        CandidateMetrics {
            edge_mean: e,
            edge_max,
            dark_mean: d,
            contrast,
            score,
            roof,
            left_posts,
            right_posts,
        }
    }

    fn score(self, gray: &[u8], w: usize, dim_only: bool) -> Option<f32> {
        let m = self.metrics(gray, w);
        if dim_only && (m.edge_mean > 135.0 || m.edge_max > 160.0) {
            return None;
        }
        (m.contrast >= 32.0
            && m.score >= 1.15
            && m.roof
            && m.left_posts >= 2
            && m.right_posts >= 2)
            .then_some(m.score)
    }

    fn corroborates_dim_raw(self, raw: &[u8], w: usize) -> bool {
        let m = self.metrics(raw, w);
        m.contrast >= 28.0
            && m.edge_mean <= 135.0
            && m.dark_mean <= 60.0
            && m.roof
            && m.left_posts >= 1
            && m.right_posts >= 1
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Pass {
    Raw,
    LocalClose,
    DimDenoised,
}

fn median_3x3(gray: &[u8], w: usize, h: usize) -> Vec<u8> {
    let mut out = vec![0u8; w * h];
    for y in 0..h {
        let ym = y.saturating_sub(1);
        let yp = (y + 1).min(h - 1);
        let rm = ym * w;
        let r0 = y * w;
        let rp = yp * w;
        for x in 0..w {
            let xm = x.saturating_sub(1);
            let xp = (x + 1).min(w - 1);
            let mut k = [
                gray[rm + xm],
                gray[rm + x],
                gray[rm + xp],
                gray[r0 + xm],
                gray[r0 + x],
                gray[r0 + xp],
                gray[rp + xm],
                gray[rp + x],
                gray[rp + xp],
            ];
            k.select_nth_unstable(4);
            out[r0 + x] = k[4];
        }
    }
    out
}

pub(crate) fn localize(gray: &[u8], w: usize, h: usize, pitch: f32) -> Option<ChargerPose3D> {
    if w < 64 || h < 48 || gray.len() != w.checked_mul(h)? {
        return None;
    }
    // 1. Primary raw outline pass.
    // 2. Glare-recovery close-up local contrast pass.
    // 3. Narrow dim-view 3x3 median fallback: suppresses 1px high-ISO sensor
    //    speckle that shifts component bboxes or drops single-pixel post samples,
    //    while corroborating contrast/structure on raw `gray` and fitting the
    //    final 4-corner pose directly on unfiltered `gray` with tighter guards.
    detect(gray, None, w, h, pitch, Pass::Raw)
        .or_else(|| {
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
            detect(&local, None, w, h, pitch, Pass::LocalClose)
        })
        .or_else(|| {
            let denoised = median_3x3(gray, w, h);
            detect(&denoised, Some(gray), w, h, pitch, Pass::DimDenoised)
        })
}

fn detect(
    gray: &[u8],
    raw_corrob: Option<&[u8]>,
    w: usize,
    h: usize,
    pitch: f32,
    pass: Pass,
) -> Option<ChargerPose3D> {
    let mut visited = vec![false; gray.len()];
    let mut pending = Vec::with_capacity(1000);
    let mut best: Option<Candidate> = None;
    let levels: &[u8] = match pass {
        Pass::Raw => &[50, 70, 90, 110, 130, 150, 170, 190],
        Pass::LocalClose => &[145, 160, 175, 190],
        Pass::DimDenoised => &[35, 45, 55, 65],
    };
    let min_side = if pass == Pass::LocalClose { 42 } else { 22 };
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
            if width.min(height) < min_side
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
            if let Some(score) = c.score(gray, w, pass == Pass::DimDenoised) {
                if raw_corrob.is_some_and(|raw| !c.corroborates_dim_raw(raw, w)) {
                    continue;
                }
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
    let pose_src = raw_corrob.unwrap_or(gray);
    let pose = estimate_charger_pose_3d(pose_src, w, h, x, y, s, pitch)?;
    let center_x = pose.corners_px.iter().map(|p| p.0).sum::<f32>() / 4.;
    let center_y = pose.corners_px.iter().map(|p| p.1).sum::<f32>() / 4.;
    let center_err =
        (center_x - (c.x + c.width / 2) as f32).hypot(center_y - (c.y + c.height / 2) as f32);
    if pass == Pass::DimDenoised {
        let quad_w = 0.5
            * ((pose.corners_px[1].0 - pose.corners_px[0].0)
                + (pose.corners_px[2].0 - pose.corners_px[3].0));
        let quad_h = 0.5
            * ((pose.corners_px[3].1 - pose.corners_px[0].1)
                + (pose.corners_px[2].1 - pose.corners_px[1].1));
        let size_match = (0.80..=1.20).contains(&(quad_w / c.width as f32))
            && (0.80..=1.20).contains(&(quad_h / c.height as f32));
        return (size_match
            && center_err < 0.08 * size as f32
            && pose.reproj_err_px <= 2.0
            && (90.0..=360.0).contains(&pose.dist_mm))
        .then_some(pose);
    }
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

    fn synth_dim_icon(
        house: bool,
        roof: bool,
        left_post: bool,
        right_post: bool,
        solid: bool,
        fg: u8,
        bg: u8,
    ) -> Vec<u8> {
        let (w, h) = (320usize, 240usize);
        let mut gray = vec![bg; w * h];
        let (x0, y0, sz) = (143usize, 103usize, 34usize);
        for y in 0..sz {
            for x in 0..sz {
                if solid || x < 3 || x >= sz - 3 || y < 3 || y >= sz - 3 {
                    gray[(y0 + y) * w + x0 + x] = fg;
                }
            }
        }
        if house && !solid {
            if left_post {
                for y in 16..24 {
                    for x in 11..14 {
                        gray[(y0 + y) * w + x0 + x] = fg;
                    }
                }
            }
            if right_post {
                for y in 16..24 {
                    for x in 20..23 {
                        gray[(y0 + y) * w + x0 + x] = fg;
                    }
                }
            }
            if roof {
                for y in 9..17 {
                    let span = (y - 9) + 2;
                    let cx = sz / 2;
                    for x in (cx - span)..=(cx + span) {
                        gray[(y0 + y) * w + x0 + x] = fg;
                    }
                }
            }
        }
        // Inject 2px bright noise spur off top border + isolated 1px hot specks & post dropouts
        // so raw connected-component detection misses, exercising the narrow median fallback.
        gray[(y0 - 1) * w + x0 + 4] = fg;
        gray[(y0 - 2) * w + x0 + 4] = fg;
        gray[(y0 + 17) * w + x0 + 21] = bg;
        gray[(y0 + 19) * w + x0 + 21] = bg;
        gray[(y0 + 6) * w + x0 + 17] = 140;
        gray[(y0 + 27) * w + x0 + 17] = 140;
        gray
    }

    #[test]
    fn dim_speckled_icon_recovers_via_denoised_fallback() {
        let (w, h) = (320, 240);
        let gray = synth_dim_icon(true, true, true, true, false, 82, 24);
        assert!(
            detect(&gray, None, w, h, 0.0, Pass::Raw).is_none(),
            "raw pass should miss speckled dim icon"
        );
        let pose = localize(&gray, w, h, 0.0).expect("denoised fallback recovers dim icon");
        assert!(pose.reproj_err_px <= 2.0, "reproj_err={}", pose.reproj_err_px);
        assert!(pose.tx_mm.abs() < 4.0, "tx={}", pose.tx_mm);
        assert!(
            (220.0..=290.0).contains(&pose.dist_mm),
            "dist={}",
            pose.dist_mm
        );
    }

    #[test]
    fn denoised_fallback_rejects_noisy_decoys_and_low_contrast() {
        let (w, h) = (320, 240);
        assert!(localize(&synth_dim_icon(false, false, false, false, false, 82, 24), w, h, 0.0).is_none());
        assert!(localize(&synth_dim_icon(true, false, true, true, false, 82, 24), w, h, 0.0).is_none());
        assert!(localize(&synth_dim_icon(true, true, false, true, false, 82, 24), w, h, 0.0).is_none());
        assert!(localize(&synth_dim_icon(true, true, true, false, false, 82, 24), w, h, 0.0).is_none());
        assert!(localize(&synth_dim_icon(false, false, false, false, true, 82, 24), w, h, 0.0).is_none());
        assert!(localize(&synth_dim_icon(true, true, true, true, false, 50, 30), w, h, 0.0).is_none());

        // Deterministic salt-and-pepper noise field must never trigger
        let mut s = 0x5EED_1234_u64;
        let mut noise = vec![0u8; w * h];
        for px in &mut noise {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            *px = ((s >> 32) % 90) as u8;
        }
        assert!(localize(&noise, w, h, 0.0).is_none());
    }

    #[test]
    fn denoised_fallback_skips_bright_high_contrast_icon() {
        let (w, h) = (320, 240);
        let bright = synth_dim_icon(true, true, true, true, false, 230, 20);
        let med = median_3x3(&bright, w, h);
        assert!(
            detect(&med, Some(&bright), w, h, 0.0, Pass::DimDenoised).is_none(),
            "dim denoised fallback must not hijack bright high-contrast icons"
        );
    }

    #[test]
    fn median_3x3_removes_isolated_impulses_and_preserves_step_edge() {
        let (w, h) = (16, 16);
        let mut img = vec![24u8; w * h];
        for y in 0..h {
            for x in 8..w {
                img[y * w + x] = 82;
            }
        }
        img[4 * w + 3] = 220; // hot pixel in dark region
        img[4 * w + 12] = 0;  // dead pixel in bright region
        let med = median_3x3(&img, w, h);
        assert_eq!(med[4 * w + 3], 24);
        assert_eq!(med[4 * w + 12], 82);
        assert_eq!(med[8 * w + 7], 24);
        assert_eq!(med[8 * w + 8], 82);
    }
}
