//! Refine the outside of a dark square surrounded by the marker's own
//! white margin. The 36 data cells occupy the inner 6×6 of the black 8×8.
//! All coordinates refer to pixel centres in the original input.
use super::{pack_6x6_rotated, TAG36H11_CODES};

type P = (f32, f32);
type Quad = [P; 4];

fn sub(a: P, b: P) -> P {
    (a.0 - b.0, a.1 - b.1)
}
fn along(a: P, b: P, t: f32) -> P {
    (a.0 + b.0 * t, a.1 + b.1 * t)
}
fn cross(a: P, b: P) -> f32 {
    a.0 * b.1 - a.1 * b.0
}
fn length(p: P) -> f32 {
    p.0.hypot(p.1)
}

struct Image<'a> {
    gray: &'a [u8],
    w: usize,
    h: usize,
}

impl Image<'_> {
    fn value(&self, (x, y): P) -> Option<f32> {
        if !(0.0..(self.w - 1) as f32).contains(&x) || !(0.0..(self.h - 1) as f32).contains(&y) {
            return None;
        }
        let i = y as usize * self.w + x as usize;
        let row =
            |j: usize| self.gray[j] as f32 * (1. - x.fract()) + self.gray[j + 1] as f32 * x.fract();
        Some(row(i) * (1. - y.fract()) + row(i + self.w) * y.fract())
    }

    // Fit subpixel offsets against position along one side. The printed
    // marker is dark inside (+1), the factory outline is light inside (-1).
    fn edge(&self, a: P, b: P, polarity: f32) -> Option<(P, P)> {
        let dir = sub(b, a);
        let size = length(dir);
        if !(13.0..=205.0).contains(&size) {
            return None;
        }
        let n = (dir.1 / size, -dir.0 / size);
        let radius = (size / 11.).clamp(1.4, 4.0);
        let mut pts = [(0.0, 0.0); 24];
        let mut count = 0;
        for i in 0..24 {
            let u = 0.11 + (i as f32 + 0.5) * 0.78 / 24.;
            let pos = along(a, dir, u);
            let mut sum = 0.;
            let mut weight = 0.;
            let mut d = -radius;
            while d <= radius + 0.01 {
                let step =
                    self.value(along(pos, n, d + 0.55))? - self.value(along(pos, n, d - 0.55))?;
                let wt = (polarity * step - 2.).max(0.).powi(2);
                sum += wt * d;
                weight += wt;
                d += 0.4;
            }
            if weight >= 36. {
                pts[count] = (u, sum / weight);
                count += 1;
            }
        }
        if count < 13 {
            return None;
        }
        let mut offset = 0.;
        let mut slope = 0.;
        for pass in 0..2 {
            let (mut sx, mut sy, mut sxx, mut sxy, mut k) = (0., 0., 0., 0., 0.);
            for &(u, d) in &pts[..count] {
                if pass == 1 && (d - offset - slope * u).abs() > 0.75 {
                    continue;
                }
                sx += u;
                sy += d;
                sxx += u * u;
                sxy += u * d;
                k += 1.;
            }
            let den = k * sxx - sx * sx;
            if k < 11. || den < 0.5 {
                return None;
            }
            slope = (k * sxy - sx * sy) / den;
            offset = (sy - slope * sx) / k;
        }
        Some((along(a, n, offset), along(dir, n, slope)))
    }

    fn refine(&self, q: Quad, polarity: f32) -> Option<Quad> {
        let mut edges = [((0., 0.), (0., 0.)); 4];
        for i in 0..4 {
            edges[i] = self.edge(q[i], q[(i + 1) % 4], polarity)?;
        }
        let mut out = q;
        for i in 0..4 {
            let (a, u) = edges[(i + 3) % 4];
            let (b, v) = edges[i];
            let det = cross(u, v);
            if det < 0.6 * length(u) * length(v) {
                return None;
            }
            out[i] = along(a, u, cross(sub(b, a), v) / det);
            if length(sub(out[i], q[i])) > 6. {
                return None;
            }
        }
        Some(out)
    }
}

// Homography of the unit square onto TL,TR,BR,BL. Sampling the axis-aligned
// bounding rectangle confuses neighbouring bits on oblique approaches.
fn projector(q: Quad) -> Option<impl Fn(f32, f32) -> P> {
    let [a, b, c, d] = q;
    let u = sub(b, c);
    let v = sub(d, c);
    let w = sub(sub(a, b), sub(d, c));
    let det = cross(u, v);
    if det.abs() < 50. {
        return None;
    }
    let g = cross(w, v) / det;
    let h = cross(u, w) / det;
    if g.abs() > 0.5 || h.abs() > 0.5 || 1. + g + h < 0.5 {
        return None;
    }
    let dx = along(sub(b, a), b, g);
    let dy = along(sub(d, a), d, h);
    Some(move |x, y| {
        let p = along(along(a, dx, x), dy, y);
        let z = 1. + g * x + h * y;
        (p.0 / z, p.1 / z)
    })
}

fn sampler<'a>(img: &'a Image<'a>, q: Quad) -> Option<impl Fn(f32, f32) -> Option<f32> + 'a> {
    let project = projector(q)?;
    Some(move |x: f32, y: f32| -> Option<f32> {
        let mut s = 0.;
        for (dx, dy) in [(-0.16, -0.16), (0.16, -0.16), (-0.16, 0.16), (0.16, 0.16)] {
            s += img.value(project((x + dx) / 8., (y + dy) / 8.))?;
        }
        Some(s * 0.25)
    })
}

fn border(sample: &impl Fn(f32, f32) -> Option<f32>) -> Option<([f32; 24], [f32; 24])> {
    let mut dark = [0.; 24];
    let mut light = [0.; 24];
    for i in 0..6 {
        let u = i as f32 + 1.5;
        for (j, (x, y, dx, dy)) in [
            (u, 0.5, 0., -1.),
            (u, 7.5, 0., 1.),
            (0.5, u, -1., 0.),
            (7.5, u, 1., 0.),
        ]
        .into_iter()
        .enumerate()
        {
            dark[4 * i + j] = sample(x, y)?;
            light[4 * i + j] = sample(x + dx, y + dy)?;
        }
    }
    Some((dark, light))
}

/// Estimate exposure from the already decoded paper. Sample the black
/// border and the outside white margin in the original unenhanced frame.
/// This may restore a missing house. It can never introduce an ID.
pub(super) fn paper_gain(gray: &[u8], w: usize, h: usize, q: Quad) -> Option<f32> {
    let img = Image { gray, w, h };
    let sample = sampler(&img, q)?;
    let (mut dark, mut light) = border(&sample)?;
    if dark
        .iter()
        .zip(light)
        .filter(|(d, l)| *l - **d > 5.)
        .count()
        < 19
    {
        return None;
    }
    dark.sort_unstable_by(f32::total_cmp);
    light.sort_unstable_by(f32::total_cmp);
    let white = light[12];
    if !(10.0..44.0).contains(&white) || white - dark[12] < 8.0 {
        return None;
    }
    Some((62.0 / white).min(4.0))
}

pub(super) fn decode(gray: &[u8], w: usize, h: usize, q: Quad) -> Option<(u16, Quad, u32)> {
    let img = Image { gray, w, h };
    let q = img.refine(q, 1.)?;
    let sample = sampler(&img, q)?;
    let (mut dark, mut light) = border(&sample)?;
    let good = dark
        .iter()
        .zip(light)
        .filter(|(d, l)| *l - **d > 10.)
        .count();
    dark.sort_unstable_by(f32::total_cmp);
    light.sort_unstable_by(f32::total_cmp);
    let contrast = light[12] - dark[12];
    if good < 19 || contrast < 17. {
        return None;
    }
    let threshold = (light[12] + dark[12]) * 0.5;
    let mut bits = [false; 36];
    let mut unsure = 0;
    for r in 0..6 {
        for c in 0..6 {
            let value = sample(c as f32 + 1.5, r as f32 + 1.5)?;
            if (value - threshold).abs() < contrast * 0.10 {
                unsure += 1;
            }
            bits[r * 6 + c] = value >= threshold;
        }
    }
    if unsure > 7 {
        return None;
    }
    for rot in 0..4 {
        let code = pack_6x6_rotated(&bits, rot);
        for (id, expected) in TAG36H11_CODES.iter().enumerate() {
            let errors = (code ^ expected).count_ones();
            if errors <= 2 {
                return Some((id as u16, q, errors));
            }
        }
    }
    None
}

/// A paper square above a dock can sit behind the plastic face and a few
/// millimetres off centre. Use its code for identity and the factory
/// square for the contact frame only when they form a plausible pair.
pub(super) fn paired_house(
    tag: Quad,
    tag_range: f32,
    house: crate::charger_pose::ChargerPose3D,
) -> bool {
    let centre = |q: Quad| {
        let x = q.iter().map(|p| p.0).sum::<f32>() * 0.25;
        let y = q.iter().map(|p| p.1).sum::<f32>() * 0.25;
        let width = (q[1].0 - q[0].0 + q[2].0 - q[3].0) * 0.5;
        (x, y, width)
    };
    let (tx, ty, tw) = centre(tag);
    let (cx, cy, cw) = centre(house.corners_px);
    tw > 14.
        && house.normal_yaw_rad.abs() <= 0.83
        && house.reproj_err_px <= 1.95
        && (0.80..=1.40).contains(&(cw / tw))
        && (1.0..=1.92).contains(&((cy - ty) / tw))
        && (cx - tx).abs() < tw * 0.33
        && house.corners_px[0].1.min(house.corners_px[1].1) > tag[2].1.max(tag[3].1) - 3.
        && (house.dist_mm - tag_range).abs() < (tag_range * 0.24).min(53.)
}

/// A dim border can break into disconnected components. The printed
/// marker provides a small search region, but none of the pose corners.
/// Locate the lower square independently and check the interior pictogram
/// in the perspective of that square. An empty frame cannot stand in for it.
pub(super) fn guided_house(
    gray: &[u8],
    w: usize,
    h: usize,
    pitch: f32,
    tag: Quad,
    range: f32,
) -> Option<crate::charger_pose::ChargerPose3D> {
    let tw = (tag[1].0 - tag[0].0 + tag[2].0 - tag[3].0) * 0.5;
    if !(23.0..=82.0).contains(&tw)
        || !(110.0..=330.0).contains(&range)
        || w < 64
        || h < 48
        || gray.len() != w.checked_mul(h)?
    {
        return None;
    }
    let x = tag.iter().map(|p| p.0).sum::<f32>() * 0.25;
    let y = tag.iter().map(|p| p.1).sum::<f32>() * 0.25;
    let img = Image { gray, w, h };
    let left = img.ridge((x, y + 1.23 * tw), tw, 0.27, 0.88, true, 1.)?;
    let right = img.ridge((x, y + 1.23 * tw), tw, 0.27, 0.88, true, -1.)?;
    let width = right - left;
    if !(0.9..=1.38).contains(&(width / tw)) {
        return None;
    }
    let centre = ((left + right) * 0.5, y + 1.28 * tw);
    let bottom = img.ridge(centre, tw, 0.29, 0.89, false, -1.)?;
    // The paper margin above the plaque can also appear as a bright
    // horizontal band. Only consider tops compatible with a square below it.
    let expected = (centre.1 + width - bottom) / tw;
    let top = img.ridge(
        centre,
        tw,
        (expected - 0.13).max(0.24),
        (expected + 0.13).min(0.75),
        false,
        1.,
    )?;
    let q = img.refine(
        [(left, top), (right, top), (right, bottom), (left, bottom)],
        -1.,
    )?;
    img.house_score(q)?;
    let p = crate::charger_pose::solve_upright_square_pose(
        q,
        w,
        h,
        pitch,
        crate::charger_pose::CHARGER_SQUARE_MM,
    )?;
    (p.reproj_err_px <= 1.75 && paired_house(tag, range, p)).then_some(p)
}

impl Image<'_> {
    // Measure contrast *across* each white band rather than applying
    // a global brightness threshold to the whole backplate. Clip isolated
    // peaks so a reflection cannot outweigh an entire side of the frame.
    fn ridge(
        &self,
        centre: P,
        tw: f32,
        lo: f32,
        hi: f32,
        vertical: bool,
        inward: f32,
    ) -> Option<f32> {
        let axis = if vertical { centre.0 } else { centre.1 };
        let mut best = None;
        let mut best_score = 12.;
        for i in (lo * tw).ceil() as i32..=(hi * tw).floor() as i32 {
            let p = axis - i as f32 * inward;
            let mut score = 0.;
            for j in -9..=9 {
                let t = tw * 0.24 * j as f32 / 9.;
                let at = |d: f32| {
                    let v = p + d * tw * inward;
                    self.value(if vertical {
                        (v, centre.1 + t)
                    } else {
                        (centre.0 + t, v)
                    })
                };
                let light = (at(0.05)? + at(0.08)?) * 0.5;
                let a = at(-0.055)?;
                let b = at(0.19)?;
                score += (light - 0.7 * a.max(b) - 0.3 * a.min(b)).clamp(-20., 65.);
            }
            if score / 19. > best_score {
                best_score = score / 19.;
                best = Some(p);
            }
        }
        best
    }
    fn house_score(&self, q: Quad) -> Option<f32> {
        let project = projector(q)?;
        let sample = |x, y| self.value(project(x, y));
        // A bright ridge with dark material on both sides is required on
        // all four edges. Work in local contrast to tolerate uneven light.
        let mut outer = 0.;
        for side in 0..4 {
            let mut good = 0;
            for i in 0..9 {
                let u = 0.22 + i as f32 * 0.07;
                let at = |v| match side {
                    0 => sample(u, v),
                    1 => sample(1. - v, u),
                    2 => sample(u, 1. - v),
                    _ => sample(v, u),
                };
                let light = (at(0.042)? + at(0.070)?) * 0.5;
                let diff = light - at(-0.047)?.max(at(0.17)?);
                if diff > 10. {
                    good += 1;
                }
                outer += diff;
            }
            if good < 6 {
                return None;
            }
        }
        let contrast = outer / 36.;
        if contrast < 17. {
            return None;
        }
        let delta = (contrast * 0.29).max(7.);
        // The roof peaks between the side posts. The space between
        // them and the two strips beyond the walls must remain dark.
        let mut roof = 0;
        for y in [0.30, 0.34, 0.38] {
            if sample(0.5, y)? > 0.5 * (sample(0.24, y)? + sample(0.76, y)?) + delta {
                roof += 1;
            }
        }
        if roof < 2 {
            return None;
        }
        for side in [-1., 1.] {
            let mut post = 0;
            for y in [0.51, 0.55, 0.59, 0.63, 0.67] {
                let wall = sample(0.5 + side * 0.135, y)?.max(sample(0.5 + side * 0.16, y)?);
                let moat = sample(0.5 + side * 0.26, y)?.max(sample(0.5, y)?);
                if wall > moat + delta {
                    post += 1;
                }
            }
            if post < 3 {
                return None;
            }
        }
        Some(contrast)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::charger_pose::ChargerPose3D;

    fn square(x: f32, y: f32, w: f32) -> Quad {
        [(x, y), (x + w, y), (x + w, y + w), (x, y + w)]
    }

    #[test]
    fn exposure_needs_a_consistent_black_edge_and_white_margin() {
        let gain = |black: u8, white: u8, hide_side: bool| {
            let mut image = vec![white; 100 * 100];
            for y in 18..82 {
                image[100 * y + 18..100 * y + 82].fill(black);
            }
            if hide_side {
                image[..100 * 18].fill(black);
            }
            paper_gain(&image, 100, 100, square(18., 18., 64.))
        };
        assert_eq!(gain(1, 10, false), Some(4.));
        assert_eq!(gain(4, 31, false), Some(2.));
        for (black, white) in [(1, 9), (4, 44), (25, 31), (31, 31), (31, 4)] {
            assert!(gain(black, white, false).is_none());
        }
        assert!(gain(4, 31, true).is_none());
        assert!(paper_gain(&[0; 100 * 100], 100, 100, square(1., 1., 64.)).is_none());
    }

    #[test]
    fn raw_house_search_needs_four_ridges_and_an_intact_icon() {
        let tag = square(140., 48., 40.);
        for defect in 0..6 {
            let mut gray = vec![12; 320 * 240];
            for y in 0..44 {
                for x in 0..44 {
                    let rim = x < 4 || x >= 40 || y < 4 || y >= 40;
                    let post = (22..31).contains(&y)
                        && ((defect != 1 && (14..18).contains(&x))
                            || (defect != 2 && (26..30).contains(&x)));
                    let roof = defect != 3
                        && (12..22).contains(&y)
                        && (x as i32 - 22).unsigned_abs() as usize <= y - 10;
                    if rim && (defect != 4 || x > 4) || (defect != 5 && (post || roof)) {
                        gray[(96 + y) * 320 + 138 + x] = 56;
                    }
                }
            }
            let p = guided_house(&gray, 320, 240, 0., tag, 192.);
            assert_eq!(p.is_some(), defect == 0, "defect {defect}, {p:?}");
        }
    }

    #[test]
    fn house_must_be_below_and_aligned_with_the_correct_tag() {
        let q = square(143., 78., 40.);
        for (x, y, width, range, yes) in [
            (133., 123., 51., 170., true),
            (139., 131., 45., 197., true),
            (143., 78., 40., 197., false),
            (115., 123., 51., 170., false),
            (143., 120., 28., 175., false),
            (133., 120., 51., 113., false),
            (133., 181., 51., 187., false),
            (133., 10., 51., 187., false),
        ] {
            let house = ChargerPose3D {
                corners_px: square(x, y, width),
                dist_mm: range,
                ..Default::default()
            };
            assert_eq!(paired_house(q, 198., house), yes);
        }
    }
}
