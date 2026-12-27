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

    // For each outer edge, find the local outward black-to-white step
    // and fit normal offset vs. position. A dark interior is not an edge.
    fn edge(&self, a: P, b: P) -> Option<(P, P)> {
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
                let wt = (step - 2.).max(0.).powi(2);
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

    fn refine(&self, q: Quad) -> Option<Quad> {
        let mut edges = [((0., 0.), (0., 0.)); 4];
        for i in 0..4 {
            edges[i] = self.edge(q[i], q[(i + 1) % 4])?;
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

pub(super) fn decode(gray: &[u8], w: usize, h: usize, q: Quad) -> Option<(u16, Quad, u32)> {
    let img = Image { gray, w, h };
    let q = img.refine(q)?;
    let project = projector(q)?;
    let sample = |x: f32, y: f32| -> Option<f32> {
        let mut s = 0.;
        for (dx, dy) in [(-0.16, -0.16), (0.16, -0.16), (-0.16, 0.16), (0.16, 0.16)] {
            s += img.value(project((x + dx) / 8., (y + dy) / 8.))?;
        }
        Some(s * 0.25)
    };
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
        && house.corners_px[0].1.min(house.corners_px[1].1)
            > tag[2].1.max(tag[3].1) - 3.
        && (house.dist_mm - tag_range).abs() < (tag_range * 0.24).min(53.)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::charger_pose::ChargerPose3D;

    fn square(x: f32, y: f32, w: f32) -> Quad {
        [(x, y), (x + w, y), (x + w, y + w), (x, y + w)]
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
