//! Contrast-limited adaptive histogram equalization for a second ID 0
//! lookup. A stationary burst cuts noise but does not increase contrast.
//! This equalization only proposes a code. Measure the plaque separately
//! and keep the original pixels for mapping, the tray and the CNN.

/// Interpolate between the centres of the two closest 40-pixel tiles.
fn axis(p: usize, tiles: usize) -> (usize, usize, u32) {
    let t = p.saturating_sub(20);
    let a = (t / 40).min(tiles - 1);
    (a, (a + 1).min(tiles - 1), (t % 40) as u32)
}

fn transform(gray: &[u8], start: usize) -> [u8; 256] {
    const AREA: u32 = 40 * 40;
    // 2.2 times the mean bin population, rounded down.
    const LIMIT: u32 = AREA * 22 / (256 * 10);
    let mut counts = [0u32; 256];
    let mut extra = 0;
    for row in 0..40 {
        let base = start + row * 320;
        for &value in &gray[base..base + 40] {
            let c = &mut counts[value as usize];
            if *c < LIMIT {
                *c += 1;
            } else {
                extra += 1;
            }
        }
    }
    let mut out = [0u8; 256];
    let mut total = 0;
    let mut carry = 0;
    for (v, c) in counts.into_iter().enumerate() {
        carry += extra;
        total += c + carry / 256;
        carry %= 256;
        out[v] = ((total * 255 + AREA / 2) / AREA) as u8;
    }
    out
}

pub(super) fn dim_retry(gray: &[u8], w: usize, h: usize) -> Option<Vec<u8>> {
    if (w, h) != (320, 240) || gray.len() != w * h {
        return None;
    }
    // One in four sampled pixels in deep shadow, including mixed exposures.
    let dark = gray.iter().step_by(13).filter(|&&v| v < 46).count();
    if dark * 4 * 13 < gray.len() {
        return None;
    }
    let luts: Vec<_> = (0..48)
        .map(|i| transform(gray, (i / 8) * 40 * 320 + (i % 8) * 40))
        .collect();
    let xs: Vec<_> = (0..320).map(|x| axis(x, 8)).collect();
    let mut out = Vec::with_capacity(gray.len());
    for (y, row) in gray.chunks_exact(320).enumerate() {
        let (r, s, b) = axis(y, 6);
        for (&v, &(x0, x1, a)) in row.iter().zip(&xs) {
            let blend = |ty: usize| {
                let l = luts[ty * 8 + x0][v as usize] as u32;
                let r = luts[ty * 8 + x1][v as usize] as u32;
                l * (40 - a) + r * a
            };
            out.push(((blend(r) * (40 - b) + blend(s) * b + 800) / 1600) as u8);
        }
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn dim_only_without_tile_seams_on_a_uniform_frame() {
        let mut frame = vec![125; 320 * 240];
        assert!(dim_retry(&frame, 320, 240).is_none());
        frame.fill(14);
        assert!(dim_retry(&frame, 320, 200).is_none());
        let out = dim_retry(&frame, 320, 240).unwrap();
        assert_eq!(out.len(), frame.len());
        assert!(out.iter().all(|&x| x == out[0]));
        assert!(out[0] < 30);
    }
}
