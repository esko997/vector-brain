use crate::state::DetectedTagUi;
use image::DynamicImage;

/// Official AprilTag `tag36h11` 36-bit codes for IDs 0..=15 (from AprilRobotics/apriltag tag36h11.c).
/// ID 0 = Charger Dock anchor, IDs 1..15 = Baseboard room/hallway landmarks.
pub const TAG36H11_CODES: [u64; 16] = [
    0x0000_000d_7e00_984b, // 0
    0x0000_000d_da66_4ca7, // 1
    0x0000_000d_c4a1_c821, // 2
    0x0000_000e_17b4_70e9, // 3
    0x0000_000e_f91d_01b1, // 4
    0x0000_000f_429c_dd73, // 5
    0x0000_0000_5da2_9225, // 6
    0x0000_0001_106c_ba43, // 7
    0x0000_0002_23be_d79d, // 8
    0x0000_0002_1f51_213c, // 9
    0x0000_0003_3eb1_9ca6, // 10
    0x0000_0003_f76e_b0f8, // 11
    0x0000_0004_69a9_7414, // 12
    0x0000_0004_5dcf_e0b0, // 13
    0x0000_0004_a646_5f72, // 14
    0x0000_0005_1801_db96, // 15
];

/// Approximate horizontal FOV of Vector 2.0 camera (wide ~115 deg).
const CAM_HFOV_RAD: f32 = 1.95;
/// Physical printed outer black border width of a standard baseboard AprilTag (mm).
const TAG_PHYSICAL_MM: f32 = 48.0;

#[derive(Debug, Clone)]
pub struct VisionResult {
    pub charger_detected: bool,
    pub charger_cx_norm: f32,
    pub charger_size_norm: f32,
    pub tags: Vec<DetectedTag>,
}

#[derive(Debug, Clone)]
pub struct DetectedTag {
    pub id: u16,
    pub cx_norm: f32,
    pub cy_norm: f32,
    pub width_norm: f32,
    pub dist_mm: f32,
    pub bearing_rad: f32,
}

impl DetectedTag {
    pub fn to_ui(&self) -> DetectedTagUi {
        DetectedTagUi {
            id: self.id,
            cx_norm: self.cx_norm,
            cy_norm: self.cy_norm,
            dist_mm: self.dist_mm,
        }
    }
}

/// Analyze a JPEG frame from Vector: detects `tag36h11` AprilTags (IDs 0..15) and the Vector charger dock fiducial.
pub fn analyze_jpeg(jpeg: &[u8]) -> Option<VisionResult> {
    let img = image::load_from_memory(jpeg).ok()?;
    let gray = downscale_gray(&img, 320, 240);
    let w = 320usize;
    let h = 240usize;

    let tags = detect_apriltags(&gray, w, h);

    // If Tag 0 (Charger Dock AprilTag) is visible, use it as primary charger lock!
    if let Some(t0) = tags.iter().find(|t| t.id == 0) {
        return Some(VisionResult {
            charger_detected: true,
            charger_cx_norm: t0.cx_norm,
            charger_size_norm: t0.width_norm,
            tags,
        });
    }

    // Fallback: detect Vector's built-in charger home-chevron icon (high-contrast white-on-black square in lower-middle band)
    let (charger_detected, charger_cx_norm, charger_size_norm) =
        detect_native_charger_marker(&gray, w, h);

    Some(VisionResult {
        charger_detected,
        charger_cx_norm,
        charger_size_norm,
        tags,
    })
}

fn downscale_gray(img: &DynamicImage, tw: usize, th: usize) -> Vec<u8> {
    let rgb = img.to_rgb8();
    let sw = rgb.width() as usize;
    let sh = rgb.height() as usize;
    let raw = rgb.as_raw();
    let mut out = vec![0u8; tw * th];
    for y in 0..th {
        let sy = (y * sh) / th;
        for x in 0..tw {
            let sx = (x * sw) / tw;
            let i = (sy * sw + sx) * 3;
            let luma = (raw[i] as u32 * 77 + raw[i + 1] as u32 * 150 + raw[i + 2] as u32 * 29) >> 8;
            out[y * tw + x] = luma as u8;
        }
    }
    out
}

/// Integral-image adaptive thresholding + connected dark-square candidate finder + 8x8 `tag36h11` decoder.
fn detect_apriltags(gray: &[u8], w: usize, h: usize) -> Vec<DetectedTag> {
    // 1. Integral image for fast local adaptive mean
    let mut integ = vec![0u32; (w + 1) * (h + 1)];
    for y in 0..h {
        let mut row_sum = 0u32;
        for x in 0..w {
            row_sum += gray[y * w + x] as u32;
            integ[(y + 1) * (w + 1) + (x + 1)] = integ[y * (w + 1) + (x + 1)] + row_sum;
        }
    }

    let box_r = 9usize;
    let mut dark = vec![false; w * h];
    for y in 0..h {
        let y0 = y.saturating_sub(box_r);
        let y1 = (y + box_r + 1).min(h);
        for x in 0..w {
            let x0 = x.saturating_sub(box_r);
            let x1 = (x + box_r + 1).min(w);
            let area = ((x1 - x0) * (y1 - y0)) as u32;
            let sum = integ[y1 * (w + 1) + x1] + integ[y0 * (w + 1) + x0]
                - integ[y0 * (w + 1) + x1]
                - integ[y1 * (w + 1) + x0];
            let mean = sum / area.max(1);
            dark[y * w + x] = (gray[y * w + x] as u32) + 12 < mean;
        }
    }

    // 2. Flood-fill dark connected components to find square-ish tag borders
    let mut visited = vec![false; w * h];
    let mut stack = Vec::with_capacity(512);
    let mut found = Vec::new();
    let focal_px = (w as f32 * 0.5) / (CAM_HFOV_RAD * 0.5).tan();

    for sy in 4..(h - 4) {
        for sx in 4..(w - 4) {
            let start = sy * w + sx;
            if !dark[start] || visited[start] {
                continue;
            }
            visited[start] = true;
            stack.clear();
            stack.push((sx, sy));
            let mut min_x = sx;
            let mut max_x = sx;
            let mut min_y = sy;
            let mut max_y = sy;
            let mut count = 0usize;

            while let Some((x, y)) = stack.pop() {
                count += 1;
                min_x = min_x.min(x);
                max_x = max_x.max(x);
                min_y = min_y.min(y);
                max_y = max_y.max(y);
                if count > 24000 {
                    continue;
                }
                for (nx, ny) in [
                    (x.wrapping_sub(1), y),
                    (x + 1, y),
                    (x, y.wrapping_sub(1)),
                    (x, y + 1),
                ] {
                    if nx < w && ny < h {
                        let idx = ny * w + nx;
                        if dark[idx] && !visited[idx] {
                            visited[idx] = true;
                            stack.push((nx, ny));
                        }
                    }
                }
            }

            let bw = max_x - min_x + 1;
            let bh = max_y - min_y + 1;
            if bw < 16 || bh < 16 || bw > 200 || bh > 200 {
                continue;
            }
            let aspect = bw as f32 / bh as f32;
            if aspect < 0.65 || aspect > 1.55 {
                continue;
            }
            let fill = count as f32 / (bw * bh) as f32;
            if fill < 0.25 || fill > 0.88 {
                continue;
            }

            // Sample 8x8 cells inside bounding box (tag36h11 has 1-cell black border + 6x6 payload)
            if let Some(tag_id) = decode_tag36h11_box(gray, w, min_x, min_y, bw, bh) {
                if found.iter().any(|t: &DetectedTag| t.id == tag_id) {
                    continue;
                }
                let cx = (min_x + max_x) as f32 * 0.5;
                let cy = (min_y + max_y) as f32 * 0.5;
                let cx_norm = (cx / w as f32) * 2.0 - 1.0; // -1 left .. +1 right
                let cy_norm = (cy / h as f32) * 2.0 - 1.0;
                let size_px = (bw as f32 + bh as f32) * 0.5;
                let dist_mm = (TAG_PHYSICAL_MM * focal_px / size_px.max(8.0)).clamp(60.0, 4500.0);
                // Camera left = +yaw (CCW)
                let bearing_rad = -(cx_norm * CAM_HFOV_RAD * 0.5);
                found.push(DetectedTag {
                    id: tag_id,
                    cx_norm,
                    cy_norm,
                    width_norm: bw as f32 / w as f32,
                    dist_mm,
                    bearing_rad,
                });
            }
        }
    }

    found
}

fn decode_tag36h11_box(
    gray: &[u8],
    w: usize,
    x0: usize,
    y0: usize,
    bw: usize,
    bh: usize,
) -> Option<u16> {
    let mut cells = [0u16; 64];
    let mut min_v = 255u16;
    let mut max_v = 0u16;

    for cy in 0..8 {
        let py = y0 + ((cy * 2 + 1) * bh) / 16;
        for cx in 0..8 {
            let px = x0 + ((cx * 2 + 1) * bw) / 16;
            // 3x3 neighborhood average inside each cell for strong noise/grain immunity in indoor lighting
            let mut sum = 0u32;
            let mut cnt = 0u32;
            for dy in -1isize..=1 {
                let yy = (py as isize + dy).max(0) as usize;
                for dx in -1isize..=1 {
                    let xx = (px as isize + dx).clamp(0, (w - 1) as isize) as usize;
                    if yy * w + xx < gray.len() {
                        sum += gray[yy * w + xx] as u32;
                        cnt += 1;
                    }
                }
            }
            let v = (sum / cnt.max(1)) as u16;
            cells[cy * 8 + cx] = v;
            min_v = min_v.min(v);
            max_v = max_v.max(v);
        }
    }

    if max_v.saturating_sub(min_v) < 38 {
        return None;
    }
    let thresh = (min_v + max_v) / 2;

    // Verify black outer ring (at least 24 of 28 border cells dark)
    let mut border_dark = 0usize;
    for i in 0..8 {
        if cells[i] < thresh { border_dark += 1; }
        if cells[56 + i] < thresh { border_dark += 1; }
    }
    for j in 1..7 {
        if cells[j * 8] < thresh { border_dark += 1; }
        if cells[j * 8 + 7] < thresh { border_dark += 1; }
    }
    if border_dark < 24 {
        return None;
    }

    // Extract 6x6 inner bit grid (1 = white, 0 = black)
    let mut bits = [false; 36];
    for r in 0..6 {
        for c in 0..6 {
            bits[r * 6 + c] = cells[(r + 1) * 8 + (c + 1)] >= thresh;
        }
    }

    // Check all 4 90-degree rotations against TAG36H11_CODES (Hamming distance <= 2)
    for rot in 0..4 {
        let code = pack_6x6_rotated(&bits, rot);
        for (id, &expected) in TAG36H11_CODES.iter().enumerate() {
            let dist = (code ^ expected).count_ones();
            if dist <= 2 {
                return Some(id as u16);
            }
        }
    }
    None
}

fn pack_6x6_rotated(bits: &[bool; 36], rot: usize) -> u64 {
    let mut code = 0u64;
    for r in 0..6 {
        for c in 0..6 {
            let (sr, sc) = match rot {
                0 => (r, c),
                1 => (5 - c, r),
                2 => (5 - r, 5 - c),
                _ => (c, 5 - r),
            };
            code = (code << 1) | u64::from(bits[sr * 6 + sc]);
        }
    }
    code
}

/// Detect Vector's native black charger backplate containing the bright symmetric white home icon.
/// Uses connected-component dark bounding boxes for full scale- and position-invariance.
fn detect_native_charger_marker(gray: &[u8], w: usize, h: usize) -> (bool, f32, f32) {
    // Adaptive dark mask using integral image
    let mut integ = vec![0u32; (w + 1) * (h + 1)];
    for y in 0..h {
        let mut row_sum = 0u32;
        for x in 0..w {
            row_sum += gray[y * w + x] as u32;
            integ[(y + 1) * (w + 1) + (x + 1)] = integ[y * (w + 1) + (x + 1)] + row_sum;
        }
    }

    let box_r = 16usize;
    let mut dark = vec![false; w * h];
    for y in 0..h {
        let y0 = y.saturating_sub(box_r);
        let y1 = (y + box_r + 1).min(h);
        for x in 0..w {
            let x0 = x.saturating_sub(box_r);
            let x1 = (x + box_r + 1).min(w);
            let area = ((x1 - x0) * (y1 - y0)) as u32;
            let sum = integ[y1 * (w + 1) + x1] + integ[y0 * (w + 1) + x0]
                - integ[y0 * (w + 1) + x1]
                - integ[y1 * (w + 1) + x0];
            let mean = sum / area.max(1);
            let v = gray[y * w + x] as u32;
            dark[y * w + x] = v < 90 && (v + 16 < mean || v < 45);
        }
    }

    let mut visited = vec![false; w * h];
    let mut stack = Vec::with_capacity(512);
    let mut best_score = 0.0f32;
    let mut best_cx = 0.0f32;
    let mut best_sz = 0.0f32;

    for sy in (h / 5)..((h * 9) / 10) {
        for sx in 4..(w - 4) {
            let start = sy * w + sx;
            if !dark[start] || visited[start] {
                continue;
            }
            visited[start] = true;
            stack.clear();
            stack.push((sx, sy));
            let (mut min_x, mut max_x, mut min_y, mut max_y) = (sx, sx, sy, sy);
            let mut count = 0usize;
            while let Some((x, y)) = stack.pop() {
                count += 1;
                min_x = min_x.min(x);
                max_x = max_x.max(x);
                min_y = min_y.min(y);
                max_y = max_y.max(y);
                if count > 20000 {
                    continue;
                }
                for (nx, ny) in [
                    (x.wrapping_sub(1), y),
                    (x + 1, y),
                    (x, y.wrapping_sub(1)),
                    (x, y + 1),
                ] {
                    if nx < w && ny < h {
                        let idx = ny * w + nx;
                        if dark[idx] && !visited[idx] {
                            visited[idx] = true;
                            stack.push((nx, ny));
                        }
                    }
                }
            }

            let bw = max_x - min_x + 1;
            let bh = max_y - min_y + 1;
            if bw < 18 || bh < 18 || bw > 140 || bh > 140 {
                continue;
            }
            let aspect = bw as f32 / bh as f32;
            if aspect < 0.65 || aspect > 1.55 {
                continue;
            }

            let margin_x = (bw / 7).max(2);
            let margin_y = (bh / 7).max(2);
            let mut border_sum = 0u32;
            let mut border_n = 0u32;
            let mut inner_bright = 0u32;
            let mut inner_dark = 0u32;
            let mut sym_diff = 0u32;
            let mut sym_n = 0u32;

            for dy in 0..bh {
                for dx in 0..bw {
                    let v = gray[(min_y + dy) * w + (min_x + dx)] as u32;
                    if dx < margin_x || dx >= bw - margin_x || dy < margin_y || dy >= bh - margin_y
                    {
                        border_sum += v;
                        border_n += 1;
                    } else {
                        if v > 135 {
                            inner_bright += 1;
                        } else if v < 85 {
                            inner_dark += 1;
                        }
                        if dx < bw / 2 {
                            let mv = gray[(min_y + dy) * w + (min_x + bw - 1 - dx)] as i32;
                            sym_diff += (v as i32 - mv).unsigned_abs();
                            sym_n += 1;
                        }
                    }
                }
            }

            let border_mean = border_sum as f32 / border_n.max(1) as f32;
            let sym_err = sym_diff as f32 / sym_n.max(1) as f32;
            let inner_total = (inner_bright + inner_dark).max(1) as f32;
            let bright_frac = inner_bright as f32 / inner_total;

            if border_mean < 75.0
                && bright_frac > 0.20
                && bright_frac < 0.85
                && inner_dark >= 6
                && sym_err < 28.0
            {
                let score = (85.0 - border_mean) + (32.0 - sym_err) * 2.0;
                if score > best_score {
                    best_score = score;
                    best_cx = ((min_x as f32 + bw as f32 * 0.5) / w as f32) * 2.0 - 1.0;
                    best_sz = bw as f32 / w as f32;
                }
            }
        }
    }

    (best_score > 70.0, best_cx, best_sz)
}

/// Render a printable HTML page of crisp 48mm `tag36h11` AprilTags (IDs 0..7) for baseboard mounting!
pub fn render_printable_apriltags_html() -> String {
    let labels = [
        "ID 0 — Charger Dock",
        "ID 1 — Living Room",
        "ID 2 — Dining / Kitchen",
        "ID 3 — Hallway",
        "ID 4 — Office / Desk",
        "ID 5 — Bedroom",
        "ID 6 — Entryway",
        "ID 7 — Bonus Zone",
    ];
    let mut cards = String::new();
    for (id, label) in labels.iter().enumerate() {
        let code = TAG36H11_CODES[id];
        let mut rects = String::new();
        // 8x8 grid with 1-cell white quiet zone => 10x10 SVG viewBox
        rects.push_str(r##"<rect x="1" y="1" width="8" height="8" fill="#000"/>"##);
        for r in 0..6 {
            for c in 0..6 {
                let bit_idx = 35 - (r * 6 + c);
                if ((code >> bit_idx) & 1) == 1 {
                    rects.push_str(&format!(
                        r##"<rect x="{}" y="{}" width="1" height="1" fill="#fff"/>"##,
                        c + 2,
                        r + 2
                    ));
                }
            }
        }
        cards.push_str(&format!(
            r##"<div class="card">
<svg viewBox="0 0 10 10" width="60mm" height="60mm" shape-rendering="crispEdges">
<rect x="0" y="0" width="10" height="10" fill="#fff"/>
{rects}
</svg>
<div class="lbl">{label}</div>
</div>"##
        ));
    }

    format!(
        r#"<!doctype html>
<html><head><meta charset="utf-8"><title>Vector Brain — Printable tag36h11 Baseboard AprilTags</title>
<style>
body {{ font-family: system-ui, sans-serif; margin: 12mm; background: #fff; color: #111; }}
h1 {{ font-size: 18px; margin: 0 0 6px; }}
p {{ font-size: 12px; color: #444; margin: 0 0 12px; }}
.grid {{ display: grid; grid-template-columns: repeat(2, 1fr); gap: 10mm; }}
.card {{ border: 1px dashed #aaa; padding: 5mm; text-align: center; break-inside: avoid; }}
.lbl {{ font-size: 13px; font-weight: 600; margin-top: 4mm; }}
@media print {{ .no-print {{ display: none; }} }}
</style></head>
<body>
<h1>Vector Brain — Printable Baseboard AprilTags (tag36h11, 48mm inner square)</h1>
<p>Print at 100% scale and tape near floor/baseboard height (~5cm up). Mount <b>ID 0</b> beside or behind Vector's charger for ultra-reliable multi-room visual docking!</p>
<button class="no-print" onclick="window.print()">Print Sheet</button>
<div class="grid">{cards}</div>
</body></html>"#
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthesize_tag_gray(w: usize, h: usize, tag_id: usize, x0: usize, y0: usize, cell: usize, rot: usize) -> Vec<u8> {
        let mut gray = vec![220u8; w * h];
        let code = TAG36H11_CODES[tag_id];
        let mut bits = [false; 36];
        for i in 0..36 {
            bits[i] = ((code >> (35 - i)) & 1) == 1;
        }
        // Paint 8x8 tag (outer black border + rotated 6x6 payload)
        for r in 0..8 {
            for c in 0..8 {
                let is_white = if r == 0 || r == 7 || c == 0 || c == 7 {
                    false
                } else {
                    let ir = r - 1;
                    let ic = c - 1;
                    let (sr, sc) = match rot {
                        0 => (ir, ic),
                        1 => (5 - ic, ir),
                        2 => (5 - ir, 5 - ic),
                        _ => (ic, 5 - ir),
                    };
                    bits[sr * 6 + sc]
                };
                let val = if is_white { 235u8 } else { 22u8 };
                for dy in 0..cell {
                    for dx in 0..cell {
                        gray[(y0 + r * cell + dy) * w + (x0 + c * cell + dx)] = val;
                    }
                }
            }
        }
        gray
    }

    #[test]
    fn detects_tag36h11_across_ids_and_all_four_rotations() {
        for tag_id in [0usize, 1, 5, 12] {
            for rot in 0..4 {
                let gray = synthesize_tag_gray(320, 240, tag_id, 110, 70, 8, rot);
                let tags = detect_apriltags(&gray, 320, 240);
                assert!(
                    tags.iter().any(|t| t.id == tag_id as u16),
                    "failed to detect tag {} at rot={}, got {:?}",
                    tag_id,
                    rot,
                    tags
                );
            }
        }
    }

    #[test]
    fn detects_native_charger_home_chevron() {
        let (w, h) = (320, 240);
        let mut gray = vec![140u8; w * h];
        // Draw dark 40x40 charger plate at (140, 110) with symmetric bright inner chevron and dark center
        for y in 110..150 {
            for x in 140..180 {
                gray[y * w + x] = 25;
            }
        }
        for y in 118..142 {
            for x in 148..172 {
                gray[y * w + x] = 220;
            }
        }
        for y in 126..136 {
            for x in 156..164 {
                gray[y * w + x] = 25;
            }
        }
        let (detected, cx, sz) = detect_native_charger_marker(&gray, w, h);
        assert!(detected, "expected charger marker to be detected");
        assert!(cx.abs() < 0.15, "expected centered charger, got cx={}", cx);
        assert!(sz > 0.08, "expected valid size, got sz={}", sz);
    }
}
