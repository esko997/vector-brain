//! Pure-Rust Tiny Convolutional Neural Network (`ChargerCnn`, 4,945 parameters, ~28 KB JSON)
//! for rock-solid Vector 2.0 charger icon detection across extreme dim shadows, close-up alcove
//! views (8 cm..1.2 m), and sunlit living-room clutter (windows, Christmas trees, wicker baskets).
//!
//! Architecture (24x24 zero-mean/unit-std area-averaged grayscale patch):
//!   Conv2d(1 -> 8,  3x3, stride=2, pad=1) + ReLU  -> 8x12x12  (80 params)
//!   Conv2d(8 -> 16, 3x3, stride=2, pad=1) + ReLU  -> 16x6x6   (1,168 params)
//!   Conv2d(16 -> 24, 3x3, stride=2, pad=1) + ReLU -> 24x3x3   (3,480 params)
//!   Linear(216 -> 1) + Sigmoid                    -> prob     (217 params)
//!
//! Zero C++ / ONNX Runtime dependencies: compiles cleanly into static `x86_64-unknown-linux-musl`
//! binaries. Use the dock_replay example to time whole frames on the target machine.

use serde::{Deserialize, Serialize};
use std::path::Path;
use std::sync::RwLock;

pub const PATCH_SIZE: usize = 24;
pub const PATCH_LEN: usize = PATCH_SIZE * PATCH_SIZE; // 576
pub const C1_OUT: usize = 8;
pub const C2_OUT: usize = 16;
pub const C3_OUT: usize = 24;
pub const FC_IN: usize = C3_OUT * 3 * 3; // 216

const CAM_HFOV_RAD: f32 = 1.95; // ~112 deg horizontal FOV

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ChargerCnn {
    /// Conv1 weights: [C1_OUT * 1 * 3 * 3] = 72
    pub c1_w: Vec<f32>,
    /// Conv1 bias: [C1_OUT] = 8
    pub c1_b: Vec<f32>,
    /// Conv2 weights: [C2_OUT * C1_OUT * 3 * 3] = 1152
    pub c2_w: Vec<f32>,
    /// Conv2 bias: [C2_OUT] = 16
    pub c2_b: Vec<f32>,
    /// Conv3 weights: [C3_OUT * C2_OUT * 3 * 3] = 3456
    pub c3_w: Vec<f32>,
    /// Conv3 bias: [C3_OUT] = 24
    pub c3_b: Vec<f32>,
    /// Linear classifier weights: [FC_IN] = 216
    pub fc_w: Vec<f32>,
    /// Linear classifier bias
    pub fc_b: f32,
    /// Detection probability threshold (default 0.88)
    #[serde(default = "default_threshold")]
    pub threshold: f32,
}

fn default_threshold() -> f32 {
    0.88
}

static GLOBAL_CNN: RwLock<Option<ChargerCnn>> = RwLock::new(None);

/// Load optional `charger_cnn.json` into the process-wide vision pipeline.
pub fn load_global_charger_cnn(path: &Path) -> bool {
    match ChargerCnn::load(path) {
        Some(model) => {
            if let Ok(mut slot) = GLOBAL_CNN.write() {
                *slot = Some(model);
            }
            true
        }
        None => false,
    }
}

/// Install an already-loaded model into the global slot (useful for tests & `vector-sim`).
pub fn set_global_charger_cnn(model: Option<ChargerCnn>) {
    if let Ok(mut slot) = GLOBAL_CNN.write() {
        *slot = model;
    }
}

/// Run the globally loaded `ChargerCnn`, returning `None` if no model is installed.
pub fn detect_with_global_cnn(
    rgb: &[u8],
    raw_gray: &[u8],
    enh_gray: &[u8],
    w: usize,
    h: usize,
) -> Option<(bool, f32, f32, f32)> {
    let (hit, cx, sz, dist, _, _, _) =
        detect_box_with_global_cnn(rgb, raw_gray, enh_gray, w, h)?;
    Some((hit, cx, sz, dist))
}

/// Run the globally loaded `ChargerCnn`, returning `(hit, cx_norm, size_norm, dist_mm, x0, y0, s)`
/// so downstream 4-corner 3D pose refinement can extract exact sub-pixel corners inside the crop.
pub fn detect_box_with_global_cnn(
    rgb: &[u8],
    raw_gray: &[u8],
    enh_gray: &[u8],
    w: usize,
    h: usize,
) -> Option<(bool, f32, f32, f32, usize, usize, usize)> {
    let guard = GLOBAL_CNN.read().ok()?;
    let model = guard.as_ref()?;
    Some(model.detect_box_in_frame(rgb, raw_gray, enh_gray, w, h))
}

/// Build an integral image `(w+1) x (h+1)` over a grayscale slice for O(1) area-averaged patch crops.
pub fn build_integral(gray: &[u8], w: usize, h: usize) -> Vec<u32> {
    let iw1 = w + 1;
    let mut integ = vec![0u32; iw1 * (h + 1)];
    for y in 0..h {
        let mut rs = 0u32;
        let ro = y * w;
        let ic = (y + 1) * iw1;
        let ip = y * iw1;
        for x in 0..w {
            rs += gray[ro + x] as u32;
            integ[ic + x + 1] = integ[ip + x + 1] + rs;
        }
    }
    integ
}

/// Extract a zero-mean, unit-std normalized `24x24` area-averaged patch from `[x0..x0+s, y0..y0+s]`.
/// Returns `None` if the patch is flat (`std < 5.0`) or out of bounds.
pub fn extract_patch_24(
    integ: &[u32],
    w: usize,
    h: usize,
    x0: usize,
    y0: usize,
    s: usize,
) -> Option<[f32; PATCH_LEN]> {
    if s < 12 || x0 + s > w || y0 + s > h {
        return None;
    }
    let iw1 = w + 1;
    let mut out = [0.0f32; PATCH_LEN];
    let mut sum = 0.0f32;
    let mut sum2 = 0.0f32;

    for ky in 0..PATCH_SIZE {
        let cy0 = y0 + (ky * s) / PATCH_SIZE;
        let cy1 = (y0 + ((ky + 1) * s) / PATCH_SIZE).max(cy0 + 1).min(h);
        let r0 = cy0 * iw1;
        let r1 = cy1 * iw1;
        let row_off = ky * PATCH_SIZE;
        for kx in 0..PATCH_SIZE {
            let cx0 = x0 + (kx * s) / PATCH_SIZE;
            let cx1 = (x0 + ((kx + 1) * s) / PATCH_SIZE).max(cx0 + 1).min(w);
            let area = ((cx1 - cx0) * (cy1 - cy0)) as f32;
            let cell_sum = (integ[r1 + cx1] + integ[r0 + cx0]
                - integ[r0 + cx1]
                - integ[r1 + cx0]) as f32;
            let v = cell_sum / area;
            out[row_off + kx] = v;
            sum += v;
            sum2 += v * v;
        }
    }

    let mean = sum / PATCH_LEN as f32;
    let var = (sum2 / PATCH_LEN as f32 - mean * mean).max(0.0);
    let std = var.sqrt();
    if std < 5.0 {
        return None;
    }
    let inv_std = 1.0 / std;
    for v in &mut out {
        *v = (*v - mean) * inv_std;
    }
    Some(out)
}

// Pack output channels together once per frame. All channels see the same
// input scalar, so LLVM can evaluate them in parallel without changing the
// accumulation order used by the reference/training implementation.
struct Filters<const I: usize, const O: usize> {
    weights: [[[f32; O]; 9]; I],
    bias: [f32; O],
}

impl<const I: usize, const O: usize> Filters<I, O> {
    fn pack(w: &[f32], b: &[f32]) -> Self {
        let mut weights = [[[0.0; O]; 9]; I];
        for input in 0..I {
            for k in 0..9 {
                for out in 0..O {
                    weights[input][k][out] = w[(out * I + input) * 9 + k];
                }
            }
        }
        Self {
            weights,
            bias: b.try_into().expect("validated bias"),
        }
    }

    #[inline(always)]
    fn apply<const W: usize, const H: usize>(
        &self,
        x: &[[f32; I]; W],
        y: &mut [[f32; O]; H],
        side: usize,
    ) {
        let step = side / 2;
        for (p, pixel) in y.iter_mut().enumerate() {
            let row = p / step * 2;
            let col = p % step * 2;
            let mut acc = self.bias;
            for i in 0..I {
                for ky in usize::from(row == 0)..3 {
                    let base = (row + ky - 1) * side + col;
                    for kx in usize::from(col == 0)..3 {
                        let sample = x[base + kx - 1][i];
                        let coeff = &self.weights[i][ky * 3 + kx];
                        for o in 0..O {
                            acc[o] += sample * coeff[o];
                        }
                    }
                }
            }
            *pixel = acc.map(|v| v.max(0.0));
        }
    }
}

struct Scanner<'a> {
    first: Filters<1, C1_OUT>,
    second: Filters<C1_OUT, C2_OUT>,
    third: Filters<C2_OUT, C3_OUT>,
    model: &'a ChargerCnn,
}

impl<'a> Scanner<'a> {
    fn new(m: &'a ChargerCnn) -> Self {
        Self {
            first: Filters::pack(&m.c1_w, &m.c1_b),
            second: Filters::pack(&m.c2_w, &m.c2_b),
            third: Filters::pack(&m.c3_w, &m.c3_b),
            model: m,
        }
    }

    fn logit(&self, patch: &[f32; PATCH_LEN]) -> f32 {
        let mut h1 = [[0.0; C1_OUT]; 144];
        let mut h2 = [[0.0; C2_OUT]; 36];
        let mut h3 = [[0.0; C3_OUT]; 9];
        self.first.apply(&patch.map(|v| [v]), &mut h1, 24);
        self.second.apply(&h1, &mut h2, 12);
        self.third.apply(&h2, &mut h3, 6);
        let mut score = self.model.fc_b;
        for channel in 0..C3_OUT {
            for (p, pixel) in h3.iter().enumerate() {
                score += pixel[channel] * self.model.fc_w[channel * 9 + p];
            }
        }
        score
    }
}

fn probability(logit: f32) -> f32 {
    1.0 / (1.0 + (-logit.clamp(-30.0, 30.0)).exp())
}

impl ChargerCnn {
    pub fn is_valid(&self) -> bool {
        self.c1_w.len() == C1_OUT * 9
            && self.c1_b.len() == C1_OUT
            && self.c2_w.len() == C2_OUT * C1_OUT * 9
            && self.c2_b.len() == C2_OUT
            && self.c3_w.len() == C3_OUT * C2_OUT * 9
            && self.c3_b.len() == C3_OUT
            && self.fc_w.len() == FC_IN
            && self.fc_b.is_finite()
            && self.threshold.is_finite()
    }

    pub fn load(path: &Path) -> Option<Self> {
        let txt = std::fs::read_to_string(path).ok()?;
        let m: Self = serde_json::from_str(&txt).ok()?;
        if m.is_valid() { Some(m) } else { None }
    }

    pub fn save(&self, path: &Path) -> std::io::Result<()> {
        if let Some(p) = path.parent() {
            let _ = std::fs::create_dir_all(p);
        }
        let json = serde_json::to_string(self).map_err(|e| {
            std::io::Error::new(std::io::ErrorKind::InvalidData, e.to_string())
        })?;
        std::fs::write(path, json)
    }

    /// Forward pass returning raw logit and sigmoid probability `(logit, prob)`.
    pub fn forward_logit(&self, patch: &[f32; PATCH_LEN]) -> (f32, f32) {
        // Layer 1: 1x24x24 -> 8x12x12 (3x3, stride 2, pad 1)
        let mut h1 = [0.0f32; C1_OUT * 12 * 12];
        for oc in 0..C1_OUT {
            let b = self.c1_b[oc];
            let w_off = oc * 9;
            let o_off = oc * 144;
            for oy in 0..12usize {
                let iy0 = (oy * 2) as isize - 1;
                for ox in 0..12usize {
                    let ix0 = (ox * 2) as isize - 1;
                    let mut acc = b;
                    for ky in 0..3usize {
                        let iy = iy0 + ky as isize;
                        if iy < 0 || iy >= 24 {
                            continue;
                        }
                        let row = (iy as usize) * 24;
                        let kw_row = w_off + ky * 3;
                        for kx in 0..3usize {
                            let ix = ix0 + kx as isize;
                            if ix >= 0 && ix < 24 {
                                acc += patch[row + ix as usize] * self.c1_w[kw_row + kx];
                            }
                        }
                    }
                    h1[o_off + oy * 12 + ox] = acc.max(0.0);
                }
            }
        }

        // Layer 2: 8x12x12 -> 16x6x6 (3x3, stride 2, pad 1)
        let mut h2 = [0.0f32; C2_OUT * 6 * 6];
        for oc in 0..C2_OUT {
            let b = self.c2_b[oc];
            let o_off = oc * 36;
            for oy in 0..6usize {
                let iy0 = (oy * 2) as isize - 1;
                for ox in 0..6usize {
                    let ix0 = (ox * 2) as isize - 1;
                    let mut acc = b;
                    for ic in 0..C1_OUT {
                        let in_off = ic * 144;
                        let w_off = (oc * C1_OUT + ic) * 9;
                        for ky in 0..3usize {
                            let iy = iy0 + ky as isize;
                            if iy < 0 || iy >= 12 {
                                continue;
                            }
                            let row = in_off + (iy as usize) * 12;
                            let kw_row = w_off + ky * 3;
                            for kx in 0..3usize {
                                let ix = ix0 + kx as isize;
                                if ix >= 0 && ix < 12 {
                                    acc += h1[row + ix as usize] * self.c2_w[kw_row + kx];
                                }
                            }
                        }
                    }
                    h2[o_off + oy * 6 + ox] = acc.max(0.0);
                }
            }
        }

        // Layer 3: 16x6x6 -> 24x3x3 (3x3, stride 2, pad 1)
        let mut h3 = [0.0f32; FC_IN];
        for oc in 0..C3_OUT {
            let b = self.c3_b[oc];
            let o_off = oc * 9;
            for oy in 0..3usize {
                let iy0 = (oy * 2) as isize - 1;
                for ox in 0..3usize {
                    let ix0 = (ox * 2) as isize - 1;
                    let mut acc = b;
                    for ic in 0..C2_OUT {
                        let in_off = ic * 36;
                        let w_off = (oc * C2_OUT + ic) * 9;
                        for ky in 0..3usize {
                            let iy = iy0 + ky as isize;
                            if iy < 0 || iy >= 6 {
                                continue;
                            }
                            let row = in_off + (iy as usize) * 6;
                            let kw_row = w_off + ky * 3;
                            for kx in 0..3usize {
                                let ix = ix0 + kx as isize;
                                if ix >= 0 && ix < 6 {
                                    acc += h2[row + ix as usize] * self.c3_w[kw_row + kx];
                                }
                            }
                        }
                    }
                    h3[o_off + oy * 3 + ox] = acc.max(0.0);
                }
            }
        }

        let mut logit = self.fc_b;
        for i in 0..FC_IN {
            logit += h3[i] * self.fc_w[i];
        }
        let prob = probability(logit);
        (logit, prob)
    }

    pub fn predict(&self, patch: &[f32; PATCH_LEN]) -> f32 {
        self.forward_logit(patch).1
    }

    /// Multi-scale sliding-window + fine `(x, y, s)` detection across `s ∈ [16..132] px`
    /// (covering Vector's charger icon continuously from ~1.2 m down to ~8 cm nose-to-dock!).
    /// Returns `(detected, cx_norm, size_norm, est_dist_mm)`.
    pub fn detect_in_frame(
        &self,
        rgb: &[u8],
        raw_gray: &[u8],
        enh_gray: &[u8],
        w: usize,
        h: usize,
    ) -> (bool, f32, f32, f32) {
        let (hit, cx, sz, dist, _, _, _) =
            self.detect_box_in_frame(rgb, raw_gray, enh_gray, w, h);
        (hit, cx, sz, dist)
    }

    pub fn detect_box_in_frame(
        &self,
        rgb: &[u8],
        raw_gray: &[u8],
        enh_gray: &[u8],
        w: usize,
        h: usize,
    ) -> (bool, f32, f32, f32, usize, usize, usize) {
        let Some((prob, rx0, ry0, rs)) = self.find_best_box(rgb, raw_gray, enh_gray, w, h) else {
            return (false, 0.0, 0.0, 0.0, 0, 0, 0);
        };
        if prob < self.threshold {
            return (false, 0.0, 0.0, 0.0, 0, 0, 0);
        }
        let focal_px = (w as f32 * 0.5) / (CAM_HFOV_RAD * 0.5).tan();
        let cx_norm = ((rx0 as f32 + rs as f32 * 0.5) / w as f32) * 2.0 - 1.0;
        let size_norm = rs as f32 / w as f32;
        // Calibrated directly against real VL53L0X ToF captures on Vector 2.0:
        // rs=28px @ 358mm and rs=95px @ 110mm -> outer plaque crop corresponds to ~86mm physical width.
        let dist_mm = ((86.0 * focal_px) / rs as f32).clamp(75.0, 1400.0);
        (true, cx_norm, size_norm, dist_mm, rx0, ry0, rs)
    }

    /// Find the highest-probability valid candidate box `(prob, x0, y0, s)` in a frame
    /// (also used by the trainer for automatic hard-negative mining!).
    pub fn find_best_box(
        &self,
        rgb: &[u8],
        raw_gray: &[u8],
        enh_gray: &[u8],
        w: usize,
        h: usize,
    ) -> Option<(f32, usize, usize, usize)> {
        let enh_integ = build_integral(enh_gray, w, h);
        // Geometric scale pyramid from 16px (~1.1m) up to 124px (~8cm nose-to-dock!)
        let scan = Scanner::new(self);
        let scales = [16usize, 21, 28, 36, 48, 64, 84, 108, 128];
        let y_min = h / 6;
        let y_max_lim = (h * 97) / 100;

        let mut best: Option<(f32, usize, usize, usize)> = None;

        for &s in &scales {
            if s + 4 >= w || y_min + s > y_max_lim {
                continue;
            }
            // The learned peak can be narrower than a third of the box.
            // Keep tiny windows bounded for CPU latency on the robot's LAN.
            let stride = (s / 5).max(4);
            let mut peaks: [(f32, usize, usize); 3] = [(f32::NEG_INFINITY, 0, 0); 3];

            let mut y0 = y_min;
            while y0 + s <= y_max_lim {
                let mut x0 = 2usize;
                while x0 + s <= w - 2 {
                    if let Some(patch) = extract_patch_24(&enh_integ, w, h, x0, y0, s) {
                        let p = scan.logit(&patch);
                        if p > peaks[2].0 && probability(p) > 0.35 {
                            let dup = peaks.iter().position(|pk| {
                                pk.0.is_finite()
                                    && (pk.1 as isize - x0 as isize).abs() < (s as isize / 2)
                                    && (pk.2 as isize - y0 as isize).abs() < (s as isize / 2)
                            });
                            if let Some(idx) = dup {
                                if p > peaks[idx].0 {
                                    peaks[idx] = (p, x0, y0);
                                }
                            } else {
                                peaks[2] = (p, x0, y0);
                            }
                            peaks.sort_by(|a, b| {
                                b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal)
                            });
                        }
                    }
                    x0 += stride;
                }
                y0 += stride;
            }

            // Fine (x, y, scale) refinement around top-3 coarse peaks
            let s_delta = (s / 8).max(2);
            let fine_scales = [
                s.saturating_sub(s_delta).max(14),
                s,
                (s + s_delta).min(136),
            ];
            let step = (stride / 3).max(2);
            for &(cp, cx0, cy0) in &peaks {
                if !cp.is_finite() {
                    continue;
                }
                // The fine lattice may skip its own coarse winner. Keep it,
                // ranking by logit to avoid ties when sigmoid rounds to 1.0.
                let mut fp_best = cp;
                let mut rx0 = cx0;
                let mut ry0 = cy0;
                let mut rs = s;
                for &fs in &fine_scales {
                    if fs + 4 >= w || y_min + fs > y_max_lim {
                        continue;
                    }
                    let rx_lo = cx0.saturating_sub(stride).max(2);
                    let rx_hi = (cx0 + stride).min(w - 2 - fs);
                    let ry_lo = cy0.saturating_sub(stride).max(y_min);
                    let ry_hi = (cy0 + stride).min(y_max_lim - fs);
                    let mut fy = ry_lo;
                    while fy <= ry_hi {
                        let mut fx = rx_lo;
                        while fx <= rx_hi {
                            if let Some(patch) = extract_patch_24(&enh_integ, w, h, fx, fy, fs) {
                                let p = scan.logit(&patch);
                                if p > fp_best {
                                    fp_best = p;
                                    rx0 = fx;
                                    ry0 = fy;
                                    rs = fs;
                                }
                            }
                            fx += step;
                        }
                        fy += step;
                    }
                }

                if probability(fp_best) < 0.40 {
                    continue;
                }

                // Physical sanity: charger icon is monochrome white-on-matte-black (reject colorful
                // ornaments/lights and ultra-low raw-contrast flat noise).
                let mut chroma_sum = 0.0f32;
                let mut raw_min = 255u8;
                let mut raw_max = 0u8;
                let mut cnt = 0.0f32;
                let p_step = (rs / 12).max(1);
                let mut py = ry0;
                while py < ry0 + rs {
                    let mut px = rx0;
                    while px < rx0 + rs {
                        let idx = py * w + px;
                        let g = raw_gray[idx];
                        raw_min = raw_min.min(g);
                        raw_max = raw_max.max(g);
                        let ri = idx * 3;
                        if ri + 2 < rgb.len() {
                            let r = rgb[ri];
                            let gv = rgb[ri + 1];
                            let b = rgb[ri + 2];
                            chroma_sum += (r.max(gv).max(b) - r.min(gv).min(b)) as f32;
                        }
                        cnt += 1.0;
                        px += p_step;
                    }
                    py += p_step;
                }
                let mean_chroma = chroma_sum / cnt.max(1.0);
                if mean_chroma <= 34.0 && raw_max.saturating_sub(raw_min) >= 8 {
                    if best.map_or(true, |b| fp_best > b.0) {
                        best = Some((fp_best, rx0, ry0, rs));
                    }
                }
            }
        }

        best.map(|(logit, x, y, s)| (probability(logit), x, y, s))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn charger_cnn_roundtrip_and_forward_pass() {
        let model = ChargerCnn {
            c1_w: vec![0.05; C1_OUT * 9],
            c1_b: vec![0.01; C1_OUT],
            c2_w: vec![0.02; C2_OUT * C1_OUT * 9],
            c2_b: vec![0.0; C2_OUT],
            c3_w: vec![0.01; C3_OUT * C2_OUT * 9],
            c3_b: vec![0.0; C3_OUT],
            fc_w: vec![0.05; FC_IN],
            fc_b: -0.5,
            threshold: 0.85,
        };
        assert!(model.is_valid());
        let json = serde_json::to_string(&model).unwrap();
        let loaded: ChargerCnn = serde_json::from_str(&json).unwrap();
        assert!(loaded.is_valid());

        let mut patch = [0.0f32; PATCH_LEN];
        for i in 0..PATCH_LEN {
            patch[i] = if (i % 24) < 12 { 1.0 } else { -1.0 };
        }
        let p = loaded.predict(&patch);
        assert!(p.is_finite() && p >= 0.0 && p <= 1.0);
    }

    #[test]
    fn packed_scan_matches_reference_logits() {
        let mut seed = 37_u32;
        let mut random = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            (seed as f32 / u32::MAX as f32 - 0.5) * 0.52
        };
        let mut weights = |len| (0..len).map(|_| random()).collect();
        let m = ChargerCnn {
            c1_w: weights(C1_OUT * 9),
            c1_b: weights(C1_OUT),
            c2_w: weights(C2_OUT * C1_OUT * 9),
            c2_b: weights(C2_OUT),
            c3_w: weights(C3_OUT * C2_OUT * 9),
            c3_b: weights(C3_OUT),
            fc_w: weights(FC_IN),
            fc_b: -0.17,
            threshold: 0.88,
        };
        let scan = Scanner::new(&m);
        for _ in 0..32 {
            let patch = std::array::from_fn(|_| random() * 10.);
            assert_eq!(scan.logit(&patch), m.forward_logit(&patch).0);
        }
    }
}
