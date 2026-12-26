//! Pure-Rust trainer + automatic hard-negative miner for `vector_brain::charger_cnn::ChargerCnn`.
//! Zero Python/PyTorch/ONNX dependencies — uses the exact same JPEG decode, Zero-DCE low-light curve,
//! and integral-image 24x24 patch extractor as live inference (zero train/serve skew!).

use serde::Deserialize;
use std::path::Path;
use vector_brain::charger_cnn::{
    build_integral, extract_patch_24, ChargerCnn, C1_OUT, C2_OUT, C3_OUT, FC_IN, PATCH_LEN,
    PATCH_SIZE,
};
use vector_brain::vision::{decode_jpeg_320x240, enhance_low_light_curve};

#[derive(Debug, Deserialize)]
pub struct PosBox {
    pub path: String,
    pub x0: usize,
    pub y0: usize,
    pub s: usize,
}

#[derive(Debug, Deserialize)]
pub struct TrainManifest {
    pub positives: Vec<PosBox>,
    pub negatives: Vec<String>,
}

struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed.max(1))
    }
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }
    fn f32(&mut self) -> f32 {
        (self.next_u64() >> 40) as f32 / (1u64 << 24) as f32
    }
    fn range(&mut self, lo: f32, hi: f32) -> f32 {
        lo + (hi - lo) * self.f32()
    }
    fn gauss(&mut self) -> f32 {
        let u1 = self.f32().max(1e-6);
        let u2 = self.f32();
        (-2.0 * u1.ln()).sqrt() * (std::f32::consts::TAU * u2).cos()
    }
    fn usize(&mut self, max_excl: usize) -> usize {
        if max_excl == 0 {
            0
        } else {
            (self.next_u64() as usize) % max_excl
        }
    }
}

fn init_model(rng: &mut Rng) -> ChargerCnn {
    let mut he = |n: usize, fan_in: usize| -> Vec<f32> {
        let std = (2.0 / fan_in as f32).sqrt();
        (0..n).map(|_| rng.gauss() * std).collect()
    };
    ChargerCnn {
        c1_w: he(C1_OUT * 9, 9),
        c1_b: vec![0.0; C1_OUT],
        c2_w: he(C2_OUT * C1_OUT * 9, C1_OUT * 9),
        c2_b: vec![0.0; C2_OUT],
        c3_w: he(C3_OUT * C2_OUT * 9, C2_OUT * 9),
        c3_b: vec![0.0; C3_OUT],
        fc_w: he(FC_IN, FC_IN),
        fc_b: 0.0,
        threshold: 0.88,
    }
}

struct Grads {
    c1_w: Vec<f32>,
    c1_b: Vec<f32>,
    c2_w: Vec<f32>,
    c2_b: Vec<f32>,
    c3_w: Vec<f32>,
    c3_b: Vec<f32>,
    fc_w: Vec<f32>,
    fc_b: f32,
}

impl Grads {
    fn zeros() -> Self {
        Self {
            c1_w: vec![0.0; C1_OUT * 9],
            c1_b: vec![0.0; C1_OUT],
            c2_w: vec![0.0; C2_OUT * C1_OUT * 9],
            c2_b: vec![0.0; C2_OUT],
            c3_w: vec![0.0; C3_OUT * C2_OUT * 9],
            c3_b: vec![0.0; C3_OUT],
            fc_w: vec![0.0; FC_IN],
            fc_b: 0.0,
        }
    }
    fn clear(&mut self) {
        self.c1_w.fill(0.0);
        self.c1_b.fill(0.0);
        self.c2_w.fill(0.0);
        self.c2_b.fill(0.0);
        self.c3_w.fill(0.0);
        self.c3_b.fill(0.0);
        self.fc_w.fill(0.0);
        self.fc_b = 0.0;
    }
}

struct Adam {
    m: Grads,
    v: Grads,
    step: u32,
}

impl Adam {
    fn new() -> Self {
        Self {
            m: Grads::zeros(),
            v: Grads::zeros(),
            step: 0,
        }
    }

    fn apply(&mut self, model: &mut ChargerCnn, g: &Grads, inv_bs: f32, lr: f32, wd: f32) {
        self.step += 1;
        let b1 = 0.9f32;
        let b2 = 0.999f32;
        let c1 = 1.0 - b1.powi(self.step as i32);
        let c2 = 1.0 - b2.powi(self.step as i32);

        let upd = |w: &mut [f32], gw: &[f32], mw: &mut [f32], vw: &mut [f32], decay: f32| {
            for i in 0..w.len() {
                let gi = gw[i] * inv_bs + decay * w[i];
                mw[i] = b1 * mw[i] + (1.0 - b1) * gi;
                vw[i] = b2 * vw[i] + (1.0 - b2) * gi * gi;
                let mh = mw[i] / c1;
                let vh = vw[i] / c2;
                w[i] -= lr * mh / (vh.sqrt() + 1e-8);
            }
        };

        upd(&mut model.c1_w, &g.c1_w, &mut self.m.c1_w, &mut self.v.c1_w, wd);
        upd(&mut model.c1_b, &g.c1_b, &mut self.m.c1_b, &mut self.v.c1_b, 0.0);
        upd(&mut model.c2_w, &g.c2_w, &mut self.m.c2_w, &mut self.v.c2_w, wd);
        upd(&mut model.c2_b, &g.c2_b, &mut self.m.c2_b, &mut self.v.c2_b, 0.0);
        upd(&mut model.c3_w, &g.c3_w, &mut self.m.c3_w, &mut self.v.c3_w, wd);
        upd(&mut model.c3_b, &g.c3_b, &mut self.m.c3_b, &mut self.v.c3_b, 0.0);
        upd(&mut model.fc_w, &g.fc_w, &mut self.m.fc_w, &mut self.v.fc_w, wd);
        let gb = g.fc_b * inv_bs;
        self.m.fc_b = b1 * self.m.fc_b + (1.0 - b1) * gb;
        self.v.fc_b = b2 * self.v.fc_b + (1.0 - b2) * gb * gb;
        model.fc_b -= lr * (self.m.fc_b / c1) / ((self.v.fc_b / c2).sqrt() + 1e-8);
    }
}

/// Forward + backward accumulation for one labeled `24x24` patch; returns BCE loss.
fn forward_backward(
    model: &ChargerCnn,
    patch: &[f32; PATCH_LEN],
    label: f32,
    weight: f32,
    g: &mut Grads,
) -> f32 {
    // Forward
    let mut h1 = [0.0f32; C1_OUT * 12 * 12];
    for oc in 0..C1_OUT {
        let b = model.c1_b[oc];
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
                    let kw = w_off + ky * 3;
                    for kx in 0..3usize {
                        let ix = ix0 + kx as isize;
                        if ix >= 0 && ix < 24 {
                            acc += patch[row + ix as usize] * model.c1_w[kw + kx];
                        }
                    }
                }
                h1[o_off + oy * 12 + ox] = acc.max(0.0);
            }
        }
    }

    let mut h2 = [0.0f32; C2_OUT * 6 * 6];
    for oc in 0..C2_OUT {
        let b = model.c2_b[oc];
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
                        let kw = w_off + ky * 3;
                        for kx in 0..3usize {
                            let ix = ix0 + kx as isize;
                            if ix >= 0 && ix < 12 {
                                acc += h1[row + ix as usize] * model.c2_w[kw + kx];
                            }
                        }
                    }
                }
                h2[o_off + oy * 6 + ox] = acc.max(0.0);
            }
        }
    }

    let mut h3 = [0.0f32; FC_IN];
    for oc in 0..C3_OUT {
        let b = model.c3_b[oc];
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
                        let kw = w_off + ky * 3;
                        for kx in 0..3usize {
                            let ix = ix0 + kx as isize;
                            if ix >= 0 && ix < 6 {
                                acc += h2[row + ix as usize] * model.c3_w[kw + kx];
                            }
                        }
                    }
                }
                h3[o_off + oy * 3 + ox] = acc.max(0.0);
            }
        }
    }

    let mut logit = model.fc_b;
    for i in 0..FC_IN {
        logit += h3[i] * model.fc_w[i];
    }
    let logit_c = logit.clamp(-30.0, 30.0);
    let prob = 1.0 / (1.0 + (-logit_c).exp());
    let loss = weight
        * (-(label * prob.max(1e-7).ln() + (1.0 - label) * (1.0 - prob).max(1e-7).ln()));

    // Backward
    let d_logit = weight * (prob - label);
    g.fc_b += d_logit;
    let mut dh3 = [0.0f32; FC_IN];
    for i in 0..FC_IN {
        g.fc_w[i] += d_logit * h3[i];
        if h3[i] > 0.0 {
            dh3[i] = d_logit * model.fc_w[i];
        }
    }

    let mut dh2 = [0.0f32; C2_OUT * 6 * 6];
    for oc in 0..C3_OUT {
        let o_off = oc * 9;
        for oy in 0..3usize {
            let iy0 = (oy * 2) as isize - 1;
            for ox in 0..3usize {
                let d = dh3[o_off + oy * 3 + ox];
                if d == 0.0 {
                    continue;
                }
                g.c3_b[oc] += d;
                let ix0 = (ox * 2) as isize - 1;
                for ic in 0..C2_OUT {
                    let in_off = ic * 36;
                    let w_off = (oc * C2_OUT + ic) * 9;
                    for ky in 0..3usize {
                        let iy = iy0 + ky as isize;
                        if iy < 0 || iy >= 6 {
                            continue;
                        }
                        let row = in_off + (iy as usize) * 6;
                        let kw = w_off + ky * 3;
                        for kx in 0..3usize {
                            let ix = ix0 + kx as isize;
                            if ix >= 0 && ix < 6 {
                                g.c3_w[kw + kx] += d * h2[row + ix as usize];
                                dh2[row + ix as usize] += d * model.c3_w[kw + kx];
                            }
                        }
                    }
                }
            }
        }
    }
    for i in 0..dh2.len() {
        if h2[i] <= 0.0 {
            dh2[i] = 0.0;
        }
    }

    let mut dh1 = [0.0f32; C1_OUT * 12 * 12];
    for oc in 0..C2_OUT {
        let o_off = oc * 36;
        for oy in 0..6usize {
            let iy0 = (oy * 2) as isize - 1;
            for ox in 0..6usize {
                let d = dh2[o_off + oy * 6 + ox];
                if d == 0.0 {
                    continue;
                }
                g.c2_b[oc] += d;
                let ix0 = (ox * 2) as isize - 1;
                for ic in 0..C1_OUT {
                    let in_off = ic * 144;
                    let w_off = (oc * C1_OUT + ic) * 9;
                    for ky in 0..3usize {
                        let iy = iy0 + ky as isize;
                        if iy < 0 || iy >= 12 {
                            continue;
                        }
                        let row = in_off + (iy as usize) * 12;
                        let kw = w_off + ky * 3;
                        for kx in 0..3usize {
                            let ix = ix0 + kx as isize;
                            if ix >= 0 && ix < 12 {
                                g.c2_w[kw + kx] += d * h1[row + ix as usize];
                                dh1[row + ix as usize] += d * model.c2_w[kw + kx];
                            }
                        }
                    }
                }
            }
        }
    }
    for i in 0..dh1.len() {
        if h1[i] <= 0.0 {
            dh1[i] = 0.0;
        }
    }

    for oc in 0..C1_OUT {
        let o_off = oc * 144;
        let w_off = oc * 9;
        for oy in 0..12usize {
            let iy0 = (oy * 2) as isize - 1;
            for ox in 0..12usize {
                let d = dh1[o_off + oy * 12 + ox];
                if d == 0.0 {
                    continue;
                }
                g.c1_b[oc] += d;
                let ix0 = (ox * 2) as isize - 1;
                for ky in 0..3usize {
                    let iy = iy0 + ky as isize;
                    if iy < 0 || iy >= 24 {
                        continue;
                    }
                    let row = (iy as usize) * 24;
                    let kw = w_off + ky * 3;
                    for kx in 0..3usize {
                        let ix = ix0 + kx as isize;
                        if ix >= 0 && ix < 24 {
                            g.c1_w[kw + kx] += d * patch[row + ix as usize];
                        }
                    }
                }
            }
        }
    }

    loss
}

/// Normalize any raw 24x24 float patch with optional noise, blur, and lighting jitter.
fn augment_patch(src: &[f32; PATCH_LEN], rng: &mut Rng) -> [f32; PATCH_LEN] {
    let mut p = *src;
    // Optional gentle 3-tap horizontal motion blur (30% chance)
    if rng.f32() < 0.30 {
        let mut tmp = p;
        for y in 0..PATCH_SIZE {
            for x in 1..(PATCH_SIZE - 1) {
                let i = y * PATCH_SIZE + x;
                tmp[i] = 0.25 * p[i - 1] + 0.50 * p[i] + 0.25 * p[i + 1];
            }
        }
        p = tmp;
    }
    // Random CMOS ISO read noise + slight contrast/gamma warp
    let noise_std = rng.range(0.0, 0.35);
    let gamma = rng.range(0.75, 1.35);
    for v in &mut p {
        let x = (*v).clamp(-3.5, 3.5);
        let warped = if x >= 0.0 { x.powf(gamma) } else { -(-x).powf(gamma) };
        *v = warped + rng.gauss() * noise_std;
    }
    let mean = p.iter().sum::<f32>() / PATCH_LEN as f32;
    let var = (p.iter().map(|v| (v - mean).powi(2)).sum::<f32>() / PATCH_LEN as f32).max(1e-4);
    let inv = 1.0 / var.sqrt();
    for v in &mut p {
        *v = (*v - mean) * inv;
    }
    p
}

/// Render a synthetic Vector 2.0 charger icon (either real rounded square + house or sim hollow square)
/// with realistic shift, scale, blur, and noise so the CNN generalizes across distances & `vector-sim`!
fn synthetic_charger_patch(rng: &mut Rng, sim_style: bool) -> [f32; PATCH_LEN] {
    let mut g = [0.0f32; PATCH_LEN];
    let bg = rng.range(8.0, 35.0);
    let fg = bg + rng.range(18.0, 140.0);
    let sx = rng.range(-1.3, 1.3);
    let sy = rng.range(-1.3, 1.3);
    let sc = rng.range(0.88, 1.12);
    let noise = rng.range(0.5, 8.0);

    for y in 0..PATCH_SIZE {
        for x in 0..PATCH_SIZE {
            // Map to normalized [-1..+1] icon coordinates
            let u = ((x as f32 + 0.5 - 12.0 - sx) / (10.5 * sc)).abs();
            let v = (y as f32 + 0.5 - 12.0 - sy) / (10.5 * sc);
            let va = v.abs();
            let on_white = if sim_style {
                // Hollow square / chevron icon matching `vector-sim`
                let in_outer = u <= 0.72 && va <= 0.72;
                let in_hole = u <= 0.34 && va <= 0.34;
                in_outer && !in_hole
            } else {
                // Real Vector 2.0 dock: outer rounded square border + centered house with dark battery core!
                let border = (u <= 0.86 && va <= 0.86) && !(u <= 0.66 && va <= 0.66);
                let roof = v >= -0.45 && v <= -0.02 && u <= (v + 0.48) * 1.15;
                let walls = v >= -0.02 && v <= 0.46 && u <= 0.42;
                let core = v >= 0.02 && v <= 0.44 && u <= 0.16;
                border || ((roof || walls) && !core)
            };
            let val = (if on_white { fg } else { bg }) + rng.gauss() * noise;
            g[y * PATCH_SIZE + x] = val;
        }
    }
    let mean = g.iter().sum::<f32>() / PATCH_LEN as f32;
    let var = (g.iter().map(|v| (v - mean).powi(2)).sum::<f32>() / PATCH_LEN as f32).max(1e-4);
    let inv = 1.0 / var.sqrt();
    for v in &mut g {
        *v = (*v - mean) * inv;
    }
    g
}

fn iou(ax: usize, ay: usize, asz: usize, bx: usize, by: usize, bsz: usize) -> f32 {
    let x0 = ax.max(bx);
    let y0 = ay.max(by);
    let x1 = (ax + asz).min(bx + bsz);
    let y1 = (ay + asz).min(by + bsz);
    if x1 <= x0 || y1 <= y0 {
        return 0.0;
    }
    let inter = ((x1 - x0) * (y1 - y0)) as f32;
    let union = (asz * asz + bsz * bsz) as f32 - inter;
    inter / union.max(1.0)
}

pub fn run_train_cnn(manifest_path: &str, out_path: &str) {
    let txt = std::fs::read_to_string(manifest_path).expect("read train manifest");
    let manifest: TrainManifest = serde_json::from_str(&txt).expect("parse train manifest");
    let mut rng = Rng::new(20261226);

    struct LoadedFrame {
        path: String,
        rgb: Vec<u8>,
        raw: Vec<u8>,
        enh: Vec<u8>,
        integ: Vec<u32>,
    }

    let load_frame = |path: &str| -> Option<LoadedFrame> {
        let bytes = std::fs::read(path).ok()?;
        let (rgb, raw) = decode_jpeg_320x240(&bytes)?;
        let enh = enhance_low_light_curve(&raw, 320, 240);
        let integ = build_integral(&enh, 320, 240);
        Some(LoadedFrame {
            path: path.to_string(),
            rgb,
            raw,
            enh,
            integ,
        })
    };

    let mut pos_frames: Vec<(LoadedFrame, PosBox)> = Vec::new();
    for pb in manifest.positives {
        if let Some(f) = load_frame(&pb.path) {
            pos_frames.push((f, pb));
        } else {
            eprintln!("WARN: skipping unreadable positive {}", pb.path);
        }
    }
    let mut neg_frames: Vec<LoadedFrame> = Vec::new();
    for np in manifest.negatives {
        if let Some(f) = load_frame(&np) {
            neg_frames.push(f);
        } else {
            eprintln!("WARN: skipping unreadable negative {}", np);
        }
    }
    println!(
        "[train_cnn] Loaded {} positive frames, {} negative frames",
        pos_frames.len(),
        neg_frames.len()
    );

    let mut samples: Vec<([f32; PATCH_LEN], f32, f32)> = Vec::new();

    // 1. Real positive crops (240 augmented crops per real labeled charger frame!)
    for (f, pb) in &pos_frames {
        for _ in 0..240 {
            let ds = rng.range(-0.12, 0.12);
            let s = ((pb.s as f32) * (1.0 + ds)).round().clamp(14.0, 140.0) as usize;
            let dx = rng.range(-0.09, 0.09) * pb.s as f32;
            let dy = rng.range(-0.09, 0.09) * pb.s as f32;
            let x0 = ((pb.x0 as f32 + dx).round().max(0.0) as usize).min(320 - s);
            let y0 = ((pb.y0 as f32 + dy).round().max(0.0) as usize).min(240 - s);
            if let Some(p) = extract_patch_24(&f.integ, 320, 240, x0, y0, s) {
                samples.push((augment_patch(&p, &mut rng), 1.0, 1.3));
            }
        }
        // Off-center / wrong-scale negative crops from positive frames (tight localization!)
        for _ in 0..160 {
            let s = rng.range(16.0, 128.0) as usize;
            let x0 = rng.usize(320 - s);
            let y0 = rng.usize(240 - s);
            if iou(x0, y0, s, pb.x0, pb.y0, pb.s) < 0.22 {
                if let Some(p) = extract_patch_24(&f.integ, 320, 240, x0, y0, s) {
                    samples.push((p, 0.0, 1.0));
                }
            }
        }
    }

    // 2. Synthetic positive crops (both real Vector 2.0 icon & vector-sim hollow square)
    for _ in 0..400 {
        samples.push((synthetic_charger_patch(&mut rng, false), 1.0, 1.1));
    }
    for _ in 0..400 {
        samples.push((synthetic_charger_patch(&mut rng, true), 1.0, 1.1));
    }

    // 3. Real negative crops across ALL living-room / sunlit-window / Christmas-tree / wicker frames
    for f in &neg_frames {
        let mut added = 0;
        let mut tries = 0;
        while added < 130 && tries < 400 {
            tries += 1;
            let s = [16usize, 22, 28, 36, 48, 64, 84, 108, 124][rng.usize(9)];
            let x0 = rng.usize(320 - s);
            let y0 = 36 + rng.usize(240 - 36 - s);
            if let Some(p) = extract_patch_24(&f.integ, 320, 240, x0, y0, s) {
                samples.push((p, 0.0, 1.0));
                added += 1;
            }
        }
    }

    // 4. Synthetic hard negatives (solid bulbs, bright window bars, open-top U-frames)
    for _ in 0..400 {
        let mut g = [0.0f32; PATCH_LEN];
        let kind = rng.usize(3);
        let bg = rng.range(10.0, 40.0);
        let fg = bg + rng.range(40.0, 180.0);
        for y in 0..PATCH_SIZE {
            for x in 0..PATCH_SIZE {
                let u = (x as f32 - 11.5) / 11.5;
                let v = (y as f32 - 11.5) / 11.5;
                let lit = match kind {
                    0 => u * u + v * v < rng.range(0.12, 0.45), // solid glowing bulb
                    1 => u.abs() < 0.35 || v.abs() < 0.25,       // bright window cross/bar
                    _ => v > 0.35 || u.abs() > 0.68,             // open-top U-frame
                };
                g[y * PATCH_SIZE + x] = (if lit { fg } else { bg }) + rng.gauss() * 4.0;
            }
        }
        let mean = g.iter().sum::<f32>() / PATCH_LEN as f32;
        let var = (g.iter().map(|v| (v - mean).powi(2)).sum::<f32>() / PATCH_LEN as f32).max(1e-4);
        let inv = 1.0 / var.sqrt();
        for v in &mut g {
            *v = (*v - mean) * inv;
        }
        samples.push((g, 0.0, 1.2));
    }

    let pos_cnt = samples.iter().filter(|s| s.1 > 0.5).count();
    let neg_cnt = samples.len() - pos_cnt;
    println!(
        "[train_cnn] Round 1 dataset: {} samples ({} pos, {} neg)",
        samples.len(),
        pos_cnt,
        neg_cnt
    );

    let mut model = init_model(&mut rng);
    let mut adam = Adam::new();
    let mut grads = Grads::zeros();
    let mut order: Vec<usize> = (0..samples.len()).collect();

    let run_epochs = |model: &mut ChargerCnn,
                      adam: &mut Adam,
                      grads: &mut Grads,
                      samples: &[([f32; PATCH_LEN], f32, f32)],
                      order: &mut Vec<usize>,
                      rng: &mut Rng,
                      epochs: usize,
                      lr: f32| {
        order.clear();
        order.extend(0..samples.len());
        let bs = 32usize;
        for ep in 1..=epochs {
            // Fisher-Yates shuffle
            for i in (1..order.len()).rev() {
                let j = rng.usize(i + 1);
                order.swap(i, j);
            }
            let mut loss_sum = 0.0f32;
            let mut chunk_start = 0;
            while chunk_start < order.len() {
                let chunk_end = (chunk_start + bs).min(order.len());
                grads.clear();
                for &idx in &order[chunk_start..chunk_end] {
                    let (ref p, y, w) = samples[idx];
                    loss_sum += forward_backward(model, p, y, w, grads);
                }
                let inv_bs = 1.0 / (chunk_end - chunk_start) as f32;
                adam.apply(model, grads, inv_bs, lr, 1.5e-4);
                chunk_start = chunk_end;
            }
            if ep == 1 || ep % 6 == 0 || ep == epochs {
                println!(
                    "  epoch {:2}/{:2}: avg_loss={:.4}",
                    ep,
                    epochs,
                    loss_sum / samples.len() as f32
                );
            }
        }
    };

    println!("=== Round 1 training (24 epochs) ===");
    run_epochs(&mut model, &mut adam, &mut grads, &samples, &mut order, &mut rng, 24, 2.5e-3);

    // Round 2 & Round 3 Automatic Hard-Negative Mining on ALL real negative frames!
    for round in 2..=3 {
        let mut mined = 0usize;
        let scales = [16usize, 21, 28, 36, 48, 64, 84, 108, 128];
        for f in &neg_frames {
            for &s in &scales {
                let stride = (s / 4).max(4);
                let mut y0 = 40usize;
                while y0 + s <= 232 {
                    let mut x0 = 2usize;
                    while x0 + s <= 318 {
                        if let Some(patch) = extract_patch_24(&f.integ, 320, 240, x0, y0, s) {
                            let p = model.predict(&patch);
                            if p > 0.25 {
                                samples.push((patch, 0.0, 2.0));
                                samples.push((augment_patch(&patch, &mut rng), 0.0, 1.5));
                                mined += 1;
                            }
                        }
                        x0 += stride;
                    }
                    y0 += stride;
                }
            }
            if let Some((prob, rx0, ry0, rs)) = model.find_best_box(&f.rgb, &f.raw, &f.enh, 320, 240) {
                if prob > 0.15 {
                    if let Some(patch) = extract_patch_24(&f.integ, 320, 240, rx0, ry0, rs) {
                        for _ in 0..4 {
                            samples.push((augment_patch(&patch, &mut rng), 0.0, 2.5));
                        }
                        mined += 1;
                    }
                }
            }
        }
        println!(
            "=== Round {} Hard-Negative Mining: harvested {} real hard negatives (total samples={}) ===",
            round,
            mined,
            samples.len()
        );
        if mined == 0 {
            break;
        }
        run_epochs(
            &mut model,
            &mut adam,
            &mut grads,
            &samples,
            &mut order,
            &mut rng,
            12,
            if round == 2 { 1.2e-3 } else { 6e-4 },
        );
    }

    // Calibrate clean threshold & print full audit over ALL real positive and negative frames!
    model.threshold = 0.88;
    println!("=== Audit on REAL POSITIVE frames ===");
    let mut pos_hits = 0usize;
    for (f, pb) in &pos_frames {
        let best = model.find_best_box(&f.rgb, &f.raw, &f.enh, 320, 240);
        let (det, cx, sz, dist) = model.detect_in_frame(&f.rgb, &f.raw, &f.enh, 320, 240);
        let true_cx = ((pb.x0 as f32 + pb.s as f32 * 0.5) / 320.0) * 2.0 - 1.0;
        if det && (cx - true_cx).abs() < 0.18 {
            pos_hits += 1;
        }
        println!(
            "  POS {}: det={} prob={:.3} cx={:+.3} (true {:+.3}) sz={:.3} dist={:.0}mm",
            Path::new(&f.path).file_name().unwrap().to_string_lossy(),
            det,
            best.map(|b| b.0).unwrap_or(0.0),
            cx,
            true_cx,
            sz,
            dist
        );
    }

    println!("=== Audit on REAL NEGATIVE frames ===");
    let mut neg_fps = 0usize;
    let mut max_neg_prob = 0.0f32;
    for f in &neg_frames {
        let best = model.find_best_box(&f.rgb, &f.raw, &f.enh, 320, 240);
        let prob = best.map(|b| b.0).unwrap_or(0.0);
        max_neg_prob = max_neg_prob.max(prob);
        let (det, cx, _, _) = model.detect_in_frame(&f.rgb, &f.raw, &f.enh, 320, 240);
        if det {
            neg_fps += 1;
            println!(
                "  NEG FP {}: prob={:.3} cx={:+.3}",
                Path::new(&f.path).file_name().unwrap().to_string_lossy(),
                prob,
                cx
            );
        }
    }
    println!(
        "=== SUMMARY: POS {}/{} | NEG FPs {}/{} (max_neg_prob={:.3}, thresh={:.2}) ===",
        pos_hits,
        pos_frames.len(),
        neg_fps,
        neg_frames.len(),
        max_neg_prob,
        model.threshold
    );

    model.save(Path::new(out_path)).expect("save charger_cnn.json");
    println!("Saved trained ChargerCnn -> {}", out_path);
}
