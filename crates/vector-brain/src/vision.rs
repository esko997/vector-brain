use crate::state::DetectedTagUi;
use image::DynamicImage;
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

mod capture;
pub use capture::CaptureHistory;
mod contrast;
mod resample;
mod tag;

/// Row-major white cells, top left first, from the published 10×10
/// tag36h11 images with both borders removed (IDs 0..=15).
/// https://github.com/AprilRobotics/apriltag-imgs/tree/master/tag36h11
/// AprilTag 3 family words use bit coordinates, not row-major order.
pub const TAG36H11_CODES: [u64; 16] = [
    0xd5d628584, 0xd97f18b49, 0xdd280910e, 0xe479e9c98,
    0xebcbca822, 0xf31dab3ac, 0x056a5d085, 0x10652e1d4,
    0x22b1dfead, 0x265ad0472, 0x34fe91b86, 0x3ff962cd5,
    0x43a25329a, 0x474b4385f, 0x4e9d243e9, 0x5246149ae,
];

/// Approximate horizontal & vertical FOV of Vector 2.0 2MP camera.
pub const CAM_HFOV_RAD: f32 = 1.95; // ~112 deg
pub const CAM_VFOV_RAD: f32 = 1.46; // ~84 deg
/// Camera height above floor (mm) when head is roughly level.
const CAM_HEIGHT_MM: f32 = 38.0;
/// Physical printed outer black border width of optional baseboard AprilTag (mm).
const TAG_PHYSICAL_MM: f32 = 48.0;

pub const FP_W: usize = 16;
pub const FP_H: usize = 12;

/// Compact, illumination-normalized tag-free visual place descriptor (~208 bytes).
/// Zero stickers required: matches natural room scenery (chair legs, cabinets, rugs, doorways)
/// and estimates yaw offset via horizontal column shifts!
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VisualFingerprint {
    /// 16x12 zero-mean unit-variance normalized grayscale cells, quantized to i8 (-127..127)
    pub patch: Vec<i8>,
    /// 12-bin normalized RGB chroma signature (4 bins per R, G, B)
    pub color_hist: [u8; 12],
}

impl VisualFingerprint {
    pub fn extract(rgb: &[u8], w: usize, h: usize, gray: &[u8]) -> Self {
        // Compute 16x12 area-averaged cells (ignoring very bottom 12% treads/floor glare)
        let eff_h = (h * 88) / 100;
        let mut raw = [0.0f32; FP_W * FP_H];
        let mut sum = 0.0f32;

        for gy in 0..FP_H {
            let y0 = (gy * eff_h) / FP_H;
            let y1 = (((gy + 1) * eff_h) / FP_H).max(y0 + 1).min(h);
            for gx in 0..FP_W {
                let x0 = (gx * w) / FP_W;
                let x1 = (((gx + 1) * w) / FP_W).max(x0 + 1).min(w);
                let mut acc = 0u32;
                let mut cnt = 0u32;
                for y in y0..y1 {
                    for x in x0..x1 {
                        acc += gray[y * w + x] as u32;
                        cnt += 1;
                    }
                }
                let m = acc as f32 / cnt.max(1) as f32;
                raw[gy * FP_W + gx] = m;
                sum += m;
            }
        }

        let mean = sum / (FP_W * FP_H) as f32;
        let mut var = 0.0f32;
        for v in &mut raw {
            *v -= mean;
            var += *v * *v;
        }
        let std_dev = (var / (FP_W * FP_H) as f32).sqrt();
        // Require real visual contrast (std_dev >= 6.0 gray levels on [0..255]) so pitch-black
        // dark frames with sensor grain/vignetting NEVER normalize up into false visual_memory locks!
        let inv_std = if std_dev >= 6.0 {
            1.0 / std_dev
        } else {
            0.0
        };

        let mut patch = Vec::with_capacity(FP_W * FP_H);
        for &v in &raw {
            patch.push((v * inv_std * 42.0).clamp(-127.0, 127.0).round() as i8);
        }

        // Coarse 12-bin RGB histogram (subsampled 4x4 for speed)
        let mut bins = [0u32; 12];
        let mut total = 0u32;
        for y in (0..eff_h).step_by(4) {
            for x in (0..w).step_by(4) {
                let i = (y * w + x) * 3;
                if i + 2 < rgb.len() {
                    bins[(rgb[i] as usize) >> 6] += 1;
                    bins[4 + ((rgb[i + 1] as usize) >> 6)] += 1;
                    bins[8 + ((rgb[i + 2] as usize) >> 6)] += 1;
                    total += 1;
                }
            }
        }
        let mut color_hist = [0u8; 12];
        let denom = total.max(1) as f32;
        for k in 0..12 {
            color_hist[k] = ((bins[k] as f32 / denom) * 255.0).clamp(0.0, 255.0) as u8;
        }

        Self { patch, color_hist }
    }

    /// Compare two fingerprints across horizontal shifts `shift ∈ -4..=4` columns (~±28° FOV).
    /// Returns `(best_similarity [0..1], yaw_offset_rad)` where positive `yaw_offset_rad` means
    /// `self` is turned slightly CCW (left) relative to `other`.
    pub fn similarity_with_yaw(&self, other: &Self) -> (f32, f32) {
        if self.patch.len() != FP_W * FP_H || other.patch.len() != FP_W * FP_H {
            return (0.0, 0.0);
        }

        // Color histogram similarity (Bhattacharyya-like overlap, guards against false structural matches)
        let mut col_dot = 0.0f32;
        let mut col_na = 0.0f32;
        let mut col_nb = 0.0f32;
        for k in 0..12 {
            let a = self.color_hist[k] as f32;
            let b = other.color_hist[k] as f32;
            col_dot += a * b;
            col_na += a * a;
            col_nb += b * b;
        }
        let col_sim = if col_na > 1.0 && col_nb > 1.0 {
            col_dot / (col_na.sqrt() * col_nb.sqrt())
        } else {
            0.5
        };

        let mut best_sim = -1.0f32;
        let mut best_shift = 0isize;

        for shift in -4isize..=4isize {
            let mut dot = 0.0f32;
            let mut na = 0.0f32;
            let mut nb = 0.0f32;
            for r in 0..FP_H {
                for c in 0..FP_W {
                    let oc = c as isize + shift;
                    if oc < 0 || oc >= FP_W as isize {
                        continue;
                    }
                    let a = self.patch[r * FP_W + c] as f32;
                    let b = other.patch[r * FP_W + oc as usize] as f32;
                    dot += a * b;
                    na += a * a;
                    nb += b * b;
                }
            }
            if na > 100.0 && nb > 100.0 {
                let patch_sim = dot / (na.sqrt() * nb.sqrt());
                // Blend 82% spatial structure + 18% color consistency
                let combined = 0.82 * patch_sim + 0.18 * col_sim;
                if combined > best_sim {
                    best_sim = combined;
                    best_shift = shift;
                }
            }
        }

        // Each column shift is CAM_HFOV_RAD / FP_W radians
        let yaw_offset = -(best_shift as f32) * (CAM_HFOV_RAD / FP_W as f32);
        (best_sim.clamp(0.0, 1.0), yaw_offset)
    }

    /// Approximate horizontal centering offset `cx_norm` (-1 left .. +1 right) when matching a target
    /// template (e.g. a saved charger snapshot).
    pub fn match_target_cx(&self, template: &Self) -> (f32, f32) {
        let (sim, yaw_off) = self.similarity_with_yaw(template);
        let cx_norm = (yaw_off / (CAM_HFOV_RAD * 0.5)).clamp(-1.0, 1.0);
        (sim, cx_norm)
    }
}

#[derive(Debug, Clone)]
pub struct VisionResult {
    pub charger_detected: bool,
    pub charger_cx_norm: f32,
    pub charger_size_norm: f32,
    pub charger_dist_mm: f32,
    pub charger_source: &'static str,
    /// Drift-free 4-corner 3D pose of Vector relative to the charger backplate's own coordinate frame.
    pub charger_pose_3d: Option<crate::charger_pose::ChargerPose3D>,
    pub tray: Option<crate::tray_stripe::StripeEstimate>,
    pub tags: Vec<DetectedTag>,
    pub fingerprint: VisualFingerprint,
    /// 16-column wide-FOV monocular floor-obstacle range estimates (mm, measured along each column's
    /// bearing, not forward depth) across [-HFOV/2..+HFOV/2]
    pub obstacle_rays_mm: [Option<f32>; 16],
    /// Compact 40x30 downsampled grayscale thumbnail for `< 0.05 ms` optical-flow wheel-slip detection.
    pub flow_thumb: [u8; 40 * 30],
}

/// Lightweight 40x30 optical-flow & scene-motion tracker for detecting silent wheel slip
/// (e.g. a rubber tread hooked on a black table leg or spinning on a shaggy rug while encoders
/// still increment!).
#[derive(Debug, Clone, Default)]
pub struct OpticalFlowTracker {
    prev: Option<[u8; 40 * 30]>,
}

impl OpticalFlowTracker {
    /// Extract a 40x30 area-averaged grayscale thumbnail from a `w x h` gray image.
    pub fn extract_thumb(gray: &[u8], w: usize, h: usize) -> [u8; 40 * 30] {
        let mut out = [0u8; 40 * 30];
        if w < 40 || h < 30 || gray.len() < w * h {
            return out;
        }
        for ty in 0..30 {
            let y0 = (ty * h) / 30;
            let y1 = (((ty + 1) * h) / 30).max(y0 + 1).min(h);
            for tx in 0..40 {
                let x0 = (tx * w) / 40;
                let x1 = (((tx + 1) * w) / 40).max(x0 + 1).min(w);
                let mut s = 0u32;
                let mut n = 0u32;
                for y in y0..y1 {
                    let row = y * w;
                    for x in x0..x1 {
                        s += gray[row + x] as u32;
                        n += 1;
                    }
                }
                out[ty * 40 + tx] = (s / n.max(1)) as u8;
            }
        }
        out
    }

    /// Update with the latest 40x30 thumbnail. Returns `(mean_abs_diff, best_dx_cells)` where
    /// low `mean_abs_diff` (`< 3.5`) during active wheel commands indicates physical wheel slip!
    pub fn update(&mut self, thumb: &[u8; 40 * 30]) -> Option<(f32, i32)> {
        let prev = match self.prev {
            Some(p) => p,
            None => {
                self.prev = Some(*thumb);
                return None;
            }
        };
        self.prev = Some(*thumb);

        // Zero-shift scene difference across the central 36x24 region
        let mut diff_sum = 0u32;
        let mut cnt = 0u32;
        for y in 3..27 {
            let row = y * 40;
            for x in 2..38 {
                diff_sum += (thumb[row + x] as i32 - prev[row + x] as i32).unsigned_abs();
                cnt += 1;
            }
        }
        let zero_diff = diff_sum as f32 / cnt.max(1) as f32;

        // Coarse horizontal shift search dx in [-5..=5] cells (~±14 deg/frame)
        let mut best_dx = 0i32;
        let mut best_sad = u32::MAX;
        for dx in -5i32..=5 {
            let mut sad = 0u32;
            for y in 4..26 {
                let row = y * 40;
                for x in 5..35 {
                    let px = (x as i32 + dx) as usize;
                    sad += (thumb[row + x] as i32 - prev[row + px] as i32).unsigned_abs();
                }
            }
            if sad < best_sad {
                best_sad = sad;
                best_dx = dx;
            }
        }
        Some((zero_diff, best_dx))
    }

    pub fn reset(&mut self) {
        self.prev = None;
    }
}

/// Wheel-slip detector shared by live `autonomy.rs` and `vector-sim`. It reports a slip when a
/// lit, textured 40x30 thumbnail stays unchanged (`mean_abs_diff < 1.35`) for 1.2 s while the
/// treads advance between every pair of frames in that period, 18 summed ticks or more in all.
///
/// A frame pair with no tread advance clears the timer. Without that rule, a stationary wait
/// used up the 1.2 s and the first ticks of the next move reported a slip, and short ramp pulses
/// separated by still frames reported one whenever two pulses in a row changed the image by less
/// than sensor noise. The detector therefore does not cover pulsed motion. The ramp crossing
/// checks each pulse with the encoders, the tilt and the heading instead.
#[derive(Debug, Default)]
pub struct VisualSlipDetector {
    flow: OpticalFlowTracker,
    slip_since_ms: Option<u64>,
    anchor_enc: Option<[i32; 2]>,
    last_enc: Option<[i32; 2]>,
    pub last_flow_diff: f32,
    pub slipping: bool,
}

impl VisualSlipDetector {
    /// Smallest summed tread advance between two frames that counts as driving.
    const MIN_FRAME_TICKS: i32 = 4;

    pub fn reset(&mut self) {
        self.flow.reset();
        self.slip_since_ms = None;
        self.anchor_enc = None;
        self.last_enc = None;
        self.last_flow_diff = 0.0;
        self.slipping = false;
    }

    pub fn update(
        &mut self,
        now_ms: u64,
        thumb: &[u8; 40 * 30],
        cam_luma: f32,
        encoders: [i32; 2],
        wheels_commanded: bool,
    ) -> bool {
        let advanced = self.last_enc.replace(encoders).is_some_and(|last| {
            (encoders[0] - last[0]).abs() + (encoders[1] - last[1]).abs() >= Self::MIN_FRAME_TICKS
        });
        let diff = match self.flow.update(thumb) {
            Some((d, _)) => d,
            None => {
                self.slipping = false;
                return false;
            }
        };
        self.last_flow_diff = diff;

        // Flat walls and floors change little even in normal motion, so require visible
        // structure (edge energy of 7.5 or more) before treating an unchanged image as evidence.
        let mut edge_sum = 0u32;
        let mut edge_n = 0u32;
        for y in 3..27 {
            let row = y * 40;
            for x in 2..38 {
                let v = thumb[row + x] as i32;
                let vx = thumb[row + x - 1] as i32;
                let vy = thumb[row - 40 + x] as i32;
                edge_sum += (v - vx).unsigned_abs() + (v - vy).unsigned_abs();
                edge_n += 1;
            }
        }
        let edge_energy = edge_sum as f32 / edge_n.max(1) as f32;

        // No evidence in darkness, on flat views, without a drive command, or between two
        // frames with no tread advance.
        if !wheels_commanded || !advanced || cam_luma < 14.0 || edge_energy < 7.5 {
            self.slip_since_ms = None;
            self.anchor_enc = None;
            self.slipping = false;
            return false;
        }

        if diff >= 1.35 {
            // The scene moved. Restart the timer from here.
            self.slip_since_ms = None;
            self.anchor_enc = Some(encoders);
            self.slipping = false;
            return false;
        }

        let since = *self.slip_since_ms.get_or_insert(now_ms);
        let anchor = *self.anchor_enc.get_or_insert(encoders);
        let enc_delta = (encoders[0] - anchor[0]).abs() + (encoders[1] - anchor[1]).abs();
        self.slipping = enc_delta >= 18 && now_ms.saturating_sub(since) >= 1200;
        self.slipping
    }
}

/// Returns the closest center-cone floor obstacle distance (mm) when `>= 3` of the 6 center
/// columns (`5..11`) detect an obstacle/rug closer than `max_mm`, rejecting single-column glare.
pub fn center_floor_blocked_mm(rays: &[Option<f32>; 16], max_mm: f32) -> Option<f32> {
    let mut hits = 0usize;
    let mut best = f32::INFINITY;
    for r in &rays[5..11] {
        if let Some(d) = *r {
            if d < max_mm {
                hits += 1;
                if d < best {
                    best = d;
                }
            }
        }
    }
    if hits >= 3 && best.is_finite() {
        Some(best)
    } else {
        None
    }
}

#[derive(Debug, Clone)]
pub struct DetectedTag {
    pub id: u16,
    pub corners_px: [(f32, f32); 4],
    pub bit_errors: u32,
    /// Contrast recovery was needed to read ID 0 or verify its factory plaque.
    pub contrast_recovered: bool,
    /// Distinct exposures contributing to this detection.
    pub exposures: u8,
    pub paired: bool,
    pub quad: [(f32, f32); 4],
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
            bit_errors: self.bit_errors,
            contrast_recovered: self.contrast_recovered,
            exposures: self.exposures,
            paired: self.paired,
            quad: Some(self.quad),
            cx_norm: self.cx_norm,
            cy_norm: self.cy_norm,
            dist_mm: self.dist_mm,
        }
    }
}

/// Result of the native-resolution fallback, independent of the
/// downscaled burst depth. For diagnostics only, never an extra vote.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum PrintRead {
    #[default]
    Skipped,
    FirstMiss,
    PairMiss,
    Single,
    Pair,
}

/// Up to four stationary, downsampled views. A marked search can
/// additionally keep one undecoded native image for a second look.
#[derive(Debug, Default)]
pub struct FrameStacker {
    buf: VecDeque<(Vec<u8>, Vec<u8>)>,
    last_stamp: Option<vector_proto::camera_stamp::CameraStamp>,
    print_frame: Option<resample::PrintFrame>,
    depth: usize,
    print_read: PrintRead,
    w: usize,
    h: usize,
}

impl FrameStacker {
    /// Check the interval when the pixels were exposed. An offline
    /// stationary replay supplies this guarantee by construction.
    /// Apply the same motion veto to adjacent frames of the ordinary
    /// 320 px stack and to the single saved native exposure. A legacy
    /// unclocked stream still gets single-image checks. Return whether
    /// a native image was discarded, for simulator diagnostics.
    pub fn check_exposures(
        &mut self,
        history: &CaptureHistory,
        stamp: Option<vector_proto::camera_stamp::CameraStamp>,
    ) -> bool {
        let eligible = self.last_stamp.zip(stamp).is_some_and(|(prev, now)| {
            let step = now.frame_id.wrapping_sub(prev.frame_id);
            (1..=i32::MAX as u32).contains(&step)
                && now.sensor_timestamp > prev.sensor_timestamp
                && history.permits(prev.acquired_ms, now.acquired_ms)
        });
        if !eligible {
            self.buf.clear();
            // Keep last_stamp for duplicate suppression in begin_exposure.
            return self.print_frame.take().is_some();
        }
        false
    }

    pub fn print_read(&self) -> PrintRead { self.print_read }

    pub fn push_and_stack(
        &mut self,
        rgb: Vec<u8>,
        gray: Vec<u8>,
        w: usize,
        h: usize,
        stationary: bool,
    ) -> (Vec<u8>, Vec<u8>, usize) {
        if !stationary {
            self.buf.clear();
            return (rgb, gray, 1);
        }
        if self.w != w || self.h != h {
            self.buf.clear();
            self.w = w;
            self.h = h;
        }
        if self.buf.len() >= 4 {
            self.buf.pop_front();
        }
        self.buf.push_back((rgb, gray));
        let n = self.buf.len();
        if n == 1 {
            let (r, g) = &self.buf[0];
            return (r.clone(), g.clone(), 1);
        }
        let n_u32 = n as u32;
        let mut out_rgb = vec![0u8; w * h * 3];
        let mut out_gray = vec![0u8; w * h];
        for i in 0..(w * h * 3) {
            let mut s = 0u32;
            for (r, _) in &self.buf {
                s += r[i] as u32;
            }
            out_rgb[i] = (s / n_u32) as u8;
        }
        for i in 0..(w * h) {
            let mut s = 0u32;
            for (_, g) in &self.buf {
                s += g[i] as u32;
            }
            out_gray[i] = (s / n_u32) as u8;
        }
        (out_rgb, out_gray, n)
    }

    pub fn clear(&mut self) {
        self.buf.clear();
        self.last_stamp = None;
        self.print_frame = None;
        self.depth = 0;
        self.print_read = PrintRead::Skipped;
    }

    /// Depth of the most recently analyzed image, even for a consumed burst.
    pub fn depth(&self) -> usize { self.depth }

    fn begin_exposure(&mut self, stamp: Option<vector_proto::camera_stamp::CameraStamp>) -> bool {
        if let (Some(prev), Some(cur)) = (self.last_stamp, stamp) {
            if cur.frame_id == prev.frame_id && cur.sensor_timestamp == prev.sensor_timestamp {
                return false;
            }
            if cur.acquired_ms <= prev.acquired_ms || cur.acquired_ms - prev.acquired_ms > 450 {
                self.clear();
            }
        } else if self.last_stamp.is_some() != stamp.is_some() {
            self.clear();
        }
        self.last_stamp = stamp;
        true
    }
}

/// Remove isolated single-pixel CMOS hot pixels (red/green/white dark-room spikes) without
/// blurring 1-pixel thin outlines: any pixel exceeding its 4 cardinal neighbors by > 24 is capped.
fn despeckle_hot_pixels(gray: &[u8], w: usize, h: usize) -> Vec<u8> {
    let mut out = gray.to_vec();
    for y in 1..(h.saturating_sub(1)) {
        let row = y * w;
        for x in 1..(w.saturating_sub(1)) {
            let v = gray[row + x];
            let nmax = gray[row - w + x]
                .max(gray[row + w + x])
                .max(gray[row + x - 1])
                .max(gray[row + x + 1]);
            if v > nmax.saturating_add(24) {
                out[row + x] = nmax.saturating_add(4);
            }
        }
    }
    out
}

/// Adaptive Zero-DCE-inspired local low-light curve enhancement (`I' = I + α·I·(1-I)` x 4 iters).
/// Spatially smooth local illumination map (`±16 px` integral box) lifts shadowy corners cleanly
/// while leaving well-lit areas (`L_loc >= 48`) untouched (zero lamp blowout!).
pub fn enhance_low_light_curve(gray: &[u8], w: usize, h: usize) -> Vec<u8> {
    let clean = despeckle_hot_pixels(gray, w, h);
    let mut integ = vec![0u32; (w + 1) * (h + 1)];
    for y in 0..h {
        let mut rs = 0u32;
        for x in 0..w {
            rs += clean[y * w + x] as u32;
            integ[(y + 1) * (w + 1) + (x + 1)] = integ[y * (w + 1) + (x + 1)] + rs;
        }
    }

    let r = 16usize;
    let mut out = vec![0u8; w * h];
    for y in 0..h {
        let y0 = y.saturating_sub(r);
        let y1 = (y + r + 1).min(h);
        for x in 0..w {
            let x0 = x.saturating_sub(r);
            let x1 = (x + r + 1).min(w);
            let area = ((x1 - x0) * (y1 - y0)) as u32;
            let sum = integ[y1 * (w + 1) + x1] + integ[y0 * (w + 1) + x0]
                - integ[y0 * (w + 1) + x1]
                - integ[y1 * (w + 1) + x0];
            let l_loc = (sum / area.max(1)) as f32;
            let v = clean[y * w + x] as f32;
            if l_loc >= 48.0 {
                out[y * w + x] = clean[y * w + x];
            } else {
                // Smooth local Zero-DCE gain α ∈ [0..0.92] with subtle dark-floor pedestal
                let alpha = ((48.0 - l_loc) / 48.0).clamp(0.0, 0.92);
                let ped = (l_loc * 0.30).min(3.5);
                let mut x_norm = ((v - ped).max(0.0) / 255.0).clamp(0.0, 1.0);
                // 4 Zero-DCE curve passes: strong gentle lift in shadows, compresses highlights cleanly
                for _ in 0..4 {
                    x_norm = (x_norm + alpha * x_norm * (1.0 - x_norm)).clamp(0.0, 1.0);
                }
                out[y * w + x] = (x_norm * 255.0).round() as u8;
            }
        }
    }
    out
}

/// Decode a JPEG byte slice and downscale to 320x240 `(rgb, gray)` identically to the live pipeline.
pub fn decode_jpeg_320x240(jpeg: &[u8]) -> Option<(Vec<u8>, Vec<u8>)> {
    let img = image::load_from_memory(jpeg).ok()?;
    Some(downscale_rgb_gray(&img, 320, 240))
}

/// Extra computation is limited to a stopped, marked return.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DimRetry {
    #[default]
    None,
    FindPrint,
    CheckPlate,
}

/// Analyze a JPEG frame from Vector with optional stationary multi-frame burst stacking ("Night Sight").
pub fn analyze_jpeg_stacked(
    jpeg: &[u8],
    head_pitch_rad: f32,
    charger_templates: &[VisualFingerprint],
    stacker: Option<&mut FrameStacker>,
    stationary: bool,
) -> Option<VisionResult> {
    analyze_docking_jpeg(jpeg, head_pitch_rad, charger_templates, stacker, stationary, DimRetry::None)
}

/// The printed border can serve as a local white reference during a
/// bounded, stationary check. A processed view counts as one exposure.
pub fn analyze_docking_jpeg(
    jpeg: &[u8],
    head_pitch_rad: f32,
    charger_templates: &[VisualFingerprint],
    stacker: Option<&mut FrameStacker>,
    stationary: bool,
    retry: DimRetry,
) -> Option<VisionResult> {
    let img = image::load_from_memory(jpeg).ok()?;
    let (rgb, gray) = downscale_rgb_gray(&img, 320, 240);
    let retry = if stationary { retry } else { DimRetry::None };
    let Some(st) = stacker else {
        let mut view = analyze_rgb_gray(&rgb, &gray, 320, 240, head_pitch_rad, charger_templates);
        retry_house(&mut view, &img, &gray, head_pitch_rad, retry == DimRetry::CheckPlate);
        retry_print(&mut view, &img, head_pitch_rad, retry, None);
        return Some(view);
    };
    if !st.begin_exposure(vector_proto::camera_stamp::CameraStamp::from_jpeg(jpeg)) {
        return None;
    }
    let (rgb, gray, n) = st.push_and_stack(rgb, gray, 320, 240, stationary);
    st.depth = n;
    let mut view = analyze_rgb_gray(&rgb, &gray, 320, 240, head_pitch_rad, charger_templates);
    if n == 1 {
        retry_house(&mut view, &img, &gray, head_pitch_rad, retry == DimRetry::CheckPlate);
    }
    for tag in &mut view.tags {
        tag.exposures = n as u8;
    }
    // A stack may have been too blurry. Read the latest exposure alone
    // for a search cue. No pose or tray pixels from a different view.
    retry_print(&mut view, &img, head_pitch_rad, retry, Some(st));
    // A rolling average may not present the same cells or the
    // same backplate as evidence for two independent observations.
    if view.charger_detected {
        st.buf.clear();
    }
    Some(view)
}

fn retry_print(
    view: &mut VisionResult,
    img: &DynamicImage,
    pitch: f32,
    retry: DimRetry,
    mut stack: Option<&mut FrameStacker>,
) {
    // Even a skipped check breaks the pair. Never reuse the inputs of
    // a successful read as evidence for the next observation.
    let previous = stack.as_mut().and_then(|s| {
        s.print_read = PrintRead::Skipped;
        s.print_frame.take()
    });
    if retry != DimRetry::FindPrint || !view.tags.is_empty() || (img.width(), img.height()) != (400, 300) {
        return;
    }
    let raw = img.to_luma8();
    let t = if let Some(t) = resample::small_print(&raw, pitch, false) {
        if let Some(st) = stack { st.print_read = PrintRead::Single; }
        t
    } else {
        let Some(st) = stack else { return; };
        let Some(stamp) = st.last_stamp else { return; };
        let current = resample::PrintFrame::new(raw, pitch, stamp);
        st.print_read = if previous.is_some() { PrintRead::PairMiss } else { PrintRead::FirstMiss };
        let Some(t) = previous.and_then(|prev| current.combine(prev)) else {
            st.print_frame = Some(current);
            return;
        };
        st.print_read = PrintRead::Pair;
        t
    };
    view.charger_detected = true;
    view.charger_source = "apriltag";
    view.charger_size_norm = t.width_norm;
    view.charger_cx_norm = t.cx_norm;
    view.charger_dist_mm = t.dist_mm;
    view.charger_pose_3d = None;
    view.tray = None;
    view.tags.push(t);
}

/// The 400 x 300 camera stream has 36% of its pixels discarded by
/// the fast nearest-neighbor path. Recover the four physical ridges
/// directly from the full exposure on a clean tag-only miss.
fn retry_house(view: &mut VisionResult, img: &DynamicImage, gray: &[u8], pitch: f32, dim_plate: bool) {
    retry_native(view, img, gray, pitch, dim_plate);
    if !dim_plate || view.tags.len() > 1 {
        return;
    }
    let Some((t, p)) = resample::shadow_pair(img, gray, view.tags.first(), pitch) else {
        return;
    };
    view.charger_detected = true;
    view.charger_source = "apriltag";
    view.charger_size_norm = t.width_norm;
    view.charger_cx_norm = p.corners_px.iter().map(|q| q.0).sum::<f32>() / 640. - 1.;
    view.charger_dist_mm = p.dist_mm;
    view.charger_pose_3d = Some(p);
    view.tray = crate::tray_stripe::estimate(gray, 320, 240, p.corners_px);
    view.tags.clear();
    view.tags.push(t);
}

fn retry_native(view: &mut VisionResult, img: &DynamicImage, gray: &[u8], pitch: f32, dim_plate: bool) {
    if img.width() != 400 || img.height() != 300 {
        return;
    }
    if view.charger_source == "native_chevron" && view.tags.is_empty() {
        if let Some(t) = view.charger_pose_3d.and_then(|p| resample::print(img, gray, pitch, p)) {
            view.charger_source = "apriltag";
            view.charger_size_norm = t.width_norm;
            view.tags.push(t);
        }
        return;
    }
    if view.charger_source != "apriltag" {
        return;
    }
    let Some(t) = view.tags.iter_mut().find(|t| t.id == 0 && !t.paired) else {
        return;
    };
    let native = || {
        if t.bit_errors != 0 {
            return None;
        }
        let src = img.to_luma8();
        let tag = t.corners_px.map(|(x, y)| (1.25 * x, 1.25 * y));
        let mut p = tag::guided_house(&src, 400, 300, pitch, tag, t.dist_mm)?;
        p.corners_px = p.corners_px.map(|(x, y)| (0.8 * x, 0.8 * y));
        p.reproj_err_px *= 0.8;
        tag::paired_house(t.corners_px, t.dist_mm, p).then_some(p)
    };
    let p = if let Some(p) = native() {
        p
    } else if let Some((exact, p)) = resample::house(img, t, pitch)
        .or_else(|| if dim_plate { resample::dim_house(img, gray, t, pitch) } else { None }) {
        *t = exact;
        view.charger_size_norm = t.width_norm;
        p
    } else {
        return;
    };
    t.paired = true;
    view.charger_cx_norm = p.corners_px.iter().map(|q| q.0).sum::<f32>() / 640. - 1.;
    view.charger_dist_mm = p.dist_mm;
    view.charger_pose_3d = Some(p);
    view.tray = crate::tray_stripe::estimate(gray, 320, 240, p.corners_px);
}

/// Analyze a JPEG frame from Vector by decoding + downscaling to 320x240 and calling `analyze_rgb_gray`.
pub fn analyze_jpeg(
    jpeg: &[u8],
    head_pitch_rad: f32,
    charger_templates: &[VisualFingerprint],
) -> Option<VisionResult> {
    analyze_jpeg_stacked(jpeg, head_pitch_rad, charger_templates, None, false)
}

/// Core pure-Rust vision pipeline on a `w x h` RGB + grayscale frame (shared by live JPEG stream and `vector-sim`):
/// 1. Extracts tag-free `VisualFingerprint` for visual place recognition & charger template matching
/// 2. Scans 16 wide-FOV columns for floor-to-obstacle boundaries (chair legs, walls, baseboards)
/// 3. Detects optional `tag36h11` AprilTags (IDs 0..15)
/// 4. Detects charger via Tag 0 (optional) -> native charger chevron -> saved tag-free charger keyframe
pub fn analyze_rgb_gray(
    rgb: &[u8],
    gray: &[u8],
    w: usize,
    h: usize,
    head_pitch_rad: f32,
    charger_templates: &[VisualFingerprint],
) -> VisionResult {
    let fingerprint = VisualFingerprint::extract(rgb, w, h, gray);
    let flow_thumb = OpticalFlowTracker::extract_thumb(gray, w, h);
    let obstacle_rays_mm = scan_floor_obstacles_rgb(rgb, gray, w, h, head_pitch_rad);
    let mut tags = detect_apriltags(gray, w, h);
    if !tags.iter().any(|t| t.id == 0) {
        if let Some(boosted) = contrast::dim_retry(gray, w, h) {
            // Do not create room landmarks from contrast-amplified noise.
            if let Some(mut t) = detect_apriltags(&boosted, w, h).into_iter()
                .find(|t| t.id == 0 && t.bit_errors <= 1) {
                t.contrast_recovered = true;
                tags.push(t);
            }
        }
    }
    let tray_at = |p: crate::charger_pose::ChargerPose3D| {
        crate::tray_stripe::estimate(gray, w, h, p.corners_px)
    };

    // The backplate locates the rails. A valid ID still identifies the
    // charger if the elevated paper tag is slightly tilted or recessed.
    if let Some(t0) = tags.iter_mut().find(|t| t.id == 0) {
        let paper = crate::charger_pose::solve_upright_square_pose(
            t0.corners_px, w, h, head_pitch_rad, TAG_PHYSICAL_MM,
        ).filter(|p| p.reproj_err_px <= 1.60 && p.normal_yaw_rad.abs() < 0.93);
        if let Some(p) = paper {
            t0.dist_mm = p.dist_mm;
            t0.bearing_rad = -p.tx_mm.atan2(p.tz_mm);
        }
        let house = crate::charger_outline::localize(gray, w, h, head_pitch_rad)
            .filter(|&p| tag::paired_house(t0.corners_px, t0.dist_mm, p))
            .or_else(|| {
                if t0.bit_errors != 0 {return None;}
                tag::guided_house(gray, w, h, head_pitch_rad, t0.corners_px, t0.dist_mm)
            });
        t0.paired = house.is_some();
        let pose = house.or(paper);
        let tray = house.and_then(tray_at);
        let cx = house.map_or(t0.cx_norm, |p| {
            p.corners_px.iter().map(|q| q.0).sum::<f32>() * 0.5 / w as f32 - 1.
        });
        return VisionResult {
            charger_detected: true,
            charger_cx_norm: cx,
            charger_size_norm: t0.width_norm,
            charger_dist_mm: pose.map_or(t0.dist_mm, |p| p.dist_mm),
            charger_source: "apriltag",
            charger_pose_3d: pose,
            tray,
            tags,
            fingerprint,
            obstacle_rays_mm,
            flow_thumb,
        };
    }

    // A close crop can fill the classifier window. Accept the native
    // house outline only with a matching four-corner pose.
    if let Some(p) = crate::charger_outline::localize(gray, w, h, head_pitch_rad) {
        let cx = p.corners_px.iter().map(|q| q.0).sum::<f32>() * 0.25;
        let width = 0.5 * ((p.corners_px[1].0 - p.corners_px[0].0)
            + (p.corners_px[2].0 - p.corners_px[3].0));
        return VisionResult {
            charger_detected: true,
            charger_cx_norm: 2.0 * cx / w as f32 - 1.0,
            charger_size_norm: width / w as f32,
            charger_dist_mm: p.dist_mm,
            charger_source: "native_chevron",
            charger_pose_3d: Some(p),
            tray: Some(p).and_then(tray_at),
            tags,
            fingerprint,
            obstacle_rays_mm,
            flow_thumb,
        };
    }

    // Priority 2: Tiny Pure-Rust CNN Charger Detector (when `<data_dir>/charger_cnn.json` is loaded)
    // trained on real Vector 2.0 charger icons + hard-mined indoor negatives!
    let enhanced_gray = enhance_low_light_curve(gray, w, h);
    if let Some((cnn_hit, cnn_cx, cnn_sz, cnn_dist, bx0, by0, bs)) =
        crate::charger_cnn::detect_box_with_global_cnn(rgb, gray, &enhanced_gray, w, h)
    {
        if cnn_hit {
            let pose_3d = crate::charger_pose::estimate_charger_pose_3d(
                &enhanced_gray,
                w,
                h,
                bx0,
                by0,
                bs,
                head_pitch_rad,
            );
            let best_dist = pose_3d.map_or(cnn_dist, |p| p.dist_mm);
            return VisionResult {
                charger_detected: true,
                charger_cx_norm: cnn_cx,
                charger_size_norm: cnn_sz,
                charger_dist_mm: best_dist,
                charger_source: "charger_cnn",
                charger_pose_3d: pose_3d,
                tray: pose_3d.and_then(tray_at),
                tags,
                fingerprint,
                obstacle_rays_mm,
                flow_thumb,
            };
        }
    } else {
        // Priority 2A (when no CNN model is loaded): Multi-scale Normalized Cross-Correlation (NCC)
        // matched filter on Zero-DCE enhanced grayscale (~4x higher SNR than blob flood-fill in shadows).
        let (ncc_hit, ncc_cx, ncc_sz, ncc_dist, nx0, ny0, ns) =
            detect_charger_ncc(rgb, gray, &enhanced_gray, w, h);
        if ncc_hit {
            let pose_3d = crate::charger_pose::estimate_charger_pose_3d(
                &enhanced_gray,
                w,
                h,
                nx0,
                ny0,
                ns,
                head_pitch_rad,
            );
            let best_dist = pose_3d.map_or(ncc_dist, |p| p.dist_mm);
            return VisionResult {
                charger_detected: true,
                charger_cx_norm: ncc_cx,
                charger_size_norm: ncc_sz,
                charger_dist_mm: best_dist,
                charger_source: "native_chevron",
                charger_pose_3d: pose_3d,
                tray: pose_3d.and_then(tray_at),
                tags,
                fingerprint,
                obstacle_rays_mm,
                flow_thumb,
            };
        }

        // Priority 2B: Fallback bright-island detector on raw (unboosted) gray for very distant bright icons
        let (native_hit, native_cx, native_sz, native_dist, bx0, by0, bs) =
            detect_native_charger_marker(rgb, gray, w, h);
        if native_hit {
            let pose_3d = crate::charger_pose::estimate_charger_pose_3d(
                &enhanced_gray,
                w,
                h,
                bx0,
                by0,
                bs,
                head_pitch_rad,
            );
            let best_dist = pose_3d.map_or(native_dist, |p| p.dist_mm);
            return VisionResult {
                charger_detected: true,
                charger_cx_norm: native_cx,
                charger_size_norm: native_sz,
                charger_dist_mm: best_dist,
                charger_source: "native_chevron",
                charger_pose_3d: pose_3d,
                tray: pose_3d.and_then(tray_at),
                tags,
                fingerprint,
                obstacle_rays_mm,
                flow_thumb,
            };
        }

        // Priority 3 (only when no trained ChargerCnn is loaded): Tag-free saved visual charger
        // keyframe match. When ChargerCnn IS loaded, trust its 0-FP classification instead of
        // letting coarse 16x12 shadow templates hijack docking at the wrong heading!
        let mut best_tpl_sim = 0.0f32;
        let mut best_tpl_cx = 0.0f32;
        for tpl in charger_templates {
            let (sim, cx) = fingerprint.match_target_cx(tpl);
            if sim > best_tpl_sim {
                best_tpl_sim = sim;
                best_tpl_cx = cx;
            }
        }
        if best_tpl_sim >= 0.83 {
            return VisionResult {
                charger_detected: true,
                charger_cx_norm: best_tpl_cx,
                charger_size_norm: 0.22,
                charger_dist_mm: 260.0,
                charger_source: "visual_memory",
                charger_pose_3d: None,
                tray: None,
                tags,
                fingerprint,
                obstacle_rays_mm,
                flow_thumb,
            };
        }
    }

    VisionResult {
        charger_detected: false,
        charger_cx_norm: 0.0,
        charger_size_norm: 0.0,
        charger_dist_mm: 0.0,
        charger_source: "none",
        charger_pose_3d: None,
        tray: None,
        tags,
        fingerprint,
        obstacle_rays_mm,
        flow_thumb,
    }
}

fn downscale_rgb_gray(img: &DynamicImage, tw: usize, th: usize) -> (Vec<u8>, Vec<u8>) {
    let rgb_img = img.to_rgb8();
    let sw = rgb_img.width() as usize;
    let sh = rgb_img.height() as usize;
    let raw = rgb_img.as_raw();
    let mut out_rgb = vec![0u8; tw * th * 3];
    let mut out_gray = vec![0u8; tw * th];
    for y in 0..th {
        let sy = (y * sh) / th;
        for x in 0..tw {
            let sx = (x * sw) / tw;
            let si = (sy * sw + sx) * 3;
            let di = (y * tw + x) * 3;
            let r = raw[si];
            let g = raw[si + 1];
            let b = raw[si + 2];
            out_rgb[di] = r;
            out_rgb[di + 1] = g;
            out_rgb[di + 2] = b;
            out_gray[y * tw + x] = ((r as u32 * 77 + g as u32 * 150 + b as u32 * 29) >> 8) as u8;
        }
    }
    (out_rgb, out_gray)
}

/// Wide-FOV monocular floor-boundary obstacle scanner across 16 columns.
/// Samples floor appearance near the bottom of each column, then walks upward to find the first
/// strong visual boundary (chair leg, baseboard, wall, cabinet, shoe) and projects its pixel row
/// to an approximate metric floor distance using camera height + head pitch.
pub fn scan_floor_obstacles(
    gray: &[u8],
    w: usize,
    h: usize,
    head_pitch_rad: f32,
) -> [Option<f32>; 16] {
    scan_floor_obstacles_rgb(&[], gray, w, h, head_pitch_rad)
}

/// Color + texture floor traversability scanner across 16 wide-FOV columns:
/// detects solid vertical obstacles (black table legs, walls, baseboards) AND soft floor
/// transitions (thick white shaggy rugs vs warm brown hardwood via `(R-B, G-B)` chroma + texture
/// departure from the near-bottom floor reference).
pub fn scan_floor_obstacles_rgb(
    rgb: &[u8],
    gray: &[u8],
    w: usize,
    h: usize,
    head_pitch_rad: f32,
) -> [Option<f32>; 16] {
    let mut rays = [None; 16];
    let has_rgb = rgb.len() >= w * h * 3;
    // Horizon row in image based on head pitch (+pitch = looking up -> horizon drops lower)
    let cy = h as f32 * 0.5;
    let fy = (h as f32 * 0.5) / (CAM_VFOV_RAD * 0.5).tan();
    let horizon_y = (cy + head_pitch_rad.tan() * fy).clamp(h as f32 * 0.15, h as f32 * 0.72);

    // Sample bottom clear-floor reference band (rows 84%..94%)
    let floor_y0 = (h * 84) / 100;
    let floor_y1 = (h * 94) / 100;
    let mut global_floor_sum = 0u32;
    let mut global_r_b_sum = 0i64;
    let mut global_floor_n = 0u32;
    for y in floor_y0..floor_y1 {
        for x in (w / 6)..((w * 5) / 6) {
            let idx = y * w + x;
            global_floor_sum += gray[idx] as u32;
            if has_rgb {
                let ri = idx * 3;
                global_r_b_sum += (rgb[ri] as i64) - (rgb[ri + 2] as i64);
            }
            global_floor_n += 1;
        }
    }
    let floor_mean = global_floor_sum as f32 / global_floor_n.max(1) as f32;
    let floor_r_b = global_r_b_sum as f32 / global_floor_n.max(1) as f32;

    let col_w = w / 16;
    for col in 0..16 {
        let x0 = col * col_w + 2;
        let x1 = ((col + 1) * col_w).saturating_sub(2).max(x0 + 1).min(w);

        // Compute column-local floor baseline near bottom, capped by the global floor mean and
        // 115 luma so bright specular window reflections on polished hardwood at the bottom of the
        // frame NEVER inflate the baseline and cause normal brown wood above to look "dark"!
        let mut csum = 0u32;
        let mut cn = 0u32;
        for y in floor_y0..floor_y1 {
            for x in x0..x1 {
                csum += gray[y * w + x] as u32;
                cn += 1;
            }
        }
        let col_floor = (csum as f32 / cn.max(1) as f32).min(floor_mean).min(115.0);

        // Walk upward from floor_y0 toward horizon_y looking for sustained obstacle edge/contrast.
        // Crucially separates:
        //   - Hardwood specular sunlight glare (BRIGHTER than floor, smooth sheen) -> IGNORE!
        //   - Vertical hardwood plank seams (only horizontal gradient, tiny vertical gradient) -> IGNORE!
        //   - Dark solid obstacles (black table legs, walls, baseboards: sharply DARKER than floor) -> DETECT!
        //   - High-texture 2D surfaces (wicker basket, woven furniture: strong vertical AND horizontal grad) -> DETECT!
        //   - Shaggy white rugs on warm wood (bright neutral white + collapsed warmth + micro-tuft texture) -> DETECT!
        let top_limit = (horizon_y as usize + 6).min(floor_y0.saturating_sub(4));
        let mut hit_y: Option<usize> = None;
        let mut streak = 0u8;

        for y in (top_limit..floor_y0).rev() {
            let mut row_mean = 0u32;
            let mut row_vgrad = 0u32;
            let mut row_hgrad = 0u32;
            let mut row_r_b = 0i32;
            let mut cnt = 0u32;
            for x in x0..x1 {
                let idx = y * w + x;
                let v = gray[idx] as i32;
                let v_below = gray[(y + 2).min(h - 1) * w + x] as i32;
                let v_left = gray[y * w + x.saturating_sub(1)] as i32;
                row_mean += v as u32;
                row_vgrad += (v - v_below).unsigned_abs();
                row_hgrad += (v - v_left).unsigned_abs();
                if has_rgb {
                    let ri = idx * 3;
                    row_r_b += (rgb[ri] as i32) - (rgb[ri + 2] as i32);
                }
                cnt += 1;
            }
            let cnt_f = cnt.max(1) as f32;
            let rm = row_mean as f32 / cnt_f;
            let vg = row_vgrad as f32 / cnt_f;
            let hg = row_hgrad as f32 / cnt_f;
            let r_b = row_r_b as f32 / cnt_f;

            // 1. Dark solid obstacle (black table leg, dark baseboard, shaded wall):
            //    truly dark (rm < 48) and markedly darker than the non-glare floor baseline
            let dark_obstacle = (col_floor - rm) > 30.0 && rm < 48.0;
            // 2. Strong 2D texture / horizontal edge (wicker basket, woven furniture, solid wall):
            //    rejects blown-out specular glare edges (rm > 175) and vertical plank seams (low vg)
            let textured_obstacle = rm < 175.0 && ((vg > 24.0 && hg > 15.0) || vg > 34.0);
            // 3. Shaggy white rug on warm brown hardwood: bright neutral white with micro-tuft texture
            //    (smooth specular window glare on polished wood has low vg/hg, while shaggy pile has both!)
            let shaggy_rug = has_rgb
                && floor_r_b > 8.0
                && rm > 150.0
                && r_b.abs() < 15.0
                && (floor_r_b - r_b) > 10.0
                && vg > 14.5
                && hg > 9.0;

            if dark_obstacle || textured_obstacle || shaggy_rug {
                streak += 1;
                if streak >= 4 {
                    hit_y = Some(y + 3);
                    break;
                }
            } else {
                streak = 0;
            }
        }

        if let Some(hy) = hit_y {
            let dy_below_horizon = (hy as f32 - horizon_y).max(4.0);
            // Ground-plane projection: dist = cam_height * fy / dy_below_horizon
            let depth_mm = CAM_HEIGHT_MM * fy / dy_below_horizon;
            // Convert optical-axis depth to approximate range along this
            // column for the live center-floor warning. This appearance
            // cue does not update the saved occupancy grid.
            let cx_norm = ((col as f32 + 0.5) / 16.0) * 2.0 - 1.0;
            let bearing = cx_norm * CAM_HFOV_RAD * 0.5;
            let dist_mm = (depth_mm / bearing.cos().max(0.5)).clamp(90.0, 1400.0);
            rays[col] = Some(dist_mm);
        }
    }

    rays
}

/// Integral-image adaptive thresholding + connected dark-square candidate finder + 8x8 `tag36h11` decoder.
fn detect_apriltags(gray: &[u8], w: usize, h: usize) -> Vec<DetectedTag> {
    detect_with_radius(gray, w, h, 9)
}

fn detect_with_radius(gray: &[u8], w: usize, h: usize, box_r: usize) -> Vec<DetectedTag> {
    if w < 20 || h < 20 || w.checked_mul(h) != Some(gray.len()) { return Vec::new(); }
    let mut integ = vec![0u32; (w + 1) * (h + 1)];
    for y in 0..h {
        let mut row_sum = 0u32;
        for x in 0..w {
            row_sum += gray[y * w + x] as u32;
            integ[(y + 1) * (w + 1) + (x + 1)] = integ[y * (w + 1) + (x + 1)] + row_sum;
        }
    }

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
            dark[y * w + x] = (gray[y * w + x] as u32) + (mean / 12).clamp(5, 12) < mean;
        }
    }

    let mut visited = vec![false; w * h];
    let mut stack = Vec::with_capacity(512);
    let mut found = Vec::new();
    let focal_px = (w as f32 * 0.5) / (crate::charger_pose::POSE_HFOV_RAD * 0.5).tan();

    for sy in 4..(h - 4) {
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
            let mut corners = [(sx as f32, sy as f32); 4];
            let mut scores = [i32::MIN; 4];

            while let Some((x, y)) = stack.pop() {
                count += 1;
                min_x = min_x.min(x);
                max_x = max_x.max(x);
                min_y = min_y.min(y);
                max_y = max_y.max(y);
                let (u, v) = (x as i32, y as i32);
                for (i, score) in [-u - v, u - v, u + v, v - u].into_iter().enumerate() {
                    if score > scores[i] {
                        scores[i] = score;
                        corners[i] = (u as f32, v as f32);
                    }
                }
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

            if let Some((tag_id, q, errors)) = tag::decode(gray, w, h, corners) {
                if found.iter().any(|t: &DetectedTag| t.id == tag_id) {
                    continue;
                }
                let cx = q.iter().map(|p| p.0).sum::<f32>() * 0.25;
                let cy = q.iter().map(|p| p.1).sum::<f32>() * 0.25;
                let cx_norm = (cx / w as f32) * 2.0 - 1.0;
                let cy_norm = (cy / h as f32) * 2.0 - 1.0;
                let width_px = 0.5 * (q[1].0 - q[0].0 + q[2].0 - q[3].0);
                let size_px = 0.5 * width_px + 0.25 * (q[2].1 - q[1].1 + q[3].1 - q[0].1);
                let dist_mm = (TAG_PHYSICAL_MM * focal_px / size_px.max(8.0)).clamp(60.0, 4500.0);
                let bearing_rad = -(cx - w as f32 * 0.5).atan2(focal_px);
                found.push(DetectedTag {
                    id: tag_id,
                    corners_px: q,
                    quad: q.map(|(u, v)| (u / w as f32, v / h as f32)),
                    bit_errors: errors,
                    contrast_recovered: false,
                    exposures: 1,
                    paired: false,
                    cx_norm,
                    cy_norm,
                    width_norm: width_px / w as f32,
                    dist_mm,
                    bearing_rad,
                });
            }
        }
    }

    found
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

/// Multi-scale Normalized Cross-Correlation (NCC) matched filter for Vector's exact charger icon!
/// Integrates all 121 spatial template samples simultaneously across scales S ∈ [12..74] px,
/// achieving ~4x higher SNR than pixel flood-fill in dim noisy shadows while remaining strictly
/// illumination-invariant and rejecting Christmas tree bulbs, solid dots, and random edges.
fn detect_charger_ncc(
    rgb: &[u8],
    raw_gray: &[u8],
    enh_gray: &[u8],
    w: usize,
    h: usize,
) -> (bool, f32, f32, f32, usize, usize, usize) {
    const K: usize = 11;
    const KN: usize = K * K;

    // Template A: Real Vector 2.0 charger graphic — matte-black outer border, crisp white square
    // perimeter outline, dark inner moat, and small centered white home/chevron icon!
    #[rustfmt::skip]
    const TPL_REAL_DOCK: [f32; KN] = [
        -1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,
        -1.0, 1.2, 1.2, 1.2, 1.2, 1.2, 1.2, 1.2, 1.2, 1.2,-1.0,
        -1.0, 1.2,-0.8,-0.8,-0.8,-0.8,-0.8,-0.8,-0.8, 1.2,-1.0,
        -1.0, 1.2,-0.8,-0.8,-0.5, 0.7,-0.5,-0.8,-0.8, 1.2,-1.0,
        -1.0, 1.2,-0.8,-0.5, 0.8, 0.3, 0.8,-0.5,-0.8, 1.2,-1.0,
        -1.0, 1.2,-0.8,-0.6, 0.7,-0.6, 0.7,-0.6,-0.8, 1.2,-1.0,
        -1.0, 1.2,-0.8,-0.6, 0.7,-0.6, 0.7,-0.6,-0.8, 1.2,-1.0,
        -1.0, 1.2,-0.8,-0.6, 0.7, 0.7, 0.7,-0.6,-0.8, 1.2,-1.0,
        -1.0, 1.2,-0.8,-0.8,-0.8,-0.8,-0.8,-0.8,-0.8, 1.2,-1.0,
        -1.0, 1.2, 1.2, 1.2, 1.2, 1.2, 1.2, 1.2, 1.2, 1.2,-1.0,
        -1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,
    ];

    // Template B: Compact hollow white square/chevron icon inside dark matte-black backplate
    // (matches both distant Vector 2.0 icons where inner house merges and synthetic sim markers).
    #[rustfmt::skip]
    const TPL_HOLLOW_SQUARE: [f32; KN] = [
        -1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,
        -1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,
        -1.0,-1.0, 1.1, 1.1, 1.1, 1.1, 1.1, 1.1, 1.1,-1.0,-1.0,
        -1.0,-1.0, 1.1, 1.1, 1.1, 1.1, 1.1, 1.1, 1.1,-1.0,-1.0,
        -1.0,-1.0, 1.1, 1.1,-1.0,-1.0,-1.0, 1.1, 1.1,-1.0,-1.0,
        -1.0,-1.0, 1.1, 1.1,-1.0,-1.0,-1.0, 1.1, 1.1,-1.0,-1.0,
        -1.0,-1.0, 1.1, 1.1,-1.0,-1.0,-1.0, 1.1, 1.1,-1.0,-1.0,
        -1.0,-1.0, 1.1, 1.1, 1.1, 1.1, 1.1, 1.1, 1.1,-1.0,-1.0,
        -1.0,-1.0, 1.1, 1.1, 1.1, 1.1, 1.1, 1.1, 1.1,-1.0,-1.0,
        -1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,
        -1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,-1.0,
    ];

    let normalize_tpl = |t: &[f32; KN]| -> ([f32; KN], f32) {
        let mean = t.iter().sum::<f32>() / KN as f32;
        let mut out = [0.0f32; KN];
        let mut norm2 = 0.0f32;
        for i in 0..KN {
            let v = t[i] - mean;
            out[i] = v;
            norm2 += v * v;
        }
        (out, norm2.sqrt().max(1e-6))
    };

    let (t_real, n_real) = normalize_tpl(&TPL_REAL_DOCK);
    let (t_holl, n_holl) = normalize_tpl(&TPL_HOLLOW_SQUARE);

    // Integral image of `enh_gray` so every 11x11 NCC cell averages ALL pixels inside that cell in O(1)!
    // Eliminates nearest-neighbor aliasing on 1-pixel thin white charger outlines AND cuts noise!
    let iw1 = w + 1;
    let mut enh_integ = vec![0u32; iw1 * (h + 1)];
    for y in 0..h {
        let mut rs = 0u32;
        let r_off = y * w;
        let i_cur = (y + 1) * iw1;
        let i_prv = y * iw1;
        for x in 0..w {
            rs += enh_gray[r_off + x] as u32;
            enh_integ[i_cur + x + 1] = enh_integ[i_prv + x + 1] + rs;
        }
    }

    // Evaluate area-averaged NCC of both templates at top-left (x0, y0) with plaque size `s` (pixels).
    // Returns `(ncc_a, ncc_b)` independently so Template B background hits can NEVER evict Template A!
    let eval_at = |x0: usize, y0: usize, s: usize| -> (f32, f32) {
        let mut sum = 0.0f32;
        let mut sum2 = 0.0f32;
        let mut dot_a = 0.0f32;
        let mut dot_b = 0.0f32;
        for ky in 0..K {
            let cy0 = y0 + (ky * s) / K;
            let cy1 = (y0 + ((ky + 1) * s) / K).max(cy0 + 1).min(h);
            let r0 = cy0 * iw1;
            let r1 = cy1 * iw1;
            let krow = ky * K;
            for kx in 0..K {
                let cx0 = x0 + (kx * s) / K;
                let cx1 = (x0 + ((kx + 1) * s) / K).max(cx0 + 1).min(w);
                let area = ((cx1 - cx0) * (cy1 - cy0)) as f32;
                let cell_sum = (enh_integ[r1 + cx1] + enh_integ[r0 + cx0]
                    - enh_integ[r0 + cx1]
                    - enh_integ[r1 + cx0]) as f32;
                let v = cell_sum / area;
                sum += v;
                sum2 += v * v;
                let ki = krow + kx;
                dot_a += v * t_real[ki];
                dot_b += v * t_holl[ki];
            }
        }
        let mean = sum / KN as f32;
        let var = (sum2 / KN as f32 - mean * mean).max(0.0);
        let std = var.sqrt();
        if std < 5.0 {
            return (0.0, 0.0);
        }
        let denom = std * (KN as f32).sqrt();
        (dot_a / (denom * n_real), dot_b / (denom * n_holl))
    };

    let push_peak = |peaks: &mut [(f32, usize, usize); 3], ncc: f32, x0: usize, y0: usize, s: usize| {
        if ncc <= peaks[2].0 {
            return;
        }
        let dup = peaks.iter().position(|p| {
            p.0 > 0.0
                && (p.1 as isize - x0 as isize).abs() < (s as isize / 2)
                && (p.2 as isize - y0 as isize).abs() < (s as isize / 2)
        });
        if let Some(idx) = dup {
            if ncc > peaks[idx].0 {
                peaks[idx] = (ncc, x0, y0);
            }
        } else {
            peaks[2] = (ncc, x0, y0);
        }
        peaks.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
    };

    // Use Vector 2.0's true ~90 deg horizontal FOV (`POSE_HFOV_RAD = 1.57`) so NCC metric
    // distance matches `ChargerPose3D` and real VL53L0X ToF accurately!
    let focal_px = (w as f32 * 0.5) / (crate::charger_pose::POSE_HFOV_RAD * 0.5).tan();
    let scales = [16usize, 20, 25, 30, 36, 44, 54, 68, 86, 108];
    let mut best_score = 0.0f32;
    let mut best_cx = 0.0f32;
    let mut best_sz = 0.0f32;
    let mut best_dist = 0.0f32;
    let mut best_box = (0usize, 0usize, 0usize);

    let y_min = h / 5;
    let y_max_lim = (h * 96) / 100;

    for &s in &scales {
        if s + 8 >= w || y_min + s >= y_max_lim {
            continue;
        }
        // Fine stride (s/8 >= 2px) so 1px thin white charger outlines never fall between coarse samples!
        let stride = (s / 8).max(2);
        let mut peaks_a: [(f32, usize, usize); 3] = [(0.0, 0, 0); 3];
        let mut peaks_b: [(f32, usize, usize); 3] = [(0.0, 0, 0); 3];

        let mut y0 = y_min;
        while y0 + s <= y_max_lim {
            let mut x0 = 4usize;
            while x0 + s <= w - 4 {
                let (ncc_a, ncc_b) = eval_at(x0, y0, s);
                if ncc_a > 0.32 {
                    push_peak(&mut peaks_a, ncc_a, x0, y0, s);
                }
                if ncc_b > 0.50 {
                    push_peak(&mut peaks_b, ncc_b, x0, y0, s);
                }
                x0 += stride;
            }
            y0 += stride;
        }

        // Fine 1-pixel (x, y, scale) refinement & physical verification independently for each template
        let candidates = [(0usize, 0.32f32, 0.48f32, peaks_a), (1usize, 0.50f32, 0.66f32, peaks_b)];
        for &(ref_tpl, coarse_min, min_ncc, ref peaks) in &candidates {
            for &(coarse_ncc, cx0, cy0) in peaks {
                if coarse_ncc < coarse_min {
                    continue;
                }
                let mut ref_ncc = 0.0f32;
                let mut rx0 = cx0;
                let mut ry0 = cy0;
                let mut rs = s;
                let s_delta = (s / 14).max(2);
                let fine_scales = [s.saturating_sub(s_delta).max(14), s, (s + s_delta).min(120)];
                for &fs in &fine_scales {
                    if fs + 8 >= w || y_min + fs >= y_max_lim {
                        continue;
                    }
                    let rx_lo = cx0.saturating_sub(stride).max(4);
                    let rx_hi = (cx0 + stride).min(w - 4 - fs);
                    let ry_lo = cy0.saturating_sub(stride).max(y_min);
                    let ry_hi = (cy0 + stride).min(y_max_lim - fs);
                    for fy in ry_lo..=ry_hi {
                        for fx in rx_lo..=rx_hi {
                            let (na, nb) = eval_at(fx, fy, fs);
                            let ncc = if ref_tpl == 0 { na } else { nb };
                            if ncc > ref_ncc {
                                ref_ncc = ncc;
                                rx0 = fx;
                                ry0 = fy;
                                rs = fs;
                            }
                        }
                    }
                }
                if ref_ncc < min_ncc {
                    continue;
                }

                // Physical verification on the refined box [rx0..rx0+rs, ry0..ry0+rs] using the EXACT same
                // area-averaged 11x11 cells as `eval_at` (zero aliasing on 1px thin dim charger outlines!):
                // 1) Uniform dark 4-sided outer border (rejects open-top lift & bright walls)
                // 2) Monochrome neutral white on positive strokes (rejects colorful Christmas lights!)
                // 3) All 4 sides of the white perimeter ring brighter than dark moat (rejects L-corners)
                let tpl = if ref_tpl == 0 { &TPL_REAL_DOCK } else { &TPL_HOLLOW_SQUARE };
                let mut cells_e = [0.0f32; KN];
                let mut pos_enh = 0.0f32;
                let mut pos_raw = 0.0f32;
                let mut pos_chroma = 0.0f32;
                let mut pos_n = 0.0f32;
                let mut neg_enh = 0.0f32;
                let mut neg_raw = 0.0f32;
                let mut neg_n = 0.0f32;
                let mut side_raw = [0.0f32; 4]; // top, bot, lft, rgt
                let mut side_n = [0.0f32; 4];

                for ky in 0..K {
                    let cy0 = ry0 + (ky * rs) / K;
                    let cy1 = (ry0 + ((ky + 1) * rs) / K).max(cy0 + 1).min(h);
                    let r0 = cy0 * iw1;
                    let r1 = cy1 * iw1;
                    for kx in 0..K {
                        let cx0 = rx0 + (kx * rs) / K;
                        let cx1 = (rx0 + ((kx + 1) * rs) / K).max(cx0 + 1).min(w);
                        let area = ((cx1 - cx0) * (cy1 - cy0)) as f32;
                        let ev = (enh_integ[r1 + cx1] + enh_integ[r0 + cx0]
                            - enh_integ[r0 + cx1]
                            - enh_integ[r1 + cx0]) as f32
                            / area;
                        cells_e[ky * K + kx] = ev;

                        // Average raw gray & chroma inside cell
                        let mut rsum = 0.0f32;
                        let mut csum = 0.0f32;
                        for py in cy0..cy1 {
                            let row = py * w;
                            for px in cx0..cx1 {
                                let idx = row + px;
                                rsum += raw_gray[idx] as f32;
                                let ri = idx * 3;
                                if ri + 2 < rgb.len() {
                                    let r = rgb[ri];
                                    let g = rgb[ri + 1];
                                    let b = rgb[ri + 2];
                                    csum += (r.max(g).max(b) - r.min(g).min(b)) as f32;
                                }
                            }
                        }
                        let rv = rsum / area;
                        let cv = csum / area;
                        let tv = tpl[ky * K + kx];
                        if tv > 0.5 {
                            pos_enh += ev;
                            pos_raw += rv;
                            pos_chroma += cv;
                            pos_n += 1.0;
                        } else if tv < -0.5 {
                            neg_enh += ev;
                            neg_raw += rv;
                            neg_n += 1.0;
                        }
                        if ky == 0 { side_raw[0] += rv; side_n[0] += 1.0; }
                        if ky == K - 1 { side_raw[1] += rv; side_n[1] += 1.0; }
                        if kx == 0 { side_raw[2] += rv; side_n[2] += 1.0; }
                        if kx == K - 1 { side_raw[3] += rv; side_n[3] += 1.0; }
                    }
                }
                if pos_n < 1.0 || neg_n < 1.0 {
                    continue;
                }
                let pos_e = pos_enh / pos_n;
                let neg_e = neg_enh / neg_n;
                let pos_r = pos_raw / pos_n;
                let neg_r = neg_raw / neg_n;
                let chroma = pos_chroma / pos_n;

                let s_top = side_raw[0] / side_n[0].max(1.0);
                let s_bot = side_raw[1] / side_n[1].max(1.0);
                let s_lft = side_raw[2] / side_n[2].max(1.0);
                let s_rgt = side_raw[3] / side_n[3].max(1.0);
                let s_max = s_top.max(s_bot).max(s_lft).max(s_rgt);
                let s_min = s_top.min(s_bot).min(s_lft).min(s_rgt);

                // Check that ALL 4 sides of the area-averaged white perimeter ring are brighter than dark moat!
                let (perim_ring, ring_ok) = {
                    let (r_lo, r_hi) = if ref_tpl == 0 { (1usize, K - 2) } else { (2usize, K - 3) };
                    let mut ring_min = 255.0f32;
                    let mut ring_avg = [0.0f32; 4];
                    let cnt = (r_hi - r_lo + 1) as f32;
                    for i in r_lo..=r_hi {
                        ring_avg[0] += cells_e[r_lo * K + i];
                        ring_avg[1] += cells_e[r_hi * K + i];
                        ring_avg[2] += cells_e[i * K + r_lo];
                        ring_avg[3] += cells_e[i * K + r_hi];
                    }
                    for v in &mut ring_avg {
                        *v /= cnt;
                        ring_min = ring_min.min(*v);
                    }
                    (ring_min, ring_min > neg_e + 6.0)
                };

                if chroma <= 28.0
                    && s_max <= 68.0
                    && (s_max - s_min) <= 28.0
                    && (pos_e - neg_e) >= 16.0
                    && (pos_r - neg_r) >= 3.5
                    && ring_ok
                {
                    let score = ref_ncc * 100.0 + (perim_ring - neg_e).min(40.0) * 0.25;
                    if score > best_score {
                        best_score = score;
                        best_cx = ((rx0 as f32 + rs as f32 * 0.5) / w as f32) * 2.0 - 1.0;
                        best_sz = rs as f32 / w as f32;
                        // Template A's 9/11 inner white ring maps to the 52mm white square -> 11/11 = 63.5mm;
                        // Template B's 7/11 ring maps to 52mm -> 11/11 = 81.7mm (or ~52mm for compact icons).
                        let phys_mm = if ref_tpl == 0 { 63.5 } else { 54.0 };
                        best_dist = ((phys_mm * focal_px) / rs as f32).clamp(80.0, 1400.0);
                        best_box = (rx0, ry0, rs);
                    }
                }
            }
        }
    }

    (
        best_score > 0.0,
        best_cx,
        best_sz,
        best_dist,
        best_box.0,
        best_box.1,
        best_box.2,
    )
}

/// Detect Vector's native black charger backplate containing the crisp symmetric white home icon.
/// Segments the isolated **locally bright white home icon** (instead of dark pixels, which merge
/// with the matte-black charger tray and side rails!), then verifies a uniform matte-black 4-sided
/// backplate halo, bilateral symmetry, dark interior cutout, and sharp printed stroke edges.
/// Returns `(detected, cx_norm, size_norm, est_dist_mm, box_x0, box_y0, box_s)`.
fn detect_native_charger_marker(rgb: &[u8], gray: &[u8], w: usize, h: usize) -> (bool, f32, f32, f32, usize, usize, usize) {
    let mut integ = vec![0u32; (w + 1) * (h + 1)];
    for y in 0..h {
        let mut row_sum = 0u32;
        for x in 0..w {
            row_sum += gray[y * w + x] as u32;
            integ[(y + 1) * (w + 1) + (x + 1)] = integ[y * (w + 1) + (x + 1)] + row_sum;
        }
    }

    let box_r = 18usize;
    let mut bright = vec![false; w * h];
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
            bright[y * w + x] = v > 36 && v > mean + 20;
        }
    }

    let focal_px = (w as f32 * 0.5) / (crate::charger_pose::POSE_HFOV_RAD * 0.5).tan();
    let mut visited = vec![false; w * h];
    let mut stack = Vec::with_capacity(512);
    let mut best_score = 0.0f32;
    let mut best_cx = 0.0f32;
    let mut best_sz = 0.0f32;
    let mut best_dist = 0.0f32;
    let mut best_box = (0usize, 0usize, 0usize);

    for sy in (h / 6)..((h * 88) / 100) {
        for sx in 8..(w - 8) {
            let start = sy * w + sx;
            if !bright[start] || visited[start] {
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
                if count > 8000 {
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
                        if bright[idx] && !visited[idx] {
                            visited[idx] = true;
                            stack.push((nx, ny));
                        }
                    }
                }
            }

            let iw = max_x - min_x + 1;
            let ih = max_y - min_y + 1;
            // At 320x240 (112deg HFOV, fx=108px), the ~30mm white charger icon is ~5px wide at 65cm
            // and ~100px wide at 10cm — allow 5..=126px so Vector locks onto his dock from across the room to nose-in!
            if iw < 5 || ih < 5 || iw > 126 || ih > 126 {
                continue;
            }
            let aspect = iw as f32 / ih as f32;
            if aspect < 0.62 || aspect > 1.58 {
                continue;
            }

            // Expand outward by a tight 20% halo (stays squarely on the black backplate around the icon!)
            let pad_x = (iw / 5).max(2).min(10);
            let pad_y = (ih / 5).max(2).min(10);
            if min_x < pad_x || min_y < pad_y || max_x + pad_x >= w || max_y + pad_y >= h {
                continue;
            }
            let bx0 = min_x - pad_x;
            let bx1 = max_x + pad_x;
            let by0 = min_y - pad_y;
            let by1 = max_y + pad_y;

            let strip_mean = |x0: usize, x1: usize, y0: usize, y1: usize| -> f32 {
                let mut s = 0u32;
                let mut n = 0u32;
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        s += gray[y * w + x] as u32;
                        n += 1;
                    }
                }
                s as f32 / n.max(1) as f32
            };

            let top_m = strip_mean(bx0, bx1, by0, min_y.saturating_sub(1));
            let bot_m = strip_mean(bx0, bx1, max_y + 1, by1);
            let lft_m = strip_mean(bx0, min_x.saturating_sub(1), by0, by1);
            let rgt_m = strip_mean(max_x + 1, bx1, by0, by1);
            let side_max = top_m.max(bot_m).max(lft_m).max(rgt_m);
            let side_min = top_m.min(bot_m).min(lft_m).min(rgt_m);
            if side_max > 82.0 || (side_max - side_min) > 28.0 {
                continue;
            }
            let surround_mean = 0.25 * (top_m + bot_m + lft_m + rgt_m);

            // Inspect inside the bright icon:
            // - monochrome white/gray neutrality (rejects colorful Christmas tree lights / LEDs!)
            // - real hollow dark interior at the center (rejects solid glowing light bulbs!)
            // - bilateral symmetry & crisp printed stroke edges
            let bright_cut = surround_mean + 28.0;
            let dark_cut = surround_mean + 16.0;
            let mut inner_bright = 0u32;
            let mut inner_bright_sum = 0u32;
            let mut inner_chroma_sum = 0u32;
            let mut inner_dark = 0u32;
            let mut sym_diff = 0u32;
            let mut sym_n = 0u32;
            let mut sharp_edges = 0u32;
            let mut edge_bright = [0u32; 4]; // top, bot, lft, rgt border bands
            let mut edge_total = [0u32; 4];
            let inner_px = (iw * ih) as u32;

            // Core interior box (center ~30%x30% where the charger home icon is HOLLOW dark,
            // whereas any solid light bulb / LED / specular reflection is maximally BRIGHT!)
            let hx0 = (iw * 35) / 100;
            let hx1 = ((iw * 65) / 100).max(hx0 + 1).min(iw);
            let hy0 = (ih * 40) / 100;
            let hy1 = ((ih * 68) / 100).max(hy0 + 1).min(ih);
            let mut hole_sum = 0u32;
            let mut hole_min = 255u32;
            let mut hole_n = 0u32;

            for dy in 0..ih {
                let py = min_y + dy;
                for dx in 0..iw {
                    let px = min_x + dx;
                    let idx = py * w + px;
                    let v = gray[idx] as u32;
                    let vf = v as f32;
                    let is_br = vf >= bright_cut;
                    if is_br {
                        inner_bright += 1;
                        inner_bright_sum += v;
                        let ri = idx * 3;
                        if ri + 2 < rgb.len() {
                            let r = rgb[ri];
                            let g = rgb[ri + 1];
                            let b = rgb[ri + 2];
                            let chroma = r.max(g).max(b) - r.min(g).min(b);
                            inner_chroma_sum += chroma as u32;
                        }
                    } else if vf <= dark_cut {
                        inner_dark += 1;
                    }
                    if dy < 2 { edge_total[0] += 1; if is_br { edge_bright[0] += 1; } }
                    if dy + 2 >= ih { edge_total[1] += 1; if is_br { edge_bright[1] += 1; } }
                    if dx < 2 { edge_total[2] += 1; if is_br { edge_bright[2] += 1; } }
                    if dx + 2 >= iw { edge_total[3] += 1; if is_br { edge_bright[3] += 1; } }
                    if dx >= hx0 && dx < hx1 && dy >= hy0 && dy < hy1 {
                        hole_sum += v;
                        hole_min = hole_min.min(v);
                        hole_n += 1;
                    }
                    if dx < iw / 2 {
                        let mv = gray[py * w + (min_x + iw - 1 - dx)] as i32;
                        sym_diff += (v as i32 - mv).unsigned_abs();
                        sym_n += 1;
                    }
                    let gx = (v as i32 - gray[py * w + px.saturating_sub(1)] as i32).unsigned_abs();
                    let gy = (v as i32 - gray[py.saturating_sub(1) * w + px] as i32).unsigned_abs();
                    if gx + gy >= 22 {
                        sharp_edges += 1;
                    }
                }
            }

            let min_bright = if iw < 8 { 4 } else if iw < 10 { 6 } else { 12 };
            let min_dark = if iw < 8 { 1 } else if iw < 10 { 2 } else { 6 };
            if inner_bright < min_bright || inner_dark < min_dark || hole_n == 0 {
                continue;
            }
            let bright_mean = inner_bright_sum as f32 / inner_bright as f32;
            let mean_chroma = inner_chroma_sum as f32 / inner_bright as f32;
            let hole_mean = hole_sum as f32 / hole_n as f32;
            let contrast = bright_mean - surround_mean;
            let sym_err = sym_diff as f32 / sym_n.max(1) as f32;
            let sym_norm = sym_err / contrast.max(30.0);
            let dark_frac = inner_dark as f32 / inner_px.max(1) as f32;
            let edge_frac = sharp_edges as f32 / inner_px.max(1) as f32;

            // Reject colored light bulbs (chroma > 22), solid glowing dots (no hollow dark center!),
            // and open-sided bulb pairs/glare streaks (all 4 icon border sides must be bright!)
            let has_hollow_center =
                (bright_mean - hole_mean) >= 20.0 && (hole_min as f32) <= surround_mean + 38.0;
            let closed_4_sides = (0..4)
                .all(|s| edge_bright[s] as f32 / edge_total[s].max(1) as f32 >= 0.35);

            if mean_chroma <= 22.0
                && has_hollow_center
                && closed_4_sides
                && contrast >= 34.0
                && dark_frac >= 0.06
                && sym_norm < 0.38
                && edge_frac >= 0.07
            {
                let score = contrast * 0.9 + (0.55 - sym_norm) * 90.0 + (85.0 - surround_mean) * 0.4;
                if score > best_score {
                    best_score = score;
                    let bw = bx1 - bx0 + 1;
                    let bh = by1 - by0 + 1;
                    best_cx = ((min_x as f32 + iw as f32 * 0.5) / w as f32) * 2.0 - 1.0;
                    best_sz = bw as f32 / w as f32;
                    // White outer square is ~52 mm wide on Vector 2.0's charger backplate
                    best_dist = ((52.0 * focal_px) / iw as f32).clamp(80.0, 1400.0);
                    best_box = (bx0, by0, bw.max(bh));
                }
            }
        }
    }

    (best_score > 78.0, best_cx, best_sz, best_dist, best_box.0, best_box.1, best_box.2)
}

/// Optional printable HTML page of `tag36h11` AprilTags (not required — tag-free visual memory works automatically!).
pub fn render_printable_apriltags_html() -> String {
    let labels = [
        "ID 0 — Charger Dock (Optional)",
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
<html><head><meta charset="utf-8"><title>Vector Brain — Optional Printable tag36h11 AprilTags</title>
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
<h1>Vector Brain — Optional Baseboard AprilTags (tag36h11, 48mm)</h1>
<p>Print at actual size (100%). Each black square must measure 48 mm across. Keep the full 6 mm white margin. For docking, center ID 0 directly above the factory symbol and keep the ramp clear.</p>
<button class="no-print" onclick="window.print()">Print Sheet</button>
<div class="grid">{cards}</div>
</body></html>"#
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthesize_tag_gray(w: usize, h: usize, code: u64, x0: usize, y0: usize, cell: usize, rot: usize) -> Vec<u8> {
        let mut gray = vec![220u8; w * h];
        let mut bits = [false; 36];
        for i in 0..36 {
            bits[i] = ((code >> (35 - i)) & 1) == 1;
        }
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
    fn only_a_small_dim_print_can_supply_a_search_cue() {
        let image = |code, cell, scale| {
            let mut g = synthesize_tag_gray(400, 300, code, 188, 138, cell, 0);
            for v in &mut g { *v /= scale; }
            DynamicImage::ImageLuma8(image::GrayImage::from_raw(400, 300, g).unwrap())
        };
        let code = TAG36H11_CODES[0];
        let img = image(code, 3, 9);
        let t = resample::small_print(&img.to_luma8(), 0., false).expect("small print");
        assert_eq!((t.id, t.paired, t.exposures), (0, false, 1));
        assert!(t.contrast_recovered && t.cx_norm.abs() < 0.02);
        assert!(resample::small_print(&image(code, 6, 9).to_luma8(), 0., false).is_none());
        assert!(resample::small_print(&image(code, 3, 1).to_luma8(), 0., false).is_none());
        assert!(resample::small_print(&image(TAG36H11_CODES[1], 3, 9).to_luma8(), 0., false).is_none());
        assert!(resample::small_print(&image(code ^ 3, 3, 9).to_luma8(), 0., false).is_none());
        let gray = vec![0; 320*240];
        let mut view = analyze_rgb_gray(&vec![0; 3*320*240], &gray, 320, 240, 0., &[]);
        retry_print(&mut view, &img, 0., DimRetry::None, None);
        retry_print(&mut view, &img, 0., DimRetry::CheckPlate, None);
        assert!(!view.charger_detected);
        retry_print(&mut view, &img, 0., DimRetry::FindPrint, None);
        assert!(view.charger_detected && view.charger_source == "apriltag");
        assert!(view.charger_pose_3d.is_none() && view.tray.is_none());
    }

    #[test]
    fn two_native_views_supply_at_most_one_unpaired_observation() {
        use vector_proto::camera_stamp::CameraStamp;
        let stamp = |i: u32| CameraStamp {
            frame_id: i,
            acquired_ms: i as u64 * 200,
            sensor_timestamp: i as u64 * 100,
        };
        let frame = |code, shift: usize, pitch, stamp| {
            let mut g = synthesize_tag_gray(400, 300, code, 188 + shift, 138, 3, 0);
            for v in &mut g { *v /= 9; }
            resample::PrintFrame::new(image::GrayImage::from_raw(400, 300, g).unwrap(), pitch, stamp)
        };
        let code = TAG36H11_CODES[0];
        let previous = || frame(code, 0, 0., stamp(1));
        let t = frame(code, 0, 0., stamp(2)).combine(previous()).expect("a pair");
        assert_eq!((t.id, t.paired, t.exposures), (0, false, 2));
        for bad in [
            stamp(1), stamp(3),
            CameraStamp { sensor_timestamp: 100, ..stamp(2) },
            CameraStamp { frame_id: 1, ..stamp(2) },
            CameraStamp { acquired_ms: 190, ..stamp(2) },
        ] {
            assert!(frame(code, 0, 0., bad).combine(previous()).is_none());
        }
        assert!(frame(code, 0, 0.025, stamp(2)).combine(previous()).is_none());
        assert!(frame(code, 32, 0., stamp(2)).combine(previous()).is_none());
        for wrong in [TAG36H11_CODES[1], code ^ 3] {
            assert!(frame(wrong, 0, 0., stamp(2)).combine(frame(wrong, 0, 0., stamp(1))).is_none());
        }
    }

    #[test]
    fn motion_or_missing_stamps_clear_the_resized_burst_too() {
        use vector_proto::{camera_stamp::CameraStamp, FlashlightMode::FullWhite};
        let first = CameraStamp { frame_id: 10, sensor_timestamp: 200, acquired_ms: 600 };
        let second = CameraStamp { frame_id: 11, sensor_timestamp: 220, acquired_ms: 800 };
        for case in 0..6 {
            let mut history = CaptureHistory::default();
            for ms in (0..=850).step_by(50) {
                let moved = case == 1 && ms == 550;
                history.record(ms, [0; 4], 0., if moved { 9. } else { 0. }, FullWhite, true);
            }
            let mut st = FrameStacker::default();
            assert!(st.begin_exposure((case != 5).then_some(first)));
            st.push_and_stack(vec![2; 12], vec![2; 4], 2, 2, true);
            let next = match case {
                2 => None,
                3 => Some(CameraStamp { frame_id: 9, ..second }),
                4 => Some(CameraStamp { sensor_timestamp: 200, ..second }),
                _ => Some(second),
            };
            st.check_exposures(&history, next);
            assert_eq!(st.buf.len(), usize::from(case == 0));
            if case != 5 {
                assert!(!st.begin_exposure(Some(first)));
            }
        }
    }

    #[test]
    fn a_native_burst_needs_two_unread_frames_in_the_same_search() {
        use vector_proto::camera_stamp::CameraStamp;
        let mut st = FrameStacker::default();
        let mut read = |i: u32, retry: DimRetry, corrupt: &[usize]| {
            let mut g = synthesize_tag_gray(400, 300, TAG36H11_CODES[0], 188, 138, 3, 0);
            for v in &mut g { *v /= 9; }
            // Make different cells cross the decision threshold on
            // each exposure. Neither input can decode on its own.
            for &bit in corrupt {
                for dx in 0..3 {
                    for dy in 0..3 {
                        let x = 188 + (1 + bit % 6) * 3 + dx;
                        let y = 138 + (1 + bit / 6) * 3 + dy;
                        let v = &mut g[y * 400 + x];
                        *v = if *v < 12 { 16 } else { 10 };
                    }
                }
            }
            let raw = image::GrayImage::from_raw(400, 300, g).unwrap();
            assert!(resample::small_print(&raw, 0., false).is_none());
            let gray = vec![0; 320 * 240];
            let mut view = analyze_rgb_gray(&vec![0; 3*320*240], &gray, 320, 240, 0., &[]);
            st.begin_exposure(Some(CameraStamp {
                frame_id: i, acquired_ms: i as u64 * 160, sensor_timestamp: i as u64 * 220,
            }));
            retry_print(&mut view, &DynamicImage::ImageLuma8(raw), 0., retry, Some(&mut st));
            assert!(view.charger_pose_3d.is_none() && view.tray.is_none());
            if i == 4 {
                assert_eq!(st.print_read(), PrintRead::Pair);
            } else if retry != DimRetry::FindPrint {
                assert_eq!(st.print_read(), PrintRead::Skipped);
            }
            view.tags.first().map(|t| (t.id, t.exposures))
        };
        let a = &[6, 8, 10];
        let b = &[25, 27, 29];
        assert_eq!(read(1, DimRetry::FindPrint, a), None);
        assert_eq!(read(2, DimRetry::None, b), None);
        assert_eq!(read(3, DimRetry::FindPrint, a), None);
        assert_eq!(read(4, DimRetry::FindPrint, b), Some((0, 2)));
        assert_eq!(read(5, DimRetry::FindPrint, a), None);
        assert_eq!(read(6, DimRetry::CheckPlate, b), None);
        assert_eq!(read(7, DimRetry::FindPrint, a), None);
    }

    #[test]
    fn pixel_centre_retry_requires_exact_id_and_the_current_distant_house() {
        // Supply a measured house and deliberately omit the first code lookup.
        // Exercise the retry in isolation, including its denoised decoder.
        let sample = |code, x| {
            let mut data = synthesize_tag_gray(400, 300, code, x, 85, 4, 0);
            data[124 * 400..].fill(20);
            for y in 0usize..38 {
                for x in 0usize..38 {
                    let outline = !(4..34).contains(&x) || !(4..34).contains(&y);
                    let roof = (9..20).contains(&y) && x.abs_diff(19) <= y - 7;
                    let posts = (18..27).contains(&y)
                        && ((12..17).contains(&x) || (22..27).contains(&x));
                    if outline || roof || posts {
                        data[(131 + y) * 400 + 181 + x] = 195;
                    }
                }
            }
            let img = DynamicImage::ImageLuma8(image::GrayImage::from_raw(400, 300, data).unwrap());
            let (_, gray) = downscale_rgb_gray(&img, 320, 240);
            let house = crate::charger_outline::localize(&gray, 320, 240, 0.).expect("house");
            (img, gray, house)
        };
        let zero = TAG36H11_CODES[0];
        let (img, gray, house) = sample(zero, 184);
        let t = resample::print(&img, &gray, 0., house).expect("valid distant pair");
        assert_eq!((t.id, t.bit_errors, t.exposures, t.paired), (0, 0, 1, true));
        let mut close = house;
        close.dist_mm = 150.;
        assert!(resample::print(&img, &gray, 0., close).is_none());
        assert!(resample::print(&img, &vec![20; 320 * 240], 0., house).is_none());
        let mut shifted = house;
        shifted.corners_px[0].0 += 1.;
        assert!(resample::print(&img, &gray, 0., shifted).is_none());
        for (code, x) in [(TAG36H11_CODES[1], 184), (zero ^ 1, 184), (zero, 120)] {
            let (img, gray, house) = sample(code, x);
            assert!(resample::print(&img, &gray, 0., house).is_none());
        }
    }

    #[test]
    fn detects_tag36h11_across_ids_and_all_four_rotations() {
        for tag_id in 0..16 {
            for rot in 0..4 {
                let gray = synthesize_tag_gray(320, 240, TAG36H11_CODES[tag_id], 110, 70, 8, rot);
                let tags = detect_apriltags(&gray, 320, 240);
                assert!(tags.iter().any(|t| t.id == tag_id as u16));
            }
        }
    }

    #[test]
    fn wrong_code_layout_and_three_corrupted_cells_are_not_a_dock_id() {
        for word in [0xd7e00984b, TAG36H11_CODES[0] ^ 7] {
            let gray = synthesize_tag_gray(320, 240, word, 104, 80, 5, 0);
            assert!(detect_apriltags(&gray, 320, 240).is_empty());
        }
        let gray = synthesize_tag_gray(320, 240, TAG36H11_CODES[0] ^ 3, 104, 80, 5, 3);
        let tags = detect_apriltags(&gray, 320, 240);
        assert_eq!(tags.len(), 1);
        let ui = tags[0].to_ui();
        assert_eq!((ui.id, ui.bit_errors), (0, 2));
        assert!(ui.quad.unwrap().iter().all(|&(x,y)| (0.3..0.5).contains(&x) && (0.3..0.55).contains(&y)));
    }

    #[test]
    fn reference_dock_artwork_has_the_published_rows_and_calibrated_scale() {
        // Independent rows from AprilRobotics/apriltag-imgs tag36_11_00000.
        // Do not generate this fixture with the sheet renderer's table.
        let mut gray = vec![87; 320 * 240];
        let rows = [0x00u8, 0x6a, 0x3a, 0x30, 0x50, 0x2c, 0x08, 0x00];
        for (r, bits) in rows.into_iter().enumerate() {
            for c in 0..8 {
                let value = if bits & (128 >> c) != 0 { 87 } else { 9 };
                for y in 64+r*4..68+r*4 {
                    gray[y*320+144+c*4..y*320+148+c*4].fill(value);
                }
            }
        }
        let tags = detect_apriltags(&gray, 320, 240);
        assert_eq!(tags.len(), 1);
        assert_eq!((tags[0].id, tags[0].bit_errors), (0, 0));
        assert!((tags[0].dist_mm - 240.).abs() < 4.);
        assert!(tags[0].bearing_rad.abs() < 0.01);
        let result = analyze_rgb_gray(&gray.iter().flat_map(|v| [*v;3]).collect::<Vec<_>>(),
            &gray, 320, 240, 0., &[]);
        assert_eq!(result.charger_source, "apriltag");
        assert!(result.charger_pose_3d.is_some());
        assert!(result.tray.is_none());
    }

    #[test]
    fn low_contrast_recovery_is_limited_to_the_dock_and_preserves_raw_pixels() {
        for id in [0, 3] {
            let mut gray = synthesize_tag_gray(320, 240, TAG36H11_CODES[id], 140, 76, 5, 0);
            for (i, v) in gray.iter_mut().enumerate() {
                let dither = ((17 * i + 5 * (i / 320)) % 5) as u8;
                *v = if *v < 100 { 6 } else { 20 } + dither;
            }
            assert!(detect_apriltags(&gray, 320, 240).is_empty());
            let rgb = gray.iter().flat_map(|v| [*v;3]).collect::<Vec<_>>();
            let v = analyze_rgb_gray(&rgb, &gray, 320, 240, 0.2, &[]);
            assert_eq!(v.charger_source == "apriltag", id == 0);
            assert_eq!(v.tags.len(), usize::from(id == 0));
            assert!(v.tags.iter().all(|t| t.to_ui().contrast_recovered));
            assert_eq!(v.flow_thumb, OpticalFlowTracker::extract_thumb(&gray, 320, 240));
        }
    }

    #[test]
    fn native_pixels_can_supply_only_a_complete_independent_house() {
        // Present a clean ID in the 320x240 pass but leave the house
        // absent so this tests the second raster unconditionally.
        let tag = synthesize_tag_gray(320, 240, TAG36H11_CODES[0], 140, 48, 5, 0);
        let rgb: Vec<u8> = tag.iter().flat_map(|&v| [v; 3]).collect();
        for defect in 0..9 {
            let mut v = analyze_rgb_gray(&rgb, &tag, 320, 240, 0., &[]);
            assert_eq!(v.charger_source, "apriltag");
            assert!(!v.tags[0].paired);
            let mut src = image::GrayImage::from_pixel(400, 300, image::Luma([12]));
            for y in 0..55u32 {
                for x in 0..55u32 {
                    let rim = x < 5 || x >= 50 || y < 5 || y >= 50;
                    let post = (27..39).contains(&y)
                        && ((defect != 1 && (17..23).contains(&x))
                            || (defect != 2 && (32..38).contains(&x)));
                    let roof = defect != 3 && (15..27).contains(&y) && x.abs_diff(27) <= y - 12;
                    if rim && (defect != 4 || x > 5) || (defect != 5 && (post || roof)) {
                        let x0 = if defect == 6 { 203 } else { 172 };
                        src.put_pixel(x0+x, 120+y, image::Luma([56]));
                    }
                }
            }
            if defect == 7 { v.tags[0].bit_errors = 1; }
            if defect == 8 { v.tags[0].id = 3; }
            let before = v.charger_pose_3d;
            retry_house(&mut v, &DynamicImage::ImageLuma8(src), &tag, 0., false);
            assert_eq!(v.tags[0].paired, defect == 0, "defect {defect}");
            if defect == 0 {
                let p = v.charger_pose_3d.unwrap();
                assert!(v.charger_cx_norm.abs() < 0.012 && p.tx_mm.abs() < 2.);
                assert!((p.tz_mm - 189.).abs() < 6., "{p:?}");
                assert!((p.corners_px[0].0 - 137.).abs() < 2.);
            } else {
                assert_eq!(v.charger_pose_3d.map(|p| p.corners_px), before.map(|p| p.corners_px));
            }
        }
    }

    #[test]
    fn dark_backplate_retry_only_uses_the_same_print_and_an_intact_house() {
        use image::imageops::FilterType::Nearest;
        let mut gray = synthesize_tag_gray(320, 240, TAG36H11_CODES[0], 140, 48, 5, 0);
        for v in &mut gray {
            *v = if *v > 100 { 22 } else { 2 };
        }
        gray[320*94..].fill(2);
        let rgb: Vec<u8> = gray.iter().flat_map(|&v| [v; 3]).collect();
        let seed = analyze_rgb_gray(&rgb, &gray, 320, 240, 0., &[]);
        assert_eq!(seed.charger_source, "apriltag");
        let tag = &seed.tags[0];
        assert!(!tag.paired);
        for case in 0..9 {
            let mut first = tag.clone();
            let mut paper = gray.clone();
            if case == 1 { first.id = 5; }
            if case == 2 { first.paired = true; }
            if case == 3 { first.bit_errors = 2; }
            if case == 4 { first.corners_px[2].1 += 5.; }
            if case == 5 { paper[..320*94].fill(6); }
            if case == 6 {
                for y in 53..58 {
                    for x in 145..150 {
                        let v = &mut paper[320*y+x];
                        *v = 24 - *v;
                    }
                }
            }
            let left = if case == 7 { 170 } else { 138 };
            for y in 0usize..44 {
                for x in 0usize..44 {
                    let rim = x < 4 || x >= 40 || y < 4 || y >= 40;
                    let post = (22..31).contains(&y)
                        && ((14..18).contains(&x) || (26..30).contains(&x));
                    let roof = (12..22).contains(&y) && x.abs_diff(22) <= y - 10;
                    if rim || (case != 8 && (post || roof)) {
                        paper[(96+y)*320 + left+x] = 17;
                    }
                }
            }
            let low = image::GrayImage::from_raw(320,240,paper.clone()).unwrap();
            let img = DynamicImage::ImageLuma8(image::imageops::resize(&low,400,300,Nearest));
            let shadow = resample::shadow_pair(&img, &paper, Some(&first), 0.);
            assert_eq!(shadow.is_some(), case == 0, "shadow case {case}");
            if case == 0 {
                let (decoded, plate) = resample::shadow_pair(&img, &paper, None, 0.).unwrap();
                assert!(decoded.paired && decoded.contrast_recovered && decoded.bit_errors == 0);
                assert!(plate.tx_mm.abs() < 2.);
                let mut blank = paper.clone();
                blank[..320*94].fill(9);
                assert!(resample::shadow_pair(&img, &blank, None, 0.).is_none());
            }
            let result = resample::dim_house(&img, &paper, &first, 0.);
            assert_eq!(result.is_some(), case == 0, "case {case}");
            if let Some((code, p)) = result {
                assert_eq!((code.id, code.bit_errors, code.exposures), (0, 0, 1));
                assert!(code.contrast_recovered);
                assert!(p.reproj_err_px <= 1.35 && p.tx_mm.abs() < 2.);
                let raw = paper.iter().flat_map(|&v| [v; 3]).collect::<Vec<_>>();
                let mut view = analyze_rgb_gray(&raw, &paper, 320, 240, 0., &[]);
                assert!(!view.tags[0].paired);
                let thumb = view.flow_thumb.clone();
                let rays = view.obstacle_rays_mm;
                retry_house(&mut view, &img, &paper, 0., false);
                assert!(!view.tags[0].paired);
                retry_house(&mut view, &img, &paper, 0., true);
                assert_eq!(view.tags.len(), 1);
                assert!(view.tags[0].paired && view.tags[0].contrast_recovered);
                assert_eq!(view.flow_thumb, thumb);
                assert_eq!(view.obstacle_rays_mm, rays);
                assert_eq!(view.charger_pose_3d.unwrap().corners_px, p.corners_px);
            }
        }
    }

    #[test]
    fn antialias_retry_needs_the_same_exact_print_and_a_complete_backplate() {
        let tag = synthesize_tag_gray(320, 240, TAG36H11_CODES[0], 140, 48, 5, 0);
        let rgb: Vec<u8> = tag.iter().flat_map(|&v| [v; 3]).collect();
        for case in 0..6 {
            let mut v = analyze_rgb_gray(&rgb, &tag, 320, 240, 0., &[]);
            let first = &mut v.tags[0];
            // The native, non-filtered retry does not run for a noisy code.
            first.bit_errors = 1;
            if case == 1 { first.id = 2; }
            if case == 2 { first.corners_px[3].0 -= 5.0; }
            let id = if case == 3 { 3 } else { 0 };
            let mut paper = synthesize_tag_gray(320, 240, TAG36H11_CODES[id], 140, 48, 5, 0);
            if case == 4 {
                for y in 53..58 {
                    for x in 145..150 {
                        let val = &mut paper[320*y + x];
                        *val = 255 - *val;
                    }
                }
            }
            paper[320*94..].fill(12);
            for y in 0usize..44 {
                for x in 0usize..44 {
                    let rim = x < 4 || x >= 40 || y < 4 || y >= 40;
                    let post = (22..31).contains(&y)
                        && ((14..18).contains(&x) || (26..30).contains(&x));
                    let roof = (12..22).contains(&y) && x.abs_diff(22) <= y - 10;
                    if rim || (case != 5 && (post || roof)) {
                        paper[(96+y)*320 + 138+x] = 104;
                    }
                }
            }
            let img = image::GrayImage::from_raw(320,240,paper).unwrap();
            let raw = image::imageops::resize(&img,400,300,image::imageops::FilterType::Nearest);
            let old = v.charger_pose_3d.map(|p| p.corners_px);
            retry_house(&mut v, &DynamicImage::ImageLuma8(raw), &tag, 0., false);
            assert_eq!(v.tags.len(), 1);
            assert_eq!(v.tags[0].exposures, 1);
            assert_eq!(v.tags[0].paired, case == 0, "case {case}");
            if case == 0 {
                assert_eq!(v.tags[0].bit_errors, 0);
                let p = v.charger_pose_3d.unwrap();
                assert!(p.reproj_err_px <= 1.35 && p.tx_mm.abs() < 2.);
            } else {
                assert_eq!(v.tags[0].bit_errors, 1);
                assert_eq!(v.charger_pose_3d.map(|p| p.corners_px), old);
            }
        }
    }

    #[test]
    fn a_tag_consumes_the_burst_and_frame_gaps_break_it() {
        use vector_proto::camera_stamp::CameraStamp;
        let mut st = FrameStacker::default();
        let mut stamp = CameraStamp { frame_id: 10, sensor_timestamp: 9000, acquired_ms: 600 };
        assert!(st.begin_exposure(Some(stamp)));
        st.push_and_stack(vec![0; 12], vec![0; 4], 2, 2, true);
        stamp.acquired_ms += 1;
        assert!(!st.begin_exposure(Some(stamp)));
        assert_eq!(st.buf.len(), 1);
        stamp.frame_id += 1;
        stamp.acquired_ms += 520;
        assert!(st.begin_exposure(Some(stamp)));
        assert!(st.buf.is_empty());

        let gray = synthesize_tag_gray(320, 240, TAG36H11_CODES[0], 140, 76, 5, 0);
        let mut bytes = Vec::new();
        image::codecs::jpeg::JpegEncoder::new_with_quality(&mut bytes, 92)
            .encode(&gray, 320, 240, image::ExtendedColorType::L8).unwrap();
        for _ in 0..2 {
            let v = analyze_jpeg_stacked(&bytes, 0., &[], Some(&mut st), true).unwrap();
            assert_eq!(v.tags[0].id, 0);
            assert_eq!(v.tags[0].exposures, 1);
            assert!(!v.tags[0].contrast_recovered);
            assert!(st.buf.is_empty());
        }
    }

    #[test]
    fn detects_native_charger_home_chevron() {
        let (w, h) = (320, 240);
        let mut gray = vec![140u8; w * h];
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
        let rgb: Vec<u8> = gray.iter().flat_map(|&v| [v, v, v]).collect();
        let (detected, cx, sz, dist, _, _, _) = detect_native_charger_marker(&rgb, &gray, w, h);
        assert!(detected);
        assert!(cx.abs() < 0.15);
        assert!(sz > 0.08);
        assert!(dist > 80.0 && dist < 800.0);
    }

    #[test]
    fn detects_native_charger_in_dim_flashlight_lighting() {
        let (w, h) = (320, 240);
        // Simulate a dim room illuminated only by Vector's white LCD visor (background 65, black plastic 24, white chevron 82)
        let mut gray = vec![65u8; w * h];
        for y in 110..150 {
            for x in 140..180 {
                gray[y * w + x] = 24;
            }
        }
        for y in 118..142 {
            for x in 148..172 {
                gray[y * w + x] = 82;
            }
        }
        for y in 126..136 {
            for x in 156..164 {
                gray[y * w + x] = 24;
            }
        }
        let rgb: Vec<u8> = gray.iter().flat_map(|&v| [v, v, v]).collect();
        let (detected, cx, sz, dist, _, _, _) = detect_native_charger_marker(&rgb, &gray, w, h);
        assert!(detected, "expected adaptive contrast detector to find charger in dim light");
        assert!(cx.abs() < 0.15);
        assert!(sz > 0.08);
        assert!(dist > 80.0 && dist < 800.0);
    }

    #[test]
    fn rejects_open_top_lift_frame_with_blurry_floor_glare() {
        let (w, h) = (320, 240);
        // Simulate Vector's black U-shaped lift framing a bright symmetric floor reflection
        let mut gray = vec![55u8; w * h];
        // Left, right, and bottom lift bars (open top!)
        for y in 40..195 {
            for x in 55..78 { gray[y * w + x] = 15; }
            for x in 242..265 { gray[y * w + x] = 15; }
        }
        for y in 165..195 {
            for x in 55..265 { gray[y * w + x] = 15; }
        }
        // Soft Gaussian-like floor glare in center
        for y in 95..160 {
            for x in 115..205 {
                let d2 = ((x as f32 - 160.0).powi(2) + (y as f32 - 128.0).powi(2)) / 900.0;
                gray[y * w + x] = (55.0 + 140.0 * (-d2).exp()).clamp(0.0, 255.0) as u8;
            }
        }
        let rgb: Vec<u8> = gray.iter().flat_map(|&v| [v, v, v]).collect();
        let (detected, _, _, _, _, _, _) = detect_native_charger_marker(&rgb, &gray, w, h);
        assert!(!detected, "lift frame + floor reflection must NOT trigger charger detection");
    }

    #[test]
    fn visual_fingerprint_matches_under_lighting_change_and_yaw_shift() {
        let (w, h) = (320, 240);
        let mut rgb1 = vec![0u8; w * h * 3];
        let mut g1 = vec![0u8; w * h];
        let mut rgb2 = vec![0u8; w * h * 3];
        let mut g2 = vec![0u8; w * h];

        // Synthetic room scene (vertical stripes + chair leg + doorway)
        let scene = |x: usize, y: usize| -> (u8, u8, u8) {
            if x > 80 && x < 110 && y > 40 { (40, 30, 20) } // dark chair leg
            else if x > 200 && x < 260 && y < 160 { (210, 195, 170) } // bright doorway
            else { (120, 100, 80) } // warm wood floor/wall
        };

        for y in 0..h {
            for x in 0..w {
                let (r, g, b) = scene(x, y);
                let i = (y * w + x) * 3;
                rgb1[i] = r; rgb1[i + 1] = g; rgb1[i + 2] = b;
                g1[y * w + x] = g;

                // Scene 2: shifted horizontally by 20px (1 column) AND 30% dimmer lighting!
                let sx = (x + 20).min(w - 1);
                let (r2, g2v, b2) = scene(sx, y);
                rgb2[i] = (r2 as f32 * 0.7) as u8;
                rgb2[i + 1] = (g2v as f32 * 0.7) as u8;
                rgb2[i + 2] = (b2 as f32 * 0.7) as u8;
                g2[y * w + x] = (g2v as f32 * 0.7) as u8;
            }
        }

        let fp1 = VisualFingerprint::extract(&rgb1, w, h, &g1);
        let fp2 = VisualFingerprint::extract(&rgb2, w, h, &g2);
        let (sim, yaw_off) = fp1.similarity_with_yaw(&fp2);
        assert!(sim > 0.88, "expected strong visual match under dimmer+shifted view, got {}", sim);
        assert!(yaw_off.abs() > 0.05 && yaw_off.abs() < 0.30, "expected ~1-col yaw offset, got {}", yaw_off);
    }

    #[test]
    fn monocular_floor_scanner_detects_obstacle_wall() {
        let (w, h) = (320, 240);
        // Smooth uniform floor (110) below y=170, dark wall/baseboard (25) above y=170
        let mut gray = vec![110u8; w * h];
        for y in 0..170 {
            for x in 0..w {
                gray[y * w + x] = 25;
            }
        }
        let rays = scan_floor_obstacles(&gray, w, h, 0.0);
        let detected = rays.iter().filter(|r| r.is_some()).count();
        assert!(detected >= 12, "expected obstacle boundary across wide FOV, got {}", detected);
        let mid = rays[8].unwrap();
        assert!(mid > 100.0 && mid < 450.0, "expected reasonable range mm, got {}", mid);
    }

    #[test]
    fn rejects_christmas_tree_lights_and_solid_bulbs() {
        let (w, h) = (320, 240);
        let mut rgb = vec![14u8; w * h * 3];
        let mut gray = vec![14u8; w * h];
        // Draw solid glowing round bulbs (both warm-white & colored) against dark tree foliage
        for &(cx, cy, r_rad, col) in &[
            (205isize, 110isize, 4isize, [255u8, 250, 240]),
            (220, 128, 5, [255, 190, 40]),
            (195, 132, 4, [60, 230, 80]),
            (212, 95, 3, [245, 245, 245]),
        ] {
            for dy in -r_rad..=r_rad {
                for dx in -r_rad..=r_rad {
                    if dx * dx + dy * dy <= r_rad * r_rad {
                        let x = (cx + dx) as usize;
                        let y = (cy + dy) as usize;
                        let idx = y * w + x;
                        rgb[idx * 3] = col[0];
                        rgb[idx * 3 + 1] = col[1];
                        rgb[idx * 3 + 2] = col[2];
                        gray[idx] = ((col[0] as u32 * 77 + col[1] as u32 * 150 + col[2] as u32 * 29) >> 8) as u8;
                    }
                }
            }
        }
        let (hit, cx, _, _, _, _, _) = detect_native_charger_marker(&rgb, &gray, w, h);
        assert!(!hit, "solid tree bulbs must NOT false-trigger charger detector (cx={})", cx);
        let enh = enhance_low_light_curve(&gray, w, h);
        let (ncc_hit, ncc_cx, _, _, _, _, _) = detect_charger_ncc(&rgb, &gray, &enh, w, h);
        assert!(!ncc_hit, "NCC must also reject solid tree bulbs (cx={})", ncc_cx);
    }

    #[test]
    fn frame_stacker_averages_stationary_frames_and_resets_on_motion() {
        let mut st = FrameStacker::default();
        let (_, g1, n1) = st.push_and_stack(vec![10; 12], vec![10; 4], 2, 2, true);
        assert_eq!(n1, 1);
        assert_eq!(g1[0], 10);
        let (_, g2, n2) = st.push_and_stack(vec![30; 12], vec![30; 4], 2, 2, true);
        assert_eq!(n2, 2);
        assert_eq!(g2[0], 20);
        // Motion clears buffer immediately -> zero ghosting
        let (_, g3, n3) = st.push_and_stack(vec![90; 12], vec![90; 4], 2, 2, false);
        assert_eq!(n3, 1);
        assert_eq!(g3[0], 90);
    }

    #[test]
    fn zero_dce_curve_lifts_dim_shadows_without_blowing_out_bright_regions() {
        let (w, h) = (64, 64);
        let mut gray = vec![8u8; w * h];
        // Dim charger stroke (22) on matte-black shadow (8) on left half; bright lamp (210) on right
        for y in 20..44 {
            for x in 10..26 {
                if y == 20 || y == 43 || x == 10 || x == 25 {
                    gray[y * w + x] = 22;
                }
            }
            for x in 42..60 {
                gray[y * w + x] = 210;
            }
        }
        let enh = enhance_low_light_curve(&gray, w, h);
        let dim_stroke = enh[20 * w + 15];
        let dim_bg = enh[28 * w + 15];
        let bright_lamp = enh[30 * w + 50];
        assert!(dim_stroke > 55, "expected dim shadow stroke lifted > 55, got {}", dim_stroke);
        assert!(dim_stroke > dim_bg + 25, "expected strong shadow contrast, stroke={} bg={}", dim_stroke, dim_bg);
        assert_eq!(bright_lamp, 210, "well-lit regions must remain untouched");
    }

    #[test]
    fn ncc_detects_dim_thin_square_house_charger() {
        let (w, h) = (320, 240);
        // Very dim shadow (gray=8) with thin 2px white square outline (gray=24) & small inner house!
        let mut gray = vec![8u8; w * h];
        let (x0, y0, s) = (140usize, 180usize, 26usize);
        for y in y0..(y0 + s) {
            for x in x0..(x0 + s) {
                let dx = x - x0;
                let dy = y - y0;
                let on_frame = dx < 2 || dx >= s - 2 || dy < 2 || dy >= s - 2;
                let on_house = dx >= 9 && dx <= 16 && dy >= 10 && dy <= 18
                    && (dx <= 10 || dx >= 15 || dy <= 11 || dy >= 17);
                if on_frame || on_house {
                    gray[y * w + x] = 24;
                }
            }
        }
        let rgb: Vec<u8> = gray.iter().flat_map(|&v| [v, v, v]).collect();
        let enh = enhance_low_light_curve(&gray, w, h);
        let (hit, cx, _, dist, _, _, _) = detect_charger_ncc(&rgb, &gray, &enh, w, h);
        assert!(hit, "NCC must detect dim thin-outline charger (gray 24 on 8)");
        assert!(cx.abs() < 0.15, "expected centered cx, got {}", cx);
        assert!(dist > 100.0 && dist < 800.0, "expected sane dist_mm, got {}", dist);
    }

    #[test]
    fn visual_slip_detector_catches_snags_and_ignores_flat_walls_and_darkness() {
        // Textured 40x30 thumbnail (table leg / basket edges)
        let mut tex = [60u8; 40 * 30];
        for y in 0..30 {
            for x in 0..40 {
                tex[y * 40 + x] = if (x / 3 + y / 3) % 2 == 0 { 160 } else { 40 };
            }
        }
        let mut det = VisualSlipDetector::default();
        // Initial frame + frozen textured frames while encoders advance >= 18 ticks over >= 1.2s -> SLIP!
        assert!(!det.update(0, &tex, 50.0, [0, 0], true));
        assert!(!det.update(400, &tex, 50.0, [8, -8], true));
        assert!(!det.update(1000, &tex, 50.0, [16, -16], true));
        assert!(det.update(1600, &tex, 50.0, [24, -24], true), "must detect visual slip on frozen textured scene");

        // A wait with no tread motion must not use up the timer. The first ticks of the next
        // move arrive before the camera shows it (field runs b02 and c02).
        det.reset();
        assert!(!det.update(0, &tex, 30.0, [0, 0], true));
        for i in 1..=8 {
            assert!(!det.update(i * 200, &tex, 30.0, [0, 0], true));
        }
        assert!(!det.update(1800, &tex, 30.0, [14, -14], true));
        assert!(!det.update(2000, &tex, 30.0, [30, -30], true));

        // Ramp pulses of about 4.5 mm per tread every 600 ms, with two still frames between
        // them, on a view that changes less than sensor noise (loopback run aud3).
        det.reset();
        assert!(!det.update(0, &tex, 21.0, [0, 0], true));
        let mut enc = 0;
        for i in 1..=30u64 {
            if i % 3 == 1 {
                enc += 36;
            }
            assert!(!det.update(i * 200, &tex, 21.0, [-enc, enc], true), "pulse frame {i}");
        }

        // The same view with the treads advancing between every frame is still a slip.
        det.reset();
        assert!(!det.update(0, &tex, 21.0, [0, 0], true));
        let hits: Vec<bool> = (1..=8u64)
            .map(|i| det.update(i * 200, &tex, 21.0, [-(i as i32) * 20, i as i32 * 20], true))
            .collect();
        assert_eq!(hits, [false, false, false, false, false, false, true, true]);

        // Flat untextured corridor wall must NEVER false-trip visual slip
        let flat = [95u8; 40 * 30];
        det.reset();
        assert!(!det.update(0, &flat, 50.0, [0, 0], true));
        assert!(!det.update(1500, &flat, 50.0, [40, -40], true));
        assert!(!det.update(2500, &flat, 50.0, [80, -80], true));

        // Pitch darkness must NEVER false-trip visual slip
        det.reset();
        assert!(!det.update(0, &tex, 6.0, [0, 0], true));
        assert!(!det.update(1600, &tex, 6.0, [40, -40], true));

        // Center-cone floor helper requires >= 3 center cols < max_mm
        let mut rays = [None; 16];
        rays[6] = Some(150.0);
        rays[7] = Some(180.0);
        assert_eq!(center_floor_blocked_mm(&rays, 240.0), None);
        rays[8] = Some(190.0);
        assert_eq!(center_floor_blocked_mm(&rays, 240.0), Some(150.0));
    }
}
