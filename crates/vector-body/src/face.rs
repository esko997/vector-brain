use vector_proto::{Emotion, FaceState, FlashlightMode};

#[inline]
pub fn rgb565(r: u8, g: u8, b: u8) -> u16 {
    (((r as u16) & 0xF8) << 8) | (((g as u16) & 0xFC) << 3) | ((b as u16) >> 3)
}

#[derive(Clone, Copy)]
struct EyeParams {
    cx: f32,
    cy: f32,
    half_w: f32,
    half_h: f32,
    radius: f32,
    /// Upper eyelid coverage 0.0 (open) .. 1.0 (closed)
    top_lid: f32,
    /// Upper lid slant (-0.6..0.6; positive tilts inner corner down = focused/alert)
    top_slant: f32,
    /// Lower eyelid coverage 0.0..1.0 (used for happy upturned cheeks)
    bot_lid: f32,
    /// Lower lid curvature (happy crescent arc)
    bot_arc: f32,
}

#[derive(Clone, Copy)]
struct TargetPose {
    left_w: f32,
    left_h: f32,
    right_w: f32,
    right_h: f32,
    radius: f32,
    top_lid: f32,
    top_slant: f32,
    bot_lid: f32,
    bot_arc: f32,
    rgb: [f32; 3],
    glow: f32,
}

fn emotion_target(e: Emotion) -> TargetPose {
    match e {
        Emotion::Neutral => TargetPose {
            left_w: 23.0,
            left_h: 22.0,
            right_w: 23.0,
            right_h: 22.0,
            radius: 9.0,
            top_lid: 0.04,
            top_slant: 0.0,
            bot_lid: 0.0,
            bot_arc: 0.0,
            rgb: [45.0, 235.0, 200.0],
            glow: 1.0,
        },
        Emotion::Happy => TargetPose {
            left_w: 25.0,
            left_h: 21.0,
            right_w: 25.0,
            right_h: 21.0,
            radius: 10.0,
            top_lid: 0.0,
            top_slant: -0.05,
            bot_lid: 0.42,
            bot_arc: 0.35,
            rgb: [80.0, 255.0, 170.0],
            glow: 1.15,
        },
        Emotion::Curious => TargetPose {
            left_w: 26.0,
            left_h: 25.0,
            right_w: 20.0,
            right_h: 17.0,
            radius: 9.0,
            top_lid: 0.02,
            top_slant: -0.14,
            bot_lid: 0.0,
            bot_arc: 0.0,
            rgb: [55.0, 225.0, 255.0],
            glow: 1.1,
        },
        Emotion::Listening => TargetPose {
            left_w: 25.0,
            left_h: 26.0,
            right_w: 25.0,
            right_h: 26.0,
            radius: 11.0,
            top_lid: 0.0,
            top_slant: -0.08,
            bot_lid: 0.0,
            bot_arc: 0.0,
            rgb: [70.0, 240.0, 255.0],
            glow: 1.2,
        },
        Emotion::Thinking => TargetPose {
            left_w: 22.0,
            left_h: 18.0,
            right_w: 24.0,
            right_h: 22.0,
            radius: 8.0,
            top_lid: 0.18,
            top_slant: 0.12,
            bot_lid: 0.05,
            bot_arc: 0.0,
            rgb: [125.0, 180.0, 255.0],
            glow: 0.95,
        },
        Emotion::Speaking => TargetPose {
            left_w: 24.0,
            left_h: 22.0,
            right_w: 24.0,
            right_h: 22.0,
            radius: 9.0,
            top_lid: 0.03,
            top_slant: -0.03,
            bot_lid: 0.12,
            bot_arc: 0.15,
            rgb: [60.0, 255.0, 210.0],
            glow: 1.15,
        },
        Emotion::Sleepy => TargetPose {
            left_w: 23.0,
            left_h: 15.0,
            right_w: 23.0,
            right_h: 15.0,
            radius: 7.0,
            top_lid: 0.52,
            top_slant: -0.10,
            bot_lid: 0.10,
            bot_arc: 0.0,
            rgb: [75.0, 165.0, 210.0],
            glow: 0.65,
        },
        Emotion::Startled => TargetPose {
            left_w: 28.0,
            left_h: 28.0,
            right_w: 28.0,
            right_h: 28.0,
            radius: 12.0,
            top_lid: 0.0,
            top_slant: -0.12,
            bot_lid: 0.0,
            bot_arc: 0.0,
            rgb: [255.0, 240.0, 110.0],
            glow: 1.25,
        },
        Emotion::Alert => TargetPose {
            left_w: 24.0,
            left_h: 20.0,
            right_w: 24.0,
            right_h: 20.0,
            radius: 7.0,
            top_lid: 0.24,
            top_slant: 0.34,
            bot_lid: 0.06,
            bot_arc: 0.0,
            rgb: [255.0, 145.0, 55.0],
            glow: 1.2,
        },
        Emotion::Docking => TargetPose {
            left_w: 22.0,
            left_h: 20.0,
            right_w: 22.0,
            right_h: 20.0,
            radius: 7.0,
            top_lid: 0.10,
            top_slant: 0.18,
            bot_lid: 0.08,
            bot_arc: 0.0,
            rgb: [40.0, 220.0, 255.0],
            glow: 1.1,
        },
        Emotion::Charging => TargetPose {
            left_w: 23.0,
            left_h: 16.0,
            right_w: 23.0,
            right_h: 16.0,
            radius: 8.0,
            top_lid: 0.38,
            top_slant: -0.06,
            bot_lid: 0.20,
            bot_arc: 0.2,
            rgb: [65.0, 235.0, 140.0],
            glow: 0.8,
        },
    }
}

/// Zero-allocation 60 Hz procedural face renderer for 160x80 (Vector 2.0) or 184x96 (Vector 1.0).
pub struct FaceRenderer {
    pub width: usize,
    pub height: usize,
    pub buffer: Vec<u16>,
    time_s: f32,
    blink_timer: f32,
    blink_phase: f32,
    saccade_timer: f32,
    saccade_x: f32,
    saccade_y: f32,
    rng_state: u32,

    // Smoothed animation state
    cur: TargetPose,
    gaze_x: f32,
    gaze_y: f32,
    voice_rms: f32,
}

impl FaceRenderer {
    pub fn new(width: usize, height: usize) -> Self {
        let cur = emotion_target(Emotion::Neutral);
        Self {
            width,
            height,
            buffer: vec![0u16; width * height],
            time_s: 0.0,
            blink_timer: 2.2,
            blink_phase: 0.0,
            saccade_timer: 1.4,
            saccade_x: 0.0,
            saccade_y: 0.0,
            rng_state: 0x0dd2_05ea,
            cur,
            gaze_x: 0.0,
            gaze_y: 0.0,
            voice_rms: 0.0,
        }
    }

    fn next_rand_f32(&mut self) -> f32 {
        let mut x = self.rng_state;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.rng_state = x;
        (x as f32) / (u32::MAX as f32)
    }

    pub fn trigger_blink(&mut self) {
        if self.blink_phase <= 0.0 {
            self.blink_phase = 0.001;
        }
    }

    pub fn render(&mut self, state: &FaceState, dt: f32, audio_rms: f32) -> &[u16] {
        self.render_with_flashlight(state, dt, audio_rms, FlashlightMode::Off)
    }

    pub fn render_with_flashlight(
        &mut self,
        state: &FaceState,
        dt: f32,
        audio_rms: f32,
        flashlight: FlashlightMode,
    ) -> &[u16] {
        if flashlight == FlashlightMode::FullWhite {
            self.time_s += dt.clamp(0.001, 0.1);
            self.buffer.fill(0xFFFF);
            return &self.buffer;
        }
        let dt = dt.clamp(0.001, 0.1);
        self.time_s += dt;

        // Smooth voice RMS (fast attack, gentle release)
        let rms_alpha = if audio_rms > self.voice_rms { 0.45 } else { 0.18 };
        self.voice_rms += (audio_rms.clamp(0.0, 1.0) - self.voice_rms) * rms_alpha;

        // Natural blinking
        if self.blink_phase > 0.0 {
            self.blink_phase += dt * 5.8; // ~170ms blink
            if self.blink_phase >= 1.0 {
                self.blink_phase = 0.0;
                self.blink_timer = 2.4 + self.next_rand_f32() * 3.8;
            }
        } else {
            self.blink_timer -= dt;
            if self.blink_timer <= 0.0 {
                self.blink_phase = 0.001;
            }
        }
        let blink_close = if self.blink_phase > 0.0 {
            (self.blink_phase * std::f32::consts::PI).sin()
        } else {
            0.0
        };

        // Subtle organic micro-saccades when gaze is near center
        self.saccade_timer -= dt;
        if self.saccade_timer <= 0.0 {
            self.saccade_timer = 1.1 + self.next_rand_f32() * 2.4;
            let mag = match state.emotion {
                Emotion::Curious => 0.35,
                Emotion::Thinking => 0.25,
                Emotion::Sleepy | Emotion::Charging => 0.05,
                _ => 0.16,
            };
            self.saccade_x = (self.next_rand_f32() * 2.0 - 1.0) * mag;
            self.saccade_y = (self.next_rand_f32() * 2.0 - 1.0) * (mag * 0.6);
            if state.emotion == Emotion::Thinking {
                self.saccade_y = -0.35;
            }
        }

        // Smooth interpolation toward target emotion
        let mut tgt = emotion_target(state.emotion);
        if let Some([r, g, b]) = state.accent_rgb {
            tgt.rgb = [r as f32, g as f32, b as f32];
        }
        let k = (1.0 - (-dt * 11.0).exp()).clamp(0.0, 1.0);
        self.cur.left_w += (tgt.left_w - self.cur.left_w) * k;
        self.cur.left_h += (tgt.left_h - self.cur.left_h) * k;
        self.cur.right_w += (tgt.right_w - self.cur.right_w) * k;
        self.cur.right_h += (tgt.right_h - self.cur.right_h) * k;
        self.cur.radius += (tgt.radius - self.cur.radius) * k;
        self.cur.top_lid += (tgt.top_lid - self.cur.top_lid) * k;
        self.cur.top_slant += (tgt.top_slant - self.cur.top_slant) * k;
        self.cur.bot_lid += (tgt.bot_lid - self.cur.bot_lid) * k;
        self.cur.bot_arc += (tgt.bot_arc - self.cur.bot_arc) * k;
        self.cur.glow += (tgt.glow - self.cur.glow) * k;
        for c in 0..3 {
            self.cur.rgb[c] += (tgt.rgb[c] - self.cur.rgb[c]) * k;
        }

        let target_gx = (state.gaze_x + self.saccade_x).clamp(-1.0, 1.0);
        let target_gy = (state.gaze_y + self.saccade_y).clamp(-1.0, 1.0);
        let gk = (1.0 - (-dt * 14.0).exp()).clamp(0.0, 1.0);
        self.gaze_x += (target_gx - self.gaze_x) * gk;
        self.gaze_y += (target_gy - self.gaze_y) * gk;

        // Breathing & voice bounce
        let breath = (self.time_s * 2.1).sin() * 0.8;
        let voice_bounce = self.voice_rms * 4.5;
        let shake_x = if state.emotion == Emotion::Startled {
            (self.time_s * 55.0).sin() * 2.5
        } else {
            0.0
        };

        let sx = (self.width as f32) / 160.0;
        let sy = (self.height as f32) / 80.0;
        let center_x = (self.width as f32) * 0.5 + self.gaze_x * 18.0 * sx + shake_x;
        let center_y = (self.height as f32) * 0.48 + self.gaze_y * 10.0 * sy + breath * 0.4;
        let eye_sep = 33.0 * sx;

        // Blink squashes height & widens slightly
        let blink_h_scale = (1.0 - blink_close * 0.90).max(0.08);
        let blink_w_scale = 1.0 + blink_close * 0.10;

        let left_eye = EyeParams {
            cx: center_x - eye_sep,
            cy: center_y,
            half_w: (self.cur.left_w + voice_bounce * 0.35) * blink_w_scale * sx,
            half_h: (self.cur.left_h + voice_bounce * 0.5) * blink_h_scale * sy,
            radius: self.cur.radius * blink_h_scale.sqrt() * sx,
            top_lid: self.cur.top_lid,
            top_slant: self.cur.top_slant,
            bot_lid: self.cur.bot_lid,
            bot_arc: self.cur.bot_arc,
        };
        let right_eye = EyeParams {
            cx: center_x + eye_sep,
            cy: center_y,
            half_w: (self.cur.right_w + voice_bounce * 0.35) * blink_w_scale * sx,
            half_h: (self.cur.right_h + voice_bounce * 0.5) * blink_h_scale * sy,
            radius: self.cur.radius * blink_h_scale.sqrt() * sx,
            top_lid: self.cur.top_lid,
            top_slant: -self.cur.top_slant, // symmetric inner brow tilt
            bot_lid: self.cur.bot_lid,
            bot_arc: self.cur.bot_arc,
        };

        // Pulse modulation for Listening/Thinking/Alert
        let pulse = match state.emotion {
            Emotion::Listening => 0.88 + 0.12 * (self.time_s * 6.0).sin(),
            Emotion::Thinking => 0.80 + 0.20 * (self.time_s * 3.5).sin(),
            Emotion::Alert => 0.78 + 0.22 * (self.time_s * 9.0).sin(),
            _ => 1.0,
        };
        let base_r = self.cur.rgb[0] * self.cur.glow * pulse;
        let base_g = self.cur.rgb[1] * self.cur.glow * pulse;
        let base_b = self.cur.rgb[2] * self.cur.glow * pulse;

        self.buffer.fill(0);

        // Rasterize both eyes with tight bounding boxes (fast on Cortex-A7!)
        self.draw_eye(&left_eye, base_r, base_g, base_b, state.emotion == Emotion::Docking);
        self.draw_eye(&right_eye, base_r, base_g, base_b, state.emotion == Emotion::Docking);

        // Voice / Listening equalizer bar at bottom
        if self.voice_rms > 0.02 || state.emotion == Emotion::Listening || state.emotion == Emotion::Speaking {
            self.draw_voice_bar(base_r, base_g, base_b, state.emotion == Emotion::Listening);
        } else if state.emotion == Emotion::Thinking {
            self.draw_thinking_dots(base_r, base_g, base_b);
        }

        // Optional status/caption overlay text
        if let Some(ref text) = state.overlay_text {
            if !text.is_empty() {
                let col = rgb565(
                    base_r.min(255.0) as u8,
                    base_g.min(255.0) as u8,
                    base_b.min(255.0) as u8,
                );
                self.draw_text(4, self.height.saturating_sub(9), text, col);
            }
        }

        // Visor Flashlight Mode: invert buffer so 85%+ of the IPS display blasts pure white
        // floodlight right above the camera lens while dark expressive pupils keep Vector alive!
        if flashlight == FlashlightMode::Visor {
            for px in &mut self.buffer {
                *px = !*px;
            }
        }

        &self.buffer
    }

    fn draw_eye(&mut self, e: &EyeParams, br: f32, bg: f32, bb: f32, reticle: bool) {
        let pad = 4.0;
        let x0 = ((e.cx - e.half_w - pad).floor() as isize).max(0) as usize;
        let x1 = ((e.cx + e.half_w + pad).ceil() as isize).min(self.width as isize) as usize;
        let y0 = ((e.cy - e.half_h - pad).floor() as isize).max(0) as usize;
        let y1 = ((e.cy + e.half_h + pad).ceil() as isize).min(self.height as isize) as usize;

        let rad = e.radius.min(e.half_w).min(e.half_h).max(1.0);
        let bx = (e.half_w - rad).max(0.0);
        let by = (e.half_h - rad).max(0.0);
        let inv_hw = 1.0 / e.half_w.max(1.0);
        let inv_hh = 1.0 / e.half_h.max(1.0);

        for y in y0..y1 {
            let dy = (y as f32) + 0.5 - e.cy;
            let row_off = y * self.width;
            // Subtle OLED scanline texture
            let scan = if (y & 1) == 0 { 1.0 } else { 0.87 };

            for x in x0..x1 {
                let dx = (x as f32) + 0.5 - e.cx;
                let nx = dx * inv_hw; // -1..1
                let ny = dy * inv_hh; // -1..1

                // Upper lid cutoff
                let top_cut = -1.0 + e.top_lid * 2.0 + nx * e.top_slant;
                if ny < top_cut - 0.12 {
                    continue;
                }
                let top_alpha = ((ny - top_cut) * 9.0 + 0.5).clamp(0.0, 1.0);

                // Lower lid cutoff (with happy crescent arch)
                let bot_cut = 1.0 - e.bot_lid * 2.0 + (nx * nx) * e.bot_arc;
                if ny > bot_cut + 0.12 {
                    continue;
                }
                let bot_alpha = ((bot_cut - ny) * 9.0 + 0.5).clamp(0.0, 1.0);

                // Rounded-box SDF
                let qx = dx.abs() - bx;
                let qy = dy.abs() - by;
                let outside = (qx.max(0.0).powi(2) + qy.max(0.0).powi(2)).sqrt();
                let inside = qx.max(qy).min(0.0);
                let sdf = outside + inside - rad;

                let edge_alpha = if sdf <= -1.2 {
                    1.0
                } else if sdf < 1.2 {
                    (0.5 - sdf / 2.4).clamp(0.0, 1.0)
                } else if sdf < 3.2 {
                    // Soft outer halo glow
                    (1.0 - (sdf - 1.2) / 2.0) * 0.22
                } else {
                    0.0
                };

                let a = edge_alpha * top_alpha * bot_alpha;
                if a <= 0.01 {
                    continue;
                }

                // Brighter core + subtle vertical shading + optional docking crosshair glint
                let core = 1.0 - 0.18 * (nx * nx + ny * ny * 0.7).min(1.0);
                let mut boost = core * scan;
                if reticle && (dx.abs() < 1.2 || dy.abs() < 1.2) && (dx * dx + dy * dy) < 36.0 {
                    boost *= 1.35;
                }

                let r = (br * a * boost).clamp(0.0, 255.0) as u8;
                let g = (bg * a * boost).clamp(0.0, 255.0) as u8;
                let b = (bb * a * boost).clamp(0.0, 255.0) as u8;
                self.buffer[row_off + x] = rgb565(r, g, b);
            }
        }
    }

    fn draw_voice_bar(&mut self, br: f32, bg: f32, bb: f32, listening: bool) {
        let bars = 9usize;
        let bar_w = 4usize;
        let gap = 3usize;
        let total_w = bars * bar_w + (bars - 1) * gap;
        let start_x = (self.width.saturating_sub(total_w)) / 2;
        let base_y = self.height.saturating_sub(4);
        let col = rgb565(
            br.clamp(0.0, 255.0) as u8,
            bg.clamp(0.0, 255.0) as u8,
            bb.clamp(0.0, 255.0) as u8,
        );

        for i in 0..bars {
            let phase = self.time_s * 11.0 + (i as f32) * 0.75;
            let wave = if listening && self.voice_rms < 0.05 {
                0.25 + 0.25 * phase.sin().abs()
            } else {
                (0.15 + self.voice_rms * (0.65 + 0.45 * phase.sin().abs())).min(1.0)
            };
            let h = ((wave * 11.0).round() as usize).max(2);
            let x0 = start_x + i * (bar_w + gap);
            for dy in 0..h {
                let y = base_y.saturating_sub(dy);
                let row = y * self.width;
                for dx in 0..bar_w {
                    if x0 + dx < self.width {
                        self.buffer[row + x0 + dx] = col;
                    }
                }
            }
        }
    }

    fn draw_thinking_dots(&mut self, br: f32, bg: f32, bb: f32) {
        let base_y = self.height.saturating_sub(6);
        let cx = self.width / 2;
        for i in 0..3isize {
            let phase = ((self.time_s * 5.0 - (i as f32) * 0.8).sin() * 0.5 + 0.5).clamp(0.2, 1.0);
            let col = rgb565(
                (br * phase).clamp(0.0, 255.0) as u8,
                (bg * phase).clamp(0.0, 255.0) as u8,
                (bb * phase).clamp(0.0, 255.0) as u8,
            );
            let dx_center = (cx as isize + (i - 1) * 10) as usize;
            for y in base_y.saturating_sub(1)..=(base_y + 1).min(self.height - 1) {
                for x in dx_center.saturating_sub(1)..=(dx_center + 1).min(self.width - 1) {
                    self.buffer[y * self.width + x] = col;
                }
            }
        }
    }

    fn draw_text(&mut self, mut x: usize, y: usize, text: &str, col: u16) {
        for ch in text.chars() {
            if x + 5 >= self.width {
                break;
            }
            let glyph = glyph_5x7(ch);
            for (row_idx, &bits) in glyph.iter().enumerate() {
                let py = y + row_idx;
                if py >= self.height {
                    break;
                }
                for col_idx in 0..5 {
                    if (bits >> (4 - col_idx)) & 1 != 0 {
                        self.buffer[py * self.width + x + col_idx] = col;
                    }
                }
            }
            x += 6;
        }
    }
}

/// Minimal uppercase/digit/symbol 5x7 font for compact LCD overlays.
fn glyph_5x7(c: char) -> [u8; 7] {
    match c.to_ascii_uppercase() {
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F],
        '3' => [0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x0E, 0x10, 0x1E, 0x11, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        ':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        '%' => [0x19, 0x19, 0x02, 0x04, 0x08, 0x13, 0x13],
        '!' => [0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04],
        '?' => [0x0E, 0x11, 0x01, 0x06, 0x04, 0x00, 0x04],
        '/' => [0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10],
        _ => [0x00; 7],
    }
}
