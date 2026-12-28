use vector_proto::{Emotion, FaceState, FlashlightMode, Screen};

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

/// Eye size and centre for each layout: `[scale, x, y]`, with x and y as a
/// fraction of the display. The eyes glide between these so the face stays
/// one character while a screen shows something beside or under it.
fn layout_target(screen: Option<&Screen>, emotion: Emotion) -> [f32; 3] {
    match screen {
        Some(Screen::Caption { .. }) => [0.5, 0.5, 0.21],
        Some(Screen::Hearts) => [0.95, 0.5, 0.5],
        Some(Screen::Cat { .. }) => [0.4, 0.71, 0.3],
        Some(Screen::GoingHome) => [0.42, 0.725, 0.3],
        Some(Screen::Ringing { .. }) => [0.0, 0.5, 0.5],
        Some(Screen::InCall { .. }) => [0.52, 0.675, 0.35],
        Some(Screen::Night) => [0.8, 0.5, 0.55],
        Some(Screen::Unknown) | None => match emotion {
            Emotion::Listening => [0.8, 0.5, 0.39],
            Emotion::Thinking => [0.85, 0.5, 0.41],
            _ => [1.0, 0.5, 0.48],
        },
    }
}

/// Greedy word wrap of ASCII text into at most `limit` lines of `max` bytes.
/// Returns the line count and whether the whole text fitted.
fn wrap_lines<'a>(text: &'a [u8], max: usize, limit: usize, out: &mut [&'a [u8]; 5]) -> (usize, bool) {
    let (mut n, mut i, len) = (0, 0, text.len());
    while i < len {
        while i < len && text[i] == b' ' {
            i += 1;
        }
        if i >= len {
            break;
        }
        if n == limit.min(out.len()) {
            return (n, false);
        }
        let mut end = (i + max).min(len);
        if end < len && text[end] != b' ' {
            if let Some(space) = text[i..end].iter().rposition(|&b| b == b' ') {
                end = i + space;
            }
        }
        let mut stop = end;
        while stop > i && text[stop - 1] == b' ' {
            stop -= 1;
        }
        out[n] = &text[i..stop];
        n += 1;
        i = end;
    }
    (n, true)
}

const WHITE: u16 = 0xFFFF;
const GREY: u16 = 0xAD57;
const CALL_GREEN: u16 = 0x5F11;
const CALL_INK: u16 = 0x0105;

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
    /// Smoothed `[scale, x, y]` eye layout
    lay: [f32; 3],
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
            lay: [1.0, 0.5, 0.48],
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
        let screen = state.screen.as_ref();
        let night = matches!(screen, Some(Screen::Night));
        let mut tgt = emotion_target(if night { Emotion::Sleepy } else { state.emotion });
        if night {
            // Dark enough not to light a bedroom
            tgt.rgb = [42.0, 74.0, 102.0];
            tgt.glow = 1.0;
        } else if let Some([r, g, b]) = state.accent_rgb {
            tgt.rgb = [r as f32, g as f32, b as f32];
        }
        let k = (1.0 - (-dt * 11.0).exp()).clamp(0.0, 1.0);
        let lay_tgt = layout_target(screen, state.emotion);
        for i in 0..3 {
            self.lay[i] += (lay_tgt[i] - self.lay[i]) * k;
        }
        let scale = self.lay[0];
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
        let center_x = (self.width as f32) * self.lay[1] + self.gaze_x * 18.0 * sx * scale + shake_x;
        let center_y = (self.height as f32) * self.lay[2] + self.gaze_y * 10.0 * sy * scale + breath * 0.4;
        let eye_sep = 33.0 * sx * scale;
        let (sx, sy) = (sx * scale, sy * scale);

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
        let accent = rgb565(
            base_r.min(255.0) as u8,
            base_g.min(255.0) as u8,
            base_b.min(255.0) as u8,
        );

        if matches!(screen, Some(Screen::Hearts)) {
            let size = 13.0 * scale * (1.0 + 0.08 * (self.time_s * 8.0).sin());
            for eye in [&left_eye, &right_eye] {
                self.draw_heart(eye.cx, eye.cy, size * (self.width as f32) / 160.0);
            }
        } else if scale > 0.08 {
            // Rasterize both eyes with tight bounding boxes (fast on Cortex-A7!)
            let reticle = state.emotion == Emotion::Docking && screen.is_none();
            self.draw_eye(&left_eye, base_r, base_g, base_b, reticle);
            self.draw_eye(&right_eye, base_r, base_g, base_b, reticle);
        }

        match screen {
            Some(Screen::Unknown) | None => {
                // Voice / Listening equalizer bar at bottom
                if self.voice_rms > 0.02 || state.emotion == Emotion::Listening || state.emotion == Emotion::Speaking {
                    self.draw_voice_bar(base_r, base_g, base_b, state.emotion == Emotion::Listening);
                } else if state.emotion == Emotion::Thinking {
                    self.draw_thinking_dots(base_r, base_g, base_b);
                }
                // Optional status/caption overlay text
                if let Some(ref text) = state.overlay_text {
                    if !text.is_empty() {
                        self.draw_text(4, self.height.saturating_sub(9), text, accent);
                    }
                }
            }
            Some(layout) => self.draw_screen(layout, state.battery_pct, accent),
        }
        if let Some(pct) = state.battery_pct {
            if !matches!(screen, Some(Screen::Ringing { .. } | Screen::Night | Screen::GoingHome)) {
                self.draw_battery(138.0, 3.0, 16.0, 8.0, pct);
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

    /// Fill every pixel of a box, given in 160x80 design units, for which
    /// `inside` holds. All icons are built from this.
    fn fill_where(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, col: u16, inside: impl Fn(f32, f32) -> bool) {
        let sx = (self.width as f32) / 160.0;
        let sy = (self.height as f32) / 80.0;
        let px0 = (x0 * sx).floor().max(0.0) as usize;
        let py0 = (y0 * sy).floor().max(0.0) as usize;
        let px1 = ((x1 * sx).ceil().max(0.0) as usize).min(self.width);
        let py1 = ((y1 * sy).ceil().max(0.0) as usize).min(self.height);
        for y in py0..py1 {
            let dy = ((y as f32) + 0.5) / sy;
            let row = y * self.width;
            for x in px0..px1 {
                if inside(((x as f32) + 0.5) / sx, dy) {
                    self.buffer[row + x] = col;
                }
            }
        }
    }

    fn fill_rect(&mut self, x: f32, y: f32, w: f32, h: f32, col: u16) {
        self.fill_where(x, y, x + w, y + h, col, |px, py| px >= x && px < x + w && py >= y && py < y + h);
    }

    fn fill_ellipse(&mut self, cx: f32, cy: f32, rx: f32, ry: f32, col: u16) {
        self.fill_where(cx - rx, cy - ry, cx + rx, cy + ry, col, |px, py| {
            let (dx, dy) = ((px - cx) / rx, (py - cy) / ry);
            dx * dx + dy * dy <= 1.0
        });
    }

    fn fill_ring(&mut self, cx: f32, cy: f32, r: f32, thick: f32, col: u16) {
        let outer = r + thick * 0.5;
        let inner = (r - thick * 0.5).max(0.0);
        self.fill_where(cx - outer, cy - outer, cx + outer, cy + outer, col, |px, py| {
            let d2 = (px - cx) * (px - cx) + (py - cy) * (py - cy);
            d2 <= outer * outer && d2 >= inner * inner
        });
    }

    fn fill_tri(&mut self, a: (f32, f32), b: (f32, f32), c: (f32, f32), col: u16) {
        let edge = |p: (f32, f32), q: (f32, f32), x: f32, y: f32| (q.0 - p.0) * (y - p.1) - (q.1 - p.1) * (x - p.0);
        let x0 = a.0.min(b.0).min(c.0);
        let x1 = a.0.max(b.0).max(c.0);
        let y0 = a.1.min(b.1).min(c.1);
        let y1 = a.1.max(b.1).max(c.1);
        self.fill_where(x0, y0, x1, y1, col, |x, y| {
            let (e0, e1, e2) = (edge(a, b, x, y), edge(b, c, x, y), edge(c, a, x, y));
            (e0 >= 0.0 && e1 >= 0.0 && e2 >= 0.0) || (e0 <= 0.0 && e1 <= 0.0 && e2 <= 0.0)
        });
    }

    /// A heart centred on a pixel position, `size` pixels from centre to side.
    fn draw_heart(&mut self, cx: f32, cy: f32, size: f32) {
        if size < 1.0 {
            return;
        }
        let sx = (self.width as f32) / 160.0;
        let sy = (self.height as f32) / 80.0;
        let (dcx, dcy, ds) = (cx / sx, cy / sy, size / sx);
        self.fill_where(dcx - ds * 1.3, dcy - ds * 1.3, dcx + ds * 1.3, dcy + ds * 1.3, rgb565(255, 90, 122), |px, py| {
            let x = (px - dcx) / ds;
            let y = (dcy - py) / ds + 0.15;
            let a = x * x + y * y - 1.0;
            a * a * a - x * x * y * y * y <= 0.0
        });
    }

    /// Text in the 5x7 font at an integer glyph scale, centred on a design x.
    fn text_centered(&mut self, cx: f32, y: f32, text: &[u8], col: u16, scale: usize) {
        let sx = (self.width as f32) / 160.0;
        let sy = (self.height as f32) / 80.0;
        let width = (text.len() * 6 * scale).saturating_sub(scale) as isize;
        let mut x = (cx * sx) as isize - width / 2;
        let y0 = (y * sy) as isize;
        for &byte in text {
            let glyph = glyph_5x7(byte as char);
            for (row, &bits) in glyph.iter().enumerate() {
                for bit in 0..5usize {
                    if (bits >> (4 - bit)) & 1 == 0 {
                        continue;
                    }
                    for oy in 0..scale {
                        for ox in 0..scale {
                            let px = x + (bit * scale + ox) as isize;
                            let py = y0 + (row * scale + oy) as isize;
                            if px >= 0 && py >= 0 && (px as usize) < self.width && (py as usize) < self.height {
                                self.buffer[(py as usize) * self.width + px as usize] = col;
                            }
                        }
                    }
                }
            }
            x += (6 * scale) as isize;
        }
    }

    /// A name beside an icon: large when it fits the right-hand column.
    fn draw_name(&mut self, cx: f32, y: f32, name: &[u8], col: u16) {
        let name = &name[..name.len().min(14)];
        if name.len() <= 7 {
            self.text_centered(cx, y, name, col, 2);
        } else {
            self.text_centered(cx, y + 3.0, name, col, 1);
        }
    }

    fn draw_battery(&mut self, x: f32, y: f32, w: f32, h: f32, pct: u8) {
        let pct = pct.min(100) as f32 / 100.0;
        let fill = if pct < 0.2 { rgb565(255, 90, 90) } else { rgb565(95, 224, 138) };
        self.fill_rect(x, y, w, h, GREY);
        self.fill_rect(x + 1.0, y + 1.0, w - 2.0, h - 2.0, 0);
        self.fill_rect(x + w, y + h * 0.5 - 2.0, 2.0, 4.0, GREY);
        self.fill_rect(x + 2.0, y + 2.0, ((w - 4.0) * pct).max(1.0), h - 4.0, fill);
    }

    fn draw_bars(&mut self, cx: f32, y: f32, bars: usize, wide: f32, amp: f32, col: u16) {
        let pitch = wide / bars as f32;
        for i in 0..bars {
            let wave = 0.5 + 0.5 * (self.time_s * (5.0 + (i % 4) as f32) + (i as f32) * 1.7).sin();
            let envelope = (std::f32::consts::PI * ((i as f32) + 0.5) / bars as f32).sin();
            let h = 2.0 + wave * envelope * amp * (0.25 + self.voice_rms * 3.0).min(1.0);
            self.fill_rect(cx - wide * 0.5 + (i as f32) * pitch, y - h * 0.5, pitch - 2.0, h, col);
        }
    }

    fn draw_screen(&mut self, screen: &Screen, battery_pct: Option<u8>, accent: u16) {
        match screen {
            Screen::Caption { text } => {
                let mut lines: [&[u8]; 5] = [&[]; 5];
                let text = text.as_bytes();
                let (count, fits) = wrap_lines(text, 13, 2, &mut lines);
                if fits {
                    let top = if count == 1 { 48.0 } else { 38.0 };
                    for (i, line) in lines.iter().take(count).enumerate() {
                        self.text_centered(80.0, top + (i as f32) * 20.0, line, WHITE, 2);
                    }
                } else {
                    let (count, _) = wrap_lines(text, 26, 5, &mut lines);
                    let top = 34.0 + (5 - count) as f32 * 4.5;
                    for (i, line) in lines.iter().take(count).enumerate() {
                        self.text_centered(80.0, top + (i as f32) * 9.0, line, WHITE, 1);
                    }
                }
            }
            Screen::Cat { name } => {
                let fur = rgb565(154, 163, 173);
                self.fill_tri((20.0, 34.0), (22.0, 12.0), (38.0, 26.0), fur);
                self.fill_tri((60.0, 34.0), (58.0, 12.0), (42.0, 26.0), fur);
                self.fill_ellipse(40.0, 44.0, 22.0, 22.0, fur);
                self.fill_ellipse(40.0, 53.0, 12.0, 10.0, WHITE);
                let lid = if (self.time_s * 1.3).sin() > 0.96 { 0.8 } else { 4.0 };
                self.fill_ellipse(31.0, 40.0, 3.0, lid, rgb565(28, 42, 28));
                self.fill_ellipse(49.0, 40.0, 3.0, lid, rgb565(28, 42, 28));
                self.fill_tri((37.0, 49.0), (43.0, 49.0), (40.0, 53.0), rgb565(255, 143, 163));
                let name = if name.is_empty() { "A CAT!" } else { name.as_str() };
                self.draw_name(114.0, 50.0, name.as_bytes(), WHITE);
            }
            Screen::GoingHome => {
                self.fill_tri((14.0, 38.0), (40.0, 14.0), (66.0, 38.0), accent);
                self.fill_rect(22.0, 38.0, 36.0, 26.0, accent);
                self.fill_rect(34.0, 46.0, 12.0, 18.0, 0);
                if let Some(pct) = battery_pct {
                    self.draw_battery(99.0, 44.0, 34.0, 11.0, pct);
                }
                self.text_centered(116.0, 66.0, b"GOING HOME", WHITE, 1);
            }
            Screen::Ringing { name } => {
                for i in 0..3 {
                    let r = 12.0 + (self.time_s * 14.0 + (i as f32) * 9.0) % 27.0;
                    let fade = 1.0 - (r - 12.0) / 27.0;
                    let col = rgb565((95.0 * fade) as u8, (224.0 * fade) as u8, (138.0 * fade) as u8);
                    self.fill_ring(38.0, 40.0, r, 2.0, col);
                }
                self.fill_ellipse(38.0, 40.0, 13.0, 13.0, CALL_GREEN);
                self.text_centered(38.5, 33.0, &name.as_bytes()[..name.len().min(1)], CALL_INK, 2);
                self.draw_name(114.0, 12.0, name.as_bytes(), WHITE);
                self.text_centered(114.0, 36.0, b"IS CALLING", GREY, 1);
                self.text_centered(114.0, 60.0, b"TAP MY BACK", CALL_GREEN, 1);
            }
            Screen::InCall { name, seconds } => {
                self.fill_ellipse(28.0, 28.0, 15.0, 15.0, CALL_GREEN);
                self.text_centered(28.5, 21.0, &name.as_bytes()[..name.len().min(1)], CALL_INK, 2);
                let (m, s) = ((seconds / 60).min(99), seconds % 60);
                let clock = [
                    b'0' + (m / 10) as u8,
                    b'0' + (m % 10) as u8,
                    b':',
                    b'0' + (s / 10) as u8,
                    b'0' + (s % 10) as u8,
                ];
                self.text_centered(28.0, 52.0, &clock, GREY, 1);
                self.draw_bars(108.0, 66.0, 13, 84.0, 16.0, CALL_GREEN);
            }
            Screen::Night => {
                let moon = rgb565(86, 112, 140);
                self.fill_ellipse(138.0, 16.0, 8.0, 8.0, moon);
                self.fill_ellipse(142.0, 13.0, 7.0, 7.0, 0);
                let drift = (self.time_s * 0.4) % 1.0;
                let dim = 1.0 - drift;
                let col = rgb565((86.0 * dim) as u8, (112.0 * dim) as u8, (140.0 * dim) as u8);
                self.text_centered(22.0 + drift * 6.0, 22.0 - drift * 10.0, b"Z", col, 1);
            }
            Screen::Hearts | Screen::Unknown => {}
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
        ',' => [0x00, 0x00, 0x00, 0x00, 0x0C, 0x04, 0x08],
        '\'' => [0x04, 0x04, 0x08, 0x00, 0x00, 0x00, 0x00],
        '>' => [0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08],
        _ => [0x00; 7],
    }
}
