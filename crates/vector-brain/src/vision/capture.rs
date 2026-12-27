//! Body time at camera buffer acquisition precedes JPEG delivery by
//! several telemetry packets. The robot can finish a turn in that gap.
use std::collections::VecDeque;
use vector_proto::FlashlightMode;

#[derive(Clone, Copy, Debug)]
struct Sample {
    ms: u64,
    pos: [i32; 4],
    yaw: f32,
    light: FlashlightMode,
    still: bool,
}

#[derive(Clone, Debug, Default)]
pub struct CaptureHistory(VecDeque<Sample>);

impl CaptureHistory {
    pub fn clear(&mut self) {
        self.0.clear();
    }

    /// One sample per body packet. Break continuity on clock resets or
    /// missing data. The simulator uses a 100 ms step instead of 50 ms.
    pub fn record(
        &mut self,
        ms: u64,
        pos: [i32; 4],
        yaw: f32,
        speed_dps: f32,
        light: FlashlightMode,
        safe: bool,
    ) {
        if self
            .0
            .back()
            .is_some_and(|last| ms <= last.ms || ms - last.ms > 150)
        {
            self.clear();
        }
        if self.0.len() >= 48 {
            self.0.pop_front();
        }
        self.0.push_back(Sample {
            ms,
            pos,
            yaw,
            light,
            still: safe && yaw.is_finite() && speed_dps.abs() < 3.5,
        });
    }

    /// Require telemetry on both sides of the exposures. Include time
    /// before the first buffer was handed to the camera service and
    /// allow the visor and camera exposure to settle after a light change.
    pub(super) fn permits(&self, first: u64, last: u64) -> bool {
        let Some(settled) = first.checked_sub(250) else {
            return false;
        };
        // Vector-body can request a 90 ms exposure in a dark room.
        // acquired_ms records buffer access, not shutter opening. Include
        // the full requested interval and a short margin. The exact sensor
        // readout delay is unknown, so still check the pixels separately.
        let start = first - 100;
        if last <= first || last - first > 350 {
            return false;
        }
        let Some(before) = self.0.iter().rposition(|s| s.ms <= start) else {
            return false;
        };
        let Some(after) = self.0.iter().position(|s| s.ms >= last) else {
            return false;
        };
        let Some(lit) = self.0.iter().rposition(|s| s.ms <= settled) else {
            return false;
        };
        let base = self.0[before];
        let mut lo = base.pos;
        let mut hi = base.pos;
        let (mut left, mut right) = (0.0f32, 0.0f32);
        for i in lit..=after {
            let sample = self.0[i];
            if sample.light != base.light {
                return false;
            }
            if i < before {
                continue;
            }
            if !sample.still {
                return false;
            }
            for k in 0..4 {
                lo[k] = lo[k].min(sample.pos[k]);
                hi[k] = hi[k].max(sample.pos[k]);
                if hi[k].abs_diff(lo[k]) > if k < 2 { 1 } else { 2 } {
                    return false;
                }
            }
            let angle = sample.yaw - base.yaw;
            let delta = angle.sin().atan2(angle.cos());
            left = left.min(delta);
            right = right.max(delta);
            if !delta.is_finite() || right - left > 0.4f32.to_radians() {
                return false;
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use FlashlightMode::{FullWhite, Off};

    #[test]
    fn check_for_motion_during_the_start_of_a_long_exposure() {
        // Capture at 625 ms. A wheel step finished by 550 ms can still
        // have occurred after the shutter opened at 535 ms.
        for moving in [false, true] {
            let mut h = CaptureHistory::default();
            for ms in (0..=900).step_by(50) {
                let pos = if moving && ms >= 550 {
                    [2, -2, 0, 0]
                } else {
                    [0; 4]
                };
                h.record(ms, pos, 0., 0., FullWhite, true);
            }
            assert_eq!(h.permits(625, 825), !moving);
            assert!(h.permits(650, 850));
        }
    }

    #[test]
    fn arrival_after_a_stop_cannot_hide_motion_during_exposure() {
        for fault in 0..11 {
            let mut h = CaptureHistory::default();
            for t in (0..=1100).step_by(50) {
                let mut p = [0; 4];
                let mut rate = 0.0;
                let mut yaw = 0.0;
                if t == 550 {
                    match fault {
                        1 => p[0] = 2,
                        2 => p[3] = -3,
                        3 => rate = 4.0,
                        4 => yaw = 0.5f32.to_radians(),
                        5 => rate = f32::NAN,
                        _ => {}
                    }
                }
                if fault == 6 && (450..=600).contains(&t) {
                    continue;
                }
                if fault == 7 && t == 650 {
                    h.clear();
                }
                if fault == 8 && t == 600 {
                    h.record(t, p, yaw, rate, FullWhite, true);
                }
                let light = if fault == 9 && t <= 450 {
                    Off
                } else {
                    FullWhite
                };
                h.record(t, p, yaw, rate, light, !(fault == 10 && t == 750));
            }
            assert_eq!(h.permits(600, 800), fault == 0, "fault {fault}");
            assert!(!h.permits(100, 300));
            assert!(!h.permits(600, 600));
            assert!(!h.permits(800, 1150));
            assert!(!h.permits(600, 1000));
        }
    }

    #[test]
    fn small_yaw_wrap_and_one_tick_of_encoder_noise_are_allowed() {
        let mut h = CaptureHistory::default();
        for t in (0..=1000).step_by(100) {
            let sign = if t < 700 { 1.0f32 } else { -1.0 };
            h.record(
                t,
                [i32::from(t < 700), 0, 0, 2],
                (sign * 179.9).to_radians(),
                0.2,
                Off,
                true,
            );
        }
        assert!(h.permits(600, 800));
    }
}
