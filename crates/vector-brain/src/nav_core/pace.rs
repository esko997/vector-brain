//! Check how the two wheels respond to the *same* drive request.
//! A hooked tread can slow both tracks while advancing too many ticks
//! to trip the body stall detector. A slowdown is reason to stop and
//! look again, never proof of a wall or a measurement of ground speed.
use crate::map::WHEEL_MM_PER_TICK;
use vector_proto::{SafetyTrip, TelemetryFrame};

#[derive(Clone, Debug, Default)]
pub(super) struct Pace {
    active: bool,
    sample: Option<(u64, [i32; 2])>,
    start: u64,
    mm: f32,
    reference: Option<(u64, f32)>,
}

impl Pace {
    pub(super) fn begin_tick(&mut self) {
        if !std::mem::take(&mut self.active) {
            self.interrupt();
        }
    }

    /// Call only before renewing an uninterrupted, nearly straight
    /// forward command. Time comes from the body, not Wi-Fi arrival.
    pub(super) fn slow(&mut self, t: &TelemetryFrame) -> bool {
        self.active = true;
        let now = t.timestamp_ms;
        let enc = [t.encoders[0].pos, t.encoders[1].pos];
        let Some((last, prev)) = self.sample.replace((now, enc)) else {
            self.start = now;
            return false;
        };
        if now < last || t.safety_trip != SafetyTrip::None || t.on_charger {
            *self = Self::default();
            return false;
        }
        if last == now {
            self.sample = Some((last, prev));
            return false;
        }
        let dt = now - last;
        let l = enc[0].wrapping_sub(prev[0]) as f32 * WHEEL_MM_PER_TICK;
        let r = prev[1].wrapping_sub(enc[1]) as f32 * WHEEL_MM_PER_TICK;
        if dt > 175 || l < 0. || r < 0. || l.max(r) > 0.22 * dt as f32 + 1. {
            self.start = now;
            self.mm = 0.;
            return false;
        }
        self.mm += (l + r) * 0.5;
        let elapsed = now - self.start;
        if elapsed < 380 {
            return false;
        }
        let speed = 1000. * self.mm / elapsed as f32;
        self.start = now;
        self.mm = 0.;
        if let Some((at, base)) = self
            .reference
            .filter(|(at, _)| now.saturating_sub(*at) < 8000)
        {
            if speed < 0.74 * base {
                *self = Self::default();
                return true;
            }
            self.reference = Some((
                if speed > 0.9 * base { now } else { at },
                base.max(speed.min(135.)),
            ));
        } else if (48.0..=135.).contains(&speed) {
            self.reference = Some((now, speed));
        }
        false
    }

    pub(super) fn interrupt(&mut self) {
        self.sample = None;
        self.mm = 0.;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn drive(p: &mut Pace, t: &mut TelemetryFrame, delta: i32) -> bool {
        t.timestamp_ms += 100;
        t.encoders[0].pos = t.encoders[0].pos.wrapping_add(delta);
        t.encoders[1].pos = t.encoders[1].pos.wrapping_sub(delta);
        p.slow(t)
    }

    #[test]
    fn sustained_slowdown_with_both_encoders_advancing() {
        let mut p = Pace::default();
        let mut t = TelemetryFrame::default();
        t.encoders[0].pos = i32::MAX - 120;
        t.encoders[1].pos = i32::MIN + 120;
        for delta in [67, 66, 68, 67, 65, 44, 45, 43] {
            assert!(!drive(&mut p, &mut t, delta));
            assert!(!p.slow(&t));
        }
        assert!(drive(&mut p, &mut t, 44));
    }

    #[test]
    fn compare_only_complete_fresh_windows_at_same_throttle() {
        let mut p = Pace::default();
        let mut t = TelemetryFrame::default();
        for delta in [65, 66, 68, 67, 65, 49, 53, 59, 55, 0, 0] {
            assert!(!drive(&mut p, &mut t, delta));
        }
        p.interrupt();
        for _ in 0..4 {
            assert!(!drive(&mut p, &mut t, 5));
        }
        t.timestamp_ms += 8000;
        for _ in 0..5 {
            assert!(!drive(&mut p, &mut t, 42));
        }
        t.timestamp_ms = 0;
        for _ in 0..6 {
            assert!(!drive(&mut p, &mut t, 21));
        }
    }
}
