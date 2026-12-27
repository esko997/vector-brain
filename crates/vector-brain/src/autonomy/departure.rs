//! One straight, time-limited exit from a powered charger. The driver
//! must observe a release of both contacts and clearance of the rear
//! treads before it can hand control to a sweep or exploration turn.
use crate::map::{Pose2D, WHEEL_MM_PER_TICK};
use vector_proto::{SafetyTrip, TelemetryFrame};

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Decision {
    Brake,
    Stop(&'static str),
    Drive(f32, f32),
    Clear(f32),
}

#[derive(Debug)]
pub(super) struct Departure {
    origin: [i32; 2],
    packet: Option<(u32, u64, u64)>,
    off: bool,
    marked: bool,
    target_mm: f32,
    progress: [(f32, u64); 2],
}

impl Departure {
    pub fn new(t: &TelemetryFrame) -> Self {
        Self::scheduled(t, false)
    }

    pub fn scheduled(t: &TelemetryFrame, marked: bool) -> Self {
        // A 48 mm print is only ~22 px at the usual end of rollout.
        // Keep it closer in the very dark alcove. Freeze this choice on
        // the powered launch sample. Zero is also the legacy default.
        let near = marked && (1.0..=10.0).contains(&t.cam_luma);
        Self {
            marked,
            target_mm: if near { 300. } else { 440. },
            origin: [t.encoders[0].pos, t.encoders[1].pos],
            packet: None,
            off: false,
            progress: [(0., 0); 2],
        }
    }
    pub fn step(
        &mut self,
        ms: u64,
        t: &TelemetryFrame,
        pose: Pose2D,
        base: Pose2D,
        slip: bool,
        blocked: bool,
    ) -> Decision {
        use Decision::*;
        if t.safety_trip != SafetyTrip::None
            || t.button_pressed
            || slip
            || blocked
            || t.cliff_mask != 0
            || t.cliff_gray_mask != 0
            || t.cliffs.contains(&0)
            || t.body_temp_c >= 55
            || crate::power::reading(t, true).1.is_some()
            || !t.charger_volts.is_finite()
            || (self.packet.is_none() && !t.on_charger)
        {
            return Stop("departure_blocked");
        }
        if let Some((seq, ts, last)) = self.packet {
            if ms < last
                || t.timestamp_ms < ts
                || t.timestamp_ms - ts > 350
                || ms.saturating_sub(last) > 350
            {
                return Stop("departure_stale");
            }
            if seq == t.seq || ts == t.timestamp_ms {
                return Brake;
            }
            if t.seq.wrapping_sub(seq) > i32::MAX as u32 {
                return Stop("departure_stale");
            }
        }
        self.packet = Some((t.seq, t.timestamp_ms, ms));
        let left = t.encoders[0].pos.wrapping_sub(self.origin[0]) as f32 * WHEEL_MM_PER_TICK;
        let right = self.origin[1].wrapping_sub(t.encoders[1].pos) as f32 * WHEEL_MM_PER_TICK;
        let dist = (left + right) * 0.5;
        let [dx, dy] = [pose.x_mm - base.x_mm, pose.y_mm - base.y_mm];
        let (s, c) = base.yaw_rad.sin_cos();
        let forward = dx * c + dy * s;
        let across = dy * c - dx * s;
        // Avoid an unbounded normalization loop on a corrupt map pose.
        let delta = pose.yaw_rad - base.yaw_rad;
        let yaw = delta.sin().atan2(delta.cos());
        if !(-18.0..=485.).contains(&forward)
            || !(-82.0..=82.).contains(&across)
            || !(-0.48..=0.48).contains(&yaw)
            || left.min(right) < -2.
            || left.max(right) > 490.
            || (left - right).abs() > 32.
            || (forward - dist).abs() > 46.
        {
            return Stop("departure_lane");
        }
        if t.on_charger {
            if self.off || ms >= 950 || left.max(right) > 34. || t.charger_volts <= 4.0 {
                return Stop("departure_power");
            }
        } else {
            self.off = true;
            if t.charger_volts > 1.0 && ms > 550 {
                return Stop("departure_partial");
            }
        }
        for ((prev, when), d) in self.progress.iter_mut().zip([left, right]) {
            if d >= *prev + 1. {
                *when = ms;
                *prev = d;
            }
            if ms.saturating_sub(*when) >= 550 {
                return Stop("departure_stall");
            }
        }
        // The forward range sensor can see the floor as the body crosses
        // the lower ramp. A strong reading below 100 mm always stops.
        let near = t
            .prox
            .filtered_range_mm()
            .is_some_and(|d| d < 100 || (ms >= 1200 && d < 155));
        if near {
            return Stop("departure_range");
        }
        let wood = t.cliffs.iter().all(|&x| x > 300);
        if forward >= self.target_mm || ms >= 5200 {
            // A marked test enters its scan right here instead of
            // planning a drive to the normal 460 mm staging waypoint.
            let clearance = if self.marked { 300. } else { 160. };
            return if self.off && forward >= clearance && left.min(right) >= 155. && wood {
                Clear(forward)
            } else {
                Stop("departure_clearance")
            };
        }
        // Keep the treads together on the charger. Once they have cleared
        // both rails, correct the right tread's observed lead gently.
        let trim = if forward >= 60. && wood {
            (0.014 + 0.18 * yaw).clamp(-0.045, 0.045)
        } else {
            0.
        };
        Drive(0.50 + trim, 0.50 - trim)
    }
}

#[cfg(test)]
mod tests {
    use super::Decision::*;
    use super::*;

    fn start() -> (Departure, TelemetryFrame) {
        let mut t = TelemetryFrame {
            battery_flags: 3,
            battery_volts: 4.06,
            charger_volts: 5.03,
            on_charger: true,
            cliffs: [222, 210, 171, 161],
            ..Default::default()
        };
        t.encoders[0].pos = i32::MAX - 47;
        t.encoders[1].pos = i32::MIN + 70;
        (Departure::new(&t), t)
    }

    fn sample(d: &mut Departure, t: &mut TelemetryFrame, ms: u64, l: f32, r: f32) -> Decision {
        let base = Pose2D {
            x_mm: 280.,
            y_mm: -50.,
            yaw_rad: 3.10,
        };
        let mut pose = base;
        let distance = (l + r) * 0.5;
        pose.x_mm += distance * base.yaw_rad.cos();
        pose.y_mm += distance * base.yaw_rad.sin();
        // Cross the +/- pi boundary as the right tread leads.
        pose.yaw_rad = -std::f32::consts::TAU + base.yaw_rad + 0.08;
        t.seq = t.seq.wrapping_add(1);
        t.timestamp_ms = 1200 + ms;
        t.encoders[0].pos = d.origin[0].wrapping_add((l / WHEEL_MM_PER_TICK).round() as i32);
        t.encoders[1].pos = d.origin[1].wrapping_sub((r / WHEEL_MM_PER_TICK).round() as i32);
        d.step(ms, t, pose, base, false, false)
    }

    fn release(t: &mut TelemetryFrame) {
        t.on_charger = false;
        t.charger_volts = 0.;
        t.battery_flags = 0;
    }

    #[test]
    fn short_marked_departure_uses_only_valid_dark_launch_luma_and_clear_floor() {
        for (marked, luma, near, wood) in [
            (true, 7., true, true),
            (true, 10., true, false),
            (true, 1., true, true),
            (false, 7., false, true),
            (true, 11., false, true),
            (true, 0., false, true),
            (true, f32::NAN, false, true),
        ] {
            let (_, mut t) = start();
            t.cam_luma = luma;
            let mut d = Departure::scheduled(&t, marked);
            assert!(matches!(sample(&mut d, &mut t, 0, 0., 0.), Drive(..)));
            release(&mut t);
            t.cam_luma = if near { 42. } else { 4. };
            t.cliffs = [680, 800, 620, if wood { 710 } else { 150 }];
            for i in 1..=20 {
                let mm = i as f32 * 15.2;
                let decision = sample(&mut d, &mut t, 165 * i, mm, mm);
                if i < 20 || !near {
                    assert!(matches!(decision, Drive(..)), "{decision:?}");
                } else if wood {
                    assert!(matches!(decision, Clear(x) if (x - 304.).abs() < 0.1));
                } else {
                    assert_eq!(decision, Stop("departure_clearance"));
                }
            }
        }
    }

    #[test]
    fn marked_timeout_cannot_pivot_next_to_the_rails() {
        let (_, mut t) = start();
        t.cam_luma = 6.;
        let mut d = Departure::scheduled(&t, true);
        assert!(matches!(sample(&mut d, &mut t, 0, 0., 0.), Drive(..)));
        release(&mut t);
        t.cliffs = [680; 4];
        for i in 1..=26 {
            let mm = i as f32 * 10.;
            let decision = sample(&mut d, &mut t, 200 * i, mm, mm);
            if i == 26 {
                assert_eq!(decision, Stop("departure_clearance"));
            } else {
                assert!(matches!(decision, Drive(..)), "{decision:?}");
            }
        }
    }

    #[test]
    fn independent_encoders_and_four_floor_readings_are_needed_before_a_turn() {
        for rear_still_on_rail in [false, true] {
            let (mut d, mut t) = start();
            t.seq = u32::MAX - 1;
            assert_eq!(sample(&mut d, &mut t, 0, 0., 0.), Drive(0.50, 0.50));
            release(&mut t);
            for i in 1..=26 {
                let mm = i as f32 * 15.;
                if i > 5 {
                    t.cliffs = [640, 825, 666, if rear_still_on_rail { 157 } else { 636 }]
                }
                let result = sample(&mut d, &mut t, i * 200, mm - 2., mm + 2.);
                if i == 26 {
                    if rear_still_on_rail {
                        assert_eq!(result, Stop("departure_clearance"));
                    } else {
                        assert!(matches!(result,Clear(x) if (x-390.).abs()<0.1));
                    }
                } else if i <= 5 || rear_still_on_rail {
                    assert_eq!(result, Drive(0.5, 0.5));
                } else {
                    assert!(matches!(result,Drive(l,r) if l>r && l<=0.545 && r>=0.455));
                }
            }
        }
    }

    #[test]
    fn contact_interruption_stall_and_partial_power_do_not_trigger_another_exit() {
        for (case, reason) in [
            "departure_power",
            "departure_stall",
            "departure_partial",
            "departure_power",
        ]
        .iter()
        .enumerate()
        {
            let (mut d, mut t) = start();
            let mut result = sample(&mut d, &mut t, 0, 0., 0.);
            for i in 1..=10 {
                if case != 0 {
                    release(&mut t);
                }
                if case == 2 {
                    t.charger_volts = 1.55;
                }
                if case == 3 && i >= 3 {
                    t.on_charger = true;
                    t.charger_volts = 5.;
                }
                let mm = i as f32 * 2.;
                result = sample(&mut d, &mut t, i * 100, if case == 1 { 0. } else { mm }, mm);
                if !matches!(result, Drive(..)) {
                    break;
                }
            }
            assert_eq!(result, Stop(reason));
        }
    }

    #[test]
    fn reject_frozen_frames_and_invalid_geometry() {
        let (mut d, mut t) = start();
        assert!(matches!(sample(&mut d, &mut t, 0, 0., 0.), Drive(..)));
        let p = Pose2D::default();
        assert_eq!(d.step(140, &t, p, p, false, false), Brake);
        assert_eq!(d.step(360, &t, p, p, false, false), Stop("departure_stale"));
        for invalid in [f32::NAN, f32::INFINITY, 0.55] {
            let (mut d, t) = start();
            let q = Pose2D {
                yaw_rad: invalid,
                ..p
            };
            assert_eq!(d.step(0, &t, q, p, false, false), Stop("departure_lane"));
        }
    }

    #[test]
    fn floor_motion_range_and_syscon_guards_hold_even_during_a_launch() {
        for i in 0..14 {
            let (mut d, mut t) = start();
            match i {
                0 => t.button_pressed = true,
                1 => t.safety_trip = SafetyTrip::PickedUp,
                2 => t.cliff_mask = 2,
                3 => t.cliff_gray_mask = 4,
                4 => t.cliffs[3] = 0,
                5 => t.body_temp_c = 55,
                6 => t.battery_flags |= 0x20,
                7 => t.battery_flags |= 0x10,
                8 => t.charger_volts = 3.8,
                9 => {
                    t.prox.raw_range_mm = 85;
                    t.prox.signal_rate_mcps = 3400;
                }
                10 => t.charger_volts = f32::NAN,
                11 => release(&mut t),
                _ => (),
            }
            let p = Pose2D::default();
            assert!(
                matches!(d.step(0, &t, p, p, i == 12, i == 13), Stop(_)),
                "case {i}"
            );
        }
    }
}
