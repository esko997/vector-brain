//! End a continuous reverse at the first corroborated lower lip. The two
//! rear channels see dark material together briefly, then one can read the
//! brighter strip on the tray. A single dark tread is not an entry event.
//! All distances here are *per tread*, referenced to this reverse only.
use super::{
    failed_stop, normalize_angle, seat::reverse_mm, NavAction, SafetyTrip, TelemetryFrame,
};

fn wheels(t: &TelemetryFrame) -> [i32; 2] {
    [t.encoders[0].pos, t.encoders[1].pos]
}

fn healthy(t: &TelemetryFrame) -> bool {
    t.safety_trip == SafetyTrip::None
        && !t.on_charger
        && !t.button_pressed
        && t.charger_volts < 0.6
        && crate::power::reading(t, true).1.is_none()
        && t.body_temp_c < 55
        && t.cliff_mask == 0
}

#[derive(Debug, Clone, Copy, Default)]
pub(super) struct Entry {
    wood: Option<(u32, u64, [i32; 2])>,
}

impl Entry {
    /// Called only after two matching ID + backplate poses and a settled
    /// pivot. Creep is never entered directly from a classifier or tag.
    pub fn observe(
        &mut self,
        now: u64,
        t: &TelemetryFrame,
        origin: [i32; 2],
        standoff: f32,
        heading: f32,
    ) -> Option<Crossing> {
        if !healthy(t) || t.cliff_gray_mask != 0 || !(-0.08..0.08).contains(&heading) {
            self.wood = None;
            return None;
        }
        let pos = wheels(t);
        let [l, r] = reverse_mm(origin, pos);
        if t.cliffs.iter().all(|&v| v > 360) && l.min(r) >= 18. {
            self.wood = Some((t.seq, t.timestamp_ms, pos));
            return None;
        }
        let (seq, ms, seen) = self.wood?;
        let advance = reverse_mm(seen, pos);
        let gap = standoff - (l + r) * 0.5;
        // Seven powered approaches reached the first dark return at a
        // remaining optical distance of 92-103 mm. Allow for poll phase.
        if seq != t.seq
            && (1..=450).contains(&t.timestamp_ms.checked_sub(ms)?)
            && advance.iter().all(|v| (0.5..=34.).contains(v))
            && l.min(r) >= 55.
            && l.max(r) <= 155.
            && (l - r).abs() < 10.
            && (78.0..=115.0).contains(&gap)
            && t.cliffs[..2].iter().all(|&v| v > 420)
            && t.cliffs[2..].iter().all(|v| (85..=295).contains(v))
            && t.imu.accel_g[1].abs() < 0.55
        {
            self.wood = None;
            Some(Crossing {
                start: now,
                brake: now,
                last: (t.seq, t.timestamp_ms),
                origin: pos,
                prev: pos,
                heading,
                budget: (gap + 6.).min(98.),
                pulses: 0,
                still: None,
                stripe_side: None,
                last_band: Band::Dark,
            })
        } else {
            None
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub(super) struct Crossing {
    start: u64,
    brake: u64,
    last: (u32, u64),
    origin: [i32; 2],
    prev: [i32; 2],
    heading: f32,
    budget: f32,
    pulses: u8,
    still: Option<(u64, [i32; 2], Band)>,
    stripe_side: Option<bool>,
    last_band: Band,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Band {
    Dark,
    Stripe,
    Transition,
}

fn hold() -> NavAction {
    NavAction {
        stop_motors: true,
        dock_stage: Some("checking_ramp"),
        ..Default::default()
    }
}
fn reject(reason: &'static str) -> NavAction {
    NavAction {
        dock_snag: true,
        ..failed_stop(reason)
    }
}

impl Crossing {
    pub fn brake(&self) -> NavAction {
        NavAction {
            log: Some((
                "dock",
                format!(
                    "Paired dock entry, braking to check ramp ({:.0}mm limit)",
                    self.budget
                ),
            )),
            ..hold()
        }
    }
    /// A stripe must remain on the same side. Near the upper lip the front
    /// channels can darken too. Demand both rear channels on the tray then.
    fn footprint(&mut self, ir: [u16; 4], depth: f32) -> Option<Band> {
        let [fl, fr, a, b] = ir;
        if fl.min(fr) < if depth < 39. { 300 } else { 100 } {
            return None;
        }
        if [a, b].iter().all(|x| (85..=295).contains(x)) {
            return Some(Band::Dark);
        }
        if depth > 61.
            || fl.min(fr) < 440
            || !(85..=260).contains(&a.min(b))
            || !(296..=500).contains(&a.max(b))
            || self.last_band == Band::Transition
        {
            return None;
        }
        let side = a > b;
        if a.min(b) > 205 {
            // One sensor can enter the recessed bay first. Require the
            // same stripe observed at the preceding stop and two bright
            // fronts. The next stop must show both rear sensors dark.
            return (self.stripe_side == Some(side)
                && self.last_band == Band::Stripe
                && (21.0..=50.0).contains(&depth)
                && a.abs_diff(b) >= 125)
                .then_some(Band::Transition);
        }
        (*self.stripe_side.get_or_insert(side) == side).then_some(Band::Stripe)
    }

    pub fn step(&mut self, now: u64, t: &TelemetryFrame, heading: f32, slip: bool) -> NavAction {
        let pos = wheels(t);
        let [l, r] = reverse_mm(self.origin, pos);
        let depth = l.max(r);
        let dt = now.saturating_sub(self.brake);
        let [x, y, z] = t.imu.accel_g;
        // Contact verification always precedes this step. No wiggle on
        // partial power and no turn or pullout on a questionable footprint.
        if t.charger_volts >= 0.6 && !t.on_charger {
            return reject("ramp_partial_contact");
        }
        // Preserve the public stop reason. Record the first matching gate
        // separately, even if the last motor pulse is still settling.
        let guard = if !healthy(t) {
            Some("body")
        } else if !heading.is_finite() || heading.abs() >= 0.14 {
            Some("heading")
        } else if normalize_angle(heading - self.heading).abs() >= 0.128 {
            Some("deflection")
        } else if dt > 1500 {
            Some("settle_timeout")
        } else if now.saturating_sub(self.start) > 16_000 {
            Some("crossing_timeout")
        } else if depth > self.budget {
            Some("depth")
        } else if l.min(r) < -1. {
            Some("direction")
        } else if (l - r).abs() > 6.5 {
            Some("asymmetry")
        } else if !(-0.55..0.55).contains(&y) || (dt >= 700 && y.abs() >= 0.13) {
            // Keep braking through the upper-lip oscillation. While
            // unsettled the independent 0.075 g motion gate still applies.
            Some("tilt")
        } else if t.cliffs.iter().any(|&v| v < 75) {
            Some("floor")
        } else if slip {
            Some("visual_slip")
        } else {
            None
        };
        if let Some(guard) = guard {
            return NavAction {
                ramp_guard: Some(guard),
                log: Some(("dock", format!("Dock stopped (ramp_limit, {guard})"))),
                ..reject("ramp_limit")
            };
        }
        if t.timestamp_ms < self.last.1 || t.timestamp_ms - self.last.1 > 350 {
            return reject("ramp_stale");
        }
        if t.cliff_gray_mask != 0 {
            self.still = None;
            // A transient warning always brakes. No pulse while uncertain.
            return if dt < 400 {
                hold()
            } else {
                reject("ramp_floor")
            };
        }
        if t.seq == self.last.0 || t.timestamp_ms == self.last.1 {
            return hold();
        }
        self.last = (t.seq, t.timestamp_ms);
        if dt < 300
            || !(-1.12..=-0.84).contains(&x)
            || y.abs() >= 0.075
            || !(-0.32..0.33).contains(&z)
            || !(0.90..=1.095).contains(&x.hypot(y).hypot(z))
            || t.imu
                .gyro_dps
                .iter()
                .any(|v| !v.is_finite() || v.abs() >= 5.)
            || t.encoders.iter().any(|e| e.delta != 0)
        {
            self.still = None;
            return hold();
        }
        let Some(band) = self.footprint(t.cliffs, depth) else {
            return reject("ramp_footprint");
        };
        let Some((ms, at, _)) = self
            .still
            .filter(|&(_, at, seen)| at == pos && seen == band)
        else {
            self.still = Some((t.timestamp_ms, pos, band));
            return hold();
        };
        if t.timestamp_ms - ms < 145 {
            return hold();
        }
        let [dl, dr] = reverse_mm(self.prev, at);
        if self.pulses > 0
            && (!(1.0..=10.0).contains(&dl) || !(1.0..=10.0).contains(&dr) || (dl - dr).abs() > 4.0)
        {
            return reject("ramp_no_progress");
        }
        if self.pulses >= 19 || depth + 10. > self.budget {
            return reject("ramp_travel_limit");
        }
        self.prev = pos;
        self.last_band = band;
        self.pulses += 1;
        self.brake = now;
        self.still = None;
        // Correct wheel mismatch and heading in reverse. Both commands
        // remain negative. This never renews a pulse at the next tick.
        let trim = (0.006 * (r - l) - 0.28 * heading).clamp(-0.034, 0.034);
        let ttl = if depth < 52. { 102 } else { 94 };
        NavAction {
            motors: Some((-0.465 - trim, -0.465 + trim, 0., 0., ttl)),
            dock_stage: Some("seating_ramp"),
            log: Some((
                "dock",
                format!(
                    "Ramp pulse {} after {:.1}/{:.1}mm, yaw {:+.1}deg",
                    self.pulses,
                    l,
                    r,
                    heading.to_degrees()
                ),
            )),
            ..Default::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn limits_always_brake_and_report_which_guard_fired() {
        let (crossing, t) = entry();
        for (time, heading, slip, guard) in [
            (410, 0., true, "visual_slip"),
            (430, f32::NAN, false, "heading"),
            (445, -0.14, true, "heading"),
            (470, 0.131, false, "deflection"),
            (2050, 0., false, "settle_timeout"),
        ] {
            let mut c = crossing;
            let act = c.step(time, &t, heading, slip);
            assert!(act.stop_motors && act.motors.is_none() && act.dock_snag);
            assert_eq!(act.dock_failed_reason, Some("ramp_limit"));
            assert_eq!(act.ramp_guard, Some(guard));
        }
    }

    fn entry() -> (Crossing, TelemetryFrame) {
        let mut entry = Entry::default();
        let mut t = TelemetryFrame {
            seq: 1,
            timestamp_ms: 10,
            cliffs: [612; 4],
            ..Default::default()
        };
        let origin = [640, -640];
        t.encoders[0].pos = 300;
        t.encoders[1].pos = -300;
        assert!(entry.observe(100, &t, origin, 172., 0.).is_none());
        t.seq += 1;
        t.timestamp_ms += 300;
        t.encoders[0].pos = 80;
        t.encoders[1].pos = -80;
        t.cliffs = [690, 820, 121, 127];
        (entry.observe(400, &t, origin, 172., 0.).unwrap(), t)
    }

    #[test]
    fn a_split_rear_transition_must_follow_a_known_stripe_and_end_in_a_dark_bay() {
        let (mut c, t) = entry();
        let split = [714, 824, 406, 228];
        assert_eq!(c.footprint(split, 31.), None);
        assert_eq!(c.footprint([704, 852, 420, 143], 25.), Some(Band::Stripe));
        c.last_band = Band::Stripe;
        // Old path through the long-stripe fixture. Both front sensors
        // darkened while one rear was still bright. Brake even at rest.
        let mut blocked = c;
        let mut sample = t.clone();
        sample.seq += 1;
        sample.timestamp_ms += 310;
        sample.encoders[0].pos -= 435;
        sample.encoders[1].pos += 435;
        sample.imu.accel_g = [-1., 0., 0.];
        sample.cliffs = [145, 145, 415, 135];
        let action = blocked.step(710, &sample, 0., false);
        assert!(action.stop_motors && action.motors.is_none());
        assert_eq!(action.dock_failed_reason, Some("ramp_footprint"));
        assert_eq!(c.footprint([704, 852, 219, 420], 31.), None);
        assert_eq!(c.footprint([148, 152, 406, 228], 31.), None);
        assert_eq!(c.footprint([704, 852, 311, 228], 31.), None);
        assert_eq!(c.footprint(split, 11.), None);
        assert_eq!(c.footprint(split, 55.), None);
        assert_eq!(c.footprint(split, 31.), Some(Band::Transition));
        c.last_band = Band::Transition;
        assert_eq!(c.footprint(split, 37.), None);
        assert_eq!(c.footprint([714, 824, 406, 139], 37.), None);
        assert_eq!(c.footprint([714, 824, 132, 230], 37.), Some(Band::Dark));
    }
}
