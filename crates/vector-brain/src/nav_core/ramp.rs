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
        && t.battery_flags & 0x8078 == 0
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
    still: Option<(u64, [i32; 2])>,
    stripe_side: Option<bool>,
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
    fn footprint(&mut self, ir: [u16; 4], depth: f32) -> bool {
        let [fl, fr, a, b] = ir;
        if fl.min(fr) < if depth < 39. { 300 } else { 100 } {
            return false;
        }
        if [a, b].iter().all(|x| (85..=295).contains(x)) {
            return true;
        }
        if depth > 61.
            || fl.min(fr) < 440
            || !(85..=205).contains(&a.min(b))
            || !(296..=500).contains(&a.max(b))
        {
            return false;
        }
        let side = a > b;
        *self.stripe_side.get_or_insert(side) == side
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
        if !healthy(t)
            || slip
            || !heading.is_finite()
            || heading.abs() >= 0.14
            || normalize_angle(heading - self.heading).abs() >= 0.128
            || dt > 1500
            || now.saturating_sub(self.start) > 16_000
            || depth > self.budget
            || l.min(r) < -1.
            || (l - r).abs() > 6.5
            || !(-0.55..0.55).contains(&y)
            || (dt >= 350 && y.abs() >= 0.13)
            || t.cliffs.iter().any(|&v| v < 75)
        {
            return reject("ramp_limit");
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
        if !self.footprint(t.cliffs, depth) {
            return reject("ramp_footprint");
        }
        let Some((ms, at)) = self.still.filter(|&(_, at)| at == pos) else {
            self.still = Some((t.timestamp_ms, pos));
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
