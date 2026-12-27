//! The chassis-mounted range sensor can see the floor when the rear treads
//! are on the charger ramp. The IMU moves with the head, so measuring this
//! requires both head position and a fresh stationary flat-floor reference.
//! This classifier can only authorize a short straight pulse, never a turn.
use super::{
    failed_stop, normalize_angle, seat::reverse_mm, NavAction, SafetyTrip, TelemetryFrame,
};

const HEAD_RAD_PER_TICK: f32 = 0.002143;
const PULSE_MS: u64 = 165;

fn position(t: &TelemetryFrame) -> [i32; 2] {
    [t.encoders[0].pos, t.encoders[1].pos]
}

// Inverted right encoder. Keep the two direction conventions explicit.
fn forward_mm(start: [i32; 2], end: [i32; 2]) -> [f32; 2] {
    reverse_mm(end, start)
}

fn clean(t: &TelemetryFrame) -> bool {
    !t.on_charger
        && t.charger_volts < 0.6
        && !t.button_pressed
        && t.battery_flags & 0x8078 == 0
        && t.body_temp_c < 55
        && t.safety_trip == SafetyTrip::None
        && t.cliff_mask == 0
        && t.cliff_gray_mask == 0
        && t.cliffs.iter().all(|&v| v >= 75)
}

fn pitch(t: &TelemetryFrame) -> f32 {
    let [x, _, z] = t.imu.accel_g;
    z.atan2(-x) - t.encoders[3].pos as f32 * HEAD_RAD_PER_TICK
}

#[derive(Clone, Copy, Debug)]
struct Still {
    ms: u64,
    seq: u32,
    wheels: [i32; 2],
    head: i32,
    pitch: f32,
}

impl Still {
    fn sample(t: &TelemetryFrame, limit: f32) -> Option<Self> {
        let [x, y, z] = t.imu.accel_g;
        (clean(t)
            && (-1.12..=-0.74).contains(&x)
            && y.abs() < 0.10
            && (0.88..=1.12).contains(&x.hypot(y).hypot(z))
            && t.imu.gyro_dps.iter().all(|v| v.abs() < limit)
            && [0, 1, 3].iter().all(|&i| t.encoders[i].delta == 0))
        .then(|| Self {
            ms: t.timestamp_ms,
            seq: t.seq,
            wheels: position(t),
            head: t.encoders[3].pos,
            pitch: pitch(t),
        })
    }

    fn follows(self, prev: Self) -> bool {
        self.seq != prev.seq
            && (60..=300).contains(&self.ms.saturating_sub(prev.ms))
            && self.wheels == prev.wheels
            && self.head == prev.head
            && (self.pitch - prev.pitch).abs() < 0.025
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Floor {
    prior: Option<Still>,
    level: Option<(u64, f32)>,
}

impl Floor {
    pub fn observe(&mut self, t: &TelemetryFrame) {
        let sample = Still::sample(t, 3.5)
            .filter(|_| t.cliffs.iter().all(|&c| c > 450) && t.imu.accel_g[1].abs() < 0.08);
        if let (Some(s), Some(prev)) = (sample, self.prior) {
            if s.follows(prev) {
                let reference = match self.level {
                    Some((ms, r))
                        if s.ms.saturating_sub(ms) < 12_000 && (r - s.pitch).abs() < 0.05 =>
                    {
                        0.75 * r + 0.25 * s.pitch
                    }
                    _ => 0.5 * (prev.pitch + s.pitch),
                };
                self.level = Some((s.ms, reference));
            }
        }
        self.prior = sample;
    }

    pub fn recent(&self, t: &TelemetryFrame) -> Option<f32> {
        let (ms, r) = self.level?;
        (t.timestamp_ms.checked_sub(ms)? <= 12_000).then_some(r)
    }
}

#[derive(Clone, Copy, Debug)]
struct Reading {
    at: Still,
    range: u16,
    signal: f32,
}

#[derive(Clone, Copy, Debug)]
struct Probe {
    start: Reading,
    prev: Reading,
    pulsed_at: u64,
    count: u8,
    yaw: f32,
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Pullout {
    near_ramp: bool,
    blocked_at: Option<u64>,
    still: Option<Reading>,
    probe: Option<Probe>,
    used: bool,
}

fn brake() -> NavAction {
    NavAction {
        stop_motors: true,
        dock_stage: Some("checking_lip"),
        ..Default::default()
    }
}

fn blocked(why: &str) -> NavAction {
    let mut act = failed_stop("pullout_blocked");
    act.log = Some(("dock", format!("Pullout stopped: {why}")));
    act
}

impl Pullout {
    pub fn new(near_ramp: bool) -> Self {
        Self {
            near_ramp,
            ..Self::default()
        }
    }

    /// Return None to use ordinary pullout control. Discount time spent at
    /// rest from its steering schedule, counting each pulse as actual drive.
    pub fn step(
        &mut self,
        now: u64,
        t: &TelemetryFrame,
        stage_start: &mut u64,
        yaw_error: f32,
        flat: Option<f32>,
        slip: bool,
    ) -> Option<NavAction> {
        let close = t.prox.filtered_range_mm().is_some_and(|d| d < 105);
        if self.probe.is_none() && !close {
            if let Some(start) = self.blocked_at {
                // A dead sensor or safety event is not a new clear view.
                if !clean(t)
                    || slip
                    || !(21..=1200).contains(&t.prox.raw_range_mm)
                    || t.prox.signal_rate_mcps == 0
                {
                    return Some(blocked("invalid sample after braking"));
                }
                self.blocked_at = None;
                *stage_start += now.saturating_sub(start);
                self.still = None;
            }
            return None;
        }
        let start = *self.blocked_at.get_or_insert(now);
        let elapsed = now.saturating_sub(start);
        let d = t.prox.raw_range_mm;
        let signal = t.prox.signal_rate_mcps as f32;
        let front_clear = t.cliffs[..2].iter().all(|&v| v > 300);
        let valid = clean(t)
            && !slip
            && front_clear
            && yaw_error.abs() < 0.14
            && t.prox.spad_count >= 160
            && (80..=1200).contains(&d)
            && (500.0..=11000.0).contains(&signal);
        if let Some(p) = self.probe {
            let pulse_age = now.saturating_sub(p.pulsed_at);
            let [l, r] = forward_mm(p.start.at.wheels, position(t));
            if !valid
                || elapsed > 2200
                || pulse_age > PULSE_MS + 540
                || normalize_angle(yaw_error - p.yaw).abs() > 0.08
                || l.min(r) < -1.
                || l.max(r) > 40.
                || (l - r).abs() > 6.
                || t.imu.accel_g[1].abs() > 0.30
                || t.timestamp_ms < p.prev.at.ms
                || t.timestamp_ms - p.prev.at.ms > 750
                || d + 8 < p.prev.range
                || d + 5 < p.prev.range && signal > 1.05 * p.prev.signal
                || signal > 1.15 * p.prev.signal
            {
                return Some(blocked("probe safety or closing range"));
            }
            if pulse_age < PULSE_MS {
                // Do not renew, turn, move the head or truncate this TTL.
                return Some(NavAction {
                    dock_stage: Some("probing_lip"),
                    ..Default::default()
                });
            }
            if pulse_age < PULSE_MS + 130 {
                return Some(brake());
            }
        } else {
            if elapsed >= 800 {
                return Some(blocked("no confirmed ramp exit"));
            }
            if elapsed < 220
                || !self.near_ramp
                || self.used
                || !valid
                || flat.is_none()
                || start.saturating_sub(*stage_start) >= 500
            {
                self.still = None;
                return Some(brake());
            }
        }
        let Some(reference) = flat else {
            return Some(blocked("lost floor reference"));
        };
        let Some(at) = Still::sample(t, 6.) else {
            self.still = None;
            return Some(brake());
        };
        let bp = (at.pitch - reference).to_degrees();
        let on_bridge = (-14.0..=-7.0).contains(&bp) && t.cliffs[2..].iter().any(|&v| v <= 260);
        let entry_ok = on_bridge && close;
        let current = Reading {
            at,
            range: d,
            signal,
        };
        if self.probe.is_none() && !entry_ok {
            self.still = None;
            return Some(brake());
        }
        let previous = self.still.replace(current);
        let Some(prior) = previous.filter(|s| at.follows(s.at)) else {
            return Some(brake());
        };
        let mut p = match self.probe {
            Some(p) => {
                let [l, r] = forward_mm(p.prev.at.wheels, at.wheels);
                if !(2.5..=19.).contains(&l) || !(2.5..=19.).contains(&r) || (l - r).abs() > 5. {
                    return Some(blocked("no straight progress or obstacle closing"));
                }
                // Two settled packets must independently indicate clearance.
                // A missing or invalid sensor reading is never clearance.
                let clears = |s: Reading| {
                    s.range >= 105
                        || (s.range >= 90 && s.signal < 2800. && s.signal < 0.8 * p.prev.signal)
                };
                if clears(current) && clears(prior) {
                    *stage_start += elapsed.saturating_sub(PULSE_MS * p.count as u64);
                    self.probe = None;
                    self.still = None;
                    self.blocked_at = None;
                    self.used = true;
                    let mut act = brake();
                    act.log = Some((
                        "dock",
                        format!("Ramp exit clear after {} pulses, {d}mm", p.count),
                    ));
                    return Some(act);
                }
                if !close || !on_bridge || clears(prior) {
                    return Some(brake());
                }
                let [l, r] = forward_mm(p.start.at.wheels, at.wheels);
                let relieved = signal < 0.85 * p.prev.signal
                    || at.pitch - p.prev.at.pitch >= 1_f32.to_radians()
                    || d >= p.prev.range + 6;
                if !relieved
                    || p.count >= 3
                    || l.max(r) + 19. > 40.
                    || elapsed + PULSE_MS + 210 > 2200
                {
                    return Some(blocked("no ramp relief or pulse budget spent"));
                }
                p
            }
            None => Probe {
                start: current,
                prev: current,
                count: 0,
                pulsed_at: now,
                yaw: yaw_error,
            },
        };
        p.count += 1;
        p.prev = current;
        p.pulsed_at = now;
        self.probe = Some(p);
        self.still = None;
        Some(NavAction {
            motors: Some((0.43, 0.43, 0., 0., PULSE_MS as u32)),
            dock_stage: Some("probing_lip"),
            log: Some((
                "dock",
                format!(
                    "Straight ramp exit pulse {} at {d}mm, {signal:.0} mcps, pitch {bp:.1}deg",
                    p.count
                ),
            )),
            ..Default::default()
        })
    }
}
