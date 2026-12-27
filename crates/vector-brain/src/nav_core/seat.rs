//! A hard pitch oscillation at the upper lip can outlast the normal brake.
//! In this one geometry, wait for the head to settle and finish the
//! last few millimetres in bounded, individually observed straight pulses.
use super::{failed_stop, normalize_angle, NavAction, SafetyTrip, TelemetryFrame};

const TICK: f32 = crate::map::WHEEL_MM_PER_TICK;

#[derive(Clone, Copy, Debug)]
pub(super) struct Seating {
    start_ms: u64,
    last_ms: u64,
    last_body_ms: u64,
    last_seq: u32,
    yaw: f32,
    origin: [i32; 2],
    prev: [i32; 2],
    budget_mm: f32,
    pulses: u8,
    still: Option<(u64, [i32; 2])>,
}

fn wheels(t: &TelemetryFrame) -> [i32; 2] {
    [t.encoders[0].pos, t.encoders[1].pos]
}
pub(super) fn reverse_mm(start: [i32; 2], now: [i32; 2]) -> [f32; 2] {
    [
        start[0].wrapping_sub(now[0]) as f32 * TICK,
        now[1].wrapping_sub(start[1]) as f32 * TICK,
    ]
}

impl Seating {
    pub fn new(ms: u64, t: &TelemetryFrame, yaw: f32, remaining: f32) -> Self {
        Self {
            start_ms: ms,
            last_ms: ms,
            last_body_ms: t.timestamp_ms,
            last_seq: t.seq,
            yaw,
            origin: wheels(t),
            prev: wheels(t),
            budget_mm: remaining.clamp(0., 46.),
            pulses: 0,
            still: None,
        }
    }

    pub fn step(&mut self, ms: u64, t: &TelemetryFrame, yaw: f32, slip: bool) -> NavAction {
        let mut stop = NavAction {
            stop_motors: true,
            dock_stage: Some("settling_apron"),
            ..Default::default()
        };
        // Contact verification always runs before this sub-state in step().
        let elapsed = ms.saturating_sub(self.last_ms);
        let [x, y, z] = t.imu.accel_g;
        let pos = wheels(t);
        let [l, r] = reverse_mm(self.origin, pos);
        let high = l.max(r);
        if ms.saturating_sub(self.start_ms) > 10500
            || elapsed > 2000
            || high > self.budget_mm + 1.0
            || (l - r).abs() > 5.5
            || l.min(r) < -1.0
            || !yaw.is_finite()
            || normalize_angle(yaw - self.yaw).abs() > 0.075
            || t.safety_trip != SafetyTrip::None
            || t.button_pressed
            || t.battery_flags & 0x8078 != 0
            || slip
            || t.charger_volts > 0.6
            || t.cliff_mask != 0
            || t.cliff_gray_mask != 0
            || t.cliffs[..2].iter().any(|&v| v < 100)
            || t.cliffs[2..].iter().any(|v| !(85..=295).contains(v))
            || !(-0.48..=0.48).contains(&y)
            || (elapsed > 350 && y.abs() >= 0.15)
        {
            return failed_stop("apron_limit");
        }
        if t.seq == self.last_seq || t.timestamp_ms <= self.last_body_ms {
            return stop;
        }
        if t.timestamp_ms - self.last_body_ms > 360 {
            return failed_stop("apron_stale");
        }
        self.last_seq = t.seq;
        self.last_body_ms = t.timestamp_ms;
        let stable = (-1.10..=-0.88).contains(&x)
            && y.abs() < 0.075
            && z.abs() < 0.15
            && t.imu.gyro_dps.iter().all(|v| v.abs() < 5.0);
        if elapsed < 300 || !stable {
            self.still = None;
            return stop;
        }
        let prev = self.still;
        let Some((stamp, at)) = prev else {
            self.still = Some((t.timestamp_ms, pos));
            return stop;
        };
        if at[0].abs_diff(pos[0]) > 2 || at[1].abs_diff(pos[1]) > 2 {
            self.still = Some((t.timestamp_ms, pos));
            return stop;
        }
        if t.timestamp_ms - stamp < 160 {
            return stop;
        }
        let progress = reverse_mm(self.prev, pos);
        if self.pulses > 0 && progress.iter().any(|v| !(1.0..=12.0).contains(v)) {
            return failed_stop("apron_no_progress");
        }
        if self.pulses >= 7 || high + 7.0 > self.budget_mm {
            return failed_stop("apron_travel_limit");
        }
        self.still = None;
        self.last_ms = ms;
        self.prev = pos;
        self.pulses += 1;
        stop.stop_motors = false;
        stop.motors = Some((-0.475, -0.475, 0., 0., 100));
        stop.dock_stage = Some("seating_apron");
        stop.log = Some((
            "dock",
            format!(
                "Level apron, seating pulse {} after {:.0}/{:.0}mm",
                self.pulses, high, self.budget_mm
            ),
        ));
        stop
    }
}
