//! Classify a lateral acceleration impulse with the motors braked.
//! The accelerometer is mounted on the head. A moving sample alone cannot
//! distinguish a bump at the ramp lip from a sustained tilt onto a rail.
use vector_proto::TelemetryFrame;

#[derive(Clone, Copy, Debug)]
pub(super) struct RollBrake {
    pub start_ms: u64,
    seq: u32,
    body_ms: u64,
    pub ramp: bool,
    still: Option<(u32, u64, [i32; 2])>,
}

impl RollBrake {
    pub fn new(now_ms: u64, t: &TelemetryFrame) -> Self {
        Self {
            start_ms: now_ms,
            seq: t.seq,
            body_ms: t.timestamp_ms,
            ramp: false,
            still: None,
        }
    }

    /// None keeps the brake applied. A positive decision on the ramp
    /// needs two level samples with stationary wheels. A fresh reading
    /// that still shows a tilt is sufficient to reject the reverse.
    pub fn level(&mut self, now_ms: u64, t: &TelemetryFrame) -> Option<bool> {
        let elapsed = now_ms.saturating_sub(self.start_ms);
        if !(200..450).contains(&elapsed)
            || t.seq == self.seq
            || t.timestamp_ms.saturating_sub(self.body_ms) < 150
        {
            return None;
        }
        let [x, y, z] = t.imu.accel_g;
        if !self.ramp || y.abs() >= 0.12 {
            return Some(y.abs() < 0.12);
        }
        let stable = (-1.12..=-0.84).contains(&x)
            && y.abs() < 0.08
            && z.abs() < 0.30
            && t.imu.gyro_dps.iter().all(|v| v.abs() < 6.0);
        if !stable {
            self.still = None;
            return None;
        }
        let pos = [t.encoders[0].pos, t.encoders[1].pos];
        if let Some((seq, ts, prev)) = self.still {
            if t.seq == seq || t.timestamp_ms <= ts {
                return None;
            }
            if prev[0].abs_diff(pos[0]) <= 2 && prev[1].abs_diff(pos[1]) <= 2 {
                return (t.timestamp_ms - ts >= 70).then_some(true);
            }
        }
        self.still = Some((t.seq, t.timestamp_ms, pos));
        None
    }
}
