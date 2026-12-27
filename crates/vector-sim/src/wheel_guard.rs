//! Optional feedback model for the isolated navigation simulator.
//! Mirror vector-body/src/safety.rs at 20 ms physics steps. Contact
//! with an obstacle is *not* an input to the real encoder guard.

#[derive(Default)]
pub(crate) struct WheelGuard {
    start: Option<u64>,
    direction: [i8; 2],
    anchor: [i32; 2],
}

impl WheelGuard {
    pub(crate) fn stalled(&mut self, at: u64, command: [f32; 2], enc: [i32; 2]) -> bool {
        if command[0].abs().max(command[1].abs()) <= 0.30 {
            self.start = None;
            return false;
        }
        let direction = command.map(|u| {
            if u > 0.15 {
                1
            } else if u < -0.15 {
                -1
            } else {
                0
            }
        });
        if self.direction != direction
            || self.start.is_none_or(|t| t > at)
            || enc
                .iter()
                .zip(self.anchor)
                .any(|(x, y)| x.wrapping_sub(y).unsigned_abs() >= 8)
        {
            self.start = Some(at);
            self.anchor = enc;
            self.direction = direction;
            return false;
        }
        self.start.is_some_and(|t| at.saturating_sub(t) > 1100)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotating_either_wheel_resets_the_clock_even_at_an_obstacle() {
        let mut g = WheelGuard::default();
        let go = [0.46; 2];
        for tick in 0..300 {
            assert!(!g.stalled(tick * 20, go, [0, -(tick as i32)]));
        }
        let mut g = WheelGuard::default();
        assert!(!g.stalled(0, go, [23, -24]));
        assert!(!g.stalled(1100, go, [30, -31]));
        assert!(g.stalled(1120, go, [30, -31]));
        assert!(!g.stalled(1140, go, [31, -31]));
    }

    #[test]
    fn reverse_idle_and_turn_all_rearm_the_guard() {
        let mut g = WheelGuard::default();
        let enc = [32, -76];
        let go = [0.4; 2];
        assert!(!g.stalled(0, go, enc));
        assert!(!g.stalled(1100, [0.3, 0.0], enc));
        assert!(!g.stalled(1300, go, enc));
        assert!(!g.stalled(2420, [-0.4; 2], enc));
        assert!(!g.stalled(3440, [-0.4, 0.4], enc));
        assert!(!g.stalled(4540, [-0.4, 0.4], enc));
        assert!(g.stalled(4560, [-0.4, 0.4], enc));
    }
}
