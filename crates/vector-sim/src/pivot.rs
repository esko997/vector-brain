//! A measured difference between tread travel during counter-rotation.
//! Opt-in only. These ratios are from encoders during 47 half-turns
//! between 163 and 196 degrees, not a measured yaw or chassis offset.
//! Keep the same angular travel at the same command. Report translation
//! to wheel odometry so TurnAim can observe it in the ordinary way.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Profile {
    Lower,
    Median,
    Upper,
}

impl Profile {
    pub fn parse(name: &str) -> Option<Self> {
        match name {
            "lower" => Some(Self::Lower),
            "median" => Some(Self::Median),
            "upper" => Some(Self::Upper),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Lower => "pivot_lower",
            Self::Median => "pivot_median",
            Self::Upper => "pivot_upper",
        }
    }

    /// Right over left encoder distance, rounded to 0.01. Select the
    /// direction of this pulse, including small countersteering pulses.
    pub fn velocities(self, left: f32, right: f32) -> (f32, f32) {
        if left * right >= 0. {
            return (left, right);
        }
        let (ccw, cw) = match self {
            Self::Lower => (1.16, 1.20),
            Self::Median => (1.20, 1.24),
            Self::Upper => (1.24, 1.29),
        };
        let ratio = if right > 0. { ccw } else { cw };
        let diff = right - left;
        let l = -diff / (1. + ratio);
        (l, l + diff)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preserves_turn_rate_and_does_not_change_straight_motion() {
        for p in [Profile::Lower, Profile::Median, Profile::Upper] {
            assert_eq!(p.velocities(-47., -52.), (-47., -52.));
            assert_eq!(p.velocities(0., 52.), (0., 52.));
            for (l, r) in [(-80., 74.), (93., -89.)] {
                let (a, b) = p.velocities(l, r);
                assert!(((b - a) - (r - l)).abs() < 1e-4);
                assert!(b.abs() > a.abs() && a * l > 0. && b * r > 0.);
            }
        }
    }

    #[test]
    fn opposite_half_turns_drift_towards_the_same_side() {
        for s in [1., -1.] {
            let (l, r) = Profile::Median.velocities(-80. * s, 80. * s);
            let omega = (r - l) / 84.;
            // Integral of v*sin(yaw) during a half rotation.
            let dy = (l + r) / omega;
            assert!((7.0..9.5).contains(&dy));
            assert!(((-r / l) - if s > 0. { 1.20 } else { 1.24 }).abs() < 1e-5);
        }
    }
}
