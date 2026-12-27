//! A narrow range beam can clear the edge of a chair before the
//! treads do. Keep recent returns in map coordinates through a pivot.
//! No invalid or missing readings become evidence of free space.
use crate::map::{normalize_angle, Pose2D};
use std::collections::VecDeque;

const MEMORY_MS: u64 = 4000;
const LOOK_MM: f32 = 130.;
const HALF_WIDTH_MM: f32 = 48.;

#[derive(Debug, Default, Clone)]
pub(super) struct Corridor {
    points: VecDeque<(u64, f32, f32)>,
}

impl Corridor {
    pub(super) fn observe(&mut self, now: u64, pose: Pose2D, range: Option<u16>) {
        if self.points.back().is_some_and(|&(t, _, _)| t > now) {
            self.points.clear();
        }
        while self
            .points
            .front()
            .is_some_and(|&(t, _, _)| now.saturating_sub(t) > MEMORY_MS)
        {
            self.points.pop_front();
        }
        if let Some(d @ 21..=420) = range {
            let (s, c) = pose.yaw_rad.sin_cos();
            let (x, y) = (pose.x_mm + d as f32 * c, pose.y_mm + d as f32 * s);
            if self
                .points
                .back()
                .is_some_and(|&(t, u, v)| now.saturating_sub(t) < 150 && (u - x).hypot(v - y) < 8.)
            {
                return;
            }
            if self.points.len() == 96 {
                self.points.pop_front();
            }
            self.points.push_back((now, x, y));
        }
    }

    pub(super) fn blocked(&self, pose: Pose2D) -> bool {
        let (s, c) = pose.yaw_rad.sin_cos();
        self.points.iter().any(|&(_, x, y)| {
            let (dx, dy) = (x - pose.x_mm, y - pose.y_mm);
            let ahead = c * dx + s * dy;
            (0.0..LOOK_MM).contains(&ahead) && (c * dy - s * dx).abs() < HALF_WIDTH_MM
        })
    }
}

/// Sign of the left motor during an in-place detour. Positive yaw
/// requires the left wheel to move backward and the right one forward.
pub(super) fn turn_left_motor(
    pose: Pose2D,
    home: Pose2D,
    waypoints: &VecDeque<(f32, f32)>,
    attempt: u8,
) -> f32 {
    let turn = waypoints.iter().find_map(|&(x, y)| {
        let (dx, dy) = (x - pose.x_mm, y - pose.y_mm);
        (dx.hypot(dy) >= 95.).then(|| normalize_angle(dy.atan2(dx) - pose.yaw_rad))
    });
    if let Some(err) = turn.filter(|d| d.abs() > 0.35) {
        return -err.signum();
    }
    // If the route still points straight through the obstacle, keep
    // the existing sidestep: create room to turn back toward home.
    // Try the other side every third replan if it hasn't helped.
    let bearing = (home.y_mm - pose.y_mm).atan2(home.x_mm - pose.x_mm);
    let err = normalize_angle(bearing - pose.yaw_rad);
    let side = if err.abs() > 0.15 {
        err.signum()
    } else if attempt % 2 == 1 {
        1.
    } else {
        -1.
    };
    if attempt % 3 == 0 {
        -side
    } else {
        side
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn track_width_matters_after_the_range_beam_clears_a_corner() {
        let mut history = Corridor::default();
        let mut pose = Pose2D::default();
        history.observe(120, pose, Some(242));
        assert!(!history.blocked(pose));
        pose.x_mm = 140.;
        pose.y_mm = 31.;
        history.observe(1900, pose, None);
        assert!(history.blocked(pose));
        pose.y_mm = 54.;
        assert!(!history.blocked(pose));
        pose.y_mm = 0.;
        pose.yaw_rad = std::f32::consts::FRAC_PI_2;
        assert!(!history.blocked(pose));
        pose.yaw_rad = 0.;
        history.observe(4120, pose, None);
        assert!(history.blocked(pose));
        history.observe(4121, pose, None);
        assert!(!history.blocked(pose));
    }

    #[test]
    fn nearby_points_are_bounded_and_do_not_survive_a_clock_reset() {
        let pose = Pose2D::default();
        let mut history = Corridor::default();
        for t in 0..400 {
            history.observe(t, pose, Some(if t % 2 == 0 { 71 } else { 101 }));
        }
        assert!(history.blocked(pose));
        assert_eq!(history.points.len(), 96);
        history.observe(0, pose, None);
        assert!(!history.blocked(pose));
    }

    #[test]
    fn follows_the_first_actionable_waypoint_on_either_side_including_across_pi() {
        for yaw in [0.0_f32, 3.12, -3.10] {
            for side in [-1.0_f32, 1.] {
                let pose = Pose2D {
                    yaw_rad: yaw,
                    ..Default::default()
                };
                let (s, c) = (yaw + 0.64 * side).sin_cos();
                let waypoints = VecDeque::from([(0., 2.), (260. * c, 260. * s)]);
                for attempt in 1..=4 {
                    assert_eq!(turn_left_motor(pose, pose, &waypoints, attempt), -side);
                }
            }
        }
    }
}
