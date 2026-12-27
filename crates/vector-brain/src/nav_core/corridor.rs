//! A narrow range beam can clear the edge of a chair before the
//! treads do. Keep recent returns in map coordinates through a pivot.
//! No invalid or missing readings become evidence of free space.
use crate::map::Pose2D;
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
