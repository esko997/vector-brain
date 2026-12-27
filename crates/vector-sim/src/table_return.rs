//! Opt-in blind-corner stress cases for the navigator. A narrow range
//! beam can miss a leg after a pivot that leaves a tread in its path.
//! Vary the starting ray, which side has the faster wheel, whether
//! the outward route is known, and the initial pose error together.
use super::{SimConfig, World};
use crate::render::SimpleRng;

pub(super) fn suite() -> Vec<(World, SimConfig)> {
    let room = World::living_room(80.);
    let mut cases = Vec::new();
    for (x, leg) in [(1470., 1150.), (2140., 1850.)] {
        for side in [-1.0_f32, 1.] {
            // Project a ray from the 460 mm staging point through
            // the leg. Offset that ray on both sides of the corner.
            let y0 = (10. + side * 250.) * (x - 460.) / (leg - 460.);
            for offset in [-155., -52., 52., 155.] {
                let y = y0 + offset;
                for bias in [-1.0_f32, 1.] {
                    for known in [false, true] {
                        let mut breadcrumbs = Vec::new();
                        if known {
                            // Travel out in the open aisle and turn beyond
                            // the last leg. Avoid shortcuts through the table.
                            breadcrumbs.extend([(0., 0.), (300., 0.), (750., 0.), (1250., 0.)]);
                            if x > 1600. {
                                breadcrumbs.push((1700., 0.));
                            }
                            breadcrumbs.extend([(x, 0.), (x, y)]);
                        }
                        cases.push((
                            room.clone(),
                            SimConfig {
                                scenario: if known {
                                    "table_aisle"
                                } else {
                                    "table_unmapped"
                                }
                                .into(),
                                seed: 5000 + cases.len() as u64,
                                start_x_mm: x,
                                start_y_mm: y,
                                start_yaw_rad: 1.8 * side + 0.55 * bias,
                                odom_err_x_mm: 35. * side,
                                odom_err_y_mm: 45. * bias,
                                odom_err_yaw_rad: -0.065 * side,
                                left_wheel_scale: 1. - 0.035 * bias,
                                right_wheel_scale: 1. + 0.035 * bias,
                                gyro_bias_dps: 0.4 * bias,
                                start_head_pitch_rad: -0.30,
                                start_lift: 0.,
                                breadcrumbs,
                                max_sim_secs: 90.,
                                camera_delay_ticks: 2,
                                battery_volts: 3.92,
                                one_wheel_stiction: 0.35,
                                tof_lift_crosstalk: true,
                                tread_slip_on_collision: true,
                                direct_dock: false,
                                trace: false,
                                hardware: None,
                            },
                        ));
                    }
                }
            }
        }
    }
    cases
}

/// A fixed seed reproduces the 64 starts in both route conditions.
pub(super) fn varied(batch: u64) -> Vec<(World, SimConfig)> {
    // The original fixture draws yaw within 314 centiradians either way.
    const YAW_LIMIT: f32 = 314. / 100.;
    let mut rng = SimpleRng::new(batch);
    let mut result = Vec::with_capacity(128);
    for i in 0..64 {
        // Vary the post width, table offset, approach line and drift jointly.
        // A pair shares the same scene and start, with separate noise seeds.
        let side = if i % 2 == 0 { 1.0 } else { -1.0 };
        let rear = (i / 2) % 2 == 1;
        let x0 = if rear { 1850. } else { 1150. };
        let x = x0 + 410. + 122. * rng.signed();
        let xshift = 95. * rng.signed();
        let yshift = 69. * rng.signed();
        let half = 30. + 11. * rng.signed();
        let mut room = World::living_room(if i % 5 == 0 {
            5.
        } else {
            68. + 22. * rng.signed()
        });
        for leg in room.obstacles.iter_mut().filter(|o| o.label == "table_leg") {
            let cx = (leg.x0 + leg.x1) / 2. + xshift;
            let cy = (leg.y0 + leg.y1) / 2. + yshift;
            leg.x0 = cx - half;
            leg.x1 = cx + half;
            leg.y0 = cy - half;
            leg.y1 = cy + half;
        }
        let aim = (10. + side * 250. + yshift) * (x - 460.) / (x0 + xshift - 460.);
        let y = (aim + 165. * rng.signed()).clamp(-765., 835.);
        let mut cfg = SimConfig {
            seed: 7000 + i * 2,
            scenario: "table_unmapped".into(),
            start_x_mm: x,
            start_y_mm: y,
            start_yaw_rad: YAW_LIMIT * rng.signed(),
            odom_err_x_mm: 75. * rng.signed(),
            odom_err_y_mm: 80. * rng.signed(),
            odom_err_yaw_rad: 0.11 * rng.signed(),
            left_wheel_scale: 1. + 0.052 * rng.signed(),
            right_wheel_scale: 1. + 0.052 * rng.signed(),
            gyro_bias_dps: 0.55 * rng.signed(),
            start_head_pitch_rad: -0.30,
            start_lift: 0.,
            breadcrumbs: vec![],
            max_sim_secs: 90.,
            camera_delay_ticks: if i % 3 == 1 { 3 } else { 2 },
            battery_volts: 3.9 + 0.16 * rng.signed(),
            one_wheel_stiction: 0.35,
            tof_lift_crosstalk: true,
            tread_slip_on_collision: true,
            direct_dock: false,
            trace: false,
            hardware: None,
        };

        result.push((room.clone(), cfg.clone()));
        cfg.seed += 1;
        cfg.scenario = "table_aisle".into();
        cfg.breadcrumbs = vec![(0., 0.), (350., 0.), (730., 0.), (1140., 0.)];
        if rear {
            cfg.breadcrumbs.push((1640., 0.));
        }
        cfg.breadcrumbs.extend([(x, 0.), (x, y / 2.), (x, y)]);
        result.push((room, cfg));
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn batch_changes_the_room_without_changing_start_conditions_within_pairs() {
        let a = varied(97716);
        let b = varied(1103482);
        assert_eq!(a.len(), 128);
        assert_ne!(a[0].1.start_x_mm, b[0].1.start_x_mm);
        for rooms in [a, b, varied(0)] {
            for pair in rooms.chunks_exact(2) {
                let (first, second) = (&pair[0].1, &pair[1].1);
                assert!(first.breadcrumbs.is_empty() && !second.breadcrumbs.is_empty());
                assert_eq!(first.start_x_mm, second.start_x_mm);
                assert_eq!(first.start_y_mm, second.start_y_mm);
                assert_eq!(first.odom_err_yaw_rad, second.odom_err_yaw_rad);
                for (w, c) in pair {
                    assert!(!w.collides(c.start_x_mm, c.start_y_mm, c.start_yaw_rad));
                    for &(x, y) in c.breadcrumbs.iter().skip(1) {
                        assert!(!w.collides(x, y, 0.));
                    }
                }
            }
        }
    }

    #[test]
    fn paired_runs_start_clear_and_keep_the_same_physics() {
        let cases = suite();
        assert_eq!(cases.len(), 64);
        let mut seeds = std::collections::HashSet::new();
        for (room, cfg) in &cases {
            assert!(seeds.insert(cfg.seed));
            assert!(!room.collides(cfg.start_x_mm, cfg.start_y_mm, cfg.start_yaw_rad));
            for &(x, y) in cfg.breadcrumbs.iter().skip(1) {
                assert!(!room.collides(x, y, 0.));
            }
        }
        for pair in cases.chunks_exact(2) {
            let (a, b) = (&pair[0].1, &pair[1].1);
            assert_eq!(a.start_x_mm, b.start_x_mm);
            assert_eq!(a.start_y_mm, b.start_y_mm);
            assert_eq!(a.left_wheel_scale, b.left_wheel_scale);
            assert_eq!(a.right_wheel_scale, b.right_wheel_scale);
            assert!(a.breadcrumbs.is_empty() && !b.breadcrumbs.is_empty());
        }
    }
}
