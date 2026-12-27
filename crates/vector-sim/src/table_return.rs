//! Opt-in blind-corner stress cases for the navigator. A narrow range
//! beam can miss a leg after a pivot that leaves a tread in its path.
//! Vary the starting ray, which side has the faster wheel, whether
//! the outward route is known, and the initial pose error together.
use super::{SimConfig, World};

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

#[cfg(test)]
mod tests {
    use super::*;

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
