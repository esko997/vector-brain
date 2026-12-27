//! Additional tray hypotheses in encoder coordinates. The 56 mm sensor
//! spacing, a 10 mm lower lip and a ~36 mm strip leave a dark bay before
//! the front sensors see the ramp. The original stress cases stay intact.
//! These dimensions have no role in the production docking controller.
use crate::sim::{SeatProfile, SimConfig};
use crate::world::{DockContact, World};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FieldTray {
    Nominal,
    Short,
    Deep,
}

impl FieldTray {
    pub fn reflectance(self, i: usize, sx: f32, sy: f32) -> f32 {
        let strip_end = match self {
            Self::Nominal => 14.,
            Self::Short => 21.,
            Self::Deep => 9.,
        };
        if sx > 50. {
            145.
        } else if sx <= strip_end {
            if i == 2 {
                135.
            } else {
                225.
            }
        } else if sy.abs() < 18. {
            if i < 2 {
                375.
            } else {
                415.
            }
        } else {
            135.
        }
    }

    /// Apply the delay to first contact only. Never turn a rail miss,
    /// excessive yaw or a partial reading into a full contact.
    pub fn contact(self, x: f32, centered: bool, raw: DockContact) -> DockContact {
        let onset = match self {
            Self::Nominal => 5.,
            Self::Short => 11.,
            Self::Deep => -2.,
        };
        if x <= onset || (!centered && raw == DockContact::Partial && x <= onset + 6.) {
            raw
        } else {
            DockContact::None
        }
    }

    /// Only for isolated seating commands. Typical measured reverse
    /// pulses covered 5.5 mm, with the leading tread changing at the lip.
    pub fn gains(self, x: f32) -> (f32, f32) {
        let (l, r) = if x > 58. {
            (120., 144.)
        } else if x > 28. {
            (120., 96.)
        } else {
            (108., 114.)
        };
        match self {
            Self::Nominal => (l, r),
            Self::Short => (1.08 * r, 1.08 * l),
            Self::Deep => (0.92 * l, 0.92 * r),
        }
    }
}

pub fn suite() -> Vec<(World, SimConfig)> {
    let controls = crate::survey_approach_suite();
    let mut result = Vec::new();
    for (start, label, field) in [
        (1900, "field_nominal", FieldTray::Nominal),
        (2000, "field_short", FieldTray::Short),
        (2100, "field_deep", FieldTray::Deep),
    ] {
        for (i, (world, original)) in controls[..20].iter().enumerate() {
            let mut cfg = original.clone();
            cfg.seed = start + i as u64;
            cfg.scenario = "field_approach".into();
            cfg.battery_volts = 4.06;
            let h = cfg.hardware.as_mut().unwrap();
            h.label = label;
            h.ramp_model.as_mut().unwrap().seat_model = Some(SeatProfile {
                field: Some(field),
                ..SeatProfile::default()
            });
            result.push((world.clone(), cfg));
        }
    }
    result
}

/// New start poses, print mounting errors and independent noise seeds.
/// Optical offsets are deliberately applied to the paper alone.
pub fn offset_suite() -> Vec<(World, SimConfig)> {
    let base = suite();
    let mut result = Vec::new();
    for (start, recess, sign) in [(2200, 10., -1.), (2300, 16., 1.)] {
        for (i, (world, original)) in base[..20].iter().enumerate() {
            let mut cfg = original.clone();
            cfg.seed = start + i as u64;
            cfg.scenario = "offset_approach".into();
            let side = if i % 2 == 0 { 1_f32 } else { -1. };
            cfg.start_x_mm = if i < 10 { 412. } else { 284. };
            cfg.start_y_mm = [-31., -14., 3., 14., 31.][i / 2 % 5];
            cfg.start_yaw_rad += (side * 2.0).to_radians();
            cfg.left_wheel_scale = 1.0 - side * 0.019;
            cfg.right_wheel_scale = 1.0 + side * 0.019;
            let h = cfg.hardware.as_mut().unwrap();
            h.label = if sign < 0. {
                "offset_left"
            } else {
                "offset_right"
            };
            let tag = h.paired_tag.as_mut().unwrap();
            tag.offset_y_mm = sign * 5.;
            tag.recess_mm = recess;
            tag.roll_rad = (side * 1.0).to_radians();
            result.push((world.clone(), cfg));
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_voltage_views_use_the_same_grid_and_never_award_a_partial() {
        let suite = suite();
        assert_eq!(suite.len(), 60);
        for (i, (_, cfg)) in suite.iter().enumerate() {
            let first = &suite[i % 20].1;
            assert_eq!(cfg.start_x_mm, first.start_x_mm);
            assert_eq!(cfg.start_y_mm, first.start_y_mm);
            assert_eq!(cfg.start_yaw_rad, first.start_yaw_rad);
            assert_eq!(cfg.left_wheel_scale, first.left_wheel_scale);
            assert_eq!(cfg.right_wheel_scale, first.right_wheel_scale);
            assert_eq!(cfg.battery_volts, 4.06);
            let h = cfg.hardware.as_ref().unwrap();
            let tray = h
                .ramp_model
                .as_ref()
                .unwrap()
                .seat_model
                .as_ref()
                .unwrap()
                .field
                .unwrap();
            for x in -24..=32 {
                let x = x as f32;
                assert_eq!(tray.contact(x, true, DockContact::None), DockContact::None);
                assert_ne!(
                    tray.contact(x, false, DockContact::Partial),
                    DockContact::Full
                );
            }
            assert_eq!(
                tray.contact(16., true, DockContact::Full),
                DockContact::None
            );
            assert_eq!(
                tray.contact(-3., true, DockContact::Full),
                DockContact::Full
            );
        }
    }

    #[test]
    fn field_strip_ends_before_the_front_pair_and_lead_swaps_on_the_lip() {
        for tray in [FieldTray::Nominal, FieldTray::Short, FieldTray::Deep] {
            assert!(tray.reflectance(2, 55., 17.) < 295.);
            assert!(tray.reflectance(2, 38., 17.) > 295.);
            assert!(tray.reflectance(2, 38., 20.) < 295.);
            assert!(tray.reflectance(2, 4., 17.) < 295.);
            let (a, b) = tray.gains(69.);
            let (c, d) = tray.gains(42.);
            assert!((a - b) * (c - d) < 0.);
        }
    }
}
