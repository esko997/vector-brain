//! The Spine battery field can hold its previous on-dock sample all the
//! way through a drive. Syscon compares a separate ADC reading against its
//! low-power limits. See WireOS robot/syscon/{schema/messages.h,src/analog.cpp}.
use crate::state::{BatteryReading, BatteryWarning};
use vector_proto::TelemetryFrame;

pub(crate) mod recharge;
pub(crate) mod station;

const ON_CHARGER: u16 = 1;
const CHARGING: u16 = 2;
const DISCONNECTED: u16 = 4;
const OVERHEATED: u16 = 8;
const CHARGER_OVERHEAT: u16 = 0x10;
const TOO_LOW: u16 = 0x20;
const SHUTDOWN: u16 = 0x40;
const SHORTED: u16 = 0x8000;

pub(crate) fn motion_inhibited(t: &TelemetryFrame) -> bool {
    t.battery_flags & (SHUTDOWN | OVERHEATED | SHORTED) != 0
}

pub(crate) fn low_warning(t: &TelemetryFrame) -> bool {
    t.battery_flags & TOO_LOW != 0
}

fn full_float(t: &TelemetryFrame) -> bool {
    t.on_charger
        && t.battery_flags & (ON_CHARGER | CHARGING | DISCONNECTED) == ON_CHARGER | DISCONNECTED
        && (3.52..=3.61).contains(&t.battery_volts)
}

pub(crate) fn reading(
    t: &TelemetryFrame,
    connected: bool,
) -> (BatteryReading, Option<BatteryWarning>) {
    if !connected {
        return (BatteryReading::Unknown, None);
    }
    let flags = t.battery_flags;
    let warning = [
        (SHORTED, BatteryWarning::Short),
        (SHUTDOWN, BatteryWarning::Shutdown),
        (OVERHEATED, BatteryWarning::Overheat),
        (CHARGER_OVERHEAT, BatteryWarning::ChargerOverheat),
        (TOO_LOW, BatteryWarning::Low),
    ]
    .into_iter()
    .find_map(|(mask, w)| (flags & mask != 0).then_some(w));
    let reading = if !(2.0..=4.5).contains(&t.battery_volts) {
        BatteryReading::Unknown
    } else if !t.on_charger {
        BatteryReading::Held
    } else if warning.is_none() && full_float(t) {
        BatteryReading::FullFloat
    } else if warning.is_none()
        && flags & (ON_CHARGER | CHARGING | DISCONNECTED) == ON_CHARGER | CHARGING
    {
        BatteryReading::Charging
    } else {
        BatteryReading::External
    };
    (reading, warning)
}

/// Keep an active charge and a witnessed recharge subject to the same
/// dock, warning, touch and floor guards. Recheck at the actual launch.
fn clear_to_launch(t: &TelemetryFrame) -> bool {
    t.on_charger
        && (4.5..=5.5).contains(&t.charger_volts)
        && t.body_temp_c < 55
        && t.safety_trip == vector_proto::SafetyTrip::None
        && !t.button_pressed
        && !t.touched
        && t.cliff_mask == 0
        && t.cliff_gray_mask == 0
        && t.encoders[..2].iter().all(|e| e.delta == 0)
}

/// A disconnected pack can look full on the dock while offering no
/// measurement of the power available for a departure under motor load.
/// This function never substitutes an assumed full-pack voltage. The one
/// accepted assumption is the fresh-start float launch of a short survey in
/// `station.rs`, described in `docs/battery-status.md`.
pub(crate) fn schedule_voltage(t: &TelemetryFrame) -> Option<f32> {
    (clear_to_launch(t)
        && t.battery_flags == ON_CHARGER | CHARGING
        && (3.0..=4.25).contains(&t.battery_volts))
        .then_some(t.battery_volts)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn syscon_overrides_stale_high_voltage() {
        let mut t = TelemetryFrame {
            battery_volts: 4.069,
            battery_flags: TOO_LOW,
            ..Default::default()
        };
        assert!(low_warning(&t));
        assert!(!motion_inhibited(&t));
        t.on_charger = true;
        assert_eq!(schedule_voltage(&t), None);
        for flag in [SHUTDOWN, SHORTED, OVERHEATED] {
            t.battery_flags = flag | ON_CHARGER;
            assert!(motion_inhibited(&t));
            assert_eq!(schedule_voltage(&t), None);
        }
    }

    #[test]
    fn a_high_charging_sample_cannot_override_a_launch_inhibit() {
        let ready = TelemetryFrame {
            on_charger: true,
            battery_volts: 4.07,
            charger_volts: 5.0,
            battery_flags: ON_CHARGER | CHARGING,
            ..Default::default()
        };
        assert_eq!(schedule_voltage(&ready), Some(4.07));
        for case in 0..11 {
            let mut t = ready.clone();
            match case {
                0 => t.battery_flags |= 0x100,
                1 => t.body_temp_c = 55,
                2 => t.touched = true,
                3 => t.button_pressed = true,
                4 => t.cliff_mask = 1,
                5 => t.cliff_gray_mask = 1,
                6 => t.charger_volts = 4.1,
                7 => t.charger_volts = f32::INFINITY,
                8 => t.safety_trip = vector_proto::SafetyTrip::PickedUp,
                9 => t.encoders[0].delta = 1,
                10 => t.battery_volts = 4.4,
                _ => unreachable!(),
            }
            assert_eq!(schedule_voltage(&t), None, "case {case}");
        }
    }

    #[test]
    fn only_measured_active_charge_qualifies_for_a_scheduled_launch() {
        let mut t = TelemetryFrame {
            on_charger: true,
            battery_volts: 3.565,
            charger_volts: 5.0,
            battery_flags: ON_CHARGER | DISCONNECTED,
            ..Default::default()
        };
        assert_eq!(reading(&t, true).0, BatteryReading::FullFloat);
        assert_eq!(schedule_voltage(&t), None);
        t.battery_flags = ON_CHARGER | CHARGING;
        assert_eq!(schedule_voltage(&t), Some(3.565));
        t.battery_volts = 4.09;
        assert_eq!(schedule_voltage(&t), Some(4.09));
        t.charger_volts = 1.6;
        assert_eq!(schedule_voltage(&t), None);
        t.charger_volts = 5.0;
        t.battery_flags |= CHARGER_OVERHEAT;
        assert_eq!(schedule_voltage(&t), None);
        t.battery_flags = ON_CHARGER;
        t.battery_volts = f32::NAN;
        assert_eq!(schedule_voltage(&t), None);
    }
}
