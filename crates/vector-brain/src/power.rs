//! The Spine battery field can hold its previous on-dock sample all the
//! way through a drive. Syscon compares a separate ADC reading against its
//! low-power limits. See WireOS robot/syscon/{schema/messages.h,src/analog.cpp}.
use vector_proto::TelemetryFrame;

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

/// A weak battery undergoing charge can overlap the voltage range of the
/// floating rail. Only a positive disconnect indication supports full charge.
pub(crate) fn schedule_voltage(t: &TelemetryFrame) -> Option<f32> {
    if !t.on_charger
        || !t.battery_volts.is_finite()
        || motion_inhibited(t)
        || low_warning(t)
        || t.battery_flags & CHARGER_OVERHEAT != 0
    {
        return None;
    }
    let float =
        t.battery_flags & (ON_CHARGER | CHARGING | DISCONNECTED) == ON_CHARGER | DISCONNECTED;
    if t.battery_flags & DISCONNECTED != 0 {
        (float && (3.52..=3.61).contains(&t.battery_volts)).then_some(4.18)
    } else {
        Some(t.battery_volts)
    }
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
    fn only_recognized_full_float_can_raise_the_launch_estimate() {
        let mut t = TelemetryFrame {
            on_charger: true,
            battery_volts: 3.565,
            battery_flags: ON_CHARGER | DISCONNECTED,
            ..Default::default()
        };
        assert_eq!(schedule_voltage(&t), Some(4.18));
        t.battery_flags = ON_CHARGER | CHARGING;
        assert_eq!(schedule_voltage(&t), Some(3.565));
        t.battery_flags |= CHARGER_OVERHEAT;
        assert_eq!(schedule_voltage(&t), None);
        t.battery_flags = ON_CHARGER;
        t.battery_volts = f32::NAN;
        assert_eq!(schedule_voltage(&t), None);
    }
}
