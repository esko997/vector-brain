//! A qualified recharge is a history of measurements from the current
//! uninterrupted docking session. A float voltage by itself proves nothing.
//!
//! WireOS syscon/src/analog.cpp counts five minutes above ADC_VOLTS(4.075)
//! before cutoff, with an extra shortcut on arrival. A disabled charger or
//! heat can also cause cutoff. Never use that shortcut as evidence here.
mod progress;
pub(crate) use progress::{Phase, Progress};

use super::{full_float, CHARGING, DISCONNECTED, ON_CHARGER};
use crate::config::MappingSchedule;
use vector_proto::TelemetryFrame;

const HIGH_MS: u64 = 285_000;
const SETTLE_MS: u64 = 30_000;
const EXPIRY_MS: u64 = 30 * 60_000;

#[derive(Debug, Clone, Default)]
pub(crate) struct Recharge {
    schedule_revision: u64,
    ticket: u64,
    last: Option<(u64, u64, u32)>,
    wheels: Option<[i32; 2]>,
    high: Option<High>,
    cutoff: Option<(u64, u64)>,
}

#[derive(Debug, Clone)]
struct High {
    start: (u64, u64),
    min: f32,
    max: f32,
}

impl Recharge {
    /// Arm only on a successful return from a short scheduled survey.
    /// Any gap, motion or fault invalidates the rest of this session.
    pub fn arm(schedule_revision: u64, ticket: u64) -> Self {
        Self {
            schedule_revision,
            ticket,
            ..Self::default()
        }
    }

    pub(super) fn belongs_to(&self, revision: u64, ticket: u64) -> bool {
        self.schedule_revision == revision && self.ticket == ticket
    }

    pub(super) fn interruption_reason(&self, now: u64, t: &TelemetryFrame) -> &'static str {
        if self.wheels.is_some_and(|p| p != [t.encoders[0].pos, t.encoders[1].pos]) {
            "wheels moved"
        } else if self.last.is_some_and(|(host, body, seq)| {
            now < host || now - host > 350 || t.timestamp_ms < body
                || t.timestamp_ms - body > 350 || t.seq.wrapping_sub(seq) > i32::MAX as u32
                || (t.timestamp_ms == body) != (t.seq == seq)
        }) {
            "telemetry gap or clock discontinuity"
        } else if self.cutoff.is_some_and(|(host, body)| {
            now.saturating_sub(host) > EXPIRY_MS || t.timestamp_ms.saturating_sub(body) > EXPIRY_MS
        }) {
            "recharge evidence expired"
        } else {
            "incomplete charge history or unexpected battery reading"
        }
    }

    pub fn measured(
        watch: &mut Option<Self>,
        schedule: &MappingSchedule,
        ticket: u64,
        now: u64,
        t: &TelemetryFrame,
    ) -> Option<f32> {
        let this = watch.as_ref()?;
        if !schedule.enabled
            || !schedule.short_survey
            || !this.belongs_to(schedule.revision, ticket)
        {
            *watch = None;
            return None;
        }
        Self::observe(watch, now, t)
    }

    fn observe(watch: &mut Option<Self>, now: u64, t: &TelemetryFrame) -> Option<f32> {
        let this = watch.as_mut()?;
        match this.next(now, t) {
            Ok(measured) => measured,
            Err(()) => {
                *watch = None;
                None
            }
        }
    }

    fn next(&mut self, now: u64, t: &TelemetryFrame) -> Result<Option<f32>, ()> {
        if !super::clear_to_launch(t) {
            return Err(());
        }
        let pos = [t.encoders[0].pos, t.encoders[1].pos];
        if *self.wheels.get_or_insert(pos) != pos {
            return Err(());
        }
        let ts = t.timestamp_ms;
        if let Some((host, body, seq)) = self.last {
            let step = t.seq.wrapping_sub(seq);
            if now < host
                || now - host > 350
                || ts < body
                || ts - body > 350
                || step > i32::MAX as u32
            {
                return Err(());
            }
            if step == 0 || ts == body {
                return if ts == body && step == 0 {
                    Ok(None)
                } else {
                    Err(())
                };
            }
        }
        self.last = Some((now, ts, t.seq));
        if t.battery_flags == ON_CHARGER | CHARGING && self.cutoff.is_none() {
            let v = t.battery_volts;
            if !(3.0..=4.25).contains(&v) {
                return Err(());
            }
            if v >= 4.075 {
                let high = self.high.get_or_insert(High {
                    start: (now, ts),
                    min: v,
                    max: v,
                });
                high.min = high.min.min(v);
                high.max = high.max.max(v);
            } else {
                self.high = None;
            }
            return Ok(None);
        }
        let high = self.high.as_ref().ok_or(())?;
        let end = *self.cutoff.get_or_insert((now, ts));
        if t.battery_flags != ON_CHARGER | DISCONNECTED
            || !full_float(t)
            || high.max - high.min < 0.001
            || end.0 - high.start.0 < HIGH_MS
            || end.1 - high.start.1 < HIGH_MS
            || now - end.0 > EXPIRY_MS
            || ts - end.1 > EXPIRY_MS
        {
            return Err(());
        }
        // Report the lowest *measured* voltage in the high window to the
        // existing schedule check. The displayed pack estimate is unchanged.
        Ok((now - end.0 >= SETTLE_MS && ts - end.1 >= SETTLE_MS).then_some(high.min))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vector_proto::SafetyTrip;

    fn high(ms: u64) -> TelemetryFrame {
        TelemetryFrame {
            seq: 1 + (ms / 100) as u32,
            timestamp_ms: ms,
            on_charger: true,
            charger_volts: 5.03,
            battery_flags: 3,
            battery_volts: if ms < 120_000 { 4.081 } else { 4.089 },
            body_temp_c: 39,
            ..Default::default()
        }
    }
    fn float(ms: u64) -> TelemetryFrame {
        TelemetryFrame {
            battery_flags: 5,
            battery_volts: 3.563,
            ..high(ms)
        }
    }
    fn watch_until(ms: u64) -> Option<Recharge> {
        let mut w = Some(Recharge::default());
        for n in (0..ms).step_by(100) {
            assert!(Recharge::observe(&mut w, n, &high(n)).is_none());
        }
        w
    }
    #[test]
    fn progress_is_ephemeral_and_follows_the_actual_evidence() {
        use crate::state::AutonomyMode::{Charging, Idle};
        let mut sched = MappingSchedule {
            enabled: true,
            short_survey: true,
            last_run_ms: 1,
            interval_mins: 90,
            ..Default::default()
        };
        let mut w = watch_until(300_000);
        let last_high = w.as_ref().unwrap().progress(&sched).unwrap();
        assert_eq!(last_high.phase, Phase::High);
        assert_eq!(last_high.high_s, 299);
        for now in (300_000..=330_000).step_by(100) {
            let v = Recharge::measured(&mut w, &sched, 0, now, &float(now));
            let p = w.as_ref().unwrap().progress(&sched).unwrap();
            assert_eq!(p.phase == Phase::Observed, v.is_some());
            assert_eq!(p.high_s, 300);
            assert_eq!(p.since_cutoff_s, Some((now - 300_000) / 1000));
            assert!(p.expires_before_interval);
            sched.last_charge = Some(p);
        }
        let now = 330_000;
        let t = float(now);
        let check = |s: &MappingSchedule| s.charge_progress(now, Charging, true, 0, &t);
        assert_eq!(check(&sched).unwrap().remaining_s, Some(1770));
        assert!(sched.charge_progress(now, Charging, true, 1, &t).is_none());
        assert!(sched.charge_progress(now, Idle, true, 0, &t).is_none());
        assert!(sched
            .charge_progress(now + 351, Charging, true, 0, &t)
            .is_none());
        assert!(sched.charge_progress(now, Charging, false, 0, &t).is_none());
        assert!(sched
            .charge_progress(now, Charging, true, 0, &high(now))
            .is_none());
        let serialized = serde_json::to_value(&sched).unwrap();
        assert!(serialized.get("last_charge").is_none());
        assert!(check(&serde_json::from_value(serialized).unwrap()).is_none());
        sched.interval_mins = 20;
        assert!(
            !w.as_ref()
                .unwrap()
                .progress(&sched)
                .unwrap()
                .expires_before_interval
        );
        sched.update_settings(&serde_json::json!({"last_charge":{"phase":"observed"}}));
        assert!(check(&sched).is_none());
    }

    #[test]
    fn observed_charge_returns_its_minimum_after_the_float_settles_and_expires() {
        let mut w = watch_until(300_000);
        for dt in (0..=EXPIRY_MS + 100).step_by(100) {
            let ms = 300_000 + dt;
            let observed = Recharge::observe(&mut w, ms, &float(ms));
            assert_eq!(
                observed,
                (SETTLE_MS..=EXPIRY_MS).contains(&dt).then_some(4.081)
            );
            assert_eq!(super::super::schedule_voltage(&float(ms)), None);
        }
        assert!(w.is_none());
    }

    #[test]
    fn never_infer_charge_from_a_short_high_a_frozen_reading_or_float_alone() {
        for end in [0, 600, 60_000, HIGH_MS - 100] {
            let mut w = watch_until(end);
            assert!(Recharge::observe(&mut w, end, &float(end)).is_none());
            assert!(w.is_none());
        }
        let mut w = Some(Recharge::default());
        for ms in (0..300_000).step_by(100) {
            let t = TelemetryFrame {
                battery_volts: 4.09,
                ..high(ms)
            };
            assert!(Recharge::observe(&mut w, ms, &t).is_none());
        }
        assert!(Recharge::observe(&mut w, 300_000, &float(300_000)).is_none());
        assert!(w.is_none());
    }

    #[test]
    fn switching_control_or_editing_the_schedule_discards_charge_even_between_ticks() {
        for case in 0..5 {
            let mut settings = MappingSchedule {
                enabled: true,
                short_survey: true,
                ..Default::default()
            };
            let ticket = 12;
            let mut w = Some(Recharge::arm(settings.revision, ticket));
            for ms in (0..330_000).step_by(100) {
                let t = if ms < 300_000 { high(ms) } else { float(ms) };
                assert!(Recharge::measured(&mut w, &settings, ticket, ms, &t).is_none());
                assert!(w.is_some());
            }
            match case {
                0 => settings.enabled = false,
                1 => settings.short_survey = false,
                2 => {
                    settings.update_settings(&serde_json::json!({"enabled": false}));
                    settings.update_settings(&serde_json::json!({"enabled": true}));
                }
                3 | 4 => {}
                _ => unreachable!(),
            }
            let current = if case == 3 { ticket + 1 } else { ticket };
            let v = Recharge::measured(&mut w, &settings, current, 330_000, &float(330_000));
            assert_eq!(v, (case == 4).then_some(4.081));
            assert_eq!(w.is_some(), case == 4);
        }
    }

    #[test]
    fn charge_history_cannot_survive_motion_warnings_or_an_interruption() {
        for case in 0..19 {
            let mut w = watch_until(300_000);
            for ms in (300_000..330_000).step_by(100) {
                assert!(Recharge::observe(&mut w, ms, &float(ms)).is_none());
            }
            let mut t = float(330_000);
            let mut now = 330_000;
            match case {
                0 => t.battery_flags |= 0x08,
                1 => t.battery_flags |= 0x10,
                2 => t.battery_flags |= 0x20,
                3 => t.battery_flags |= 0x40,
                4 => t.battery_flags |= 0x8000,
                5 => t.body_temp_c = 55,
                6 => t.cliff_mask = 4,
                7 => t.touched = true,
                8 => t.encoders[1].pos += 3,
                9 => t.safety_trip = SafetyTrip::PickedUp,
                10 => t.charger_volts = 2.2,
                11 => t.on_charger = false,
                12 => t.battery_volts = 4.1,
                13 => t.battery_volts = f32::NAN,
                14 => t.seq = 1,
                15 => t.timestamp_ms -= 1000,
                16 => t.timestamp_ms += 400,
                17 => now += 400,
                18 => t.button_pressed = true,
                _ => unreachable!(),
            }
            assert_eq!(Recharge::observe(&mut w, now, &t), None, "case {case}");
            assert!(w.is_none(), "case {case}");
            assert!(Recharge::observe(&mut w, 330_100, &float(330_100)).is_none());
        }
    }
}
