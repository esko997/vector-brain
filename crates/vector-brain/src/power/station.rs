//! Power evidence belongs to the body stream. A 100 ms controller tick
//! can otherwise miss a 25 ms interruption completely. The schedule lock
//! serializes observations, changes of settings and the decision to leave.
use super::recharge::Recharge;
use crate::{config::MappingSchedule, dock_evidence::ContactDwell, state::AutonomyMode};
use std::time::Instant;
use vector_proto::TelemetryFrame;

#[derive(Debug, Default, Clone)]
enum WatchState {
    /// Fresh startup or reconnect: no recharge watch has been armed,
    /// interrupted, or consumed since this station session began.
    #[default]
    Fresh,
    /// Active recharge watch armed after returning from a short survey.
    Armed(Recharge),
    /// A prior watch was interrupted, expired, or edited away, or a launch
    /// already consumed this station session. Never fall back to unverified
    /// float until a fresh station session begins.
    Canceled,
}

#[derive(Debug, Default, Clone)]
pub(crate) struct Station {
    origin: Option<Instant>,
    contact: ContactDwell,
    clear: ContactDwell,
    float_dwell: ContactDwell,
    latest: Option<(u64, u32)>,
    watch: WatchState,
    measured: Option<f32>,
}

impl MappingSchedule {
    pub(crate) fn clear_station(&mut self) {
        self.station = Station::default();
        self.last_charge = None;
    }

    pub(crate) fn cancel_recharge(&mut self) {
        if matches!(self.station.watch, WatchState::Armed(_)) {
            self.station.watch = WatchState::Canceled;
        }
        self.station.measured = None;
        self.last_charge = None;
    }

    pub(crate) fn consume_launch(&mut self) {
        self.station.watch = WatchState::Canceled;
        self.station.float_dwell = ContactDwell::default();
        self.station.measured = None;
        self.last_charge = None;
    }

    pub(crate) fn arm_recharge(&mut self, revision: u64, ticket: u64) {
        self.consume_launch();
        if self.enabled && self.short_survey && self.revision == revision {
            self.station.watch = WatchState::Armed(Recharge::arm(revision, ticket));
        }
    }

    /// Return a diagnostic only once when an armed observation is lost.
    /// A later floating reading cannot re-arm the watch.
    pub(crate) fn observe_station(
        &mut self,
        received: Instant,
        epoch: u64,
        ticket: u64,
        mode: AutonomyMode,
        packet: &TelemetryFrame,
    ) -> Option<&'static str> {
        let origin = *self.station.origin.get_or_insert(received);
        let now = received.saturating_duration_since(origin).as_millis() as u64;
        self.station.contact.update(now, packet);
        // Physical contact can survive a touch, but automatic departure
        // needs a fresh quiet interval after an operator or safety event.
        if super::clear_to_launch(packet) {
            self.station.clear.update(now, packet);
        } else {
            self.station.clear = ContactDwell::default();
        }
        // Require a fresh-start float reading to remain clean, fault-free,
        // and uninterrupted for a full dwell on both clocks before it counts.
        if super::clear_to_launch(packet)
            && packet.battery_flags == super::ON_CHARGER | super::DISCONNECTED
            && super::full_float(packet)
        {
            self.station.float_dwell.update(now, packet);
        } else {
            self.station.float_dwell = ContactDwell::default();
        }
        self.station.latest = Some((packet.timestamp_ms, packet.seq));
        // Discard the watch on the first error, even between control
        // ticks. The failing check also supplies the diagnostic.
        if !matches!(self.station.watch, WatchState::Armed(_)) {
            return None;
        }
        let WatchState::Armed(mut watch) =
            std::mem::replace(&mut self.station.watch, WatchState::Canceled)
        else {
            unreachable!();
        };
        let result = if mode == AutonomyMode::Charging {
            watch.measured(self, ticket, now, packet)
        } else {
            Err("mode change")
        };
        match result {
            Ok(measured) => {
                self.station.measured = measured;
                self.last_charge = watch.progress_at(self, epoch);
                self.station.watch = WatchState::Armed(watch);
                None
            }
            Err(reason) => {
                self.cancel_recharge();
                Some(reason)
            }
        }
    }

    /// Both clocks span five seconds and the newest packet is recent.
    /// A restart or a reconnect discards the entire observation.
    pub(crate) fn sustained_contact(&self, at: Instant) -> bool {
        self.station.origin.is_some_and(|origin| {
            let now = at.saturating_duration_since(origin).as_millis() as u64;
            self.station.contact.verified_at(now)
        })
    }

    /// Compare the packet used to construct the rollout with the latest
    /// packet on the socket. Defer to the next tick if they disagree.
    pub(crate) fn launch_voltage(
        &self,
        at: Instant,
        ticket: u64,
        mode: AutonomyMode,
        packet: &TelemetryFrame,
    ) -> Option<(f32, bool)> {
        let now = at.checked_duration_since(self.station.origin?)?.as_millis() as u64;
        if self.station.latest != Some((packet.timestamp_ms, packet.seq))
            || !self.station.clear.verified_at(now)
        {
            return None;
        }
        if let Some(v) = super::schedule_voltage(packet) {
            return Some((v, false));
        }
        if !self.enabled
            || !self.short_survey
            || !super::clear_to_launch(packet)
            || packet.battery_flags != super::ON_CHARGER | super::DISCONNECTED
            || !super::full_float(packet)
        {
            return None;
        }
        match &self.station.watch {
            WatchState::Armed(watch) => {
                if mode != AutonomyMode::Charging || !watch.belongs_to(self.revision, ticket) {
                    return None;
                }
                self.station.measured.map(|v| (v, true))
            }
            // After a fresh brain restart (no watch armed or canceled yet),
            // accept a stable, fault-free full-float reading as charged.
            // The brain starts in Idle, so this path takes any mode the
            // launcher offers, exactly as a charging-voltage launch does.
            // Return min_launch_volts so config::eligible passes without
            // loosening voltage checks for active charging, and report
            // verified recharge = false because no recharge cycle was seen.
            WatchState::Fresh => (self.station.float_dwell.verified_at(now)
                && self.min_launch_volts.is_finite())
            .then_some((self.min_launch_volts, false)),
            WatchState::Canceled => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::AutonomyMode::Charging;
    use std::time::Duration;
    const TICKET: u64 = 123;
    fn sample(ms: u64) -> TelemetryFrame {
        TelemetryFrame {
            seq: ms as u32 / 25 + 1,
            timestamp_ms: ms,
            on_charger: true,
            body_temp_c: 38,
            charger_volts: 5.05,
            battery_flags: if ms >= 300_000 { 5 } else { 3 },
            battery_volts: match ms {
                0..120_000 => 4.081,
                120_000..300_000 => 4.089,
                _ => 3.565,
            },
            ..Default::default()
        }
    }
    fn schedule() -> MappingSchedule {
        let mut s = MappingSchedule {
            enabled: true,
            short_survey: true,
            ..Default::default()
        };
        s.arm_recharge(0, TICKET);
        s
    }
    fn at(origin: Instant, ms: u64) -> Instant {
        origin + Duration::from_millis(ms)
    }
    fn feed(s: &mut MappingSchedule, origin: Instant, ms: u64) {
        let received = at(origin, ms);
        // A wall-clock step is neither elapsed charge time nor a sensor gap.
        let epoch = if ms < 50_000 { ms + 70_000 } else { ms };
        assert!(s
            .observe_station(received, epoch, TICKET, Charging, &sample(ms))
            .is_none());
    }
    #[test]
    fn only_distinct_consistent_samples_on_both_clocks_can_complete_a_dwell() {
        let mut s = MappingSchedule::default();
        let origin = Instant::now();
        for ms in (0..=4950).step_by(50) {
            feed(&mut s, origin, ms);
        }
        // Source clock runs slightly ahead. Polling after five seconds
        // must still wait for a packet covering five seconds on the host.
        s.observe_station(at(origin, 4980), 4980, TICKET, Charging, &sample(5000));
        assert!(!s.sustained_contact(at(origin, 5010)));
        let t = sample(5050);
        s.observe_station(at(origin, 5030), 5030, TICKET, Charging, &t);
        assert!(s.sustained_contact(at(origin, 5031)));
        for (stamp, seq) in [(5100, t.seq), (5050, t.seq + 1), (5100, t.seq - 2)] {
            let mut broken = s.clone();
            let faulty = TelemetryFrame {
                seq,
                ..sample(stamp)
            };
            let now = at(origin, 5080);
            broken.observe_station(now, 5080, TICKET, Charging, &faulty);
            assert!(!broken.sustained_contact(now));
            assert!(broken
                .launch_voltage(now, TICKET, Charging, &faulty)
                .is_none());
        }
    }

    #[test]
    fn a_short_contact_drop_breaks_dwell_even_between_controller_ticks() {
        let mut s = schedule();
        let origin = Instant::now();
        for ms in (0..=5000).step_by(25) {
            if ms == 4925 {
                let mut t = sample(ms);
                t.charger_volts = 0.0;
                assert!(s
                    .observe_station(at(origin, ms), ms, TICKET, Charging, &t)
                    .is_some());
            } else {
                feed(&mut s, origin, ms);
            }
        }
        assert!(!s.sustained_contact(at(origin, 5000)));
        assert!(s.last_charge.is_none());
        assert!(s
            .launch_voltage(at(origin, 5000), TICKET, Charging, &sample(5000))
            .is_none());
        for ms in (5025..=9950).step_by(25) {
            feed(&mut s, origin, ms);
        }
        assert!(s.sustained_contact(at(origin, 9950)));
        assert_eq!(
            s.launch_voltage(at(origin, 9950), TICKET, Charging, &sample(9950)),
            Some((4.081, false))
        );
        assert!(s
            .launch_voltage(at(origin, 9950), TICKET, Charging, &sample(9925))
            .is_none());
        assert!(s
            .launch_voltage(at(origin, 10301), TICKET, Charging, &sample(9950))
            .is_none());
    }

    #[test]
    fn only_an_unbroken_witness_can_launch_on_float() {
        let mut s = schedule();
        let origin = Instant::now();
        for ms in (0..=330_000).step_by(25) {
            feed(&mut s, origin, ms);
        }
        let now = at(origin, 330_000);
        let t = sample(330_000);
        assert_eq!(
            s.launch_voltage(now, TICKET, Charging, &t),
            Some((4.081, true))
        );
        assert_eq!(s.launch_voltage(now, TICKET + 1, Charging, &t), None);
        assert_eq!(s.launch_voltage(now, TICKET, AutonomyMode::Idle, &t), None);
        assert!(s
            .charge_progress(330_000, Charging, true, TICKET, &t)
            .is_some());
        let config = serde_json::to_value(&s).unwrap();
        assert!(config.get("station").is_none() && config.get("last_charge").is_none());
        let restored: MappingSchedule = serde_json::from_value(config).unwrap();
        assert!(!restored.sustained_contact(now));
        let mut edited = s.clone();
        edited.update_settings(&serde_json::json!({"short_require_tag": true}));
        assert!(edited.launch_voltage(now, TICKET, Charging, &t).is_none());
        for case in 0..5 {
            let mut interrupted = s.clone();
            let mut glitch = sample(330_025);
            match case {
                0 => glitch.button_pressed = true,
                1 => glitch.encoders[1].pos += 1,
                2 => glitch.battery_flags |= 0x20,
                3 => glitch.touched = true,
                _ => glitch.battery_volts = 3.1,
            }
            assert!(interrupted
                .observe_station(at(origin, 330_025), 330_025, TICKET, Charging, &glitch)
                .is_some());
            feed(&mut interrupted, origin, 330_050);
            assert!(interrupted.last_charge.is_none());
            assert_eq!(
                interrupted.launch_voltage(at(origin, 330_050), TICKET, Charging, &sample(330_050)),
                None
            );
        }
        s.clear_station();
        assert!(s.launch_voltage(now, TICKET, Charging, &t).is_none());
    }

    fn float_sample(ms: u64) -> TelemetryFrame {
        TelemetryFrame {
            seq: ms as u32 / 25 + 1,
            timestamp_ms: ms,
            on_charger: true,
            body_temp_c: 38,
            charger_volts: 5.05,
            battery_flags: 5,
            battery_volts: 3.565,
            ..Default::default()
        }
    }

    fn fresh_schedule() -> MappingSchedule {
        MappingSchedule {
            enabled: true,
            short_survey: true,
            start_hour: 0,
            end_hour: 0,
            ..Default::default()
        }
    }

    #[test]
    fn restart_at_stable_float_launches_and_passes_eligibility() {
        let mut s = fresh_schedule();
        // Enabling or updating settings on a fresh startup with no armed watch
        // must keep the fresh-start float path available.
        s.update_settings(&serde_json::json!({
            "enabled": true,
            "short_survey": true,
            "min_launch_volts": 4.10
        }));
        let origin = Instant::now();
        for ms in (0..=4975).step_by(25) {
            let t = float_sample(ms);
            assert!(s
                .observe_station(at(origin, ms), ms, TICKET, Charging, &t)
                .is_none());
        }
        // Stability dwell (5 s on both clocks) has not completed yet.
        assert_eq!(
            s.launch_voltage(at(origin, 4975), TICKET, Charging, &float_sample(4975)),
            None
        );

        let ready = float_sample(5000);
        assert!(s
            .observe_station(at(origin, 5000), 5000, TICKET, Charging, &ready)
            .is_none());
        let now = at(origin, 5000);
        let (volts, recharged) = s
            .launch_voltage(now, TICKET, Charging, &ready)
            .expect("stable fresh-start float should launch");
        assert!(!recharged);
        assert_eq!(volts, s.min_launch_volts);
        assert!(s.eligible(0, ready.on_charger, volts));
        assert!(s.due_to_launch(10_000, 0, ready.on_charger, volts));

        // A restarted brain is Idle on the charger and must launch too.
        assert_eq!(
            s.launch_voltage(now, TICKET, AutonomyMode::Idle, &ready),
            Some((s.min_launch_volts, false))
        );
        // Schedule flags, latest-packet, and freshness checks still apply.
        assert_eq!(
            s.launch_voltage(now, TICKET, Charging, &float_sample(4975)),
            None
        );
        assert_eq!(
            s.launch_voltage(at(origin, 5351), TICKET, Charging, &ready),
            None
        );
        let mut no_short = s.clone();
        no_short.short_survey = false;
        assert_eq!(no_short.launch_voltage(now, TICKET, Charging, &ready), None);
        let mut disabled = s.clone();
        disabled.enabled = false;
        assert_eq!(disabled.launch_voltage(now, TICKET, Charging, &ready), None);

        // Once claimed for a launch, fresh-start float cannot be reused even
        // after another full 5 s of float packets.
        s.consume_launch();
        for ms in (5025..=10_100).step_by(25) {
            let t = float_sample(ms);
            assert!(s
                .observe_station(at(origin, ms), ms, TICKET, Charging, &t)
                .is_none());
        }
        assert_eq!(
            s.launch_voltage(at(origin, 10_100), TICKET, Charging, &float_sample(10_100)),
            None
        );
    }

    #[test]
    fn restart_while_still_charging_does_not_launch_on_float() {
        let mut s = fresh_schedule();
        let origin = Instant::now();
        let charging = |ms: u64| TelemetryFrame {
            battery_flags: 3,
            battery_volts: 3.85,
            ..float_sample(ms)
        };
        for ms in (0..=5000).step_by(25) {
            assert!(s
                .observe_station(at(origin, ms), ms, TICKET, Charging, &charging(ms))
                .is_none());
        }
        let t = charging(5000);
        // Active charging below min_launch_volts returns its real voltage and
        // is rejected by config::eligible rather than taking the float shortcut.
        let (volts, recharged) = s
            .launch_voltage(at(origin, 5000), TICKET, Charging, &t)
            .expect("active charge reports measured voltage");
        assert_eq!(volts, 3.85);
        assert!(!recharged);
        assert!(!s.eligible(0, t.on_charger, volts));

        // A single transient float packet right after 5 s of charging must not
        // launch before float itself has remained stable for a full dwell.
        let spike = float_sample(5025);
        assert!(s
            .observe_station(at(origin, 5025), 5025, TICKET, Charging, &spike)
            .is_none());
        assert_eq!(
            s.launch_voltage(at(origin, 5025), TICKET, Charging, &spike),
            None
        );
    }

    #[test]
    fn stale_or_canceled_watch_still_refuses_on_float() {
        let mut s = schedule();
        let origin = Instant::now();
        for ms in (0..=330_000).step_by(25) {
            feed(&mut s, origin, ms);
        }
        let now = at(origin, 330_000);
        let t = sample(330_000);
        // Stale ticket on an armed watch still refuses.
        assert_eq!(s.launch_voltage(now, TICKET + 1, Charging, &t), None);

        // Editing the schedule while a watch is armed cancels it permanently
        // for this station session, even after 5+ more seconds of clean float.
        let mut edited = s.clone();
        edited.update_settings(&serde_json::json!({"short_require_tag": true}));
        for ms in (330_025..=336_000).step_by(25) {
            feed(&mut edited, origin, ms);
        }
        assert_eq!(
            edited.launch_voltage(at(origin, 336_000), TICKET, Charging, &sample(336_000)),
            None
        );

        // Interrupting an armed watch also refuses permanently even after 5+ s
        // of clean float packets afterward.
        let mut interrupted = s.clone();
        let mut glitch = sample(330_025);
        glitch.touched = true;
        assert!(interrupted
            .observe_station(at(origin, 330_025), 330_025, TICKET, Charging, &glitch)
            .is_some());
        for ms in (330_050..=336_000).step_by(25) {
            feed(&mut interrupted, origin, ms);
        }
        assert_eq!(
            interrupted.launch_voltage(at(origin, 336_000), TICKET, Charging, &sample(336_000)),
            None
        );
    }

    #[test]
    fn faulty_or_unclear_float_packet_refuses_after_restart() {
        let mut base = fresh_schedule();
        let origin = Instant::now();
        for ms in (0..=5000).step_by(25) {
            assert!(base
                .observe_station(at(origin, ms), ms, TICKET, Charging, &float_sample(ms))
                .is_none());
        }
        assert!(base
            .launch_voltage(at(origin, 5000), TICKET, Charging, &float_sample(5000))
            .is_some());

        for case in 0..19 {
            let mut s = base.clone();
            let mut bad = float_sample(5025);
            match case {
                0 => bad.battery_flags |= super::super::OVERHEATED,
                1 => bad.battery_flags |= super::super::CHARGER_OVERHEAT,
                2 => bad.battery_flags |= super::super::TOO_LOW,
                3 => bad.battery_flags |= super::super::SHUTDOWN,
                4 => bad.battery_flags |= super::super::SHORTED,
                5 => bad.battery_flags |= 0x100,
                6 => bad.battery_volts = 3.51,
                7 => bad.battery_volts = 3.62,
                8 => bad.battery_volts = f32::NAN,
                9 => bad.battery_volts = 0.0,
                10 => bad.on_charger = false,
                11 => bad.charger_volts = 4.2,
                12 => bad.body_temp_c = 55,
                13 => bad.touched = true,
                14 => bad.button_pressed = true,
                15 => bad.cliff_mask = 1,
                16 => bad.cliff_gray_mask = 1,
                17 => bad.encoders[0].delta = 1,
                18 => bad.safety_trip = vector_proto::SafetyTrip::PickedUp,
                _ => unreachable!(),
            }
            s.observe_station(at(origin, 5025), 5025, TICKET, Charging, &bad);
            assert_eq!(
                s.launch_voltage(at(origin, 5025), TICKET, Charging, &bad),
                None,
                "faulty case {case}"
            );
            // A single clean float packet immediately afterward must still wait
            // for a fresh 5 s float dwell.
            let next = float_sample(5050);
            s.observe_station(at(origin, 5050), 5050, TICKET, Charging, &next);
            assert_eq!(
                s.launch_voltage(at(origin, 5050), TICKET, Charging, &next),
                None,
                "recovery case {case}"
            );
        }
    }
}
