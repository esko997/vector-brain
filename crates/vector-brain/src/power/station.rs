//! Power evidence belongs to the body stream. A 100 ms controller tick
//! can otherwise miss a 25 ms interruption completely. The schedule lock
//! serializes observations, changes of settings and the decision to leave.
use super::recharge::Recharge;
use crate::{config::MappingSchedule, dock_evidence::ContactDwell, state::AutonomyMode};
use std::time::Instant;
use vector_proto::TelemetryFrame;

#[derive(Debug, Default, Clone)]
pub(crate) struct Station {
    origin: Option<Instant>,
    contact: ContactDwell,
    clear: ContactDwell,
    latest: Option<(u64, u32)>,
    watch: Option<Recharge>,
    measured: Option<f32>,
}

impl MappingSchedule {
    pub(crate) fn clear_station(&mut self) {
        self.station = Station::default();
        self.last_charge = None;
    }

    pub(crate) fn cancel_recharge(&mut self) {
        self.station.watch = None;
        self.station.measured = None;
        self.last_charge = None;
    }

    pub(crate) fn arm_recharge(&mut self, revision: u64, ticket: u64) {
        self.cancel_recharge();
        if self.enabled && self.short_survey && self.revision == revision {
            self.station.watch = Some(Recharge::arm(revision, ticket));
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
        self.station.latest = Some((packet.timestamp_ms, packet.seq));
        // Discard the watch on the first error, even between control
        // ticks. The failing check also supplies the diagnostic.
        let mut watch = self.station.watch.take()?;
        let result = if mode == AutonomyMode::Charging {
            watch.measured(self, ticket, now, packet)
        } else {
            Err("mode change")
        };
        match result {
            Ok(measured) => {
                self.station.measured = measured;
                self.last_charge = watch.progress_at(self, epoch);
                self.station.watch = Some(watch);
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
        let watch = self.station.watch.as_ref()?;
        if mode != AutonomyMode::Charging
            || !self.enabled
            || !self.short_survey
            || !watch.belongs_to(self.revision, ticket)
            || !super::clear_to_launch(packet)
            || !super::full_float(packet)
        {
            return None;
        }
        self.station.measured.map(|v| (v, true))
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
}
