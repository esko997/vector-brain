//! Read-only evidence for the cockpit and metrics. None of these values
//! can qualify a launch. The controller observes both clocks independently.
use super::{MappingSchedule, Recharge, TelemetryFrame, EXPIRY_MS, HIGH_MS, SETTLE_MS};
use crate::state::AutonomyMode;
use serde::Serialize;

#[derive(Debug, Copy, Clone, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub(crate) enum Phase {
    Charging,
    High,
    Settling,
    Observed,
}

#[derive(Debug, Copy, Clone, Serialize)]
pub(crate) struct Progress {
    pub phase: Phase,
    pub high_s: u64,
    pub high_required_s: u64,
    pub since_cutoff_s: Option<u64>,
    pub settle_required_s: u64,
    pub remaining_s: Option<u64>,
    pub expires_before_interval: bool,
    #[serde(skip)]
    sampled_at: (u64, u64),
    #[serde(skip)]
    ticket: u64,
    #[serde(skip)]
    revision: u64,
}

impl Recharge {
    #[cfg(test)]
    pub(crate) fn progress(&self, schedule: &MappingSchedule) -> Option<Progress> {
        self.progress_at(schedule, self.last?.0)
    }

    /// Only the schedule interval and the API use wall time. Charge
    /// durations use the monotonic host clock and the body clock.
    pub(crate) fn progress_at(&self, schedule: &MappingSchedule, epoch: u64) -> Option<Progress> {
        let (now, ts, _) = self.last?;
        let end = self.cutoff.unwrap_or((now, ts));
        let high_ms = self
            .high
            .as_ref()
            .map_or(0, |h| (end.0 - h.start.0).min(end.1 - h.start.1));
        let settled = self.cutoff.map(|(h, b)| (now - h).min(ts - b));
        // Both clocks must reach the settling time. Either clock can end
        // the window. Use the shorter estimate for the time remaining.
        let remaining = self
            .cutoff
            .map(|(h, b)| EXPIRY_MS.saturating_sub((now - h).max(ts - b)));
        let next = schedule
            .last_run_ms
            .saturating_add(u64::from(schedule.interval_mins) * 60_000);
        Some(Progress {
            phase: match settled {
                Some(ms) if ms >= SETTLE_MS => Phase::Observed,
                Some(_) => Phase::Settling,
                None if self.high.is_some() => Phase::High,
                None => Phase::Charging,
            },
            high_s: high_ms / 1000,
            high_required_s: HIGH_MS / 1000,
            since_cutoff_s: settled.map(|ms| ms / 1000),
            settle_required_s: SETTLE_MS / 1000,
            remaining_s: remaining.map(|ms| ms / 1000),
            expires_before_interval: remaining
                .is_some_and(|ms| schedule.last_run_ms > 0 && next > epoch.saturating_add(ms)),
            sampled_at: (epoch, ts),
            ticket: self.ticket,
            revision: self.schedule_revision,
        })
    }
}

impl MappingSchedule {
    /// Hide the last sample as soon as its session is no longer current,
    /// even if the next autonomy tick hasn't run yet.
    pub(crate) fn charge_progress(
        &self,
        now: u64,
        mode: AutonomyMode,
        connected: bool,
        ticket: u64,
        t: &TelemetryFrame,
    ) -> Option<Progress> {
        let p = self.last_charge?;
        if !connected
            || mode != AutonomyMode::Charging
            || !self.enabled
            || !self.short_survey
            || self.revision != p.revision
            || ticket != p.ticket
            || !super::super::clear_to_launch(t)
            || now.checked_sub(p.sampled_at.0)? > 350
            || t.timestamp_ms.checked_sub(p.sampled_at.1)? > 350
        {
            return None;
        }
        let valid = if p.since_cutoff_s.is_some() {
            t.battery_flags == super::ON_CHARGER | super::DISCONNECTED && super::full_float(t)
        } else {
            super::super::schedule_voltage(t).is_some()
        };
        valid.then_some(p)
    }
}
