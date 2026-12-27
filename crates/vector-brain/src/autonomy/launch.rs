//! A patrol first reserves its interval while parked. A slow or failed
//! disk write cannot authorize motion using a stale snapshot of the dock.
use crate::state::{now_ms, AutonomyMode, BrainState};
use chrono::Timelike;
use std::{sync::atomic::Ordering, time::Instant};
use vector_proto::TelemetryFrame;

pub(super) struct Request {
    mode: AutonomyMode,
    ticket: u64,
    revision: u64,
    reserved_ms: u64,
    started: Instant,
}

pub(super) struct Plan {
    pub first: TelemetryFrame,
    pub duration_mins: u32,
    pub silent: bool,
    pub short_revision: Option<u64>,
    pub require_tag: bool,
    pub recharged: bool,
}

fn hour() -> u8 {
    chrono::Local::now().hour() as u8
}

impl Request {
    pub(super) async fn reserve(
        state: &BrainState,
        mode: AutonomyMode,
        ticket: u64,
        t: &TelemetryFrame,
    ) -> Option<Self> {
        if !t.on_charger
            || !state.schedule.read().await.enabled
            || state.mapping_storage_issue().await.is_some()
        {
            return None;
        }
        let guard = state.journal.mission.lock().await;
        let mut sched = state.schedule.write().await;
        let (v, _) = sched.launch_voltage(Instant::now(), ticket, mode, t)?;
        let reserved_ms = now_ms();
        if guard.is_some()
            || *state.mode.read().await != mode
            || state.journal.stop_count.load(Ordering::SeqCst) != ticket
            || !sched.due_to_launch(reserved_ms, hour(), t.on_charger, v)
        {
            return None;
        }
        sched.last_run_ms = reserved_ms;
        Some(Self {
            mode,
            ticket,
            revision: sched.revision,
            reserved_ms,
            started: Instant::now(),
        })
    }

    pub(super) async fn prepare(self, state: &BrainState) -> Option<Plan> {
        // Do not hold a control, sensor, or schedule lock across disk I/O.
        state
            .journal
            .event(
                "survey_reserved",
                "Checking storage before scheduled departure",
            )
            .await;
        let (saved, journal, ()) = tokio::join!(
            state.save_schedule(),
            state.journal.flush(),
            state.save_map()
        );
        let plan = if saved && journal.is_ok() && state.mapping_storage_issue().await.is_none() {
            self.claim(state).await
        } else {
            None
        };
        state.broadcast_schedule().await;
        if plan.is_none() {
            let reason = state.mapping_storage_issue().await.unwrap_or_else(|| {
                "Departure canceled during storage check. The next interval still applies.".into()
            });
            state.log("schedule", &reason).await;
            state.journal.event("survey_held", &reason).await;
        }
        plan
    }

    async fn claim(self, state: &BrainState) -> Option<Plan> {
        // Re-read the latest power packet. A stop, motion, power gap or
        // settings edit during storage must defeat this reservation.
        let guard = state.journal.mission.lock().await;
        let mut sched = state.schedule.write().await;
        let first = state.telemetry.read().await.clone();
        let (v, recharged) =
            sched.launch_voltage(Instant::now(), self.ticket, self.mode, &first)?;
        if guard.is_some()
            || *state.mode.read().await != self.mode
            || self.started.elapsed().as_millis() > 2000
            || self.revision != sched.revision
            || sched.last_run_ms != self.reserved_ms
            || !sched.eligible(hour(), first.on_charger, v)
        {
            return None;
        }
        state
            .journal
            .stop_count
            .compare_exchange(
                self.ticket,
                self.ticket.wrapping_add(1),
                Ordering::SeqCst,
                Ordering::SeqCst,
            )
            .ok()?;
        let plan = Plan {
            first,
            duration_mins: sched.max_run_mins,
            silent: sched.silent_night_mode,
            short_revision: sched.short_survey.then_some(sched.revision),
            require_tag: sched.short_survey && sched.short_require_tag,
            recharged,
        };
        sched.cancel_recharge();
        drop(sched);
        state.dock_stats.write().await.active_run_scheduled = true;
        state.set_mode_locked(AutonomyMode::CuriousRoam).await;
        Some(plan)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::{BrainConfig, MappingSchedule};
    use crate::familiar::AiBridge;
    use std::{fs, time::Duration};
    use tokio::sync::mpsc;

    #[tokio::test]
    async fn reserve_while_parked_then_recheck_after_all_writes() {
        for case in [
            "ready", "schedule", "map", "journal", "stop", "settings", "time", "touch", "loss",
        ] {
            let dir = std::env::temp_dir().join(format!(
                "survey-reserve-{}-{}-{case}",
                std::process::id(),
                now_ms()
            ));
            fs::create_dir_all(&dir).unwrap();
            let mut cfg = BrainConfig::load();
            cfg.data_dir = dir.clone();
            let ai = AiBridge::new(cfg.clone()).unwrap();
            let state = BrainState::new(cfg, ai, mpsc::channel(4).0, mpsc::channel(4).0);
            let epoch = state.map.read().await.epoch;
            let mut t = TelemetryFrame {
                on_charger: true,
                charger_volts: 5.05,
                battery_flags: 3,
                battery_volts: 4.08,
                body_temp_c: 37,
                ..Default::default()
            };
            let origin = Instant::now() - Duration::from_millis(5100);
            let mut sched = state.schedule.write().await;
            sched.update_settings(&serde_json::json!({
                "enabled":true, "start_hour":0, "end_hour":0, "short_survey":true, "short_require_tag":true
            }));
            let mode = *state.mode.read().await;
            for i in 0..=100 {
                t.seq = i + 1;
                t.timestamp_ms = u64::from(i) * 50;
                sched.observe_station(
                    origin + Duration::from_millis(t.timestamp_ms),
                    now_ms(),
                    0,
                    mode,
                    &t,
                );
            }
            drop(sched);
            *state.telemetry.write().await = t.clone();
            assert!(state.save_schedule().await);
            let mut req = Request::reserve(&state, mode, 0, &t).await.unwrap();
            assert_eq!(*state.mode.read().await, mode);
            let at = req.reserved_ms;
            match case {
                "schedule" => fs::create_dir(dir.join("schedule.json.tmp")).unwrap(),
                "map" => fs::create_dir(dir.join("spatial_map.json.tmp")).unwrap(),
                "journal" => {
                    fs::create_dir(dir.join(format!("journey-v1-{epoch}.json.new"))).unwrap()
                }
                "stop" => {
                    state.journal.stop_count.fetch_add(1, Ordering::SeqCst);
                }
                "settings" => state
                    .schedule
                    .write()
                    .await
                    .update_settings(&serde_json::json!({"short_require_tag":false})),
                "time" => req.started -= Duration::from_secs(3),
                "touch" | "loss" => {
                    for i in 1..=2 {
                        t.seq += 1;
                        t.timestamp_ms += 50;
                        t.touched = i == 1 && case == "touch";
                        t.on_charger = i == 2 || case != "loss";
                        state.schedule.write().await.observe_station(
                            origin + Duration::from_millis(t.timestamp_ms),
                            now_ms(),
                            0,
                            mode,
                            &t,
                        );
                    }
                    *state.telemetry.write().await = t.clone();
                }
                _ => {}
            }
            let plan = req.prepare(&state).await;
            let ready = case == "ready";
            let issue = state.mapping_storage_issue().await;
            assert_eq!(
                issue.is_some(),
                matches!(case, "schedule" | "map" | "journal"),
                "{case}"
            );
            assert_eq!(plan.is_some(), ready, "{case}");
            assert_eq!(
                state.dock_stats.read().await.active_run_scheduled,
                ready,
                "{case}"
            );
            assert_eq!(
                *state.mode.read().await == AutonomyMode::CuriousRoam,
                ready,
                "{case}"
            );
            let restored = MappingSchedule::load(&dir.join("schedule.json"));
            if case == "schedule" {
                assert!(restored.enabled && restored.last_run_ms == 0);
                assert!(!state.schedule.read().await.enabled);
                fs::remove_dir(dir.join("schedule.json.tmp")).unwrap();
                assert!(state.save_schedule().await);
                assert!(state.mapping_storage_issue().await.is_none());
                assert!(!MappingSchedule::load(&dir.join("schedule.json")).enabled);
            } else {
                assert_eq!(restored.last_run_ms, at);
            }
            if let Some(plan) = plan {
                assert!(plan.require_tag && plan.short_revision.is_some() && !plan.recharged);
                assert!(dir.join("spatial_map.json").is_file());
                assert!(dir.join(format!("journey-v1-{epoch}.json")).is_file());
            }
            fs::remove_dir_all(dir).unwrap();
        }
    }
}
