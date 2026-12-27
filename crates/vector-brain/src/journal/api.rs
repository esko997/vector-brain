use super::*;
use axum::extract::{rejection::JsonRejection, DefaultBodyLimit, Query, State};
use axum::response::Html;
use axum::routing::{get, post};
use axum::{Json, Router};

type Shared = Arc<BrainState>;
type Body<T> = Result<Json<T>, JsonRejection>;

pub(crate) fn router() -> Router<Shared> {
    Router::new()
        .route("/map", get(|| async { Html(include_str!("../map.html")) }))
        .route("/api/journal", get(journal))
        .route("/api/survey", get(survey))
        .route("/api/dock-trace", get(dock_trace))
        .route("/api/journal/anchor", post(anchor))
        .route("/api/routes/save", post(save))
        .route("/api/routes/preview", post(preview))
        .route("/api/routes/start", post(start))
        .route("/api/routes/stop", post(stop))
        .route("/api/routes/delete", post(delete))
        .route("/metrics", get(metrics))
        .layer(DefaultBodyLimit::max(16 * 1024))
}

#[derive(serde::Deserialize)]
struct TraceQuery {
    after: Option<u64>,
    until: Option<u64>,
}

async fn dock_trace(
    State(state): State<Shared>,
    Query(q): Query<TraceQuery>,
) -> Json<crate::dock_trace::Page> {
    Json(state.dock_trace.page(q.after.unwrap_or(0), q.until.unwrap_or(u64::MAX)))
}

fn reply(r: Result<Value, String>) -> Json<Value> {
    Json(r.unwrap_or_else(|e| json!({"ok":false,"error":e})))
}

fn decode<T>(req: Body<T>) -> Result<T, String> {
    req.map(|j| j.0)
        .map_err(|_| "Invalid JSON or missing fields. Refresh the map before trying again.".into())
}

#[derive(Deserialize)]
struct Window {
    window: Option<String>,
}

impl Window {
    fn bounds(&self, now: u64) -> Result<(&str, u64), String> {
        let window = self.window.as_deref().unwrap_or("all");
        let hours = match window {
            "24h" => 24,
            "7d" => 168,
            "all" => return Ok((window, 0)),
            _ => return Err("Choose 24h, 7d or all.".into()),
        };
        Ok((
            window,
            (now / history::HOUR).saturating_sub(hours - 1) * history::HOUR,
        ))
    }
}

async fn survey(State(state): State<Shared>, Query(q): Query<Window>) -> Json<Value> {
    let now = now_ms();
    let (window, since) = match q.bounds(now) {
        Ok(range) => range,
        Err(e) => return reply(Err(e)),
    };
    let (epoch, data, error) = {
        let live = state.journal.live.read().await;
        (
            live.data.epoch,
            live.data.survey.clone(),
            live.storage_error
                .clone()
                .or_else(|| live.write_error.clone()),
        )
    };
    Json(json!({
        "version":1, "epoch":epoch, "window":window, "since_ms":since, "now_ms":now,
        "survey":data.since(since), "storage_error":error,
    }))
}

async fn journal(State(state): State<Shared>, Query(q): Query<Window>) -> Json<Value> {
    let now = now_ms();
    let (window, since) = match q.bounds(now) {
        Ok(range) => range,
        Err(e) => return reply(Err(e)),
    };
    let active = state
        .journal
        .mission
        .lock()
        .await
        .as_ref()
        .map(Mission::status);
    let dock = Point::from(state.map.read().await.charger_pose);
    let j = &state.journal;
    let (epoch, entries, trail, events, catalog, error, anchored, age) = {
        let live = j.live.read().await;
        let data = &live.data;
        let trail = data
            .history
            .trail
            .iter()
            .filter(|r| r.at_ms >= since)
            .cloned()
            .collect::<Vec<_>>();
        let events = data
            .history
            .events
            .iter()
            .filter(|r| r.at_ms >= since)
            .map(|r| {
                json!({"at_ms":r.at_ms,"kind":r.kind,"detail":r.detail,
                "located":r.located,"x_mm":r.located.then_some(r.point.x_mm),
                "y_mm":r.located.then_some(r.point.y_mm)})
            })
            .collect::<Vec<_>>();
        (
            data.epoch,
            data.history.window(since),
            trail,
            events,
            data.catalog.clone(),
            live.storage_error
                .clone()
                .or_else(|| live.write_error.clone()),
            live.tracking.anchored,
            live.tracking
                .last
                .map(|(at, _, _)| at.elapsed().as_millis() as u64),
        )
    };
    let cells=entries.cells.into_iter().map(|(id,c)|{
        let p=history::centre(id);
        json!({"x_mm":p.x_mm,"y_mm":p.y_mm,"travel_mm":c.travel_mm,"visits":c.visits,"stuck":c.stuck})
    }).collect::<Vec<_>>();
    let landmarks = j
        .tour
        .iter()
        .map(|l| {
            let pin = if l.kind == "dock" {
                Some(&dock)
            } else {
                catalog.anchors.get(&l.id)
            };
            json!({"id":l.id,"label":l.label,"kind":l.kind,"at_s":l.at_s,"note":l.note,"links":l.links,"x":l.x,"y":l.y,
            "x_mm":pin.map(|p|p.x_mm),"y_mm":pin.map(|p|p.y_mm)})
        })
        .collect::<Vec<_>>();
    let connected = state.body_connected().await;
    let mode = *state.mode.read().await;
    let quiet = state.cfg.read().await.is_quiet_hours_now();
    let block = state.launch_blocker().await;
    let telemetry = state.telemetry.read().await;
    Json(json!({
        "version":1,"epoch":epoch,"window":window,"since_ms":since,"now_ms":now,
        "cell_mm":history::CELL,"cells":cells,"trail":trail,"events":events,"stats":entries.stats,
        "landmarks":landmarks,"routes":catalog.routes,"active":active,"storage_error":error,
        "live":{"connected":connected,"mode":mode,"anchored":anchored,"age_ms":age,
            "quiet":quiet,"on_charger":telemetry.on_charger,"blocked":block,
            "safety":telemetry.safety_trip,"volts":telemetry.battery_volts,
            "charger_v":telemetry.charger_volts,"temperature_c":telemetry.body_temp_c,
            "proximity_mm":telemetry.prox.filtered_range_mm(),"cliffs":telemetry.cliffs,
            "battery_flags":telemetry.battery_flags}
    }))
}

#[derive(Deserialize)]
struct Draft {
    epoch: u32,
    id: Option<u32>,
    revision: Option<u32>,
    name: Option<String>,
    points: Vec<Point>,
    return_home: bool,
}
#[derive(Deserialize)]
struct Selection {
    epoch: u32,
    id: u32,
    revision: u32,
    #[serde(default)]
    confirm: bool,
}
#[derive(Deserialize)]
struct Pin {
    epoch: u32,
    id: String,
    x_mm: Option<f32>,
    y_mm: Option<f32>,
}

impl Catalog {
    fn put(&mut self, draft: Draft) -> Result<Value, String> {
        route::validate_points(&draft.points)?;
        let name = draft.name.unwrap_or_default().trim().to_owned();
        if name.is_empty() || name.chars().count() > 64 || name.chars().any(char::is_control) {
            return Err("Use a route name with 1 to 64 visible characters.".into());
        }
        let (id, revision) = if let Some(id) = draft.id {
            let r = self.saved(id, draft.revision.unwrap_or(0))?;
            (id, r.revision.checked_add(1).ok_or("Revision overflow")?)
        } else {
            if self.routes.len() >= 100 {
                return Err("This map already has 100 saved routes.".into());
            }
            self.next_id = self.next_id.checked_add(1).ok_or("Route ID overflow")?;
            (self.next_id, 1)
        };
        let route = Route {
            id,
            revision,
            name,
            points: draft.points,
            return_home: draft.return_home,
        };
        self.routes.retain(|r| r.id != id);
        self.routes.push(route.clone());
        Ok(json!({"ok":true,"route":route}))
    }
}

async fn save(State(state): State<Shared>, body: Body<Draft>) -> Json<Value> {
    reply(
        async {
            let d = decode(body)?;
            state.journal.edit(d.epoch, |c| c.put(d)).await
        }
        .await,
    )
}
async fn delete(State(state): State<Shared>, body: Body<Selection>) -> Json<Value> {
    reply(
        async {
            let d = decode(body)?;
            state
                .journal
                .edit(d.epoch, |c| {
                    c.saved(d.id, d.revision)?;
                    c.routes.retain(|r| r.id != d.id);
                    Ok(json!({"ok":true}))
                })
                .await
        }
        .await,
    )
}

async fn anchor(State(state): State<Shared>, body: Body<Pin>) -> Json<Value> {
    reply(
        async {
            let d = decode(body)?;
            let l = state
                .journal
                .tour
                .iter()
                .find(|l| l.id == d.id)
                .ok_or("Unknown walkthrough point.")?;
            if l.kind == "dock" {
                return Err("The charger defines the map origin.".into());
            }
            state
                .journal
                .edit(d.epoch, |c| {
                    match (d.x_mm, d.y_mm) {
                        (Some(x_mm), Some(y_mm)) => {
                            let p = Point { x_mm, y_mm };
                            if !p.valid() {
                                return Err("Pin must be within the map.".into());
                            }
                            c.anchors.insert(d.id, p);
                        }
                        (None, None) => {
                            c.anchors.remove(&d.id);
                        }
                        _ => return Err("Supply both coordinates to pin a place.".into()),
                    }
                    Ok(json!({"ok":true}))
                })
                .await
        }
        .await,
    )
}

async fn preview(State(state): State<Shared>, body: Body<Draft>) -> Json<Value> {
    reply(
        async {
            let d = decode(body)?;
            let hazards = {
                let live = state.journal.live.read().await;
                live.check(d.epoch)?;
                state.journal.hazards(&live.data.catalog)
            };
            let docked = state.telemetry.read().await.on_charger;
            let map = state.map.read().await;
            if map.epoch != d.epoch {
                return Err("Refresh the map.".into());
            }
            let plan = route::Plan::build(&map, docked, &d.points, d.return_home, &hazards)?;
            Ok(json!({"ok":true,"path":plan.path,"length_mm":plan.length_mm}))
        }
        .await,
    )
}
async fn start(State(state): State<Shared>, body: Body<Selection>) -> Json<Value> {
    reply(
        async {
            let d = decode(body)?;
            if !d.confirm {
                return Err("Confirm the saved route before starting.".into());
            }
            state.start_saved(d.epoch, d.id, d.revision).await
        }
        .await,
    )
}
async fn stop(State(state): State<Shared>) -> Json<Value> {
    state.stop_active_route("Stopped by operator").await;
    Json(json!({"ok":true}))
}

/// Prometheus text exposition. No ESN, household labels, locations or route IDs.
async fn metrics(State(state): State<Shared>) -> String {
    use std::fmt::Write;
    let (stats, age, anchored, healthy) = {
        let l = state.journal.live.read().await;
        (
            l.data.history.stats().clone(),
            l.tracking.last.map(|(at, _, _)| at.elapsed().as_secs_f64()),
            l.tracking.anchored,
            l.storage_error.is_none() && l.write_error.is_none(),
        )
    };
    let active = state.journal.mission.lock().await.is_some();
    let online = state.body_connected().await;
    let schedule = state.schedule.read().await.clone();
    let mode = *state.mode.read().await;
    let t = state.telemetry.read().await;
    let watch = schedule.charge_progress(
        crate::state::now_ms(),
        mode,
        online,
        state
            .journal
            .stop_count
            .load(std::sync::atomic::Ordering::SeqCst),
        &t,
    );
    let mut out = String::new();
    for (key, typ, value) in [
        ("travel_meters_total", "counter", stats.travel_mm / 1000.),
        (
            "mapping_schedule_enabled",
            "gauge",
            u8::from(schedule.enabled) as f64,
        ),
        (
            "scheduled_returns_total",
            "counter",
            schedule.completed_runs as f64,
        ),
        ("stuck_events_total", "counter", stats.stuck as f64),
        ("dock_attempts_total", "counter", stats.dock_attempts as f64),
        (
            "dock_successes_total",
            "counter",
            stats.dock_successes as f64,
        ),
        ("dock_failures_total", "counter", stats.dock_failures as f64),
        (
            "dock_interruptions_total",
            "counter",
            stats.dock_interruptions as f64,
        ),
        ("body_connected", "gauge", u8::from(online) as f64),
        ("route_active", "gauge", u8::from(active) as f64),
        ("pose_anchored", "gauge", u8::from(anchored) as f64),
        ("journal_available", "gauge", u8::from(healthy) as f64),
        ("schedule_save_failed", "gauge",
            u8::from(state.schedule_save_failed.load(std::sync::atomic::Ordering::Acquire)) as f64),
        ("map_save_failed", "gauge",
            u8::from(state.map_save_failed.load(std::sync::atomic::Ordering::Relaxed)) as f64),
        ("telemetry_age_seconds", "gauge", age.unwrap_or(f64::NAN)),
    ] {
        let _ = writeln!(out, "# TYPE vector_{key} {typ}\nvector_{key} {value}");
    }
    if online && age.is_some_and(|t| t < 1.) {
        for (key, value) in [
            ("on_charger", u8::from(t.on_charger) as f64),
            ("recharge_tracking", u8::from(watch.is_some()) as f64),
            (
                "recharge_observed",
                u8::from(watch.is_some_and(|v| v.phase == crate::power::recharge::Phase::Observed))
                    as f64,
            ),
            (
                "recharge_high_seconds",
                watch.map_or(0., |v| v.high_s as f64),
            ),
            (
                "recharge_remaining_seconds",
                watch.and_then(|v| v.remaining_s).unwrap_or(0) as f64,
            ),
            (
                "recharge_expires_before_interval",
                u8::from(watch.is_some_and(|v| v.expires_before_interval)) as f64,
            ),
            ("charger_volts", t.charger_volts as f64),
            ("reported_battery_volts", t.battery_volts as f64),
            ("body_temperature_celsius", t.body_temp_c as f64),
            (
                "safety_trip",
                u8::from(t.safety_trip != SafetyTrip::None) as f64,
            ),
            (
                "syscon_warning",
                u8::from(t.battery_flags & 0x8078 != 0) as f64,
            ),
        ] {
            let _ = writeln!(out, "# TYPE vector_{key} gauge\nvector_{key} {value}");
        }
    }
    out
}
