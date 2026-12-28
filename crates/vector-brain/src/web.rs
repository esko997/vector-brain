use crate::mcp;
use crate::state::{
    battery_status, now_ms, sanitize_body_command, AutonomyMode, BodyLink, BrainState,
    ControlQueue, FlashlightPolicy,
};
use crate::vision;
use crate::voice::process_user_prompt;
use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::extract::State;
use axum::http::{header, StatusCode};
use axum::response::{Html, IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::time::Duration;
use tokio::sync::broadcast::error::RecvError;
use tokio::sync::mpsc;
use vector_proto::{
    frame_tag, BodyCommand, BodyEvent, ChirpPreset, CliffCalibStage, Emotion,
};

const COCKPIT_HTML: &str = include_str!("cockpit.html");

/// Close the body socket when nothing (telemetry, mic, pong) arrived for this long.
const BODY_READ_TIMEOUT: Duration = Duration::from_secs(5);
/// Interval of WebSocket pings to the body so half-open sockets are noticed.
const BODY_PING_INTERVAL: Duration = Duration::from_secs(2);
/// Give up on a body socket whose send buffer stays blocked this long.
const BODY_WRITE_TIMEOUT: Duration = Duration::from_secs(5);

pub fn router(state: Arc<BrainState>) -> Router {
    Router::new()
        .route("/", get(index_cockpit))
        .route("/ws/body", get(ws_body_handler))
        .route("/ws/cockpit", get(ws_cockpit_handler))
        .route("/ws/call", get(crate::call::ws_call_handler))
        .route("/api/status", get(api_status))
        .route("/api/capabilities", get(api_capabilities))
        .route("/api/snapshot.jpg", get(api_snapshot))
        .route("/api/map", get(api_map))
        .route("/api/map/reset", post(api_map_reset))
        .route("/api/world", get(api_world))
        .route("/api/command", post(api_command))
        .route("/api/mode", post(api_mode))
        .route("/api/goto", post(api_goto))
        .route("/api/ask", post(api_ask))
        .route("/api/say", post(api_say))
        .route("/api/notify", post(api_notify))
        .route("/api/screen", post(api_screen))
        .route("/api/calibrate-cliffs", post(api_calibrate_cliffs))
        .route("/api/hazards/clear", post(api_clear_hazards))
        .route("/api/keepouts", post(api_add_keepout))
        .route("/api/keepouts/clear", post(api_clear_keepouts))
        .route("/api/flashlight", post(api_flashlight))
        .route("/api/quiet", post(api_quiet))
        .route("/api/schedule", get(api_get_schedule).post(api_set_schedule))
        .route("/api/apriltags.html", get(api_apriltags_html))
        .route("/mcp", post(api_mcp))
        .merge(crate::journal::router())
        .with_state(state)
}

async fn index_cockpit() -> Html<&'static str> {
    Html(COCKPIT_HTML)
}

async fn api_apriltags_html() -> Html<String> {
    Html(vision::render_printable_apriltags_html())
}

async fn api_status(State(state): State<Arc<BrainState>>) -> Json<Value> {
    let robot = state.robot.read().await.clone();
    let telemetry = state.telemetry.read().await.clone();
    let mode = *state.mode.read().await;
    let (pose, dist_home_m) = {
        let m = state.map.read().await;
        (m.pose, m.distance_to_charger_mm() / 1000.0)
    };
    let vision = state.vision.read().await.clone();
    let logs: Vec<_> = state.logs.read().await.iter().cloned().collect();
    let cfg = state.cfg.read().await.clone();
    let fl_policy = *state.flashlight_policy.read().await;
    let map_revision = state.current_map_revision();
    let schedule = state.schedule.read().await.clone();
    let dock_stats = state.dock_stats.read().await.clone();
    let return_volts = (cfg.low_battery_volts + (dist_home_m * 0.04).min(0.14)).clamp(3.65, 3.82);
    let battery = battery_status(&telemetry, return_volts, robot.connected);
    let charge_progress = schedule.charge_progress(
        now_ms(), mode, robot.connected, state.journal.stop_count.load(Ordering::SeqCst), &telemetry,
    );
    let call = state.call.status();
    Json(json!({
        "robot": robot,
        "mode": mode,
        "pose": pose,
        "telemetry": telemetry,
        "battery": battery,
        "charge_progress": charge_progress,
        "mapping_storage_issue": state.mapping_storage_issue().await,
        "vision": vision,
        "flashlight_policy": fl_policy,
        "quiet_enabled": cfg.quiet_enabled,
        "quiet_now": cfg.is_quiet_hours_now(),
        "map_revision": map_revision,
        "schedule": schedule,
        "dock_stats": dock_stats,
        "call": call,
        "logs": logs
    }))
}

pub fn capabilities_payload() -> Value {
    json!({
        "api_version": 1,
        "modes": [
            { "id": "curious_roam", "label": "Frontier Roam", "primary": true },
            { "id": "scan_360", "label": "Scan 360°", "primary": false },
            { "id": "returning_home", "label": "Return Home", "primary": false },
            { "id": "visual_docking", "label": "Visual Dock", "primary": false },
            { "id": "idle", "label": "Idle / Hold", "primary": false },
            { "id": "quiet_sleep", "label": "Sleep", "primary": false }
        ],
        "emotions": [
            { "id": "happy", "label": "Happy", "chirp": "happy" },
            { "id": "curious", "label": "Curious", "chirp": "curious" },
            { "id": "listening", "label": "Listening", "chirp": "listening" },
            { "id": "thinking", "label": "Thinking", "chirp": "thinking" },
            { "id": "alert", "label": "Alert", "chirp": "alert" },
            { "id": "startled", "label": "Startled", "chirp": "startled" },
            { "id": "sleepy", "label": "Sleepy", "chirp": "sleepy" },
            { "id": "neutral", "label": "Neutral", "chirp": "ack" }
        ],
        "flashlight_policies": [
            { "id": "auto", "label": "Auto" },
            { "id": "visor", "label": "Visor" },
            { "id": "full_white", "label": "Full White" },
            { "id": "off", "label": "Off" }
        ],
        "features": {
            "two_point_cliff_calib": true,
            "keepout_lines": true,
            "clear_hazards": true,
            "quiet_hours": true,
            "scheduled_mapping": true,
            "short_require_tag": true,
            "dock_stats": true,
            "battery_gauge": true,
            "battery_reading": true,
            "map_reset": true,
            "map_routes": true,
            "range_survey": true,
            "dock_trace": true,
            "ask": true,
            "say": true,
            "screens": true,
            "call": true
        }
    })
}

async fn api_capabilities() -> Json<Value> {
    Json(capabilities_payload())
}

async fn api_snapshot(State(state): State<Arc<BrainState>>) -> Response {
    let jpg = state.latest_jpeg.read().await.1.clone();
    if jpg.is_empty() {
        return (StatusCode::SERVICE_UNAVAILABLE, "No camera frame yet").into_response();
    }
    (
        [
            (header::CONTENT_TYPE, "image/jpeg"),
            (header::CACHE_CONTROL, "no-store"),
        ],
        jpg,
    )
        .into_response()
}

async fn api_map(State(state): State<Arc<BrainState>>) -> Json<Value> {
    let summary = state.map.read().await.summary();
    let mut map = serde_json::to_value(summary).unwrap_or_default();
    map["goto_blocked"] = json!(state.launch_blocker().await);
    map["save_failed"] = json!(state.map_save_failed.load(Ordering::Relaxed));
    Json(map)
}

async fn api_map_reset(
    State(state): State<Arc<BrainState>>,
    body: Option<Json<Value>>,
) -> Json<Value> {
    let scope = body
        .as_ref()
        .and_then(|b| b["scope"].as_str())
        .unwrap_or("full");
    if scope == "dock_templates" {
        state.map.write().await.charger_keyframes.clear();
        state.save_map().await;
        state
            .log(
                "dock",
                "Cleared visual charger templates — Vector will re-learn the dock on next rollout",
            )
            .await;
        return Json(json!({ "ok": true, "scope": "dock_templates" }));
    }
    // Full charger relocation reset: clear map/keyframes/hazards/barriers and anchor (0,0,0) here,
    // preserving cliff calibration and mapping schedule.
    if let Err(error) = state.reset_map_and_journal().await {
        return Json(json!({"ok":false,"error":error}));
    }
    state
        .log(
            "map",
            "Relocated charger: reset 2D map, keyframes, and barriers to new (0,0) dock origin",
        )
        .await;
    Json(json!({ "ok": true, "scope": "full" }))
}

async fn api_world(State(state): State<Arc<BrainState>>) -> Json<Value> {
    let text = state.map.read().await.world_context_prompt();
    Json(json!({ "summary": text }))
}

async fn api_command(
    State(state): State<Arc<BrainState>>,
    Json(cmd): Json<BodyCommand>,
) -> Json<Value> {
    // Never forward raw client values: clamp to the ranges the body accepts
    let ok = state.manual_command(sanitize_body_command(cmd)).await;
    Json(json!({ "ok": ok }))
}

async fn api_mode(
    State(state): State<Arc<BrainState>>,
    Json(body): Json<Value>,
) -> Json<Value> {
    let m = body["mode"].as_str().unwrap_or("idle");
    let mode = match m {
        "curious_roam" | "roam" => AutonomyMode::CuriousRoam,
        "scan_360" | "scan" => AutonomyMode::Scan360,
        "returning_home" | "home" => {
            // Let autonomy.rs run the 4-tier home planner (A* staging -> relaxed A* -> breadcrumbs -> bearing)
            state.nav_waypoints.write().await.clear();
            AutonomyMode::ReturningHome
        }
        "visual_docking" | "dock" => AutonomyMode::VisualDocking,
        "quiet_sleep" | "sleep" => AutonomyMode::QuietSleep,
        _ => {
            state.send_body_cmd(BodyCommand::EmergencyStop).await;
            AutonomyMode::Idle
        }
    };
    state.set_mode(mode).await;
    state.log("mode", format!("Switched mode -> {:?}", mode)).await;
    Json(json!({ "ok": true, "mode": mode }))
}

async fn api_goto(
    State(state): State<Arc<BrainState>>,
    Json(body): Json<Value>,
) -> Json<Value> {
    Json(match state.start_goto(&body).await {
        Ok(result) => result,
        Err(error) => json!({"ok":false, "error":error}),
    })
}

async fn api_ask(
    State(state): State<Arc<BrainState>>,
    Json(body): Json<Value>,
) -> Json<Value> {
    let text = body["text"].as_str().unwrap_or("").trim().to_string();
    if text.is_empty() {
        return Json(json!({ "ok": false, "error": "empty text" }));
    }
    let reply = process_user_prompt(state, &text).await;
    Json(json!({ "ok": true, "reply": reply }))
}

async fn api_say(
    State(state): State<Arc<BrainState>>,
    Json(body): Json<Value>,
) -> Json<Value> {
    let text = body["text"].as_str().unwrap_or("").trim().to_string();
    let emotion: Emotion =
        serde_json::from_value(body["emotion"].clone()).unwrap_or(Emotion::Speaking);
    let st = Arc::clone(&state);
    let t = text.clone();
    tokio::spawn(async move { st.speak_text(&t, emotion).await });
    Json(json!({ "ok": true, "text": text }))
}

/// Put a screen on the face for a few seconds, or clear it with
/// `{"kind":"none"}`. See `docs/face-screens.md`.
async fn api_screen(
    State(state): State<Arc<BrainState>>,
    Json(body): Json<Value>,
) -> Json<Value> {
    if body["kind"] == "none" {
        state.release_screen(None).await;
        return Json(json!({ "ok": true, "kind": "none" }));
    }
    let mut layout = body.clone();
    if let Some(fields) = layout.as_object_mut() {
        fields.remove("hold_s");
        fields.remove("emotion");
    }
    let screen = match serde_json::from_value::<vector_proto::Screen>(layout) {
        Ok(vector_proto::Screen::Unknown) | Err(_) => {
            return Json(json!({ "ok": false, "error": "unknown screen" }));
        }
        Ok(screen) => screen,
    };
    let emotion = serde_json::from_value::<Emotion>(body["emotion"].clone()).ok();
    let hold = body["hold_s"].as_f64().unwrap_or(6.0).clamp(1.0, 120.0);
    state
        .show_screen(screen, emotion, Duration::from_secs_f64(hold))
        .await;
    Json(json!({ "ok": true, "kind": body["kind"], "hold_s": hold }))
}

async fn api_notify(
    State(state): State<Arc<BrainState>>,
    Json(body): Json<Value>,
) -> Json<Value> {
    let title = body["title"].as_str().unwrap_or("Alert").to_string();
    let speak = body["speak"].as_str().map(|s| s.to_string());
    state.log("notify", title.clone()).await;
    state
        .set_face(Emotion::Alert, Some(title.chars().take(20).collect()), (0.0, -0.15))
        .await;
    state.play_chirp(ChirpPreset::Alert).await;
    state
        .send_body_cmd(BodyCommand::SetLeds {
            front: [255, 160, 0],
            middle: [255, 110, 0],
            back: [180, 60, 0],
        })
        .await;
    if let Some(s) = speak {
        let st = Arc::clone(&state);
        tokio::spawn(async move { st.speak_text(&s, Emotion::Alert).await });
    }
    Json(json!({ "ok": true }))
}

async fn api_calibrate_cliffs(
    State(state): State<Arc<BrainState>>,
    body: Option<Json<Value>>,
) -> Json<Value> {
    let stage = match body
        .as_ref()
        .and_then(|b| b["stage"].as_str())
        .unwrap_or("dark_floor")
    {
        "air" => CliffCalibStage::Air,
        _ => CliffCalibStage::DarkFloor,
    };
    let ok = state
        .send_body_cmd(BodyCommand::CalibrateCliffsStage { stage })
        .await;
    state
        .log(
            "safety",
            format!("Requested two-point cliff calibration ({:?})", stage),
        )
        .await;
    Json(json!({ "ok": ok, "stage": stage }))
}

async fn api_clear_hazards(State(state): State<Arc<BrainState>>) -> Json<Value> {
    state.map.write().await.hazards.clear();
    state.save_map().await;
    state.log("map", "Cleared saved hazard keep-out zones").await;
    Json(json!({ "ok": true }))
}

async fn api_add_keepout(
    State(state): State<Arc<BrainState>>,
    Json(body): Json<Value>,
) -> Json<Value> {
    let x1 = body["x1_mm"].as_f64().unwrap_or(0.0) as f32;
    let y1 = body["y1_mm"].as_f64().unwrap_or(0.0) as f32;
    let x2 = body["x2_mm"].as_f64().unwrap_or(0.0) as f32;
    let y2 = body["y2_mm"].as_f64().unwrap_or(0.0) as f32;
    let margin = body["margin_mm"].as_f64().unwrap_or(150.0) as f32;
    let label = body["label"].as_str().unwrap_or("No-Go Cliff").to_string();
    let line = state
        .map
        .write()
        .await
        .add_keepout_line(label, x1, y1, x2, y2, margin, false);
    state.save_map().await;
    state
        .log(
            "map",
            format!(
                "Added virtual no-go barrier #{} '{}' ({:.0},{:.0})->({:.0},{:.0})mm",
                line.id, line.label, line.x1_mm, line.y1_mm, line.x2_mm, line.y2_mm
            ),
        )
        .await;
    Json(json!({ "ok": true, "keepout": line }))
}

async fn api_clear_keepouts(
    State(state): State<Arc<BrainState>>,
    body: Option<Json<Value>>,
) -> Json<Value> {
    let id = body.as_ref().and_then(|b| b["id"].as_u64()).map(|v| v as u32);
    {
        let mut map = state.map.write().await;
        if let Some(target_id) = id {
            map.keepout_lines.retain(|l| l.id != target_id);
        } else {
            map.keepout_lines.clear();
        }
    }
    state.save_map().await;
    state
        .log(
            "map",
            match id {
                Some(i) => format!("Removed virtual no-go barrier #{}", i),
                None => "Cleared all virtual no-go barriers".to_string(),
            },
        )
        .await;
    Json(json!({ "ok": true }))
}

async fn api_flashlight(
    State(state): State<Arc<BrainState>>,
    Json(body): Json<Value>,
) -> Json<Value> {
    let policy = if body["cycle"].as_bool().unwrap_or(false) {
        let cur = *state.flashlight_policy.read().await;
        match cur {
            FlashlightPolicy::Auto => FlashlightPolicy::Visor,
            FlashlightPolicy::Visor => FlashlightPolicy::FullWhite,
            FlashlightPolicy::FullWhite => FlashlightPolicy::Off,
            FlashlightPolicy::Off => FlashlightPolicy::Auto,
        }
    } else {
        match body["policy"].as_str().unwrap_or("auto") {
            "off" => FlashlightPolicy::Off,
            "visor" => FlashlightPolicy::Visor,
            "full_white" => FlashlightPolicy::FullWhite,
            _ => FlashlightPolicy::Auto,
        }
    };
    state.set_flashlight_policy(policy).await;
    state.log("light", format!("Flashlight policy -> {:?}", policy)).await;
    Json(json!({ "ok": true, "policy": policy }))
}

async fn api_quiet(
    State(state): State<Arc<BrainState>>,
    Json(body): Json<Value>,
) -> Json<Value> {
    let mut cfg = state.cfg.write().await;
    if body["toggle"].as_bool().unwrap_or(false) {
        cfg.quiet_enabled = !cfg.quiet_enabled;
    } else if let Some(en) = body["enabled"].as_bool() {
        cfg.quiet_enabled = en;
    }
    let enabled = cfg.quiet_enabled;
    let now = cfg.is_quiet_hours_now();
    drop(cfg);
    state
        .send_body_cmd(BodyCommand::SetSafetyConfig {
            cliff_thresholds: None,
            quiet_mode: Some(now),
            low_battery_volts: None,
        })
        .await;
    state.broadcast_quiet(enabled, now);
    Json(json!({ "ok": true, "quiet_enabled": enabled, "quiet_now": now }))
}

async fn api_get_schedule(State(state): State<Arc<BrainState>>) -> Json<Value> {
    let schedule = state.schedule.read().await.clone();
    let dock_stats = state.dock_stats.read().await.clone();
    Json(json!({ "schedule": schedule, "dock_stats": dock_stats, "mapping_storage_issue": state.mapping_storage_issue().await }))
}

async fn api_set_schedule(
    State(state): State<Arc<BrainState>>,
    Json(body): Json<Value>,
) -> Json<Value> {
    {
        state.schedule.write().await.update_settings(&body);
    }
    let saved = state.save_schedule().await;
    state.broadcast_schedule().await;
    let schedule = state.schedule.read().await.clone();
    let dock_stats = state.dock_stats.read().await.clone();
    state
        .log(
            "schedule",
            format!(
                "Updated mapping schedule: enabled={} window={:02}:00-{:02}:00 every {}m (max {}m, silent={}, short={}, require ID 0={})",
                schedule.enabled,
                schedule.start_hour,
                schedule.end_hour,
                schedule.interval_mins,
                schedule.max_run_mins,
                schedule.silent_night_mode,
                schedule.short_survey,
                schedule.short_require_tag
            ),
        )
        .await;
    let issue = state.mapping_storage_issue().await;
    Json(json!({ "ok": saved, "schedule": schedule, "dock_stats": dock_stats,
        "error": if saved { None } else { issue.as_deref() }, "mapping_storage_issue": issue }))
}

async fn api_mcp(State(state): State<Arc<BrainState>>, body: axum::body::Bytes) -> Response {
    // Parsed by hand (no `Json` extractor) so malformed input gets a JSON-RPC -32700 error
    match mcp::handle_jsonrpc_bytes(state, &body).await {
        Some(resp) => Json(resp).into_response(),
        // Notifications get no JSON-RPC response at all
        None => StatusCode::ACCEPTED.into_response(),
    }
}

async fn ws_cockpit_handler(
    ws: WebSocketUpgrade,
    State(state): State<Arc<BrainState>>,
) -> impl IntoResponse {
    ws.on_upgrade(move |socket| handle_cockpit_socket(socket, state))
}

async fn handle_cockpit_socket(mut socket: WebSocket, state: Arc<BrainState>) {
    let mut rx = state.cockpit_tx.subscribe();
    loop {
        match rx.recv().await {
            Ok(msg) => {
                if socket.send(Message::Text(msg.into())).await.is_err() {
                    break;
                }
            }
            // A slow cockpit only misses some broadcasts; keep the socket open
            Err(RecvError::Lagged(_)) => continue,
            Err(RecvError::Closed) => break,
        }
    }
}

async fn ws_body_handler(
    ws: WebSocketUpgrade,
    State(state): State<Arc<BrainState>>,
) -> impl IntoResponse {
    ws.on_upgrade(move |socket| handle_body_socket(socket, state))
}

async fn handle_body_socket(socket: WebSocket, state: Arc<BrainState>) {
    let (mut ws_tx, mut ws_rx) = socket.split();
    // Speaker PCM (bulk, back-pressured) and control commands (priority) travel separately
    let (pcm_tx, mut pcm_rx) = mpsc::channel::<(u64, Vec<u8>)>(128);
    let ctrl = Arc::new(ControlQueue::new());
    let generation = state.body_generation.fetch_add(1, Ordering::SeqCst) + 1;

    {
        let mut link = state.body_tx.write().await;
        *link = Some(BodyLink {
            generation,
            pcm_tx,
            ctrl: Arc::clone(&ctrl),
        });
        state.robot.write().await.connected = true;
    }
    state.schedule.write().await.clear_station();
    state.capture_history.write().await.clear();
    state.reset_route_link().await;
    state.map.write().await.reset_odometry_baseline();
    state.log("body", "Vector body WebSocket connected!").await;

    let writer_state = Arc::clone(&state);
    let mut writer = tokio::spawn(async move {
        let mut ping = tokio::time::interval(BODY_PING_INTERVAL);
        ping.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
        loop {
            let msg = tokio::select! {
                biased;
                // Control commands (emergency stop, motors, face...) always go out first
                frame = ctrl.recv() => Message::Binary(frame.into()),
                _ = ping.tick() => Message::Ping(Default::default()),
                item = pcm_rx.recv() => match item {
                    Some((epoch, frame)) => {
                        if epoch != writer_state.speech_epoch.load(Ordering::SeqCst) {
                            // Speech was cleared (stop / tap) after this audio was queued
                            continue;
                        }
                        Message::Binary(frame.into())
                    }
                    None => break,
                },
            };
            // Keep just a reference to a control frame while sending it.
            // A failed write never appears in the motion record.
            let control = match &msg {
                Message::Binary(b) if b.first() == Some(&frame_tag::BODY_CMD_JSON) => Some(b.clone()),
                _ => None,
            };
            match tokio::time::timeout(BODY_WRITE_TIMEOUT, ws_tx.send(msg)).await {
                Ok(Ok(())) => {
                    if let Some(b) = control {
                        writer_state.dock_trace.sent(generation, &b);
                    }
                }
                _ => break,
            }
        }
    });

    let mut last_stamp = None;
    loop {
        let next = tokio::select! {
            // Writer gone (send error / blocked socket): the link is unusable
            _ = &mut writer => break,
            next = tokio::time::timeout(BODY_READ_TIMEOUT, ws_rx.next()) => next,
        };
        let msg = match next {
            Ok(Some(Ok(msg))) => msg,
            Ok(_) => break,
            Err(_) => {
                state
                    .log("body", "Vector body link silent for 5 s; closing socket")
                    .await;
                break;
            }
        };
        // Replaced sockets must never feed old poses, images or button
        // events into a newer session.
        if state.body_tx.read().await.as_ref().map(|l| l.generation) != Some(generation) {
            break;
        }
        match msg {
            Message::Binary(data) => {
                if data.is_empty() {
                    continue;
                }
                match data[0] {
                    frame_tag::BODY_EVENT_JSON => {
                        if let Ok(ev) = serde_json::from_slice::<BodyEvent>(&data[1..]) {
                            handle_body_event(&state, generation, ev).await;
                        }
                    }
                    frame_tag::MIC_PCM_16K => {
                        let payload = &data[1..];
                        if state.call.on_mic_pcm(payload) {
                            continue;
                        }
                        let mut pcm = Vec::with_capacity(payload.len() / 2);
                        for ch in payload.chunks_exact(2) {
                            pcm.push(i16::from_le_bytes([ch[0], ch[1]]));
                        }
                        let _ = state.mic_tx.try_send(pcm);
                    }
                    frame_tag::CAMERA_JPEG => {
                        if let Some(stamp) = vector_proto::camera_stamp::CameraStamp::from_jpeg(&data[1..]) {
                            let identity = (stamp.frame_id, stamp.sensor_timestamp);
                            if last_stamp == Some(identity) {
                                continue;
                            }
                            last_stamp = Some(identity);
                        }
                        let mut g = state.latest_jpeg.write().await;
                        g.0 += 1;
                        g.2 = std::time::Instant::now();
                        g.1.clear();
                        g.1.extend_from_slice(&data[1..]);
                    }
                    _ => {}
                }
            }
            Message::Close(_) => break,
            _ => {}
        }
    }

    writer.abort();
    // Only tear down shared state if no newer connection has replaced this one meanwhile
    let was_current = {
        let mut link = state.body_tx.write().await;
        if link.as_ref().map(|l| l.generation) == Some(generation) {
            *link = None;
            state.robot.write().await.connected = false;
            true
        } else {
            false
        }
    };
    if was_current {
        state.call.on_robot_offline();
        state.schedule.write().await.clear_station();
        state.capture_history.write().await.clear();
        state.reset_route_link().await;
        state.log("body", "Vector body disconnected").await;
    } else {
        state
            .log("body", "Stale Vector body socket closed (newer connection active)")
            .await;
    }
}

async fn handle_body_event(state: &Arc<BrainState>, generation: u64, ev: BodyEvent) {
    match ev {
        BodyEvent::Hello {
            esn,
            hw_version,
            lcd_width,
            lcd_height,
            os_version,
        } => {
            let mut r = state.robot.write().await;
            r.connected = true;
            r.esn = esn.clone();
            r.hw_version = hw_version;
            r.lcd_width = lcd_width;
            r.lcd_height = lcd_height;
            r.os_version = os_version.clone();
            drop(r);
            state
                .log(
                    "body",
                    format!(
                        "Hello from Vector ESN={} HW=0x{:x} LCD={}x{} OS={}",
                        esn, hw_version, lcd_width, lcd_height, os_version
                    ),
                )
                .await;
            let cfg = state.cfg.read().await;
            state
                .send_body_cmd(BodyCommand::SetSafetyConfig {
                    cliff_thresholds: None,
                    quiet_mode: Some(cfg.is_quiet_hours_now()),
                    low_battery_volts: Some(cfg.low_battery_volts),
                })
                .await;
        }
        BodyEvent::Telemetry(t) => {
            let received = std::time::Instant::now();
            let mode = *state.mode.read().await;
            state.dock_trace.sample(generation, mode, &t);
            let loss = state.schedule.write().await.observe_station(
                received, now_ms(), state.journal.stop_count.load(Ordering::SeqCst), mode, &t,
            );
            if let Some(reason) = loss {
                state.log("schedule", format!("Recharge observation ended ({reason})")).await;
                state.journal.event("recharge_interrupted", reason).await;
            }
            if t.button_pressed {
                state.route_button(false).await;
            }
            let trusted = state.journal.survey_epoch(&t).await;
            let (epoch, pose, before_snap) = {
                let mut map = state.map.write().await;
                let anchored = Some(map.epoch) == trusted;
                // The first powered packet already moves the pose 20%
                // toward the dock. Preserve the last off-power estimate.
                let before_snap = t.on_charger.then_some((map.pose, map.charger_pose));
                map.integrate_telemetry(&t, anchored);
                (map.epoch, map.pose, before_snap)
            };
            let speed = t.imu.gyro_dps.iter().map(|v| v*v).sum::<f32>().sqrt();
            state.capture_history.write().await.record(
                t.timestamp_ms, std::array::from_fn(|i|t.encoders[i].pos), pose.yaw_rad,
                speed, t.flashlight, !t.on_charger && t.safety_trip == vector_proto::SafetyTrip::None,
            );
            state.journal.observe(epoch, pose, &t, before_snap).await;
            let unsafe_packet = t.safety_trip != vector_proto::SafetyTrip::None || t.button_pressed
                || t.cliff_mask != 0 || t.cliff_gray_mask != 0 || crate::power::motion_inhibited(&t)
                || crate::power::low_warning(&t);
            state.publish_telemetry(generation, t).await;
            if unsafe_packet {
                state.stop_active_route("Safety sensor interrupted route").await;
            }
        }
        BodyEvent::TouchTap { .. } => {
            if !state.call.on_touch_tap() {
                let _ = state.touch_listen_tx.try_send(());
            }
        }
        BodyEvent::Petted { .. } => {
            // The body shows the hearts itself; this is only the record.
            state.log("touch", "Petted").await;
        }
        BodyEvent::ButtonPress { long_press, .. } => {
            state
                .log("body", format!("Back button pressed (long={})", long_press))
                .await;
            if state.call.on_button_press() {
                return;
            }
            if state.route_button(true).await {
                return;
            }
            if !long_press {
                let mode = *state.mode.read().await;
                if mode == AutonomyMode::Idle {
                    state.set_mode(AutonomyMode::CuriousRoam).await;
                    state.play_chirp(ChirpPreset::Happy).await;
                } else {
                    state.send_body_cmd(BodyCommand::EmergencyStop).await;
                    state.set_mode(AutonomyMode::Idle).await;
                    state.play_chirp(ChirpPreset::Ack).await;
                }
            }
        }
        BodyEvent::CliffCalibrated {
            thresholds,
            baseline,
            air_baseline,
            stage,
        } => {
            state
                .log(
                    "safety",
                    format!(
                        "Cliff calibration ({:?}) saved! air={:?} floor={:?} thresholds={:?}",
                        stage, air_baseline, baseline, thresholds
                    ),
                )
                .await;
        }
        BodyEvent::SafetyEvent { trip, detail } => {
            if trip != vector_proto::SafetyTrip::None {
                state.stop_active_route("Safety event interrupted route").await;
            }
            state
                .log("safety", format!("Safety trip {:?}: {} ({})", trip, detail, now_ms()))
                .await;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::BrainConfig;
    use crate::familiar::AiBridge;

    #[test]
    fn capabilities_contains_modes_emotions_and_features() {
        let caps = capabilities_payload();
        assert_eq!(caps["api_version"], 1);
        assert!(caps["modes"].as_array().unwrap().len() >= 6);
        assert!(caps["emotions"].as_array().unwrap().len() >= 8);
        assert!(caps["flashlight_policies"].as_array().unwrap().len() == 4);
        assert_eq!(caps["features"]["keepout_lines"], true);
        assert_eq!(caps["features"]["two_point_cliff_calib"], true);
        assert_eq!(caps["features"]["scheduled_mapping"], true);
        assert_eq!(caps["features"]["dock_stats"], true);
        assert_eq!(caps["features"]["dock_trace"], true);
        assert_eq!(caps["features"]["battery_gauge"], true);
        assert_eq!(caps["features"]["battery_reading"], true);
        assert_eq!(caps["features"]["map_reset"], true);
        assert_eq!(caps["features"]["screens"], true);
        assert_eq!(caps["features"]["call"], true);
    }

    #[tokio::test]
    async fn telemetry_keeps_its_own_link_across_a_socket_replacement() {
        let cfg = BrainConfig::load();
        let ai = AiBridge::new(cfg.clone()).unwrap();
        let (mic_tx, _mic_rx) = mpsc::channel(4);
        let (touch_tx, _touch_rx) = mpsc::channel(4);
        let state = BrainState::new(cfg, ai, mic_tx, touch_tx);
        let mut t = vector_proto::TelemetryFrame { seq: 15, ..Default::default() };
        state.publish_telemetry(7, t.clone()).await;
        state.body_generation.store(8, Ordering::SeqCst);
        let (link, used) = state.telemetry_with_link().await;
        t.seq = 1;
        state.publish_telemetry(8, t).await;
        let (next, newer) = state.telemetry_with_link().await;
        assert_eq!((link, used.seq), (7, 15));
        assert_eq!((next, newer.seq), (8, 1));
    }

    #[tokio::test]
    async fn status_exposes_voltage_provenance_and_warning_separately() {
        let cfg = BrainConfig::load();
        let ai = AiBridge::new(cfg.clone()).unwrap();
        let (mic_tx, _mic_rx) = mpsc::channel(4);
        let (touch_tx, _touch_rx) = mpsc::channel(4);
        let state = BrainState::new(cfg, ai, mic_tx, touch_tx);
        let Json(offline) = api_status(State(state.clone())).await;
        assert_eq!(offline["battery"]["reading"], "unknown");
        assert_eq!(offline["call"]["state"], "idle");
        assert_eq!(offline["call"]["name"], json!(null));
        assert_eq!(offline["call"]["seconds"], 0);
        state.robot.write().await.connected = true;
        for (flags, volts, reading, warning) in [
            (0, 4.069, "held", None),
            (32, 4.069, "held", Some("low")),
            (3, 3.565, "charging", None),
            (5, 3.565, "full_float", None),
            (1, 3.565, "external", None),
        ] {
            {
                let mut t = state.telemetry.write().await;
                t.battery_volts = volts;
                t.battery_flags = flags;
                t.on_charger = flags & 1 != 0;
            }
            let Json(status) = api_status(State(state.clone())).await;
            let b = &status["battery"];
            assert_eq!(b["reading"], reading);
            assert_eq!(b["warning"], json!(warning));
            assert!(b["percent"].is_u64() && b["est_runtime_mins"].is_u64());
            assert_eq!(b["state"] == "full", flags == 5);
        }
    }

    #[tokio::test]
    async fn cockpit_broadcasts_flashlight_quiet_and_map_updates() {
        let cfg = BrainConfig::load();
        let ai = AiBridge::new(cfg.clone()).unwrap();
        let (mic_tx, _mic_rx) = mpsc::channel(4);
        let (touch_tx, _touch_rx) = mpsc::channel(4);
        let state = BrainState::new(cfg, ai, mic_tx, touch_tx);
        let mut rx = state.cockpit_tx.subscribe();

        state.set_flashlight_policy(FlashlightPolicy::Visor).await;
        let msg1: Value = serde_json::from_str(&rx.recv().await.unwrap()).unwrap();
        assert_eq!(msg1["type"], "flashlight");
        assert_eq!(msg1["policy"], "visor");

        state.broadcast_quiet(true, false);
        let msg2: Value = serde_json::from_str(&rx.recv().await.unwrap()).unwrap();
        assert_eq!(msg2["type"], "quiet");
        assert_eq!(msg2["quiet_enabled"], true);
        assert_eq!(msg2["quiet_now"], false);

        let rev = state.bump_map_revision();
        let msg3: Value = serde_json::from_str(&rx.recv().await.unwrap()).unwrap();
        assert_eq!(msg3["type"], "map_updated");
        assert_eq!(msg3["revision"], rev);

        state.broadcast_schedule().await;
        let msg4: Value = serde_json::from_str(&rx.recv().await.unwrap()).unwrap();
        assert_eq!(msg4["type"], "schedule");
        assert!(msg4["schedule"]["interval_mins"].as_u64().unwrap() >= 20);
        assert!(msg4["dock_stats"]["attempts"].is_u64());
    }
}
