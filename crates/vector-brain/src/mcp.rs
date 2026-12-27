use crate::state::{sanitize_body_command, AutonomyMode, BrainState, FlashlightPolicy};
use base64::Engine;
use serde_json::{json, Value};
use std::sync::Arc;
use vector_proto::{
    BodyCommand, ChirpPreset, CliffCalibStage, Emotion, FaceState,
};

pub fn tools_list() -> Value {
    json!({
        "tools": [
            {
                "name": "vector_status",
                "description": "Get live Vector 2.0 telemetry (battery, charger, cliffs, ToF proximity, IMU, pose, mode, vision overlays).",
                "inputSchema": { "type": "object", "properties": {} }
            },
            {
                "name": "vector_snapshot",
                "description": "Capture the latest live JPEG camera frame from Vector's 2MP camera.",
                "inputSchema": { "type": "object", "properties": {} }
            },
            {
                "name": "vector_emote",
                "description": "Set Vector's procedural face emotion, optional gaze, LCD overlay text, chirp sound, and backpack LEDs.",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "emotion": { "type": "string", "enum": ["neutral","happy","curious","listening","thinking","speaking","sleepy","startled","alert","docking","charging"] },
                        "chirp": { "type": "string", "enum": ["hello","happy","curious","listening","thinking","startled","sleepy","alert","dock","ack","error"] },
                        "caption": { "type": "string" },
                        "gaze_x": { "type": "number" },
                        "gaze_y": { "type": "number" }
                    },
                    "required": ["emotion"]
                }
            },
            {
                "name": "vector_say",
                "description": "Speak text aloud on Vector's speaker via Familiar/Kokoro TTS with synchronized expressive eyes.",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "text": { "type": "string" },
                        "emotion": { "type": "string" }
                    },
                    "required": ["text"]
                }
            },
            {
                "name": "vector_drive",
                "description": "Drive Vector's treads, head, or lift with an automatic safety TTL stop.",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "left": { "type": "number", "description": "Left tread [-1.0..1.0]" },
                        "right": { "type": "number", "description": "Right tread [-1.0..1.0]" },
                        "lift": { "type": "number", "description": "Lift [-1.0..1.0]" },
                        "head": { "type": "number", "description": "Head [-1.0..1.0]" },
                        "ttl_ms": { "type": "integer", "description": "Auto-stop timeout in ms (50..2500)" }
                    }
                }
            },
            {
                "name": "vector_set_mode",
                "description": "Switch Vector's autonomy mode: idle, curious_roam, scan_360, returning_home, visual_docking, quiet_sleep, calibrate_air, or calibrate_dark_floor.",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "mode": { "type": "string" }
                    },
                    "required": ["mode"]
                }
            },
            {
                "name": "vector_map",
                "description": "Get Vector's 2D house floorplan dimensions, explored area, discovered AprilTags, rooms, and pose.",
                "inputSchema": { "type": "object", "properties": {} }
            },
            {
                "name": "vector_goto",
                "description": "Plan an A* path and navigate Vector to target (x_mm, y_mm) or a named room/AprilTag.",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "x_mm": { "type": "number" },
                        "y_mm": { "type": "number" },
                        "room": { "type": "string" }
                    }
                }
            },
            {
                "name": "vector_notify",
                "description": "Trigger a physical Vector notification (perk up, chirp, amber LEDs, caption, optional speech; honors quiet hours).",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "title": { "type": "string" },
                        "speak": { "type": "string" }
                    },
                    "required": ["title"]
                }
            },
            {
                "name": "vector_world",
                "description": "Get Vector's natural-language spatial world model summary (pose, mapped dimensions, rooms, remembered objects, hazards, visual keyframes).",
                "inputSchema": { "type": "object", "properties": {} }
            },
            {
                "name": "vector_flashlight",
                "description": "Set Vector's low-light LCD/LED flashlight policy: auto, visor (bright white screen with dark eyes), full_white (max floodlight), or off.",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "policy": { "type": "string", "enum": ["auto", "visor", "full_white", "off"] }
                    },
                    "required": ["policy"]
                }
            },
            {
                "name": "vector_keepout",
                "description": "Manage permanent map-level virtual cliff/stair no-go barrier lines (action: list, add, clear).",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "action": { "type": "string", "enum": ["list", "add", "clear"] },
                        "label": { "type": "string" },
                        "x1_mm": { "type": "number" },
                        "y1_mm": { "type": "number" },
                        "x2_mm": { "type": "number" },
                        "y2_mm": { "type": "number" },
                        "margin_mm": { "type": "number" },
                        "id": { "type": "integer" }
                    },
                    "required": ["action"]
                }
            },
            {
                "name": "vector_schedule",
                "description": "Inspect or configure Vector's periodic autonomous mapping schedule and docking reliability stats (action: get, set).",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "action": { "type": "string", "enum": ["get", "set"] },
                        "enabled": { "type": "boolean" },
                        "start_hour": { "type": "integer", "description": "Local 24h window start hour (0..23)" },
                        "end_hour": { "type": "integer", "description": "Local 24h window end hour (0..23)" },
                        "interval_mins": { "type": "integer", "description": "Minutes between patrols (20..720)" },
                        "max_run_mins": { "type": "integer", "description": "Max patrol duration before docking (2..25)" },
                        "min_launch_volts": { "type": "number" },
                        "silent_night_mode": { "type": "boolean" },
                        "short_survey": { "type": "boolean", "description": "Return at the end of the guarded departure without entering free exploration. This does not limit docking maneuvers." },
                        "reset_failures": { "type": "boolean" }
                    },
                    "required": ["action"]
                }
            }
        ]
    })
}

/// MCP protocol revisions this server can speak, oldest first.
const SUPPORTED_PROTOCOL_VERSIONS: [&str; 3] = ["2024-11-05", "2025-03-26", "2025-06-18"];

const NO_BODY_MSG: &str = "Vector body is not connected";

/// Echo the client's requested protocol version when supported, else offer the newest one.
fn negotiate_protocol_version(requested: Option<&str>) -> &'static str {
    requested
        .and_then(|r| SUPPORTED_PROTOCOL_VERSIONS.iter().copied().find(|v| *v == r))
        .unwrap_or(SUPPORTED_PROTOCOL_VERSIONS[SUPPORTED_PROTOCOL_VERSIONS.len() - 1])
}

fn jsonrpc_error(id: Value, code: i64, message: impl Into<String>) -> Value {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "error": { "code": code, "message": message.into() }
    })
}

/// JSON-RPC -32700 response for input that is not valid JSON.
pub fn parse_error_response(detail: impl std::fmt::Display) -> Value {
    jsonrpc_error(Value::Null, -32700, format!("Parse error: {}", detail))
}

/// Outcome of routing one JSON-RPC message, before any robot side effects happen.
#[derive(Debug, PartialEq)]
enum Routed {
    /// Notification (no `id`): must not be answered
    NoReply,
    /// Complete response that needs no robot access
    Reply(Value),
    /// `tools/call` request to execute against the robot
    ToolCall { id: Value, name: String, args: Value },
}

fn route_jsonrpc(req: &Value) -> Routed {
    let Some(obj) = req.as_object() else {
        return Routed::Reply(jsonrpc_error(Value::Null, -32600, "Invalid Request"));
    };
    // A message without an `id` is a notification: never answered, never executed as a call
    let Some(id) = obj.get("id").cloned() else {
        return Routed::NoReply;
    };
    let Some(method) = obj.get("method").and_then(|m| m.as_str()) else {
        return Routed::Reply(jsonrpc_error(id, -32600, "Invalid Request"));
    };

    match method {
        "initialize" => {
            let version =
                negotiate_protocol_version(req["params"]["protocolVersion"].as_str());
            Routed::Reply(json!({
                "jsonrpc": "2.0",
                "id": id,
                "result": {
                    "protocolVersion": version,
                    "serverInfo": { "name": "vector-brain", "version": env!("CARGO_PKG_VERSION") },
                    "capabilities": { "tools": {} }
                }
            }))
        }
        "ping" => Routed::Reply(json!({ "jsonrpc": "2.0", "id": id, "result": {} })),
        "tools/list" => Routed::Reply(json!({ "jsonrpc": "2.0", "id": id, "result": tools_list() })),
        "tools/call" => Routed::ToolCall {
            id,
            name: req["params"]["name"].as_str().unwrap_or("").to_string(),
            args: req["params"]["arguments"].clone(),
        },
        _ => Routed::Reply(jsonrpc_error(
            id,
            -32601,
            format!("Method not found: {}", method),
        )),
    }
}

/// Handle one raw JSON-RPC message. `None` means no response must be sent (notification).
pub async fn handle_jsonrpc_bytes(state: Arc<BrainState>, body: &[u8]) -> Option<Value> {
    match serde_json::from_slice::<Value>(body) {
        Ok(req) => handle_jsonrpc(state, req).await,
        Err(e) => Some(parse_error_response(e)),
    }
}

/// Handle one parsed JSON-RPC message. `None` means no response must be sent (notification).
pub async fn handle_jsonrpc(state: Arc<BrainState>, req: Value) -> Option<Value> {
    match route_jsonrpc(&req) {
        Routed::NoReply => None,
        Routed::Reply(resp) => Some(resp),
        Routed::ToolCall { id, name, args } => {
            let result = call_tool(state, &name, args).await;
            Some(json!({ "jsonrpc": "2.0", "id": id, "result": result }))
        }
    }
}

fn tool_text(text: impl Into<String>) -> Value {
    json!({ "content": [{ "type": "text", "text": text.into() }] })
}

fn tool_error(text: impl Into<String>) -> Value {
    json!({ "isError": true, "content": [{ "type": "text", "text": text.into() }] })
}

/// Send a command that must reach the body, describing the failure when it cannot.
async fn send_required(state: &Arc<BrainState>, cmd: BodyCommand) -> Result<(), String> {
    if !state.body_connected().await {
        return Err(format!("{}; command not sent", NO_BODY_MSG));
    }
    if state.manual_command(cmd).await {
        Ok(())
    } else {
        Err("Command could not be queued for the Vector body".to_string())
    }
}

async fn call_tool(state: Arc<BrainState>, name: &str, args: Value) -> Value {
    match name {
        "vector_status" => {
            let robot = state.robot.read().await.clone();
            let telem = state.telemetry.read().await.clone();
            let mode = *state.mode.read().await;
            let pose = state.map.read().await.pose;
            let vis = state.vision.read().await.clone();
            let payload = json!({
                "robot": robot,
                "mode": mode,
                "pose": pose,
                "telemetry": telem,
                "vision": vis
            });
            json!({ "content": [{ "type": "text", "text": serde_json::to_string_pretty(&payload).unwrap_or_default() }] })
        }
        "vector_snapshot" => {
            let (seq, jpg, _) = state.latest_jpeg.read().await.clone();
            if jpg.is_empty() {
                return json!({ "isError": true, "content": [{ "type": "text", "text": "No camera frame available yet" }] });
            }
            let b64 = base64::engine::general_purpose::STANDARD.encode(&jpg);
            json!({
                "content": [
                    { "type": "text", "text": format!("Frame seq={} ({} bytes)", seq, jpg.len()) },
                    { "type": "image", "data": b64, "mimeType": "image/jpeg" }
                ]
            })
        }
        "vector_emote" => {
            let emotion: Emotion = serde_json::from_value(args["emotion"].clone()).unwrap_or(Emotion::Neutral);
            let gx = args["gaze_x"].as_f64().unwrap_or(0.0) as f32;
            let gy = args["gaze_y"].as_f64().unwrap_or(0.0) as f32;
            let caption = args["caption"].as_str().map(|s| s.to_string());
            let face = sanitize_body_command(BodyCommand::SetFace(FaceState {
                emotion,
                gaze_x: gx,
                gaze_y: gy,
                accent_rgb: None,
                overlay_text: caption,
                brightness: None,
            }));
            if let Err(e) = send_required(&state, face).await {
                return tool_error(e);
            }
            if let Ok(chirp) = serde_json::from_value::<ChirpPreset>(args["chirp"].clone()) {
                state.play_chirp(chirp).await;
            }
            json!({ "content": [{ "type": "text", "text": format!("Set emotion to {:?}", emotion) }] })
        }
        "vector_say" => {
            let text = args["text"].as_str().unwrap_or("").to_string();
            let emotion: Emotion = serde_json::from_value(args["emotion"].clone()).unwrap_or(Emotion::Speaking);
            if text.trim().is_empty() {
                return tool_error("Nothing to say: 'text' is empty");
            }
            if !state.body_connected().await {
                return tool_error(format!("{}; nothing was spoken", NO_BODY_MSG));
            }
            let st = Arc::clone(&state);
            let t = text.clone();
            tokio::spawn(async move { st.speak_text(&t, emotion).await });
            json!({ "content": [{ "type": "text", "text": format!("Speaking: {}", text) }] })
        }
        "vector_drive" => {
            let left = args["left"].as_f64().unwrap_or(0.0) as f32;
            let right = args["right"].as_f64().unwrap_or(0.0) as f32;
            let lift = args["lift"].as_f64().unwrap_or(0.0) as f32;
            let head = args["head"].as_f64().unwrap_or(0.0) as f32;
            let ttl_ms = args["ttl_ms"].as_u64().unwrap_or(500).clamp(50, 2500) as u32;
            // Clamp every axis to [-1, 1] (and the TTL to 50..=2500 ms) before it reaches the motors
            let cmd = sanitize_body_command(BodyCommand::SetMotors { left, right, lift, head, ttl_ms });
            let summary = match &cmd {
                BodyCommand::SetMotors { left, right, lift, head, ttl_ms } => format!(
                    "Drive L={:.2} R={:.2} lift={:.2} head={:.2} ttl={}ms",
                    left, right, lift, head, ttl_ms
                ),
                _ => String::new(),
            };
            match send_required(&state, cmd).await {
                Ok(()) => tool_text(summary),
                Err(e) => tool_error(e),
            }
        }
        "vector_set_mode" => {
            let m = args["mode"].as_str().unwrap_or("idle");
            if m == "calibrate_air" {
                return match send_required(&state, BodyCommand::CalibrateCliffsStage { stage: CliffCalibStage::Air }).await {
                    Ok(()) => tool_text("Two-point cliff calibration (AIR) triggered"),
                    Err(e) => tool_error(e),
                };
            }
            if m == "calibrate_cliffs" || m == "calibrate_dark_floor" {
                return match send_required(&state, BodyCommand::CalibrateCliffsStage { stage: CliffCalibStage::DarkFloor }).await {
                    Ok(()) => tool_text("Two-point cliff calibration (DARK_FLOOR) triggered"),
                    Err(e) => tool_error(e),
                };
            }
            let connected = state.body_connected().await;
            let is_stop = !matches!(
                m,
                "curious_roam" | "roam" | "scan_360" | "scan" | "returning_home" | "home"
                    | "visual_docking" | "dock" | "quiet_sleep" | "sleep"
            );
            if !connected && !is_stop {
                return tool_error(format!("{}; mode not changed", NO_BODY_MSG));
            }
            let mut stop_sent = true;
            let mode = match m {
                "curious_roam" | "roam" => AutonomyMode::CuriousRoam,
                "scan_360" | "scan" => AutonomyMode::Scan360,
                "returning_home" | "home" => {
                    state.nav_waypoints.write().await.clear();
                    AutonomyMode::ReturningHome
                }
                "visual_docking" | "dock" => AutonomyMode::VisualDocking,
                "quiet_sleep" | "sleep" => AutonomyMode::QuietSleep,
                _ => {
                    stop_sent = state.send_body_cmd(BodyCommand::EmergencyStop).await;
                    AutonomyMode::Idle
                }
            };
            state.set_mode(mode).await;
            if !stop_sent {
                return tool_error(format!(
                    "Mode set to {:?}, but the stop command was not delivered: {}",
                    mode, NO_BODY_MSG
                ));
            }
            json!({ "content": [{ "type": "text", "text": format!("Mode set to {:?}", mode) }] })
        }
        "vector_map" => {
            let mut summary = state.map.read().await.summary();
            // Omit full 40k cell array in MCP text summary to keep tokens tiny
            summary.cells.clear();
            json!({ "content": [{ "type": "text", "text": serde_json::to_string_pretty(&summary).unwrap_or_default() }] })
        }
        "vector_goto" => {
            let mut target = None;
            if let (Some(x), Some(y)) = (args["x_mm"].as_f64(), args["y_mm"].as_f64()) {
                target = Some((x as f32, y as f32));
            } else if let Some(room) = args["room"].as_str() {
                if let Some((_, gx, gy)) = state.map.read().await.lookup_place(room) {
                    target = Some((gx, gy));
                }
            }
            if target.is_some() && !state.body_connected().await {
                return tool_error(format!("{}; navigation not started", NO_BODY_MSG));
            }
            if let Some((gx, gy)) = target {
                let path = state.map.read().await.plan_path_mm(gx, gy);
                let n = path.len();
                *state.nav_waypoints.write().await = path.into();
                state.set_mode(AutonomyMode::Navigating).await;
                json!({ "content": [{ "type": "text", "text": format!("Navigating to ({:.0}, {:.0}) mm via {} waypoints", gx, gy, n) }] })
            } else {
                json!({ "isError": true, "content": [{ "type": "text", "text": "Specify (x_mm, y_mm) or a known room name" }] })
            }
        }
        "vector_notify" => {
            let title = args["title"].as_str().unwrap_or("Alert").to_string();
            let speak = args["speak"].as_str().map(|s| s.to_string());
            state.log("notify", title.clone()).await;
            if !state.body_connected().await {
                return tool_error(format!("{}; notification logged only", NO_BODY_MSG));
            }
            state.set_face(Emotion::Alert, Some(title.chars().take(20).collect()), (0.0, -0.15)).await;
            state.play_chirp(ChirpPreset::Alert).await;
            state.send_body_cmd(BodyCommand::SetLeds {
                front: [255, 160, 0],
                middle: [255, 110, 0],
                back: [180, 60, 0],
            }).await;
            if let Some(text) = speak {
                let st = Arc::clone(&state);
                tokio::spawn(async move { st.speak_text(&text, Emotion::Alert).await });
            }
            json!({ "content": [{ "type": "text", "text": format!("Notification sent: {}", title) }] })
        }
        "vector_world" => {
            let summary = state.map.read().await.world_context_prompt();
            json!({ "content": [{ "type": "text", "text": summary }] })
        }
        "vector_flashlight" => {
            let p = args["policy"].as_str().unwrap_or("auto");
            let policy = match p {
                "off" => FlashlightPolicy::Off,
                "visor" => FlashlightPolicy::Visor,
                "full_white" => FlashlightPolicy::FullWhite,
                _ => FlashlightPolicy::Auto,
            };
            if !state.set_flashlight_policy(policy).await {
                return tool_error(format!(
                    "Flashlight policy saved as {:?}, but not applied: {}",
                    policy, NO_BODY_MSG
                ));
            }
            json!({ "content": [{ "type": "text", "text": format!("Flashlight policy set to {:?}", policy) }] })
        }
        "vector_keepout" => {
            let action = args["action"].as_str().unwrap_or("list");
            match action {
                "add" => {
                    let x1 = args["x1_mm"].as_f64().unwrap_or(0.0) as f32;
                    let y1 = args["y1_mm"].as_f64().unwrap_or(0.0) as f32;
                    let x2 = args["x2_mm"].as_f64().unwrap_or(0.0) as f32;
                    let y2 = args["y2_mm"].as_f64().unwrap_or(0.0) as f32;
                    let margin = args["margin_mm"].as_f64().unwrap_or(150.0) as f32;
                    let label = args["label"].as_str().unwrap_or("No-Go Cliff").to_string();
                    let line = state
                        .map
                        .write()
                        .await
                        .add_keepout_line(label, x1, y1, x2, y2, margin, false);
                    state.save_map().await;
                    json!({ "content": [{ "type": "text", "text": serde_json::to_string_pretty(&line).unwrap_or_default() }] })
                }
                "clear" => {
                    let id = args["id"].as_u64().map(|v| v as u32);
                    {
                        let mut map = state.map.write().await;
                        if let Some(tid) = id {
                            map.keepout_lines.retain(|l| l.id != tid);
                        } else {
                            map.keepout_lines.clear();
                        }
                    }
                    state.save_map().await;
                    json!({ "content": [{ "type": "text", "text": "Cleared virtual no-go barrier(s)" }] })
                }
                _ => {
                    let lines = state.map.read().await.keepout_lines.clone();
                    json!({ "content": [{ "type": "text", "text": serde_json::to_string_pretty(&lines).unwrap_or_default() }] })
                }
            }
        }
        "vector_schedule" => {
            let action = args["action"].as_str().unwrap_or("get");
            if action == "set" {
                {
                    let mut s = state.schedule.write().await;
                    if let Some(en) = args["enabled"].as_bool() {
                        s.enabled = en;
                    }
                    if let Some(sh) = args["start_hour"].as_u64() {
                        s.start_hour = sh as u8;
                    }
                    if let Some(eh) = args["end_hour"].as_u64() {
                        s.end_hour = eh as u8;
                    }
                    if let Some(iv) = args["interval_mins"].as_u64() {
                        s.interval_mins = iv as u32;
                    }
                    if let Some(mr) = args["max_run_mins"].as_u64() {
                        s.max_run_mins = mr as u32;
                    }
                    if let Some(mv) = args["min_launch_volts"].as_f64() {
                        s.min_launch_volts = mv as f32;
                    }
                    if let Some(sn) = args["silent_night_mode"].as_bool() {
                        s.silent_night_mode = sn;
                    }
                    if let Some(short) = args["short_survey"].as_bool() {
                        s.short_survey = short;
                    }
                    if args["reset_failures"].as_bool().unwrap_or(false) {
                        s.consecutive_dock_failures = 0;
                    }
                    s.sanitize();
                }
                state.save_schedule().await;
                state.broadcast_schedule().await;
            }
            let payload = json!({
                "schedule": state.schedule.read().await.clone(),
                "dock_stats": state.dock_stats.read().await.clone()
            });
            json!({ "content": [{ "type": "text", "text": serde_json::to_string_pretty(&payload).unwrap_or_default() }] })
        }
        _ => json!({ "isError": true, "content": [{ "type": "text", "text": format!("Unknown tool: {}", name) }] }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn notifications_get_no_reply() {
        let req = json!({ "jsonrpc": "2.0", "method": "notifications/initialized" });
        assert_eq!(route_jsonrpc(&req), Routed::NoReply);
        // Even a tool call without an id is a notification and must not be executed or answered
        let req = json!({ "jsonrpc": "2.0", "method": "tools/call", "params": { "name": "vector_drive" } });
        assert_eq!(route_jsonrpc(&req), Routed::NoReply);
    }

    #[test]
    fn ping_returns_empty_result() {
        let req = json!({ "jsonrpc": "2.0", "id": 7, "method": "ping" });
        assert_eq!(
            route_jsonrpc(&req),
            Routed::Reply(json!({ "jsonrpc": "2.0", "id": 7, "result": {} }))
        );
    }

    #[test]
    fn parse_error_is_jsonrpc_32700() {
        let err = serde_json::from_slice::<Value>(b"{not json").unwrap_err();
        let resp = parse_error_response(err);
        assert_eq!(resp["error"]["code"], json!(-32700));
        assert_eq!(resp["id"], Value::Null);
        assert_eq!(resp["jsonrpc"], json!("2.0"));
    }

    #[test]
    fn protocol_version_is_negotiated() {
        assert_eq!(negotiate_protocol_version(Some("2024-11-05")), "2024-11-05");
        assert_eq!(negotiate_protocol_version(Some("2025-03-26")), "2025-03-26");
        assert_eq!(negotiate_protocol_version(Some("2025-06-18")), "2025-06-18");
        assert_eq!(negotiate_protocol_version(Some("1999-01-01")), "2025-06-18");
        assert_eq!(negotiate_protocol_version(None), "2025-06-18");

        let req = json!({
            "jsonrpc": "2.0", "id": "a", "method": "initialize",
            "params": { "protocolVersion": "2025-03-26" }
        });
        match route_jsonrpc(&req) {
            Routed::Reply(resp) => {
                assert_eq!(resp["result"]["protocolVersion"], json!("2025-03-26"));
                assert_eq!(resp["id"], json!("a"));
            }
            other => panic!("unexpected {:?}", other),
        }
    }

    #[test]
    fn unknown_method_and_tool_calls_are_routed() {
        let req = json!({ "jsonrpc": "2.0", "id": 1, "method": "nope" });
        match route_jsonrpc(&req) {
            Routed::Reply(resp) => assert_eq!(resp["error"]["code"], json!(-32601)),
            other => panic!("unexpected {:?}", other),
        }
        let req = json!({
            "jsonrpc": "2.0", "id": 2, "method": "tools/call",
            "params": { "name": "vector_status", "arguments": {} }
        });
        assert_eq!(
            route_jsonrpc(&req),
            Routed::ToolCall { id: json!(2), name: "vector_status".to_string(), args: json!({}) }
        );
        // Not a JSON-RPC object at all
        match route_jsonrpc(&json!([1, 2, 3])) {
            Routed::Reply(resp) => assert_eq!(resp["error"]["code"], json!(-32600)),
            other => panic!("unexpected {:?}", other),
        }
    }
}
