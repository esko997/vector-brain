use crate::state::{AutonomyMode, BrainState, FlashlightPolicy};
use base64::Engine;
use serde_json::{json, Value};
use std::sync::Arc;
use vector_proto::{
    BodyCommand, ChirpPreset, CliffCalibStage, Emotion, FaceState, FlashlightMode,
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
            }
        ]
    })
}

pub async fn handle_jsonrpc(state: Arc<BrainState>, req: Value) -> Value {
    let id = req.get("id").cloned().unwrap_or(Value::Null);
    let method = req["method"].as_str().unwrap_or("");

    match method {
        "initialize" => json!({
            "jsonrpc": "2.0",
            "id": id,
            "result": {
                "protocolVersion": "2024-11-05",
                "serverInfo": { "name": "vector-brain", "version": env!("CARGO_PKG_VERSION") },
                "capabilities": { "tools": {} }
            }
        }),
        "notifications/initialized" => json!({ "jsonrpc": "2.0", "id": id, "result": {} }),
        "tools/list" => json!({ "jsonrpc": "2.0", "id": id, "result": tools_list() }),
        "tools/call" => {
            let name = req["params"]["name"].as_str().unwrap_or("");
            let args = req["params"]["arguments"].clone();
            let result = call_tool(state, name, args).await;
            json!({ "jsonrpc": "2.0", "id": id, "result": result })
        }
        _ => json!({
            "jsonrpc": "2.0",
            "id": id,
            "error": { "code": -32601, "message": format!("Method not found: {}", method) }
        }),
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
            let (seq, jpg) = state.latest_jpeg.read().await.clone();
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
            state.send_body_cmd(BodyCommand::SetFace(FaceState {
                emotion,
                gaze_x: gx,
                gaze_y: gy,
                accent_rgb: None,
                overlay_text: caption,
                brightness: None,
            })).await;
            if let Ok(chirp) = serde_json::from_value::<ChirpPreset>(args["chirp"].clone()) {
                state.play_chirp(chirp).await;
            }
            json!({ "content": [{ "type": "text", "text": format!("Set emotion to {:?}", emotion) }] })
        }
        "vector_say" => {
            let text = args["text"].as_str().unwrap_or("").to_string();
            let emotion: Emotion = serde_json::from_value(args["emotion"].clone()).unwrap_or(Emotion::Speaking);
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
            state.send_body_cmd(BodyCommand::SetMotors { left, right, lift, head, ttl_ms }).await;
            json!({ "content": [{ "type": "text", "text": format!("Drive L={:.2} R={:.2} lift={:.2} head={:.2} ttl={}ms", left, right, lift, head, ttl_ms) }] })
        }
        "vector_set_mode" => {
            let m = args["mode"].as_str().unwrap_or("idle");
            if m == "calibrate_air" {
                state
                    .send_body_cmd(BodyCommand::CalibrateCliffsStage {
                        stage: CliffCalibStage::Air,
                    })
                    .await;
                return json!({ "content": [{ "type": "text", "text": "Two-point cliff calibration (AIR) triggered" }] });
            }
            if m == "calibrate_cliffs" || m == "calibrate_dark_floor" {
                state
                    .send_body_cmd(BodyCommand::CalibrateCliffsStage {
                        stage: CliffCalibStage::DarkFloor,
                    })
                    .await;
                return json!({ "content": [{ "type": "text", "text": "Two-point cliff calibration (DARK_FLOOR) triggered" }] });
            }
            let mode = match m {
                "curious_roam" | "roam" => AutonomyMode::CuriousRoam,
                "scan_360" | "scan" => AutonomyMode::Scan360,
                "returning_home" | "home" => {
                    let path = state.map.read().await.plan_path_mm(0.0, 0.0);
                    *state.nav_waypoints.write().await = path.into();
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
            *state.flashlight_policy.write().await = policy;
            let immediate = match policy {
                FlashlightPolicy::Off => Some(FlashlightMode::Off),
                FlashlightPolicy::Visor => Some(FlashlightMode::Visor),
                FlashlightPolicy::FullWhite => Some(FlashlightMode::FullWhite),
                FlashlightPolicy::Auto => None,
            };
            if let Some(m) = immediate {
                state.send_body_cmd(BodyCommand::SetFlashlight { mode: m }).await;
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
        _ => json!({ "isError": true, "content": [{ "type": "text", "text": format!("Unknown tool: {}", name) }] }),
    }
}
