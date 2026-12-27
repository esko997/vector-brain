use anyhow::Result;
use std::sync::Arc;
use std::time::Duration;
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::sync::mpsc;
use vector_brain::config::BrainConfig;
use vector_brain::familiar::AiBridge;
use vector_brain::state::{AutonomyMode, BrainState};
use vector_brain::{autonomy, mcp, voice, web};
use vector_proto::BodyCommand;

#[tokio::main]
async fn main() -> Result<()> {
    let args: Vec<String> = std::env::args().collect();

    // Optional stdio MCP proxy mode: forwards stdio JSON-RPC to a running vector-brain HTTP /mcp endpoint
    if args.iter().any(|a| a == "--mcp") {
        let endpoint = std::env::var("VECTOR_BRAIN_HTTP")
            .unwrap_or_else(|_| "http://127.0.0.1:8765/mcp".to_string());
        return run_stdio_mcp_bridge(&endpoint).await;
    }

    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "vector_brain=info".into()),
        )
        .init();

    let cfg = BrainConfig::load();
    let cnn_path = cfg.data_dir.join("charger_cnn.json");
    let cnn_loaded = vector_brain::charger_cnn::load_global_charger_cnn(&cnn_path);
    let bind = cfg.bind.clone();
    let ai = AiBridge::new(cfg.clone())?;
    tracing::info!(
        "vector-brain starting on {} (familiar={}, llm={}, vlm={}, stt={}, charger_cnn={})",
        bind,
        cfg.familiar_url.is_some(),
        ai.is_llm_configured(),
        ai.is_vlm_configured(),
        ai.is_stt_configured(),
        cnn_loaded,
    );

    let (mic_tx, mic_rx) = mpsc::channel::<Vec<i16>>(256);
    let (touch_tx, touch_rx) = mpsc::channel::<()>(8);

    let state = BrainState::new(cfg, ai, mic_tx, touch_tx);

    // Spawn LAN voice (VAD + wake word + tap-to-talk) and autonomy (roam + docking + VLM + AprilTag + SIDE2) tasks
    tokio::spawn(voice::run_voice_loop(state.clone(), mic_rx, touch_rx));
    tokio::spawn(autonomy::run_autonomy_loop(state.clone()));
    tokio::spawn(state.clone().run_journal());

    let app = web::router(state.clone());
    let listener = tokio::net::TcpListener::bind(&bind).await?;
    tracing::info!("Cockpit live at http://{}/  |  MCP at http://{}/mcp  |  Body WS at ws://{}/ws/body", bind, bind, bind);
    axum::serve(listener, app)
        .with_graceful_shutdown(shutdown_signal(state))
        .await?;
    Ok(())
}

async fn shutdown_signal(state: Arc<BrainState>) {
    let ctrl_c = async {
        let _ = tokio::signal::ctrl_c().await;
    };
    #[cfg(unix)]
    let terminate = async {
        if let Ok(mut sig) = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate()) {
            sig.recv().await;
        }
    };
    #[cfg(not(unix))]
    let terminate = std::future::pending::<()>();
    tokio::select! {
        _ = ctrl_c => {},
        _ = terminate => {},
    }
    tracing::info!("Received shutdown signal; stopping motors and saving map");
    // Bounded cleanup (~1 s in total): halt the robot first, then persist the map
    let _ = tokio::time::timeout(Duration::from_millis(300), async {
        state.set_mode(AutonomyMode::Idle).await;
        state.send_body_cmd(BodyCommand::EmergencyStop).await;
        state
            .send_body_cmd(BodyCommand::SetMotors {
                left: 0.0,
                right: 0.0,
                lift: 0.0,
                head: 0.0,
                ttl_ms: 100,
            })
            .await;
        // Let the body-socket writer flush the stop frames
        tokio::time::sleep(Duration::from_millis(150)).await;
    })
    .await;
    if tokio::time::timeout(Duration::from_millis(800), async { tokio::join!(state.save_map(), state.flush_journal()); })
        .await
        .is_err()
    {
        tracing::warn!("Map save did not finish within the shutdown bound");
    }
    // Autonomy may have issued one more motor command meanwhile: stop again right before exit
    state.send_body_cmd(BodyCommand::EmergencyStop).await;
    tokio::time::sleep(Duration::from_millis(50)).await;
    // Exit promptly so open WebSockets/background loops don't delay container stop
    std::process::exit(0);
}

async fn run_stdio_mcp_bridge(endpoint: &str) -> Result<()> {
    let http = reqwest::Client::new();
    let stdin = BufReader::new(tokio::io::stdin());
    let mut stdout = tokio::io::stdout();
    let mut lines = stdin.lines();
    while let Some(line) = lines.next_line().await? {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let resp = match serde_json::from_str::<serde_json::Value>(trimmed) {
            // Malformed JSON gets the same JSON-RPC -32700 error the HTTP endpoint returns
            Err(e) => Some(mcp::parse_error_response(e)),
            Ok(req) => {
                // No `id` => notification: forward it, but never print a response
                let is_notification = req.is_object() && req.get("id").is_none();
                let id = req.get("id").cloned().unwrap_or(serde_json::Value::Null);
                match http.post(endpoint).json(&req).send().await {
                    Ok(_) if is_notification => None,
                    // 202 Accepted / empty body: the server had nothing to answer
                    Ok(r) if r.status() == reqwest::StatusCode::ACCEPTED => None,
                    Ok(r) => Some(r.json::<serde_json::Value>().await.unwrap_or_else(|e| {
                        serde_json::json!({"jsonrpc":"2.0","id":id,"error":{"code":-32000,"message":e.to_string()}})
                    })),
                    Err(_) if is_notification => None,
                    Err(e) => Some(serde_json::json!({
                        "jsonrpc": "2.0",
                        "id": id,
                        "error": { "code": -32000, "message": format!("Cannot reach {}: {}", endpoint, e) }
                    })),
                }
            }
        };
        let Some(resp) = resp else {
            continue;
        };
        let mut out = serde_json::to_string(&resp)?;
        out.push('\n');
        stdout.write_all(out.as_bytes()).await?;
        stdout.flush().await?;
    }
    Ok(())
}
