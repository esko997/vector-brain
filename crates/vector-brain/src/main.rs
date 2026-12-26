mod audio_util;
mod autonomy;
mod config;
mod familiar;
mod map;
mod mcp;
mod state;
mod vision;
mod voice;
mod web;

use anyhow::Result;
use config::BrainConfig;
use familiar::AiBridge;
use state::BrainState;
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::sync::mpsc;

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
    let bind = cfg.bind.clone();
    let ai = AiBridge::new(cfg.clone())?;
    tracing::info!(
        "vector-brain starting on {} (familiar={}, llm={}, vlm={}, stt={})",
        bind,
        cfg.familiar_url.is_some(),
        ai.is_llm_configured(),
        ai.is_vlm_configured(),
        ai.is_stt_configured(),
    );

    let (mic_tx, mic_rx) = mpsc::channel::<Vec<i16>>(256);
    let (touch_tx, touch_rx) = mpsc::channel::<()>(8);

    let state = BrainState::new(cfg, ai, mic_tx, touch_tx);

    // Spawn LAN voice (VAD + wake word + tap-to-talk) and autonomy (roam + docking + VLM + AprilTag + SIDE2) tasks
    tokio::spawn(voice::run_voice_loop(state.clone(), mic_rx, touch_rx));
    tokio::spawn(autonomy::run_autonomy_loop(state.clone()));

    let app = web::router(state);
    let listener = tokio::net::TcpListener::bind(&bind).await?;
    tracing::info!("Cockpit live at http://{}/  |  MCP at http://{}/mcp  |  Body WS at ws://{}/ws/body", bind, bind, bind);
    axum::serve(listener, app)
        .with_graceful_shutdown(shutdown_signal())
        .await?;
    Ok(())
}

async fn shutdown_signal() {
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
    tracing::info!("Received shutdown signal; exiting cleanly");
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
        let req: serde_json::Value = match serde_json::from_str(trimmed) {
            Ok(v) => v,
            Err(_) => continue,
        };
        let resp = match http.post(endpoint).json(&req).send().await {
            Ok(r) => r.json::<serde_json::Value>().await.unwrap_or_else(|e| {
                serde_json::json!({"jsonrpc":"2.0","id":req.get("id"),"error":{"code":-32000,"message":e.to_string()}})
            }),
            Err(e) => serde_json::json!({
                "jsonrpc": "2.0",
                "id": req.get("id"),
                "error": { "code": -32000, "message": format!("Cannot reach {}: {}", endpoint, e) }
            }),
        };
        let mut out = serde_json::to_string(&resp)?;
        out.push('\n');
        stdout.write_all(out.as_bytes()).await?;
        stdout.flush().await?;
    }
    Ok(())
}
