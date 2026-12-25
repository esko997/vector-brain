use serde::{Deserialize, Serialize};
use std::path::PathBuf;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BrainConfig {
    /// Listen address for HTTP/WS/Cockpit/MCP (e.g. "0.0.0.0:8765")
    pub bind: String,
    /// Persistent data directory (map, calibration, history)
    pub data_dir: PathBuf,

    /// Familiar base URL (e.g. "https://host:18787")
    pub familiar_url: Option<String>,
    /// Familiar bearer token (loaded from env or file; never logged)
    pub familiar_token: Option<String>,
    /// Optional custom PEM CA cert path for self-signed Familiar HTTPS
    pub familiar_ca_cert: Option<PathBuf>,
    /// Optional IP override for Familiar URL hostname (useful inside rootless Podman containers while keeping strict TLS SNI/SAN verification)
    pub familiar_resolve_ip: Option<String>,

    /// Optional standalone OpenAI-compatible LLM chat URL (e.g. "http://host:8080/v1")
    pub llm_url: Option<String>,
    pub llm_model: String,
    pub llm_api_key: Option<String>,

    /// Optional OpenAI-compatible VLM URL for visual curiosity (defaults to llm_url)
    pub vlm_url: Option<String>,
    pub vlm_model: String,

    /// Optional standalone Whisper STT URL (OpenAI /v1/audio/transcriptions compatible)
    pub whisper_url: Option<String>,
    /// Optional standalone Kokoro/OpenAI TTS URL (/v1/audio/speech compatible)
    pub tts_url: Option<String>,
    pub tts_voice: String,

    /// Quiet hours in local 24h clock (e.g. start=22, end=7)
    pub quiet_start_hour: u8,
    pub quiet_end_hour: u8,
    pub quiet_enabled: bool,

    /// Low-battery return-to-charger voltage threshold
    pub low_battery_volts: f32,

    /// Wake words (lowercase)
    pub wake_words: Vec<String>,

    /// Vector's concise spoken personality prompt
    pub system_prompt: String,

    /// Enable hands-free wake word listening on continuous mic stream
    pub wake_word_enabled: bool,

    /// Periodic VLM curiosity interval in seconds (0 = disabled)
    pub vlm_curiosity_secs: u64,
}

impl Default for BrainConfig {
    fn default() -> Self {
        let data_dir = std::env::var("VECTOR_DATA_DIR")
            .map(PathBuf::from)
            .unwrap_or_else(|_| {
                let home = std::env::var("HOME").unwrap_or_else(|_| ".".to_string());
                PathBuf::from(home).join(".local/share/vector-brain")
            });
        Self {
            bind: "0.0.0.0:8765".to_string(),
            data_dir,
            familiar_url: None,
            familiar_token: None,
            familiar_ca_cert: None,
            familiar_resolve_ip: None,
            llm_url: None,
            llm_model: "default".to_string(),
            llm_api_key: None,
            vlm_url: None,
            vlm_model: "default".to_string(),
            whisper_url: None,
            tts_url: None,
            tts_voice: "af_heart".to_string(),
            quiet_start_hour: 22,
            quiet_end_hour: 7,
            quiet_enabled: true,
            low_battery_volts: 3.65,
            wake_words: vec![
                "hey vector".to_string(),
                "vector".to_string(),
                "hey victor".to_string(),
                "victor".to_string(),
            ],
            system_prompt: "You are Vector, a playful, curious, expressive little desk & floor robot. \
Reply in 1 to 2 crisp spoken sentences with warmth and subtle robotic charm, no markdown, no bullet lists."
                .to_string(),
            wake_word_enabled: true,
            vlm_curiosity_secs: 45,
        }
    }
}

impl BrainConfig {
    pub fn load() -> Self {
        let mut cfg = Self::default();

        // 1. Optional JSON config file (~/.config/vector-brain/config.json or VECTOR_CONFIG)
        let cfg_path = std::env::var("VECTOR_CONFIG")
            .map(PathBuf::from)
            .ok()
            .or_else(|| {
                std::env::var("HOME")
                    .ok()
                    .map(|h| PathBuf::from(h).join(".config/vector-brain/config.json"))
            });
        if let Some(p) = cfg_path {
            if let Ok(text) = std::fs::read_to_string(&p) {
                if let Ok(file_cfg) = serde_json::from_str::<BrainConfig>(&text) {
                    cfg = file_cfg;
                }
            }
        }

        // 2. Environment variable overrides
        if let Ok(v) = std::env::var("VECTOR_BIND") {
            cfg.bind = v;
        }
        if let Ok(v) = std::env::var("VECTOR_DATA_DIR") {
            cfg.data_dir = PathBuf::from(v);
        }
        if let Ok(v) = std::env::var("VECTOR_FAMILIAR_URL") {
            if !v.is_empty() {
                cfg.familiar_url = Some(v);
            }
        }
        if let Ok(v) = std::env::var("VECTOR_FAMILIAR_TOKEN") {
            if !v.is_empty() {
                cfg.familiar_token = Some(v);
            }
        }
        if let Ok(v) = std::env::var("VECTOR_FAMILIAR_TOKEN_FILE") {
            if let Ok(tok) = std::fs::read_to_string(v) {
                let t = tok.trim().to_string();
                if !t.is_empty() {
                    cfg.familiar_token = Some(t);
                }
            }
        }
        if let Ok(v) = std::env::var("VECTOR_FAMILIAR_CA_CERT") {
            if !v.is_empty() {
                cfg.familiar_ca_cert = Some(PathBuf::from(v));
            }
        }
        if let Ok(v) = std::env::var("VECTOR_FAMILIAR_RESOLVE_IP") {
            if !v.is_empty() {
                cfg.familiar_resolve_ip = Some(v);
            }
        }
        if let Ok(v) = std::env::var("VECTOR_LLM_URL") {
            if !v.is_empty() {
                cfg.llm_url = Some(v);
            }
        }
        if let Ok(v) = std::env::var("VECTOR_LLM_MODEL") {
            if !v.is_empty() {
                cfg.llm_model = v;
            }
        }
        if let Ok(v) = std::env::var("VECTOR_LLM_API_KEY") {
            if !v.is_empty() {
                cfg.llm_api_key = Some(v);
            }
        }
        if let Ok(v) = std::env::var("VECTOR_VLM_URL") {
            if !v.is_empty() {
                cfg.vlm_url = Some(v);
            }
        }
        if let Ok(v) = std::env::var("VECTOR_VLM_MODEL") {
            if !v.is_empty() {
                cfg.vlm_model = v;
            }
        }
        if let Ok(v) = std::env::var("VECTOR_WHISPER_URL") {
            if !v.is_empty() {
                cfg.whisper_url = Some(v);
            }
        }
        if let Ok(v) = std::env::var("VECTOR_TTS_URL") {
            if !v.is_empty() {
                cfg.tts_url = Some(v);
            }
        }
        if let Ok(v) = std::env::var("VECTOR_TTS_VOICE") {
            if !v.is_empty() {
                cfg.tts_voice = v;
            }
        }
        if let Ok(v) = std::env::var("VECTOR_QUIET_START") {
            if let Ok(h) = v.parse() {
                cfg.quiet_start_hour = h;
            }
        }
        if let Ok(v) = std::env::var("VECTOR_QUIET_END") {
            if let Ok(h) = v.parse() {
                cfg.quiet_end_hour = h;
            }
        }
        if let Ok(v) = std::env::var("VECTOR_VLM_INTERVAL_SECS") {
            if let Ok(s) = v.parse() {
                cfg.vlm_curiosity_secs = s;
            }
        }

        // 3. CLI flag overrides (--bind, --data-dir)
        let args: Vec<String> = std::env::args().collect();
        let mut i = 1;
        while i < args.len() {
            match args[i].as_str() {
                "--bind" if i + 1 < args.len() => {
                    cfg.bind = args[i + 1].clone();
                    i += 2;
                }
                "--data-dir" if i + 1 < args.len() => {
                    cfg.data_dir = PathBuf::from(&args[i + 1]);
                    i += 2;
                }
                _ => i += 1,
            }
        }

        let _ = std::fs::create_dir_all(&cfg.data_dir);
        cfg
    }

    pub fn is_quiet_hours_now(&self) -> bool {
        if !self.quiet_enabled {
            return false;
        }
        let hour = chrono::Local::now().format("%H").to_string().parse::<u8>().unwrap_or(12);
        if self.quiet_start_hour <= self.quiet_end_hour {
            hour >= self.quiet_start_hour && hour < self.quiet_end_hour
        } else {
            hour >= self.quiet_start_hour || hour < self.quiet_end_hour
        }
    }
}
