use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// Persistent autonomous mapping schedule (e.g., periodic quiet overnight mapping patrols).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MappingSchedule {
    /// Enable scheduled periodic mapping patrols
    pub enabled: bool,
    /// Local 24h window start hour (0..=23, default 23 = 11 PM)
    pub start_hour: u8,
    /// Local 24h window end hour (0..=23, default 6 = 6 AM; start == end means all day)
    pub end_hour: u8,
    /// Minutes between scheduled mapping launches (clamped 20..=720, default 90)
    pub interval_mins: u32,
    /// Max minutes per patrol before returning to dock (clamped 2..=25, default 8)
    pub max_run_mins: u32,
    /// Minimum battery voltage while on charger to launch (default 4.00 V)
    pub min_launch_volts: f32,
    /// Keep chirps/speech silent & cruise headlight off during scheduled runs (docking light still activates)
    pub silent_night_mode: bool,
    /// End the outbound leg at the first verified clearance of the dock.
    /// This limits exploration. Return maneuvers can leave the departure lane.
    #[serde(default)]
    pub short_survey: bool,
    /// Opt in only when the temporary ID 0 is mounted. Applies at the next
    /// short launch. An unsuccessful scan stops without a blind relocation.
    #[serde(default)]
    pub short_require_tag: bool,
    /// Epoch ms when the last scheduled run was reserved, before motion
    #[serde(default)]
    pub last_run_ms: u64,
    /// Consecutive failed returns to dock; >= 2 auto-pauses schedule until robot docks again
    #[serde(default)]
    pub consecutive_dock_failures: u8,
    /// Lifetime completed scheduled mapping runs (ended back on charger)
    #[serde(default)]
    pub completed_runs: u32,
    /// Changes with every operator write, even disable + re-enable between ticks.
    /// Never accept or restore runtime evidence from disk or the wire.
    #[serde(skip)]
    pub(crate) revision: u64,
    /// Display only. The charge decision remains local to the running controller.
    #[serde(skip)]
    pub(crate) last_charge: Option<crate::power::recharge::Progress>,
    /// Live socket observations. Never read from a settings file or request.
    #[serde(skip)]
    pub(crate) station: crate::power::station::Station,
}

impl Default for MappingSchedule {
    fn default() -> Self {
        Self {
            enabled: false,
            start_hour: 23,
            end_hour: 6,
            interval_mins: 90,
            max_run_mins: 8,
            min_launch_volts: 4.00,
            silent_night_mode: true,
            short_survey: false,
            short_require_tag: false,
            last_run_ms: 0,
            consecutive_dock_failures: 0,
            completed_runs: 0,
            revision: 0,
            last_charge: None,
            station: Default::default(),
        }
    }
}

impl MappingSchedule {
    /// Both operator interfaces apply the same partial update. Counters and
    /// last launch remain controller-owned. Clamp before narrowing integers.
    pub(crate) fn update_settings(&mut self, values: &serde_json::Value) {
        self.revision = self.revision.wrapping_add(1);
        self.cancel_recharge();
        if let Some(enabled) = values["enabled"].as_bool() {
            self.enabled = enabled;
        }
        if let Some(hour) = values["start_hour"].as_u64() {
            self.start_hour = hour.min(23) as u8;
        }
        if let Some(hour) = values["end_hour"].as_u64() {
            self.end_hour = hour.min(23) as u8;
        }
        if let Some(minutes) = values["interval_mins"].as_u64() {
            self.interval_mins = minutes.min(u32::MAX as u64) as u32;
        }
        if let Some(minutes) = values["max_run_mins"].as_u64() {
            self.max_run_mins = minutes.min(u32::MAX as u64) as u32;
        }
        if let Some(volts) = values["min_launch_volts"].as_f64() {
            self.min_launch_volts = volts.clamp(3.85, 4.20) as f32;
        }
        if let Some(silent) = values["silent_night_mode"].as_bool() {
            self.silent_night_mode = silent;
        }
        if let Some(short) = values["short_survey"].as_bool() {
            self.short_survey = short;
        }
        if let Some(required) = values["short_require_tag"].as_bool() {
            self.short_require_tag = required;
        }
        if values["reset_failures"].as_bool() == Some(true) {
            self.consecutive_dock_failures = 0;
        }
        self.sanitize();
    }

    pub fn sanitize(&mut self) {
        self.start_hour = self.start_hour.min(23);
        self.end_hour = self.end_hour.min(23);
        self.interval_mins = self.interval_mins.clamp(20, 720);
        self.max_run_mins = self.max_run_mins.clamp(2, 25);
        self.min_launch_volts = if self.min_launch_volts.is_finite() {
            self.min_launch_volts.clamp(3.85, 4.20)
        } else {
            4.00
        };
    }

    pub fn load(path: &Path) -> Self {
        if let Ok(text) = std::fs::read_to_string(path) {
            if let Ok(mut s) = serde_json::from_str::<Self>(&text) {
                s.sanitize();
                return s;
            }
        }
        Self::default()
    }

    pub fn save_atomic(&self, path: &Path) -> std::io::Result<()> {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)?;
        }
        let tmp = path.with_extension("json.tmp");
        let mut out = std::fs::File::create(&tmp)?;
        serde_json::to_writer_pretty(&mut out, self)?;
        out.sync_all()?;
        std::fs::rename(tmp, path)
    }

    pub fn is_in_window_hour(&self, hour: u8) -> bool {
        if self.start_hour == self.end_hour {
            return true;
        }
        if self.start_hour < self.end_hour {
            hour >= self.start_hour && hour < self.end_hour
        } else {
            hour >= self.start_hour || hour < self.end_hour
        }
    }

    pub fn due_to_launch(
        &self,
        now_ms: u64,
        local_hour: u8,
        on_charger: bool,
        battery_volts: f32,
    ) -> bool {
        let interval_ms = (self.interval_mins as u64) * 60_000;
        self.eligible(local_hour, on_charger, battery_volts)
            && (self.last_run_ms == 0 || now_ms.saturating_sub(self.last_run_ms) >= interval_ms)
    }

    pub(crate) fn eligible(&self, hour: u8, powered: bool, volts: f32) -> bool {
        self.enabled && self.consecutive_dock_failures < 2
            && powered && volts.is_finite() && volts >= self.min_launch_volts
            && self.is_in_window_hour(hour)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct HomeRoomProfile {
    pub name: String,
    #[serde(default)]
    pub hints: Option<String>,
    #[serde(default)]
    pub neighbors: Vec<String>,
}

/// Optional private household floorplan & semantic grounding loaded from
/// `<VECTOR_DATA_DIR>/home_profile.json` at runtime (never committed to public git).
/// Gives Vector's VLM curiosity loop and Familiar chat exact room names, hazards, and household context.
#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct HomeProfile {
    #[serde(default)]
    pub rooms: Vec<HomeRoomProfile>,
    #[serde(default)]
    pub hazards: Vec<String>,
    #[serde(default)]
    pub household_notes: Vec<String>,
    #[serde(default)]
    pub dock_description: Option<String>,
}

impl HomeProfile {
    pub fn load(path: &Path) -> Self {
        if let Ok(text) = std::fs::read_to_string(path) {
            if let Ok(p) = serde_json::from_str::<Self>(&text) {
                return p;
            }
        }
        Self::default()
    }

    pub fn is_empty(&self) -> bool {
        self.rooms.is_empty()
            && self.hazards.is_empty()
            && self.household_notes.is_empty()
            && self.dock_description.is_none()
    }

    /// Compact room-vocabulary & landmark hint appended to the VLM curiosity system prompt.
    pub fn vlm_prompt_hint(&self) -> String {
        if self.is_empty() {
            return String::new();
        }
        let mut parts = Vec::new();
        if !self.rooms.is_empty() {
            let names: Vec<String> = self
                .rooms
                .iter()
                .map(|r| match &r.hints {
                    Some(h) if !h.trim().is_empty() => format!("{} ({})", r.name, h.trim()),
                    _ => r.name.clone(),
                })
                .collect();
            parts.push(format!(
                "Known rooms in this home (prefer these exact room names when recognizable): {}.",
                names.join("; ")
            ));
        }
        if let Some(ref dock) = self.dock_description {
            if !dock.trim().is_empty() {
                parts.push(format!("Charger location: {}.", dock.trim()));
            }
        }
        if !self.household_notes.is_empty() {
            parts.push(format!(
                "Household notes: {}.",
                self.household_notes.join("; ")
            ));
        }
        parts.join(" ")
    }

    /// Compact floor topology & household context for Familiar / LLM prompts.
    pub fn familiar_context(&self) -> String {
        if self.is_empty() {
            return String::new();
        }
        let mut parts = Vec::new();
        if !self.rooms.is_empty() {
            let topo: Vec<String> = self
                .rooms
                .iter()
                .map(|r| {
                    if r.neighbors.is_empty() {
                        r.name.clone()
                    } else {
                        format!("{} (connects to {})", r.name, r.neighbors.join(", "))
                    }
                })
                .collect();
            parts.push(format!("Home floorplan: {}.", topo.join("; ")));
        }
        if !self.hazards.is_empty() {
            parts.push(format!("Known hazards: {}.", self.hazards.join("; ")));
        }
        if !self.household_notes.is_empty() {
            parts.push(format!("Household: {}.", self.household_notes.join("; ")));
        }
        parts.join(" ")
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct DockStats {
    pub attempts: u32,
    pub successes: u32,
    pub last_stage: String,
    pub last_result: String,
    pub last_duration_ms: u64,
    pub active_run_scheduled: bool,
}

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
    /// Effect applied to synthesized speech: "robot" (default) or "none"
    #[serde(default = "default_voice_effect")]
    pub voice_effect: String,
    /// Short frame put in front of every conversational turn so the assistant answers as the robot
    #[serde(default = "default_robot_frame")]
    pub robot_frame: String,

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
            voice_effect: default_voice_effect(),
            robot_frame: default_robot_frame(),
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
        if let Ok(v) = std::env::var("VECTOR_VOICE_EFFECT") {
            if !v.is_empty() {
                cfg.voice_effect = v;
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn operator_edits_invalidate_runtime_evidence_and_preserve_controller_fields() {
        let mut s = MappingSchedule {
            completed_runs: 3,
            last_run_ms: 44,
            ..Default::default()
        };
        s.update_settings(&serde_json::json!({
            "short_survey":true,"start_hour":256,"interval_mins":4294967301u64,
            "last_run_ms":0,"completed_runs":2000,"revision":10
        }));
        assert_eq!((s.start_hour, s.interval_mins, s.revision), (23, 720, 1));
        assert_eq!((s.last_run_ms, s.completed_runs), (44, 3));
        assert!(s.short_survey && !s.enabled);
        s.update_settings(&serde_json::json!({"enabled":true}));
        assert!(s.short_survey && s.enabled);
        assert!(!s.due_to_launch(100_000_000, 0, true, f32::NAN));
        assert_eq!(s.revision, 2);
        let disk = serde_json::to_value(s).unwrap();
        assert!(disk.get("revision").is_none());
        let restored: MappingSchedule = serde_json::from_value(disk).unwrap();
        assert_eq!(restored.revision, 0);
    }

    #[test]
    fn old_schedules_load_without_short_surveys_and_new_ones_preserve_launch_limits() {
        let mut value = serde_json::to_value(MappingSchedule::default()).unwrap();
        value.as_object_mut().unwrap().remove("short_survey");
        value.as_object_mut().unwrap().remove("short_require_tag");
        let mut s: MappingSchedule = serde_json::from_value(value).unwrap();
        assert!(!s.short_survey && !s.short_require_tag && !s.enabled);
        s.update_settings(&serde_json::json!({"short_require_tag":true}));
        s.update_settings(&serde_json::json!({"short_require_tag":"false"}));
        assert!(s.short_require_tag && !s.short_survey && !s.enabled);
        s.short_survey = true;
        s.interval_mins = 1;
        s.sanitize();
        let s: MappingSchedule = serde_json::from_value(serde_json::to_value(s).unwrap()).unwrap();
        assert!(s.short_survey && s.short_require_tag && !s.enabled);
        assert_eq!(s.interval_mins, 20);
        assert!(!s.due_to_launch(10_000_000, 0, true, 4.08));
    }

    #[test]
    fn mapping_schedule_window_interval_and_circuit_breaker() {
        let mut s = MappingSchedule::default();
        s.enabled = true;
        s.start_hour = 23;
        s.end_hour = 6;
        s.interval_mins = 90;
        s.min_launch_volts = 4.00;

        // Inside overnight window, on charger, full battery -> launches
        assert!(s.due_to_launch(10_000_000, 23, true, 4.10));
        assert!(s.due_to_launch(10_000_000, 2, true, 4.05));
        // Outside window (noon) -> blocked
        assert!(!s.due_to_launch(10_000_000, 12, true, 4.15));
        // Not charged enough or off charger -> blocked
        assert!(!s.due_to_launch(10_000_000, 1, true, 3.85));
        assert!(!s.due_to_launch(10_000_000, 1, false, 4.15));

        // Respects interval after last run
        s.last_run_ms = 10_000_000;
        assert!(!s.due_to_launch(10_000_000 + 45 * 60_000, 1, true, 4.12));
        assert!(s.due_to_launch(10_000_000 + 91 * 60_000, 1, true, 4.12));

        // Consecutive dock failures >= 2 trips circuit breaker
        s.consecutive_dock_failures = 2;
        assert!(!s.due_to_launch(10_000_000 + 180 * 60_000, 1, true, 4.15));
    }

    #[test]
    fn home_profile_loads_and_builds_prompt_hints() {
        let missing = HomeProfile::load(Path::new("/nonexistent/home_profile.json"));
        assert!(missing.is_empty());
        assert!(missing.vlm_prompt_hint().is_empty());
        assert!(missing.familiar_context().is_empty());

        let profile: HomeProfile = serde_json::from_str(
            r#"{
                "rooms": [
                    {"name": "Studio", "hints": "desk and window", "neighbors": ["Hallway"]},
                    {"name": "Hallway", "neighbors": ["Studio"]}
                ],
                "hazards": ["Stairs at end of Hallway"],
                "household_notes": ["Milo is the family cat"],
                "dock_description": "Narrow alcove by the bookshelf"
            }"#,
        )
        .unwrap();
        assert!(!profile.is_empty());
        let vlm = profile.vlm_prompt_hint();
        assert!(vlm.contains("Studio (desk and window)"));
        assert!(vlm.contains("Milo is the family cat"));
        let fam = profile.familiar_context();
        assert!(fam.contains("Studio (connects to Hallway)"));
        assert!(fam.contains("Stairs at end of Hallway"));
    }
}

fn default_voice_effect() -> String {
    "robot".to_string()
}

fn default_robot_frame() -> String {
    "You are answering out loud as Vector, a small friendly home robot with wheels, a camera and \
a little face screen. Often a child is talking to you. Answer in one or two short, warm spoken \
sentences, no lists. You can go home to your charger, explore, scan the room, go to a place you \
know, and look at things people show you and say what you see. You cannot follow people or pick things up yet: say so kindly and \
offer something you can do."
        .to_string()
}
