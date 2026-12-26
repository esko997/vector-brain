use crate::config::BrainConfig;
use crate::familiar::AiBridge;
use crate::map::SpatialMap;
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Instant, SystemTime, UNIX_EPOCH};
use tokio::sync::{broadcast, mpsc, RwLock};
use vector_proto::{
    frame_tag, BodyCommand, ChirpPreset, Emotion, FaceState, FlashlightMode, TelemetryFrame,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AutonomyMode {
    Idle,
    QuietSleep,
    Charging,
    CuriousRoam,
    Scan360,
    ReturningHome,
    VisualDocking,
    Navigating,
    Listening,
    Thinking,
    Speaking,
    Alerting,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum FlashlightPolicy {
    #[default]
    Auto,
    Off,
    Visor,
    FullWhite,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LogEntry {
    pub ts_ms: u64,
    pub kind: String,
    pub message: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct VisionOverlay {
    pub charger_detected: bool,
    pub charger_cx_norm: f32,
    pub charger_size_norm: f32,
    pub charger_source: String,
    pub detected_tags: Vec<DetectedTagUi>,
    pub visual_reloc_kf: Option<u32>,
    pub visual_reloc_score: f32,
    pub last_vlm_caption: Option<String>,
    pub last_vlm_room: Option<String>,
    pub last_vlm_objects: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DetectedTagUi {
    pub id: u16,
    pub cx_norm: f32,
    pub cy_norm: f32,
    pub dist_mm: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RobotInfo {
    pub connected: bool,
    pub esn: String,
    pub hw_version: u32,
    pub os_version: String,
    pub lcd_width: u16,
    pub lcd_height: u16,
}

impl Default for RobotInfo {
    fn default() -> Self {
        Self {
            connected: false,
            esn: String::new(),
            hw_version: 0,
            os_version: String::new(),
            lcd_width: 160,
            lcd_height: 80,
        }
    }
}

pub struct BrainState {
    pub cfg: RwLock<BrainConfig>,
    pub ai: AiBridge,
    pub robot: RwLock<RobotInfo>,
    pub telemetry: RwLock<TelemetryFrame>,
    pub latest_jpeg: RwLock<(u64, Vec<u8>)>,
    pub mode: RwLock<AutonomyMode>,
    pub flashlight_policy: RwLock<FlashlightPolicy>,
    pub nav_waypoints: RwLock<VecDeque<(f32, f32)>>,
    pub map: RwLock<SpatialMap>,
    pub map_revision: AtomicU64,
    pub vision: RwLock<VisionOverlay>,
    pub logs: RwLock<VecDeque<LogEntry>>,
    pub speaking_mute_until: RwLock<Instant>,
    pub touch_listen_tx: mpsc::Sender<()>,
    pub mic_tx: mpsc::Sender<Vec<i16>>,
    pub body_tx: RwLock<Option<mpsc::Sender<Vec<u8>>>>,
    pub cockpit_tx: broadcast::Sender<String>,
}

impl BrainState {
    pub fn new(
        cfg: BrainConfig,
        ai: AiBridge,
        mic_tx: mpsc::Sender<Vec<i16>>,
        touch_listen_tx: mpsc::Sender<()>,
    ) -> Arc<Self> {
        let map_path = cfg.data_dir.join("spatial_map.json");
        let map = SpatialMap::load(&map_path);
        let (cockpit_tx, _) = broadcast::channel(64);
        Arc::new(Self {
            cfg: RwLock::new(cfg),
            ai,
            robot: RwLock::new(RobotInfo::default()),
            telemetry: RwLock::new(TelemetryFrame::default()),
            latest_jpeg: RwLock::new((0, Vec::new())),
            mode: RwLock::new(AutonomyMode::Idle),
            flashlight_policy: RwLock::new(FlashlightPolicy::Auto),
            nav_waypoints: RwLock::new(VecDeque::new()),
            map: RwLock::new(map),
            map_revision: AtomicU64::new(1),
            vision: RwLock::new(VisionOverlay::default()),
            logs: RwLock::new(VecDeque::with_capacity(120)),
            speaking_mute_until: RwLock::new(Instant::now()),
            touch_listen_tx,
            mic_tx,
            body_tx: RwLock::new(None),
            cockpit_tx,
        })
    }

    pub async fn log(&self, kind: &str, msg: impl Into<String>) {
        let entry = LogEntry {
            ts_ms: now_ms(),
            kind: kind.to_string(),
            message: msg.into(),
        };
        tracing::info!("[{}] {}", entry.kind, entry.message);
        let mut logs = self.logs.write().await;
        if logs.len() >= 100 {
            logs.pop_front();
        }
        logs.push_back(entry.clone());
        let _ = self.cockpit_tx.send(
            serde_json::json!({"type": "log", "entry": entry}).to_string(),
        );
    }

    pub async fn send_body_cmd(&self, cmd: BodyCommand) -> bool {
        let Some(tx) = self.body_tx.read().await.clone() else {
            return false;
        };
        let Ok(json) = serde_json::to_vec(&cmd) else {
            return false;
        };
        let mut frame = Vec::with_capacity(1 + json.len());
        frame.push(frame_tag::BODY_CMD_JSON);
        frame.extend_from_slice(&json);
        tx.try_send(frame).is_ok()
    }

    pub async fn send_speaker_pcm32k(&self, pcm: &[i16]) -> bool {
        let Some(tx) = self.body_tx.read().await.clone() else {
            return false;
        };
        // Set echo suppression window so Vector doesn't wake itself from its own voice
        let dur_ms = ((pcm.len() as u64) * 1000 / 32000) + 450;
        *self.speaking_mute_until.write().await =
            Instant::now() + std::time::Duration::from_millis(dur_ms);

        // Stream in 2048-sample (64 ms) binary WebSocket frames for low time-to-first-audio
        for chunk in pcm.chunks(2048) {
            let mut frame = Vec::with_capacity(1 + chunk.len() * 2);
            frame.push(frame_tag::SPEAKER_PCM_32K);
            for &s in chunk {
                frame.extend_from_slice(&s.to_le_bytes());
            }
            if tx.send(frame).await.is_err() {
                return false;
            }
        }
        true
    }

    pub async fn set_face(&self, emotion: Emotion, caption: Option<String>, gaze: (f32, f32)) {
        self.send_body_cmd(BodyCommand::SetFace(FaceState {
            emotion,
            gaze_x: gaze.0,
            gaze_y: gaze.1,
            accent_rgb: None,
            overlay_text: caption,
            brightness: None,
        }))
        .await;
    }

    pub async fn play_chirp(&self, preset: ChirpPreset) {
        if self.cfg.read().await.is_quiet_hours_now() {
            return;
        }
        self.send_body_cmd(BodyCommand::PlayChirp { preset }).await;
    }

    pub async fn set_mode(&self, new_mode: AutonomyMode) {
        *self.mode.write().await = new_mode;
        let _ = self
            .cockpit_tx
            .send(serde_json::json!({"type": "mode", "mode": new_mode}).to_string());
    }

    pub async fn set_flashlight_policy(&self, policy: FlashlightPolicy) {
        *self.flashlight_policy.write().await = policy;
        let immediate = match policy {
            FlashlightPolicy::Off => Some(FlashlightMode::Off),
            FlashlightPolicy::Visor => Some(FlashlightMode::Visor),
            FlashlightPolicy::FullWhite => Some(FlashlightMode::FullWhite),
            FlashlightPolicy::Auto => None,
        };
        if let Some(m) = immediate {
            self.send_body_cmd(BodyCommand::SetFlashlight { mode: m })
                .await;
        }
        let _ = self
            .cockpit_tx
            .send(serde_json::json!({"type": "flashlight", "policy": policy}).to_string());
    }

    pub fn broadcast_quiet(&self, enabled: bool, quiet_now: bool) {
        let _ = self.cockpit_tx.send(
            serde_json::json!({
                "type": "quiet",
                "quiet_enabled": enabled,
                "quiet_now": quiet_now
            })
            .to_string(),
        );
    }

    pub fn current_map_revision(&self) -> u64 {
        self.map_revision.load(Ordering::Relaxed)
    }

    pub fn bump_map_revision(&self) -> u64 {
        let rev = self.map_revision.fetch_add(1, Ordering::Relaxed) + 1;
        let _ = self
            .cockpit_tx
            .send(serde_json::json!({"type": "map_updated", "revision": rev}).to_string());
        rev
    }

    /// Speak text aloud on Vector via Familiar/Kokoro TTS with synchronized Speaking eyes.
    pub async fn speak_text(&self, text: &str, emotion: Emotion) {
        let quiet = self.cfg.read().await.is_quiet_hours_now();
        self.set_mode(AutonomyMode::Speaking).await;
        let short_cap: String = text.chars().take(24).collect();
        self.set_face(emotion, Some(short_cap), (0.0, 0.0)).await;
        self.send_body_cmd(BodyCommand::SetLeds {
            front: [0, 220, 200],
            middle: [0, 140, 220],
            back: [0, 60, 140],
        })
        .await;

        if !quiet {
            let chunks = split_tts_chunks(text);
            let mut total_audio_ms = 0u64;
            let mut next_fut = if chunks.len() > 1 {
                let ai = self.ai.clone();
                let s1 = chunks[1].clone();
                Some(tokio::spawn(async move { ai.speak_to_pcm32k(&s1).await }))
            } else {
                None
            };

            // Synthesize & immediately stream opening sentence while next sentence synthesizes in parallel!
            match self.ai.speak_to_pcm32k(&chunks[0]).await {
                Ok(pcm) if !pcm.is_empty() => {
                    total_audio_ms += (pcm.len() as u64) * 1000 / 32000;
                    self.send_speaker_pcm32k(&pcm).await;
                    if let Some(handle) = next_fut.take() {
                        if let Ok(Ok(pcm2)) = handle.await {
                            if !pcm2.is_empty() {
                                total_audio_ms += (pcm2.len() as u64) * 1000 / 32000;
                                self.send_speaker_pcm32k(&pcm2).await;
                            }
                        }
                    }
                    // Remaining sentences if any
                    for extra in chunks.iter().skip(2) {
                        if let Ok(pcm_x) = self.ai.speak_to_pcm32k(extra).await {
                            if !pcm_x.is_empty() {
                                total_audio_ms += (pcm_x.len() as u64) * 1000 / 32000;
                                self.send_speaker_pcm32k(&pcm_x).await;
                            }
                        }
                    }
                    let wait_ms = total_audio_ms.min(18_000);
                    tokio::time::sleep(std::time::Duration::from_millis(wait_ms + 150)).await;
                }
                Ok(_) => {}
                Err(e) => {
                    self.log("tts", format!("TTS unavailable ({}); chirping instead", e))
                        .await;
                    self.play_chirp(ChirpPreset::Happy).await;
                    tokio::time::sleep(std::time::Duration::from_millis(900)).await;
                }
            }
        } else {
            self.log("quiet", format!("Quiet hours active — caption only: {}", text))
                .await;
            tokio::time::sleep(std::time::Duration::from_millis(1800)).await;
        }

        self.set_face(Emotion::Neutral, None, (0.0, 0.0)).await;
        self.set_mode(AutonomyMode::Idle).await;
    }

    pub async fn save_map(&self) {
        let path = self.cfg.read().await.data_dir.join("spatial_map.json");
        self.map.read().await.save(&path);
        self.bump_map_revision();
    }
}

pub fn now_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis() as u64
}

/// Split longer replies on sentence boundaries so opening audio starts playing ASAP while the rest synthesizes.
pub fn split_tts_chunks(text: &str) -> Vec<String> {
    let trimmed = text.trim();
    if trimmed.len() <= 90 {
        return vec![trimmed.to_string()];
    }
    let mut out = Vec::new();
    let mut cur = String::new();
    for ch in trimmed.chars() {
        cur.push(ch);
        if matches!(ch, '.' | '!' | '?') && cur.trim().len() >= 18 {
            out.push(cur.trim().to_string());
            cur.clear();
        }
    }
    if !cur.trim().is_empty() {
        out.push(cur.trim().to_string());
    }
    if out.is_empty() {
        vec![trimmed.to_string()]
    } else {
        out
    }
}
