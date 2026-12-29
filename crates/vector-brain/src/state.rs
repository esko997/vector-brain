use crate::config::{BrainConfig, DockStats, MappingSchedule};
use crate::familiar::AiBridge;
use crate::map::SpatialMap;
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use tokio::sync::{broadcast, mpsc, Mutex, Notify, RwLock};
use vector_proto::{
    frame_tag, BodyCommand, ChirpPreset, Emotion, FaceState, FlashlightMode, Screen,
    TelemetryFrame,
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
    FollowingRoute,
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

/// Indicates which measurements may be presented as current on this body.
/// A moving robot can emit new telemetry with a held voltage for a whole trip.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum BatteryReading {
    #[default]
    Unknown,
    Held,
    Charging,
    FullFloat,
    External,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum BatteryWarning {
    Low,
    Shutdown,
    Overheat,
    ChargerOverheat,
    Short,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BatteryStatus {
    pub volts: f32,
    /// Voltage-derived estimate for compatibility. See reading before display.
    pub percent: u8,
    /// "full" | "charging" | "low" | "critical" | "unknown"
    pub state: String,
    /// Legacy projection from the same voltage. Never a live countdown.
    pub est_runtime_mins: u16,
    pub on_charger: bool,
    pub return_volts: f32,
    #[serde(default)]
    pub reading: BatteryReading,
    #[serde(default)]
    pub warning: Option<BatteryWarning>,
}

/// Legacy voltage-only estimate. A voltage cannot identify a disconnected
/// float rail on its own. Prefer battery_status for real telemetry.
pub fn estimate_battery_status(volts: f32, on_charger: bool, return_volts: f32) -> BatteryStatus {
    let t = TelemetryFrame {
        battery_volts: volts,
        on_charger,
        ..Default::default()
    };
    battery_status(&t, return_volts, true)
}

pub fn battery_status(t: &TelemetryFrame, return_volts: f32, connected: bool) -> BatteryStatus {
    let volts = t.battery_volts;
    let on_charger = t.on_charger;
    let (reading, warning) = crate::power::reading(t, connected);
    let syscon_full_float = reading == BatteryReading::FullFloat;
    let eff_v = if on_charger { volts - 0.10 } else { volts };
    const CURVE: [(f32, f32); 8] = [
        (3.50, 0.0),
        (3.62, 10.0),
        (3.68, 20.0),
        (3.73, 35.0),
        (3.80, 50.0),
        (3.89, 70.0),
        (3.98, 85.0),
        (4.12, 100.0),
    ];
    let pct_f = if syscon_full_float {
        100.0
    } else if volts < 2.0 {
        0.0
    } else if eff_v <= CURVE[0].0 {
        0.0
    } else if eff_v >= CURVE[CURVE.len() - 1].0 {
        100.0
    } else {
        let mut p = 0.0;
        for w in CURVE.windows(2) {
            let (v0, p0) = w[0];
            let (v1, p1) = w[1];
            if eff_v >= v0 && eff_v <= v1 {
                let t = (eff_v - v0) / (v1 - v0);
                p = p0 + t * (p1 - p0);
                break;
            }
        }
        p
    };
    let percent = pct_f.round().clamp(0.0, 100.0) as u8;
    let state = if let Some(w) = warning {
        if w == BatteryWarning::Low { "low" } else { "critical" }
    } else if matches!(reading, BatteryReading::Unknown | BatteryReading::External) {
        "unknown"
    } else if syscon_full_float {
        "full"
    } else if reading == BatteryReading::Charging {
        "charging"
    } else if (volts > 2.0 && volts <= return_volts - 0.06) || percent <= 12 {
        "critical"
    } else if (volts > 2.0 && volts <= return_volts) || percent <= 25 {
        "low"
    } else {
        "unknown"
    };
    let est_runtime_mins = ((percent as f32) * 0.40).round() as u16;
    BatteryStatus {
        volts,
        percent,
        state: state.to_string(),
        reading,
        warning,
        est_runtime_mins,
        on_charger,
        return_volts,
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LogEntry {
    pub ts_ms: u64,
    pub kind: String,
    pub message: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct VisionOverlay {
    // Correlate the overlay with the camera frame, including reused frames.
    #[serde(default)]
    pub frame_seq: u64,
    /// Pitch used for this image's pose fit. A new body sample can arrive
    /// while the image is decoding or being reused by the controller.
    #[serde(default)]
    pub frame_pitch_rad: Option<f32>,
    #[serde(default)]
    pub tray: Option<crate::tray_stripe::StripeEstimate>,
    #[serde(default)]
    pub frame_ms: u64,
    pub charger_detected: bool,
    pub charger_cx_norm: f32,
    pub charger_size_norm: f32,
    #[serde(default)]
    pub charger_dist_mm: f32,
    pub charger_source: String,
    #[serde(default)]
    pub charger_pose_3d: Option<crate::charger_pose::ChargerPose3D>,
    #[serde(default)]
    pub charger_glimpse: bool,
    #[serde(default)]
    pub visual_slip: bool,
    #[serde(default)]
    pub center_floor_blocked_mm: Option<f32>,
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
    #[serde(default)]
    pub bit_errors: u32,
    #[serde(default)]
    pub contrast_recovered: bool,
    #[serde(default)]
    pub exposures: u8,
    /// ID 0 and the factory plate were independently localized together.
    #[serde(default)]
    pub paired: bool,
    /// Image fractions, TL, TR, BR, BL, independent of the cockpit size.
    #[serde(default)]
    pub quad: Option<[(f32, f32); 4]>,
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

/// Max queued control frames per body connection before the oldest non-stop command is dropped.
pub const BODY_CTRL_QUEUE_CAP: usize = 64;
/// Extra echo-suppression time after the last queued speaker audio should have finished playing.
pub const SPEAKING_MUTE_TAIL: Duration = Duration::from_millis(450);
/// Echo-suppression window covering one body-synthesised chirp.
pub const CHIRP_MUTE: Duration = Duration::from_millis(700);

/// Priority queue for Brain -> Body control frames. The body-socket writer drains it before any
/// speaker PCM, and stop commands are never dropped: when full, the oldest non-stop frame goes.
pub struct ControlQueue {
    inner: std::sync::Mutex<VecDeque<(bool, Vec<u8>)>>,
    notify: Notify,
}

impl ControlQueue {
    pub fn new() -> Self {
        Self {
            inner: std::sync::Mutex::new(VecDeque::with_capacity(BODY_CTRL_QUEUE_CAP)),
            notify: Notify::new(),
        }
    }

    /// Queue a frame. `critical` marks stop / zero-motor commands. Returns false only when a
    /// non-critical frame had to be rejected because the queue is full of stop commands.
    pub fn push(&self, frame: Vec<u8>, critical: bool) -> bool {
        {
            let mut q = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            if q.len() >= BODY_CTRL_QUEUE_CAP {
                if let Some(pos) = q.iter().position(|(crit, _)| !*crit) {
                    q.remove(pos);
                } else if critical {
                    // Queue holds nothing but stops: the newest stop supersedes the oldest one
                    q.pop_front();
                } else {
                    return false;
                }
            }
            q.push_back((critical, frame));
        }
        self.notify.notify_one();
        true
    }

    pub fn try_pop(&self) -> Option<Vec<u8>> {
        self.inner
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .pop_front()
            .map(|(_, frame)| frame)
    }

    /// Wait for the next control frame (cancel-safe: nothing is dequeued until it is returned).
    pub async fn recv(&self) -> Vec<u8> {
        loop {
            if let Some(frame) = self.try_pop() {
                return frame;
            }
            self.notify.notified().await;
        }
    }

    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.inner.lock().unwrap_or_else(|e| e.into_inner()).len()
    }
}

impl Default for ControlQueue {
    fn default() -> Self {
        Self::new()
    }
}

/// Handle to the currently connected body socket.
#[derive(Clone)]
pub struct BodyLink {
    /// Connection generation id; cleanup only clears state that still belongs to its own generation
    pub generation: u64,
    /// Speaker PCM frames tagged with the speech epoch they were queued under
    pub pcm_tx: mpsc::Sender<(u64, Vec<u8>)>,
    /// Priority control-command queue (drained before PCM)
    pub ctrl: Arc<ControlQueue>,
}

pub struct BrainState {
    pub cfg: RwLock<BrainConfig>,
    pub ai: AiBridge,
    pub robot: RwLock<RobotInfo>,
    pub telemetry: RwLock<TelemetryFrame>,
    // Read and written under the telemetry lock. The active socket may
    // already be a newer generation than the packet used for a decision.
    telemetry_link: AtomicU64,
    pub latest_jpeg: RwLock<(u64, Vec<u8>, Instant)>,
    pub(crate) capture_history: RwLock<crate::vision::CaptureHistory>,
    pub mode: RwLock<AutonomyMode>,
    pub flashlight_policy: RwLock<FlashlightPolicy>,
    pub schedule: RwLock<MappingSchedule>,
    schedule_save: Mutex<()>,
    pub(crate) schedule_save_failed: AtomicBool,
    pub dock_stats: RwLock<DockStats>,
    pub(crate) dock_trace: crate::dock_trace::Trace,
    pub nav_waypoints: RwLock<VecDeque<(f32, f32)>>,
    pub map: RwLock<SpatialMap>,
    pub(crate) journal: crate::journal::Journal,
    pub map_revision: AtomicU64,
    pub vision: RwLock<VisionOverlay>,
    pub logs: RwLock<VecDeque<LogEntry>>,
    pub speaking_mute_until: RwLock<Instant>,
    pub touch_listen_tx: mpsc::Sender<()>,
    pub mic_tx: mpsc::Sender<Vec<i16>>,
    pub body_tx: RwLock<Option<BodyLink>>,
    /// Monotonic id handed to each body WebSocket connection
    pub body_generation: AtomicU64,
    /// Bumped whenever queued speech must be discarded (EmergencyStop / ClearAudio)
    pub speech_epoch: AtomicU64,
    /// Serialises TTS playback so concurrent speak calls never interleave PCM frames
    pub speech_lock: Mutex<()>,
    /// Serialises whole conversational turns (/api/ask vs voice turns)
    pub turn_lock: Mutex<()>,
    /// Autonomy mode interrupted by a Listening/Thinking turn, restored when the turn ends
    pub resume_mode: RwLock<Option<AutonomyMode>>,
    /// Serialises map snapshots so an older save can never overwrite a newer one
    map_save_lock: Arc<Mutex<()>>,
    pub(crate) map_save_failed: AtomicBool,
    pub cockpit_tx: broadcast::Sender<String>,
    /// The last face any caller asked for and the screen held over it
    face: std::sync::Mutex<FaceDirector>,
    /// Walkie-talkie call session state
    pub call: crate::call::CallManager,
}

/// Keeps a requested screen up while the autonomy loop goes on choosing
/// expressions underneath, then gives the face back.
#[derive(Default)]
struct FaceDirector {
    last: Option<FaceState>,
    held: Option<HeldScreen>,
    serial: u64,
}

struct HeldScreen {
    screen: Screen,
    emotion: Option<Emotion>,
    until: Instant,
    serial: u64,
}

/// Longest caption the 5x7 font can show under the eyes (five lines of 26).
pub const CAPTION_MAX: usize = 130;
const NAME_MAX: usize = 14;

/// Reduce text to what the robot's font can draw.
pub fn screen_text(text: &str, max: usize) -> String {
    let mut out = String::with_capacity(max);
    let mut gap = false;
    for ch in text.chars() {
        let ch = match ch {
            '\u{2018}' | '\u{2019}' => '\'',
            c if c.is_ascii_alphanumeric() => c.to_ascii_uppercase(),
            '.' | ',' | ':' | '-' | '%' | '!' | '?' | '/' | '\'' | '>' => ch,
            _ => ' ',
        };
        if ch == ' ' {
            gap = !out.is_empty();
            continue;
        }
        if gap {
            out.push(' ');
            gap = false;
        }
        out.push(ch);
        if out.len() >= max {
            break;
        }
    }
    out.truncate(max);
    out
}

fn tidy_screen(screen: Screen) -> Screen {
    match screen {
        Screen::Caption { text } => Screen::Caption { text: screen_text(&text, CAPTION_MAX) },
        Screen::Cat { name } => Screen::Cat { name: screen_text(&name, NAME_MAX) },
        Screen::Ringing { name } => Screen::Ringing { name: screen_text(&name, NAME_MAX) },
        Screen::InCall { name, seconds } => Screen::InCall { name: screen_text(&name, NAME_MAX), seconds },
        other => other,
    }
}

/// Level for the corner icon. Shown while the pack takes charge, when the
/// reading is a real measurement, and hidden at float and off the dock,
/// where the reported voltage does not track the pack.
pub fn battery_icon(t: &TelemetryFrame) -> Option<u8> {
    let charging = t.on_charger && t.battery_flags & 0x7 == 0x3;
    (charging && t.battery_volts.is_finite())
        .then(|| (((t.battery_volts - 3.6) / (4.15 - 3.6)).clamp(0.0, 1.0) * 100.0).round() as u8)
}

/// Decide what the robot draws for a requested face.
fn compose_face(
    mut face: FaceState,
    held: Option<(&Screen, Option<Emotion>)>,
    quiet: bool,
    battery_pct: Option<u8>,
) -> FaceState {
    face.battery_pct = battery_pct;
    face.screen = match (held, face.screen.take()) {
        (Some((screen, emotion)), _) => {
            if let Some(emotion) = emotion {
                face.emotion = emotion;
            }
            face.overlay_text = None;
            Some(screen.clone())
        }
        (None, Some(screen)) => Some(tidy_screen(screen)),
        (None, None) if face.emotion == Emotion::Docking => Some(Screen::GoingHome),
        (None, None) if face.emotion == Emotion::Sleepy && quiet => Some(Screen::Night),
        (None, None) => None,
    };
    face
}

impl BrainState {
    async fn direct_face(&self, face: FaceState) -> FaceState {
        let quiet = self.cfg.read().await.is_quiet_hours_now();
        let battery = battery_icon(&*self.telemetry.read().await);
        let mut director = self.face.lock().unwrap();
        director.last = Some(face.clone());
        if director.held.as_ref().is_some_and(|h| Instant::now() >= h.until) {
            director.held = None;
        }
        let held = director.held.as_ref().map(|h| (&h.screen, h.emotion));
        compose_face(face, held, quiet, battery)
    }

    /// Hold `screen` over the face for `hold`, whatever expression the
    /// autonomy loop picks meanwhile. A later call replaces it.
    pub async fn show_screen(self: &Arc<Self>, screen: Screen, emotion: Option<Emotion>, hold: Duration) {
        let (serial, last) = {
            let mut director = self.face.lock().unwrap();
            director.serial += 1;
            let serial = director.serial;
            director.held = Some(HeldScreen {
                screen: tidy_screen(screen),
                emotion,
                until: Instant::now() + hold,
                serial,
            });
            (serial, director.last.clone().unwrap_or_default())
        };
        self.send_body_cmd(BodyCommand::SetFace(last)).await;
        let state = Arc::clone(self);
        tokio::spawn(async move {
            tokio::time::sleep(hold).await;
            state.release_screen(Some(serial)).await;
        });
    }

    /// Give the face back. With a serial, only if that screen is still up.
    pub async fn release_screen(&self, serial: Option<u64>) {
        let last = {
            let mut director = self.face.lock().unwrap();
            match (&director.held, serial) {
                (None, _) => return,
                (Some(held), Some(serial)) if held.serial != serial => return,
                _ => {}
            }
            director.held = None;
            director.last.clone().unwrap_or_default()
        };
        self.send_body_cmd(BodyCommand::SetFace(last)).await;
    }

    pub(crate) async fn publish_telemetry(&self, link: u64, packet: TelemetryFrame) {
        let mut current = self.telemetry.write().await;
        self.telemetry_link.store(link, Ordering::Relaxed);
        *current = packet;
    }

    pub(crate) async fn telemetry_with_link(&self) -> (u64, TelemetryFrame) {
        let current = self.telemetry.read().await;
        (self.telemetry_link.load(Ordering::Relaxed), current.clone())
    }

    pub fn new(
        cfg: BrainConfig,
        ai: AiBridge,
        mic_tx: mpsc::Sender<Vec<i16>>,
        touch_listen_tx: mpsc::Sender<()>,
    ) -> Arc<Self> {
        let map_path = cfg.data_dir.join("spatial_map.json");
        let map = SpatialMap::load(&map_path);
        let journal = crate::journal::Journal::open(&cfg.data_dir, map.epoch);
        let sched_path = cfg.data_dir.join("schedule.json");
        let schedule = MappingSchedule::load(&sched_path);
        let (cockpit_tx, _) = broadcast::channel(64);
        Arc::new(Self {
            cfg: RwLock::new(cfg),
            ai,
            robot: RwLock::new(RobotInfo::default()),
            telemetry: RwLock::new(TelemetryFrame::default()),
            telemetry_link: AtomicU64::new(0),
            latest_jpeg: RwLock::new((0, Vec::new(), Instant::now())),
            capture_history: RwLock::default(),
            mode: RwLock::new(AutonomyMode::Idle),
            flashlight_policy: RwLock::new(FlashlightPolicy::Auto),
            schedule: RwLock::new(schedule),
            schedule_save: Mutex::new(()),
            schedule_save_failed: AtomicBool::new(false),
            dock_stats: RwLock::new(DockStats::default()),
            dock_trace: crate::dock_trace::Trace::default(),
            nav_waypoints: RwLock::new(VecDeque::new()),
            map: RwLock::new(map),
            journal,
            map_revision: AtomicU64::new(1),
            vision: RwLock::new(VisionOverlay::default()),
            logs: RwLock::new(VecDeque::with_capacity(120)),
            speaking_mute_until: RwLock::new(Instant::now()),
            touch_listen_tx,
            mic_tx,
            body_tx: RwLock::new(None),
            body_generation: AtomicU64::new(0),
            speech_epoch: AtomicU64::new(0),
            speech_lock: Mutex::new(()),
            turn_lock: Mutex::new(()),
            resume_mode: RwLock::new(None),
            map_save_lock: Arc::new(Mutex::new(())),
            map_save_failed: AtomicBool::new(false),
            cockpit_tx,
            face: Default::default(),
            call: Default::default(),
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
        let Some(link) = self.body_tx.read().await.clone() else {
            return false;
        };
        // Every face, whoever asks for it, passes the same director.
        let cmd = match cmd {
            BodyCommand::SetFace(face) => BodyCommand::SetFace(self.direct_face(face).await),
            other => other,
        };
        let Ok(json) = serde_json::to_vec(&cmd) else {
            return false;
        };
        let mut frame = Vec::with_capacity(1 + json.len());
        frame.push(frame_tag::BODY_CMD_JSON);
        frame.extend_from_slice(&json);
        if matches!(cmd, BodyCommand::EmergencyStop | BodyCommand::ClearAudio) {
            // The body drops its audio buffer on these; discard our queued/in-flight PCM too
            self.speech_epoch.fetch_add(1, Ordering::SeqCst);
        }
        if matches!(cmd, BodyCommand::PlayChirp { .. }) {
            // Chirps are audible to the mics as well: don't let Vector wake itself
            self.extend_speaking_mute(CHIRP_MUTE).await;
        }
        // Control commands use their own priority queue so speaker PCM can never starve them
        link.ctrl.push(frame, is_stop_command(&cmd))
    }

    /// True while a body WebSocket is registered.
    pub async fn body_connected(&self) -> bool {
        self.body_tx.read().await.is_some()
    }

    /// Extend the echo-suppression window by `audio` worth of queued playback (cumulative).
    pub async fn extend_speaking_mute(&self, audio: Duration) {
        let mut until = self.speaking_mute_until.write().await;
        *until = extended_mute_until(*until, Instant::now(), audio, SPEAKING_MUTE_TAIL);
    }

    #[allow(dead_code)]
    pub async fn send_speaker_pcm32k(&self, pcm: &[i16]) -> bool {
        let epoch = self.speech_epoch.load(Ordering::SeqCst);
        self.send_speaker_pcm_at(pcm, epoch).await
    }

    /// Queue speaker PCM under `epoch`; stops (returning false) as soon as speech is cleared.
    async fn send_speaker_pcm_at(&self, pcm: &[i16], epoch: u64) -> bool {
        let Some(link) = self.body_tx.read().await.clone() else {
            return false;
        };
        if self.speech_epoch.load(Ordering::SeqCst) != epoch {
            return false;
        }
        // Extend echo suppression window so Vector doesn't wake itself from its own voice
        self.extend_speaking_mute(Duration::from_millis((pcm.len() as u64) * 1000 / 32000))
            .await;

        // Stream in 2048-sample (64 ms) binary WebSocket frames for low time-to-first-audio
        for chunk in pcm.chunks(2048) {
            if self.speech_epoch.load(Ordering::SeqCst) != epoch {
                return false;
            }
            let mut frame = Vec::with_capacity(1 + chunk.len() * 2);
            frame.push(frame_tag::SPEAKER_PCM_32K);
            for &s in chunk {
                frame.extend_from_slice(&s.to_le_bytes());
            }
            if link.pcm_tx.send((epoch, frame)).await.is_err() {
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
            ..Default::default()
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
        self.journal.stop_count.fetch_add(1, Ordering::SeqCst);
        let mut guard = self.journal.mission.lock().await;
        self.cancel_route_locked(&mut guard, new_mode).await;
        self.set_mode_locked(new_mode).await;
    }

    pub(crate) async fn set_mode_locked(&self, new_mode: AutonomyMode) {
        if !is_transient_mode(new_mode) {
            // An explicit autonomy mode supersedes whatever a conversational turn interrupted
            *self.resume_mode.write().await = None;
        }
        let old = std::mem::replace(&mut *self.mode.write().await, new_mode);
        if old != new_mode {
            let (interrupted, canceled) = {
                let mut ds = self.dock_stats.write().await;
                let open = matches!(old, AutonomyMode::VisualDocking | AutonomyMode::ReturningHome)
                    && ds.last_result == "in_progress";
                if open {
                    ds.last_result = "interrupted".into();
                }
                let canceled = ds.active_run_scheduled && (open || !matches!(new_mode,
                    AutonomyMode::CuriousRoam | AutonomyMode::ReturningHome | AutonomyMode::VisualDocking));
                if canceled {
                    ds.active_run_scheduled = false;
                }
                (open, canceled)
            };
            if interrupted {
                self.journal.event("dock_interrupted", &format!("Control changed to {new_mode:?}")).await;
            }
            if canceled {
                self.journal.event("schedule_interrupted", &format!("Control changed to {new_mode:?}")).await;
            }
            if interrupted || canceled {
                self.broadcast_schedule().await;
            }
        }
        let _ = self
            .cockpit_tx
            .send(serde_json::json!({"type": "mode", "mode": new_mode}).to_string());
    }

    /// Update flashlight policy, broadcast to connected cockpits, and push an immediate command
    /// when a fixed mode is requested. Returns `false` only if an immediate body command could not
    /// be delivered (e.g. body offline).
    pub async fn set_flashlight_policy(&self, policy: FlashlightPolicy) -> bool {
        *self.flashlight_policy.write().await = policy;
        let immediate = match policy {
            FlashlightPolicy::Off => Some(FlashlightMode::Off),
            FlashlightPolicy::Visor => Some(FlashlightMode::Visor),
            FlashlightPolicy::FullWhite => Some(FlashlightMode::FullWhite),
            FlashlightPolicy::Auto => None,
        };
        let delivered = if let Some(m) = immediate {
            self.send_body_cmd(BodyCommand::SetFlashlight { mode: m })
                .await
        } else {
            true
        };
        let _ = self
            .cockpit_tx
            .send(serde_json::json!({"type": "flashlight", "policy": policy}).to_string());
        delivered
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

    pub(crate) async fn mapping_storage_issue(&self) -> Option<String> {
        if self.schedule_save_failed.load(Ordering::Acquire) {
            return Some("Schedule save failed. Automatic departures are off for now. The old schedule may return after a restart. Save again after fixing storage.".into());
        }
        if self.map_save_failed.load(Ordering::Acquire) {
            return Some("Map save failed. Automatic departures are paused until a save succeeds.".into());
        }
        self.journal.storage_error().await.map(|e| format!("{e} Automatic departures are paused."))
    }

    pub async fn save_schedule(&self) -> bool {
        // Avoid racing an operator disable against the launch or completion
        // writer. Both use the same on-disk rename target. Snapshot in order.
        let _writer = self.schedule_save.lock().await;
        let path = self.cfg.read().await.data_dir.join("schedule.json");
        let sched = self.schedule.read().await.clone();
        let saved = matches!(tokio::task::spawn_blocking(move || sched.save_atomic(&path)).await, Ok(Ok(())));
        self.schedule_save_failed.store(!saved, Ordering::Release);
        if !saved {
            // Keep a failed disable effective in this process. A failed
            // enable must also never turn into an unsaved patrol.
            self.schedule.write().await.update_settings(&serde_json::json!({"enabled": false}));
            self.log("schedule", "Schedule save failed. Automatic departures disabled in memory. Previous settings may return on restart.").await;
        }
        saved
    }

    pub async fn broadcast_schedule(&self) {
        let schedule = self.schedule.read().await.clone();
        let dock_stats = self.dock_stats.read().await.clone();
        let _ = self.cockpit_tx.send(
            serde_json::json!({
                "type": "schedule",
                "schedule": schedule,
                "dock_stats": dock_stats
            })
            .to_string(),
        );
    }

    /// Enter a conversational mode (Listening/Thinking), remembering the autonomy mode it
    /// interrupts so `restore_mode` can resume roam/navigation/docking afterwards.
    pub async fn enter_transient_mode(&self, transient: AutonomyMode) {
        let mut guard = self.journal.mission.lock().await;
        if guard.is_some() {
            self.cancel_route_locked(&mut guard, transient).await;
            self.set_mode_locked(AutonomyMode::Idle).await;
        }
        let cur = *self.mode.read().await;
        if !is_transient_mode(cur) {
            // Resuming a canceled patrol from voice would bypass both
            // the run deadline and the launch-time charge checks.
            let resume = if self.dock_stats.read().await.active_run_scheduled {
                AutonomyMode::Idle
            } else {
                cur
            };
            *self.resume_mode.write().await = Some(resume);
        }
        self.set_mode_locked(transient).await;
    }

    /// Leave a conversational mode: resume the interrupted autonomy mode (or Idle). No-op if a
    /// real autonomy mode was selected in the meantime.
    pub async fn restore_mode(&self) {
        let cur = *self.mode.read().await;
        let prev = self.resume_mode.write().await.take();
        if is_transient_mode(cur) {
            self.set_mode(prev.unwrap_or(AutonomyMode::Idle)).await;
        }
    }

    /// Speak text aloud on Vector via Familiar/Kokoro TTS with synchronized Speaking eyes.
    /// Does not change the autonomy mode; concurrent calls are played one after another.
    pub async fn speak_text(&self, text: &str, emotion: Emotion) {
        let epoch = self.speech_epoch.load(Ordering::SeqCst);
        let _speech = self.speech_lock.lock().await;
        if self.speech_epoch.load(Ordering::SeqCst) != epoch {
            // Cancelled (tap / stop) while waiting behind another utterance
            return;
        }
        let quiet = self.cfg.read().await.is_quiet_hours_now();
        // The words go on screen as he says them
        self.send_body_cmd(BodyCommand::SetFace(FaceState {
            emotion,
            screen: Some(Screen::Caption { text: text.to_string() }),
            ..Default::default()
        }))
        .await;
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
                    // `live` turns false once speech is cleared or the body link is gone
                    let mut live = self.send_speaker_pcm_at(&pcm, epoch).await;
                    if live {
                        total_audio_ms += (pcm.len() as u64) * 1000 / 32000;
                    }
                    if let Some(handle) = next_fut.take() {
                        if live {
                            // The second sentence was synthesized alongside the first. If that
                            // early request failed, say so and ask again now, alone: a reply
                            // must never lose a sentence silently.
                            let pcm2 = match handle.await {
                                Ok(Ok(pcm2)) if !pcm2.is_empty() => Some(pcm2),
                                other => {
                                    let why = match other {
                                        Ok(Ok(_)) => "no audio".to_string(),
                                        Ok(Err(e)) => format!("{:#}", e),
                                        Err(e) => e.to_string(),
                                    };
                                    self.log("tts", format!("Sentence 2 failed early ({}); retrying", why)).await;
                                    self.synthesize_logged(&chunks[1], 2).await
                                }
                            };
                            if let Some(pcm2) = pcm2 {
                                live = self.send_speaker_pcm_at(&pcm2, epoch).await;
                                if live {
                                    total_audio_ms += (pcm2.len() as u64) * 1000 / 32000;
                                }
                            }
                        } else {
                            handle.abort();
                        }
                    }
                    // Remaining sentences if any
                    for (i, extra) in chunks.iter().enumerate().skip(2) {
                        if !live {
                            break;
                        }
                        if let Some(pcm_x) = self.synthesize_logged(extra, i + 1).await {
                            live = self.send_speaker_pcm_at(&pcm_x, epoch).await;
                            if live {
                                total_audio_ms += (pcm_x.len() as u64) * 1000 / 32000;
                            }
                        }
                    }
                    if !live {
                        self.log("tts", "Speech stopped early: cleared or robot link lost").await;
                    }
                    if live {
                        let wait_ms = total_audio_ms.min(18_000);
                        self.sleep_unless_cleared(wait_ms + 150, epoch).await;
                    }
                }
                Ok(_) => {}
                Err(e) => {
                    if let Some(handle) = next_fut.take() {
                        handle.abort();
                    }
                    self.log("tts", format!("TTS unavailable ({}); chirping instead", e))
                        .await;
                    self.play_chirp(ChirpPreset::Happy).await;
                    tokio::time::sleep(Duration::from_millis(900)).await;
                }
            }
        } else {
            self.log("quiet", format!("Quiet hours active — caption only: {}", text))
                .await;
            self.sleep_unless_cleared(1800, epoch).await;
        }

        if self.speech_epoch.load(Ordering::SeqCst) != epoch {
            // Interrupted: whoever cleared the audio owns the face now
            return;
        }
        self.set_face(Emotion::Neutral, None, (0.0, 0.0)).await;
    }

    /// Synthesize one sentence of a reply, with one more try on failure. Failures are logged.
    async fn synthesize_logged(&self, sentence: &str, number: usize) -> Option<Vec<i16>> {
        for attempt in 1..=2 {
            match self.ai.speak_to_pcm32k(sentence).await {
                Ok(pcm) if !pcm.is_empty() => return Some(pcm),
                Ok(_) => {
                    self.log("tts", format!("Sentence {} gave no audio (try {})", number, attempt)).await;
                }
                Err(e) => {
                    self.log("tts", format!("Sentence {} failed (try {}): {:#}", number, attempt, e)).await;
                }
            }
        }
        None
    }

    /// Sleep up to `ms`, returning early if speech was cleared since `epoch`.
    async fn sleep_unless_cleared(&self, ms: u64, epoch: u64) {
        let deadline = Instant::now() + Duration::from_millis(ms);
        loop {
            let now = Instant::now();
            if now >= deadline || self.speech_epoch.load(Ordering::SeqCst) != epoch {
                return;
            }
            tokio::time::sleep((deadline - now).min(Duration::from_millis(50))).await;
        }
    }

    /// A periodic snapshot may skip a busy writer. Do not put disk latency
    /// or a queue of autosaves in the path of the next drive command.
    pub(crate) fn try_autosave(self: &Arc<Self>) -> bool {
        let Ok(guard) = self.map_save_lock.clone().try_lock_owned() else {
            return false;
        };
        let state = self.clone();
        tokio::spawn(async move {
            state.write_snapshot(guard).await;
        });
        true
    }

    /// Explicit and shutdown saves always wait for their own fresh snapshot.
    pub async fn save_map(&self) {
        self.write_snapshot(self.map_save_lock.clone().lock_owned().await).await;
    }

    async fn write_snapshot(&self, _guard: tokio::sync::OwnedMutexGuard<()>) {
        let path = self.cfg.read().await.data_dir.join("spatial_map.json");
        let snapshot = self.map.read().await.clone();
        let outcome = tokio::task::spawn_blocking(move || snapshot.save_atomic(&path)).await;
        let failure = match outcome {
            Ok(Ok(())) => None,
            Ok(Err(e)) => Some(e.kind().to_string()),
            Err(_) => Some("writer stopped".into()),
        };
        let previous = self.map_save_failed.swap(failure.is_some(), Ordering::Relaxed);
        if let Some(reason) = failure {
            if !previous {
                self.log("map", format!("Could not save the map ({reason}). Recent changes are in memory.")).await;
            }
        } else if previous {
            self.log("map", "Map storage recovered").await;
        }
        self.bump_map_revision();
    }
}

/// Conversational modes that pause autonomy only for the duration of a voice/text turn.
pub fn is_transient_mode(mode: AutonomyMode) -> bool {
    matches!(
        mode,
        AutonomyMode::Listening | AutonomyMode::Thinking | AutonomyMode::Speaking
    )
}

/// Commands that must never be dropped: emergency stop and an all-zero motor command.
pub fn is_stop_command(cmd: &BodyCommand) -> bool {
    match cmd {
        BodyCommand::EmergencyStop => true,
        BodyCommand::SetMotors {
            left,
            right,
            lift,
            head,
            ..
        } => *left == 0.0 && *right == 0.0 && *lift == 0.0 && *head == 0.0,
        _ => false,
    }
}

/// New end of the echo-mute window after queueing `audio` more playback at `now`. While the
/// window is still open the audio is appended to it (it already carries one `tail`); otherwise a
/// fresh window of `audio + tail` starts now.
pub fn extended_mute_until(existing: Instant, now: Instant, audio: Duration, tail: Duration) -> Instant {
    if existing > now {
        existing + audio
    } else {
        now + audio + tail
    }
}

fn clamp_unit(v: f32) -> f32 {
    if v.is_finite() {
        v.clamp(-1.0, 1.0)
    } else {
        0.0
    }
}

/// Clamp an externally supplied command (HTTP / MCP) to the ranges the body accepts.
pub fn sanitize_body_command(cmd: BodyCommand) -> BodyCommand {
    match cmd {
        BodyCommand::SetMotors {
            left,
            right,
            lift,
            head,
            ttl_ms,
        } => BodyCommand::SetMotors {
            left: clamp_unit(left),
            right: clamp_unit(right),
            lift: clamp_unit(lift),
            head: clamp_unit(head),
            ttl_ms: ttl_ms.clamp(50, 2500),
        },
        BodyCommand::SetSafetyConfig {
            cliff_thresholds,
            quiet_mode,
            low_battery_volts,
        } => BodyCommand::SetSafetyConfig {
            cliff_thresholds: cliff_thresholds.map(|t| t.map(|v| v.clamp(8, 400))),
            quiet_mode,
            low_battery_volts: low_battery_volts
                .filter(|v| v.is_finite())
                .map(|v| v.clamp(3.4, 4.0)),
        },
        BodyCommand::SetFace(mut face) => {
            face.gaze_x = clamp_unit(face.gaze_x);
            face.gaze_y = clamp_unit(face.gaze_y);
            face.brightness = face.brightness.map(|b| b.min(20));
            BodyCommand::SetFace(face)
        }
        other => other,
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn screen_text_keeps_only_what_the_font_draws() {
        assert_eq!(screen_text("  It\u{2019}s a cat \u{1F431}  \u{2014} really! ", 40), "IT'S A CAT REALLY!");
        assert_eq!(screen_text("abcdef", 4), "ABCD");
        assert_eq!(screen_text("\u{00e9}", 8), "");
    }

    #[test]
    fn battery_icon_shows_only_a_measured_charge() {
        let mut t = TelemetryFrame {
            on_charger: true,
            battery_flags: 3,
            battery_volts: 3.875,
            ..Default::default()
        };
        assert_eq!(battery_icon(&t), Some(50));
        t.battery_volts = 4.3;
        assert_eq!(battery_icon(&t), Some(100));
        // Float and off-dock voltages do not describe the pack.
        t.battery_flags = 5;
        assert_eq!(battery_icon(&t), None);
        t.on_charger = false;
        t.battery_flags = 0;
        assert_eq!(battery_icon(&t), None);
    }

    #[test]
    fn the_director_chooses_one_screen_for_each_face() {
        let face = |emotion, caption: Option<&str>| FaceState {
            emotion,
            overlay_text: caption.map(str::to_string),
            ..Default::default()
        };
        // Ordinary expressions pass through with their status caption.
        let plain = compose_face(face(Emotion::Curious, Some("SCANNING")), None, false, Some(40));
        assert_eq!(plain.screen, None);
        assert_eq!(plain.overlay_text.as_deref(), Some("SCANNING"));
        assert_eq!(plain.battery_pct, Some(40));
        // Heading for the dock always says so.
        let home = compose_face(face(Emotion::Docking, Some("LOW BATT -> DOCK")), None, false, None);
        assert_eq!(home.screen, Some(Screen::GoingHome));
        // Sleepy is the night screen only in quiet hours.
        assert_eq!(compose_face(face(Emotion::Sleepy, None), None, false, None).screen, None);
        assert_eq!(compose_face(face(Emotion::Sleepy, None), None, true, None).screen, Some(Screen::Night));
        // A caller's own screen is tidied for the font and kept.
        let mut spoken = face(Emotion::Speaking, None);
        spoken.screen = Some(Screen::Caption { text: "hello there".into() });
        assert_eq!(
            compose_face(spoken, None, true, None).screen,
            Some(Screen::Caption { text: "HELLO THERE".into() })
        );
        // A held screen wins over everything, with its own expression.
        let ringing = Screen::Ringing { name: "SAM".into() };
        let held = compose_face(
            face(Emotion::Docking, Some("MAP -> DOCK")),
            Some((&ringing, Some(Emotion::Happy))),
            true,
            None,
        );
        assert_eq!(held.screen, Some(ringing.clone()));
        assert_eq!(held.emotion, Emotion::Happy);
        assert_eq!(held.overlay_text, None);
    }

    #[test]
    fn mute_window_extends_cumulatively() {
        let now = Instant::now();
        let tail = Duration::from_millis(450);
        // Expired window: fresh window of audio + tail
        let first = extended_mute_until(now, now, Duration::from_millis(1000), tail);
        assert_eq!(first, now + Duration::from_millis(1450));
        // Still-open window: second chunk is appended, tail counted once
        let later = now + Duration::from_millis(200);
        let second = extended_mute_until(first, later, Duration::from_millis(2000), tail);
        assert_eq!(second, now + Duration::from_millis(3450));
        // Long gap: old window is ignored
        let much_later = now + Duration::from_secs(60);
        let third = extended_mute_until(second, much_later, Duration::from_millis(500), tail);
        assert_eq!(third, much_later + Duration::from_millis(950));
    }

    #[test]
    fn stop_commands_are_detected() {
        assert!(is_stop_command(&BodyCommand::EmergencyStop));
        assert!(is_stop_command(&BodyCommand::SetMotors {
            left: 0.0,
            right: 0.0,
            lift: 0.0,
            head: 0.0,
            ttl_ms: 100
        }));
        assert!(!is_stop_command(&BodyCommand::SetMotors {
            left: 0.2,
            right: 0.0,
            lift: 0.0,
            head: 0.0,
            ttl_ms: 100
        }));
        assert!(!is_stop_command(&BodyCommand::ClearAudio));
    }

    #[test]
    fn control_queue_never_drops_stop_commands() {
        let q = ControlQueue::new();
        assert!(q.push(vec![0xEE], true));
        for i in 0..(BODY_CTRL_QUEUE_CAP * 2) {
            assert!(q.push(vec![(i % 200) as u8], false));
        }
        assert_eq!(q.len(), BODY_CTRL_QUEUE_CAP);
        // The stop is still at the head; the oldest ordinary commands were dropped instead
        assert_eq!(q.try_pop(), Some(vec![0xEE]));

        let full = ControlQueue::new();
        for _ in 0..BODY_CTRL_QUEUE_CAP {
            assert!(full.push(vec![1], true));
        }
        // Full of stops: ordinary command is rejected, another stop is still accepted
        assert!(!full.push(vec![2], false));
        assert!(full.push(vec![3], true));
        assert_eq!(full.len(), BODY_CTRL_QUEUE_CAP);
    }

    #[test]
    fn external_commands_are_clamped() {
        match sanitize_body_command(BodyCommand::SetMotors {
            left: 5.0,
            right: -3.0,
            lift: f32::NAN,
            head: 0.5,
            ttl_ms: 60_000,
        }) {
            BodyCommand::SetMotors {
                left,
                right,
                lift,
                head,
                ttl_ms,
            } => {
                assert_eq!(left, 1.0);
                assert_eq!(right, -1.0);
                assert_eq!(lift, 0.0);
                assert_eq!(head, 0.5);
                assert_eq!(ttl_ms, 2500);
            }
            other => panic!("unexpected {:?}", other),
        }
        match sanitize_body_command(BodyCommand::SetMotors {
            left: 0.1,
            right: 0.1,
            lift: 0.0,
            head: 0.0,
            ttl_ms: 0,
        }) {
            BodyCommand::SetMotors { ttl_ms, .. } => assert_eq!(ttl_ms, 50),
            other => panic!("unexpected {:?}", other),
        }
        match sanitize_body_command(BodyCommand::SetSafetyConfig {
            cliff_thresholds: Some([0, 9, 400, 60_000]),
            quiet_mode: None,
            low_battery_volts: Some(1.0),
        }) {
            BodyCommand::SetSafetyConfig {
                cliff_thresholds,
                low_battery_volts,
                ..
            } => {
                assert_eq!(cliff_thresholds, Some([8, 9, 400, 400]));
                assert_eq!(low_battery_volts, Some(3.4));
            }
            other => panic!("unexpected {:?}", other),
        }
        match sanitize_body_command(BodyCommand::SetSafetyConfig {
            cliff_thresholds: None,
            quiet_mode: Some(true),
            low_battery_volts: Some(f32::NAN),
        }) {
            BodyCommand::SetSafetyConfig {
                low_battery_volts, ..
            } => assert_eq!(low_battery_volts, None),
            other => panic!("unexpected {:?}", other),
        }
    }

    #[test]
    fn battery_gauge_estimates_soc_and_charge_compensation() {
        let mut t = TelemetryFrame {
            on_charger: true,
            battery_flags: 3,
            battery_volts: 4.22,
            ..Default::default()
        };
        let full = battery_status(&t, 3.65, true);
        assert_eq!(full.percent, 100);
        assert_eq!(full.state, "charging");
        assert_eq!(full.reading, BatteryReading::Charging);
        t.battery_volts = 3.565;
        assert_eq!(battery_status(&t, 3.65, true).state, "charging");
        assert_ne!(estimate_battery_status(3.565, true, 3.65).percent, 100);
        t.battery_flags = 5;
        let float_full = battery_status(&t, 3.65, true);
        assert_eq!(float_full.reading, BatteryReading::FullFloat);
        assert_eq!(float_full.percent, 100);
        assert_eq!(float_full.state, "full");

        // Charging voltage rise compensation: 3.90V on charger should read lower % than 3.90V off charger
        t.battery_volts = 3.90;
        t.battery_flags = 3;
        let on_chg = battery_status(&t, 3.65, true);
        let off_chg = estimate_battery_status(3.90, false, 3.65);
        assert_eq!(on_chg.state, "charging");
        assert!(on_chg.percent < off_chg.percent);

        let low = estimate_battery_status(3.66, false, 3.68);
        assert_eq!(low.state, "low");
        let crit = estimate_battery_status(3.55, false, 3.68);
        assert_eq!(crit.state, "critical");
        assert!(crit.est_runtime_mins <= 5);
    }

    #[test]
    fn held_high_sample_cannot_conceal_syscon_warnings() {
        let mut t = TelemetryFrame {
            battery_volts: 4.069,
            ..Default::default()
        };
        let b = battery_status(&t, 3.65, true);
        assert_eq!(b.percent, 95);
        assert_eq!(b.reading, BatteryReading::Held);
        assert_eq!(b.state, "unknown");
        for (flags, expected) in [
            (0x20, "low"),
            (0x40, "shutdown"),
            (0x08, "overheat"),
            (0x10, "charger_overheat"),
            (0x8060, "short"),
        ] {
            t.battery_flags = flags;
            let b = serde_json::to_value(battery_status(&t, 3.65, true)).unwrap();
            assert_eq!(b["warning"], expected);
            assert_eq!(b["state"], if flags == 32 { "low" } else { "critical" });
        }
        t.on_charger = true;
        t.battery_volts = 3.565;
        t.battery_flags = 0x15;
        let b = battery_status(&t, 3.65, true);
        assert_eq!(b.reading, BatteryReading::External);
        assert_eq!(b.state, "critical");
        assert_ne!(b.percent, 100);
        let stale = battery_status(&t, 3.65, false);
        assert_eq!(stale.reading, BatteryReading::Unknown);
        assert_eq!(stale.warning, None);
        assert_eq!(stale.state, "unknown");
    }
}
