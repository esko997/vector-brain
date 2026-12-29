//! Walkie-talkie voice calls through Vector (`GET /ws/call?name=<caller>`).
//!
//! Half-duplex audio over raw 16 kHz mono S16_LE binary WebSocket frames with
//! JSON control frames (`ringing`, `answered`, `ended`, `talk`, `hangup`).
//! Calls never change autonomy mode or send motor commands.

use crate::state::{screen_text, BrainState};
use axum::extract::ws::{Message, WebSocketUpgrade};
use axum::extract::{Query, State};
use axum::response::IntoResponse;
use futures_util::{Sink, SinkExt, Stream, StreamExt};
use serde::{Deserialize, Serialize};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use tokio::sync::mpsc;
use vector_proto::{BodyCommand, ChirpPreset, Screen};

/// Maximum time a call rings before ending with `timeout`.
pub const RING_TIMEOUT: Duration = Duration::from_secs(30);
/// Interval between ring chirps while waiting for a back tap.
pub const RING_CHIRP_INTERVAL: Duration = Duration::from_secs(3);
/// Echo-suppression hold keeping robot mic audio muted after `talk` turns off.
pub const MIC_HOLD_AFTER_TALK: Duration = Duration::from_millis(300);
/// Maximum caller name length shown in the robot's 5x7 font.
pub const CALLER_NAME_MAX: usize = 14;

const RING_CHIRP: ChirpPreset = ChirpPreset::Alert;
const IN_CALL_SCREEN_HOLD: Duration = Duration::from_secs(5);
const MIC_CHANNEL_CAP: usize = 64;

#[derive(Debug, Default, Deserialize)]
pub struct CallQuery {
    #[serde(default)]
    pub name: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EndReason {
    Hangup,
    Timeout,
    Busy,
    RobotOffline,
    Button,
    Replaced,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CallPhase {
    Idle,
    Ringing,
    Active,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CallStatus {
    pub state: CallPhase,
    pub name: Option<String>,
    pub seconds: u32,
}

/// JSON control messages sent from the phone to the brain.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ClientMsg {
    Talk { on: bool },
    Hangup,
}

/// JSON control messages sent from the brain to the phone.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ServerMsg {
    Ringing,
    Answered,
    Ended { reason: EndReason },
}

/// Outcome of a back touch tap (`BodyEvent::TouchTap`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TapOutcome {
    /// No call in progress; forward tap to the voice assistant.
    PassToVoice,
    /// Answering tap for the ringing call with this id; do not reach voice loop.
    Answered(u64),
    /// Call is already active; consume and ignore the tap.
    IgnoredInCall,
}

/// Where an incoming 16 kHz robot microphone frame should be routed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MicRoute {
    /// No call in progress; forward to the voice loop.
    VoiceLoop,
    /// Call is ringing, phone is talking, or within the 300 ms post-talk hold.
    Drop,
    /// Active call with phone talk off and past hold; forward raw PCM to phone.
    ForwardToPhone(u64),
}

#[derive(Debug, Clone, Default)]
enum MachineState {
    #[default]
    Idle,
    Ringing {
        id: u64,
        name: String,
        started_at: Instant,
    },
    Active {
        id: u64,
        name: String,
        answered_at: Instant,
        talking: bool,
        mic_hold_until: Option<Instant>,
    },
}

/// Pure, clock-injected call state machine for deterministic unit testing.
#[derive(Debug, Clone)]
pub struct CallMachine {
    next_id: u64,
    state: MachineState,
}

impl Default for CallMachine {
    fn default() -> Self {
        Self {
            next_id: 1,
            state: MachineState::Idle,
        }
    }
}

impl CallMachine {
    /// Start a new ringing call if the robot is online and no call is active.
    pub fn start(
        &mut self,
        raw_name: &str,
        robot_online: bool,
        now: Instant,
    ) -> Result<(u64, String), EndReason> {
        if !robot_online {
            return Err(EndReason::RobotOffline);
        }
        if !matches!(self.state, MachineState::Idle) {
            return Err(EndReason::Busy);
        }
        let id = self.next_id;
        self.next_id += 1;
        let name = screen_text(raw_name, CALLER_NAME_MAX);
        self.state = MachineState::Ringing {
            id,
            name: name.clone(),
            started_at: now,
        };
        Ok((id, name))
    }

    /// Handle a back touch tap. Answers while ringing; ignored while active.
    pub fn on_touch_tap(&mut self, now: Instant) -> TapOutcome {
        match &self.state {
            MachineState::Idle => TapOutcome::PassToVoice,
            MachineState::Ringing { id, name, .. } => {
                let id = *id;
                let name = name.clone();
                self.state = MachineState::Active {
                    id,
                    name,
                    answered_at: now,
                    talking: false,
                    mic_hold_until: None,
                };
                TapOutcome::Answered(id)
            }
            MachineState::Active { .. } => TapOutcome::IgnoredInCall,
        }
    }

    /// Update push-to-talk state for call `id`. Returns true if the talking
    /// state changed (so the caller should reset the streaming upsampler).
    pub fn set_talk(&mut self, id: u64, on: bool, now: Instant) -> bool {
        let MachineState::Active {
            id: cur,
            talking,
            mic_hold_until,
            ..
        } = &mut self.state
        else {
            return false;
        };
        if *cur != id || *talking == on {
            return false;
        }
        *talking = on;
        if on {
            *mic_hold_until = None;
        } else {
            *mic_hold_until = Some(now + MIC_HOLD_AFTER_TALK);
        }
        true
    }

    /// True only while call `id` is answered and push-to-talk is on.
    pub fn should_play_phone_audio(&self, id: u64) -> bool {
        matches!(
            self.state,
            MachineState::Active {
                id: cur,
                talking: true,
                ..
            } if cur == id
        )
    }

    /// Decide where a robot microphone chunk arriving at `now` goes.
    pub fn mic_route(&self, now: Instant) -> MicRoute {
        match &self.state {
            MachineState::Idle => MicRoute::VoiceLoop,
            MachineState::Ringing { .. } => MicRoute::Drop,
            MachineState::Active {
                id,
                talking,
                mic_hold_until,
                ..
            } => {
                if *talking || mic_hold_until.is_some_and(|until| now < until) {
                    MicRoute::Drop
                } else {
                    MicRoute::ForwardToPhone(*id)
                }
            }
        }
    }

    /// End a ringing call if `RING_TIMEOUT` has elapsed.
    pub fn check_timeout(&mut self, id: u64, now: Instant) -> Option<EndReason> {
        let timed_out = matches!(
            self.state,
            MachineState::Ringing {
                id: cur,
                started_at,
                ..
            } if cur == id && now.saturating_duration_since(started_at) >= RING_TIMEOUT
        );
        if timed_out {
            self.state = MachineState::Idle;
            Some(EndReason::Timeout)
        } else {
            None
        }
    }

    /// End call `id` if it is still the current call.
    pub fn end_by_id(&mut self, id: u64, reason: EndReason) -> Option<EndReason> {
        let matches_id = match self.state {
            MachineState::Ringing { id: cur, .. } | MachineState::Active { id: cur, .. } => {
                cur == id
            }
            MachineState::Idle => false,
        };
        if matches_id {
            self.state = MachineState::Idle;
            Some(reason)
        } else {
            None
        }
    }

    /// End whichever call is currently ringing or active (button / robot offline).
    pub fn end_current(&mut self, reason: EndReason) -> Option<(u64, EndReason)> {
        let id = match self.state {
            MachineState::Ringing { id, .. } | MachineState::Active { id, .. } => id,
            MachineState::Idle => return None,
        };
        self.state = MachineState::Idle;
        Some((id, reason))
    }

    pub fn is_in_call(&self) -> bool {
        !matches!(self.state, MachineState::Idle)
    }

    pub fn status(&self, now: Instant) -> CallStatus {
        match &self.state {
            MachineState::Idle => CallStatus {
                state: CallPhase::Idle,
                name: None,
                seconds: 0,
            },
            MachineState::Ringing { name, .. } => CallStatus {
                state: CallPhase::Ringing,
                name: Some(name.clone()),
                seconds: 0,
            },
            MachineState::Active {
                name, answered_at, ..
            } => CallStatus {
                state: CallPhase::Active,
                name: Some(name.clone()),
                seconds: now
                    .saturating_duration_since(*answered_at)
                    .as_secs()
                    .min(u32::MAX as u64) as u32,
            },
        }
    }
}

/// Stateful 2x linear-interpolation upsampler (16 kHz mono S16_LE -> 32 kHz mono i16).
/// Keeping the last input sample avoids clicks at 20-40 ms packet boundaries.
#[derive(Debug, Default, Clone)]
pub struct Upsampler16To32 {
    prev: Option<i16>,
}

impl Upsampler16To32 {
    pub fn reset(&mut self) {
        self.prev = None;
    }

    pub fn push_le_bytes(&mut self, bytes: &[u8]) -> Vec<i16> {
        let mut out = Vec::with_capacity((bytes.len() / 2) * 2);
        for ch in bytes.chunks_exact(2) {
            let s = i16::from_le_bytes([ch[0], ch[1]]);
            let mid = match self.prev {
                Some(p) => ((p as i32 + s as i32) / 2) as i16,
                None => s,
            };
            out.push(mid);
            out.push(s);
            self.prev = Some(s);
        }
        out
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CallCtrl {
    Answered,
    Ended(EndReason),
}

#[derive(Default)]
struct CallInner {
    machine: CallMachine,
    ctrl_tx: Option<mpsc::UnboundedSender<CallCtrl>>,
    mic_tx: Option<mpsc::Sender<Vec<u8>>>,
    mic_gain: MicGain,
    /// Robot microphone frames passed to the phone in this call, and their loudest raw sample.
    mic_frames: u64,
    mic_peak: i32,
}

/// Slow automatic gain for the robot's microphones during a call. They are far-field and
/// quiet (speech peaks at a few thousand out of 32768), which is close to inaudible on a phone.
/// Near-silence is left alone so room hiss is not pumped up between words.
struct MicGain {
    env: f32,
    gain: f32,
}

impl Default for MicGain {
    fn default() -> Self {
        Self { env: 0.0, gain: 1.0 }
    }
}

impl MicGain {
    const TARGET_PEAK: f32 = 20000.0;
    const MAX_GAIN: f32 = 12.0;
    const QUIET_PEAK: f32 = 200.0;

    /// Returns the frame with gain applied and its loudest raw sample.
    fn apply(&mut self, raw_le: &[u8]) -> (Vec<u8>, i32) {
        let samples: Vec<i16> = raw_le
            .chunks_exact(2)
            .map(|b| i16::from_le_bytes([b[0], b[1]]))
            .collect();
        let peak = samples.iter().map(|s| (*s as i32).abs()).max().unwrap_or(0);
        let peak_f = peak as f32;
        self.env = peak_f.max(self.env * 0.9);
        if self.env >= Self::QUIET_PEAK {
            let target = (Self::TARGET_PEAK / self.env).clamp(1.0, Self::MAX_GAIN);
            // Down at once (never clip a loud word), up gently
            self.gain = if target < self.gain {
                target
            } else {
                self.gain + (target - self.gain) * 0.25
            };
        }
        let mut out = Vec::with_capacity(raw_le.len());
        for s in samples {
            let v = (s as f32 * self.gain).clamp(-32768.0, 32767.0) as i16;
            out.extend_from_slice(&v.to_le_bytes());
        }
        if raw_le.len() % 2 == 1 {
            out.push(raw_le[raw_le.len() - 1]);
        }
        (out, peak)
    }
}

struct ActiveSession {
    id: u64,
    name: String,
    ctrl_rx: mpsc::UnboundedReceiver<CallCtrl>,
    mic_rx: mpsc::Receiver<Vec<u8>>,
}

/// Thread-safe call coordinator owned by [`BrainState`].
/// Uses a short synchronous mutex that is never held across `.await`.
#[derive(Default)]
pub struct CallManager {
    inner: Mutex<CallInner>,
}

impl CallManager {
    pub fn status(&self) -> CallStatus {
        self.inner.lock().unwrap().machine.status(Instant::now())
    }

    /// Robot microphone frames passed to the phone in the latest call and their loudest raw sample.
    pub fn mic_stats(&self) -> (u64, i32) {
        let inner = self.inner.lock().unwrap();
        (inner.mic_frames, inner.mic_peak)
    }

    pub fn is_active_or_ringing(&self) -> bool {
        self.inner.lock().unwrap().machine.is_in_call()
    }

    /// Route a back touch tap. Returns `true` if consumed by a call (must not
    /// reach the voice assistant).
    pub fn on_touch_tap(&self) -> bool {
        let mut inner = self.inner.lock().unwrap();
        match inner.machine.on_touch_tap(Instant::now()) {
            TapOutcome::PassToVoice => false,
            TapOutcome::Answered(_) => {
                if let Some(tx) = &inner.ctrl_tx {
                    let _ = tx.send(CallCtrl::Answered);
                }
                true
            }
            TapOutcome::IgnoredInCall => true,
        }
    }

    /// Route a back-button press. Returns `true` if it ended a call (caller
    /// must do nothing else).
    pub fn on_button_press(&self) -> bool {
        let mut inner = self.inner.lock().unwrap();
        let Some((_, reason)) = inner.machine.end_current(EndReason::Button) else {
            return false;
        };
        if let Some(tx) = inner.ctrl_tx.take() {
            let _ = tx.send(CallCtrl::Ended(reason));
        }
        inner.mic_tx = None;
        true
    }

    /// End any ringing or active call when the robot body link drops.
    pub fn on_robot_offline(&self) {
        let mut inner = self.inner.lock().unwrap();
        let Some((_, reason)) = inner.machine.end_current(EndReason::RobotOffline) else {
            return;
        };
        if let Some(tx) = inner.ctrl_tx.take() {
            let _ = tx.send(CallCtrl::Ended(reason));
        }
        inner.mic_tx = None;
    }

    /// Route a raw 16 kHz mono S16_LE robot mic frame. Returns `true` if
    /// consumed by a call (must not reach the voice loop).
    pub fn on_mic_pcm(&self, raw_pcm_16k_le: &[u8]) -> bool {
        let mut inner = self.inner.lock().unwrap();
        match inner.machine.mic_route(Instant::now()) {
            MicRoute::VoiceLoop => false,
            MicRoute::Drop => true,
            MicRoute::ForwardToPhone(_) => {
                let (louder, peak) = inner.mic_gain.apply(raw_pcm_16k_le);
                inner.mic_frames += 1;
                inner.mic_peak = inner.mic_peak.max(peak);
                if let Some(tx) = &inner.mic_tx {
                    let _ = tx.try_send(louder);
                }
                true
            }
        }
    }

    fn begin_session(
        &self,
        raw_name: &str,
        robot_online: bool,
    ) -> Result<ActiveSession, EndReason> {
        let mut inner = self.inner.lock().unwrap();
        let (id, name) = inner
            .machine
            .start(raw_name, robot_online, Instant::now())?;
        let (ctrl_tx, ctrl_rx) = mpsc::unbounded_channel();
        let (mic_tx, mic_rx) = mpsc::channel(MIC_CHANNEL_CAP);
        inner.ctrl_tx = Some(ctrl_tx);
        inner.mic_tx = Some(mic_tx);
        inner.mic_gain = MicGain::default();
        inner.mic_frames = 0;
        inner.mic_peak = 0;
        Ok(ActiveSession {
            id,
            name,
            ctrl_rx,
            mic_rx,
        })
    }

    fn set_talk(&self, id: u64, on: bool) -> bool {
        self.inner
            .lock()
            .unwrap()
            .machine
            .set_talk(id, on, Instant::now())
    }

    fn should_play_phone_audio(&self, id: u64) -> bool {
        self.inner
            .lock()
            .unwrap()
            .machine
            .should_play_phone_audio(id)
    }

    fn timeout_if_ringing(&self, id: u64) -> Option<EndReason> {
        let mut inner = self.inner.lock().unwrap();
        let reason = inner.machine.check_timeout(id, Instant::now())?;
        inner.ctrl_tx = None;
        inner.mic_tx = None;
        Some(reason)
    }

    fn finish(&self, id: u64, reason: EndReason) -> Option<EndReason> {
        let mut inner = self.inner.lock().unwrap();
        let ended = inner.machine.end_by_id(id, reason)?;
        inner.ctrl_tx = None;
        inner.mic_tx = None;
        Some(ended)
    }
}

/// Axum WebSocket upgrade handler for `GET /ws/call?name=<caller>`.
pub async fn ws_call_handler(
    ws: WebSocketUpgrade,
    Query(query): Query<CallQuery>,
    State(state): State<Arc<BrainState>>,
) -> impl IntoResponse {
    ws.on_upgrade(move |socket| handle_call_stream(socket, state, query.name))
}

async fn send_server_msg<S>(ws_tx: &mut S, msg: ServerMsg) -> bool
where
    S: Sink<Message> + Unpin,
{
    let Ok(text) = serde_json::to_string(&msg) else {
        return false;
    };
    ws_tx.send(Message::Text(text.into())).await.is_ok()
}

async fn handle_call_stream<S, E>(socket: S, state: Arc<BrainState>, caller_name: String)
where
    S: Stream<Item = Result<Message, E>> + Sink<Message> + Unpin,
{
    let (mut ws_tx, mut ws_rx) = socket.split();
    let online = state.body_connected().await;
    let session = match state.call.begin_session(&caller_name, online) {
        Ok(s) => s,
        Err(reason) => {
            let _ = send_server_msg(&mut ws_tx, ServerMsg::Ended { reason }).await;
            let _ = ws_tx.send(Message::Close(None)).await;
            return;
        }
    };

    let ActiveSession {
        id,
        name,
        mut ctrl_rx,
        mut mic_rx,
    } = session;

    // Re-check body link in case it dropped between `body_connected()` and `begin_session()`.
    if !state.body_connected().await {
        state.call.finish(id, EndReason::RobotOffline);
        let _ = send_server_msg(
            &mut ws_tx,
            ServerMsg::Ended {
                reason: EndReason::RobotOffline,
            },
        )
        .await;
        let _ = ws_tx.send(Message::Close(None)).await;
        return;
    }

    if !send_server_msg(&mut ws_tx, ServerMsg::Ringing).await {
        state.call.finish(id, EndReason::Hangup);
        return;
    }

    state
        .log("call", format!("Incoming call from {}", name))
        .await;
    state
        .show_screen(
            Screen::Ringing { name: name.clone() },
            None,
            RING_TIMEOUT + Duration::from_secs(5),
        )
        .await;
    state.play_chirp(RING_CHIRP).await;

    let mut answered = false;
    let mut answered_at: Option<Instant> = None;
    let mut upsampler = Upsampler16To32::default();
    let mut end_reason: Option<EndReason> = None;

    let ring_deadline = tokio::time::sleep(RING_TIMEOUT);
    tokio::pin!(ring_deadline);

    let mut ring_chirp = tokio::time::interval_at(
        tokio::time::Instant::now() + RING_CHIRP_INTERVAL,
        RING_CHIRP_INTERVAL,
    );
    ring_chirp.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);

    let mut screen_tick = tokio::time::interval(Duration::from_secs(1));
    screen_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);

    loop {
        tokio::select! {
            biased;
            ctrl = ctrl_rx.recv() => match ctrl {
                Some(CallCtrl::Answered) => {
                    answered = true;
                    answered_at = Some(Instant::now());
                    upsampler.reset();
                    screen_tick.reset();
                    state
                        .show_screen(
                            Screen::InCall {
                                name: name.clone(),
                                seconds: 0,
                            },
                            None,
                            IN_CALL_SCREEN_HOLD,
                        )
                        .await;
                    state
                        .log("call", format!("Call from {} answered", name))
                        .await;
                    if !send_server_msg(&mut ws_tx, ServerMsg::Answered).await {
                        end_reason = Some(EndReason::Hangup);
                        break;
                    }
                }
                Some(CallCtrl::Ended(reason)) => {
                    let _ = send_server_msg(&mut ws_tx, ServerMsg::Ended { reason }).await;
                    let _ = ws_tx.send(Message::Close(None)).await;
                    end_reason = Some(reason);
                    break;
                }
                None => {
                    end_reason = Some(EndReason::Hangup);
                    break;
                }
            },
            _ = &mut ring_deadline, if !answered => {
                if let Some(reason) = state.call.timeout_if_ringing(id) {
                    let _ = send_server_msg(&mut ws_tx, ServerMsg::Ended { reason }).await;
                    let _ = ws_tx.send(Message::Close(None)).await;
                    end_reason = Some(reason);
                    break;
                }
            }
            _ = ring_chirp.tick(), if !answered => {
                state.play_chirp(RING_CHIRP).await;
            }
            _ = screen_tick.tick(), if answered => {
                let seconds = answered_at
                    .map(|t| t.elapsed().as_secs().min(u32::MAX as u64) as u32)
                    .unwrap_or(0);
                state
                    .show_screen(
                        Screen::InCall {
                            name: name.clone(),
                            seconds,
                        },
                        None,
                        IN_CALL_SCREEN_HOLD,
                    )
                    .await;
            }
            mic = mic_rx.recv(), if answered => match mic {
                Some(pcm_bytes) => {
                    if ws_tx.send(Message::Binary(pcm_bytes.into())).await.is_err() {
                        end_reason = Some(EndReason::Hangup);
                        break;
                    }
                }
                None => {
                    // Wait for ctrl_rx to deliver the matching Ended reason if any.
                    if let Some(CallCtrl::Ended(reason)) = ctrl_rx.recv().await {
                        let _ = send_server_msg(&mut ws_tx, ServerMsg::Ended { reason }).await;
                        let _ = ws_tx.send(Message::Close(None)).await;
                        end_reason = Some(reason);
                    } else {
                        end_reason = Some(EndReason::Hangup);
                    }
                    break;
                }
            },
            incoming = ws_rx.next() => match incoming {
                Some(Ok(Message::Text(text))) => {
                    if let Ok(msg) = serde_json::from_str::<ClientMsg>(&text) {
                        match msg {
                            ClientMsg::Talk { on } => {
                                if state.call.set_talk(id, on) {
                                    upsampler.reset();
                                }
                            }
                            ClientMsg::Hangup => {
                                state.call.finish(id, EndReason::Hangup);
                                let _ = send_server_msg(
                                    &mut ws_tx,
                                    ServerMsg::Ended {
                                        reason: EndReason::Hangup,
                                    },
                                )
                                .await;
                                let _ = ws_tx.send(Message::Close(None)).await;
                                end_reason = Some(EndReason::Hangup);
                                break;
                            }
                        }
                    }
                }
                Some(Ok(Message::Binary(data))) => {
                    if state.call.should_play_phone_audio(id) {
                        let pcm32 = upsampler.push_le_bytes(&data);
                        if !pcm32.is_empty() {
                            let _ = state.send_speaker_pcm32k(&pcm32).await;
                        }
                    }
                }
                Some(Ok(Message::Ping(_) | Message::Pong(_))) => {}
                Some(Ok(Message::Close(_))) | Some(Err(_)) | None => {
                    end_reason = Some(EndReason::Hangup);
                    break;
                }
            },
        }
    }

    let final_reason = end_reason.unwrap_or(EndReason::Hangup);
    let (mic_frames, mic_peak) = state.call.mic_stats();
    state.call.finish(id, final_reason);
    if !state.call.is_active_or_ringing() {
        state.release_screen(None).await;
        state.send_body_cmd(BodyCommand::ClearAudio).await;
    }
    state
        .log(
            "call",
            format!(
                "Call from {} ended ({:?}); robot mic to phone: {} frames, loudest {} of 32768",
                name, final_reason, mic_frames, mic_peak
            ),
        )
        .await;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::BrainConfig;
    use crate::familiar::AiBridge;
    use crate::state::{AutonomyMode, BodyLink, ControlQueue};
    use std::pin::Pin;
    use std::task::{Context, Poll};
    use vector_proto::frame_tag;

    /// In-memory bidirectional `Message` stream/sink for testing `handle_call_stream`.
    struct MockSocket {
        rx: mpsc::UnboundedReceiver<Result<Message, ()>>,
        tx: mpsc::UnboundedSender<Message>,
    }

    impl Stream for MockSocket {
        type Item = Result<Message, ()>;

        fn poll_next(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Option<Self::Item>> {
            Pin::new(&mut self.rx).poll_recv(cx)
        }
    }

    impl Sink<Message> for MockSocket {
        type Error = ();

        fn poll_ready(
            self: Pin<&mut Self>,
            _cx: &mut Context<'_>,
        ) -> Poll<Result<(), Self::Error>> {
            Poll::Ready(Ok(()))
        }

        fn start_send(self: Pin<&mut Self>, item: Message) -> Result<(), Self::Error> {
            self.tx.send(item).map_err(|_| ())
        }

        fn poll_flush(
            self: Pin<&mut Self>,
            _cx: &mut Context<'_>,
        ) -> Poll<Result<(), Self::Error>> {
            Poll::Ready(Ok(()))
        }

        fn poll_close(
            self: Pin<&mut Self>,
            _cx: &mut Context<'_>,
        ) -> Poll<Result<(), Self::Error>> {
            Poll::Ready(Ok(()))
        }
    }

    fn mock_pair() -> (
        MockSocket,
        mpsc::UnboundedSender<Result<Message, ()>>,
        mpsc::UnboundedReceiver<Message>,
    ) {
        let (c2s_tx, c2s_rx) = mpsc::unbounded_channel();
        let (s2c_tx, s2c_rx) = mpsc::unbounded_channel();
        (
            MockSocket {
                rx: c2s_rx,
                tx: s2c_tx,
            },
            c2s_tx,
            s2c_rx,
        )
    }

    fn test_state() -> (
        Arc<BrainState>,
        mpsc::Receiver<Vec<i16>>,
        mpsc::Receiver<()>,
    ) {
        let mut cfg = BrainConfig::load();
        cfg.quiet_enabled = false;
        let ai = AiBridge::new(cfg.clone()).unwrap();
        let (mic_tx, mic_rx) = mpsc::channel(16);
        let (touch_tx, touch_rx) = mpsc::channel(16);
        (BrainState::new(cfg, ai, mic_tx, touch_tx), mic_rx, touch_rx)
    }

    async fn attach_fake_body(
        state: &Arc<BrainState>,
    ) -> (Arc<ControlQueue>, mpsc::Receiver<(u64, Vec<u8>)>) {
        let (pcm_tx, pcm_rx) = mpsc::channel(32);
        let ctrl = Arc::new(ControlQueue::new());
        *state.body_tx.write().await = Some(BodyLink {
            generation: 1,
            pcm_tx,
            ctrl: Arc::clone(&ctrl),
        });
        state.robot.write().await.connected = true;
        (ctrl, pcm_rx)
    }

    #[test]
    fn state_machine_ring_answer_talk_hold_and_hangup() {
        let mut m = CallMachine::default();
        let t0 = Instant::now();

        assert_eq!(m.status(t0).state, CallPhase::Idle);
        assert_eq!(m.status(t0).name, None);
        assert_eq!(m.status(t0).seconds, 0);
        assert_eq!(m.mic_route(t0), MicRoute::VoiceLoop);
        assert_eq!(m.on_touch_tap(t0), TapOutcome::PassToVoice);

        let (id, name) = m.start("  sam \u{1F4DE} ", true, t0).unwrap();
        assert_eq!(name, "SAM");
        assert_eq!(
            m.status(t0 + Duration::from_secs(4)),
            CallStatus {
                state: CallPhase::Ringing,
                name: Some("SAM".into()),
                seconds: 0,
            }
        );
        // Mic never goes to voice loop or phone while ringing.
        assert_eq!(m.mic_route(t0 + Duration::from_secs(1)), MicRoute::Drop);
        assert!(!m.should_play_phone_audio(id));
        // Talk commands while ringing are ignored.
        assert!(!m.set_talk(id, true, t0 + Duration::from_secs(1)));

        // Back tap answers.
        let t_ans = t0 + Duration::from_secs(5);
        assert_eq!(m.on_touch_tap(t_ans), TapOutcome::Answered(id));
        // Further taps while in call are ignored (do not reach voice loop).
        assert_eq!(
            m.on_touch_tap(t_ans + Duration::from_secs(1)),
            TapOutcome::IgnoredInCall
        );
        assert_eq!(
            m.status(t_ans + Duration::from_secs(12)),
            CallStatus {
                state: CallPhase::Active,
                name: Some("SAM".into()),
                seconds: 12,
            }
        );

        // Talk starts false -> mic goes to phone, phone audio dropped.
        assert!(!m.should_play_phone_audio(id));
        assert_eq!(
            m.mic_route(t_ans + Duration::from_millis(10)),
            MicRoute::ForwardToPhone(id)
        );
        // Redundant talk=false must not spuriously start a 300 ms hold.
        assert!(!m.set_talk(id, false, t_ans + Duration::from_millis(20)));
        assert_eq!(
            m.mic_route(t_ans + Duration::from_millis(25)),
            MicRoute::ForwardToPhone(id)
        );

        // Talk on -> phone audio plays, mic is dropped.
        let t_talk = t_ans + Duration::from_secs(2);
        assert!(m.set_talk(id, true, t_talk));
        assert!(m.should_play_phone_audio(id));
        assert_eq!(m.mic_route(t_talk), MicRoute::Drop);

        // Talk off -> phone audio dropped immediately, mic held for 300 ms.
        let t_off = t_talk + Duration::from_secs(1);
        assert!(m.set_talk(id, false, t_off));
        assert!(!m.should_play_phone_audio(id));
        assert_eq!(m.mic_route(t_off), MicRoute::Drop);
        assert_eq!(
            m.mic_route(t_off + Duration::from_millis(299)),
            MicRoute::Drop
        );
        assert_eq!(
            m.mic_route(t_off + Duration::from_millis(300)),
            MicRoute::ForwardToPhone(id)
        );

        // Hangup returns to idle and restores mic to voice loop.
        assert_eq!(m.end_by_id(id, EndReason::Hangup), Some(EndReason::Hangup));
        assert_eq!(
            m.status(t_off + Duration::from_secs(1)).state,
            CallPhase::Idle
        );
        assert_eq!(
            m.mic_route(t_off + Duration::from_secs(1)),
            MicRoute::VoiceLoop
        );
        assert_eq!(
            m.on_touch_tap(t_off + Duration::from_secs(1)),
            TapOutcome::PassToVoice
        );
    }

    #[test]
    fn state_machine_timeout_busy_offline_button_and_names() {
        let mut m = CallMachine::default();
        let t0 = Instant::now();

        // Robot offline rejects cleanly.
        assert_eq!(m.start("ALEX", false, t0), Err(EndReason::RobotOffline));
        assert!(!m.is_in_call());

        // Long caller name is uppercased and cut to 14 characters.
        let (id1, name1) = m.start("Alexandria-LongName", true, t0).unwrap();
        assert_eq!(name1, "ALEXANDRIA-LON");
        assert_eq!(name1.len(), CALLER_NAME_MAX);

        // Second caller gets Busy without disturbing first.
        assert_eq!(
            m.start("SAM", true, t0 + Duration::from_secs(1)),
            Err(EndReason::Busy)
        );
        assert!(m.is_in_call());

        // Ring timeout fires at 30 s, not before.
        assert_eq!(m.check_timeout(id1, t0 + Duration::from_secs(29)), None);
        assert_eq!(
            m.check_timeout(id1, t0 + Duration::from_secs(30)),
            Some(EndReason::Timeout)
        );
        assert!(!m.is_in_call());

        // Back button ends ringing or active call; stale id cannot end newer call.
        let (id2, _) = m.start("ALEX", true, t0 + Duration::from_secs(31)).unwrap();
        assert_eq!(m.end_by_id(id1, EndReason::Hangup), None);
        assert_eq!(
            m.end_current(EndReason::Button),
            Some((id2, EndReason::Button))
        );
        assert!(!m.is_in_call());

        // Active call ends on robot offline.
        let (id3, _) = m.start("SAM", true, t0 + Duration::from_secs(32)).unwrap();
        assert_eq!(
            m.on_touch_tap(t0 + Duration::from_secs(33)),
            TapOutcome::Answered(id3)
        );
        assert_eq!(
            m.end_current(EndReason::RobotOffline),
            Some((id3, EndReason::RobotOffline))
        );
        assert!(!m.is_in_call());

        // Verify wire JSON contract for every EndReason and ServerMsg.
        assert_eq!(
            serde_json::to_string(&ServerMsg::Ringing).unwrap(),
            r#"{"type":"ringing"}"#
        );
        assert_eq!(
            serde_json::to_string(&ServerMsg::Answered).unwrap(),
            r#"{"type":"answered"}"#
        );
        for (reason, expected) in [
            (EndReason::Hangup, "hangup"),
            (EndReason::Timeout, "timeout"),
            (EndReason::Busy, "busy"),
            (EndReason::RobotOffline, "robot_offline"),
            (EndReason::Button, "button"),
            (EndReason::Replaced, "replaced"),
        ] {
            assert_eq!(
                serde_json::to_string(&ServerMsg::Ended { reason }).unwrap(),
                format!(r#"{{"type":"ended","reason":"{}"}}"#, expected)
            );
        }
    }

    #[test]
    fn upsampler_16k_to_32k_is_continuous_across_chunks() {
        // 40 ms at 16 kHz = 640 samples -> 1280 samples at 32 kHz.
        let input: Vec<i16> = (0..640)
            .map(|i| ((i as f32 * 440.0 * std::f32::consts::TAU / 16000.0).sin() * 14000.0) as i16)
            .collect();
        let mut raw = Vec::with_capacity(input.len() * 2);
        for &s in &input {
            raw.extend_from_slice(&s.to_le_bytes());
        }

        let mut single = Upsampler16To32::default();
        let out_single = single.push_le_bytes(&raw);
        assert_eq!(out_single.len(), input.len() * 2);

        // Feed in 20 ms (640-byte) chunks and assert bit-for-bit equality.
        let mut chunked = Upsampler16To32::default();
        let mut out_chunked = Vec::new();
        for part in raw.chunks(640) {
            out_chunked.extend_from_slice(&chunked.push_le_bytes(part));
        }
        assert_eq!(out_single, out_chunked);

        // Linear ramp interpolation exactness + odd trailing byte safety + reset.
        let mut u = Upsampler16To32::default();
        let mut ramp_bytes = Vec::new();
        for s in [1000i16, 2000, 3000] {
            ramp_bytes.extend_from_slice(&s.to_le_bytes());
        }
        ramp_bytes.push(0xFF); // odd trailing byte ignored
        assert_eq!(
            u.push_le_bytes(&ramp_bytes),
            vec![1000, 1000, 1500, 2000, 2500, 3000]
        );
        u.reset();
        let next = (-1000i16).to_le_bytes();
        assert_eq!(u.push_le_bytes(&next), vec![-1000, -1000]);
    }

    #[tokio::test]
    async fn tap_and_mic_routing_isolate_voice_loop_during_call_and_resume_after() {
        let (state, mut voice_mic_rx, mut voice_touch_rx) = test_state();
        // Below the gain's quiet level, so this routing check sees the frame unchanged
        let sample_chunk: Vec<u8> = [10i16, -20, 30, -40]
            .iter()
            .flat_map(|s| s.to_le_bytes())
            .collect();

        // Idle: tap and mic pass through to voice loop.
        assert!(!state.call.on_touch_tap());
        let _ = state.touch_listen_tx.try_send(());
        assert!(voice_touch_rx.try_recv().is_ok());
        assert!(!state.call.on_mic_pcm(&sample_chunk));

        // Start ringing call.
        let mut session = state.call.begin_session("SAM", true).unwrap();
        // Mic frames are blocked from voice loop while ringing and not sent to phone.
        assert!(state.call.on_mic_pcm(&sample_chunk));
        assert!(voice_mic_rx.try_recv().is_err());
        assert!(session.mic_rx.try_recv().is_err());

        // Answering tap is consumed by the call and never reaches voice_touch_rx.
        assert!(state.call.on_touch_tap());
        assert!(voice_touch_rx.try_recv().is_err());
        assert_eq!(session.ctrl_rx.recv().await, Some(CallCtrl::Answered));

        // Additional tap in call is ignored and never reaches voice_touch_rx.
        assert!(state.call.on_touch_tap());
        assert!(voice_touch_rx.try_recv().is_err());

        // Active with talk off: mic goes to phone, not voice loop.
        assert!(state.call.on_mic_pcm(&sample_chunk));
        assert!(voice_mic_rx.try_recv().is_err());
        assert_eq!(session.mic_rx.try_recv().unwrap(), sample_chunk);

        // Talk on: mic goes to neither phone nor voice loop.
        assert!(state.call.set_talk(session.id, true));
        assert!(state.call.on_mic_pcm(&sample_chunk));
        assert!(session.mic_rx.try_recv().is_err());
        assert!(voice_mic_rx.try_recv().is_err());

        // End call via back button -> voice loop immediately resumes.
        assert!(state.call.on_button_press());
        assert_eq!(
            session.ctrl_rx.recv().await,
            Some(CallCtrl::Ended(EndReason::Button))
        );
        assert!(!state.call.on_mic_pcm(&sample_chunk));
        assert!(!state.call.on_touch_tap());
    }

    #[tokio::test]
    async fn socket_protocol_full_call_lifecycle_busy_offline_and_button() {
        let (state, _mic_rx, mut touch_rx) = test_state();
        *state.mode.write().await = AutonomyMode::CuriousRoam;

        // 1. Offline robot returns ended/robot_offline and closes.
        let (sock_off, _off_in, mut off_out) = mock_pair();
        handle_call_stream(sock_off, Arc::clone(&state), "ALEX".into()).await;
        let msg = off_out.recv().await.unwrap();
        let Message::Text(txt) = msg else {
            panic!("expected text ended frame");
        };
        assert_eq!(
            serde_json::from_str::<ServerMsg>(&txt).unwrap(),
            ServerMsg::Ended {
                reason: EndReason::RobotOffline
            }
        );

        // 2. Attach fake body and open primary call from SAM.
        let (ctrl, mut pcm_rx) = attach_fake_body(&state).await;
        let (sock1, c1_in, mut c1_out) = mock_pair();
        let task1 = tokio::spawn(handle_call_stream(sock1, Arc::clone(&state), "Sam".into()));

        // Phone immediately receives {"type":"ringing"}.
        let Message::Text(ring_txt) = c1_out.recv().await.unwrap() else {
            panic!("expected ringing");
        };
        assert_eq!(
            serde_json::from_str::<ServerMsg>(&ring_txt).unwrap(),
            ServerMsg::Ringing
        );
        assert_eq!(state.call.status().state, CallPhase::Ringing);
        assert_eq!(state.call.status().name.as_deref(), Some("SAM"));

        // Verify body received SetFace(Ringing) and PlayChirp, never SetMotors.
        let mut saw_ring_screen = false;
        let mut saw_chirp = false;
        for _ in 0..2 {
            let frame = ctrl.recv().await;
            assert_eq!(frame[0], frame_tag::BODY_CMD_JSON);
            let cmd: BodyCommand = serde_json::from_slice(&frame[1..]).unwrap();
            assert!(!matches!(cmd, BodyCommand::SetMotors { .. }));
            match cmd {
                BodyCommand::SetFace(f) => {
                    if f.screen == Some(Screen::Ringing { name: "SAM".into() }) {
                        saw_ring_screen = true;
                    }
                }
                BodyCommand::PlayChirp { .. } => saw_chirp = true,
                _ => {}
            }
        }
        assert!(saw_ring_screen && saw_chirp);

        // 3. Second concurrent caller gets ended/busy without affecting SAM.
        let (sock2, _c2_in, mut c2_out) = mock_pair();
        handle_call_stream(sock2, Arc::clone(&state), "ALEX".into()).await;
        let Message::Text(busy_txt) = c2_out.recv().await.unwrap() else {
            panic!("expected busy");
        };
        assert_eq!(
            serde_json::from_str::<ServerMsg>(&busy_txt).unwrap(),
            ServerMsg::Ended {
                reason: EndReason::Busy
            }
        );
        assert_eq!(state.call.status().state, CallPhase::Ringing);

        // 4. Back tap answers call and does not leak to voice loop.
        assert!(state.call.on_touch_tap());
        assert!(touch_rx.try_recv().is_err());
        let Message::Text(ans_txt) = c1_out.recv().await.unwrap() else {
            panic!("expected answered");
        };
        assert_eq!(
            serde_json::from_str::<ServerMsg>(&ans_txt).unwrap(),
            ServerMsg::Answered
        );
        assert_eq!(state.call.status().state, CallPhase::Active);

        // Drain InCall screen command.
        let in_call_frame = ctrl.recv().await;
        let BodyCommand::SetFace(in_call_face) =
            serde_json::from_slice(&in_call_frame[1..]).unwrap()
        else {
            panic!("expected InCall SetFace");
        };
        assert_eq!(
            in_call_face.screen,
            Some(Screen::InCall {
                name: "SAM".into(),
                seconds: 0
            })
        );

        // 5. Half-duplex audio: while talk=false, phone audio is dropped and robot mic forwards.
        let phone_20ms: Vec<u8> = (0..320i16)
            .flat_map(|i| (i.wrapping_mul(30)).to_le_bytes())
            .collect();
        c1_in
            .send(Ok(Message::Binary(phone_20ms.clone().into())))
            .unwrap();
        let robot_mic: Vec<u8> = [11i16, 22, 33, 44]
            .iter()
            .flat_map(|s| s.to_le_bytes())
            .collect();
        assert!(state.call.on_mic_pcm(&robot_mic));
        let Message::Binary(got_mic) = c1_out.recv().await.unwrap() else {
            panic!("expected binary mic PCM");
        };
        assert_eq!(&got_mic[..], &robot_mic[..]);
        assert!(pcm_rx.try_recv().is_err());

        // 6. Talk on: 20 ms 16 kHz phone PCM (640 B) upsamples to 32 kHz (1280 B + 1 tag byte).
        c1_in
            .send(Ok(Message::Text(r#"{"type":"talk","on":true}"#.into())))
            .unwrap();
        c1_in.send(Ok(Message::Binary(phone_20ms.into()))).unwrap();
        let (_epoch, spk_frame) = pcm_rx.recv().await.unwrap();
        assert_eq!(spk_frame[0], frame_tag::SPEAKER_PCM_32K);
        assert_eq!(spk_frame.len(), 1 + 640 * 2);

        // 7. Back button ends call cleanly: ended/button, screen released, ClearAudio, mode intact.
        assert!(state.call.on_button_press());
        let Message::Text(end_txt) = c1_out.recv().await.unwrap() else {
            panic!("expected ended/button");
        };
        assert_eq!(
            serde_json::from_str::<ServerMsg>(&end_txt).unwrap(),
            ServerMsg::Ended {
                reason: EndReason::Button
            }
        );
        task1.await.unwrap();

        let mut saw_release = false;
        let mut saw_clear = false;
        for _ in 0..8 {
            if saw_release && saw_clear {
                break;
            }
            let frame = ctrl.recv().await;
            let cmd: BodyCommand = serde_json::from_slice(&frame[1..]).unwrap();
            assert!(!matches!(cmd, BodyCommand::SetMotors { .. }));
            match cmd {
                BodyCommand::SetFace(f) if f.screen.is_none() => saw_release = true,
                BodyCommand::ClearAudio => saw_clear = true,
                _ => {}
            }
        }
        assert!(saw_release && saw_clear);
        assert_eq!(*state.mode.read().await, AutonomyMode::CuriousRoam);
        assert_eq!(state.call.status().state, CallPhase::Idle);
    }
}

#[cfg(test)]
mod mic_gain_tests {
    use super::MicGain;

    fn frame(peak: i16) -> Vec<u8> {
        (0..320)
            .map(|i| if i % 2 == 0 { peak } else { -peak })
            .flat_map(|v: i16| v.to_le_bytes())
            .collect()
    }

    fn loudest(bytes: &[u8]) -> i32 {
        bytes
            .chunks_exact(2)
            .map(|b| (i16::from_le_bytes([b[0], b[1]]) as i32).abs())
            .max()
            .unwrap_or(0)
    }

    #[test]
    fn quiet_speech_is_raised_silence_is_left_and_loud_speech_never_clips() {
        let mut g = MicGain::default();
        // Near-silence passes through untouched
        let (out, peak) = g.apply(&frame(40));
        assert_eq!(peak, 40);
        assert_eq!(out, frame(40));
        // Quiet far-field speech climbs towards the target within a second
        let mut last = 0;
        for _ in 0..40 {
            last = loudest(&g.apply(&frame(2500)).0);
        }
        assert!(last > 15000 && last <= 21000, "{}", last);
        // A sudden loud word is turned down at once
        let loud = loudest(&g.apply(&frame(30000)).0);
        assert!(loud <= 32767 && loud >= 19000, "{}", loud);
        // A pause does not pump the hiss up beyond the gain already reached
        let hiss = loudest(&g.apply(&frame(60)).0);
        assert!(hiss < 60 * 13, "{}", hiss);
    }
}
