use crate::audio_util::{normalize_mic_pcm, pcm_rms};
use crate::state::{AutonomyMode, BrainState};
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::sync::mpsc;
use vector_proto::{BodyCommand, ChirpPreset, Emotion};

/// Runs the LAN-side voice loop:
/// - Back-touch tap-to-talk (instant Listening face + records up to 10s until 900ms silence)
/// - Hands-free wake-word gating ("hey vector" / "vector") via energy VAD + fast LAN Whisper STT
pub async fn run_voice_loop(
    state: Arc<BrainState>,
    mut mic_rx: mpsc::Receiver<Vec<i16>>,
    mut touch_rx: mpsc::Receiver<()>,
) {
    let mut active_capture = false;
    let mut forced_listen = false; // true after back-touch tap or wake word without follow-up
    let mut capture_buf: Vec<i16> = Vec::with_capacity(16000 * 12);
    let mut pre_roll: Vec<i16> = Vec::with_capacity(16000);
    let mut noise_floor: f32 = 0.008;
    let mut last_voice_at = Instant::now();
    let mut capture_started_at = Instant::now();
    let mut last_wake_prompt_at: Option<Instant> = None;

    loop {
        tokio::select! {
            Some(()) = touch_rx.recv() => {
                // Stop any ongoing speech and immediately open the listening window
                state.send_body_cmd(BodyCommand::ClearAudio).await;
                *state.speaking_mute_until.write().await = Instant::now();
                active_capture = true;
                forced_listen = true;
                capture_buf.clear();
                capture_started_at = Instant::now();
                last_voice_at = Instant::now();
                state.set_mode(AutonomyMode::Listening).await;
                state.set_face(Emotion::Listening, Some("LISTENING...".to_string()), (0.0, -0.1)).await;
                state.send_body_cmd(BodyCommand::SetLeds {
                    front: [0, 180, 255],
                    middle: [0, 120, 255],
                    back: [0, 60, 200],
                }).await;
                state.log("voice", "Back-touch tap: listening for command").await;
            }
            Some(chunk) = mic_rx.recv() => {
                // Echo suppression while Vector is speaking
                let muted = Instant::now() < *state.speaking_mute_until.read().await;
                if muted && !forced_listen {
                    pre_roll.clear();
                    continue;
                }

                let rms = pcm_rms(&chunk);
                let vad_thresh = (noise_floor * 2.6).clamp(0.014, 0.08);
                let is_speech = rms > vad_thresh;

                if !active_capture {
                    // Maintain ~400ms pre-roll ring so opening consonants are never clipped!
                    pre_roll.extend_from_slice(&chunk);
                    if pre_roll.len() > 6400 {
                        let excess = pre_roll.len() - 6400;
                        pre_roll.drain(..excess);
                    }
                    if !is_speech {
                        noise_floor = noise_floor * 0.985 + rms * 0.015;
                    } else {
                        let wake_enabled = state.cfg.read().await.wake_word_enabled;
                        let stt_ok = state.ai.is_stt_configured();
                        if wake_enabled && stt_ok {
                            active_capture = true;
                            forced_listen = last_wake_prompt_at
                                .map(|t| t.elapsed() < Duration::from_secs(7))
                                .unwrap_or(false);
                            capture_buf.clear();
                            capture_buf.extend_from_slice(&pre_roll);
                            capture_started_at = Instant::now();
                            last_voice_at = Instant::now();
                        }
                    }
                } else {
                    capture_buf.extend_from_slice(&chunk);
                    if is_speech {
                        last_voice_at = Instant::now();
                    }

                    let elapsed = capture_started_at.elapsed();
                    let silence = last_voice_at.elapsed();
                    let min_dur = if forced_listen { Duration::from_millis(450) } else { Duration::from_millis(420) };
                    let silence_cutoff = if forced_listen { Duration::from_millis(680) } else { Duration::from_millis(520) };
                    let max_dur = if forced_listen { Duration::from_secs(12) } else { Duration::from_secs(6) };

                    let done = (elapsed >= min_dur && silence >= silence_cutoff) || elapsed >= max_dur;
                    if done {
                        let audio = std::mem::take(&mut capture_buf);
                        let was_forced = forced_listen;
                        active_capture = false;
                        forced_listen = false;
                        last_wake_prompt_at = None;

                        if audio.len() < 4800 {
                            if was_forced {
                                state.set_face(Emotion::Neutral, None, (0.0, 0.0)).await;
                                state.set_mode(AutonomyMode::Idle).await;
                            }
                            continue;
                        }

                        let normalized = normalize_mic_pcm(&audio);
                        let st = Arc::clone(&state);
                        let follow_up_open = handle_utterance(st, normalized, was_forced).await;
                        if follow_up_open {
                            last_wake_prompt_at = Some(Instant::now());
                            active_capture = true;
                            forced_listen = true;
                            capture_buf.clear();
                            capture_started_at = Instant::now();
                            last_voice_at = Instant::now();
                        }
                    }
                }
            }
            else => break,
        }
    }
}

/// Returns `true` if Vector heard only the wake word and should keep listening for the question.
async fn handle_utterance(state: Arc<BrainState>, pcm16k: Vec<i16>, direct_turn: bool) -> bool {
    let t0 = Instant::now();
    let transcript = match state.ai.transcribe_pcm16k(&pcm16k).await {
        Ok(t) => t,
        Err(e) => {
            if direct_turn {
                state.log("stt", format!("STT error: {:#}", e)).await;
                state.play_chirp(ChirpPreset::Error).await;
                state.set_face(Emotion::Neutral, None, (0.0, 0.0)).await;
                state.set_mode(AutonomyMode::Idle).await;
            }
            return false;
        }
    };

    let cleaned = transcript.trim();
    if cleaned.is_empty() || is_hallucinated_silence(cleaned) {
        if direct_turn {
            state.set_face(Emotion::Neutral, None, (0.0, 0.0)).await;
            state.set_mode(AutonomyMode::Idle).await;
        }
        return false;
    }

    let prompt = if direct_turn {
        cleaned.to_string()
    } else {
        let wake_words = state.cfg.read().await.wake_words.clone();
        match strip_wake_word(cleaned, &wake_words) {
            Some(rest) if rest.is_empty() => {
                // Wake word heard cleanly with no question yet — perk up and listen!
                state.log("wake", format!("Wake word heard ({}ms): {:?}", t0.elapsed().as_millis(), cleaned)).await;
                state.set_mode(AutonomyMode::Listening).await;
                state.set_face(Emotion::Listening, Some("YES?".to_string()), (0.0, -0.15)).await;
                state.play_chirp(ChirpPreset::Listening).await;
                state.send_body_cmd(BodyCommand::SetLeds {
                    front: [0, 220, 255],
                    middle: [0, 140, 255],
                    back: [0, 70, 200],
                }).await;
                return true;
            }
            Some(rest) => {
                state.log("wake", format!("Wake+command ({}ms): {}", t0.elapsed().as_millis(), rest)).await;
                state.play_chirp(ChirpPreset::Ack).await;
                rest
            }
            None => return false,
        }
    };

    process_user_prompt(state, &prompt).await;
    false
}

/// Process a spoken or text prompt: check local robot intent first, else ask Familiar/LLM and speak reply.
pub async fn process_user_prompt(state: Arc<BrainState>, prompt: &str) -> String {
    state.log("user", prompt.to_string()).await;
    let lower = prompt.to_lowercase();

    // Instant local robot commands for ultra-low latency physical responsiveness
    if lower.contains("stop") && (lower.len() < 24 || lower.contains("vector stop")) {
        state.send_body_cmd(BodyCommand::EmergencyStop).await;
        state.set_mode(AutonomyMode::Idle).await;
        state.play_chirp(ChirpPreset::Ack).await;
        state.set_face(Emotion::Neutral, Some("STOPPED".to_string()), (0.0, 0.0)).await;
        return "Stopped!".to_string();
    }
    if lower.contains("go home") || lower.contains("go to your charger") || lower.contains("dock") {
        state.set_mode(AutonomyMode::ReturningHome).await;
        let msg = "Heading back to my charger!".to_string();
        state.speak_text(&msg, Emotion::Docking).await;
        state.set_mode(AutonomyMode::ReturningHome).await;
        return msg;
    }
    if lower.contains("explore") || lower.contains("roam") || lower.contains("look around") {
        let msg = "Ooh, let's explore!".to_string();
        state.speak_text(&msg, Emotion::Curious).await;
        state.set_mode(AutonomyMode::CuriousRoam).await;
        return msg;
    }
    if lower.contains("scan") && (lower.contains("room") || lower.contains("360") || lower.contains("around")) {
        let msg = "Scanning the room 360 degrees!".to_string();
        state.speak_text(&msg, Emotion::Curious).await;
        state.set_mode(AutonomyMode::Scan360).await;
        return msg;
    }
    if lower.starts_with("go to ") || lower.starts_with("find ") || lower.starts_with("go check ") {
        let target_q = lower
            .trim_start_matches("go to ")
            .trim_start_matches("go check ")
            .trim_start_matches("find ")
            .trim_start_matches("the ")
            .trim();
        let found = state.map.read().await.lookup_place(target_q);
        if let Some((label, gx, gy)) = found {
            let path = state.map.read().await.plan_path_mm(gx, gy);
            *state.nav_waypoints.write().await = path.into();
            let msg = format!("Heading over to {}!", label);
            state.speak_text(&msg, Emotion::Happy).await;
            state.set_mode(AutonomyMode::Navigating).await;
            return msg;
        }
    }
    if lower.contains("calibrate cliff") || lower.contains("dark floor") {
        state.send_body_cmd(BodyCommand::CalibrateCliffs).await;
        let msg = "Calibrating my cliff sensors for this floor.".to_string();
        state.speak_text(&msg, Emotion::Happy).await;
        return msg;
    }
    if lower.contains("what do you see") || lower.contains("describe what you see") {
        if state.ai.is_vlm_configured() {
            state.set_mode(AutonomyMode::Thinking).await;
            state.set_face(Emotion::Curious, Some("LOOKING...".to_string()), (0.0, -0.1)).await;
            state.play_chirp(ChirpPreset::Curious).await;
            let jpeg = state.latest_jpeg.read().await.1.clone();
            if !jpeg.is_empty() {
                if let Ok(obs) = state.ai.describe_scene(&jpeg).await {
                    let ts = crate::state::now_ms();
                    {
                        let mut map = state.map.write().await;
                        if let Some(ref r) = obs.room {
                            map.add_room_annotation(r.clone(), obs.caption.clone(), ts);
                        }
                        for obj in &obs.objects {
                            map.record_object(obj.clone(), obs.room.clone(), ts);
                        }
                    }
                    state.save_map().await;
                    state.log("vlm", format!("Saw: {} (room={:?}, objects={:?})", obs.caption, obs.room, obs.objects)).await;
                    state.speak_text(&obs.caption, obs.emotion).await;
                    return obs.caption;
                }
            }
        }
    }

    // Standard Familiar / LLM conversation turn — inject live spatial world model when question is spatial!
    let is_spatial_q = [
        "where", "room", "map", "house", "big", "size", "dimension", "remember",
        "saw", "seen", "object", "chair", "table", "kitchen", "living", "dining",
        "hazard", "cliff", "charger", "around you",
    ]
    .iter()
    .any(|kw| lower.contains(kw));
    let full_prompt = if is_spatial_q {
        let ctx = state.map.read().await.world_context_prompt();
        format!("[{}] User asks: {}", ctx, prompt)
    } else {
        prompt.to_string()
    };

    state.set_mode(AutonomyMode::Thinking).await;
    state.set_face(Emotion::Thinking, Some("THINKING...".to_string()), (0.2, -0.25)).await;
    state.play_chirp(ChirpPreset::Thinking).await;

    match state.ai.ask(&full_prompt).await {
        Ok(reply) => {
            state.log("vector", reply.text.clone()).await;
            state.speak_text(&reply.text, reply.emotion).await;
            reply.text
        }
        Err(e) => {
            let msg = format!("Brain error: {}", e);
            state.log("error", msg.clone()).await;
            state.play_chirp(ChirpPreset::Error).await;
            state.set_face(Emotion::Alert, Some("AI ERROR".to_string()), (0.0, 0.0)).await;
            state.set_mode(AutonomyMode::Idle).await;
            msg
        }
    }
}

fn strip_wake_word(text: &str, wake_words: &[String]) -> Option<String> {
    let lower = text.to_lowercase();
    let clean: String = lower
        .chars()
        .map(|c| if c.is_alphanumeric() || c.is_whitespace() { c } else { ' ' })
        .collect();
    let trimmed = clean.trim();
    for ww in wake_words {
        if let Some(pos) = trimmed.find(ww.as_str()) {
            // Wake word must appear near the beginning of the utterance
            if pos <= 12 {
                let after = trimmed[pos + ww.len()..].trim();
                return Some(after.to_string());
            }
        }
    }
    None
}

fn is_hallucinated_silence(s: &str) -> bool {
    let l = s.trim().to_lowercase();
    l.len() < 2
        || l == "you"
        || l == "thank you."
        || l == "thank you"
        || l == "thanks for watching."
        || l.starts_with('[')
        || l.starts_with('(')
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wake_word_stripping_handles_single_and_chained_utterances() {
        let wws = vec!["hey vector".to_string(), "vector".to_string(), "hey victor".to_string()];
        assert_eq!(strip_wake_word("Hey Vector!", &wws), Some(String::new()));
        assert_eq!(
            strip_wake_word("Hey Vector, what is the weather today?", &wws),
            Some("what is the weather today".to_string())
        );
        assert_eq!(
            strip_wake_word("Hey Victor go home", &wws),
            Some("go home".to_string())
        );
        assert_eq!(strip_wake_word("hello world how are you", &wws), None);
        assert!(is_hallucinated_silence("Thank you."));
        assert!(!is_hallucinated_silence("go home"));
    }
}
