use crate::audio_util::{normalize_mic_pcm, pcm_rms};
use crate::state::{AutonomyMode, BrainState};
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::sync::mpsc;
use tokio::task::{JoinError, JoinHandle};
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
    // After a tap or a bare wake word he waits for the person to start talking. `heard_speech`
    // turns true at the first voice after `listen_grace_until` (his own chirp is not a voice).
    let mut heard_speech = false;
    let mut listen_grace_until = Instant::now();
    let mut followups = 0u32;
    // In-flight STT/LLM/TTS turn. It runs as its own task so taps stay responsive meanwhile.
    let mut turn: Option<JoinHandle<bool>> = None;

    loop {
        tokio::select! {
            Some(()) = touch_rx.recv() => {
                if state.call.is_active_or_ringing() {
                    continue;
                }
                // Cancel any in-flight turn, stop ongoing speech and immediately open the listening window
                if let Some(handle) = turn.take() {
                    handle.abort();
                }
                state.send_body_cmd(BodyCommand::ClearAudio).await;
                *state.speaking_mute_until.write().await = Instant::now();
                active_capture = true;
                forced_listen = true;
                capture_buf.clear();
                pre_roll.clear();
                capture_started_at = Instant::now();
                last_voice_at = Instant::now();
                heard_speech = false;
                listen_grace_until = Instant::now() + LISTEN_CHIRP_GRACE;
                state.enter_transient_mode(AutonomyMode::Listening).await;
                state.set_face(Emotion::Listening, Some("LISTENING...".to_string()), (0.0, -0.1)).await;
                state.send_body_cmd(BodyCommand::SetLeds {
                    front: [0, 180, 255],
                    middle: [0, 120, 255],
                    back: [0, 60, 200],
                }).await;
                state.log("voice", "Back-touch tap: listening for command").await;
            }
            res = wait_turn(&mut turn), if turn.is_some() => {
                turn = None;
                // Anything heard while the turn was running is stale: start from a clean slate
                pre_roll.clear();
                capture_buf.clear();
                // A run of follow-ups without the wake word is capped, so a television cannot
                // keep a conversation going by itself
                let res = match res {
                    Ok(true) if followups >= MAX_FOLLOWUPS => {
                        state.set_face(Emotion::Neutral, None, (0.0, 0.0)).await;
                        state.restore_mode().await;
                        Ok(false)
                    }
                    other => other,
                };
                followups = if matches!(res, Ok(true)) { followups + 1 } else { 0 };
                match res {
                    Ok(true) => {
                        // Wake word only: keep listening for the actual question
                        last_wake_prompt_at = Some(Instant::now());
                        active_capture = true;
                        forced_listen = true;
                        capture_started_at = Instant::now();
                        last_voice_at = Instant::now();
                        heard_speech = false;
                        listen_grace_until = Instant::now() + LISTEN_CHIRP_GRACE;
                    }
                    Ok(false) => {}
                    Err(e) => {
                        if !e.is_cancelled() {
                            state.log("voice", format!("Voice turn failed: {}", e)).await;
                            state.restore_mode().await;
                        }
                    }
                }
            }
            Some(chunk) = mic_rx.recv() => {
                // Never listen or trigger wake-word while a call is ringing or active
                if state.call.is_active_or_ringing() {
                    active_capture = false;
                    forced_listen = false;
                    capture_buf.clear();
                    pre_roll.clear();
                    continue;
                }
                // Discard mic audio that arrives while a turn is being processed / spoken
                if turn.is_some() {
                    pre_roll.clear();
                    continue;
                }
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
                            heard_speech = true;
                        }
                    }
                } else {
                    capture_buf.extend_from_slice(&chunk);
                    if is_speech && Instant::now() >= listen_grace_until {
                        last_voice_at = Instant::now();
                        heard_speech = true;
                    }

                    let elapsed = capture_started_at.elapsed();
                    let silence = last_voice_at.elapsed();
                    let done = if !forced_listen {
                        // Started by a sound: a short phrase that may hold the wake word
                        (elapsed >= Duration::from_millis(420) && silence >= Duration::from_millis(520))
                            || elapsed >= Duration::from_secs(6)
                    } else if !heard_speech {
                        // Nobody has spoken yet: keep the window open
                        elapsed >= LISTEN_WAIT_FOR_SPEECH
                    } else {
                        // A request is being spoken: allow a thinking pause mid-sentence
                        silence >= LISTEN_END_SILENCE || elapsed >= Duration::from_secs(20)
                    };
                    if done {
                        let audio = std::mem::take(&mut capture_buf);
                        let was_forced = forced_listen;
                        active_capture = false;
                        forced_listen = false;
                        last_wake_prompt_at = None;

                        if audio.len() < 4800 || !heard_speech {
                            if was_forced {
                                state.set_face(Emotion::Neutral, None, (0.0, 0.0)).await;
                                state.restore_mode().await;
                            }
                            continue;
                        }

                        let normalized = normalize_mic_pcm(&audio);
                        let st = Arc::clone(&state);
                        // Run the turn off-loop; its result is picked up by the `wait_turn` branch
                        turn = Some(tokio::spawn(handle_utterance(st, normalized, was_forced)));
                    }
                }
            }
            else => break,
        }
    }
}

/// Longest run of turns that continue without the wake word or a tap.
const MAX_FOLLOWUPS: u32 = 4;
/// His own "listening" chirp, or the tail of his own sentence, must not count as the person
/// starting to speak.
const LISTEN_CHIRP_GRACE: Duration = Duration::from_millis(700);
/// How long he waits for a request to begin after a tap or a bare wake word.
const LISTEN_WAIT_FOR_SPEECH: Duration = Duration::from_secs(6);
/// Silence that ends a request once it has begun.
const LISTEN_END_SILENCE: Duration = Duration::from_millis(1100);

/// Resolves when the in-flight turn task finishes; pends forever when there is none.
async fn wait_turn(turn: &mut Option<JoinHandle<bool>>) -> Result<bool, JoinError> {
    match turn.as_mut() {
        Some(handle) => handle.await,
        None => std::future::pending().await,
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
                state.restore_mode().await;
            }
            return false;
        }
    };

    let cleaned = transcript.trim();
    if cleaned.is_empty() || is_hallucinated_silence(cleaned) {
        if direct_turn {
            state.set_face(Emotion::Neutral, None, (0.0, 0.0)).await;
            state.restore_mode().await;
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
                state.enter_transient_mode(AutonomyMode::Listening).await;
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

    let reply = process_user_prompt(Arc::clone(&state), &prompt).await;
    if ends_with_question(&reply) && is_resting_mode(*state.mode.read().await) {
        // He asked something back: listen for the answer without needing the wake word again
        state.enter_transient_mode(AutonomyMode::Listening).await;
        state.set_face(Emotion::Listening, None, (0.0, -0.1)).await;
        state.send_body_cmd(BodyCommand::SetLeds {
            front: [0, 220, 255],
            middle: [0, 140, 255],
            back: [0, 70, 200],
        }).await;
        return true;
    }
    false
}

/// True when a spoken reply finishes on a question, so an answer is expected.
fn ends_with_question(reply: &str) -> bool {
    reply
        .trim_end_matches(|c: char| c.is_whitespace() || matches!(c, '"' | '\'' | ')' | '*'))
        .ends_with('?')
}

/// Modes in which he is not busy with a drive, so waiting for an answer interrupts nothing.
fn is_resting_mode(mode: AutonomyMode) -> bool {
    matches!(mode, AutonomyMode::Idle | AutonomyMode::Charging | AutonomyMode::QuietSleep)
}

/// Robot commands recognised locally (no LLM round trip), matched on whole words.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LocalIntent {
    Stop,
    GoHome,
    Explore,
    Scan,
    CalibrateCliffs,
    DescribeScene,
    /// A question about what is in front of the camera right now
    Look,
}

/// Lowercased alphanumeric words of `text` (every other character is a separator).
fn tokenize(text: &str) -> Vec<String> {
    text.to_lowercase()
        .split(|c: char| !c.is_alphanumeric())
        .filter(|w| !w.is_empty())
        .map(|w| w.to_string())
        .collect()
}

/// Index of the first whole-word occurrence of `phrase` in `tokens`.
fn find_phrase(tokens: &[String], phrase: &[String]) -> Option<usize> {
    if phrase.is_empty() || phrase.len() > tokens.len() {
        return None;
    }
    (0..=tokens.len() - phrase.len()).find(|&i| tokens[i..i + phrase.len()] == *phrase)
}

/// Whole-word (word-boundary) phrase match: "dock" matches "please dock" but not "doctor".
fn has_phrase(tokens: &[String], phrase: &str) -> bool {
    find_phrase(tokens, &tokenize(phrase)).is_some()
}

fn local_intent(prompt: &str) -> Option<LocalIntent> {
    let tokens = tokenize(prompt);
    let has = |p: &str| has_phrase(&tokens, p);

    if has("stop") && (prompt.trim().len() < 24 || has("vector stop")) {
        return Some(LocalIntent::Stop);
    }
    if has("go home") || has("go to your charger") || has("dock") {
        return Some(LocalIntent::GoHome);
    }
    if has("explore") || has("roam") || has("look around") {
        return Some(LocalIntent::Explore);
    }
    if has("scan") && (has("room") || has("360") || has("around")) {
        return Some(LocalIntent::Scan);
    }
    if has("calibrate cliff") || has("calibrate cliffs") || has("dark floor") {
        return Some(LocalIntent::CalibrateCliffs);
    }
    if has("what do you see") || has("describe what you see") {
        return Some(LocalIntent::DescribeScene);
    }
    const LOOK_PHRASES: [&str; 22] = [
        "look at this", "look at that", "look at my", "look at me", "look here",
        "look what i", "what is this", "what is that", "what s this", "what s that",
        "whats this", "whats that", "what am i holding", "what am i wearing",
        "what color is this", "what colour is this", "can you see", "do you see",
        "who is this", "read this", "what does this say", "how many fingers",
    ];
    if LOOK_PHRASES.iter().any(|p| has(p)) {
        return Some(LocalIntent::Look);
    }
    None
}

/// Process a spoken or text prompt: check local robot intent first, else ask Familiar/LLM and speak reply.
pub async fn process_user_prompt(state: Arc<BrainState>, prompt: &str) -> String {
    state.log("user", prompt.to_string()).await;
    let lower = prompt.to_lowercase();
    let intent = local_intent(&lower);

    // Instant local robot commands for ultra-low latency physical responsiveness.
    // "Stop" never waits behind another conversational turn.
    if intent == Some(LocalIntent::Stop) {
        state.send_body_cmd(BodyCommand::EmergencyStop).await;
        state.set_mode(AutonomyMode::Idle).await;
        state.play_chirp(ChirpPreset::Ack).await;
        state.set_face(Emotion::Neutral, Some("STOPPED".to_string()), (0.0, 0.0)).await;
        return "Stopped!".to_string();
    }

    // One conversational turn at a time (/api/ask vs voice turns)
    let _turn = state.turn_lock.lock().await;
    let reply = run_prompt_turn(&state, prompt, &lower, intent).await;
    // Resume whatever autonomy mode the Listening/Thinking phase interrupted (no-op if the turn
    // itself selected a new mode such as roam or navigation)
    state.restore_mode().await;
    reply
}

async fn run_prompt_turn(
    state: &Arc<BrainState>,
    prompt: &str,
    lower: &str,
    intent: Option<LocalIntent>,
) -> String {
    if intent == Some(LocalIntent::GoHome) {
        state.set_mode(AutonomyMode::ReturningHome).await;
        let msg = "Heading back to my charger!".to_string();
        state.speak_text(&msg, Emotion::Docking).await;
        return msg;
    }
    if intent == Some(LocalIntent::Explore) {
        let msg = "Ooh, let's explore!".to_string();
        state.speak_text(&msg, Emotion::Curious).await;
        state.set_mode(AutonomyMode::CuriousRoam).await;
        return msg;
    }
    if intent == Some(LocalIntent::Scan) {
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
    if intent == Some(LocalIntent::CalibrateCliffs) {
        state.send_body_cmd(BodyCommand::CalibrateCliffs).await;
        let msg = "Calibrating my cliff sensors for this floor.".to_string();
        state.speak_text(&msg, Emotion::Happy).await;
        return msg;
    }
    if intent == Some(LocalIntent::DescribeScene) {
        if state.ai.is_vlm_configured() {
            state.enter_transient_mode(AutonomyMode::Thinking).await;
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

    if intent == Some(LocalIntent::Look) && state.ai.is_vlm_configured() {
        state.enter_transient_mode(AutonomyMode::Thinking).await;
        state.set_face(Emotion::Curious, Some("LOOKING...".to_string()), (0.0, -0.1)).await;
        state.play_chirp(ChirpPreset::Curious).await;
        // Use a picture taken after the question, so "this" is what is being held up now
        let asked_at = Instant::now();
        let mut jpeg = Vec::new();
        for _ in 0..12 {
            {
                let latest = state.latest_jpeg.read().await;
                if !latest.1.is_empty() && latest.2 >= asked_at {
                    jpeg = latest.1.clone();
                    break;
                }
            }
            tokio::time::sleep(Duration::from_millis(100)).await;
        }
        if jpeg.is_empty() {
            jpeg = state.latest_jpeg.read().await.1.clone();
        }
        let msg = if jpeg.is_empty() {
            "I can't see anything right now.".to_string()
        } else {
            match state.ai.answer_about_image(&jpeg, prompt).await {
                Ok(answer) => answer,
                Err(e) => {
                    state.log("error", format!("Look failed: {:#}", e)).await;
                    "I couldn't work out what I'm looking at. Can you show me again?".to_string()
                }
            }
        };
        state.log("vector", format!("(looked) {}", msg)).await;
        state.speak_text(&msg, Emotion::Curious).await;
        return msg;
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
        let mut ctx = state.map.read().await.world_context_prompt();
        let home_ctx = state.ai.home_profile().familiar_context();
        if !home_ctx.is_empty() {
            ctx.push(' ');
            ctx.push_str(&home_ctx);
        }
        format!("[{}] User asks: {}", ctx, prompt)
    } else {
        prompt.to_string()
    };
    let frame = state.cfg.read().await.robot_frame.clone();
    let full_prompt = if frame.trim().is_empty() {
        full_prompt
    } else {
        format!("[{}] {}", frame.trim(), full_prompt)
    };

    state.enter_transient_mode(AutonomyMode::Thinking).await;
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
            msg
        }
    }
}

fn strip_wake_word(text: &str, wake_words: &[String]) -> Option<String> {
    let tokens = tokenize(text);
    for ww in wake_words {
        let ww_tokens = tokenize(ww);
        // Whole-word match only: "vector" must not fire on "vectors" or "convector"
        if let Some(idx) = find_phrase(&tokens, &ww_tokens) {
            // Wake word must appear near the beginning of the utterance
            let char_pos: usize = tokens[..idx].iter().map(|t| t.len() + 1).sum();
            if char_pos <= 12 {
                return Some(tokens[idx + ww_tokens.len()..].join(" "));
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

    #[test]
    fn wake_word_requires_word_boundaries() {
        let wws = vec!["hey vector".to_string(), "vector".to_string()];
        // Substrings of longer words are not the wake word
        assert_eq!(strip_wake_word("Vectors are fun in maths", &wws), None);
        assert_eq!(strip_wake_word("The convector heater is on", &wws), None);
        // Punctuation still counts as a boundary
        assert_eq!(strip_wake_word("Vector: stop", &wws), Some("stop".to_string()));
        assert_eq!(strip_wake_word("ok, vector... dock", &wws), Some("dock".to_string()));
        // Wake word far into the sentence is ignored
        assert_eq!(
            strip_wake_word("I was telling my friend about vector yesterday", &wws),
            None
        );
    }

    #[test]
    fn local_intents_match_whole_words_only() {
        assert_eq!(local_intent("dock"), Some(LocalIntent::GoHome));
        assert_eq!(local_intent("please dock now"), Some(LocalIntent::GoHome));
        assert_eq!(local_intent("Go home!"), Some(LocalIntent::GoHome));
        assert_eq!(local_intent("call the doctor"), None);
        assert_eq!(local_intent("what is a docker container"), None);

        assert_eq!(local_intent("stop"), Some(LocalIntent::Stop));
        assert_eq!(local_intent("Vector, stop!"), Some(LocalIntent::Stop));
        assert_eq!(local_intent("unstoppable"), None);
        assert_eq!(local_intent("nonstop"), None);

        assert_eq!(local_intent("explore"), Some(LocalIntent::Explore));
        assert_eq!(local_intent("look around"), Some(LocalIntent::Explore));
        assert_eq!(local_intent("tell me about roaming charges"), None);

        assert!(ends_with_question("Did it land on heads or tails?"));
        assert!(ends_with_question("What's your favourite? \""));
        assert!(!ends_with_question("Is it? I think so."));
        assert!(!ends_with_question(""));

        assert_eq!(local_intent("look at this"), Some(LocalIntent::Look));
        assert_eq!(local_intent("hey, what's this?"), Some(LocalIntent::Look));
        assert_eq!(local_intent("can you see my drawing"), Some(LocalIntent::Look));
        assert_eq!(local_intent("look around"), Some(LocalIntent::Explore));
        assert_eq!(local_intent("what is thistle"), None);
        assert_eq!(local_intent("what do you see"), Some(LocalIntent::DescribeScene));

        assert_eq!(local_intent("scan the room"), Some(LocalIntent::Scan));
        assert_eq!(local_intent("scandinavian rooms"), None);

        assert_eq!(local_intent("calibrate cliffs"), Some(LocalIntent::CalibrateCliffs));
        assert_eq!(local_intent("calibrate cliff sensors"), Some(LocalIntent::CalibrateCliffs));
        assert_eq!(local_intent("What do you see?"), Some(LocalIntent::DescribeScene));
        assert_eq!(local_intent("how tall is mount everest"), None);
    }
}
