use crate::audio_util::{decode_wav_to_32k_mono, encode_wav_16k_mono};
use crate::config::{BrainConfig, HomeProfile};
use anyhow::{bail, Context, Result};
use base64::Engine;
use reqwest::multipart;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::sync::Arc;
use tokio::sync::Mutex;
use vector_proto::Emotion;

#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct ChatReply {
    pub text: String,
    pub emotion: Emotion,
    pub conversation_id: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AttentionItem {
    pub title: String,
    pub detail: String,
}

#[derive(Debug, Clone)]
pub struct SceneObservation {
    pub caption: String,
    pub emotion: Emotion,
    pub room: Option<String>,
    pub objects: Vec<String>,
}

#[derive(Clone)]
pub struct AiBridge {
    cfg: BrainConfig,
    home_profile: HomeProfile,
    familiar_http: Option<reqwest::Client>,
    plain_http: reqwest::Client,
    conversation_id: Arc<Mutex<Option<String>>>,
}

impl AiBridge {
    pub fn new(cfg: BrainConfig) -> Result<Self> {
        let profile_path = cfg.data_dir.join("home_profile.json");
        let home_profile = HomeProfile::load(&profile_path);
        if !home_profile.is_empty() {
            eprintln!(
                "[home] Loaded home_profile.json ({} rooms, {} hazards, {} notes)",
                home_profile.rooms.len(),
                home_profile.hazards.len(),
                home_profile.household_notes.len()
            );
        }
        let plain_http = reqwest::Client::builder()
            .timeout(std::time::Duration::from_secs(60))
            .build()?;

        let familiar_http = if let Some(ref base) = cfg.familiar_url {
            let mut builder = reqwest::Client::builder()
                .timeout(std::time::Duration::from_secs(90));
            if let Some(ref ca_path) = cfg.familiar_ca_cert {
                if let Ok(pem) = std::fs::read(ca_path) {
                    if let Ok(cert) = reqwest::Certificate::from_pem(&pem) {
                        builder = builder.add_root_certificate(cert);
                    }
                }
            }
            if let Some(ref resolve_ip) = cfg.familiar_resolve_ip {
                if let Ok(parsed) = reqwest::Url::parse(base) {
                    if let (Some(host), Ok(ip)) = (parsed.host_str(), resolve_ip.parse::<std::net::IpAddr>()) {
                        let port = parsed.port_or_known_default().unwrap_or(443);
                        builder = builder.resolve(host, std::net::SocketAddr::new(ip, port));
                    }
                }
            }
            Some(builder.build()?)
        } else {
            None
        };

        Ok(Self {
            cfg,
            home_profile,
            familiar_http,
            plain_http,
            conversation_id: Arc::new(Mutex::new(None)),
        })
    }

    pub fn home_profile(&self) -> &HomeProfile {
        &self.home_profile
    }

    pub fn is_stt_configured(&self) -> bool {
        (self.cfg.familiar_url.is_some() && self.cfg.familiar_token.is_some())
            || self.cfg.whisper_url.is_some()
    }

    pub fn is_llm_configured(&self) -> bool {
        (self.cfg.familiar_url.is_some() && self.cfg.familiar_token.is_some())
            || self.cfg.llm_url.is_some()
    }

    pub fn is_vlm_configured(&self) -> bool {
        self.cfg.vlm_url.is_some() || self.cfg.llm_url.is_some()
    }

    /// Transcribe 16 kHz mono PCM via Familiar (/v1/audio/transcriptions) or standalone Whisper.
    pub async fn transcribe_pcm16k(&self, pcm: &[i16]) -> Result<String> {
        let wav = encode_wav_16k_mono(pcm);

        if let (Some(http), Some(base), Some(tok)) = (
            &self.familiar_http,
            &self.cfg.familiar_url,
            &self.cfg.familiar_token,
        ) {
            let url = format!("{}/v1/audio/transcriptions", base.trim_end_matches('/'));
            let resp = http
                .post(&url)
                .bearer_auth(tok)
                .header("Content-Type", "audio/wav")
                .body(wav)
                .send()
                .await
                .context("familiar transcribe")?;
            if !resp.status().is_success() {
                bail!("familiar STT HTTP {}", resp.status());
            }
            let v: Value = resp.json().await?;
            return Ok(v["text"].as_str().unwrap_or("").trim().to_string());
        }

        if let Some(ref wurl) = self.cfg.whisper_url {
            let endpoint = if wurl.ends_with("/transcriptions") {
                wurl.clone()
            } else {
                format!("{}/v1/audio/transcriptions", wurl.trim_end_matches('/'))
            };
            let part = multipart::Part::bytes(wav)
                .file_name("audio.wav")
                .mime_str("audio/wav")?;
            let form = multipart::Form::new()
                .part("file", part)
                .text("model", "whisper-1")
                .text("language", "en");
            let resp = self
                .plain_http
                .post(&endpoint)
                .multipart(form)
                .send()
                .await
                .context("whisper transcribe")?;
            if !resp.status().is_success() {
                bail!("whisper STT HTTP {}", resp.status());
            }
            let v: Value = resp.json().await?;
            return Ok(v["text"].as_str().unwrap_or("").trim().to_string());
        }

        bail!("No STT backend configured (set VECTOR_FAMILIAR_URL or VECTOR_WHISPER_URL)")
    }

    /// Ask Familiar (or direct OpenAI-compatible LLM) and infer matching robot emotion.
    pub async fn ask(&self, prompt: &str) -> Result<ChatReply> {
        if let (Some(http), Some(base), Some(tok)) = (
            &self.familiar_http,
            &self.cfg.familiar_url,
            &self.cfg.familiar_token,
        ) {
            let conv_id = self.conversation_id.lock().await.clone();
            let url = format!("{}/v1/turns", base.trim_end_matches('/'));
            let body = json!({
                "text": prompt,
                "conversation_id": conv_id,
            });
            let resp = http
                .post(&url)
                .bearer_auth(tok)
                .json(&body)
                .send()
                .await
                .context("familiar /v1/turns")?;
            if !resp.status().is_success() {
                let status = resp.status();
                let txt = resp.text().await.unwrap_or_default();
                bail!("familiar turn HTTP {}: {}", status, txt);
            }
            let v: Value = resp.json().await?;
            let text = v["text"].as_str().unwrap_or("").trim().to_string();
            let new_conv = v["conversation_id"].as_str().map(|s| s.to_string());
            if new_conv.is_some() {
                *self.conversation_id.lock().await = new_conv.clone();
            }
            let emotion = infer_emotion(&text);
            return Ok(ChatReply {
                text,
                emotion,
                conversation_id: new_conv,
            });
        }

        if let Some(ref base) = self.cfg.llm_url {
            let endpoint = if base.ends_with("/chat/completions") {
                base.clone()
            } else {
                format!("{}/chat/completions", base.trim_end_matches('/'))
            };
            let mut req = self.plain_http.post(&endpoint).json(&json!({
                "model": self.cfg.llm_model,
                "messages": [
                    {"role": "system", "content": self.cfg.system_prompt},
                    {"role": "user", "content": prompt}
                ],
                "max_tokens": 220,
                "temperature": 0.7
            }));
            if let Some(ref key) = self.cfg.llm_api_key {
                req = req.bearer_auth(key);
            }
            let resp = req.send().await.context("LLM chat/completions")?;
            if !resp.status().is_success() {
                bail!("LLM HTTP {}", resp.status());
            }
            let v: Value = resp.json().await?;
            let text = v["choices"][0]["message"]["content"]
                .as_str()
                .unwrap_or("")
                .trim()
                .to_string();
            let emotion = infer_emotion(&text);
            return Ok(ChatReply {
                text,
                emotion,
                conversation_id: None,
            });
        }

        // Friendly offline fallback when no LLM is configured yet
        Ok(ChatReply {
            text: format!("I heard: {}. Connect Familiar or a local LLM to chat!", prompt),
            emotion: Emotion::Curious,
            conversation_id: None,
        })
    }

    /// Synthesize text to 32 kHz mono S16_LE PCM ready for Vector's ALSA speaker.
    pub async fn speak_to_pcm32k(&self, text: &str) -> Result<Vec<i16>> {
        let pcm = self.synthesize_pcm32k(text).await?;
        Ok(if self.cfg.voice_effect.eq_ignore_ascii_case("robot") {
            crate::audio_util::robot_voice(&pcm, 32000)
        } else {
            pcm
        })
    }

    async fn synthesize_pcm32k(&self, text: &str) -> Result<Vec<i16>> {
        if text.trim().is_empty() {
            return Ok(Vec::new());
        }

        if let (Some(http), Some(base), Some(tok)) = (
            &self.familiar_http,
            &self.cfg.familiar_url,
            &self.cfg.familiar_token,
        ) {
            let url = format!("{}/v1/audio/speech", base.trim_end_matches('/'));
            let resp = http
                .post(&url)
                .bearer_auth(tok)
                .json(&json!({
                    "text": text,
                    "voice": self.cfg.tts_voice
                }))
                .send()
                .await
                .context("familiar /v1/audio/speech")?;
            if !resp.status().is_success() {
                bail!("familiar TTS HTTP {}", resp.status());
            }
            let bytes = resp.bytes().await?;
            return decode_wav_to_32k_mono(&bytes);
        }

        if let Some(ref base) = self.cfg.tts_url {
            let endpoint = if base.ends_with("/speech") {
                base.clone()
            } else {
                format!("{}/v1/audio/speech", base.trim_end_matches('/'))
            };
            let resp = self
                .plain_http
                .post(&endpoint)
                .json(&json!({
                    "model": "kokoro",
                    "input": text,
                    "voice": self.cfg.tts_voice,
                    "response_format": "wav"
                }))
                .send()
                .await
                .context("TTS /v1/audio/speech")?;
            if !resp.status().is_success() {
                bail!("TTS HTTP {}", resp.status());
            }
            let bytes = resp.bytes().await?;
            return decode_wav_to_32k_mono(&bytes);
        }

        bail!("No TTS backend configured (set VECTOR_FAMILIAR_URL or VECTOR_TTS_URL)")
    }

    /// Answer a spoken question about what the camera sees right now ("look at this").
    /// Returns a short sentence or two meant to be said aloud.
    pub async fn answer_about_image(&self, jpeg: &[u8], question: &str) -> Result<String> {
        let base = self
            .cfg
            .vlm_url
            .as_ref()
            .or(self.cfg.llm_url.as_ref())
            .ok_or_else(|| anyhow::anyhow!("No VLM URL configured"))?;
        let endpoint = if base.ends_with("/chat/completions") {
            base.clone()
        } else {
            format!("{}/chat/completions", base.trim_end_matches('/'))
        };
        let b64 = base64::engine::general_purpose::STANDARD.encode(jpeg);
        let data_uri = format!("data:image/jpeg;base64,{}", b64);
        let hint = self.home_profile.vlm_prompt_hint();
        let sys_prompt = format!(
            "You are Vector, a small friendly home robot, looking through your own camera, which \
sits low to the floor. Someone, often a child, is showing you something or asking about what is \
in front of you. {} Answer what they asked in one or two short, warm spoken sentences. Say what \
you actually see; if you cannot make it out, say so and ask them to hold it closer or turn on a \
light. No lists, no markdown.",
            hint
        );
        let mut req = self.plain_http.post(&endpoint).json(&json!({
            "model": self.cfg.vlm_model,
            "messages": [
                {"role": "system", "content": sys_prompt},
                {
                    "role": "user",
                    "content": [
                        {"type": "text", "text": question},
                        {"type": "image_url", "image_url": {"url": data_uri}}
                    ]
                }
            ],
            "max_tokens": 140,
            "temperature": 0.4
        }));
        if let Some(ref key) = self.cfg.llm_api_key {
            req = req.bearer_auth(key);
        }
        let resp = req.send().await.context("VLM look request")?;
        if !resp.status().is_success() {
            bail!("VLM HTTP {}", resp.status());
        }
        let v: Value = resp.json().await?;
        let text = v["choices"][0]["message"]["content"]
            .as_str()
            .unwrap_or("")
            .trim()
            .to_string();
        if text.is_empty() {
            bail!("VLM gave an empty answer");
        }
        Ok(text)
    }

    /// Analyze a live JPEG frame with a local VLM for room & object semantic world modeling.
    pub async fn describe_scene(&self, jpeg: &[u8]) -> Result<SceneObservation> {
        let base = self
            .cfg
            .vlm_url
            .as_ref()
            .or(self.cfg.llm_url.as_ref())
            .ok_or_else(|| anyhow::anyhow!("No VLM URL configured"))?;
        let endpoint = if base.ends_with("/chat/completions") {
            base.clone()
        } else {
            format!("{}/chat/completions", base.trim_end_matches('/'))
        };

        let b64 = base64::engine::general_purpose::STANDARD.encode(jpeg);
        let data_uri = format!("data:image/jpeg;base64,{}", b64);

        let vlm_hint = self.home_profile.vlm_prompt_hint();
        let sys_prompt = if vlm_hint.is_empty() {
            "You are a tiny floor robot looking through your low-angle camera. \
Return ONLY compact JSON: {\"room\": \"kitchen|dining|living|office|hallway|bedroom or null\", \
\"objects\": [\"1 to 3 concrete visible objects like dining chair, table, rug, shoes, plushie\"], \
\"caption\": \"short 5-10 word observation\", \"emotion\": \"curious|happy|neutral|startled\"}"
                .to_string()
        } else {
            format!(
                "You are a tiny floor robot looking through your low-angle camera. {} \
Return ONLY compact JSON: {{\"room\": \"exact matching known room name or null\", \
\"objects\": [\"1 to 3 concrete visible objects or pets\"], \
\"caption\": \"short 5-10 word observation\", \"emotion\": \"curious|happy|neutral|startled\"}}",
                vlm_hint
            )
        };

        let mut req = self.plain_http.post(&endpoint).json(&json!({
            "model": self.cfg.vlm_model,
            "messages": [
                {
                    "role": "system",
                    "content": sys_prompt
                },
                {
                    "role": "user",
                    "content": [
                        {"type": "text", "text": "What room and objects do you see right now?"},
                        {"type": "image_url", "image_url": {"url": data_uri}}
                    ]
                }
            ],
            "max_tokens": 120,
            "temperature": 0.25
        }));
        if let Some(ref key) = self.cfg.llm_api_key {
            req = req.bearer_auth(key);
        }

        let resp = req.send().await.context("VLM scene request")?;
        if !resp.status().is_success() {
            bail!("VLM HTTP {}", resp.status());
        }
        let v: Value = resp.json().await?;
        let raw = v["choices"][0]["message"]["content"]
            .as_str()
            .unwrap_or("")
            .trim();

        if let Some(start) = raw.find('{') {
            if let Some(end) = raw.rfind('}') {
                if let Ok(parsed) = serde_json::from_str::<Value>(&raw[start..=end]) {
                    let caption = parsed["caption"].as_str().unwrap_or(raw).to_string();
                    let room = parsed["room"]
                        .as_str()
                        .filter(|s| !s.is_empty() && *s != "null")
                        .map(|s| s.to_string());
                    let objects: Vec<String> = parsed["objects"]
                        .as_array()
                        .map(|arr| {
                            arr.iter()
                                .filter_map(|x| x.as_str().map(|s| s.trim().to_string()))
                                .filter(|s| !s.is_empty())
                                .take(4)
                                .collect()
                        })
                        .unwrap_or_default();
                    let emotion = match parsed["emotion"].as_str().unwrap_or("curious") {
                        "happy" => Emotion::Happy,
                        "startled" => Emotion::Startled,
                        "neutral" => Emotion::Neutral,
                        _ => Emotion::Curious,
                    };
                    return Ok(SceneObservation {
                        caption,
                        emotion,
                        room,
                        objects,
                    });
                }
            }
        }
        Ok(SceneObservation {
            caption: raw.chars().take(80).collect(),
            emotion: Emotion::Curious,
            room: None,
            objects: Vec::new(),
        })
    }

    /// Poll Familiar's SIDE2 attention endpoint if configured.
    pub async fn poll_familiar_attention(&self) -> Result<Vec<AttentionItem>> {
        let (Some(http), Some(base), Some(tok)) = (
            &self.familiar_http,
            &self.cfg.familiar_url,
            &self.cfg.familiar_token,
        ) else {
            return Ok(Vec::new());
        };
        let url = format!("{}/v1/agents/attention", base.trim_end_matches('/'));
        let resp = http.get(&url).bearer_auth(tok).send().await?;
        if !resp.status().is_success() {
            return Ok(Vec::new());
        }
        let v: Value = resp.json().await?;
        let mut items = Vec::new();
        if let Some(arr) = v["items"].as_array().or_else(|| v.as_array()) {
            for item in arr {
                let title = item["title"]
                    .as_str()
                    .or_else(|| item["session"].as_str())
                    .unwrap_or("Agent needs input")
                    .to_string();
                let detail = item["summary"]
                    .as_str()
                    .or_else(|| item["question"].as_str())
                    .unwrap_or("")
                    .to_string();
                items.push(AttentionItem { title, detail });
            }
        }
        Ok(items)
    }
}

pub fn infer_emotion(text: &str) -> Emotion {
    let lower = text.to_lowercase();
    if lower.contains("!") || lower.contains("happy") || lower.contains("awesome") || lower.contains("great") {
        Emotion::Happy
    } else if lower.contains("?") || lower.contains("curious") || lower.contains("interesting") {
        Emotion::Curious
    } else if lower.contains("alert") || lower.contains("warning") || lower.contains("urgent") {
        Emotion::Alert
    } else if lower.contains("sleep") || lower.contains("goodnight") || lower.contains("tired") {
        Emotion::Sleepy
    } else {
        Emotion::Speaking
    }
}
