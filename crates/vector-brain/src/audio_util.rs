use anyhow::{bail, Result};

/// Encode 16 kHz mono S16_LE samples into a standard RIFF WAV byte buffer.
pub fn encode_wav_16k_mono(samples: &[i16]) -> Vec<u8> {
    let data_bytes = (samples.len() * 2) as u32;
    let mut out = Vec::with_capacity(44 + data_bytes as usize);
    out.extend_from_slice(b"RIFF");
    out.extend_from_slice(&(36 + data_bytes).to_le_bytes());
    out.extend_from_slice(b"WAVE");
    out.extend_from_slice(b"fmt ");
    out.extend_from_slice(&16u32.to_le_bytes()); // PCM chunk size
    out.extend_from_slice(&1u16.to_le_bytes()); // PCM format
    out.extend_from_slice(&1u16.to_le_bytes()); // mono
    out.extend_from_slice(&16000u32.to_le_bytes()); // sample rate
    out.extend_from_slice(&(16000u32 * 2).to_le_bytes()); // byte rate
    out.extend_from_slice(&2u16.to_le_bytes()); // block align
    out.extend_from_slice(&16u16.to_le_bytes()); // bits per sample
    out.extend_from_slice(b"data");
    out.extend_from_slice(&data_bytes.to_le_bytes());
    for &s in samples {
        out.extend_from_slice(&s.to_le_bytes());
    }
    out
}

/// Decode a RIFF WAV (16-bit PCM or 32-bit float, mono or stereo) and resample to 32 kHz mono i16.
pub fn decode_wav_to_32k_mono(wav: &[u8]) -> Result<Vec<i16>> {
    if wav.len() < 44 || &wav[0..4] != b"RIFF" || &wav[8..12] != b"WAVE" {
        bail!("invalid WAV header");
    }

    let mut pos = 12usize;
    let mut audio_fmt: u16 = 1;
    let mut channels: u16 = 1;
    let mut sample_rate: u32 = 24000;
    let mut bits_per_sample: u16 = 16;
    let mut data_slice: Option<&[u8]> = None;

    while pos + 8 <= wav.len() {
        let id = &wav[pos..pos + 4];
        let size = u32::from_le_bytes([wav[pos + 4], wav[pos + 5], wav[pos + 6], wav[pos + 7]]) as usize;
        pos += 8;
        let end = (pos + size).min(wav.len());
        if id == b"fmt " && end >= pos + 16 {
            audio_fmt = u16::from_le_bytes([wav[pos], wav[pos + 1]]);
            channels = u16::from_le_bytes([wav[pos + 2], wav[pos + 3]]).max(1);
            sample_rate = u32::from_le_bytes([wav[pos + 4], wav[pos + 5], wav[pos + 6], wav[pos + 7]]).max(8000);
            bits_per_sample = u16::from_le_bytes([wav[pos + 14], wav[pos + 15]]);
        } else if id == b"data" {
            // Handle streaming WAV headers where size is 0 or 0xFFFFFFFF
            let actual_end = if size == 0 || size == 0xFFFF_FFFF || pos + size > wav.len() {
                wav.len()
            } else {
                pos + size
            };
            data_slice = Some(&wav[pos..actual_end]);
            break;
        }
        pos = end + (size & 1);
    }

    let data = data_slice.ok_or_else(|| anyhow::anyhow!("WAV missing data chunk"))?;
    let mut mono_f32 = Vec::new();
    let ch = channels as usize;

    match (audio_fmt, bits_per_sample) {
        (1, 16) => {
            let frame_bytes = 2 * ch;
            mono_f32.reserve(data.len() / frame_bytes);
            for frame in data.chunks_exact(frame_bytes) {
                let mut sum = 0.0f32;
                for c in 0..ch {
                    let s = i16::from_le_bytes([frame[c * 2], frame[c * 2 + 1]]) as f32 / 32768.0;
                    sum += s;
                }
                mono_f32.push(sum / (ch as f32));
            }
        }
        (3, 32) => {
            let frame_bytes = 4 * ch;
            mono_f32.reserve(data.len() / frame_bytes);
            for frame in data.chunks_exact(frame_bytes) {
                let mut sum = 0.0f32;
                for c in 0..ch {
                    let s = f32::from_le_bytes([
                        frame[c * 4],
                        frame[c * 4 + 1],
                        frame[c * 4 + 2],
                        frame[c * 4 + 3],
                    ]);
                    sum += s;
                }
                mono_f32.push(sum / (ch as f32));
            }
        }
        _ => bail!("unsupported WAV format={} bits={}", audio_fmt, bits_per_sample),
    }

    if mono_f32.is_empty() {
        return Ok(Vec::new());
    }

    // Linear-interpolation resample to 32,000 Hz with mild loudness boost for Vector's small speaker
    let target_rate = 32000.0f64;
    let src_rate = sample_rate as f64;
    let out_len = ((mono_f32.len() as f64) * target_rate / src_rate).round() as usize;
    let mut out = Vec::with_capacity(out_len);
    for i in 0..out_len {
        let src_pos = (i as f64) * src_rate / target_rate;
        let idx = src_pos.floor() as usize;
        let frac = (src_pos - idx as f64) as f32;
        let s0 = mono_f32[idx.min(mono_f32.len() - 1)];
        let s1 = mono_f32[(idx + 1).min(mono_f32.len() - 1)];
        let s = (s0 + (s1 - s0) * frac) * 0.92;
        out.push((s.clamp(-1.0, 1.0) * 32767.0) as i16);
    }
    Ok(out)
}

/// Compute normalized RMS energy [0..1] of an i16 PCM slice.
pub fn pcm_rms(samples: &[i16]) -> f32 {
    if samples.is_empty() {
        return 0.0;
    }
    let mut sum = 0.0f64;
    for &s in samples {
        let v = (s as f64) / 32768.0;
        sum += v * v;
    }
    (sum / (samples.len() as f64)).sqrt() as f32
}

/// Apply automatic gain normalization to mic audio so quiet far-field speech transcribes cleanly.
pub fn normalize_mic_pcm(samples: &[i16]) -> Vec<i16> {
    let peak = samples.iter().map(|s| s.saturating_abs()).max().unwrap_or(0) as f32;
    if peak < 150.0 {
        return samples.to_vec();
    }
    let gain = (22000.0 / peak).clamp(1.0, 12.0);
    samples
        .iter()
        .map(|&s| ((s as f32) * gain).clamp(-32768.0, 32767.0) as i16)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wav_encode_and_resample_16k_to_32k_roundtrip() {
        let tone: Vec<i16> = (0..1600)
            .map(|i| ((i as f32 * 440.0 * std::f32::consts::TAU / 16000.0).sin() * 12000.0) as i16)
            .collect();
        let wav = encode_wav_16k_mono(&tone);
        let pcm32 = decode_wav_to_32k_mono(&wav).expect("decode wav");
        assert_eq!(pcm32.len(), 3200);
        assert!(pcm_rms(&pcm32) > 0.15);
    }
}

/// Give synthesized speech a small-robot character: a little higher and quicker, with a short
/// metallic resonance and a light buzz. Kept mild so a child can still follow every word.
/// Input and output are mono PCM at `sample_rate`.
pub fn robot_voice(samples: &[i16], sample_rate: u32) -> Vec<i16> {
    const PITCH: f32 = 1.12;
    const COMB_HZ: f32 = 190.0;
    const COMB_FEEDBACK: f32 = 0.5;
    const COMB_MIX: f32 = 0.45;
    const BUZZ_HZ: f32 = 70.0;
    const BUZZ_DEPTH: f32 = 0.22;
    if samples.len() < 2 || sample_rate == 0 {
        return samples.to_vec();
    }
    // 1. Higher and slightly quicker (linear-interpolated resample)
    let out_len = (samples.len() as f32 / PITCH) as usize;
    let mut raised = Vec::with_capacity(out_len);
    for i in 0..out_len {
        let pos = i as f32 * PITCH;
        let k = pos as usize;
        let frac = pos - k as f32;
        let a = samples[k.min(samples.len() - 1)] as f32;
        let b = samples[(k + 1).min(samples.len() - 1)] as f32;
        raised.push(a + (b - a) * frac);
    }
    // 2. Feedback comb (a fixed-pitch ring) and 3. a light amplitude buzz
    let delay = ((sample_rate as f32 / COMB_HZ) as usize).max(1);
    let mut ring = vec![0.0f32; delay];
    let step = std::f32::consts::TAU * BUZZ_HZ / sample_rate as f32;
    let mut out = Vec::with_capacity(raised.len());
    for (i, &x) in raised.iter().enumerate() {
        let slot = i % delay;
        let wet = x + COMB_FEEDBACK * ring[slot];
        ring[slot] = wet;
        let mixed = x * (1.0 - COMB_MIX) + wet * (1.0 - COMB_FEEDBACK) * COMB_MIX * 1.6;
        let buzz = 1.0 - BUZZ_DEPTH * (0.5 + 0.5 * (i as f32 * step).sin());
        let y = mixed * buzz * 1.1;
        // Soft limit instead of wrapping
        let limit = 30000.0f32;
        let y = if y.abs() > 20000.0 {
            y.signum() * (20000.0 + (limit - 20000.0) * (((y.abs() - 20000.0) / (limit - 20000.0)).tanh()))
        } else {
            y
        };
        out.push(y as i16);
    }
    out
}

#[cfg(test)]
mod robot_voice_tests {
    use super::*;

    #[test]
    fn robot_voice_is_shorter_bounded_and_keeps_silence_silent() {
        let sr = 32000u32;
        let tone: Vec<i16> = (0..sr as usize)
            .map(|i| ((i as f32 * std::f32::consts::TAU * 220.0 / sr as f32).sin() * 30000.0) as i16)
            .collect();
        let out = robot_voice(&tone, sr);
        let want = (tone.len() as f32 / 1.12) as usize;
        assert_eq!(out.len(), want);
        assert!(out.iter().all(|&v| (v as i32).abs() <= 30000));
        let rms_in = pcm_rms(&tone);
        let rms_out = pcm_rms(&out);
        assert!(rms_out > rms_in * 0.4 && rms_out < rms_in * 1.6, "{} vs {}", rms_in, rms_out);
        assert!(robot_voice(&vec![0i16; 4000], sr).iter().all(|&v| v == 0));
        assert!(robot_voice(&[], sr).is_empty());
    }
}
