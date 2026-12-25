use std::collections::VecDeque;
use std::io::Write;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;
use vector_proto::ChirpPreset;

pub const SAMPLE_RATE: u32 = 32_000;
const CHUNK_SAMPLES: usize = 512; // 16ms chunks @ 32kHz

/// Real-time 32 kHz mono S16_LE procedural chirp synthesizer + streaming TTS player.
/// Streams continuously into a persistent `aplay -D hw:0,0` process for ~20ms latency
/// with zero Wwise or C FFI dependencies.
pub struct AudioEngine {
    queue: Arc<Mutex<VecDeque<i16>>>,
    rms_bits: Arc<AtomicU32>,
    stop_flag: Arc<AtomicBool>,
    handle: Option<thread::JoinHandle<()>>,
}

impl AudioEngine {
    pub fn start() -> Self {
        let queue = Arc::new(Mutex::new(VecDeque::<i16>::with_capacity(SAMPLE_RATE as usize * 4)));
        let rms_bits = Arc::new(AtomicU32::new(0));
        let stop_flag = Arc::new(AtomicBool::new(false));

        let q = queue.clone();
        let rms = rms_bits.clone();
        let stop = stop_flag.clone();

        let handle = thread::spawn(move || {
            audio_worker_loop(q, rms, stop);
        });

        Self {
            queue,
            rms_bits,
            stop_flag,
            handle: Some(handle),
        }
    }

    pub fn play_chirp(&self, preset: ChirpPreset) {
        let samples = synth_chirp(preset);
        let mut q = self.queue.lock().unwrap();
        // Keep queue bounded (~6s max)
        if q.len() > (SAMPLE_RATE as usize) * 6 {
            q.clear();
        }
        q.extend(samples);
    }

    pub fn push_pcm_32k(&self, pcm: &[i16]) {
        let mut q = self.queue.lock().unwrap();
        if q.len() + pcm.len() > (SAMPLE_RATE as usize) * 15 {
            let cur_len = q.len();
            let drop_n = (cur_len + pcm.len()).saturating_sub((SAMPLE_RATE as usize) * 15);
            q.drain(..drop_n.min(cur_len));
        }
        q.extend(pcm);
    }

    pub fn clear(&self) {
        self.queue.lock().unwrap().clear();
    }

    pub fn current_rms(&self) -> f32 {
        f32::from_bits(self.rms_bits.load(Ordering::Relaxed))
    }

    pub fn is_playing(&self) -> bool {
        !self.queue.lock().unwrap().is_empty()
    }
}

impl Drop for AudioEngine {
    fn drop(&mut self) {
        self.stop_flag.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

fn spawn_aplay() -> Option<Child> {
    Command::new("aplay")
        .args([
            "-q",
            "-D",
            "hw:0,0",
            "-t",
            "raw",
            "-f",
            "S16_LE",
            "-r",
            "32000",
            "-c",
            "1",
            "-B",
            "32000",
            "-F",
            "8000",
        ])
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .ok()
}

fn audio_worker_loop(
    queue: Arc<Mutex<VecDeque<i16>>>,
    rms_bits: Arc<AtomicU32>,
    stop: Arc<AtomicBool>,
) {
    let mut child: Option<Child> = None;
    let mut raw_bytes = vec![0u8; CHUNK_SAMPLES * 2];
    let mut idle_chunks = 0u32;

    while !stop.load(Ordering::Relaxed) {
        let mut sum_sq = 0.0f64;

        let got = {
            let mut q = queue.lock().unwrap();
            let take = q.len().min(CHUNK_SAMPLES);
            for i in 0..take {
                let s = q.pop_front().unwrap();
                let sf = (s as f64) / 32768.0;
                sum_sq += sf * sf;
                let b = s.to_le_bytes();
                raw_bytes[i * 2] = b[0];
                raw_bytes[i * 2 + 1] = b[1];
            }
            take
        };

        if got == 0 {
            rms_bits.store(0.0f32.to_bits(), Ordering::Relaxed);
            if child.is_some() {
                idle_chunks += 1;
                // Keep aplay warm for 1.5s, then release ALSA cleanly when silent
                if idle_chunks > 90 {
                    if let Some(mut c) = child.take() {
                        drop(c.stdin.take());
                        let _ = c.wait();
                    }
                    idle_chunks = 0;
                } else {
                    raw_bytes.fill(0);
                    if let Some(ref mut c) = child {
                        if let Some(ref mut stdin) = c.stdin {
                            if stdin.write_all(&raw_bytes).is_err() {
                                let _ = c.kill();
                                let _ = c.wait();
                                child = None;
                            }
                        }
                    }
                    continue;
                }
            }
            thread::sleep(Duration::from_millis(12));
            continue;
        }

        idle_chunks = 0;
        // Zero-pad tail of partial chunk
        for i in got..CHUNK_SAMPLES {
            raw_bytes[i * 2] = 0;
            raw_bytes[i * 2 + 1] = 0;
        }
        let rms = ((sum_sq / (CHUNK_SAMPLES as f64)).sqrt() * 3.2).min(1.0) as f32;
        rms_bits.store(rms.to_bits(), Ordering::Relaxed);

        // Ensure aplay is running (retry briefly if vic-anim is still releasing ALSA)
        if child.is_none() {
            for _ in 0..15 {
                if let Some(c) = spawn_aplay() {
                    child = Some(c);
                    break;
                }
                thread::sleep(Duration::from_millis(150));
            }
        }

        if let Some(ref mut c) = child {
            let ok = c
                .stdin
                .as_mut()
                .map(|s| s.write_all(&raw_bytes).is_ok())
                .unwrap_or(false);
            if !ok {
                let _ = c.kill();
                let _ = c.wait();
                child = None;
            }
        }
    }

    if let Some(mut c) = child {
        drop(c.stdin.take());
        let _ = c.wait();
    }
}

struct SynthBuf {
    samples: Vec<i16>,
    phase: f64,
}

impl SynthBuf {
    fn new() -> Self {
        Self {
            samples: Vec::with_capacity(SAMPLE_RATE as usize),
            phase: 0.0,
        }
    }

    fn glide(&mut self, f0: f64, f1: f64, dur_s: f64, amp: f64, vib_hz: f64, vib_depth: f64, bright: f64) {
        let sr = SAMPLE_RATE as f64;
        let n = (sr * dur_s) as usize;
        let atk = (sr * 0.010).max(1.0);
        let rel = (sr * 0.016).max(1.0);
        for i in 0..n {
            let t = (i as f64) / sr;
            let u = (i as f64) / (n.saturating_sub(1).max(1) as f64);
            let env = ((i as f64) / atk).min(1.0) * (((n - 1 - i) as f64) / rel).min(1.0);
            let smooth_u = u * u * (3.0 - 2.0 * u);
            let mut freq = f0 + (f1 - f0) * smooth_u;
            if vib_hz > 0.0 {
                freq += vib_depth * (2.0 * std::f64::consts::PI * vib_hz * t).sin();
            }
            self.phase += 2.0 * std::f64::consts::PI * freq / sr;
            let raw = self.phase.sin()
                + bright * 0.30 * (2.0 * self.phase).sin()
                + bright * 0.12 * (3.0 * self.phase).sin();
            let norm = 1.0 + bright * 0.42;
            let s = ((raw / norm) * amp * env * 32767.0).clamp(-32767.0, 32767.0) as i16;
            self.samples.push(s);
        }
    }

    fn rest(&mut self, dur_s: f64) {
        let n = ((SAMPLE_RATE as f64) * dur_s) as usize;
        self.samples.extend(std::iter::repeat(0i16).take(n));
    }
}

pub fn synth_chirp(preset: ChirpPreset) -> Vec<i16> {
    let mut b = SynthBuf::new();
    match preset {
        ChirpPreset::Hello => {
            b.glide(740.0, 1320.0, 0.11, 0.36, 0.0, 0.0, 0.9);
            b.rest(0.03);
            b.glide(1180.0, 940.0, 0.08, 0.30, 0.0, 0.0, 0.7);
            b.rest(0.025);
            b.glide(1020.0, 1920.0, 0.18, 0.38, 28.0, 55.0, 1.0);
        }
        ChirpPreset::Happy => {
            b.glide(880.0, 1480.0, 0.09, 0.36, 22.0, 40.0, 1.0);
            b.rest(0.025);
            b.glide(1320.0, 2100.0, 0.12, 0.40, 32.0, 70.0, 1.0);
            b.rest(0.02);
            b.glide(1760.0, 2340.0, 0.10, 0.34, 24.0, 45.0, 0.9);
        }
        ChirpPreset::Curious => {
            b.glide(640.0, 820.0, 0.08, 0.30, 0.0, 0.0, 0.6);
            b.rest(0.02);
            b.glide(820.0, 1620.0, 0.16, 0.36, 18.0, 35.0, 0.85);
        }
        ChirpPreset::Listening => {
            b.glide(900.0, 1500.0, 0.08, 0.34, 0.0, 0.0, 0.8);
            b.rest(0.015);
            b.glide(1500.0, 1850.0, 0.07, 0.30, 0.0, 0.0, 0.7);
        }
        ChirpPreset::Thinking => {
            b.glide(720.0, 680.0, 0.07, 0.22, 12.0, 20.0, 0.5);
            b.rest(0.05);
            b.glide(840.0, 800.0, 0.07, 0.22, 12.0, 20.0, 0.5);
        }
        ChirpPreset::Startled => {
            b.glide(500.0, 2400.0, 0.10, 0.44, 48.0, 140.0, 1.2);
            b.rest(0.02);
            b.glide(2100.0, 1100.0, 0.08, 0.32, 35.0, 80.0, 1.0);
        }
        ChirpPreset::Sleepy => {
            b.glide(780.0, 420.0, 0.28, 0.24, 6.0, 14.0, 0.3);
            b.rest(0.04);
            b.glide(460.0, 310.0, 0.22, 0.18, 4.0, 8.0, 0.2);
        }
        ChirpPreset::Alert => {
            b.glide(1200.0, 1750.0, 0.08, 0.40, 0.0, 0.0, 1.0);
            b.rest(0.04);
            b.glide(1200.0, 1750.0, 0.08, 0.40, 0.0, 0.0, 1.0);
        }
        ChirpPreset::Dock => {
            b.glide(660.0, 990.0, 0.11, 0.30, 0.0, 0.0, 0.7);
            b.rest(0.02);
            b.glide(990.0, 1320.0, 0.15, 0.32, 10.0, 18.0, 0.7);
        }
        ChirpPreset::Ack => {
            b.glide(980.0, 1360.0, 0.07, 0.30, 0.0, 0.0, 0.7);
        }
        ChirpPreset::Error => {
            b.glide(540.0, 320.0, 0.16, 0.36, 20.0, 30.0, 0.9);
            b.rest(0.03);
            b.glide(360.0, 220.0, 0.18, 0.34, 15.0, 20.0, 0.9);
        }
    }
    b.samples
}
