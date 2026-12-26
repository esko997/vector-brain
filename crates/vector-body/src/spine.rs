use anyhow::{bail, Context, Result};
use std::collections::VecDeque;
use std::fs::OpenOptions;
use std::io::Write;
use std::os::unix::io::AsRawFd;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};
use vector_proto::{MotorEncoder, ProxSample};

const SPINE_TX_HEADER: u32 = 0x4232_48AA;
const SPINE_RX_HEADER: u32 = 0x4832_42AA;

const FRAME_DATA: u16 = 0x6466; // "df" - 64B TX ctrl, 768B RX dataframe
const FRAME_VERSION: u16 = 0x7276; // "vr" - 0B TX, 40B RX
const FRAME_MODE_CHANGE: u16 = 0x6D64; // "dm" - 0B TX
const FRAME_KEEP_ALIVE: u16 = 0x6B61; // "ak" - 4B RX

const VOLT_SCALE: f32 = 0.00136719;

/// Deadman: the control state must be refreshed by the main loop at least this often,
/// otherwise the Spine thread transmits zero motor outputs (LEDs are kept).
const CTRL_DEADMAN: Duration = Duration::from_millis(60);

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
struct SpineMotorStatus {
    pos: i32,
    dlt: i32,
    tm: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct SpineDataFrame {
    seq: u32,
    flags: u8,
    temp_alarm: u8,
    failure_code: u16,
    motors: [SpineMotorStatus; 4],
    cliff_sensor: [u16; 4],
    battery_voltage: i16,
    charger_voltage: i16,
    body_temp: i16,
    battery_flags: u16,
    _battery_unused: [i16; 2],
    // Exact Anki `struct RangeData` (VL53L0X 16-bit registers are big-endian / byte-swapped!)
    prox_range_status: u8,
    _prox_spare1: u8,
    prox_raw_range_mm_be: u16,
    prox_signal_rate_be: u16,
    prox_ambient_be: u16,
    prox_spad_count_be: u16,
    prox_sample_count: u16,
    prox_calibration_result: u32,
    touch_sensor: u16,
    button_state: u16,
    mic_error: [u16; 2],
    touch_hires: [u16; 2],
    _reserved2: [u8; 24],
    mic_data: [i16; 320],
}

const _: () = assert!(std::mem::size_of::<SpineDataFrame>() == 768);

/// Decode Anki Spine `RangeData` (matching `os-vector/wire-os-victor/robot/hal/src/hal.cpp`):
/// - VL53L0X 16-bit fields are big-endian (`swap_bytes()`).
/// - `((range_status & 0x78) >> 3) == 11` is `RANGE_VALID`; invalid statuses zero `signal_rate_mcps`
///   so downstream obstacle/map logic never treats `SIGNAL_FAIL` (8191 mm) or stray noise as a wall.
/// - `signal_rate` & `ambient` are 9.7 fixed-point MCPS -> scaled to milli-MCPS (`1.0 MCPS = 1000`).
/// - `spad_count` is 8.8 fixed-point -> integer SPAD count.
fn decode_prox(
    range_status: u8,
    raw_range_mm_be: u16,
    signal_rate_be: u16,
    ambient_be: u16,
    spad_count_be: u16,
) -> ProxSample {
    let status_code = (range_status & 0x78) >> 3;
    let valid = status_code == 11;
    let raw_range_mm = raw_range_mm_be.swap_bytes();
    let sig_raw = signal_rate_be.swap_bytes();
    let amb_raw = ambient_be.swap_bytes();
    let spad_raw = spad_count_be.swap_bytes();

    let signal_rate_mcps = if valid {
        ((sig_raw as u32 * 1000) / 128).min(u16::MAX as u32) as u16
    } else {
        0
    };
    let ambient = ((amb_raw as u32 * 1000) / 128).min(u16::MAX as u32) as u16;
    let spad_count = spad_raw >> 8;

    ProxSample {
        raw_range_mm: if valid { raw_range_mm } else { raw_range_mm.max(2000) },
        sigma_mm: if valid { 0 } else { status_code },
        signal_rate_mcps,
        ambient,
        spad_count,
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
struct SpineCtrlFrame {
    seq: u32,
    flags: u32,
    /// [left_wheel, right_wheel, lift, head] matching Anki HeadToBody::motorPower[4]
    motors: [i16; 4],
    leds: [u8; 16],
    _reserved: [u8; 32],
}

const _: () = assert!(std::mem::size_of::<SpineCtrlFrame>() == 64);

/// Exact Anki Spine CRC32 (IEEE poly 0xEDB88320, init 0xFFFFFFFF, NO final XOR).
fn anki_crc32(data: &[u8]) -> u32 {
    static TABLE: std::sync::OnceLock<[u32; 256]> = std::sync::OnceLock::new();
    let table = TABLE.get_or_init(|| {
        let mut t = [0u32; 256];
        for i in 0..256u32 {
            let mut c = i;
            for _ in 0..8 {
                if (c & 1) != 0 {
                    c = 0xEDB8_8320 ^ (c >> 1);
                } else {
                    c >>= 1;
                }
            }
            t[i as usize] = c;
        }
        t
    });

    let mut crc = 0xFFFF_FFFFu32;
    for &b in data {
        crc = table[((crc as u8) ^ b) as usize] ^ (crc >> 8);
    }
    crc
}

fn expected_rx_size(frame_type: u16) -> Option<usize> {
    match frame_type {
        FRAME_DATA => Some(768),
        FRAME_VERSION => Some(40),
        FRAME_KEEP_ALIVE => Some(4),
        0x6364 => Some(32),
        0x6662 => Some(4),
        0x6675 => Some(1028),
        0x736C => Some(16),
        0x6473 | FRAME_MODE_CHANGE | 0x7374 | 0x7878 => Some(0),
        _ => None,
    }
}

#[derive(Debug, Clone, Default)]
pub struct SpineSnapshot {
    pub valid: bool,
    /// Receive time of the last good (CRC-checked) dataframe.
    pub rx_at: Option<Instant>,
    pub seq: u32,
    pub rx_frames: u64,
    pub tx_frames: u64,
    pub crc_errors: u64,
    pub nack_count: u64,
    pub last_ack: i32,
    /// [left_wheel, right_wheel, lift, head]
    pub encoders: [MotorEncoder; 4],
    /// [FL, FR, BL, BR]
    pub cliffs: [u16; 4],
    pub battery_volts: f32,
    pub charger_volts: f32,
    pub body_temp_c: i16,
    pub battery_flags: u16,
    pub touch_raw: u16,
    pub button_pressed: bool,
    pub prox: ProxSample,
    pub mic_rms: f32,
}

impl SpineSnapshot {
    /// True when a good dataframe was received no longer than `max_age` before `now`.
    pub fn is_fresh(&self, now: Instant, max_age: Duration) -> bool {
        self.valid
            && matches!(self.rx_at, Some(t) if now.saturating_duration_since(t) <= max_age)
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct ControlState {
    /// Raw Spine PWM values [left_wheel, right_wheel, lift, head]
    motors: [i16; 4],
    /// [back_r,g,b, mid_r,g,b, front_r,g,b, front_r,g,b, 0,0,0,0]
    leds: [u8; 16],
    /// Last time the main loop wrote/confirmed `motors` (deadman freshness stamp).
    refreshed_at: Option<Instant>,
}

/// Motor outputs to transmit: the commanded values while the control state is fresh,
/// zeros once the main loop has not refreshed it within `CTRL_DEADMAN` (or never has).
fn deadman_motors(motors: [i16; 4], refreshed_at: Option<Instant>, now: Instant) -> [i16; 4] {
    match refreshed_at {
        Some(t) if now.saturating_duration_since(t) <= CTRL_DEADMAN => motors,
        _ => [0; 4],
    }
}

pub struct SpineBus {
    snapshot: Arc<Mutex<SpineSnapshot>>,
    ctrl: Arc<Mutex<ControlState>>,
    mic_queue: Arc<Mutex<VecDeque<i16>>>,
    stop: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl SpineBus {
    pub fn start() -> Result<Self> {
        let fd = open_spine_uart()?;
        let snapshot = Arc::new(Mutex::new(SpineSnapshot::default()));
        let ctrl = Arc::new(Mutex::new(ControlState::default()));
        let mic_queue = Arc::new(Mutex::new(VecDeque::with_capacity(16000)));
        let stop = Arc::new(AtomicBool::new(false));

        let snap_t = Arc::clone(&snapshot);
        let ctrl_t = Arc::clone(&ctrl);
        let mic_t = Arc::clone(&mic_queue);
        let stop_t = Arc::clone(&stop);

        let handle = thread::Builder::new()
            .name("spine-uart".to_string())
            .spawn(move || spine_thread(fd, snap_t, ctrl_t, mic_t, stop_t))?;

        // Wait up to 1.2s for initial valid frame (body responds at 200 Hz)
        let deadline = Instant::now() + Duration::from_millis(1200);
        let mut got_valid = false;
        while Instant::now() < deadline {
            if snapshot.lock().unwrap().valid {
                got_valid = true;
                break;
            }
            thread::sleep(Duration::from_millis(20));
        }

        if !got_valid {
            stop.store(true, Ordering::Relaxed);
            let _ = handle.join();
            bail!("No valid Spine frames received on /dev/ttyHS0 (is vic-robot still running?)");
        }

        Ok(Self {
            snapshot,
            ctrl,
            mic_queue,
            stop,
            handle: Some(handle),
        })
    }

    pub fn snapshot(&self) -> SpineSnapshot {
        self.snapshot.lock().unwrap().clone()
    }

    /// Set normalized motors: left/right wheels [-1..1], lift [-1..1], head [-1..1].
    /// Matches Anki HAL::MotorSetPower (MOTOR_LEFT=0 +1, MOTOR_RIGHT=1 -1, MOTOR_LIFT=2 +1, MOTOR_HEAD=3 +1, scale=32767).
    ///
    /// Also refreshes the deadman stamp: callers must call this every control tick (even with an
    /// unchanged command), otherwise the Spine thread zeroes the motors after `CTRL_DEADMAN`.
    pub fn set_motors_normalized(&self, left: f32, right: f32, lift: f32, head: f32) {
        let clamp_pwm = |v: f32, scale: f32| -> i16 {
            (v.clamp(-1.0, 1.0) * scale).round().clamp(-32767.0, 32767.0) as i16
        };
        let lw = clamp_pwm(left, 32767.0);
        let rw = clamp_pwm(-right, 32767.0); // MOTOR_RIGHT direction = -1.0 in Anki HAL
        let lf = clamp_pwm(lift, 32767.0);
        let hd = clamp_pwm(head, 32767.0);
        let mut c = self.ctrl.lock().unwrap();
        c.motors = [lw, rw, lf, hd];
        c.refreshed_at = Some(Instant::now());
    }

    pub fn stop_motors(&self) {
        let mut c = self.ctrl.lock().unwrap();
        c.motors = [0; 4];
        c.refreshed_at = None;
    }

    /// Set backpack RGB LEDs [front, middle, back].
    pub fn set_leds(&self, front: [u8; 3], middle: [u8; 3], back: [u8; 3]) {
        let mut c = self.ctrl.lock().unwrap();
        c.leds = [
            back[0], back[1], back[2],
            middle[0], middle[1], middle[2],
            front[0], front[1], front[2],
            front[0], front[1], front[2],
            0, 0, 0, 0,
        ];
    }

    /// Drain up to `max_samples` of 16 kHz mono beamformed PCM audio.
    pub fn drain_mic_pcm(&self, out: &mut Vec<i16>, max_samples: usize) {
        let mut q = self.mic_queue.lock().unwrap();
        let n = q.len().min(max_samples);
        out.reserve(n);
        for _ in 0..n {
            if let Some(s) = q.pop_front() {
                out.push(s);
            }
        }
    }
}

impl Drop for SpineBus {
    fn drop(&mut self) {
        self.stop_motors();
        self.set_leds([0, 0, 0], [0, 0, 0], [0, 0, 0]);
        thread::sleep(Duration::from_millis(35));
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

fn open_spine_uart() -> Result<i32> {
    use std::os::unix::fs::OpenOptionsExt;
    let file = OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(libc::O_NONBLOCK)
        .open("/dev/ttyHS0")
        .context("open /dev/ttyHS0")?;
    let fd = file.as_raw_fd();
    std::mem::forget(file);

    unsafe {
        let mut tio: libc::termios = std::mem::zeroed();
        if libc::tcgetattr(fd, &mut tio) != 0 {
            libc::close(fd);
            bail!("tcgetattr failed on /dev/ttyHS0");
        }
        libc::cfmakeraw(&mut tio);
        libc::cfsetispeed(&mut tio, libc::B3000000);
        libc::cfsetospeed(&mut tio, libc::B3000000);
        tio.c_cflag |= 0x70;
        tio.c_cc[libc::VMIN] = 0;
        tio.c_cc[libc::VTIME] = 0;
        if libc::tcsetattr(fd, libc::TCSANOW, &tio) != 0 {
            libc::close(fd);
            bail!("tcsetattr failed on /dev/ttyHS0");
        }
        libc::tcflush(fd, libc::TCIOFLUSH);
    }

    Ok(fd)
}

fn send_spine_frame(fd: i32, frame_type: u16, payload: &[u8]) {
    let mut buf = Vec::with_capacity(12 + payload.len());
    buf.extend_from_slice(&SPINE_TX_HEADER.to_le_bytes());
    buf.extend_from_slice(&frame_type.to_le_bytes());
    buf.extend_from_slice(&(payload.len() as u16).to_le_bytes());
    buf.extend_from_slice(payload);
    let crc = anki_crc32(payload);
    buf.extend_from_slice(&crc.to_le_bytes());

    let mut off = 0;
    while off < buf.len() {
        let n = unsafe {
            libc::write(
                fd,
                buf[off..].as_ptr() as *const libc::c_void,
                buf.len() - off,
            )
        };
        if n <= 0 {
            break;
        }
        off += n as usize;
    }
}

fn send_ctrl(fd: i32, seq: u32, state: ControlState) {
    let ctrl = SpineCtrlFrame {
        seq,
        flags: 0,
        motors: state.motors,
        leds: state.leds,
        _reserved: [0; 32],
    };
    let bytes = unsafe {
        std::slice::from_raw_parts(
            (&ctrl as *const SpineCtrlFrame) as *const u8,
            std::mem::size_of::<SpineCtrlFrame>(),
        )
    };
    send_spine_frame(fd, FRAME_DATA, bytes);
}

fn spine_thread(
    fd: i32,
    snapshot: Arc<Mutex<SpineSnapshot>>,
    ctrl: Arc<Mutex<ControlState>>,
    mic_queue: Arc<Mutex<VecDeque<i16>>>,
    stop: Arc<AtomicBool>,
) {
    let mut rx_buf = Vec::<u8>::with_capacity(8192);
    let mut tmp = [0u8; 4096];
    let mut tx_seq: u32 = 1;
    let mut last_tx = Instant::now();
    let start_t = Instant::now();
    let mut sent_mode_change = false;
    let mut rx_count = 0u64;
    let mut tx_count = 0u64;
    let mut crc_errors = 0u64;
    let mut nack_count = 0u64;
    let mut last_ack = 0i32;
    let mut deadman_active = false;

    // 1-pole DC blocker state for 16 kHz mono mic signal
    let mut dc_prev_x = 0.0f32;
    let mut dc_prev_y = 0.0f32;

    // Kick off with a version request + zero control packet
    send_spine_frame(fd, FRAME_VERSION, &[]);
    send_ctrl(fd, tx_seq, ControlState::default());
    tx_seq = tx_seq.wrapping_add(1);
    tx_count += 1;

    let header_bytes = SPINE_RX_HEADER.to_le_bytes();

    while !stop.load(Ordering::Relaxed) {
        // 200 Hz TX control frame (every 5 ms, matching Anki HAL::Step & syscon MOTOR_SERVICE_COUNTDOWN=4)
        if last_tx.elapsed() >= Duration::from_millis(5) {
            let mut state = *ctrl.lock().unwrap();
            // Deadman: never keep resending a motor command the main loop stopped confirming.
            let live = deadman_motors(state.motors, state.refreshed_at, Instant::now());
            let tripped = live != state.motors;
            if tripped && !deadman_active {
                eprintln!(
                    "[spine] deadman: control state not refreshed for >{} ms, zeroing motors",
                    CTRL_DEADMAN.as_millis()
                );
            }
            deadman_active = tripped;
            state.motors = live;
            send_ctrl(fd, tx_seq, state);
            tx_seq = tx_seq.wrapping_add(1);
            tx_count += 1;
            last_tx = Instant::now();

            // If no dataframes arrived after 350ms, try sending mode change once
            if rx_count == 0 && !sent_mode_change && start_t.elapsed() > Duration::from_millis(350) {
                send_spine_frame(fd, FRAME_MODE_CHANGE, &[]);
                sent_mode_change = true;
            }
        }

        // Poll RX with 2 ms timeout so we drain 200 Hz frames & transmit at 200 Hz cleanly
        let mut pfd = libc::pollfd {
            fd,
            events: libc::POLLIN,
            revents: 0,
        };
        let prc = unsafe { libc::poll(&mut pfd, 1, 2) };
        if prc > 0 && (pfd.revents & libc::POLLIN) != 0 {
            let n = unsafe { libc::read(fd, tmp.as_mut_ptr() as *mut libc::c_void, tmp.len()) };
            if n > 0 {
                if rx_buf.len() + (n as usize) > 16384 {
                    rx_buf.clear();
                }
                rx_buf.extend_from_slice(&tmp[..n as usize]);
            }
        }

        // Parse all complete frames in rx_buf
        loop {
            let Some(pos) = rx_buf.windows(4).position(|w| w == header_bytes) else {
                if rx_buf.len() > 3 {
                    let keep = rx_buf.len() - 3;
                    rx_buf.drain(..keep);
                }
                break;
            };
            if pos > 0 {
                rx_buf.drain(..pos);
            }
            if rx_buf.len() < 8 {
                break;
            }
            let frame_type = u16::from_le_bytes([rx_buf[4], rx_buf[5]]);
            let frame_size = u16::from_le_bytes([rx_buf[6], rx_buf[7]]) as usize;
            let Some(exp_size) = expected_rx_size(frame_type) else {
                rx_buf.drain(..4);
                continue;
            };
            if frame_size != exp_size {
                rx_buf.drain(..4);
                continue;
            }
            let total_len = 8 + frame_size + 4;
            if rx_buf.len() < total_len {
                break;
            }

            let payload = &rx_buf[8..8 + frame_size];
            let got_crc = u32::from_le_bytes([
                rx_buf[8 + frame_size],
                rx_buf[8 + frame_size + 1],
                rx_buf[8 + frame_size + 2],
                rx_buf[8 + frame_size + 3],
            ]);
            let calc_crc = anki_crc32(payload);
            if calc_crc != got_crc {
                crc_errors += 1;
                rx_buf.drain(..4);
                continue;
            }

            if frame_type == FRAME_KEEP_ALIVE && frame_size == 4 {
                let ack = i32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]);
                last_ack = ack;
                if ack < 0 {
                    nack_count += 1;
                }
            } else if frame_type == FRAME_DATA && frame_size == 768 {
                let df: SpineDataFrame = unsafe {
                    std::ptr::read_unaligned(payload.as_ptr() as *const SpineDataFrame)
                };
                rx_count += 1;

                // Beamform 4 interleaved MEMS mics -> 80 samples @ 16 kHz mono + DC block
                let mut mono = [0i16; 80];
                let mut sum_sq = 0.0f32;
                for i in 0..80 {
                    let base = i * 4;
                    let avg = (df.mic_data[base] as i32
                        + df.mic_data[base + 1] as i32
                        + df.mic_data[base + 2] as i32
                        + df.mic_data[base + 3] as i32) as f32
                        * 0.25;
                    let y = avg - dc_prev_x + 0.995 * dc_prev_y;
                    dc_prev_x = avg;
                    dc_prev_y = y;
                    let clamped = y.clamp(-32768.0, 32767.0);
                    mono[i] = clamped as i16;
                    let nf = clamped / 32768.0;
                    sum_sq += nf * nf;
                }
                let rms = (sum_sq / 80.0).sqrt();

                {
                    let mut mq = mic_queue.lock().unwrap();
                    if mq.len() > 16000 * 2 {
                        let cur = mq.len();
                        mq.drain(..cur.saturating_sub(16000));
                    }
                    mq.extend(mono);
                }

                let mut s = snapshot.lock().unwrap();
                s.valid = true;
                s.rx_at = Some(Instant::now());
                s.seq = df.seq;
                s.rx_frames = rx_count;
                s.tx_frames = tx_count;
                s.crc_errors = crc_errors;
                s.nack_count = nack_count;
                s.last_ack = last_ack;
                for m in 0..4 {
                    s.encoders[m] = MotorEncoder {
                        pos: df.motors[m].pos,
                        delta: df.motors[m].dlt,
                        timestamp: df.motors[m].tm,
                    };
                }
                s.cliffs = df.cliff_sensor;
                s.battery_volts = (df.battery_voltage as f32) * VOLT_SCALE;
                s.charger_volts = (df.charger_voltage as f32) * VOLT_SCALE;
                s.body_temp_c = df.body_temp;
                s.battery_flags = df.battery_flags;
                s.touch_raw = df.touch_sensor;
                s.button_pressed = df.button_state > 0;
                s.prox = decode_prox(
                    df.prox_range_status,
                    df.prox_raw_range_mm_be,
                    df.prox_signal_rate_be,
                    df.prox_ambient_be,
                    df.prox_spad_count_be,
                );
                s.mic_rms = rms;
            }

            rx_buf.drain(..total_len);
        }
    }

    // Safety stop: send 3 zero-motor frames before closing UART
    for _ in 0..3 {
        send_ctrl(fd, tx_seq, ControlState::default());
        tx_seq = tx_seq.wrapping_add(1);
        thread::sleep(Duration::from_millis(5));
    }
    let _ = std::io::stderr().flush();
    unsafe {
        libc::close(fd);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deadman_passes_fresh_command() {
        let t0 = Instant::now();
        let m = [100, -200, 300, -400];
        assert_eq!(deadman_motors(m, Some(t0), t0), m);
        assert_eq!(deadman_motors(m, Some(t0), t0 + Duration::from_millis(59)), m);
        assert_eq!(deadman_motors(m, Some(t0), t0 + CTRL_DEADMAN), m);
        // Stamp slightly in the "future" (taken after `now`) still counts as fresh
        assert_eq!(deadman_motors(m, Some(t0 + Duration::from_millis(3)), t0), m);
    }

    #[test]
    fn deadman_zeroes_stale_or_unstamped_command() {
        let t0 = Instant::now();
        let m = [100, -200, 300, -400];
        assert_eq!(deadman_motors(m, Some(t0), t0 + Duration::from_millis(61)), [0; 4]);
        assert_eq!(deadman_motors(m, Some(t0), t0 + Duration::from_secs(5)), [0; 4]);
        assert_eq!(deadman_motors(m, None, t0), [0; 4]);
    }

    #[test]
    fn default_control_state_is_stopped() {
        let c = ControlState::default();
        assert_eq!(c.motors, [0; 4]);
        assert!(c.refreshed_at.is_none());
    }

    #[test]
    fn snapshot_freshness() {
        let t0 = Instant::now();
        let max_age = Duration::from_millis(100);
        let mut s = SpineSnapshot::default();
        assert!(!s.is_fresh(t0, max_age), "never received");
        s.valid = true;
        s.rx_at = Some(t0);
        assert!(s.is_fresh(t0, max_age));
        assert!(s.is_fresh(t0 + Duration::from_millis(100), max_age));
        assert!(!s.is_fresh(t0 + Duration::from_millis(101), max_age));
        s.valid = false;
        assert!(!s.is_fresh(t0, max_age));
    }

    #[test]
    fn crc32_matches_anki_variant() {
        // IEEE CRC32 of "123456789" is 0xCBF43926; Anki omits the final XOR.
        assert_eq!(anki_crc32(b"123456789"), 0xCBF4_3926 ^ 0xFFFF_FFFF);
    }

    #[test]
    fn decode_prox_unswaps_vl53l0x_big_endian_and_checks_status() {
        // Real captured valid frame: status=0x5B (code 11), range=320mm, signal=2.5 MCPS (320/128), spad=128
        let ok = decode_prox(
            0x5B,
            320u16.swap_bytes(),
            320u16.swap_bytes(),
            64u16.swap_bytes(),
            (128u16 << 8).swap_bytes(),
        );
        assert_eq!(ok.raw_range_mm, 320);
        assert_eq!(ok.sigma_mm, 0);
        assert_eq!(ok.signal_rate_mcps, 2500);
        assert_eq!(ok.spad_count, 128);

        // Real captured SIGNAL_FAIL frame: status=0x20 (code 4), range=8191mm (0x1FFF -> BE 0xFF1F)
        let fail = decode_prox(0x20, 0xFF1F, 0x2000, 0x0700, 0x0000);
        assert_eq!(fail.signal_rate_mcps, 0);
        assert_eq!(fail.sigma_mm, 4);
        assert!(fail.raw_range_mm >= 2000);
    }
}
