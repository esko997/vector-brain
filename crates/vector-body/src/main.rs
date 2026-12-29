mod audio;
mod camera;
mod face;
mod imu;
mod lcd;
mod net;
mod safety;
mod spine;

use anyhow::Result;
use audio::AudioEngine;
use camera::VectorCamera;
use face::FaceRenderer;
use imu::Bmi160Imu;
use lcd::{read_esn, read_hw_version, VectorLcd};
use net::{BrainLink, InboundFrame, OutboundFrame};
use safety::{MotorRequest, SafetyGuardian};
use spine::SpineBus;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use vector_proto::{
    BodyCommand, BodyEvent, ChirpPreset, Emotion, FaceState, FlashlightMode, SafetyTrip, Screen,
    TelemetryFrame,
};

static RUNNING: AtomicBool = AtomicBool::new(true);

extern "C" fn handle_signal(_sig: libc::c_int) {
    RUNNING.store(false, Ordering::SeqCst);
}

fn now_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis() as u64
}

fn read_os_version() -> String {
    std::fs::read_to_string("/etc/os-version")
        .map(|s| s.trim().to_string())
        .unwrap_or_else(|_| "unknown".to_string())
}

fn main() -> Result<()> {
    unsafe {
        libc::signal(libc::SIGINT, handle_signal as *const () as libc::sighandler_t);
        libc::signal(libc::SIGTERM, handle_signal as *const () as libc::sighandler_t);
    }

    let args: Vec<String> = std::env::args().collect();
    let esn = read_esn();
    let hw = read_hw_version();
    eprintln!("vector-body starting: ESN={} HW=0x{:x} ({})", esn, hw, hw);

    if args.iter().any(|a| a == "--demo") {
        return run_demo(&esn);
    }
    if args.iter().any(|a| a == "--probe") {
        return run_probe(&esn);
    }
    if args.iter().any(|a| a == "--motor-test") {
        return run_motor_test();
    }

    let mut brain_url = std::env::var("VECTOR_BRAIN_URL").ok();
    let mut cam_fps: u8 = 5;
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--brain" if i + 1 < args.len() => {
                brain_url = Some(args[i + 1].clone());
                i += 2;
            }
            "--fps" if i + 1 < args.len() => {
                cam_fps = args[i + 1].parse().unwrap_or(5).clamp(1, 15);
                i += 2;
            }
            _ => i += 1,
        }
    }

    if let Some(url) = brain_url {
        return run_daemon(&esn, hw, &url, cam_fps);
    }

    eprintln!("Usage:");
    eprintln!("  vector-body --brain ws://<host>:8765/ws/body [--fps 5]");
    eprintln!("  vector-body --probe   Verify Spine, IMU, Camera, Safety, LCD & Audio");
    eprintln!("  vector-body --demo    Run expressive face & chirp demo");
    Ok(())
}

fn run_daemon(esn: &str, hw: u32, brain_url: &str, cam_fps: u8) -> Result<()> {
    let mut lcd = VectorLcd::init()?;
    let w = lcd.kind.width();
    let h = lcd.kind.height();
    eprintln!("[body] LCD OK: {:?} ({}x{})", lcd.kind, w, h);

    let audio = AudioEngine::start();
    let mut face = FaceRenderer::new(w, h);
    audio.play_chirp(ChirpPreset::Hello);

    let spine = SpineBus::start()?;
    spine.set_leds([0, 120, 180], [0, 80, 140], [0, 40, 80]);
    eprintln!("[body] Spine UART OK");

    let mut imu_dev = Bmi160Imu::open()?;
    imu_dev.calibrate_gyro_bias();
    eprintln!("[body] BMI160 IMU OK (chip_id=0x{:02x})", imu_dev.chip_id);

    let cam = VectorCamera::start(cam_fps)?;
    // No JPEG capture/encode until the brain is actually connected
    cam.set_consumer_active(false);
    eprintln!("[body] Camera IPC started ({} FPS)", cam_fps);

    let hello = BodyEvent::Hello {
        esn: esn.to_string(),
        hw_version: hw,
        lcd_width: w as u16,
        lcd_height: h as u16,
        os_version: read_os_version(),
    };
    let link = BrainLink::start(brain_url.to_string(), hello)?;
    let mut guardian = SafetyGuardian::new();

    let mut face_state = FaceState {
        emotion: Emotion::Neutral,
        gaze_x: 0.0,
        gaze_y: 0.0,
        accent_rgb: None,
        overlay_text: Some("CONNECTING...".to_string()),
        brightness: None,
        ..Default::default()
    };
    let mut flashlight = FlashlightMode::Off;
    let mut normal_brightness: u8 = 12;

    let frame_period = Duration::from_micros(16_667); // 60 Hz LCD + local safety loop
    let mut last_tick = Instant::now();
    let mut last_telem = Instant::now();
    let mut last_mic = Instant::now();
    let mut last_cam_seq = 0u64;
    let mut last_trip = SafetyTrip::None;
    let mut was_connected = false;
    let mut last_session = link.session_id();
    let mut last_imu = vector_proto::ImuSample::default();

    let mut prev_touched = false;
    let mut wheels_still_since = Instant::now();
    let mut touch_start = Instant::now();
    let mut petting = false;
    let mut pet_until = Instant::now();
    let mut night_dimmed = false;
    let mut prev_btn = false;
    let mut btn_start = Instant::now();
    let mut mic_buf = Vec::<i16>::with_capacity(1024);

    let running_guard = Arc::new(AtomicBool::new(true));
    let _ = running_guard;

    while RUNNING.load(Ordering::SeqCst) {
        let tick_start = Instant::now();
        let dt = tick_start.duration_since(last_tick).as_secs_f32().min(0.1);
        last_tick = tick_start;

        let connected = link.is_connected();
        let session = link.session_id();
        // Disconnect edge (also when a whole drop + reconnect happened between two ticks)
        if was_connected && (!connected || session != last_session) {
            was_connected = false;
            guardian.emergency_stop();
            spine.stop_motors();
            cam.set_consumer_active(false);
            if !connected {
                // Discard commands still queued from the dead session so nothing (e.g. a stale
                // SetMotors) is applied after the stop. After a reconnect, `try_recv` already
                // filters out frames of the old session.
                while link.try_recv().is_some() {}
            }
            face_state.emotion = Emotion::Sleepy;
            face_state.overlay_text = Some("OFFLINE".to_string());
            spine.set_leds([120, 60, 0], [60, 30, 0], [30, 15, 0]);
        }
        if connected {
            guardian.mark_brain_activity();
            if !was_connected {
                was_connected = true;
                last_session = session;
                cam.set_consumer_active(true);
                face_state.overlay_text = None;
                face_state.emotion = Emotion::Happy;
                audio.play_chirp(ChirpPreset::Ack);
                spine.set_leds([0, 200, 120], [0, 150, 90], [0, 80, 50]);
            }
        }

        // 1. Process all inbound commands & speaker PCM from brain
        while let Some(msg) = link.try_recv() {
            match msg {
                InboundFrame::SpeakerPcm32k(pcm) => {
                    audio.push_pcm_32k(&pcm);
                }
                InboundFrame::Command(cmd) => match cmd {
                    BodyCommand::SetMotors {
                        left,
                        right,
                        lift,
                        head,
                        ttl_ms,
                    } => {
                        // Never (re-)arm the motors from a link that is down
                        if connected {
                            guardian.set_motor_request(
                                MotorRequest {
                                    left,
                                    right,
                                    lift,
                                    head,
                                },
                                ttl_ms,
                            );
                        }
                    }
                    BodyCommand::SetLeds {
                        front,
                        middle,
                        back,
                    } => {
                        spine.set_leds(front, middle, back);
                    }
                    BodyCommand::SetFace(fs) => {
                        if let Some(b) = fs.brightness {
                            normal_brightness = b;
                            if flashlight == FlashlightMode::Off {
                                lcd.set_brightness(b);
                            }
                        }
                        if fs.emotion != face_state.emotion {
                            face.trigger_blink();
                        }
                        face_state = fs;
                    }
                    BodyCommand::SetFlashlight { mode } => {
                        flashlight = mode;
                        // Let the render loop apply the night level again
                        night_dimmed = false;
                        match mode {
                            FlashlightMode::Off => {
                                lcd.set_brightness(normal_brightness);
                            }
                            FlashlightMode::Visor => {
                                lcd.set_brightness(20);
                            }
                            FlashlightMode::FullWhite => {
                                lcd.set_brightness(20);
                                spine.set_leds([255, 255, 255], [255, 255, 255], [255, 255, 255]);
                            }
                        }
                    }
                    BodyCommand::PlayChirp { preset } => {
                        if !guardian.config.quiet_mode {
                            audio.play_chirp(preset);
                        }
                    }
                    BodyCommand::ClearAudio => {
                        audio.clear();
                    }
                    BodyCommand::CalibrateCliffs => {
                        let snap = spine.snapshot();
                        let (thresholds, baseline, air_baseline) = guardian.calibrate_cliffs_stage(
                            vector_proto::CliffCalibStage::DarkFloor,
                            snap.cliffs,
                        );
                        eprintln!(
                            "[body] Cliffs calibrated (dark_floor): baseline={:?} air={:?} thresholds={:?}",
                            baseline, air_baseline, thresholds
                        );
                        link.send(OutboundFrame::Event(BodyEvent::CliffCalibrated {
                            thresholds,
                            baseline,
                            air_baseline,
                            stage: Some(vector_proto::CliffCalibStage::DarkFloor),
                        }));
                    }
                    BodyCommand::CalibrateCliffsStage { stage } => {
                        let snap = spine.snapshot();
                        let (thresholds, baseline, air_baseline) =
                            guardian.calibrate_cliffs_stage(stage, snap.cliffs);
                        eprintln!(
                            "[body] Cliffs calibrated ({:?}): baseline={:?} air={:?} thresholds={:?}",
                            stage, baseline, air_baseline, thresholds
                        );
                        link.send(OutboundFrame::Event(BodyEvent::CliffCalibrated {
                            thresholds,
                            baseline,
                            air_baseline,
                            stage: Some(stage),
                        }));
                    }
                    BodyCommand::SetSafetyConfig {
                        cliff_thresholds,
                        quiet_mode,
                        low_battery_volts,
                    } => {
                        // Values are clamped to safe ranges before being applied and persisted
                        guardian
                            .config
                            .apply_update(cliff_thresholds, quiet_mode, low_battery_volts);
                        guardian.config.save();
                    }
                    BodyCommand::SetCamera { enabled, fps } => {
                        cam.set_stream(enabled, fps);
                    }
                    BodyCommand::EmergencyStop => {
                        guardian.emergency_stop();
                        spine.stop_motors();
                        audio.clear();
                    }
                },
            }
        }

        // 2. Read Spine + IMU & evaluate <20ms local safety reflexes
        let snap = spine.snapshot();
        // A failed IMU read stays `None` so the guardian can tell it apart from |a| = 0
        let imu_read = imu_dev.read_sample().ok();
        if let Some(s) = imu_read {
            last_imu = s;
        }
        let imu_sample = last_imu;
        // The strip is read every tick so its baseline keeps tracking, but a touch only counts
        // while the wheels are still: motor noise must never look like a tap during a drive.
        let touch_now = guardian.is_touched(snap.touch_raw);
        let (safe_m, trip) = guardian.evaluate(&snap, imu_read.as_ref(), tick_start);
        if safe_m.left.abs() > 0.02 || safe_m.right.abs() > 0.02 {
            wheels_still_since = tick_start;
        }
        let touched =
            touch_now && tick_start.duration_since(wheels_still_since) > Duration::from_millis(400);

        // Written every tick (even when unchanged): this also refreshes the Spine thread's deadman
        // stamp, without which it transmits zero motor outputs.
        spine.set_motors_normalized(safe_m.left, safe_m.right, safe_m.lift, safe_m.head);

        if trip != last_trip {
            if trip != SafetyTrip::None {
                eprintln!("[safety] TRIP {:?}: {}", trip, guardian.last_trip_detail);
                if trip == SafetyTrip::Cliff || trip == SafetyTrip::PickedUp {
                    face_state.emotion = Emotion::Startled;
                    if !guardian.config.quiet_mode {
                        audio.play_chirp(ChirpPreset::Startled);
                    }
                }
                link.send(OutboundFrame::Event(BodyEvent::SafetyEvent {
                    trip,
                    detail: guardian.last_trip_detail.clone(),
                }));
            }
            last_trip = trip;
        }

        // 3. Local touch tap & button press detection
        if touched && !prev_touched {
            touch_start = tick_start;
            petting = false;
        } else if touched && tick_start.duration_since(touch_start) > Duration::from_millis(900) {
            // Longer than a tap: he is being stroked. Hearts need no brain.
            if !petting {
                petting = true;
                eprintln!("[body] Back stroked -> hearts");
                if !guardian.config.quiet_mode {
                    audio.play_chirp(ChirpPreset::Happy);
                }
                link.send(OutboundFrame::Event(BodyEvent::Petted {
                    timestamp_ms: now_ms(),
                }));
            }
            pet_until = tick_start + Duration::from_millis(1800);
        } else if !touched && prev_touched {
            let held = tick_start.duration_since(touch_start);
            if held >= Duration::from_millis(40) && held <= Duration::from_millis(900) {
                eprintln!("[body] Back touch tap -> Listening");
                face_state.emotion = Emotion::Listening;
                if !guardian.config.quiet_mode {
                    audio.play_chirp(ChirpPreset::Listening);
                }
                link.send(OutboundFrame::Event(BodyEvent::TouchTap {
                    timestamp_ms: now_ms(),
                }));
            }
        }
        prev_touched = touched;

        if snap.button_pressed && !prev_btn {
            btn_start = tick_start;
        } else if !snap.button_pressed && prev_btn {
            let held = tick_start.duration_since(btn_start);
            let long_press = held >= Duration::from_secs(2);
            link.send(OutboundFrame::Event(BodyEvent::ButtonPress {
                timestamp_ms: now_ms(),
                long_press,
            }));
            if long_press {
                eprintln!("[body] Back button long-press -> exiting cleanly");
                break;
            }
        }
        prev_btn = snap.button_pressed;

        // 4. Stream telemetry @ 20 Hz, mic PCM @ 25 Hz (640 samples/40ms), camera JPEG @ configured FPS
        if connected {
            if last_telem.elapsed() >= Duration::from_millis(50) {
                let telem = TelemetryFrame {
                    seq: snap.seq,
                    timestamp_ms: now_ms(),
                    encoders: snap.encoders,
                    cliffs: snap.cliffs,
                    battery_volts: snap.battery_volts,
                    charger_volts: snap.charger_volts,
                    on_charger: snap.charger_volts > 4.0,
                    battery_flags: snap.battery_flags,
                    body_temp_c: snap.body_temp_c,
                    touch_raw: snap.touch_raw,
                    touched,
                    button_pressed: snap.button_pressed,
                    prox: snap.prox,
                    imu: imu_sample,
                    safety_trip: trip,
                    emotion: face_state.emotion,
                    cam_luma: cam.latest_luma(),
                    flashlight,
                    cliff_mask: guardian.cliff_mask,
                    cliff_gray_mask: guardian.cliff_gray_mask,
                };
                link.send(OutboundFrame::Event(BodyEvent::Telemetry(telem)));
                last_telem = tick_start;
            }

            if last_mic.elapsed() >= Duration::from_millis(40) {
                mic_buf.clear();
                spine.drain_mic_pcm(&mut mic_buf, 1280);
                if !mic_buf.is_empty() {
                    link.send(OutboundFrame::MicPcm16k(mic_buf.clone()));
                }
                last_mic = tick_start;
            }

            if let Some((seq, jpeg, _meta)) = cam.take_newer_jpeg(last_cam_seq) {
                last_cam_seq = seq;
                link.send(OutboundFrame::CameraJpeg(jpeg));
            }
        } else {
            // Drain mic queue when disconnected so memory stays flat
            mic_buf.clear();
            spine.drain_mic_pcm(&mut mic_buf, 2048);
        }

        // 5. Render procedural eyes @ 60 Hz (auto-switch to Speaking pulse while audio plays)
        let mut render_state = face_state.clone();
        if audio.is_playing() && render_state.emotion == Emotion::Neutral {
            render_state.emotion = Emotion::Speaking;
        }
        // A call screen outranks hearts so a stroke cannot hide who is ringing.
        if tick_start < pet_until
            && !matches!(render_state.screen, Some(Screen::Ringing { .. } | Screen::InCall { .. }))
        {
            render_state.screen = Some(Screen::Hearts);
            render_state.emotion = Emotion::Happy;
        }
        let dim = matches!(render_state.screen, Some(Screen::Night)) && flashlight == FlashlightMode::Off;
        if dim != night_dimmed {
            night_dimmed = dim;
            if flashlight == FlashlightMode::Off {
                lcd.set_brightness(if dim { normal_brightness.min(2) } else { normal_brightness });
            }
        }
        let pixels = face.render_with_flashlight(&render_state, dt, audio.current_rms(), flashlight);
        lcd.draw_rgb565(pixels);

        let spent = tick_start.elapsed();
        if spent < frame_period {
            std::thread::sleep(frame_period - spent);
        }
    }

    eprintln!("[body] Shutting down cleanly...");
    spine.stop_motors();
    spine.set_leds([0, 0, 0], [0, 0, 0], [0, 0, 0]);
    lcd.shutdown();
    Ok(())
}

/// Hold a motor command for `dur`, re-sending it like the main loop does so the Spine
/// thread's deadman (which zeroes motors when the command is not refreshed) stays satisfied.
fn hold_motors(spine: &SpineBus, left: f32, right: f32, lift: f32, head: f32, dur: Duration) {
    let end = Instant::now() + dur;
    while Instant::now() < end {
        spine.set_motors_normalized(left, right, lift, head);
        std::thread::sleep(Duration::from_millis(10));
    }
}

fn run_motor_test() -> Result<()> {
    let spine = SpineBus::start()?;
    spine.set_leds([0, 255, 120], [0, 120, 255], [255, 80, 0]);
    std::thread::sleep(Duration::from_millis(120));
    let s0 = spine.snapshot();
    eprintln!(
        "[motor-test] start: rx={} tx={} crc_err={} nack={} last_ack={} enc=[L:{}, R:{}, Lift:{}, Head:{}]",
        s0.rx_frames, s0.tx_frames, s0.crc_errors, s0.nack_count, s0.last_ack,
        s0.encoders[0].pos, s0.encoders[1].pos, s0.encoders[2].pos, s0.encoders[3].pos
    );

    // Gentle head nod up then down (safe even on charger)
    hold_motors(&spine, 0.0, 0.0, 0.0, 0.55, Duration::from_millis(320));
    let s1 = spine.snapshot();
    eprintln!(
        "[motor-test] after head +0.55: tx={} nack={} enc=[L:{}, R:{}, Lift:{}, Head:{}] (dHead={})",
        s1.tx_frames, s1.nack_count,
        s1.encoders[0].pos, s1.encoders[1].pos, s1.encoders[2].pos, s1.encoders[3].pos,
        s1.encoders[3].pos - s0.encoders[3].pos
    );

    hold_motors(&spine, 0.0, 0.0, 0.0, -0.55, Duration::from_millis(320));
    spine.stop_motors();
    let s2 = spine.snapshot();
    eprintln!(
        "[motor-test] after head -0.55: tx={} nack={} enc=[L:{}, R:{}, Lift:{}, Head:{}] (dHead={})",
        s2.tx_frames, s2.nack_count,
        s2.encoders[0].pos, s2.encoders[1].pos, s2.encoders[2].pos, s2.encoders[3].pos,
        s2.encoders[3].pos - s1.encoders[3].pos
    );

    // Gentle lift raise then lower
    hold_motors(&spine, 0.0, 0.0, 0.60, 0.0, Duration::from_millis(320));
    let s3 = spine.snapshot();
    eprintln!(
        "[motor-test] after lift +0.60: tx={} nack={} enc=[L:{}, R:{}, Lift:{}, Head:{}] (dLift={})",
        s3.tx_frames, s3.nack_count,
        s3.encoders[0].pos, s3.encoders[1].pos, s3.encoders[2].pos, s3.encoders[3].pos,
        s3.encoders[2].pos - s2.encoders[2].pos
    );

    hold_motors(&spine, 0.0, 0.0, -0.55, 0.0, Duration::from_millis(320));
    spine.stop_motors();
    let s4 = spine.snapshot();
    eprintln!(
        "[motor-test] after lift -0.55: tx={} nack={} enc=[L:{}, R:{}, Lift:{}, Head:{}] (dLift={})",
        s4.tx_frames, s4.nack_count,
        s4.encoders[0].pos, s4.encoders[1].pos, s4.encoders[2].pos, s4.encoders[3].pos,
        s4.encoders[2].pos - s3.encoders[2].pos
    );
    Ok(())
}

fn run_probe(esn: &str) -> Result<()> {
    let mut lcd = VectorLcd::init()?;
    let w = lcd.kind.width();
    let h = lcd.kind.height();
    eprintln!("[probe] LCD OK: {:?} ({}x{})", lcd.kind, w, h);

    let audio = AudioEngine::start();
    let mut face = FaceRenderer::new(w, h);
    audio.play_chirp(ChirpPreset::Ack);

    let spine = SpineBus::start()?;
    spine.set_leds([0, 180, 140], [0, 100, 180], [0, 40, 120]);
    eprintln!("[probe] Spine UART OK");

    let mut imu_dev = Bmi160Imu::open()?;
    eprintln!("[probe] BMI160 IMU OK: chip_id=0x{:02x}", imu_dev.chip_id);
    imu_dev.calibrate_gyro_bias();
    eprintln!(
        "[probe] IMU gyro bias: [{:.2}, {:.2}, {:.2}] deg/s",
        imu_dev.gyro_bias_dps[0], imu_dev.gyro_bias_dps[1], imu_dev.gyro_bias_dps[2]
    );

    let cam = VectorCamera::start(5)?;
    eprintln!("[probe] Camera IPC started, waiting for frames...");

    let mut guardian = SafetyGuardian::new();
    let start = Instant::now();
    let mut last_tick = Instant::now();
    let mut last_print = Instant::now() - Duration::from_secs(1);
    let mut last_cam_seq = 0u64;
    let mut saved_jpg = false;
    let mut total_mic_samples = 0usize;
    let mut mic_scratch = Vec::new();

    let state = FaceState {
        emotion: Emotion::Curious,
        gaze_x: 0.0,
        gaze_y: 0.0,
        accent_rgb: None,
        overlay_text: Some(format!("PROBE {}", esn)),
        brightness: None,
        ..Default::default()
    };

    while start.elapsed() < Duration::from_secs(4) {
        let now = Instant::now();
        let dt = now.duration_since(last_tick).as_secs_f32();
        last_tick = now;

        let snap = spine.snapshot();
        let imu_read = imu_dev.read_sample().ok();
        let imu_sample = imu_read.unwrap_or_default();
        let (_safe_motors, trip) = guardian.evaluate(&snap, imu_read.as_ref(), now);
        spine.stop_motors();

        mic_scratch.clear();
        spine.drain_mic_pcm(&mut mic_scratch, 2048);
        total_mic_samples += mic_scratch.len();

        if let Some((seq, jpeg, meta)) = cam.take_newer_jpeg(last_cam_seq) {
            last_cam_seq = seq;
            if !saved_jpg && seq >= 7 {
                if std::fs::write("/data/dev/probe.jpg", &jpeg[..]).is_ok() {
                    saved_jpg = true;
                    eprintln!(
                        "[probe] Saved /data/dev/probe.jpg ({} bytes, raw {}x{} bpr={} fmt={}, out {}x{}, luma={:.1}, exp={}ms gain={:.2})",
                        jpeg.len(),
                        meta.raw_width,
                        meta.raw_height,
                        meta.bytes_per_row,
                        meta.format,
                        meta.out_width,
                        meta.out_height,
                        meta.mean_luma,
                        meta.exposure_ms,
                        meta.gain
                    );
                }
            }
        }

        if last_print.elapsed() >= Duration::from_millis(750) {
            eprintln!(
                "[probe] rx={} crc_err={} batt={:.2}V chg={:.2}V temp={}C cliffs={:?} prox={}mm(sig={}) touch={} btn={} imu_a=[{:.2},{:.2},{:.2}]g imu_g=[{:.1},{:.1},{:.1}]dps mic_rms={:.4} trip={:?}",
                snap.rx_frames,
                snap.crc_errors,
                snap.battery_volts,
                snap.charger_volts,
                snap.body_temp_c,
                snap.cliffs,
                snap.prox.raw_range_mm,
                snap.prox.signal_rate_mcps,
                snap.touch_raw,
                snap.button_pressed,
                imu_sample.accel_g[0],
                imu_sample.accel_g[1],
                imu_sample.accel_g[2],
                imu_sample.gyro_dps[0],
                imu_sample.gyro_dps[1],
                imu_sample.gyro_dps[2],
                snap.mic_rms,
                trip
            );
            last_print = Instant::now();
        }

        let pixels = face.render(&state, dt, audio.current_rms());
        lcd.draw_rgb565(pixels);
        std::thread::sleep(Duration::from_millis(16));
    }

    eprintln!(
        "[probe] Done: cam_frames={} saved_jpg={} mic_samples={} (~{:.0} Hz)",
        last_cam_seq,
        saved_jpg,
        total_mic_samples,
        (total_mic_samples as f32) / 4.0
    );
    audio.play_chirp(ChirpPreset::Happy);
    std::thread::sleep(Duration::from_millis(350));
    lcd.clear();
    Ok(())
}

fn run_demo(esn: &str) -> Result<()> {
    let mut lcd = VectorLcd::init()?;
    let w = lcd.kind.width();
    let h = lcd.kind.height();
    eprintln!("LCD initialized: {:?} ({}x{})", lcd.kind, w, h);

    let audio = AudioEngine::start();
    let mut face = FaceRenderer::new(w, h);

    let sequence: &[(Emotion, ChirpPreset, f32, f32, &str, f32)] = &[
        (Emotion::Neutral, ChirpPreset::Hello, 0.0, 0.0, "VECTOR RUST M1", 1.8),
        (Emotion::Curious, ChirpPreset::Curious, 0.55, -0.25, "CURIOUS", 1.6),
        (Emotion::Happy, ChirpPreset::Happy, 0.0, 0.0, "HAPPY!", 1.6),
        (Emotion::Listening, ChirpPreset::Listening, -0.35, -0.15, "LISTENING", 1.6),
        (Emotion::Thinking, ChirpPreset::Thinking, 0.25, -0.40, "THINKING", 1.5),
        (Emotion::Alert, ChirpPreset::Alert, 0.0, 0.0, "ALERT", 1.4),
        (Emotion::Sleepy, ChirpPreset::Sleepy, 0.0, 0.20, esn, 1.5),
    ];

    let frame_period = Duration::from_micros(16_667);
    let mut total_frames = 0u64;
    let demo_start = Instant::now();

    for &(emotion, chirp, gx, gy, label, dur_s) in sequence {
        audio.play_chirp(chirp);
        let state = FaceState {
            emotion,
            gaze_x: gx,
            gaze_y: gy,
            accent_rgb: None,
            overlay_text: Some(label.to_string()),
            brightness: None,
            ..Default::default()
        };
        let step_start = Instant::now();
        let mut last = Instant::now();
        while step_start.elapsed().as_secs_f32() < dur_s {
            let now = Instant::now();
            let dt = now.duration_since(last).as_secs_f32();
            last = now;
            let rms = audio.current_rms();
            let pixels = face.render(&state, dt, rms);
            lcd.draw_rgb565(pixels);
            total_frames += 1;
            let spent = now.elapsed();
            if spent < frame_period {
                std::thread::sleep(frame_period - spent);
            }
        }
    }

    let elapsed = demo_start.elapsed().as_secs_f32();
    eprintln!(
        "M1 demo complete: {} frames in {:.2}s ({:.1} FPS)",
        total_frames,
        elapsed,
        (total_frames as f32) / elapsed
    );
    lcd.clear();
    Ok(())
}
