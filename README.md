# vector-brain

A Rust-native autonomous body daemon (`vector-body`) and LAN spatial/voice/autonomy brain (`vector-brain`) for unlocked **Anki / DDL Vector 2.0** robots.

Keeps WireOS intact as a one-command fallback (`systemctl start anki-robot.target`), leaves `/factory` untouched, and replaces the stock cloud stack with a 100% local, expressive, mapping, voice-enabled robot platform.

## Architecture

- **`crates/vector-proto`** — Shared binary WebSocket framing and JSON protocol (`BodyEvent`, `BodyCommand`, telemetry, face state, chirps, safety trips).
- **`crates/vector-body`** — Static ARMv7 (`armv7-unknown-linux-musleabihf`, ~1 MB) on-robot daemon:
  - **LCD (`lcd.rs`, `face.rs`)**: 60 Hz procedural spring-animated eyes & captions over SPI (`/dev/spidev1.0`, Midas 160×80 & Santek 184×96).
  - **Audio (`audio.rs`)**: Real-time 32 kHz mono ALSA synthesizer chirps + streaming 32 kHz TTS speaker playback (`hw:0,0`).
  - **Spine (`spine.rs`)**: Pure-Rust 3 Mbps UART driver (`/dev/ttyHS0`) with Anki CRC32, 200 Hz telemetry (encoders, 4 IR cliffs, ToF proximity, battery/charger, touch, button), 100 Hz motor/LED control, and 4-mic broadside-beamformed 16 kHz PCM audio.
  - **IMU (`imu.rs`)**: Pure-Rust BMI160 SPI driver (`/dev/spidev0.0`) with stationary gyro bias calibration.
  - **Camera (`camera.rs`)**: Pure-Rust `mm-anki-camera` UNIX IPC + Qualcomm ION `mmap` ring buffer client with fast MIPI RAW10 half-res debayering, auto-exposure, grey-world AWB, and JPEG encoding.
  - **Local Safety Guardian (`safety.rs`)**: `<20 ms` on-robot cliff stop (with dark-floor calibration persisted to `/data/dev/safety.json`), pickup/tilt stop, motor stall protection, deadman `ttl_ms` auto-stop, thermal & low-battery guards.
- **`crates/vector-brain`** — LAN server (Axum + Tokio):
  - **Live Web Cockpit (`/`) & Capabilities (`/api/capabilities`)**: Live 2MP camera feed with charger & AprilTag overlays, interactive 2D occupancy floorplan (click-to-navigate + drag virtual no-go walls), telemetry HUD, WASD/touch manual drive, emotion/chirp triggers, ask/say prompt, two-point cliff calibration, quiet hours toggle, and real-time `/ws/cockpit` state sync.
  - **Voice Pipeline (`voice.rs`, `familiar.rs`, `audio_util.rs`)**: LAN-side energy VAD + hands-free wake word (`"hey vector"`) + back-touch tap-to-talk, wired into [Familiar](https://github.com/esko997/familiar) (`/v1/audio/transcriptions`, `/v1/turns`, `/v1/audio/speech`, `/v1/agents/attention`) or standalone OpenAI-compatible LLM/VLM/Whisper/Kokoro endpoints, with sentence-chunked TTS streaming to cut time-to-first-audio.
  - **Vision & Spatial Mapping (`vision.rs`, `map.rs`)**: Pure-Rust `tag36h11` AprilTag detector (IDs 0–15, all 4 rotations) + printable baseboard AprilTag sheet (`/api/apriltags.html`), scale-invariant native charger fiducial detector, wheel + gravity-projected IMU odometry, ToF raycast 2D occupancy grid, room dimension estimation, AprilTag relocalization, and A* path planning.
  - **Autonomy (`autonomy.rs`)**: Closed-loop curious roaming, periodic VLM curiosity & room labeling, automatic low-battery return-to-home, visual charger docking (align → 180° pivot → reverse onto contacts with retry), quiet hours sleep, and Familiar/SIDE2 physical alerts.
  - **MCP Server (`/mcp` & `--mcp` stdio)**: Exposes `vector_status`, `vector_snapshot`, `vector_emote`, `vector_say`, `vector_drive`, `vector_set_mode`, `vector_map`, `vector_goto`, `vector_notify`, `vector_world`, `vector_flashlight`, and `vector_keepout`.
- **`android/`** — Native Kotlin + Jetpack Compose Android Cockpit client (adaptive dual-pane layout for foldables like Samsung Galaxy Z Fold8 and compact 4-tab layout for cover screens/phones). Syncs live with `/` via `/api/capabilities`, `/api/status`, `/api/map`, `/api/snapshot.jpg`, and `/ws/cockpit`. Build with `./gradlew assembleDebug` (optionally pass `-PvectorBrainDefaultUrl=http://<lan-ip>:8765` to pre-fill the server URL).

## Quickstart

### 1. Build

```bash
# Cross-compile static ARMv7 body daemon for Vector 2.0
rustup target add armv7-unknown-linux-musleabihf
cargo build --release --target armv7-unknown-linux-musleabihf -p vector-body

# Build LAN brain server
cargo build --release -p vector-brain

# Run unit tests (AprilTag, charger detection, A*, relocalization, audio, wake word)
cargo test --workspace
```

### 2. Deploy & Run

```bash
# Start vector-brain on your LAN host (configure Familiar or OpenAI-compatible endpoints via env vars)
export VECTOR_BIND=0.0.0.0:8765
# Optional Familiar integration:
# export VECTOR_FAMILIAR_URL=https://<familiar-host>:18787
# export VECTOR_FAMILIAR_TOKEN_FILE=~/.config/vector-brain/familiar.token
# export VECTOR_FAMILIAR_CA_CERT=~/.config/vector-brain/familiar-ca.crt
# Optional standalone LLM/VLM/Whisper/Kokoro endpoints:
# export VECTOR_LLM_URL=http://<llm-host>:8080/v1
# export VECTOR_VLM_URL=http://<vlm-host>:8080/v1
# export VECTOR_WHISPER_URL=http://<whisper-host>:8880
# export VECTOR_TTS_URL=http://<tts-host>:8881
./target/release/vector-brain
```

Deploy and launch `vector-body` on Vector (with instant WireOS restore):

```bash
VECTOR_HOST=vector ./scripts/vector-mode.sh deploy
VECTOR_HOST=vector VECTOR_BRAIN_URL=ws://<brain-lan-ip>:8765/ws/body ./scripts/vector-mode.sh start

# Return Vector to stock WireOS at any time:
VECTOR_HOST=vector ./scripts/vector-mode.sh stop
```

Open the Live Cockpit at `http://<brain-lan-ip>:8765/` and print baseboard AprilTags at `http://<brain-lan-ip>:8765/api/apriltags.html`.

### 3. Container Deployment

```bash
podman build -t vector-brain -f Containerfile .
podman run -d --name vector-brain -p 8765:8765 -v vector-brain-data:/data \
  -e VECTOR_FAMILIAR_URL=... \
  -e VECTOR_FAMILIAR_TOKEN=... \
  vector-brain
```

## On-Robot Diagnostic Modes

```bash
# 60 Hz procedural eye & 32 kHz chirp showcase
/data/dev/vector-body --demo

# Hardware probe (Spine UART, BMI160 IMU, 2MP camera snapshot -> /data/dev/probe.jpg, safety guardian)
/data/dev/vector-body --probe
```

## License

MIT
