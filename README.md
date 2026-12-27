# vector-brain

A Rust-native autonomous body daemon (`vector-body`) and LAN spatial, voice, and autonomy brain (`vector-brain`) for unlocked **Anki / DDL Vector 2.0** robots.

Keeps stock WireOS intact as a one-command fallback (`systemctl start anki-robot.target`), leaves `/factory` untouched, and replaces the stock cloud stack with a 100% local, expressive, mapping, voice-enabled robot platform.

## Prerequisites & Hardware Setup

- **Unlocked Vector 2.0 running WireOS** (e.g., unlocked via OSKR / WireOS unlock flow) with root SSH access over your local network (default SSH alias `vector`, configurable via `VECTOR_HOST`).
- **LAN host** running Linux (x86-64 or ARM64) to host `vector-brain` — native Rust binary or rootless Podman container.
- **Optional AI backends**: connect to [Familiar](https://github.com/esko997/familiar) for unified voice/chat/agent alerts, or point directly at any OpenAI-compatible LLM, VLM, Whisper STT, and Kokoro TTS endpoints.

## Architecture

| Component | Role |
| --- | --- |
| **`crates/vector-proto`** | Shared binary WebSocket framing and JSON protocol (`BodyEvent`, `BodyCommand`, telemetry, face state, chirps, safety trips). |
| **`crates/vector-body`** | Static ARMv7 (`armv7-unknown-linux-musleabihf`, ~1 MB) on-robot daemon driving SPI LCD eyes (60 Hz Midas 160×80 & Santek 184×96), 32 kHz ALSA chirps & TTS playback, 3 Mbps Spine UART (200 Hz telemetry, 100 Hz motors/LEDs, 4-mic 16 kHz beamformed audio), BMI160 SPI IMU, `mm-anki-camera` ION 2MP camera, and a `<20 ms` local Safety Guardian (cliff stop with dark-floor calibration, pickup/tilt, stall, deadman `ttl_ms`, thermal & low-battery guards). |
| **`crates/vector-brain`** | LAN Axum + Tokio server providing the Live Web Cockpit (`/`), Capabilities API (`/api/capabilities`), LAN voice pipeline (energy VAD, hands-free wake word `"hey vector"`, tap-to-talk, sentence-chunked TTS), pure-Rust `tag36h11` AprilTag & charger fiducial vision, 2D ToF occupancy mapping + A* navigation, autonomous roaming/curiosity/visual docking/nightly schedules, and an MCP server (`/mcp` & `--mcp` stdio). |
| **`crates/vector-sim`** | Simulation and spatial/navigation testing crate. |
| **`android/`** | Native Kotlin + Jetpack Compose Android Cockpit client (adaptive dual-pane layout for foldables and compact 4-tab layout for phones) syncing live over `/api/*` and `/ws/cockpit`. |

## Map and routes

Open `/map` on the brain to inspect stored occupancy, edit routes, pin walkthrough landmarks and compare travel with stuck incidents. The [map and route guide](docs/map-routes.md) covers coordinate frames, safety checks, private storage, the API and the aggregate metrics endpoint.

Under **Activity**, choose **Save JSON** to export a [recent motion trace](docs/dock-trace.md) with wheel commands, sensor packets and docking decisions.

## Quickstart

### 1. Build

```bash
# Cross-compile the static ARMv7 body daemon for Vector 2.0
rustup target add armv7-unknown-linux-musleabihf
cargo build --release --target armv7-unknown-linux-musleabihf -p vector-body

# Build the LAN brain server
cargo build --release -p vector-brain

# Run workspace unit tests (AprilTag, charger detection, A*, relocalization, audio, wake word)
cargo test --workspace
```

### 2. Run `vector-brain`

```bash
export VECTOR_BIND=0.0.0.0:8765
# Connect to Familiar OR standalone OpenAI-compatible endpoints (see Environment Variables below)
./target/release/vector-brain
```

Or run as a container:

```bash
podman build -t vector-brain -f Containerfile .
podman run -d --name vector-brain -p 8765:8765 -v vector-brain-data:/data \
  -e VECTOR_FAMILIAR_URL=https://<familiar-host>:18787 \
  -e VECTOR_FAMILIAR_TOKEN=<token> \
  vector-brain
```

### 3. Deploy & Switch Modes on Vector

`scripts/vector-mode.sh` deploys `/data/dev/vector-body` and cleanly switches between `vector-body` and stock WireOS without ever letting two processes contend for the Spine UART:

```bash
VECTOR_HOST=vector ./scripts/vector-mode.sh deploy
VECTOR_HOST=vector VECTOR_BRAIN_URL=ws://<brain-lan-ip>:8765/ws/body ./scripts/vector-mode.sh start

# Inspect on-robot logs:
VECTOR_HOST=vector ./scripts/vector-mode.sh logs

# Restore stock WireOS at any time:
VECTOR_HOST=vector ./scripts/vector-mode.sh stop
```

Open the Live Web Cockpit at `http://<brain-lan-ip>:8765/` and print optional baseboard AprilTags at `http://<brain-lan-ip>:8765/api/apriltags.html`.

To build the Android Cockpit APK:

```bash
cd android
./gradlew assembleDebug -PvectorBrainDefaultUrl=http://<brain-lan-ip>:8765
```

## Environment Variables

`vector-brain` loads `~/.config/vector-brain/config.json` (or `VECTOR_CONFIG`) first, applies environment variable overrides, and finally applies CLI flags (`--bind`, `--data-dir`):

| Variable | Default | Purpose |
| --- | --- | --- |
| `VECTOR_CONFIG` | `~/.config/vector-brain/config.json` | Optional JSON config file path |
| `VECTOR_BIND` | `0.0.0.0:8765` | HTTP, WebSocket, Cockpit, and MCP listen address |
| `VECTOR_DATA_DIR` | `~/.local/share/vector-brain` | Persistent map, calibration, schedule, and history directory |
| `VECTOR_FAMILIAR_URL` | — | Optional [Familiar](https://github.com/esko997/familiar) base URL (e.g. `https://<host>:18787`) |
| `VECTOR_FAMILIAR_TOKEN` | — | Familiar bearer token (never logged) |
| `VECTOR_FAMILIAR_TOKEN_FILE` | — | File path containing the Familiar bearer token |
| `VECTOR_FAMILIAR_CA_CERT` | — | Custom PEM CA certificate for self-signed Familiar HTTPS |
| `VECTOR_FAMILIAR_RESOLVE_IP` | — | Optional IP override for Familiar hostname while keeping strict TLS SNI/SAN verification |
| `VECTOR_LLM_URL` | — | Standalone OpenAI-compatible chat base URL (e.g. `http://<host>:8080/v1`) |
| `VECTOR_LLM_MODEL` | `default` | Chat model identifier |
| `VECTOR_LLM_API_KEY` | — | Optional bearer API key for standalone LLM/VLM |
| `VECTOR_VLM_URL` | `VECTOR_LLM_URL` | Vision-language model base URL for visual curiosity |
| `VECTOR_VLM_MODEL` | `default` | VLM model identifier |
| `VECTOR_WHISPER_URL` | — | Standalone Whisper STT endpoint (`/v1/audio/transcriptions`) |
| `VECTOR_TTS_URL` | — | Standalone Kokoro / OpenAI TTS endpoint (`/v1/audio/speech`) |
| `VECTOR_TTS_VOICE` | `af_heart` | TTS voice preset |
| `VECTOR_QUIET_START` | `22` | Quiet hours start hour (local 24-hour clock) |
| `VECTOR_QUIET_END` | `7` | Quiet hours end hour (local 24-hour clock) |
| `VECTOR_VLM_INTERVAL_SECS` | `45` | Periodic VLM curiosity interval in seconds (`0` disables) |
| `VECTOR_BRAIN_HTTP` | `http://127.0.0.1:8765/mcp` | Target HTTP MCP endpoint when running `vector-brain --mcp` stdio bridge |

## MCP Tools

Served directly over Streamable HTTP at `POST /mcp`, or via stdio proxy with `vector-brain --mcp`:

| Tool | Purpose |
| --- | --- |
| `vector_status` | Live telemetry (battery, charger, cliffs, ToF proximity, IMU, pose, mode, vision overlays) |
| `vector_snapshot` | Latest JPEG camera frame from Vector's 2MP camera |
| `vector_emote` | Set procedural face emotion, gaze, LCD caption, chirp sound, and backpack LEDs |
| `vector_say` | Speak text via Familiar/Kokoro TTS with synchronized expressive eyes |
| `vector_drive` | Drive treads, head, or lift with an automatic safety `ttl_ms` stop |
| `vector_set_mode` | Switch autonomy mode (`idle`, `curious_roam`, `scan_360`, `returning_home`, `visual_docking`, `quiet_sleep`, cliff calibration) |
| `vector_map` | 2D floorplan dimensions, explored area, discovered AprilTags, rooms, and pose |
| `vector_goto` | Plan an A* path and navigate to `(x_mm, y_mm)` or a named room / AprilTag |
| `vector_notify` | Trigger a physical alert (perk up, chirp, amber LEDs, caption, optional speech; honors quiet hours) |
| `vector_world` | Natural-language spatial world model summary (pose, rooms, objects, hazards, keyframes) |
| `vector_flashlight` | Set low-light LCD/LED flashlight policy (`auto`, `visor`, `full_white`, `off`) |
| `vector_keepout` | List, add, or clear permanent virtual cliff/stair no-go barrier lines |
| `vector_schedule` | Configure mapping patrols, [short surveys and docking tests](docs/short-survey.md) |

## On-Robot Diagnostic Modes

```bash
# 60 Hz procedural eye & 32 kHz chirp showcase
/data/dev/vector-body --demo

# Hardware probe (Spine UART, BMI160 IMU, 2MP camera snapshot -> /data/dev/probe.jpg, safety guardian)
/data/dev/vector-body --probe
```

## License

MIT
