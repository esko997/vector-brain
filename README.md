# vector-brain

Rust-native autonomous body daemon (`vector-body`) and LAN spatial/voice/autonomy brain (`vector-brain`) for an unlocked **Vector 2.0** robot running WireOS.

## Architecture

- **`crates/vector-proto`** — Shared telemetry, command, audio, camera, and map wire protocol.
- **`crates/vector-body`** — Static ARMv7 (`armv7-unknown-linux-musleabihf`) daemon deployed to `/data/dev/vector-body`:
  - 60 Hz procedural eye & expression renderer for Vector 2.0 (160×80 Midas) and 1.0 (184×96 Santek) SPI LCDs
  - Real-time 32 kHz mono ALSA procedural chirp synthesizer + streaming TTS playback (no Wwise)
  - 3 Mbps UART Spine driver (`/dev/ttyHS0` — motors, encoders, cliffs, touch, battery, ToF proximity, backpack LEDs, 4-mic PCM)
  - BMI160 SPI IMU driver (`/dev/spidev0.0`) and `mm-anki-camera` IPC client
  - Local <20 ms safety reflexes (cliff stop, pickup/tilt stop, stall timeout, low-battery & LAN-drop auto-dock)
- **`crates/vector-brain`** — Container-ready LAN Rust service:
  - Live web cockpit (2D floorplan map, AprilTag landmarks, live camera, telemetry, manual controls)
  - AprilTag-anchored 2D occupancy/room-dimension mapper & autonomous visual charger docking
  - LAN wake-word + VAD + tap-to-talk voice bridge to Familiar / OpenAI-compatible local LLM, Whisper, Kokoro TTS, and SearXNG
  - Streamable HTTP & stdio MCP server for agent/assistant integration

## Building

```sh
# Cross-compile static ARMv7 binary for Vector
cargo build --release --target armv7-unknown-linux-musleabihf -p vector-body

# Build LAN brain
cargo build --release -p vector-brain
```

## Safe Robot Workflow

WireOS stays untouched on `/`. All custom binaries live under `/data/dev/`:

```sh
scp -O target/armv7-unknown-linux-musleabihf/release/vector-body vector:/data/dev/
ssh vector 'systemctl stop anki-robot.target && /data/dev/vector-body --demo'
ssh vector 'systemctl start anki-robot.target'
```
