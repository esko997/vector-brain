# Reviewing a return to the charger

Open **Map → Activity → Recent motion → Save JSON** on the running brain. The export contains the latest 8,192 records across drives in this process. The button works even if the body has gone offline. A saved HTML map has no link to the live recorder.

A bookmark to `/map#motion` opens the Activity tab at Recent motion. The Android cockpit links there from Activity. Opening the page does not read the trace or start a download. On older brains choose Activity and look for Recent motion.

The record covers navigation, exploration, turns, and wheel commands. It includes 45 seconds of settling after motion, so a sustained contact can be checked after the wheels stop. A loss of power in charging mode reopens capture. Quiet periods can have gaps. On a typical return, 20 body packets, 10 motor writes and 10 decisions per second give about three minutes of history before older entries expire. Export promptly. A brain restart clears the buffer. The [journey log](map-routes.md) and [range surveys](range-survey.md) keep their usual, separate retention.

## Inspect the evidence

Open the [offline inspector](dock-trace.html) locally, then select the exported motion JSON. It runs in a browser with no server and no network access. Select a recording section, jump to a reverse, or step between body samples. The voltage and sensor plots include the recorded samples. The two encoder curves start at zero for each continuous section. A new hold after a power interruption cannot undo that interruption. Validate the first return separately.

The page counts distinct fresh ID 0 frames. It marks each rear sensor’s first bright-to-dark change during a reverse. A dark band can be unrelated to the tray, so those marks alone do not prove correct entry.

- Start with `decision` records around the transition from searching to approach, the turn and the reverse. Match `packet` and `body_ms` to a `sample` on the same connection. A reused `frame` with the same `frame_ms` is one observation. Look for `fresh`, `marker.paired`, `plaque` and `stripe`. A missing value means the controller had no such observation. The angular measurements use radians.
- On a ramp stop, `ramp_guard` identifies the first failed check. Look at `visual_slip` separately. It records an optical warning: a lit, textured view stayed unchanged for 1.2 s while the treads advanced between every pair of frames. A frame pair with no tread advance clears it, so it does not fire during a wait or between ramp pulses. It is possible for a powered sample to arrive after a stop. Preserve both events and check their order before classifying a miss.
- During the pivot and before electrical contact on the reverse, `aim` gives the controller’s fixed point relative to the current chassis. Positive `forward_mm` is ahead, positive `left_mm` is to the robot’s left. At the start of the reverse the target should be behind. A positive `turn_remaining_rad` means a left turn is needed to reach the commanded heading. During reverse the commanded heading stays fixed as the relative point moves. Compare those quantities at the turn, the first dark rear channel and the last unpowered packet. They are predictions from the pose estimate. A slip the controller missed can move the real robot without changing the prediction.
- `aim.source` distinguishes a tray stripe, a paired print and house, and a house alone. `rail_midpoint` distinguishes the modeled midpoint from a fallback point on the backplate. No absolute robot position or map heading is required. The `link` on a decision follows the telemetry packet actually used, even across a socket replacement.
- A `sent` record means the brain finished a WebSocket write. The body can still reject, limit, supersede or time out a request. `command.ttl_ms` is the requested lifetime. Measure actual motion from subsequent encoder positions, rates and inertial readings. Spinning treads can advance encoders while the chassis stays put.
- A `sample` contains the incoming telemetry at the brain. The encoder order is left, right, lift, head. The reflectance order is front left, front right, rear left, rear right. Inspect `data.on_charger`, `data.charger_volts` and `data.battery_flags` together. A photo, a successful motor write or an idle mode cannot establish electrical contact. See [charging evidence](battery-status.md).
- Inspect gaps and changes of `link` before calculating durations. `elapsed_us` uses a monotonic host clock. `time_ms` is the host wall clock. Body packets use their own `data.timestamp_ms`. Do not subtract readings from different clocks to estimate latency.

The buffer lives in memory. It excludes room coordinates, saved landmarks, pictures, audio, captions and conversation text. The LAN API exposes motion and timing information. Keep exported data private.

## Read-only endpoint

Check `features.dock_trace`. A GET to `/api/dock-trace` returns a chronological page of up to 128 rows with format `version`, process `start_ms`, and inclusive `oldest` and `newest` IDs. An empty buffer has both IDs set to zero. The first possible ID is one.

For an export, hold the first page's `newest` constant. Request `/api/dock-trace?after=128&until=1024` with the last received ID and the original end ID. The start is exclusive and the end inclusive. If the process changes, a required record expires or a page skips an ID, restart the export. The brain copies a bounded page before serialization. Saving reads the recorder and sends no movement commands.

## Check without a robot

Build the controller and simulator as described in [short surveys](short-survey.md). The following local fixture drops one packet during the power check and compares all nonzero wheel writes with commands seen by a simulated body.

```sh
node scripts/test-dock-cycles.mjs target/release/vector-brain target/release/vector-sim \
  --body-rate --short-survey --check-trace --require-tag --field-tray --no-stripe \
  --sensor=half --contact-flicker
```

Add `--trace-file=simulated-loss.json` to create a new recording for the offline inspector. The fixture tries to save the available records even on test failure and refuses to overwrite an existing file. Check the test exit status separately. Omit `--contact-flicker` and choose a different filename to inspect an uninterrupted hold. For the latter the fixture checks 30 seconds on both clocks in the exported packets.

The missing sample must be bracketed by powered samples, the return counter must stay unchanged and the motion record must agree with the receiving side.
