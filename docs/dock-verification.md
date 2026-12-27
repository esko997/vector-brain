# Offline docking verification

Use a clean build and a frozen model. No robot, LAN service or camera is needed.
Run the build and paired benchmark in a single bounded compute job. The example
assumes a Linux Rust toolchain and Python 3. Set MODEL to a private CNN JSON and
EXPECTED_SHA256 to its independently recorded checksum. Keep the output outside
the checkout. The output directory must be new.

```bash
cargo test --workspace --locked --release
cargo build --locked --release -p vector-sim
python3 scripts/dock-benchmark.py target/release/vector-sim "$MODEL" "$OUTPUT" \
    --model-sha256 "$EXPECTED_SHA256" --revision "$(git rev-parse HEAD)"
```

The manifest identifies the supplied source revision, actual executable and
model hashes. Compare manifests only with known source and compiler settings.
The script checks all seeds, detector mode and dwell configuration. It exits
nonzero if either standard aggregate is below 90%. Inspect the per-suite
counts and failed seeds even if the aggregate passes. Always report the six
direct cases separately. Neither result establishes live docking reliability.

## Reproducing a failure

```bash
target/release/vector-sim --trace-seed 704
target/release/vector-sim --cnn "$MODEL" --direct-alcove --trace-seed 1002
```

Standard trials start in return-home mode. Direct trials start visual docking
with zero initial map bias, no breadcrumb trail and a 105 second deadline.
The first three use profile-1 odometry snapshots as possible starts. The last
three vary lateral offset and heading. The luma cap and periodic missing
deliveries are stress assumptions. They do not recreate a specific exposure,
physical starting pose, or measured camera noise. The original simulator
contact window still uses its original geometry. The controller's entry
check is separate from the simulation's contact test.

The report flags simulated successes with final absolute lateral offset above
10 mm. This is a sensitivity check based on nominal 76 mm opening and 56 mm
width. It does not measure the whole swept footprint or predict a physical
failure. A single-spin, zero-retry result can include earlier searching or
alignment maneuvers.

Initial search counts control ticks in Searching before the first transition
to Approaching. Reacquisition counts later Searching ticks, including intended
post-reverse turns. Approach losses count direct transitions from Approaching
to Searching. They do not measure detector recall. Simulated elapsed times
include the five-second power check on successes and stop at actual termination
on early failures. Report failed trials alongside mean time among successes.

## What to verify before a physical trial

- Record body, brain, model, map and calibration versions. Verify actual departure
  from the base. Keep rescues, assisted placements and standard starts separate.
- The optional VC01 JPEG APP15 segment records frame ID, raw sensor timestamp and
  body-clock buffer acquisition time. Its native sensor units are unknown. Age
  uses body telemetry and brain reception as lower bounds. Legacy JPEGs have
  receive time only. Exposure-time pose compensation still requires calibration.
- Inspect the decision stream with RUST_LOG=vector_brain=info,vector_brain::dock_trace=debug.
  It contains controller requests, not proof of applied PWM. Avoid sharing private
  telemetry or home imagery in the public repository.
- Measure clearance and pivot displacement before relying on the nominal rail
  geometry. Validate lateral sign on both sides and near image edges. Repeat
  without any temporary references in the detector or map.
- A contact first stops motion. Verify stable power on fresh telemetry for at
  least five seconds. A separate observer should check retention at 30 seconds.
  Voltage alone does not establish current flow or distinguish manual placement.
- Leave unsupervised scheduling off during qualification. Preserve the body stop
  path, and treat pickup, lost contact and intervention as terminal for scoring.
