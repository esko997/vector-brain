# Printed tag and charger alignment

The optional paired suite checks whether the approach still works when the white stripe on the tray disappears. It also checks that a misplaced sheet cannot steer the reverse into a rail. These are deterministic, simulated approaches. Each one starts off the charger. Power must be sustained for five seconds to score a dock. A physical qualification run needs a separate record of at least 30 seconds at power.

## Run the suite

```sh
cargo build --release --locked -p vector-sim
target/release/vector-sim --suite paired --report /tmp/paired.json
target/release/vector-sim --paired-alcove --cnn "$MODEL" --report /tmp/paired-cnn.json
target/release/vector-sim --suite paired --trace-seed 1613
target/release/vector-sim --suite paired --trace-seed 1607
target/release/vector-sim --suite paired --svg /tmp/paired.svg
```

The default, direct, hardware, stripe, ramp, seat and lip suites omit the paper marker. The paired suite renders a 48 mm outside black square for tag36h11 ID 0 with a 6 mm white margin. The printed square and 52 mm factory house symbol share a simulated plane. Their centers are 68 mm apart vertically. The camera, offset, rail clearance, shadows, wheel slip and reflectance bands are approximations. Paper curl, camera distortion and real exposure changes can affect the result. A real mount needs its own measurements.

For the two-square direction estimate, single-JPEG comparisons and the varied starting grid, see [Heading from the paired marker](dock-heading.md).

## What the controller uses

- Raw grayscale goes through the normal detector first. A dim miss allows a second ID 0 search using local contrast. This retry may correct at most one bit. Only an exact decode can start the additional search for the four ridges, roof and posts below the paper. Room landmarks, floor estimates and the other classifiers retain their original input.
- The brain can average up to four stationary exposures. On a single 400 × 300 exposure with an exact ID and a missed house, it also looks for the four ridges and the complete pictogram in the original camera image. If the 400 × 300 view still has an unpaired ID 0, one final pass uses a triangular filter to resample the image. This pass must read the same square exactly, place all four corners within three pixels per axis of the original square, and fit the house under both estimates with at most 1.35 px reprojection error. Only one observation results. A positive charger observation consumes the current burst regardless of the detector. Movement, light changes, timing gaps and successful decodes break the burst. A repeated image cannot supply another vote. The simulator feeds individual rendered frames with duplicates and delay. Exercise averaging separately with `dock_replay - --stationary --pitch RADIANS JPEG...` on an ordered stationary burst.
- A decoded tag fixes the target identity for the attempt. A fit to the paper alone does not locate the rails. A reverse pivot needs two distinct agreeing views of the physical house and the same maneuver. A clear stripe provides additional orientation evidence. The controller can make a short in-place centering motion from three stationary, uncorrected, off-center ID observations with range and floor checks.
- After a paired turn without a stripe, the reverse can switch to short seating pulses. It first needs a measured transition from bright floor to two dark rear readings with the fronts still bright, plausible tread travel, little heading change and no warnings. Each pulse expires independently. The next one requires the robot to settle, two fresh still samples, plausible encoder progress and a consistent footprint. A split reading at the recessed bay must follow a known stripe on the same side and become two dark readings by the next step. Partial power brakes immediately.
- `hw_diag.paired_diag.gated_ramp_entry_seen` records a geometric opportunity in the simulator. `checking_ramp_ticks` and `seating_ramp_pulses` report the controller's actual response. See `tag_id0_hits`, `paired_hits`, `apriltag_lock_ticks`, `paired_turn_used` and `stripe_turn_used` to distinguish identification from motion.

## Read results by case

| Seed | Condition | Expected outcome |
|---|---|---|
| 1600, 1601 | Straight approach in bright or dim light | Dock with ID and house |
| 1602 | Dim, stripe washed out, 2.2 V before the pads | Brake on partial contact without a success |
| 1603 | Offset approach | Realign and dock |
| 1604 | Floor shock, lower lip and upper tray oscillation | Recover and seat on the first approach |
| 1605, 1606 | Rail tilt or twist | Stop without a success |
| 1607, 1608 | Sheet displaced sideways by 34 mm or upwards by 32 mm | Read ID, reject pairing, no reverse pivot or retries |
| 1609, 1610 | Different tag or obsolete artwork | No ID 0 lock. The real house remains available to the untagged controller |
| 1611 | Off-center entry with an unusually long bright strip | Require a first-try dock, no snag or partial voltage, within 10 mm and 8 degrees. A separate fixed infrared test rejects an early front drop over a bright rear channel |
| 1612 | Centered entry, no visible stripe, zero volts until contact | Dock using measured seating pulses |
| 1613 | Offset entry with a recessed rear bay and upper lip oscillation | Dock using measured seating pulses |
| 1614, 1615 | Sustained tilt or stalled tread progress | Stop without another attempt |

A single overall percentage mixes intentional stops, different sensing paths and one unresolved miss. Keep the original partial-contact case and long-strip miss visible alongside the zero-to-full cases. Compare both detectors and inspect the trace before interpreting any change as a physical improvement.

## Stressing the camera with less light

The stream and varied suites accept `--sensor=full`, `--sensor=half`, `--sensor=third` or `--sensor=quarter`. The default stream uses full signal. Add `--require-tag` to enforce the same ID 0 acquisition rule as a marked short survey at every light level. The [loopback service test](short-survey.md) also accepts these options. Choose one to render at the body's 400 × 300 pixels. Omitting it in loopback preserves the original 320 × 240 fixture.

```sh
target/release/vector-sim --stream-approach --sensor=half --require-tag --report half.json
node scripts/test-dock-cycles.mjs target/release/vector-brain target/release/vector-sim --short-survey --require-tag --field-tray --no-stripe --sensor=half --trace
```

Each stress profile scales rendered RGB before the one quality-62 JPEG pass. A changing offset per exposure and a fixed offset at each pixel perturb all three channels together. The independent random generators preserve the underlying motion and room draws. Keep the same seed and mount for comparisons.

| Profile | Signal multiplier | Temporal noise σ | Fixed noise σ |
| --- | ---: | ---: | ---: |
| full | 1 | 0 | 0 |
| half | 0.50 | 7.6 | 2.4 |
| third | 0.33 | 7.2 | 2.6 |
| quarter | 0.25 | 6.6 | 2.7 |

These are additional noise levels, in 8-bit intensity units before clipping. They approximate the scale of fluctuations in stationary recordings. The renderer also contributes its own noise. Ambient telemetry, exposure control and visor policy remain unchanged. The profiles cannot predict a physical lux threshold. The simulator evaluates single images. The service test passes the JPEGs through the normal camera pipeline, including stationary averaging.
