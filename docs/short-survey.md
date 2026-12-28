# Short surveys and return testing

Start with the schedule disabled. Saving **Short survey** in the cockpit selects the behavior for future scheduled departures. The JSON field is `short_survey` on `/api/schedule` and `vector_schedule`. It defaults to false for an existing schedule. Omitted fields retain their previous value. Enabling a schedule is a separate action and can start motion as soon as the launch conditions are met.

In a short survey the robot records the outbound leg as usual. Once both treads leave the base and the controller verifies clear floor at the end of the guarded rollout, the robot brakes and requests a return. The usual target is about 440 mm of forward travel. A marked short survey can turn sooner in low light. The rollout also has a 5.2 s time limit and can finish earlier at a shorter distance. A blocked departure stops the run. A short survey skips free exploration. **It does not fence in the return path.** Leave space for staging, turning, backing up and a possible retry. Keep the schedule disabled in any unqualified physical environment.

The charger supplies an origin for the map. Both the body and host clocks must advance on fresh powered samples for five seconds before the controller credits a return. The independent test below requires 30 seconds of uninterrupted contact. A successful schedule counter alone does not qualify a field trial.

[Charging evidence](battery-status.md) determines whether the next scheduled launch can proceed. A first launch needs active charging. After a successful short survey, the same process can use a continuously observed recharge for a limited period after cutoff. A schedule edit clears this history. Disable the schedule to prevent future launches and use Stop to interrupt motion.

## Storage before a scheduled run

The controller reserves an interval while Vector is parked. It writes the schedule, map and a journal entry before it changes mode or commands the treads. It then checks the latest power reading, five seconds of quiet dock contact, the schedule window, settings and operator control again. A stop, a failed write or a check lasting over two seconds cancels this departure. A reservation still consumes its interval. The return counter advances only on verified docking.

A map or journal error pauses automatic departures until storage recovers. If a schedule write fails, the controller switches automatic departures off in memory. Old settings can return on restart. Repair storage, then save with departures off before restarting. The cockpit shows the reason, `/api/status` and `/api/schedule` expose `mapping_storage_issue`, and the metrics endpoint includes `vector_schedule_save_failed`, `vector_map_save_failed` and `vector_journal_available`. Operator control and an ongoing return remain available during a storage failure.

## When the printed tag is mounted

**Require charger tag 0** is an optional protection against familiar-looking furniture during a short survey. Its setting is `short_require_tag` on the same API. The default is off. Mount the printed ID 0 above the physical backplate and leave the backplate visible. Saving the option alone does not start a run. The controller takes the choice at launch and keeps it through that return, even if the next launch's settings change. It does not apply to manual returns or longer patrols.

When a marked short survey starts with a camera mean from 1 through 10 on the 0–255 scale, the controller targets 300 mm. The choice stays fixed for that launch. Zero, missing or brighter readings keep the usual target. This is an experimental threshold from the home recordings. It cannot estimate ambient lux or tag contrast. A 48 mm print subtends about 30 pixels near the shorter stop and only 22 near the farther one. In the loopback fixture `--require-tag` uses camera mean 7. Add `--bright-start` for 21. Both tests check the position at the start of the scan. Rendered pixel brightness remains separately controlled by `--sensor`. The [outward-facing comparison](dock-heading.md#isolating-the-distance-at-the-end-of-rollout) tests both.

A marked survey starts searching at the end of its verified rollout. It skips the drive to the usual staging waypoint, which would undo the shorter distance. It must reach at least 300 mm and retain all floor, range and tread clearance checks. A timeout short of that distance stops the run. Unmarked surveys keep their ordinary route and clearance requirements.

This option accepts only a decoded ID 0 with at most one corrected bit for visual acquisition. An ordinary image match cannot substitute for the tag. The print can guide a search, but alignment for the final turn still needs independent evidence from the backplate. If the first search sweep misses the marker, Vector stops with `dock_tag_not_found` without driving to try another vantage point. **He may be off power and need assistance.** Test while present, especially if the lighting or mount has changed.

After a run, use **Activity → Save JSON** on the map to inspect the [recent motion trace](dock-trace.md). Save it before restarting the brain or beginning a long trip.

## Isolated loopback test

Build both release binaries and run the test with Node.js 22 or newer. The test creates a temporary private map and uses only loopback sockets. It launches its own brain process with an isolated configuration. It cannot attach to an existing robot. The two-cycle option takes a little over 20 real minutes, including the production interval between launches.

```sh
cargo build --release --locked -p vector-brain -p vector-sim
node scripts/test-dock-cycles.mjs target/release/vector-brain target/release/vector-sim --short-survey --two-cycles --trace
node scripts/test-dock-cycles.mjs target/release/vector-brain target/release/vector-sim --power-check --trace
node scripts/test-dock-cycles.mjs target/release/vector-brain target/release/vector-sim --short-survey --field-tray --require-tag --trace
node scripts/test-dock-cycles.mjs target/release/vector-brain target/release/vector-sim --short-survey --field-tray --require-tag --hide-tag --trace
node scripts/test-dock-cycles.mjs target/release/vector-brain target/release/vector-sim --short-survey --stop-on-exit --trace
node scripts/test-dock-cycles.mjs target/release/vector-brain target/release/vector-sim --short-survey --two-cycles --cutoff --trace
node scripts/test-dock-cycles.mjs target/release/vector-brain target/release/vector-sim --short-survey --two-cycles --cutoff --cancel-recharge --trace
target/release/vector-sim --survey-approach --report /tmp/vector-survey.json
```

- With `--short-survey` the pack remains above the low threshold throughout the outbound leg. The script requires a distinct short-survey return for each launch.
- Add `--stop-on-exit` to a single short survey to send an emergency stop mid-rollout and verify five seconds with no further drive.
- Add `--cutoff` to two short surveys to model 30 seconds of low charge, five minutes of varying high readings, then a floating supply. The second launch must record that it used charge history.
- Add `--check-trace` for a single trip to compare the motion record against wheel commands received by the simulated body and match decision timestamps to sensor packets. This also works for `--body-rate --two-cycles --cutoff --interrupt-recharge`, where the missing sample must be visible and only one trip should launch.
- Add `--body-rate` to run at the 50 ms telemetry period used by vector-body. The default fixture samples twice that often to exercise brief interruptions.
- Use `--block-save=schedule`, `--block-save=map` or `--block-save=journal` with `--short-survey` to block a single write after saving an enabled schedule in the disposable test directory. Each test waits past the earliest permitted launch, checks that the status page and metric agree, and fails on any wheel command. A failed schedule write leaves the previous file on disk. Disable and save again after fixing storage.
- Add `--contact-flicker` to a single short survey to drop one power packet during the contact check. The dock attempt must fail without advancing the return counter.
- Add `--interrupt-recharge` to the two-cycle cutoff test to drop one packet after the measured high and settling windows. The schedule must stay on the dock through the next due time. This test takes at least 20 minutes.
- Add `--cancel-recharge` to that cutoff test to send a stop after the supply floats. The schedule stays enabled. The fixture checks for zero new motion until ten seconds past the next launch time.
- Without `--short-survey` a synthetic low reading initiates homing. Use `--power-check` to start with three seconds of a simulated floating supply, a high reading while disconnected, then a below-threshold charging reading. The float is shorter than the five seconds a [launch from float](battery-status.md) needs, so only a measured adequate charging sample may start the first run. The subsequent drive presents a held high battery voltage together with the low-power flag.
- `--no-stripe` weakens the visible tray stripe from the beginning. The second leg of `--two-cycles` always has a weak stripe. The house and tag remain available. `--trace` prints state changes and motor requests.
- `--field-tray` moves the simulated contacts 21 mm deeper. The two rear reflectance sensors encounter a 10 mm lip, a 36 mm strip and a dark bay. Isolated pulses have an approximate 275 ms settling response, with unequal tread speeds that exchange the lead as the robot climbs. These are hypotheses in encoder coordinates based on a small set of returns. The printed symbol, visible stripe in the camera, and infrared reflectance are different measurements. Combine this option with `--no-stripe` to exercise the paired approach.
- The simulator encodes a stamped JPEG for each requested frame. The fixture estimates camera position from the axle, delivers frames late and simulates tread imbalance, range, IMU, reflectance and contact. Timing varies with scheduling and camera delivery. The simulated contact footprint is provisional. The fixture makes no claim about the real battery, motor response, floor or charge rate.

## Stress the approach separately

`--survey-approach` starts off the charger and exercises the navigation controller in the simulator. It does not exercise the schedule. Compare seeds 1700–1719, which have a long reflective stripe, with 1800–1819, which use the same starting poses, a recessed contact bay, reduced traction and a different noise seed. Each set includes ten positions facing away after a rollout and ten closer off-center poses. Both directions of tread imbalance are present.

Record dock counts and terminal reasons for each model separately. Several cases brake as the front sensors reach the lip while one rear sensor still reads a bright stripe. Preserve these cases even when the other tray model performs well. The [paired suite](paired-alcove.md) includes explicit cases for misplaced paper, lost traction, partial voltage and tilt.

### Compare crossings at normal battery voltage

`vector-sim --field-approach --report /tmp/field.json` runs 60 approaches at 4.06 V with a dim mounted ID and a weak visual stripe. The same twenty starts and initial random streams appear in each variant. The model separates the visual stripe from infrared reflectance under the robot.

| Seeds | Contact after rear lip | End of bright band | Pulse response |
|---|---:|---:|---|
| 1900–1919 | 83 mm | 46 mm | Treads exchange lead at 30 mm depth |
| 2000–2019 | 77 mm | 39 mm | Mirrored, 8% quicker |
| 2100–2119 | 90 mm | 51 mm | 8% slower |

These approximate positions come from encoder displacement. A change in traction can alter encoder distance without the same change in chassis position. Each variant changes several parameters together. This suite tests sensitivity to the combined changes. Use the loopback fixture to exercise scheduler timing and pulse settling. Use the original stress cases for misplaced tags, partial contact, long bright bands, stalled treads and roll. None of the simulated cases qualifies a physical route for unsupervised travel.

## Check a dim printed charger

Use an isolated loopback run to test the schedule and simulated body together. The second command hides the print, keeps the backplate in view and removes valid infrared ranges. It checks the failure count, the absence of blind translation and that no grid cell changes outside the driven strip.

```sh
node scripts/test-dock-cycles.mjs target/release/vector-brain target/release/vector-sim --short-survey --require-tag --field-tray --no-stripe --sensor=third --power-check --trace
node scripts/test-dock-cycles.mjs target/release/vector-brain target/release/vector-sim --short-survey --require-tag --field-tray --no-stripe --hide-tag --weak-ir
```

For faster comparisons, use the same initial conditions with individual JPEGs and stationary bursts. The stream suite has 40 starts. The varied suite has 72 per batch. Compare each seed within its own suite, batch and sensor setting.

```sh
for profile in full half third quarter
do
  target/release/vector-sim --stream-approach --require-tag --sensor="$profile" --report "/tmp/single-$profile.json"
  target/release/vector-sim --stream-approach --require-tag --sensor="$profile" --stack --report "/tmp/stack-$profile.json"
done
target/release/vector-sim --varied-approach --varied-batch 91 --require-tag --sensor=quarter --stack --report /tmp/varied-stack.json
```

`full` uses the original render. The three darker profiles scale the signal by 0.50, 0.33 or 0.25 and add temporal noise and a repeating sensor pattern before one quality-62 JPEG encode. The fractions describe a digital stress test. They do not measure ambient illumination, simulate automatic exposure or predict the room's brightness. The encoder, body and physics random streams stay independent of this noise.

`--stack` supplies acquisition timestamps and exercises the production camera stack. The simulator approximates the motion check using 100 ms encoder updates, yaw rate, frame age and lamp state. The live controller also uses head and body motion and link freshness. Inspect `hw_diag.stacked_frames` and `max_stack_depth` to see how often a burst contributed. Each consumed burst is a single observation. Overlapping images cannot supply both votes for a turn.

During a stationary marked search or a stopped check at long range the controller can reread a small dark print at 400 × 300. A filtered and an unfiltered reading must agree on ID 0, with at most one corrected bit in total. If two consecutive stationary images are unreadable, the controller can average their native luma before resizing. This requires distinct camera stamps up to 350 ms apart, a steady head and a visible white margin in each original. The unblurred average must decode ID 0 exactly. This second look requires a missed observation if the approach has already started. A 48-sample telemetry buffer checks for motion from 100 ms before the first acquisition through the second. The camera can request up to 90 ms of exposure. Its timestamp marks buffer access and cannot tell us the precise shutter or readout delay. A lamp change within 250 ms of the first view, a change in block brightness or a missing sensor interval invalidates the pair. For a marked run, the same telemetry check also governs each adjacent pair of exposures in the ordinary resized burst. An unstamped stream is limited to individual images during that run. The simulator feeds the same check at its coarser 100 ms step. A successful burst counts once and supplies a search bearing only. A separate check looks for the physical backplate after the robot has braked near an identified charger. Paper alone cannot authorize a reverse. Neither retry changes the normal tag requirement, range checks or power confirmation.

After a marked stop for a missing close backplate, the controller may hold the brakes for up to 1.2 extra seconds. This applies only once, on the first approach, at the point that would otherwise end the run. It requires clear ground, settled sensors, still encoders and no fault. A newly captured view must show the correct ID and a fitted backplate before normal control resumes. No previous observation can count toward the two views needed for a pivot. A repeated frame, the print alone or a frame from before this hold cannot start a maneuver. The 18-second approach limit and overall deadline still apply.

For offline diagnostics, build `cargo build --release --locked -p vector-brain --example dock_replay`. Run `target/release/examples/dock_replay - --dim-search --pitch 0.2 IMAGE.jpg` to test the search path or substitute `--dim-plate` for the close check. Pass the actual head pitch in radians. Add `--stationary` only for a time-ordered burst from the same pose and light setting. The replay shows what the decoder saw. Use the simulator to test what the controller did.

See [Returns around furniture](table-return.md) for approaches from farther away.
