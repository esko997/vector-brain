# Heading from the paired marker

Use this with the [printed ID and house](paired-alcove.md). A paper center can be several millimeters to one side and behind the factory symbol. The controller still uses the house for bearing and range. A visible tray stripe has priority. These calculations only refine a paired approach without a reliable stripe.

## From image edges to a turn

1. Reuse the pitch from the image's pose calculation. In normalized level coordinates a projected horizontal edge is `v = m u + b`. For parallel horizontal edges on an upright stand, `m = −b tan(φ)`. Using the two squares together improves the separation of the intercepts.
2. Check the four horizontal edges for consistency with one vanishing direction and a small common roll. Estimate the lean of each square separately from its two vertical sides. Subtract three quarters of the apparent roll from the horizontal slopes before fitting the direction. This is a small-angle approximation with an empirical shrinkage factor. It reduces sensitivity to noisy corners and a tilted print.
3. Require two distinct, ordered camera frames with consistent poses and directions. A second decode of the same frame is a single observation. Both the original and adjusted poses must pass the rail test. Missing pitch, weak geometry or disagreement preserves the existing aim. A failed original rail test cannot be overridden.
4. Limit the normal correction to 0.075 radians. The largest shift at the provisional aim point 65 mm out from the backplate is under 4.9 mm. The controller keeps that point fixed while the axle moves during the pivot. Floor sensing, stall detection, partial-power braking and the contact dwell still apply.

## Reproduce the comparisons

Build the simulator with the workspace lockfile. In a release shell run

```sh
cargo build --locked --release -p vector-sim
for suite in survey field offset stream varied
do
  target/release/vector-sim --"$suite"-approach --report "$suite.json"
done
target/release/vector-sim --varied-approach --trace-seed 2620
```

For a single stream or varied trace, add `--trace-images NEW_DIRECTORY` to save each original synthetic JPEG. Its name contains the frame number and capture time in milliseconds. The trace reports the pose-fit pitch and delivery time. Use that pitch with `dock_replay` for single-frame comparisons.

When cross-compiling, use the target-specific release directory. These are optional simulations with the native detector. Check `hw_diag.paired_diag.standoffs` for the pitch, two quads and physical pose at the controller decision. `reverses` records the actual start of each reverse. The simulated truth stays outside the controller.

| Suite | What changes | Earlier aim | Revised aim |
|---|---|---:|---:|
| survey | Two weak-stripe models at 3.61 V, including a deliberately long infrared band | 24/40 | 28/40 |
| field | Twenty matched starts on each of three tray depths and pulse responses at 4.06 V | 37/60 | 60/60 |
| offset | Forty approaches with a shifted, recessed and rotated print | 25/40 | 38/40 |
| stream | Quality 62 JPEG at 400 × 300 through the single-frame decoder, two illumination and tilt profiles | 32/40 | 36/40 |
| varied | Separate variation of initial pose, gyro bias, tread strengths, mounting, light and camera delay | 58/72 | 67/72 |

The table records five-second simulated contacts. The revised controller is revision `1592492`. The comparison uses the standoff logic in `2b2f899` with matching fixtures. To reproduce the earlier aim in a disposable checkout at the revised revision, replace only `crates/vector-brain/src/dock_evidence.rs` with that file from `2b2f899`, then rebuild. Keep the frame pitch field for the simulator's diagnostics.

The first four suites informed development. The varied grid was defined after the lean calculation was frozen. In that grid all 58 original successes remained and nine more docked. Three runs stopped at a rail, one lacked a verified pose and one timed out searching. Individual regressions remain in other grids. The first stream experiment using only the horizontal edges dropped to 29/40 despite improving the uncompressed results.

Repeated starts, correlated errors and incomplete models of wheel slip and illumination make these unsuitable for estimating the physical docking rate. Verify the installed marker, floor and charger in supervised trials before enabling the [short survey schedule](short-survey.md).

## Same-exposure checks in the dim stream

A tag-free candidate needs two nearby detections from distinct, increasing exposure times less than a second apart. A valid ID 0 can confirm directly. Lighting checks match between the simulator and the brain. Once a charger has been identified by ID, a later unlabelled crop cannot steer that attempt. The filter suppresses charger guidance on power, during the guarded straight exit, the final spin, reverse and a retry pullout. Each blocked tick clears pending evidence, even between camera deliveries. The next search ignores frames captured through the last blocked tick. Optical flow and obstacle checks still receive the underlying images.

A second sample of the same image can resolve an alias at the edge of the print. When the original image already has an outlined factory house at 165–330 mm and at most 1.35 pixels of reprojection error, sample at pixel centres. Require an exact ID 0, its own square pose, size and placement consistent with that house. At forward distance up to 246 mm, require agreement in the direction of the two squares as well. Every check uses the current exposure. The retry supplies identity to the original physical pose.

A new paired observation after a failed rail alignment can begin another stationary check. Repeated frames do not extend the deadline.

| Native detector, varied starts | Previous controller | With the additional checks |
|---|---:|---:|
| Original 72 | 67 | 69 |
| Batches 1 through 5, 360 starts | 342 | 352 |
| Total, 432 starts | 409 | 421 |

The comparison uses controller revisions `1592492` and `aad2ee2`. The baseline runs the earlier brain with the batch generator from `12ed2f3`. The additional batches are separate deterministic perturbations. They were also used to compare alternate filters, so these totals are development results. Twelve failures changed to a five-second simulated dock. No prior success changed to a failure in these batches. The 40 compressed stream cases went from 36 to 37 docks. The 40 survey, 60 field and 40 offset cases retained their previous totals.

To run multiple batches or exercise the measured pivot asymmetry, use the following commands.

```sh
for n in 0 1 2 3 4 5
do
  target/release/vector-sim --varied-approach --varied-batch "$n" --report "batch-$n.json"
done
target/release/vector-sim --varied-approach --varied-batch 1 --pivot-profile median --report pivot.json
```

The optional `lower`, `median` and `upper` profiles vary the right-to-left encoder travel ratio on counter-rotation while preserving the difference of the two speeds. The three ratios are 1.16, 1.20 and 1.24 for a left turn and 1.20, 1.24 and 1.29 for a right turn. They approximate a sample of 47 half turns. A physical tread can slip. A change in encoder position gives no independent measurement of chassis translation.

## Isolating the distance at the end of rollout

The normal 72 starts mix 36 starts facing away from the dock and 36 closer starts facing toward it. Comparing those halves would change heading, trial seed and distance together. Use the same batch with each outbound target to keep the 36 matching outward-facing starts.

```sh
for mm in 300 360 440; do
  target/release/vector-sim --varied-approach --varied-batch 91 --outbound-mm "$mm" \
    --require-tag --stack --sensor=quarter --report "out-$mm.json"
done
```

The argument is the target before coasting, from 250 to 500 mm. Every start adds 4 mm of coast and the original ±18 mm variation. At 440 mm the per-trial results should reproduce the even seeds of the original batch. Pair on seed, preserve timeouts, and compare electrical contact, snags and missed searches separately. Each run starts after the rollout and exercises the visual return. Use the scheduled loopback body to check the actual departure, transition into the scan and recharge.
