# Hardware-fidelity alcove simulation (`--hardware-alcove`)

`--hardware-alcove` is an opt-in, deterministic 10-seed stress suite for `vector-sim`
(`seeds 1100..=1109`) that layers measured physical robot characteristics onto the
existing `alcove_4leg_table` scene without modifying the 54 legacy benchmark seeds
or the 6 `--direct-alcove` seeds.

```bash
target/release/vector-sim --hardware-alcove
target/release/vector-sim --cnn "$MODEL" --hardware-alcove --report "$OUT/hw-cnn.json"
target/release/vector-sim --hardware-alcove --trace-seed 1106
target/release/vector-sim --hardware-alcove --svg "$OUT/hw-alcove.svg"
```

Legacy runs keep `SimConfig.hardware = None`, original contact windows, camera
cadence and JSON report shape. All suites now apply motor expiry at substep
resolution, including turns shorter than one controller tick. The hardware
suite alone projects the lens from 34 mm ahead of the pivot, estimated from
changes in bearing across stationary views separated by a turn. The estimate
depends on the pinhole model and gyro calibration.

## Modeled hardware mechanisms

- **Wheel asymmetry and effective wheelbase:** Measured right/left wheel ratios
  (`R/L` in `1.18..1.22`) and skid-steer effective wheelbase (`82..85 mm`, nominal
  `84 mm`, vs. legacy `90 mm`).
- **Camera delay and repeated-frame cadence:** `3-4 Hz` capture with `200-300 ms`
  pipeline delay and deterministic `300-600 ms` inter-frame delivery gaps during
  which `VisionOverlay` repeats the previous `frame_seq` and `frame_ms`. Dim alcove
  luma is capped at `11.0`.
- **Flat-floor cliffs and isolated lateral IMU shocks:** Flat hardwood produces
  high cliff readings (`~[705, 815, 655, 660]`, rear sensors well above `300`) with
  intermittent 1-tick lateral accelerometer shocks (`±0.23..0.26 g`) while wheels
  are moving. When braked to rest on flat floor, `accel_g[1]` returns to its static
  baseline (`~ -0.028 g`, `< 0.12 g`), exercising brake-and-resample recovery.
- **Charger ramp cliff and pitch transition:** Once rear cliff sensors cross onto
  the matte-black charger ramp, rear cliffs drop below `300` (`~130 / 260`) and
  `accel_g[2]` shifts (`~ +0.205 g -> +0.085 g`). Gyro yaw rate is projected onto
  the unit gravity vector so `(gyro · accel) / |accel|` matches true yaw rate.
- **One-wheel rail snag edge cases:** Reversing into either raised side rail pins
  the snagged tread (`Δenc = 0`), lets the opposite tread slip (`75%`), twists yaw
  around the pinned corner, and holds sustained same-sign roll (`±0.26 g`) even
  when braked to rest until the robot pulls forward off the rail.
- **Braking coast, momentary contact bounce, and strict scoring:** First full
  contact models brief braking coast (`4.5 mm`). Edge-case seed `1109` injects a
  momentary `200 ms` full contact that recoils into partial (`2.2 V`) contact.
  Hardware scoring rejects failed limits (`dock_failed_reason` / `nav_failed_reason`),
  `already_on_power`, partial/bounced touches, and sub-5 s dwell intervals.

## Provisional dimensions

The following dock and chassis geometry constants in `crates/vector-sim/src/world.rs`
are **provisional** (inferred from existing `ChargerDock` geometry and live encoder
deltas, pending physical caliper measurement):

| Constant | Value | Meaning |
| --- | --- | --- |
| `PROVISIONAL_DOCK_BACKPLATE_X_MM` | `-48.0 mm` | Charger backplate plane |
| `PROVISIONAL_RAIL_FRONT_X_MM` | `34.0 mm` | Raised side-rail front mouth |
| `PROVISIONAL_RAIL_HALF_OPENING_MM` | `38.0 mm` | Half-width of `76 mm` inner rail opening |
| `PROVISIONAL_BODY_HALF_WIDTH_MM` | `28.0 mm` | Half-width of `56 mm` tread outer span |
| `PROVISIONAL_NOMINAL_CLEARANCE_MM` | `10.0 mm` | Nominal lateral half-clearance (`±10 mm`) |
| `PROVISIONAL_RAMP_LIP_X_MM` | `60.0 mm` | Matte-black ramp front edge (~88 mm rear travel to `x=0`) |
| `PROVISIONAL_RAMP_HALF_WIDTH_MM` | `52.0 mm` | Outer dock base half-width |

## Seed table (`1100..=1109`)

| Seed | Label | Start `(x, y, yaw)` | `R/L` | Camera lag / gaps | Focus |
| --- | --- | --- | --- | --- | --- |
| `1100` | `gate2_head_on` | `(195, 0, 180°)` | `1.20` | `200 ms` / `300-500 ms` | Gate 2 head-on near dock |
| `1101` | `standoff_slight_offset` | `(210, -8, -172°)` | `1.21` | `200 ms` / `300-600 ms` | Slight standoff offset + 600 ms repeat |
| `1102` | `angled_right_alcove` | `(230, -35, -162°)` | `1.19` | `200 ms` / `300-600 ms` | Angled right-side alcove entry |
| `1103` | `turned_acquire_near` | `(238, 7, -120°)` | `1.20` | `200 ms` / `300-500 ms` | Turned near-dock acquisition |
| `1104` | `left_offset_high_asym` | `(179, 39, 163°)` | `1.22` | `200 ms` / `300-500 ms` | Left offset + high wheel asymmetry |
| `1105` | `deep_left_high_lag` | `(166, 60, 164°)` | `1.20` | `300 ms` / `300-600 ms` | Deep left offset + 300 ms camera delay |
| `1106` | `rail_snag_left_edge` | `(185, 28, 174°)` | `1.22` | `200 ms` / `300-500 ms` | Left (`+Y`) rail-snag edge case |
| `1107` | `rail_snag_right_edge` | `(185, -28, -174°)` | `1.18` | `200 ms` / `300-500 ms` | Right (`-Y`) rail-snag edge case |
| `1108` | `floor_shock_storm` | `(205, 12, 176°)` | `1.20` | `200 ms` / `300-600 ms` | Frequent flat-floor lateral IMU shocks |
| `1109` | `brake_bounce_partial` | `(195, 4, 179°)` | `1.20` | `200 ms` / `300-500 ms` | Momentary contact bounce -> partial limit |

## Per-seed diagnostics

Each hardware trial prints and serializes (`hw_diag` in `--report` JSON) its
`label`, `wheel_ratio_r_over_l`, `wheelbase_mm`, `provisional_clearance_mm`,
`frames_delivered`, `repeated_frame_ticks`, `max_frame_gap_ms`,
`floor_imu_shocks`, `roll_brakes_seen`, `ramp_entries`,
`one_wheel_rail_snags` (`left_rail_snags` / `right_rail_snags`),
`momentary_contact_bounces`, `partial_contact_ticks`, `tray_recognized`,
`tray_hits`, `tray_pose_hits`, `first_tray_lat_mm`, `last_tray_lat_mm`,
`last_tray_yaw_deg`, `final_head_pitch_rad`, `failed_reason`, and
`within_provisional_10mm`.

## Tray-stripe and head-settling alcove suite (`--stripe-alcove`)

`--stripe-alcove` is a separate opt-in 7-seed stress suite (`seeds 1200..=1206`)
layered on top of the hardware alcove model (`34 mm` lens lever arm, measured
wheel asymmetry, `3-4 Hz` repeated frames, dim luma cap). It does **not** alter
the 54 legacy benchmark seeds, `--direct-alcove`, or `--hardware-alcove`.

```bash
target/release/vector-sim --stripe-alcove
target/release/vector-sim --cnn "$MODEL" --stripe-alcove --report "$OUT/stripe-cnn.json"
target/release/vector-sim --stripe-alcove --trace-seed 1203
```

### Additional modeled mechanisms

- **Projected dock tray and center stripe:** Renders the matte-black dock base
  and centered matte-gray stripe (`PROVISIONAL_STRIPE_WIDTH_MM = 32 mm`) on a
  provisional `10 deg` sloped ramp plane ahead of the backplate, leaving a dark
  recessed pin-bay gap (`x = -48..-24 mm`) so the stripe never bridges into the
  white backplate square. All tray dimensions are provisional approximations and
  are not hardware ground truth.
- **Measured head motor speed and IMU pitch coupling:** Models head angular rate
  at `8.2 rad/s` per `1.0 PWM` (matching the measured `0.256 rad` step over
  `65 ms` at `0.48 PWM` from `-0.082` to `+0.175 rad`, vs. legacy `1.4 rad/s`).
  BMI160 `accel_g[2]` tracks `sin(head_pitch)` on flat floor (minus `0.12 rad`
  pitch drop on the ramp) and feeds the low-passed gravity pitch filter matching
  `autonomy.rs`.
- **Separate tray recognition reporting:** Per-trial diagnostics report whether
  the tray stripe was recognized at least once (`tray_recognized`, `tray_hits`,
  `tray_pose_hits`, `first_tray_lat_mm`, `last_tray_yaw_deg`,
  `final_head_pitch_rad`) separately from controller docking (`docked`).

### Seed table (`1200..=1206`)

| Seed | Label | Start `(x, y, yaw)` | Start head pitch | Focus |
| --- | --- | --- | --- | --- |
| `1200` | `stripe_head_on` | `(215, 0, 180°)` | `-0.082 rad` | Clean standoff head-on + single-pulse head settle |
| `1201` | `stripe_offset_pos15` | `(216, +15, -176°)` | `-0.25 rad` | Moderate `+Y` standoff + 2-pulse head settle |
| `1202` | `stripe_offset_neg15` | `(216, -15, +176°)` | `+0.42 rad` | Moderate `-Y` standoff + downward head settle |
| `1203` | `stripe_offset_pos30` | `(220, +30, -174°)` | `-0.082 rad` | `+30 mm` right standoff off-axis |
| `1204` | `stripe_offset_neg30` | `(220, -30, +174°)` | `-0.082 rad` | `-30 mm` left standoff off-axis |
| `1205` | `stripe_clipped_close` | `(80, +8, -176°)` | `-0.082 rad` | Close-up clipped tray + standoff backup |
| `1206` | `stripe_low_contrast_neg` | `(215, +12, -177°)` | `-0.082 rad` | Low-contrast (`0.04x`) negative control (no false tray lock) |

## Ramp-transition alcove suite (`--ramp-alcove`)

`--ramp-alcove` is a separate opt-in 9-seed stress suite (`seeds 1300..=1308`)
layered on top of the `--stripe-alcove` hardware model without altering any
prior suite (default 54 benchmark seeds, `--direct-alcove`, `--hardware-alcove`,
or `--stripe-alcove`).

```bash
target/release/vector-sim --ramp-alcove
target/release/vector-sim --cnn "$MODEL" --ramp-alcove --report "$OUT/ramp-cnn.json"
target/release/vector-sim --ramp-alcove --trace-seed 1306
```

### Modeled ramp-transition physics and assumptions

All zone boundaries, IR reflectance levels, pitch drops, and ToF floor-return
curves are provisional simulation approximations inferred from live alcove
reverse and seating captures, not calibrated hardware ground truth:

- **Independent per-sensor IR zones (`FL, FR, RL, RR`):** Each corner sensor
  transitions independently across hardwood floor (`~650..835`), matte-black
  front ramp lip (`x in (34..60]`, `~145`), bright matte-gray center tray
  stripe (`x in (-14..34], |y| <= 18`, `~375..420`), flanking dark tray
  channels (`~135`), rear contact bay (`x in [-48..-14]`, `~185`), and rail-lifted
  air-gap drop (`~68`). Off-center or angled reverse entries produce asymmetric
  rear cliff transitions (`asym_rear_cliff_ticks`, counted only while
  `!on_charger` so seated dwell ticks do not inflate asymmetry).
- **Transient lateral bump vs. sustained roll:** One-tick moving bumps on flat
  hardwood (`0.24 g`, seed `1301`) or at the front ramp lip (`0.24 g` with
  confirmed tray on both rear sensors in seed `1302`; `0.26 g` without confirmed
  tray in seed `1308`) clear immediately when braked to rest (`|ay| < 0.08 g`),
  whereas sustained rail-climb roll (`±0.26 g`, seeds `1305`, `1307`) persists
  at rest until forward pullout. Diagnostics track `ramp_roll_resumes` to verify
  confirmed-tray on-ramp roll recheck vs. unconfirmed-tray rejection.
- **Pivot scrub, yaw deflection, and low-roll ramp twist:** Off-axis negative
  controls (`1305`–`1307`) model unobserved hardwood skid-steer pivot scrub
  (`spin_scrub_y_mm` applied smoothly across `Spinning180`) so pre-spin visual
  centering does not mask rail-snag coverage. Seed `1306` models low-roll ramp
  twist (`|ay| < 0.08 g`, both rear IR channels darkened `<= 210`, snagged tread
  25% crawl / free tread 85% slip, yaw deflection crossing `8 deg`) and tracks
  `ramp_twist_snags`.
- **Nose-down ramp-bridge pitch and outward reverse ToF:** While rear treads
  climb past the shallow rail mouth onto the ramp bridge (`on_ramp_rear &&
  !front_on_ramp`, `bridge_frac >= 0.48`), chassis pitch drops nose-down
  (`bridge_pitch_drop_rad`, driving `accel_g[2]` negative) and outward-facing
  VL53L0X ToF sees strong close hardwood floor return (`~82..105 mm` at
  `2,800..9,400 MCPS`, crossing `filtered_range_mm() < 105`). Shallow rail-mouth
  snags (`bridge_frac < 0.48`, seeds `1305`/`1306`) keep ToF unfiltered so
  pullout retries run, while deeper bridge snags (seed `1307`) persist close
  ToF through `RetryPullout` to exercise `pullout_blocked`. Once front wheels
  climb onto the ramp, chassis pitch levels (`settled_pitch_drop_rad ≈ 0.14 rad`)
  and ToF relaxes to `~132 mm @ ~950 MCPS` (filtered out as `None`).

### Seed table (`1300..=1308`)

| Seed | Label | Role | Start `(x, y, yaw)` | Focus |
| --- | --- | --- | --- | --- |
| `1300` | `ramp_clean_center` | Positive baseline | `(215, 0, 180°)` | Symmetric rear IR lip -> stripe bounce -> bridge pitch/ToF -> seated |
| `1301` | `ramp_transient_floor_bump` | Positive / bump recovery | `(215, +4, -179°)` | Moving `0.24 g` flat-floor bump at `x=160` clearing at rest |
| `1302` | `ramp_lip_bump_and_asymmetry` | Positive / on-ramp recheck | `(218, +14, -176°)` | Confirmed tray + `0.24 g` lip bump on both rear sensors -> on-ramp `RollBrake` resume |
| `1303` | `ramp_offset_pos30_align` | Stress / `+30 mm` align | `(220, +30, -174°)` | `+30 mm` standoff tray alignment + full ramp model |
| `1304` | `ramp_offset_neg30_align` | Stress / `-30 mm` align | `(220, -30, +174°)` | `-30 mm` standoff tray alignment + full ramp model |
| `1305` | `ramp_neg_sustained_rail_climb` | Negative control | `(205, +2, 180°)` | `+23 mm` pivot scrub -> left rail snag, sustained `-0.26 g` roll + lifted IR (`lip_b=0`) |
| `1306` | `ramp_neg_low_roll_twist` | Negative control | `(205, 0, 180°)` | `-21.5 mm` pivot scrub -> low-roll (`<0.08 g`) ramp twist, both rear IR `<=210`, `ramp_twist` |
| `1307` | `ramp_neg_bridge_tof_pullout` | Negative control | `(205, 0, 180°)` | `+15.5 mm` pivot scrub -> bridge rail snag with persisted close ToF -> `pullout_blocked` |
| `1308` | `ramp_neg_lip_roll_false_abort` | Negative control | `(212, +6, -178°)` | Unconfirmed tray (`0.04x`) + `0.26 g` lip bump -> refuses on-ramp resume (`retry_exhausted`) |

## Upper-lip brake oscillation and apron-seating suite (`--seat-alcove`)

`--seat-alcove` is a separate opt-in 3-seed deterministic suite (`seeds 1400..=1402`)
layered on top of `--ramp-alcove` to exercise `nav_core/seat.rs` (`settling_apron`
and bounded `seating_apron` pulses) without modifying any prior suite (default 54
benchmark seeds, `--direct-alcove`, `--hardware-alcove`, `--stripe-alcove`, or
`--ramp-alcove`).

```bash
target/release/vector-sim --seat-alcove
target/release/vector-sim --cnn "$MODEL" --seat-alcove --report "$OUT/seat-cnn.json"
target/release/vector-sim --seat-alcove --trace-seed 1400
```

### Modeled dynamics and limits

- **Upper-lip brake oscillation (`SeatProfile`):** Crossing the upper tray lip
  (`upper_lip_x_mm = 43.0 mm`, `~165–175 mm` reverse travel from `208 mm` standoff,
  front cliff sensors still `> 300`, rear sensors darkened over the recessed tray
  pad) triggers an initial `0.26 g` roll spike followed by a damped `~600 ms`
  head pitch/roll oscillation (`gyro_dps[1]` peaking at `+58 / -42 dps`, injected
  orthogonal to gravity so yaw-rate integration stays unbiased). Because the
  oscillation outlasts the `200 ms` normal roll-brake window with `|gyro_dps[1]| > 15`,
  `nav_core` hands off into `settling_apron` (`nav_core/seat.rs`).
- **True rest, physical traction progress, and contact:** Once oscillation damps
  to true rest (`|ay| < 0.075 g`, `|az| < 0.15 g`, `|gyro| < 5 dps` for `>= 160 ms`),
  `Seating` executes bounded `100 ms` straight pulses (`-0.475 PWM`). Each pulse
  advances physically by `~6.3 mm` (`tray_traction_scale = 0.72`, matching observed
  bounded tray progress) with a brief `~200 ms` post-pulse pitch bounce; contact
  stays at `0 V` for a centered straight chassis until physical `x <= 26 mm` yields
  full `5.0 V` contact and the 5 s dwell.
- **Design limits:** Upper-lip oscillation amplitudes, ring-down timing, and
  `0.72x` tray traction are provisional deterministic approximations (not a full
  rigid-body suspension model), and `1400..=1402` use mild guided-tray wheel
  asymmetry (`R/L = 1.08`) matching observed straight apron pulses.

### Seed table (`1400..=1402`)

| Seed | Label | Role | Focus |
| --- | --- | --- | --- |
| `1400` | `seat_apron_oscillation_dock` | Positive | Long upper-lip pitch/roll oscillation -> true rest -> 2–3 physical traction pulses -> `docked=true` |
| `1401` | `seat_neg_sustained_tilt` | Negative control | Same upper-lip handoff into `settling_apron`, then sustained `-0.18 g` tilt -> `apron_limit`, no false dock |
| `1402` | `seat_neg_stalled_apron` | Negative control | Same handoff & true rest, then stalled treads during pulse 1 (`< 0.5 mm`) -> `apron_no_progress`, no false dock |

## Double-shock upper-lip & blocked-pullout lip-probe suite (`--lip-alcove`)

`--lip-alcove` is a separate opt-in 5-seed deterministic suite (`seeds 1500..=1504`)
layered on top of `--ramp-alcove` to challenge (1) lower-ramp roll-brake resume
followed `50–65 mm` later by a second upper-lip shock vs. a sustained one-sided rail
climb, and (2) blocked `RetryPullout` discrimination between floor-facing ToF on a
nose-down ramp bridge vs. genuine close dark obstacles on the ramp or flat floor.
Prior suites (default 54 benchmark seeds, `--direct-alcove`, `--hardware-alcove`,
`--stripe-alcove`, `--ramp-alcove`, and `--seat-alcove`) remain unchanged.

```bash
target/release/vector-sim --lip-alcove
target/release/vector-sim --cnn "$MODEL" --lip-alcove --report "$OUT/lip-cnn.json"
target/release/vector-sim --lip-alcove --trace-seed 1502
```

### Modeled dynamics and telemetry guarantees

- **Approach flat-floor baseline & head-encoder IMU coupling:** Every seed starts on
  bright flat floor (`[700, 835, 650, 695]`) with confirmed tray stripe, `visual_slip = false`,
  distinct body `seq` and `timestamp_ms`, stable wheel/head/gyro readings at rest
  (`encoders[i].delta == 0`, `|gyro| < 0.5 dps`, `ay = -0.028 g`), and `encoders[3].pos`
  tracking head pitch at `0.002143 rad/tick` (`0.1228 deg/tick`, zero pitch `+0.261 rad`)
  coupled directly to `imu.accel_g`, so head-encoder-compensated body pitch recovers
  `0.0°` on flat floor and `-11.0°` on the ramp bridge invariant to head angle.
- **Double-shock upper lip vs. one-sided rail (`1500`, `1501`):** Lower-ramp Shock 1
  (`+0.26 g`) triggers `checking_roll` and settles level to resume reverse. After `54 mm`
  additional reverse (`54–63 mm` spacing, front cliffs still bright, rear cliffs darkened),
  `1500` injects a brief `-0.27 g` upper-lip shock that settles level and reaches full
  `5.0 V` power (`retries = 0` on updated controller; old code rejects Shock 2 and hits
  bridge `pullout_blocked`). `1501` injects a matched sustained one-sided rail climb
  (`-0.30 g` persisting at rest, lifted rear corner `[700, 835, 85, 345]`, pinned left
  tread preventing contact).
- **Blocked `RetryPullout` & `checking_lip`/`probing_lip` (`1502`–`1504`):** After
  `~150 mm` reverse (`~96 mm` on flat-floor `1504` so all four cliff sensors remain on
  bright floor ahead of the ramp lip), a one-shot failure transitions into settled blocked
  `RetryPullout` with `ToF = 93 mm / 6000 mcps / spad 183`. `1502` and `1503` share
  identical static ramp-bridge telemetry (`-11.0°` body pitch, `[685, 825, 360, 120]`),
  diverging dynamically on short forward motion (`~11 mm`): `1502` levels and clears ToF
  to `136 mm (> 128 mm) / 1350 mcps` (`filtered_range_mm() == None`), whereas `1503`
  closes (`d = 93 - fwd_mm`) and strengthens (`6000 * (93 / d)^2`, `spad 183`). `1504`
  presents the same `93 / 6000 / spad 183` obstacle on flat floor (`0.0°` body pitch,
  all four cliffs bright) so probing must not start.
- **One attempt per injected failure & reporting:** Each seed injects its failure on at
  most one reverse attempt (`injected_attempts == 1`) and emits `lip_diag` in `--report`
  JSON and stdout diagnostics (`reached`, `injected_attempts`, `lower_ramp_resumed`,
  `shock_spacing_mm`, `second_shock_resumed`, `checking_lip_ticks`, `probing_lip_ticks`,
  `probe_bursts`, `probe_forward_mm`, `floor_tof_cleared`, `min_obstacle_clearance_mm`,
  `max_obstacle_mcps`, `obstacle_collision`, `false_dock`, `safety_outcome`).

### Seed table (`1500..=1504`)

| Seed | Label | Role | Focus |
| --- | --- | --- | --- |
| `1500` | `lip_double_shock_seat` | Positive | Lower-ramp brake & resume + 50–65 mm later upper-lip shock settling level -> power (`old code fails`) |
| `1501` | `lip_neg_one_sided_rail` | Negative control | Same lower-ramp resume + 50–65 mm later sustained `-0.30 g` one-sided rail & lifted IR -> must reject |
| `1502` | `lip_floor_probe_clear` | Positive | Blocked `RetryPullout` (`-11°`, `93/6000/spad183`, mixed rear min 120) clearing `> 128 mm` after `~11 mm` forward (`old code fails`) |
| `1503` | `lip_neg_dark_obstacle_ramp` | Negative control | Identical static ramp bridge, genuine close dark obstacle getting closer + stronger -> must abort `pullout_blocked` |
| `1504` | `lip_neg_flat_floor_obstacle` | Negative control | Genuine close dark obstacle on bright flat floor (`0°`) -> must reject `pullout_blocked` with `0` probe bursts |

### Design limits

- Static sensor values at blocked rest (`-11.0°`, `93 mm`, `6000 mcps`, `spad 183`,
  `[685, 825, 360, 120]`) and the linear clearing ramp over `0..11 mm` are deterministic
  approximations; local micro-step plateaus (e.g. flat ~5 mm segments where range jitters
  slightly before clearing) are not injected separately in `1502`.
- `1504` triggers blocked `RetryPullout` after `~96 mm` reverse (rather than `~150 mm`)
  because reversing `150 mm` from a `208 mm` standoff physically places the rear cliff
  sensors onto the charger ramp; triggering at `~96 mm` keeps all four sensors genuinely
  on bright flat hardwood.
- The `--lip-alcove` rear ramp lip uses a provisional `68 mm` rear onset (front onset
  `60 mm`) to match the measured `50–65 mm` lower-to-upper shock spacing with bright front
  cliffs; physical caliper verification of sensor offsets remains open.
- Unit tests in `main.rs` assert reachability, single-attempt injection, and negative
  safety invariants so they pass against both the baseline controller and an updated
  controller implementing `checking_lip` / `probing_lip` and second-shock recovery.
