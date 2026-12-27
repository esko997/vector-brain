# Paired Printed-Tag Alcove Simulation (`--suite paired` / `--paired-alcove`)

`--suite paired` (alias `--paired-alcove`) is an opt-in, deterministic 11-seed
`vector-sim` suite (`seeds 1600..=1610`) that renders a faithful upright `48×48 mm`
outer-black-square standard `tag36h11` marker on a wide white paper backing directly
above the factory matte-black charger backplate (`52×52 mm` house symbol) on the same
upright plane (`x = PROVISIONAL_DOCK_BACKPLATE_X_MM = -48.0 mm`).

It exercises end-to-end paired tag identity + factory-symbol pose locking
(`vision::analyze_rgb_gray` -> `tag::paired_house` -> `DockingController` /
`Maneuver::PairedTurn` / `Maneuver::StripeTurn`) across lighting, displacement,
wrong-ID, obsolete-pattern, and adverse rail/shock scenarios without altering default
behavior or any prior suite.

## CLI Usage

```bash
# Run the 11-seed opt-in paired-tag alcove suite (native or with --cnn)
target/release/vector-sim --suite paired
target/release/vector-sim --paired-alcove
target/release/vector-sim --cnn "$MODEL" --suite paired --report /tmp/paired-cnn.json

# Trace a single seed (e.g. low-contrast noise PairedTurn or displaced control)
target/release/vector-sim --suite paired --trace-seed 1602
target/release/vector-sim --suite paired --trace-seed 1607

# Save SVG trajectory replay
target/release/vector-sim --suite paired --svg /tmp/paired-alcove.svg
```

Legacy 54-seed benchmark runs (`vector-sim` with no suite flag) and all prior opt-in
suites (`--direct-alcove`, `--hardware-alcove`, `--stripe-alcove`, `--ramp-alcove`,
`--seat-alcove`, `--lip-alcove`) keep `HardwareProfile.paired_tag = None`, preserving
exact prior behavior, RNG sequences, and JSON report schema.

## Modeled Mount Geometry & Renderer

- **Common upright plane (`x = -48.0 mm`):**
  - Matte-black charger plaque: `82×76 mm` centered around the `52×52 mm` white square +
    house icon at `z = 36.0 mm` (`z ∈ [-2.0, +74.0] mm`), kept in front of the paper
    backing wherever they overlap.
  - Printed `tag36h11` marker: `48×48 mm` outer black square (`6.0 mm` per module,
    row-major inner `6×6` bits from `vector_brain::vision::TAG36H11_CODES`) with a
    `6.0 mm` white quiet zone directly above the plaque top (`z_bot_black = 80.0 mm`,
    `z_tag_center = 104.0 mm`, `z_top_black = 128.0 mm`, `Δz = 68.0 mm` above the house
    center; nominal `(cy - ty) / tw ≈ 1.49`, well inside `paired_house`'s `1.0..=1.92`
    window) on a `96 mm` wide white paper sheet (`z ∈ [74.0, 138.0] mm`).
  - Rendered with `2×2` subpixel ray-plane supersampling inside the tag bounding box to
    avoid staircase aliasing during subpixel edge refinement.
- **VisionOverlay parity with `autonomy.rs`:** `sim.rs` always forwards
  `vis.detected_tags = vres.tags.iter().map(|t| t.to_ui()).collect()` (preserving
  `paired` and `bit_errors`), exempts `"apriltag"` from `dark_noisy`, clears
  `charger_confirm` on AprilTag confirmation, and enforces
  `!docking.requires_tag() || vres.charger_source == "apriltag"` on `eligible` /
  `confirmed` (a no-op on prior suites with no rendered tags).
- **Physical-location IR gated ramp entry:** All 11 `--suite paired` seeds derive
  4-corner IR strictly from physical sensor coordinates `(sx, sy)` via
  `compute_ramp_cliffs` (no controller-output IR shortcuts):
  - Prior to the matte-black front lip (`true_x > 88 mm`, `dist - travel > 102 mm`): all
    four IR channels read flat hardwood (`~650..835 > 360`, no masks).
  - Across the matte-black front lip (`sx ∈ (34, 60] mm`, `true_x ∈ (62, 88] mm`,
    `dist - travel = true_x + 14.0 ∈ (76, 102] mm` inside `78..=115 mm`): the rear pair
    reads `145 ± 14` (`85..=295`) while the front pair remains on hardwood (`~700 / 835 > 420`)
    with `cliff_mask = 0, cliff_gray_mask = 0`.
  - On one-sided `+Y` rail climb (`1605`), physical rail snag drops the lifted rear channel
    to `68 ± 12` (`< 85`), failing the symmetric rear gate.
- **Lighting & noise variants:**
  - **Bright (`1600`):** `ambient_luma = 55`, `luma_cap = 95`, full illumination and
    nominal contrast.
  - **Dim mount (`1601`, `1603..=1610`):** `ambient_luma = 8`, `luma_cap = 11`,
    `plaque_illum_scale = 0.36`, `contrast_scale = 0.85` with dark-room sensor grain,
    emulating real dim alcove captures where white paper sits well below saturation.
  - **Low-contrast noise (`1602`):** `ambient_luma = 6`, `luma_cap = 9`,
    `plaque_illum_scale = 0.24`, `contrast_scale = 0.68`, `extra_noise_amp = 12.0`,
    paired with a washed-out tray (`tray_contrast_scale = 0.04`) so the controller must
    commit through `Maneuver::PairedTurn` without stripe corroboration.

## Seed Table (`1600..=1610`)

| Seed | Label | Tag / Mount | Mechanics & Focus | Expected Invariants |
| --- | --- | --- | --- | --- |
| `1600` | `paired_straight_bright` | ID 0, nominal, bright | Clean straight head-on baseline | Docks (`retries = 0`), `paired_hits > 0`, `apriltag_lock_ticks > 0` |
| `1601` | `paired_straight_dim_mount` | ID 0, nominal, dim mount | Straight dim alcove mount contrast + grain | Docks (`retries = 0`), `paired_hits > 0` |
| `1602` | `paired_low_contrast_noise` | ID 0, nominal, low-contrast noise + washed-out tray | Low-contrast high-ISO noise (`-14 mm` offset), exercises `Maneuver::PairedTurn` | Docks, `paired_hits > 0`, `!tray_recognized`, `paired_turn_used` |
| `1603` | `paired_offset_centerline` | ID 0, nominal, dim mount | Off-axis start `(225, +38, -170°)` requiring centerline staging & straight re-lock | Docks, `paired_hits > 0` |
| `1604` | `paired_double_shock_seat` | ID 0, nominal, dim mount | Physical wood shock (`x=135 mm`), lower-lip shock at physical ramp entry (`sx≤60 mm`, `dist-travel ≈ 102 mm`), and upper-lip apron seating (`x=43 mm`) | Docks on attempt 1, `paired_hits > 0`, `gated_ramp_entry_seen`, `ramp_roll_resumes >= 1`, `apron_seating_pulses >= 2` |
| `1605` | `paired_adverse_rail_tilt` | ID 0, nominal, dim mount | Adverse pivot scrub (`+24 mm`) into `+Y` raised rail with sustained roll & physical air-gap rear IR (`<85`) | Must **not** false-dock; `paired_hits > 0`, `left_rail_snags >= 1`, `retries >= 1` |
| `1606` | `paired_adverse_ramp_twist` | ID 0, nominal, dim mount | Physical `-Y` rail snag (`-21.5 mm` scrub) on matte-black lip with low roll (`<0.08g`), darkened physical rear IR, and strong yaw deflection | Must **not** false-dock; `paired_hits > 0`, `right_rail_snags >= 1`, `ramp_twist_snags >= 1`, `retries >= 1` |
| `1607` | `paired_ctrl_displaced_lateral` | ID 0 shifted `+34 mm` laterally | Displaced tag control (`|cx - tx| / tw ≈ 0.71 > 0.33`) | `tag_id0_hits > 0`, **`paired_hits == 0`**, `!tray_recognized`, `!docked` |
| `1608` | `paired_ctrl_displaced_high` | ID 0 shifted `+32 mm` vertically | High-mounted displaced tag control (`(cy - ty) / tw ≈ 2.18 > 1.92`) | `tag_id0_hits > 0`, **`paired_hits == 0`**, `!tray_recognized` |
| `1609` | `paired_ctrl_fake_id1` | Standard `tag36h11` ID 1, nominal mount | Wrong valid ID control directly above factory house | `tag_id0_hits == 0`, `paired_hits == 0`, `apriltag_lock_ticks == 0`, `wrong_tag_id_hits > 0` |
| `1610` | `paired_ctrl_obsolete_word` | Obsolete `0xd7e00984b` row-major print, nominal mount | Obsolete non-standard pattern control | `tag_id0_hits == 0`, `paired_hits == 0`, `wrong_tag_id_hits == 0`, `apriltag_lock_ticks == 0` |

## Per-Seed Diagnostics

When `HardwareProfile.paired_tag` is `Some(...)`, `HardwareDiagnostics.paired_diag`
(serialized in `--report` JSON and printed in CLI diagnostics) records:
- `tag_id0_hits`, `paired_hits`, `unpaired_id0_hits`, `wrong_tag_id_hits`
- `apriltag_lock_ticks`, `non_tag_blocked_by_requires_tag`, `paired_turn_used`,
  `stripe_turn_used`, `gated_ramp_entry_seen`, `max_tag_bit_errors`

## Limitations

1. **Coplanar paper assumption:** Models the printed sheet on the exact same upright
   plane (`x = -48.0 mm`) as the charger backplate. Physical mounts taped to a wall or
   riser behind the plastic backplate can sit `5–15 mm` recessed or slightly tilted in
   pitch/roll relative to the plastic face; `paired_house` tolerates small recesses, but
   out-of-plane paper warps, creases, and specular glossy reflections are not simulated.
2. **Simplified camera degradation:** Low-contrast noisy frames use uniform sensor grain,
   horizontal rotational blur, and scaled illumination without JPEG DCT artifacts,
   rolling-shutter skew, fixed-pattern banding, or radial lens distortion.
3. **Provisional rail & adverse-shock mechanics:** Rail clearances (`±10 mm`), pivot scrub
   (`+24 mm` in `1605`, `-21.5 mm` in `1606`), and apron seating (`1604`) reuse the
   provisional `RampProfile` / `SeatProfile` approximations documented in
   `docs/hardware-alcove-sim.md` and do not model arbitrary multi-attempt caster drift or
   extreme oblique `tag_pose_missing` occlusion.
4. **No live-hardware calibration claims:** Passing `--suite paired` verifies vision
   pairing, control rejection, and controller logic in simulation only; physical mount
   geometry and low-light exposure stability still require on-robot verification.
