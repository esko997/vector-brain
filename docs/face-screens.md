# Face screens

The eyes can share the display with a screen. They shrink and move aside
instead of disappearing, so the face stays one character.

## Screens

| `kind` | Fields | Shows |
| --- | --- | --- |
| `caption` | `text` | Words under small eyes. Used for speech and greetings. |
| `hearts` | | Two hearts in place of the eyes. |
| `cat` | `name` | A cat's face and its name. An empty name reads "A CAT!". |
| `going_home` | | A house, the battery level if known, and "GOING HOME". |
| `ringing` | `name` | Who is calling, and "TAP MY BACK". The eyes are hidden. |
| `in_call` | `name`, `seconds` | The caller's initial, a call timer and a level bar. |
| `night` | | Dim sleeping eyes and a moon. The backlight drops to its night level. |

Text is drawn in an upper-case 5x7 font. The brain reduces it to letters,
digits and `. , : - % ! ? / ' >` before sending. A caption of up to two
lines of 13 characters is drawn large; anything longer is drawn small, up
to five lines of 26. Names are cut to 14 characters.

## Automatic screens

- Speech shows its words as a caption for as long as it is spoken.
- The docking expression shows `going_home`.
- The sleepy expression during quiet hours shows `night`.
- Stroking the back for longer than a tap shows `hearts` and plays a chirp.
  The robot does this itself, with or without the brain, and reports a
  `petted` event. A tap of under 0.9 s still means "listen".
- A battery icon appears in the corner while the pack is charging. It is
  hidden at float and off the dock, where the reported voltage does not
  describe the pack.

## Requesting a screen

`POST /api/screen` holds a screen for `hold_s` seconds (1 to 120, default
6) over whatever expression the robot chooses meanwhile. An optional
`emotion` sets the eyes for that time. A later request replaces it.

```json
{ "kind": "cat", "name": "Miso", "emotion": "curious", "hold_s": 8 }
```

`{ "kind": "none" }` clears a held screen. `GET /api/capabilities` reports
`features.screens` when this endpoint exists.

## Compatibility

`screen` and `battery_pct` are optional fields of the `set_face` body
command. A body that predates them ignores both. A body that meets a
`kind` it does not know draws eyes only.

## Preview

```sh
cargo run -p vector-body --example face_preview -- OUT_DIR
```

writes one 160x80 PPM image per screen.
