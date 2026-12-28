# Calling through Vector

Walkie-talkie voice calls between a phone client and someone beside Vector.
Voice only, half-duplex, with no authentication on the brain socket.

## Endpoint

`GET /ws/call?name=<caller>` on the brain's existing HTTP port.

Opening the WebSocket starts a call; closing it from either side ends the call.
Caller names are upper-cased and trimmed to 14 drawable characters by
`state::screen_text` (for example `SAM` or `ALEX`).

### Text frames (JSON)

Phone to brain:

- `{"type":"talk","on":true|false}` — push-to-talk state (starts `false`).
- `{"type":"hangup"}` — end the call cleanly.

Brain to phone:

- `{"type":"ringing"}` — sent once right after the socket is accepted.
- `{"type":"answered"}` — sent when someone taps Vector's back.
- `{"type":"ended","reason":R}` — sent right before the brain closes the socket,
  where `R` is one of `hangup`, `timeout`, `busy`, `robot_offline`, `button`,
  or `replaced`.

### Binary frames

Both directions carry raw 16 kHz mono signed 16-bit little-endian PCM with no
header:

- Phone to brain: 20 to 40 ms chunks while `talk` is `true`, resampled to 32 kHz
  for Vector's speaker (`SPEAKER_PCM_32K`). Dropped while `talk` is `false` or
  while ringing.
- Brain to phone: robot microphone chunks forwarded as they arrive while the
  call is active, `talk` is `false`, and 300 ms have passed since `talk` turned
  off.

## Behaviour

1. **Ringing:** Shows `Screen::Ringing { name }` and chirps every 3 s
   (respecting quiet hours). Times out after 30 s with `ended/timeout`.
2. **Answering:** A back touch tap (`BodyEvent::TouchTap`) while ringing
   answers the call and does not trigger the voice assistant.
3. **In call:** Shows `Screen::InCall { name, seconds }`, refreshed every
   second. Microphone audio is routed away from the voice loop until the call
   ends. Additional back taps are ignored. A back-button press ends the call
   with `ended/button` and performs no other action.
4. **Concurrency and offline handling:** Only one call is active at a time. A
   second socket receives `ended/busy` and closes without disturbing the
   ongoing call. If no robot body is connected (or the body drops mid-call),
   the phone receives `ended/robot_offline` and closes.
5. **Autonomy isolation:** A call never changes the autonomy mode and never
   sends a motor command.
6. **Cleanup:** Whenever a call ends for any reason, the held screen is
   released, queued speaker audio is cleared (`ClearAudio`), and normal
   microphone and tap routing to the voice loop resumes.

## Status and capabilities

- `GET /api/capabilities`: `features.call = true`.
- `GET /api/status`: `call: {"state":"idle"|"ringing"|"active","name":..,"seconds":..}`.
