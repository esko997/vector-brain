# Stored map, walkthrough and routes

Open **Map & routes** from the cockpit or visit `/map`. The Android client uses the same server catalog and history. Keep this service on a trusted LAN. The map, routes and room descriptions are private household information. The service can control a physical robot.

Open **[Ranges](range-survey.md)** to inspect individual infrared returns from powered departures and compare nearby hits across trips.

The occupancy grid uses the forward range sensor to clear space along a measured beam. A camera can mistake a reflection, a seam or the lit floor under a dark object for a distant boundary. Camera floor edges can still trigger a live stop, but they cannot clear a stored obstacle or turn unknown space into a clear route. Earlier maps retain their previous estimates. A new measurement can change an existing cell.

## Plan and follow a route

1. Start at a verified charger position. Check the real floor and keep people and pets out of the path. Calibrate the floor sensors and mark physical drop-offs with keep-out lines before driving near them. A pin covers one point only.
2. On **Stored map**, tap the floor or enter millimetres. Drag to pan. Pinch, scroll, or use the zoom controls. The keyboard supports the arrow keys, +, − and 0 to fit. X points out of the charger by default and Y points left. Each measured map cell spans 55 mm.
3. Add up to 32 ordered stops. Choose whether to return. A round trip retraces the waypoints to an approach 210 mm in front of the dock, then switches to visual docking. A one-way run stops at its last point. Distance previews exclude the final camera-guided docking maneuver.
4. **Save route** stores an editable draft, even if an obstacle blocks it. **Check path** previews each direct segment. Saving and previewing never issue motor commands. Fix any rejected leg using the reported coordinates or floor evidence. An occupied or weak cell near the dock can block the very first leg.
5. **Start saved route** requires explicit confirmation. The server revalidates the current map, saved revision, battery, body link, camera, pose and quiet hours. Watch the actual robot. **Stop route** also works during final docking. Manual driving, safety trips and a link loss cancel the route. A reconnect never resumes it.

Path checks sample every 12 mm or less along each leg and examine all cells touched by a disk of radius 57 mm plus 6 mm of sampling allowance. Weak, unknown, outside, keep-out and occupied positions block motion. The charger backplate is excluded only for a straight departure. Consecutive user points must be at least 50 mm apart, legs at most 2 m, and the route including its return at most 12 m. The controller checks the remaining leg on each update. Arrival tolerance is 22 mm in the estimated coordinate frame. Wheel slip and moving obstacles can change the real position. These are engineering limits, not a guarantee of physical clearance.

## Read the evidence

- **Travel** colors 80 mm cells by estimated distance with a square-root scale relative to the busiest cell in the selected window. Inspect a cell for distance, entries and incidents. A return to a cell counts as another visit. Stationary waits on the charger contribute no travel.
- **Stuck** shows coalesced wheel stalls and blocked movement. An unsuccessful dock is a separate event. A close-range reading can correspond to an actual obstruction, a pet, or sensor interference. It does not establish a diagnosis.
- **Activity** shows the newest events, with estimated positions when available. Select one to locate it. The CSV contains recent events, trail points with segment breaks and the selected aggregate cells. Unknown positions stay blank.
- **Floor mapped** is the current occupancy estimate. Travel, incidents and docking totals follow the selected time window. The shorter windows include the current UTC hour and the preceding 23 or 167 hours. All-time totals belong to this map origin. There are up to 512 recent events and 1,024 recent trail points. A live success is a completed controller contact dwell. Field qualifications can impose a longer hold.
- Telemetry is sampled for distance at intervals of at least 125 ms. Encoder translation and pose displacement must agree. A gap, pickup, long delay, reset or pose jump breaks the line. Power for two seconds anchors the pose. A snag or stall can invalidate it. Unlocated travel contributes to totals without painting the map. The stored grid itself can contain older drift.
- The brain writes a versioned `journey-v1-<epoch>.json` in `VECTOR_DATA_DIR`. Catalog edits are persisted before acknowledgment. History is flushed every 20 seconds and at graceful shutdown. A full map reset starts a new epoch and retains the old archive. Clearing only dock templates keeps routes. Read failures preserve the file and block writes. Write failures leave the last published catalog intact and trigger a retry for history.

## Walkthrough

The optional `walkthrough.json` lives beside the map. Use normalized diagram coordinates between zero and one, one dock, unique identifiers and up to 64 entries. The video time is in seconds. The following synthetic example uses two places and a hazard.

```json
[
  {"id":"entry","label":"Entry","kind":"place","at_s":4,"x":0.2,"y":0.3,"links":["base"],"note":"Rug edge by the door"},
  {"id":"step","label":"Step","kind":"hazard","at_s":9,"x":0.7,"y":0.3},
  {"id":"base","label":"Charger","kind":"dock","at_s":19,"x":0.5,"y":0.8}
]
```

Restart the brain to load a changed diagram. The charger is anchored automatically. Use **Pin on map** to associate other places with actual measured positions. A hazard pin excludes saved route centers within 350 mm. Use the cockpit to mark the full edge of a drop for other navigation modes. Video or diagram coordinates alone cannot launch a drive. The server needs neither video nor a link to it.

## API and instrumentation

Read `GET /api/capabilities` for `features.map_routes`. Read `GET /api/map` and `GET /api/journal?window=all` together. Match the epoch and refresh if different. The journal also accepts `24h` and `7d`. Its fields include `stats`, `cells`, `events`, `trail`, `landmarks`, `routes`, `active`, `live` and `storage_error`. A missing live position is never a driving target.

| JSON POST | Fields |
|---|---|
| `/api/routes/preview` | epoch, points, return_home |
| `/api/routes/save` | epoch, name, points, return_home. Include id and revision to update. |
| `/api/routes/delete` | epoch, id, revision |
| `/api/routes/start` | epoch, id, revision and confirm set to true |
| `/api/routes/stop` | Empty JSON object. Cancels only a saved route. |
| `/api/journal/anchor` | epoch, string id, x_mm, y_mm. Set both coordinates to null to remove a pin. |

Each point has numeric `x_mm` and `y_mm`. Mutations return `ok` and an error description when declined. Use a new revision after each save. An active route blocks edits. A timeout leaves command delivery uncertain. Read the active state and send Stop if needed. Never retry Start automatically.

`GET /metrics` exposes Prometheus text for a local scraper such as vmagent. It contains aggregate counts, data age, body link, active route, temperature, raw voltages and safety states. No coordinates, ESN or user-defined labels appear there. The counters reset on map relocation. Raw battery voltage may be held or reflect an external rail. See [battery status](battery-status.md).

The periodic save runs outside the motor loop. An active writer takes priority over a redundant timer tick. The map page warns when the most recent save failed. `GET /api/map` exposes this as `save_failed` and `/metrics` reports `vector_map_save_failed`. The warning clears after a successful write. The activity journal and range history have their own storage indicator.

## Offline conversion and tests

`import_journey` accepts one chronological JSON object per line from **one** map epoch. Each record should be an independent wheel/pose sample, a measured event, or a recording break. Set `located` only for positions tied to the same charger origin. It defaults to false. Contact verification and event classification must already have been performed by the data source. Do not input video, audio, secrets or a running journal. The example writes to standard output. Before first use, verify that the intended epoch matches and no journal already exists.

```jsonl
{"type":"sample","at_ms":1001,"stamp_ms":601,"left_ticks":100,"right_ticks":-100,"x_mm":160,"y_mm":0,"safety":"none","on_charger":false,"located":true}
{"type":"event","at_ms":1050,"kind":"observation","detail":"Operator stopped","x_mm":160,"y_mm":0,"located":true}
{"type":"break"}
```

```sh
cargo run --release -p vector-brain --example import_journey -- 1 < observations.jsonl > new-archive.json
cargo test -p vector-brain journal
cargo build --release -p vector-brain
node scripts/test-map-routes.mjs target/release/vector-brain
```

The Node 22+ test starts a private brain on loopback with disposable storage, a synthetic camera and a simulated body. It accepts a binary path only. No physical robot or LAN endpoint is required.
