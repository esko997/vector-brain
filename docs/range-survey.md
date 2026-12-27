# Recorded range observations

On the [stored map](map-routes.md), open **Ranges** to inspect the measured proximity returns. **Fit points** frames the returns. Tap one to see its beam, recorded distance and the number of trips that came within 30 mm of that endpoint. The 30 mm circle is a comparison radius. It does not estimate accuracy. **Only repeated points** includes a view if a different departure also reported a nearby return. All views from the same departure contribute a single vote.

The display starts at zero forward offset, the position used by the current occupancy grid. Moving **Forward offset** slides the start of every beam forward along the recorded heading. This is useful for comparing possible sensor placements. It changes the displayed endpoints, repeat counts and exported columns. Original measurements, drive commands, the navigation grid and the charger pose are unchanged. Empty areas can include dark surfaces, objects outside the beam and parts of the room that have never been scanned.

## Collection

The brain samples telemetry from the existing body connection. This feature never schedules a run or requests a turn. It requires a position anchored on sustained charger power. Measurements begin after leaving the base and travelling at least 150 mm from that anchor, measured radially. The first docking half turn closes the trip. A return to power, loss of position, button press, safety trip or interruption also closes it. Recording can resume only after another stable powered anchor. Brief contacts cannot start a second trip.

A sample must pass the existing infrared strength test and have a range from 35 to 649 mm. Reject repeated readings with the same raw range, signal, ambient and detector count. Require four bright floor sensors with no cliff flags, a gravity magnitude of 0.88–1.12 g, under 0.09 g of lateral acceleration and at most 6°/s of rotation. The preceding sample must have at most 12°/s of rotation and be within 500 ms, 9 mm and 0.04 radians. The first off-power frame only establishes this comparison.

Each departure keeps up to 192 viewpoints. Group a reading with the nearest existing first pose within 20 mm and 5° using the squared distance in those units. Keep the first nine qualifying observations in each group. Store an actual ray at the median distance (the lower median for an even count), the sample count and full range spread. A long pause therefore has bounded weight. The first 192 views are a record of initial coverage and can miss the end of long runs.

The journal retains the latest 24 trips with data, in the same epoch as the grid. Only the representative measurements are written to disk. No camera pixels, room names or audio are attached. Existing journals start with an empty range history. A full map reset changes the epoch and keeps the old archive separate. A process restart keeps the previous samples and retires the active group.

## API

The capability flag is `features.range_survey`. Read `GET /api/survey?window=all` on the brain. Windows `24h` and `7d` have the same hour boundaries as the activity journal and filter the representative sample time. Clients should verify `epoch`, `window` and `since_ms` against the displayed map and journal. Responses include `version`, `now_ms`, `storage_error` and `survey.trips`. Retained trip IDs are unique within their epoch. Each view has the following fields.

| Field | Meaning |
|---|---|
| `x_mm`, `y_mm`, `yaw_rad` | Estimated chassis pose in map coordinates |
| `range_mm` | Unshifted range along the beam |
| `signal_rate_mcps`, `spad_count`, `ambient`, `sigma_mm` | Body sensor fields at the selected observation, in their original units |
| `at_ms`, `stamp_ms` | Host observation time and body timestamp in milliseconds |
| `samples`, `spread_mm` | Number of retained samples and maximum minus minimum distance |

**Export CSV** includes only the visible points. It adds epoch, trip, display offset, projected endpoints and distinct trip counts to those raw fields. Measure placement and surface response independently before using a fitted offset in a navigation model.
