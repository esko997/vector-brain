# Recorded range observations

On the [stored map](map-routes.md), open **Ranges** to inspect the measured proximity returns. **Fit points** frames the returns. Tap one to see its beam, recorded distance and the number of trips that came within 30 mm of that endpoint. The 30 mm circle is a comparison radius. It does not estimate accuracy. **Only repeated points** includes a view if a different departure also reported a nearby return. All views from the same departure contribute a single vote.

The display starts at zero forward offset, the position used by the current occupancy grid. Moving **Forward offset** slides the start of every beam forward along the recorded heading. This is useful for comparing possible sensor placements. It changes the displayed endpoints, repeat counts and exported columns. Original measurements, drive commands, the navigation grid and the charger pose are unchanged. Empty areas can include dark surfaces, objects outside the beam and parts of the room that have never been scanned.

## Collection

The brain samples telemetry from the existing body connection. This feature never schedules a run or requests a turn. It requires a position anchored on sustained charger power. Measurements begin after leaving the base and travelling at least 150 mm from that anchor, measured radially. The first docking half turn closes the trip. A return to power, loss of position, button press, safety trip or interruption also closes it. Recording can resume only after another stable powered anchor. Brief contacts cannot start a second trip.

A sample must pass the existing infrared strength test and have a range from 35 to 649 mm. Reject repeated readings with the same raw range, signal, ambient and detector count. Require four bright floor sensors with no cliff flags, a gravity magnitude of 0.88–1.12 g, under 0.09 g of lateral acceleration and at most 6°/s of rotation. The preceding sample must have at most 12°/s of rotation and be within 250 ms, 9 mm and 0.04 radians. The first off-power frame only establishes this comparison.

Each departure keeps up to 192 viewpoints. Group a reading with the nearest existing first pose within 20 mm and 5° using the squared distance in those units. Keep the first nine qualifying observations in each group. Store an actual ray at the median distance (the lower median for an even count), the sample count and full range spread. A long pause therefore has bounded weight. The first 192 views are a record of initial coverage and can miss the end of long runs.

The journal retains the latest 24 trips with data, in the same epoch as the grid. Only the representative measurements are written to disk. No camera pixels, room names or audio are attached. Existing journals start with an empty range history. A full map reset changes the epoch and keeps the old archive separate. A process restart keeps the previous samples and retires the active group.

## Check the return

Use **Show trips** to select one departure. Counts show how many different trips in the chosen time window support each endpoint, including that departure. **With dock measurement** instead restricts both points and support counts to trips with a measured return. Changing time window clears this filter.

The first docking turn ends range collection. The brain continues to track the return separately. It records the difference between the last estimated pose before the first powered packet and the known charger pose. This happens before the usual gradual correction toward the charger. The observation becomes available after the uninterrupted two-second power anchor. The five-second docking decision and the separate 30-second trial criterion have different purposes.

A large difference can come from drift, a slipping tread, a shift during the pivot or where the contacts first mate. A small difference can hide errors that cancel each other. Use it to compare departures. The map does not move recorded points to fit the dock. Never use the residual alone to infer a camera correction or a verified charge.

A body timestamp gap over 250 ms would truncate gyro integration. A step of at least 120 mm at either wheel would be discarded. Those events, a backwards clock or a host gap over 750 ms now invalidate position before new observations can mark space clear. A gap, interrupted return, pickup, button press, safety trip, suspected tread slip, weak or lost first contact, or a restart can leave a trip without a measurement. A later contact cannot repair that record.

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

Each trip with new measurements includes a `status` object. Older archives can omit it. The fields apply to the whole departure even when the requested time window includes only some views.

| Field | Meaning |
|---|---|
| `departed_ms` | First off-power observation after a sustained anchor |
| `sampling_end` | First collection stop, with `at_ms` and `reason`, often `docking_turn` |
| `return_check` | Terminal observation, with `at_ms` and `reason`, absent while pending |
| `return_check.residual` | Present only for `settled_contact`. Contains `contact_ms`, `dx_mm`, `dy_mm` and `dyaw_rad` |

Times use the brain clock in milliseconds since the Unix epoch. Restart time means when the incomplete record was discovered. The signed errors are estimated pose minus charger pose on the map axes. Heading wraps to ±π. The range CSV includes these fields as columns, with unavailable values left blank.
