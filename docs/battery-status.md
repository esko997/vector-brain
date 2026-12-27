# Battery display and telemetry

The body may transmit a held voltage even as encoders, temperature and the battery warning bits change. On one extended drive the same sample stayed on screen for over 49 minutes. Treat a fresh telemetry sequence as evidence of a live link only. See the [published voltage reporting code](https://github.com/os-vector/wire-os-victor/blob/048f827435891ad9112b22a59c8dee4ae24be41f/robot/syscon/src/analog.cpp#L478-L507) and [flag definitions](https://github.com/os-vector/wire-os-victor/blob/048f827435891ad9112b22a59c8dee4ae24be41f/robot/syscon/schema/messages.h#L90-L100). The installed syscon revision may vary.

Clients can check the battery_reading capability. The /api/status battery object keeps its existing numeric fields and adds reading and warning.

| reading | Display |
|---|---|
| held | Last reported voltage off dock. Hide the bar, percentage and estimated runtime. |
| charging | Charging is active. Show the voltage-derived estimate as approximate. |
| full_float | On external power with the pack disconnected and voltage consistent with the floating supply. Show inferred full charge. |
| external | On dock, charge phase unconfirmed. Report external power only. |
| unknown | No usable voltage or robot link. Suppress estimates. |

A non-null warning takes precedence over a numeric estimate. Values in priority order are short, shutdown, overheat, charger_overheat and low. The legacy state can be unknown when present charge is uncertain. Clients talking to an older server should also treat off-dock voltage as a held sample. Neither the percent nor the est_runtime_mins field provides a reliable travel budget.

A full-float indication is an inference for display. It cannot establish pack voltage under motor load. Scheduled departures require a real charging reading and confirmed external power. Disconnected, ambiguous and warning states are ineligible. This leaves manual control and the configured schedule unchanged.
