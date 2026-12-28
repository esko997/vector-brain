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

A full-float indication is an inference. It cannot establish pack voltage under motor load. Starting a schedule normally requires an active charging measurement at or above the configured minimum. Every launch requires five seconds of verified charger power, a fresh sample, stationary treads, clear floor, no touch or button press, no warnings and a valid supply. The last off-dock sample can never start a run.

There is one exception, accepted by the owner on 2026-12-27 so that a short survey can run after the brain restarts beside a robot that finished charging earlier. See "A short survey from float after a restart" below.

## A second short survey after charge cutoff

The [published charging timer](https://github.com/os-vector/wire-os-victor/blob/048f827435891ad9112b22a59c8dee4ae24be41f/robot/syscon/src/analog.cpp#L22-L24) counts five minutes above its high threshold. On arrival a high reading can end charging immediately. A short trip can also preserve the previous timer. [Heat or a disable command can cause disconnection](https://github.com/os-vector/wire-os-victor/blob/048f827435891ad9112b22a59c8dee4ae24be41f/robot/syscon/src/analog.cpp#L466-L531). This is why the disconnected flag cannot identify a completed recharge by itself.

Only for an enabled [short survey](short-survey.md) that has just returned successfully, the same running controller may use the following observed sequence for the next launch.

1. The robot remains motionless on 4.5–5.5 V external power. The controller samples active charge with flags 3 at 4.075–4.25 V for at least 285 seconds. The reported voltage must vary by at least 1 mV. A lower reading restarts the high interval.
2. The controller then observes flags 5 and the expected 3.52–3.61 V floating supply for at least 30 seconds. The schedule compares its minimum to the **lowest measured high voltage**. The battery display still reports the present supply state. The configured interval, time window and failure limit all still apply.
3. This evidence expires 30 minutes after cutoff. Both host and body time must advance. Sample gaps over 350 ms, wheel movement, invalid flags, safety warnings, loss of power or connection, a change of control, a schedule edit or a restart discard the evidence. It is never saved to disk. Ordinary active charging can still qualify later.

## A short survey from float after a restart

A brain that starts, or reconnects, beside a robot already at float has seen no charge at all. Without an exception it could not launch until the pack next took charge, which at float may be many hours.

Only for an enabled short survey, and only while no recharge has been watched, interrupted or used since the station session began, the controller accepts float as charged when all of these hold:

- flags are exactly 5, with no warning or fault bit, and the supply reads 3.52–3.61 V
- that has held without a break for five seconds on both host and body clocks, with sample gaps of at most 350 ms
- every ordinary launch condition above holds

The launch is logged with `verified recharge=false`. It can be used once per station session: after the departure, or after any watched recharge is interrupted, float alone is refused again until the body link is re-established or the brain restarts.

This is an assumption, not a measurement. The disconnected flag can also follow heat or a disable command, so a pack at float is not proven full. The exact flag match and the temperature limit exclude the known warning cases. The remaining risk is a short survey starting on a pack that is lower than assumed; the low-battery return and the two-minute survey length bound its effect. Longer scheduled patrols never use this path.

This is a conservative inference from a sequence of sampled readings, with no direct measurement of available energy under load. A brief return with immediate cutoff or a single unchanging high reading may leave the schedule waiting for active charge. To prevent future runs, disable the schedule. Use Stop for motion already underway.

The controller evaluates each received body packet. A single observed loss of power during the five-second contact check invalidates that return even if the next controller tick sees a good voltage. An interruption after arming cancels the recharge observation. The journal records the reason as `recharge_interrupted` when the body reports it. A reconnect starts a new observation of contact and discards charge history. Durations use the monotonic host clock and body timestamp. The schedule still uses local wall time.

## Inspecting a recharge

While a short survey schedule is watching a successful return, the cockpit shows the observation under the schedule. In `GET /api/status`, `charge_progress` is available only with fresh, connected telemetry and an active observation for the current schedule and control session. The four phases are as follows.

| Phase | Interpretation |
|---|---|
| `charging` | Sampling active charge. The high interval has yet to start or has restarted. |
| `high` | `high_s` counts continuous high voltage against `high_required_s`. |
| `settling` | Cutoff was seen. Compare `since_cutoff_s` to `settle_required_s`. |
| `observed` | The transition qualified. `remaining_s` gives the shorter remaining lifetime on the two clocks. |

The cockpit flags `expires_before_interval` if even the earliest next scheduled time falls beyond the remaining evidence. For example, a five-minute recharge followed by cutoff cannot by itself support a second launch at a 90-minute interval. Active charging can still qualify when it is time. A false value cannot guarantee a launch because time windows, quiet hours and other checks may intervene.

The readout has no control authority and is never restored from the saved schedule. Stop immediately invalidates the observation. The schedule remains a separate setting.

The metrics endpoint exports `vector_mapping_schedule_enabled` and `vector_scheduled_returns_total`. With fresh connected telemetry it also provides gauges named `vector_recharge_tracking`, `vector_recharge_high_seconds`, `vector_recharge_observed`, `vector_recharge_remaining_seconds` and `vector_recharge_expires_before_interval`. A zero tracking value means there is no observation. A missing gauge can also mean the body is offline.
