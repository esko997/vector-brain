# Returns around furniture

A forward distance sensor can see past a table leg while a tread still clips it. This benchmark tests the trip to the charger as well as the final turn and contact. The robot starts off the charger. No scheduled departure or recharge takes place. Use the [short survey fixture](short-survey.md) for the complete cycle.

## Run matched scenes

```sh
cargo build --release --locked -p vector-sim
target/release/vector-sim --table-return --wheel-stalls --report /tmp/table-fixed-layout.json
for batch in 97716 1103482 175332
do
  for wheels in drag locked free slow
  do
    case "$wheels" in
      drag) set -- ;;
      locked) set -- --fixed-treads ;;
      free) set -- --free-treads ;;
      slow) set -- --slow-return ;;
    esac
    target/release/vector-sim --table-return --table-batch "$batch" --wheel-stalls "$@" --report "/tmp/table-$batch-$wheels.json"
  done
done
```

The fixed layout has 64 starts. Each numbered batch generates 128 cases, including approaches with a recorded aisle and approaches without a known route. Keep the batch, seed, wheel model and detector together when comparing revisions. The same seed number occurs in different batches.

| Option | Physical assumption |
| --- | --- |
| `--wheel-stalls` | Let the encoder guard report stalls. On a collision the treads can still turn at 65% speed. |
| Add `--fixed-treads` | Collision stops encoder progress. |
| Add `--free-treads` | Collision leaves the encoders turning at normal speed even while the chassis is caught. |
| Add `--slow-return` | Both wheels run at 67% speed during forward homing. The final docking maneuver retains its own speed. |

The free and fixed variants are mutually exclusive. Slow return can be combined with either one. These are sensitivity tests. Matching fractional speeds to a particular table or floor requires independent motion measurements.

## Score a run

- Count `docked` only after the power dwell. A robot that reaches the rails but loses contact has failed.
- Count a clear approach when `homing_collision_ticks == 0`. Count a clean return here only when the robot also docked. This says nothing about contacts during the final maneuver.
- Divide `homing_collision_ticks`, `homing_ticks` and `stall_trips` by ten for simulated seconds. The legacy field `stall_trips` counts collision ticks across all stages. `stall_report_ticks` counts ticks reporting a sensor trip. Neither is a count of separate incidents.
- Report gains and losses on matched starts, the worst contact duration and the time spent on failed trials. A change that helps the charger approach can still increase contact with furniture.
- Use `--trace-seed 7093` with the same options to inspect an individual approach. Keep detector thresholds and the final lateral veto fixed when testing earlier path changes.

When the tracks spin freely, encoder speed alone cannot distinguish a moving robot from a trapped one. A successful return after prolonged pushing should remain visible in the contact totals.
