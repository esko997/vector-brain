//! Convert a chronological stream from one surveyed map frame into a *new*
//! journal. Offline only. Input is intentionally narrower than body telemetry.
use super::*;
use std::io::{BufRead, Write};

#[derive(Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
enum Record {
    Break,
    Sample {
        at_ms: u64,
        #[serde(default)]
        located: bool,
        stamp_ms: u64,
        left_ticks: i32,
        right_ticks: i32,
        #[serde(flatten)]
        point: Point,
        on_charger: bool,
        safety: SafetyTrip,
    },
    Event {
        at_ms: u64,
        #[serde(default)]
        located: bool,
        #[serde(flatten)]
        point: Point,
        kind: String,
        detail: String,
    },
}

/// Convert newline-delimited, timestamped pose and wheel samples into the
/// versioned archive. Do not concatenate unrelated map epochs or live files.
pub fn import_journey(epoch: u32, input: impl BufRead, output: impl Write) -> Result<(), String> {
    if epoch == 0 {
        return Err("Specify a nonzero map epoch.".into());
    }
    let mut data = Archive::new(epoch);
    let mut sampler = Sampler::default();
    let mut last_ms = 0;
    for (i, line) in input.lines().enumerate() {
        let error = |why: &str| format!("Record {}: {why}", i + 1);
        let line = line.map_err(|e| error(&e.to_string()))?;
        if line.trim().is_empty() {
            continue;
        }
        let record: Record = serde_json::from_str(&line).map_err(|e| error(&e.to_string()))?;
        let (at, p) = match &record {
            Record::Break => {
                sampler = Sampler::default();
                continue;
            }
            Record::Sample { at_ms, point, .. } | Record::Event { at_ms, point, .. } => {
                (*at_ms, *point)
            }
        };
        if at == 0 || at < last_ms || !p.valid() {
            return Err(error("invalid timestamp, ordering or position"));
        }
        last_ms = at;
        match record {
            Record::Sample {
                located,
                stamp_ms,
                left_ticks,
                right_ticks,
                on_charger,
                safety,
                ..
            } => {
                let mut t = TelemetryFrame {
                    timestamp_ms: stamp_ms,
                    on_charger,
                    safety_trip: safety,
                    ..Default::default()
                };
                t.encoders[0].pos = left_ticks;
                t.encoders[1].pos = right_ticks;
                sampler.measure(&mut data.history, at, p, &t, located);
            }
            Record::Event {
                kind,
                detail,
                located,
                ..
            } => {
                if !matches!(
                    kind.as_str(),
                    "dock_attempt"
                        | "dock_success"
                        | "dock_failed"
                        | "dock_interrupted"
                        | "rail_contact"
                        | "blocked"
                        | "assistance"
                        | "observation"
                ) {
                    return Err(error("unknown event type"));
                }
                data.history.record(at, p, located, &kind, &detail);
            }
            Record::Break => unreachable!(),
        }
    }
    if last_ms == 0 {
        return Err("No observations to import.".into());
    }
    serde_json::to_writer(output, &data).map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn same_sampler_preserves_breaks_and_refuses_reordered_data() {
        let sample = |time, x, ticks: i32| {
            json!({"type":"sample","located":true,"at_ms":time,
            "stamp_ms":time,"x_mm":x,"y_mm":0,"left_ticks":ticks,"right_ticks":-ticks,
            "on_charger":false,"safety":"none"})
            .to_string()
        };
        let data = [sample(200,0,0),sample(400,13,100),r#"{"type":"break"}"#.into(),
            sample(600,26,200),sample(800,39,300),
            r#"{"type":"event","located":true,"at_ms":800,"kind":"blocked","x_mm":39,"y_mm":0,"detail":"blocked"}"#.into()].join("\n");
        let mut buf = Vec::new();
        import_journey(1, data.as_bytes(), &mut buf).unwrap();
        let a: Archive = serde_json::from_slice(&buf).unwrap();
        assert!((a.history.stats().travel_mm - 25.38).abs() < 0.05);
        assert_eq!(a.history.stats().stuck, 1);
        assert_eq!(a.history.trail.iter().filter(|r| r.break_before).count(), 2);
        assert!(import_journey(
            1,
            format!("{data}\n{}", sample(10, 0, 0)).as_bytes(),
            &mut Vec::new()
        )
        .is_err());
    }
}
