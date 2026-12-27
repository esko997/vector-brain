use super::*;
use std::collections::VecDeque;
use vector_proto::{SafetyTrip, TelemetryFrame};

pub(super) const CELL: f32 = 80.0;
pub(super) const HOUR: u64 = 3_600_000;
const MAX_EVENTS: usize = 512;
const MAX_TRAIL: usize = 1024;

#[derive(Clone, Default, Serialize, Deserialize, Debug)]
pub(super) struct Stats {
    pub travel_mm: f64,
    #[serde(default)]
    pub unlocated_travel_mm: f64,
    #[serde(default)]
    pub unlocated_stuck: u64,
    pub stuck: u64,
    pub dock_attempts: u64,
    pub dock_successes: u64,
    pub dock_failures: u64,
    #[serde(default)]
    pub dock_interruptions: u64,
    pub since_ms: u64,
}

#[derive(Clone, Default, Serialize, Deserialize, Debug)]
pub(super) struct Bin {
    pub travel_mm: f64,
    pub visits: u64,
    pub stuck: u64,
}

#[derive(Default, Clone, Serialize, Deserialize)]
pub(super) struct Bucket {
    pub stats: Stats,
    pub cells: BTreeMap<i32, Bin>,
}

#[derive(Clone, Serialize, Deserialize)]
pub(super) struct Event {
    pub at_ms: u64,
    #[serde(flatten)]
    pub point: Point,
    #[serde(default = "known_location")]
    pub located: bool,
    pub kind: String,
    pub detail: String,
}

#[derive(Clone, Serialize, Deserialize)]
pub(super) struct Trace {
    pub at_ms: u64,
    #[serde(flatten)]
    pub point: Point,
    pub break_before: bool,
}

#[derive(Clone, Default, Serialize, Deserialize)]
pub(super) struct History {
    all: Bucket,
    hours: BTreeMap<u64, Bucket>,
    pub events: VecDeque<Event>,
    pub trail: VecDeque<Trace>,
}

// The 22 m occupancy map spans fewer than 300 bins in either dimension.
// Integer keys stay sparse and serialize as JSON object keys.
fn key(p: Point) -> i32 {
    ((p.y_mm / CELL).floor() as i32 + 256) * 512 + (p.x_mm / CELL).floor() as i32 + 256
}
pub(super) fn centre(id: i32) -> Point {
    Point {
        x_mm: ((id % 512) as f32 - 255.5) * CELL,
        y_mm: ((id / 512) as f32 - 255.5) * CELL,
    }
}
fn remember<T>(tail: &mut VecDeque<T>, value: T, max: usize) {
    if tail.len() >= max {
        tail.pop_front();
    }
    tail.push_back(value);
}

fn known_location() -> bool {
    true
}

impl History {
    pub fn stats(&self) -> &Stats {
        &self.all.stats
    }

    fn update(&mut self, at: u64, f: impl Fn(&mut Bucket)) {
        let h = at / HOUR;
        while self
            .hours
            .first_key_value()
            .is_some_and(|(&k, _)| k.saturating_add(168) <= h)
        {
            self.hours.pop_first();
        }
        for b in [&mut self.all, self.hours.entry(h).or_default()] {
            if b.stats.since_ms == 0 {
                b.stats.since_ms = at;
            }
            f(b);
        }
    }

    pub fn window(&self, since: u64) -> Bucket {
        if since == 0 {
            return self.all.clone();
        }
        let mut sum = Bucket::default();
        for b in self.hours.range(since / HOUR..).map(|(_, b)| b) {
            if sum.stats.since_ms == 0 {
                sum.stats.since_ms = b.stats.since_ms;
            }
            sum.stats.travel_mm += b.stats.travel_mm;
            sum.stats.stuck += b.stats.stuck;
            sum.stats.unlocated_stuck += b.stats.unlocated_stuck;
            sum.stats.unlocated_travel_mm += b.stats.unlocated_travel_mm;
            sum.stats.dock_attempts += b.stats.dock_attempts;
            sum.stats.dock_successes += b.stats.dock_successes;
            sum.stats.dock_failures += b.stats.dock_failures;
            sum.stats.dock_interruptions += b.stats.dock_interruptions;
            for (&id, c) in &b.cells {
                let total = sum.cells.entry(id).or_default();
                total.travel_mm += c.travel_mm;
                total.visits += c.visits;
                total.stuck += c.stuck;
            }
        }
        sum
    }

    #[cfg(test)]
    pub fn event(&mut self, at: u64, point: Point, kind: &str, detail: &str) {
        self.record(at, point, true, kind, detail)
    }
    pub fn record(&mut self, at: u64, point: Point, located: bool, kind: &str, detail: &str) {
        if !point.valid() {
            return;
        }
        self.update(at, |b| match kind {
            "stall" | "blocked" => {
                b.stats.stuck += 1;
                if located {
                    b.cells.entry(key(point)).or_default().stuck += 1;
                } else {
                    b.stats.unlocated_stuck += 1;
                }
            }
            "dock_attempt" => b.stats.dock_attempts += 1,
            "dock_success" => b.stats.dock_successes += 1,
            "dock_failed" => b.stats.dock_failures += 1,
            "dock_interrupted" => b.stats.dock_interruptions += 1,
            _ => {}
        });
        remember(
            &mut self.events,
            Event {
                at_ms: at,
                point,
                located,
                kind: kind.into(),
                detail: detail.chars().take(140).collect(),
            },
            MAX_EVENTS,
        );
    }
}

#[derive(Clone, Copy)]
struct Reading {
    at: u64,
    stamp: u64,
    p: Point,
    l: i32,
    r: i32,
    located: bool,
}

#[derive(Default)]
pub(super) struct Sampler {
    prev: Option<Reading>,
    last_bin: Option<i32>,
    last_trip: SafetyTrip,
    last_stall: Option<u64>,
}

impl Sampler {
    fn split(&mut self) {
        self.prev = None;
        self.last_bin = None;
    }

    #[cfg(test)]
    pub fn sample(&mut self, h: &mut History, at: u64, p: Point, t: &TelemetryFrame) -> bool {
        self.measure(h, at, p, t, true)
    }
    pub fn measure(
        &mut self,
        h: &mut History,
        at: u64,
        p: Point,
        t: &TelemetryFrame,
        located: bool,
    ) -> bool {
        let mut changed = false;
        let trip = t.safety_trip;
        if trip != self.last_trip {
            self.last_trip = trip;
            let info = match trip {
                SafetyTrip::None => None,
                SafetyTrip::Stall
                    if self
                        .last_stall
                        .is_some_and(|prev| at.saturating_sub(prev) < 2500) =>
                {
                    None
                }
                SafetyTrip::Stall => {
                    self.last_stall = Some(at);
                    Some(("stall", "Wheel stall"))
                }
                SafetyTrip::Cliff => Some(("cliff", "Cliff sensor stop")),
                SafetyTrip::PickedUp => Some(("pickup", "Lifted off floor")),
                SafetyTrip::LinkTimeout => Some(("link_timeout", "Body link timeout")),
                SafetyTrip::LowBattery => Some(("battery", "Low battery warning")),
                SafetyTrip::Thermal => Some(("thermal", "Temperature warning")),
            };
            if let Some((kind, detail)) = info {
                h.record(at, p, located, kind, detail);
                changed = true;
            }
        }
        if t.on_charger
            || matches!(trip, SafetyTrip::PickedUp | SafetyTrip::LinkTimeout)
            || !p.valid()
        {
            self.split();
            return changed;
        }
        let cur = Reading {
            at,
            stamp: t.timestamp_ms,
            p,
            l: t.encoders[0].pos,
            r: t.encoders[1].pos,
            located,
        };
        let Some(prev) = self.prev else {
            self.prev = Some(cur);
            return changed;
        };
        let dt = at.saturating_sub(prev.at);
        if dt < 125 && at >= prev.at {
            return changed;
        }
        self.prev = Some(cur);
        let d = prev.p.distance(p);
        let dl = cur.l.wrapping_sub(prev.l) as f32 * crate::map::WHEEL_MM_PER_TICK;
        let dr = prev.r.wrapping_sub(cur.r) as f32 * crate::map::WHEEL_MM_PER_TICK;
        let travel = ((dl + dr) * 0.5).abs();
        // A relocalization jump, clock reset, unobserved interval or a free turn
        // cannot paint a trail across rooms. Do not accumulate stationary noise.
        if !(1..=600).contains(&dt)
            || cur.stamp <= prev.stamp
            || cur.stamp - prev.stamp > 650
            || d > 0.35 * dt as f32 + 8.0
            || (travel - d).abs() > 6.0
            || dl.abs().max(dr.abs()) > 150.0
        {
            self.last_bin = None;
            return changed;
        }
        // Keep the distance estimate when motion is measured but position
        // cannot be tied to a trusted origin. Never fabricate occupied bins.
        if !prev.located || !located {
            self.last_bin = None;
            if d >= 1.0 && travel >= 1.0 {
                let mm = d.min(travel) as f64;
                h.update(at, |b| {
                    b.stats.travel_mm += mm;
                    b.stats.unlocated_travel_mm += mm;
                });
                return true;
            }
            return changed;
        }
        if d < 1.0 || travel < 1.0 {
            return changed;
        }
        let start = self.last_bin.is_none();
        if start {
            remember(
                &mut h.trail,
                Trace {
                    at_ms: prev.at,
                    point: prev.p,
                    break_before: true,
                },
                MAX_TRAIL,
            );
        }
        if h.trail.back().is_none_or(|q| q.point.distance(p) >= 15.0) {
            remember(
                &mut h.trail,
                Trace {
                    at_ms: at,
                    point: p,
                    break_before: false,
                },
                MAX_TRAIL,
            );
        }
        let n = (d / 10.0).ceil() as u32;
        let mm = d.min(travel) as f64 / n as f64;
        for i in 0..n {
            let u = (i as f32 + 0.5) / n as f32;
            let id = key(Point {
                x_mm: prev.p.x_mm + (p.x_mm - prev.p.x_mm) * u,
                y_mm: prev.p.y_mm + (p.y_mm - prev.p.y_mm) * u,
            });
            let visit = self.last_bin != Some(id);
            h.update(at, |b| {
                b.stats.travel_mm += mm;
                let bin = b.cells.entry(id).or_default();
                bin.travel_mm += mm;
                if visit {
                    bin.visits += 1;
                }
            });
            self.last_bin = Some(id);
        }
        true
    }
}
