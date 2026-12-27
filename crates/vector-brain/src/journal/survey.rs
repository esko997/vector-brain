//! Bounded, read-only range evidence for comparing departures. Distances
//! stay in the sensor's own frame. Neither the grid nor planning consumes it.
mod status;
use super::{Point, Pose2D, SafetyTrip, TelemetryFrame};
use serde::{Deserialize, Serialize};
pub(super) use status::Arrival;
use std::collections::VecDeque;
use vector_proto::ProxSample;

const TRIPS: usize = 24;
const VIEWS: usize = 192;
const SAMPLES: usize = 9;

#[derive(Clone, Default, Serialize, Deserialize)]
pub(super) struct Survey {
    trips: VecDeque<Trip>,
}

#[derive(Clone, Serialize, Deserialize)]
struct Trip {
    id: u64,
    views: Vec<View>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    status: Option<status::Status>,
}

#[derive(Clone, Copy, Serialize, Deserialize)]
struct Ray {
    at_ms: u64,
    stamp_ms: u64,
    x_mm: f32,
    y_mm: f32,
    yaw_rad: f32,
    range_mm: u16,
    signal_rate_mcps: u16,
    spad_count: u16,
    ambient: u16,
    sigma_mm: u8,
}

#[derive(Clone, Serialize, Deserialize)]
struct View {
    #[serde(flatten)]
    ray: Ray,
    samples: u8,
    spread_mm: u16,
}

impl Survey {
    pub(super) fn is_empty(&self) -> bool {
        self.trips.is_empty()
    }

    pub(super) fn since(mut self, ms: u64) -> Self {
        for trip in &mut self.trips {
            trip.views.retain(|v| v.ray.at_ms >= ms);
        }
        self.trips.retain(|t| !t.views.is_empty());
        self
    }
}

#[derive(Default)]
pub(super) struct Scanner {
    origin: Option<Point>,
    departed_ms: Option<u64>,
    prev: Option<Previous>,
    bins: Vec<Bin>,
}

struct Previous {
    pose: Pose2D,
    spin: f32,
    time: u64,
    prox: ProxSample,
}

struct Bin {
    origin: Pose2D,
    rays: Vec<Ray>,
}

fn distance(a: Pose2D, b: Pose2D) -> f32 {
    Point::from(a).distance(b.into())
}

fn angle(a: Pose2D, b: Pose2D) -> f32 {
    crate::map::normalize_angle(a.yaw_rad - b.yaw_rad).abs()
}

fn norm([x, y, z]: [f32; 3]) -> f32 {
    (x * x + y * y + z * z).sqrt()
}

fn repeated(a: ProxSample, b: ProxSample) -> bool {
    a.raw_range_mm == b.raw_range_mm
        && a.signal_rate_mcps == b.signal_rate_mcps
        && a.ambient == b.ambient
        && a.spad_count == b.spad_count
}

impl Scanner {
    pub(super) fn close(&mut self) {
        self.origin = None;
        self.departed_ms = None;
        self.prev = None;
        self.bins.clear();
    }

    /// Only a continuous two-second powered anchor can open a new trip.
    /// A gap, contact, snag or docking half-turn ends it even if the
    /// ordinary journal can continue to account for wheel travel.
    pub(super) fn sample(
        &mut self,
        survey: &mut Survey,
        at_ms: u64,
        pose: Pose2D,
        t: &TelemetryFrame,
        anchored: bool,
        settled_on_power: bool,
    ) -> bool {
        if !anchored
            || !Point::from(pose).valid()
            || !(-std::f32::consts::PI..=std::f32::consts::PI).contains(&pose.yaw_rad)
            || t.safety_trip != SafetyTrip::None
            || t.button_pressed
        {
            self.close();
            return false;
        }
        if t.on_charger {
            self.close();
            if settled_on_power && (4.5..=5.5).contains(&t.charger_volts) {
                self.origin = Some(pose.into());
            }
            return false;
        }
        let Some(origin) = self.origin else {
            return false;
        };
        self.departed_ms.get_or_insert(at_ms);
        let spin = norm(t.imu.gyro_dps);
        let Some(prev) = self.prev.replace(Previous {
            pose,
            time: t.timestamp_ms,
            spin,
            prox: t.prox,
        }) else {
            return false;
        };
        if t.timestamp_ms <= prev.time || t.timestamp_ms - prev.time > crate::map::MAX_ODOM_MS {
            self.close();
            return false;
        }
        let Some(range_mm) = t.prox.filtered_range_mm() else {
            return false;
        };
        if !(35..650).contains(&range_mm)
            || repeated(t.prox, prev.prox)
            || origin.distance(pose.into()) < 150.
            || t.cliff_mask != 0
            || t.cliff_gray_mask != 0
            || t.cliffs.iter().any(|&v| v < 300)
            || !(0.88..=1.12).contains(&norm(t.imu.accel_g))
            || t.imu.accel_g[1].abs() > 0.09
            || !(0.0..=6.0).contains(&spin)
            || !(0.0..=12.0).contains(&prev.spin)
            || distance(prev.pose, pose) > 9.0
            || angle(prev.pose, pose) > 0.04
        {
            return false;
        }
        let ray = Ray {
            at_ms,
            stamp_ms: t.timestamp_ms,
            x_mm: pose.x_mm,
            y_mm: pose.y_mm,
            yaw_rad: pose.yaw_rad,
            range_mm,
            signal_rate_mcps: t.prox.signal_rate_mcps,
            spad_count: t.prox.spad_count,
            ambient: t.prox.ambient,
            sigma_mm: t.prox.sigma_mm,
        };
        self.group(survey, pose, ray)
    }

    fn group(&mut self, survey: &mut Survey, pose: Pose2D, ray: Ray) -> bool {
        // Use a fixed first pose per group. Replacing it with each sample
        // can walk one bin around a whole room. A paused robot contributes
        // at most one vote at a viewpoint, regardless of its dwell time.
        let mut best = None;
        let mut best_score = f32::INFINITY;
        for (i, bin) in self.bins.iter().enumerate() {
            let d = distance(bin.origin, pose) / 20.;
            let a = angle(bin.origin, pose) / 5.0_f32.to_radians();
            let score = d * d + a * a;
            if d <= 1. && a <= 1. && score < best_score {
                best = Some(i);
                best_score = score;
            }
        }
        if let Some(i) = best {
            let rays = &mut self.bins[i].rays;
            if rays.len() >= SAMPLES {
                return false;
            }
            rays.push(ray);
            rays.sort_unstable_by_key(|r| r.range_mm);
            // Retain an actual observation, with the matching pose and
            // signal. For even counts use the lower median.
            let Some(view) = survey.trips.back_mut().and_then(|t| t.views.get_mut(i)) else {
                self.close();
                return false;
            };
            view.ray = rays[(rays.len() - 1) / 2];
            view.samples = rays.len() as u8;
            view.spread_mm = rays[rays.len() - 1].range_mm - rays[0].range_mm;
            return true;
        }
        if self.bins.len() >= VIEWS {
            return false;
        }
        if self.bins.is_empty() {
            let Some(id) = survey.trips.back().map_or(0, |t| t.id).checked_add(1) else {
                return false;
            };
            if survey.trips.len() >= TRIPS {
                survey.trips.pop_front();
            }
            survey.trips.push_back(Trip {
                id,
                views: Vec::new(),
                status: Some(status::Status::new(self.departed_ms.unwrap_or(ray.at_ms))),
            });
        }
        self.bins.push(Bin {
            origin: pose,
            rays: vec![ray],
        });
        let Some(trip) = survey.trips.back_mut() else {
            self.close();
            return false;
        };
        trip.views.push(View {
            ray,
            samples: 1,
            spread_mm: 0,
        });
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pose(x: f32, yaw: f32) -> Pose2D {
        Pose2D {
            x_mm: x,
            y_mm: 0.,
            yaw_rad: yaw.to_radians(),
        }
    }
    fn reading(t: u64, mm: u16) -> TelemetryFrame {
        let mut f = TelemetryFrame {
            timestamp_ms: t,
            seq: t as u32,
            cliffs: [500; 4],
            on_charger: mm == 0,
            charger_volts: if mm == 0 { 5. } else { 0. },
            ..Default::default()
        };
        f.imu.accel_g = [-1., 0., 0.];
        f.prox.raw_range_mm = mm;
        f.prox.signal_rate_mcps = 3000;
        f
    }
    fn depart() -> (Scanner, Survey) {
        let mut s = Scanner::default();
        let mut h = Survey::default();
        assert!(!s.sample(&mut h, 0, pose(0., 0.), &reading(0, 0), true, true));
        assert!(!s.sample(&mut h, 1, pose(210., 179.), &reading(1, 200), true, false));
        (s, h)
    }

    #[test]
    fn retain_a_real_median_ray_across_yaw_wrap_without_dwell_weighting() {
        let (mut s, mut h) = depart();
        for (t, x, mm) in [(2, 210., 220), (3, 211., 195), (4, 212., 210)] {
            assert!(s.sample(&mut h, t, pose(x, -179.), &reading(t, mm), true, false));
        }
        let views = &h.trips[0].views;
        assert_eq!(views.len(), 1);
        let v = &views[0];
        assert_eq!(
            (
                v.ray.range_mm,
                v.ray.x_mm,
                v.ray.at_ms,
                v.spread_mm,
                v.samples
            ),
            (210, 212., 4, 25, 3)
        );
        for t in 5..30 {
            let used = s.sample(
                &mut h,
                t,
                pose(211., 179.),
                &reading(t, 180 + t as u16),
                true,
                false,
            );
            assert_eq!(used, t <= 10);
        }
        assert_eq!(h.trips[0].views.len(), 1);
        assert_eq!(h.trips[0].views[0].samples, 9);
        // New orientations need a fresh steady sample.
        assert!(!s.sample(&mut h, 30, pose(211., 135.), &reading(30, 230), true, false));
        assert!(s.sample(&mut h, 31, pose(211., 135.), &reading(31, 231), true, false));
        assert_eq!(h.trips[0].views.len(), 2);
        assert_eq!(h.clone().since(31).trips[0].views.len(), 1);
        assert!(h.since(32).is_empty());
    }

    #[test]
    fn bad_range_attitude_floor_and_repeated_frames_cannot_add_hits() {
        for n in 0..14 {
            let (mut s, mut h) = depart();
            let mut t = reading(2, 205);
            let mut p = pose(210., 179.);
            match n {
                0 => t.prox.raw_range_mm = 200,
                1 => t.prox.raw_range_mm = 34,
                2 => t.prox.raw_range_mm = 650,
                3 => t.prox.signal_rate_mcps = 2100,
                4 => t.imu.accel_g[1] = 0.1,
                5 => t.imu.accel_g[0] = f32::NAN,
                6 => t.imu.gyro_dps[2] = 7.,
                7 => t.cliffs[2] = 200,
                8 => t.cliff_mask = 1,
                9 => t.cliff_gray_mask = 1,
                10 => p.x_mm = 222.,
                11 => p.yaw_rad = f32::NAN,
                12 => {
                    t.prox.raw_range_mm = 50;
                    t.prox.signal_rate_mcps = 2400;
                }
                _ => t.button_pressed = true,
            }
            assert!(!s.sample(&mut h, 2, p, &t, true, false), "{n}");
            assert!(h.is_empty());
        }
    }

    #[test]
    fn require_continuous_departure_and_new_power_after_interruption() {
        for n in 0..7 {
            let (mut s, mut h) = depart();
            let mut t = reading(2, 201);
            match n {
                0 => t.timestamp_ms = 502,
                1 => t.timestamp_ms = 1,
                2 => t.safety_trip = SafetyTrip::Stall,
                3 => t = reading(2, 0),
                4 => s.close(),
                5 => t.safety_trip = SafetyTrip::PickedUp,
                _ => (),
            }
            let p = pose(210., 179.);
            assert!(!s.sample(&mut h, 2, p, &t, n != 6, false));
            for k in 503..507 {
                assert!(!s.sample(&mut h, k, p, &reading(k, k as u16), true, false));
            }
            assert!(h.is_empty());
            assert!(!s.sample(&mut h, 510, pose(100., 0.), &reading(510, 0), true, true));
            assert!(!s.sample(&mut h, 511, p, &reading(511, 201), true, false));
            assert!(!s.sample(&mut h, 512, p, &reading(512, 202), true, false)); // still near the dock
            assert!(!s.sample(
                &mut h,
                513,
                pose(300., 179.),
                &reading(513, 205),
                true,
                false
            ));
            assert!(s.sample(
                &mut h,
                514,
                pose(300., 179.),
                &reading(514, 206),
                true,
                false
            ));
        }
    }

    #[test]
    fn bounded_storage_evicts_whole_trips_and_preserves_epoch_compatibility() {
        let mut archive = super::super::Archive::new(41);
        let legacy = serde_json::to_value(&archive).unwrap();
        assert!(legacy.get("survey").is_none());
        archive = serde_json::from_value(legacy).unwrap();
        let h = &mut archive.survey;
        let mut s = Scanner::default();
        for i in 0..(TRIPS + 1) {
            s.close();
            let count = if i == TRIPS { VIEWS + 2 } else { 1 };
            for j in 0..count {
                let p = pose(200. + 25. * j as f32, 0.);
                let r = Ray {
                    at_ms: i as u64,
                    stamp_ms: j as u64,
                    x_mm: p.x_mm,
                    y_mm: 0.,
                    yaw_rad: 0.,
                    range_mm: 200,
                    signal_rate_mcps: 3200,
                    spad_count: 180,
                    ambient: 65,
                    sigma_mm: 2,
                };
                assert_eq!(s.group(h, p, r), j < VIEWS);
            }
        }
        assert_eq!(h.trips.len(), TRIPS);
        assert_eq!(h.trips[0].id, 2);
        assert_eq!(h.trips[TRIPS - 1].views.len(), VIEWS);
        let copy: super::super::Archive =
            serde_json::from_slice(&serde_json::to_vec(&archive).unwrap()).unwrap();
        assert_eq!(copy.survey.trips.len(), TRIPS);
        assert_eq!(copy.epoch, 41);
        assert!(super::super::Archive::new(42).survey.is_empty());
    }
}
