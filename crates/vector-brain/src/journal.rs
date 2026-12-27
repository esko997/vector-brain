//! Measured travel history and saved routes, in the same coordinate frame as
//! the occupancy grid. Walkthrough coordinates never enter the motion planner.
mod api;
mod history;
mod import;
pub use import::import_journey;
mod route;
mod survey;
#[cfg(test)]
mod tests;

use crate::map::{Pose2D, SpatialMap};
use crate::state::{now_ms, BrainState};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use tokio::sync::{Mutex, RwLock};

pub(crate) use api::router;
use history::{History, Sampler};
use route::Mission;

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq)]
pub(crate) struct Point {
    x_mm: f32,
    y_mm: f32,
}
impl From<Pose2D> for Point {
    fn from(p: Pose2D) -> Self {
        Self {
            x_mm: p.x_mm,
            y_mm: p.y_mm,
        }
    }
}
impl Point {
    fn valid(self) -> bool {
        self.x_mm.is_finite()
            && self.y_mm.is_finite()
            && SpatialMap::world_to_cell(self.x_mm, self.y_mm).is_some()
    }
    fn distance(self, p: Self) -> f32 {
        (self.x_mm - p.x_mm).hypot(self.y_mm - p.y_mm)
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct Route {
    revision: u32,
    id: u32,
    name: String,
    points: Vec<Point>,
    return_home: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct Landmark {
    id: String,
    label: String,
    at_s: u32,
    #[serde(default)]
    links: Vec<String>,
    #[serde(default)]
    note: String,
    // Normalized drawing coordinates only.
    x: f32,
    y: f32,
    kind: String,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
struct Catalog {
    routes: Vec<Route>,
    anchors: BTreeMap<String, Point>,
    next_id: u32,
}

use crate::state::AutonomyMode;
use serde_json::{json, Value};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::{Duration, Instant};
use vector_proto::{BodyCommand, SafetyTrip, TelemetryFrame};

#[derive(Clone, Serialize, Deserialize)]
struct Archive {
    version: u32,
    epoch: u32,
    history: History,
    #[serde(default, skip_serializing_if = "survey::Survey::is_empty")]
    survey: survey::Survey,
    catalog: Catalog,
}
impl Archive {
    fn new(epoch: u32) -> Self {
        Self {
            version: 1,
            epoch,
            history: History::default(),
            survey: survey::Survey::default(),
            catalog: Catalog::default(),
        }
    }
}

#[derive(Default)]
struct Tracking {
    sampler: Sampler,
    scanner: survey::Scanner,
    arrival: survey::Arrival,
    last: Option<(Instant, u32, u64)>,
    packet: Option<TelemetryFrame>,
    anchored: bool,
    powered_since: Option<Instant>,
    last_pose: Point,
    last_snag: Option<(Instant, Point)>,
    last_wheels: Option<[i32; 2]>,
    stable_since: Option<Instant>,
}

impl Tracking {
    fn interruption(&self, t: &TelemetryFrame) -> Option<&'static str> {
        let (rec, seq, time) = self.last?;
        if rec.elapsed() > Duration::from_millis(750) {
            return Some("host_gap");
        }
        if t.timestamp_ms < time || (t.timestamp_ms == time && t.seq != seq)
            || t.timestamp_ms - time > crate::map::MAX_ODOM_MS
        {
            return Some("body_gap");
        }
        if let Some(prev) = self.last_wheels {
            if prev.iter().zip(&t.encoders).any(|(p, e)| {
                e.pos.wrapping_sub(*p).unsigned_abs() as f32 * crate::map::WHEEL_MM_PER_TICK
                    >= crate::map::MAX_ODOM_STEP_MM
            }) {
                return Some("encoder_jump");
            }
        }
        None
    }
}

struct Live {
    data: Archive,
    tracking: Tracking,
    dirty: bool,
    // Fail closed on unreadable archives. A failed write is retried separately.
    storage_error: Option<String>,
    write_error: Option<String>,
}

pub(crate) struct Journal {
    dir: PathBuf,
    tour: Vec<Landmark>,
    live: RwLock<Live>,
    io: Mutex<()>,
    // Serializes start/stop, mode changes, and *individual* wheel commands.
    // Never hold while flushing history or waiting on a client.
    pub(crate) mission: Mutex<Option<Mission>>,
    pub(crate) stop_count: AtomicU64,
    // The body sends ButtonPress on release. The earlier telemetry press
    // already stopped the route, so release must not toggle Idle into Roam.
    button_stopped: AtomicBool,
}

fn path(dir: &Path, epoch: u32) -> PathBuf {
    dir.join(format!("journey-v1-{epoch}.json"))
}

fn write_snapshot(file: &Path, data: &Archive) -> std::io::Result<()> {
    use std::fs;
    use std::io::Write;
    let tmp = file.with_extension("json.new");
    fs::create_dir_all(file.parent().unwrap())?;
    let mut opts = fs::OpenOptions::new();
    opts.write(true).truncate(true).create(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        opts.mode(0o600);
    }
    let mut writer = std::io::BufWriter::new(opts.open(&tmp)?);
    serde_json::to_writer(&mut writer, data)?;
    writer.flush()?;
    writer.get_ref().sync_all()?;
    fs::rename(tmp, file)?;
    Ok(())
}

fn read_tour(dir: &Path) -> Vec<Landmark> {
    let fallback = vec![Landmark {
        id: "dock".into(),
        label: "Charger".into(),
        x: 0.5,
        y: 0.5,
        kind: "dock".into(),
        at_s: 0,
        links: vec![],
        note: String::new(),
    }];
    let Ok(bytes) = std::fs::read(dir.join("walkthrough.json")) else {
        return fallback;
    };
    let Ok(mut tour) = serde_json::from_slice::<Vec<Landmark>>(&bytes) else {
        tracing::warn!("Invalid walkthrough.json, using charger only");
        return fallback;
    };
    let mut seen = std::collections::HashSet::new();
    if tour.len() > 64
        || tour.iter().filter(|l| l.kind == "dock").count() != 1
        || !tour.iter().all(|l| {
            !l.id.is_empty()
                && l.id.len() <= 64
                && seen.insert(&l.id)
                && matches!(l.kind.as_str(), "dock" | "place" | "hazard")
                && (0.0..=1.0).contains(&l.x)
                && (0.0..=1.0).contains(&l.y)
                && l.label.len() <= 120
                && l.note.len() <= 500
                && l.links.len() <= 64
        })
    {
        tracing::warn!("Incomplete walkthrough, using charger only");
        return fallback;
    }
    tour.sort_by_key(|l| l.at_s);
    tour
}

impl Journal {
    pub(crate) fn open(dir: &Path, epoch: u32) -> Self {
        let file = path(dir, epoch);
        let loaded = match std::fs::read(&file) {
            Ok(bytes) => serde_json::from_slice::<Archive>(&bytes)
                .ok()
                .filter(|x| x.version == 1 && x.epoch == epoch),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Some(Archive::new(epoch)),
            Err(_) => None,
        };
        let storage_error = loaded.is_none().then(|| {
            "Could not read the saved journal. File preserved. Check server storage.".to_owned()
        });
        if storage_error.is_some() {
            tracing::error!(
                "Unable to load {}. Journal writes disabled.",
                file.display()
            )
        }
        let mut data = loaded.unwrap_or_else(|| Archive::new(epoch));
        let dirty = data.survey.interrupt(now_ms(), "restart");
        let live = Live {
            data,
            tracking: Tracking::default(),
            dirty,
            storage_error,
            write_error: None,
        };
        Self {
            dir: dir.to_owned(),
            tour: read_tour(dir),
            live: RwLock::new(live),
            io: Mutex::new(()),
            mission: Mutex::new(None),
            stop_count: AtomicU64::new(0),
            button_stopped: AtomicBool::new(false),
        }
    }

    async fn write(&self, data: Archive) -> Result<(), String> {
        let file = path(&self.dir, data.epoch);
        tokio::task::spawn_blocking(move || write_snapshot(&file, &data))
            .await
            .map_err(|_| "Journal writer interrupted".to_owned())?
            .map_err(|e| {
                tracing::error!(%e,"Could not write journal");
                "Journal could not be saved. Check disk space and permissions.".to_owned()
            })
    }
    pub(crate) async fn storage_error(&self) -> Option<String> {
        let live = self.live.read().await;
        live.storage_error.clone().or_else(|| live.write_error.clone())
    }

    pub(crate) async fn flush(&self) -> Result<(), String> {
        let _io = self.io.lock().await;
        self.flush_locked().await
    }

    async fn flush_locked(&self) -> Result<(), String> {
        let snapshot = {
            let mut live = self.live.write().await;
            if !live.dirty {
                return Ok(());
            }
            if let Some(e) = &live.storage_error {
                return Err(e.clone());
            }
            live.dirty = false;
            live.data.clone()
        };
        let result = self.write(snapshot).await;
        let mut live = self.live.write().await;
        live.dirty |= result.is_err();
        live.write_error = result.as_ref().err().cloned();
        result
    }

    async fn edit<F>(&self, epoch: u32, f: F) -> Result<Value, String>
    where
        F: FnOnce(&mut Catalog) -> Result<Value, String>,
    {
        let _io = self.io.lock().await;
        if self.mission.lock().await.is_some() {
            return Err("Finish or stop the active route before editing.".into());
        }
        let mut updated = {
            let live = self.live.read().await;
            live.check(epoch)?;
            live.data.clone()
        };
        let out = f(&mut updated.catalog)?;
        let catalog = updated.catalog.clone();
        if let Err(e) = self.write(updated).await {
            let mut live = self.live.write().await;
            live.write_error = Some(e.clone());
            live.dirty = true;
            return Err(e);
        }
        let mut live = self.live.write().await;
        live.write_error = None;
        live.data.catalog = catalog;
        Ok(out)
    }

    // Gate occupancy and visual projection with the same position confidence
    // as the trail. A new time gap must be caught before the first bad ray.
    pub(crate) async fn survey_epoch(&self, t: &TelemetryFrame) -> Option<u32> {
        let live = self.live.read().await;
        let tr = &live.tracking;
        (tr.anchored
            && tr.last.is_some()
            && tr.interruption(t).is_none()
            && SpatialMap::survey_packet(t))
            .then_some(live.data.epoch)
    }

    pub(crate) async fn finish_survey(&self) {
        let mut live = self.live.write().await;
        live.tracking.scanner.close();
        if live.data.survey.end_sampling(now_ms(), "docking_turn") {
            live.dirty = true;
        }
    }

    pub(crate) async fn observe(
        &self,
        epoch: u32,
        pose: Pose2D,
        t: &TelemetryFrame,
        before_snap: Option<(Pose2D, Pose2D)>,
    ) {
        let mut live = self.live.write().await;
        if live.data.epoch != epoch {
            return;
        }
        let Live {
            data,
            tracking,
            dirty,
            ..
        } = &mut *live;
        let at = Instant::now();
        if tracking.last.is_some_and(|(_, seq, time)| time == t.timestamp_ms && seq == t.seq) {
            return;
        }
        if let Some(reason) = tracking.interruption(t) {
            *dirty |= data.survey.interrupt(now_ms(), reason);
            *tracking = Tracking::default();
        }
        let p = Point::from(pose);
        if matches!(
            t.safety_trip,
            SafetyTrip::PickedUp | SafetyTrip::LinkTimeout
        ) || !p.valid() || !(-std::f32::consts::PI..=std::f32::consts::PI).contains(&pose.yaw_rad)
        {
            tracking.anchored = false;
            tracking.powered_since = None;
            tracking.last_snag = None;
        } else if t.on_charger && t.charger_volts > 4.0 {
            if tracking.powered_since.get_or_insert(at).elapsed() >= Duration::from_secs(2) {
                tracking.anchored = true;
                tracking.last_snag = None;
            }
        } else {
            tracking.powered_since = None;
        }
        let wheels = [t.encoders[0].pos, t.encoders[1].pos];
        let still = tracking.last_wheels.is_some_and(|prev| {
            prev.iter()
                .zip(wheels)
                .all(|(p, c)| c.wrapping_sub(*p).unsigned_abs() <= 2)
        });
        tracking.last_wheels = Some(wheels);
        if !still
            || tracking.last_pose.distance(p) > 1.0
            || t.imu.gyro_dps.iter().any(|v| v.abs() > 6.0)
        {
            tracking.stable_since = None;
        } else {
            tracking.stable_since.get_or_insert(at);
        }
        tracking.last_pose = p;
        tracking.last = Some((at, t.seq, t.timestamp_ms));
        tracking.packet = Some(t.clone());
        let now = now_ms();
        *dirty |= tracking
            .sampler
            .measure(&mut data.history, now, p, t, tracking.anchored);
        let settled = tracking
            .powered_since
            .is_some_and(|p| p.elapsed() >= Duration::from_secs(2));
        *dirty |= tracking.arrival.observe(
            &mut data.survey, now, t, before_snap, tracking.anchored, settled,
        );
        *dirty |=
            tracking
                .scanner
                .sample(&mut data.survey, now, pose, t, tracking.anchored, settled);
        if t.safety_trip == SafetyTrip::Stall {
            tracking.anchored = false;
            tracking.powered_since = None;
        }
    }
    pub(crate) async fn event(&self, kind: &str, detail: &str) {
        let mut live = self.live.write().await;
        let mut p = live.tracking.last_pose;
        let mut located = live.tracking.anchored;
        if kind == "blocked" && !located {
            // A pullout denied almost immediately at the snag can share the
            // last trusted incident position. Do not pin a later retry there.
            if let Some((at, snag)) = live.tracking.last_snag.take() {
                if at.elapsed() < Duration::from_secs(3) && p.distance(snag) < 55. {
                    p = snag;
                    located = true;
                }
            }
        }
        live.data.history.record(now_ms(), p, located, kind, detail);
        if matches!(kind, "rail_contact" | "tread_slowdown" | "dock_interrupted"
            | "schedule_interrupted" | "dock_failed" | "departure_failed" | "navigation_failed")
        {
            live.tracking.scanner.close();
            live.data.survey.interrupt(now_ms(), kind);
        }
        if matches!(kind, "rail_contact" | "tread_slowdown") {
            live.tracking.last_snag = located.then(|| (Instant::now(), p));
            // A spinning tread can paint metres of impossible motion through
            // furniture or the charger. Require power before trusting floor coordinates again.
            live.tracking.anchored = false;
            live.tracking.powered_since = None;
        }
        live.dirty = true;
    }
}

impl Live {
    fn check(&self, epoch: u32) -> Result<(), String> {
        if self.data.epoch != epoch {
            return Err("The map origin changed. Refresh the map.".into());
        }
        if let Some(e) = &self.storage_error {
            return Err(e.clone());
        }
        Ok(())
    }
}

impl BrainState {
    pub async fn flush_journal(&self) {
        if let Err(e) = self.journal.flush().await {
            tracing::warn!(%e,"Map journal not saved")
        }
    }
    pub async fn run_journal(self: Arc<Self>) {
        loop {
            tokio::time::sleep(Duration::from_secs(20)).await;
            self.flush_journal().await;
        }
    }
}

impl Journal {
    fn hazards(&self, catalog: &Catalog) -> Vec<Point> {
        self.tour
            .iter()
            .filter(|l| l.kind == "hazard")
            .filter_map(|l| catalog.anchors.get(&l.id).copied())
            .collect()
    }
}

impl Catalog {
    fn saved(&self, id: u32, revision: u32) -> Result<&Route, String> {
        self.routes
            .iter()
            .find(|r| r.id == id && r.revision == revision)
            .ok_or_else(|| "This route changed. Reload and review the saved path.".to_owned())
    }
}

impl BrainState {
    pub(crate) async fn reset_map_and_journal(&self) -> Result<(), String> {
        let journal = &self.journal;
        let _io = journal.io.lock().await;
        self.stop_active_route("Map reset").await;
        journal.flush_locked().await?;
        self.nav_waypoints.write().await.clear();
        {
            let mut map = self.map.write().await;
            let mut live = journal.live.write().await;
            let mut next = SpatialMap::default();
            while next.epoch == map.epoch || path(&journal.dir, next.epoch).exists() {
                next.epoch = (next.epoch % 2_000_000_000) + 1;
            }
            *live = Live {
                data: Archive::new(next.epoch),
                tracking: Tracking::default(),
                dirty: false,
                storage_error: None,
                write_error: None,
            };
            *map = next;
        }
        self.save_map().await;
        Ok(())
    }
}
