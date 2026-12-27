//! Ordered, surveyed segments. No exploration or A* shortcut when a leg fails.
//! "Return home" retraces the outbound polyline to a clear approach and then
//! hands off to the existing visual docking controller.
use super::*;
use crate::map::{dist_point_to_segment, normalize_angle, CELL_MM, GRID_W};

const APRON: f32 = 210.;
const TOLERANCE: f32 = 22.;
const CLEARANCE: f32 = 57.;
const MAX_MM: f32 = 12_000.;
const MAX_LEG_MM: f32 = 2_000.;
const MAX_CROSS_TRACK: f32 = 48.;

pub(super) fn validate_points(points: &[Point]) -> Result<(), String> {
    if !(1..=32).contains(&points.len()) {
        return Err("Choose 1 to 32 waypoints.".into());
    }
    for (i, &p) in points.iter().enumerate() {
        if !p.valid() {
            return Err(format!("Waypoint {} is outside the map.", i + 1));
        }
        if i > 0 && points[i - 1].distance(p) < 50. {
            return Err(format!(
                "Space waypoints {} and {} at least 50 mm apart.",
                i,
                i + 1
            ));
        }
    }
    Ok(())
}

fn clear(map: &SpatialMap, p: Point, apron: bool, hazards: &[Point]) -> Result<(), String> {
    let home = Point::from(map.charger_pose);
    if !p.valid() {
        return Err("outside the map".into());
    }
    if !apron && p.distance(home) < 150. {
        return Err("the charger apron is reserved for straight departures and docking".into());
    }
    // The nearest sample is at most 6 mm along the segment. Inflate by
    // that amount, then test the disk against every candidate cell square.
    // Angular perimeter samples alone can miss the corner of a blocked cell.
    let r = CLEARANCE + 6.;
    if hazards.iter().any(|&h| p.distance(h) < 350. + 6.) {
        return Err("near a pinned hazard".into());
    }
    if map
        .hazards
        .iter()
        .any(|h| (p.x_mm - h.x_mm).hypot(p.y_mm - h.y_mm) <= h.radius_mm + r)
        || map.keepout_lines.iter().any(|l| {
            dist_point_to_segment(p.x_mm, p.y_mm, l.x1_mm, l.y1_mm, l.x2_mm, l.y2_mm)
                <= l.margin_mm + r
        })
    {
        return Err("inside a hazard or no-go buffer".into());
    }
    let lo = SpatialMap::world_to_cell(p.x_mm - r, p.y_mm - r);
    let hi = SpatialMap::world_to_cell(p.x_mm + r, p.y_mm + r);
    let (Some((ix, iy)), Some((jx, jy))) = (lo, hi) else {
        return Err("footprint leaves the map".into());
    };
    let (sy, cyaw) = map.charger_pose.yaw_rad.sin_cos();
    let half = CELL_MM / 2.;
    for cy in iy..=jy {
        for cx in ix..=jx {
            let (x, y) = SpatialMap::cell_to_world(cx, cy);
            let dx = ((x - p.x_mm).abs() - half).max(0.);
            let dy = ((y - p.y_mm).abs() - half).max(0.);
            if dx * dx + dy * dy > r * r {
                continue;
            }
            // Only the part entirely behind the dock is occupied by its backplate.
            if apron
                && (x - home.x_mm) * cyaw + (y - home.y_mm) * sy + half * (cyaw.abs() + sy.abs())
                    < -5.
            {
                continue;
            }
            match map.grid.get(cy * GRID_W + cx) {
                Some(&v) if v < -5 => {}
                Some(&v) if v > 20 => return Err(format!("occupied near ({x:.0}, {y:.0}) mm")),
                _ => {
                    return Err(format!(
                        "insufficient free-floor evidence near ({x:.0}, {y:.0}) mm"
                    ))
                }
            }
        }
    }
    Ok(())
}

fn check_segment(
    map: &SpatialMap,
    a: Point,
    b: Point,
    apron: bool,
    hazards: &[Point],
) -> Result<(), String> {
    let length = a.distance(b);
    if !length.is_finite() || length > MAX_LEG_MM {
        return Err("leg exceeds 2 m. Add an intermediate point".into());
    }
    let n = ((length / 12.).ceil() as usize).max(1);
    for k in 0..=n {
        let t = k as f32 / n as f32;
        clear(
            map,
            Point {
                x_mm: a.x_mm + (b.x_mm - a.x_mm) * t,
                y_mm: a.y_mm + (b.y_mm - a.y_mm) * t,
            },
            apron,
            hazards,
        )?;
    }
    Ok(())
}

#[derive(Debug)]
pub(super) struct Plan {
    pub path: Vec<Point>,
    pub length_mm: f32,
    docked_start: bool,
    outbound: usize,
    returning: bool,
}

impl Plan {
    pub fn build(
        map: &SpatialMap,
        docked: bool,
        points: &[Point],
        returning: bool,
        hazards: &[Point],
    ) -> Result<Self, String> {
        validate_points(points)?;
        let start = Point::from(map.pose);
        if !start.valid() || !map.pose.yaw_rad.is_finite() {
            return Err("Position unknown.".into());
        }
        let (x_mm, y_mm) = map.pre_dock_staging_mm(APRON);
        let stage = Point { x_mm, y_mm };
        let mut path = vec![start];
        if docked {
            if map.distance_to_charger_mm() > 24.
                || normalize_angle(map.pose.yaw_rad - map.charger_pose.yaw_rad).abs() > 0.1
            {
                return Err("Waiting for a stable dock position.".into());
            }
            path.push(stage);
        }
        for (i, &p) in points.iter().enumerate() {
            if p.distance(*path.last().unwrap()) < 45. {
                if docked && i == 0 && p.distance(stage) <= TOLERANCE {
                    continue;
                }
                return Err(format!(
                    "Waypoint {} is too close to the start or exit point.",
                    i + 1
                ));
            }
            path.push(p);
        }
        let outbound = path.len() - 1;
        if returning {
            let first = usize::from(docked);
            for i in (first..outbound).rev() {
                path.push(path[i])
            }
            if path.last().unwrap().distance(stage) > TOLERANCE {
                path.push(stage)
            }
        }
        let mut length_mm = 0.;
        for (i, ab) in path.windows(2).enumerate() {
            length_mm += ab[0].distance(ab[1]);
            if length_mm > MAX_MM {
                return Err("Planned route exceeds 12 m including the return.".into());
            }
            check_segment(map, ab[0], ab[1], docked && i == 0, hazards)
                .map_err(|why| format!("Leg {} blocked — {why}.", i + 1))?;
        }
        Ok(Self {
            path,
            length_mm,
            docked_start: docked,
            outbound,
            returning,
        })
    }
}

pub(crate) struct Mission {
    pub(super) route: Route,
    plan: Plan,
    hazards: Vec<Point>,
    next: usize,
    started: Instant,
    progress: Instant,
    last_tick: Instant,
    closest: f32,
    angle: f32,
    last_pose: Pose2D,
    last_turn: Option<Instant>,
    last_packet: Option<(u32, u64)>,
    pub(super) docking: bool,
}

#[derive(Debug, PartialEq)]
enum Action {
    Wheels(f32, f32),
    Brake,
    Complete,
    Dock,
}
impl Mission {
    pub(super) fn new(
        route: Route,
        plan: Plan,
        hazards: Vec<Point>,
        pose: Pose2D,
        now: Instant,
    ) -> Self {
        Self {
            route,
            plan,
            hazards,
            next: 1,
            started: now,
            progress: now,
            last_tick: now,
            closest: f32::INFINITY,
            angle: f32::INFINITY,
            last_pose: pose,
            last_turn: None,
            last_packet: None,
            docking: false,
        }
    }
    pub(super) fn status(&self) -> Value {
        let phase = if self.docking {
            "docking"
        } else if self.next > self.plan.outbound {
            "returning"
        } else if self.next == 1 && self.plan.docked_start {
            "departing"
        } else {
            "following"
        };
        json!({"id":self.route.id,"name":self.route.name,"phase":phase,
            "path":self.plan.path,"index":self.next.saturating_sub(1).min(self.plan.path.len()-2),"total":self.plan.path.len()-1})
    }
}

fn check_safety(t: &TelemetryFrame, launch: bool) -> Result<(), String> {
    if t.safety_trip != SafetyTrip::None
        || t.cliff_mask != 0
        || t.cliff_gray_mask != 0
        || t.cliffs.iter().any(|&v| v == 0)
        || t.button_pressed
    {
        return Err("Safety stop, button or uncertain floor sensor.".into());
    }
    if t.battery_flags & 0x807c != 0
        || t.body_temp_c >= 55
        || !t.battery_volts.is_finite()
        || t.battery_volts < if launch { 3.92 } else { 3.78 }
        || (t.on_charger && (t.battery_flags & 7 != 3 || t.charger_volts <= 4.0))
    {
        return Err(
            "Battery or temperature check failed. When docked, wait for active charging.".into(),
        );
    }
    let [gx, gy, gz] = t.imu.accel_g;
    if !(0.65..=1.4).contains(&gx.hypot(gy).hypot(gz))
        || gx > -0.60
        || gy.abs() > 0.3
        || !t.imu.gyro_dps.iter().all(|v| v.is_finite())
    {
        return Err("Position or tilt is unstable.".into());
    }
    if t.prox.filtered_range_mm().is_some_and(|r| r < 120) {
        return Err("An obstacle is within 120 mm.".into());
    }
    Ok(())
}

impl Mission {
    fn step(
        &mut self,
        now: Instant,
        map: &SpatialMap,
        t: &TelemetryFrame,
    ) -> Result<Action, String> {
        check_safety(t, false)?;
        let dt = now.duration_since(self.last_tick);
        if dt > Duration::from_millis(450) {
            return Err("Drive loop delayed.".into());
        }
        if now.duration_since(self.started) > Duration::from_secs(240) {
            return Err("Route time limit reached.".into());
        }
        let pose = map.pose;
        let p = Point::from(pose);
        if !p.valid()
            || !pose.yaw_rad.is_finite()
            || p.distance(self.last_pose.into()) > dt.as_secs_f32() * 260. + 12.
            || normalize_angle(pose.yaw_rad - self.last_pose.yaw_rad).abs()
                > dt.as_secs_f32() * 4.0 + 0.13
        {
            return Err("Position changed unexpectedly.".into());
        }
        if self.last_packet == Some((t.seq, t.timestamp_ms)) {
            return Ok(Action::Brake);
        }
        self.last_tick = now;
        self.last_pose = pose;
        self.last_packet = Some((t.seq, t.timestamp_ms));
        let a = self.plan.path[self.next - 1];
        let b = self.plan.path[self.next];
        let apron = self.plan.docked_start && self.next == 1;
        if t.on_charger
            && (!apron || now.duration_since(self.started) > Duration::from_millis(1300))
        {
            return Err("Unexpected charger contact or failed departure.".into());
        }
        if !t.on_charger && t.charger_volts > 1.0 {
            return Ok(Action::Brake);
        }
        let length = a.distance(b);
        let (dx, dy) = (b.x_mm - a.x_mm, b.y_mm - a.y_mm);
        let along = ((p.x_mm - a.x_mm) * dx + (p.y_mm - a.y_mm) * dy) / length;
        let cross = ((p.x_mm - a.x_mm) * dy - (p.y_mm - a.y_mm) * dx).abs() / length;
        if cross > MAX_CROSS_TRACK || along < -45. || along > length + TOLERANCE {
            return Err("Outside the planned corridor.".into());
        }
        // Check the remaining leg from the actual position on every command.
        check_segment(map, p, b, apron, &self.hazards)?;
        let d = p.distance(b);
        let err = normalize_angle((b.y_mm - p.y_mm).atan2(b.x_mm - p.x_mm) - pose.yaw_rad);
        if d <= TOLERANCE {
            if t.on_charger {
                return Err("Position inconsistent with charger power.".into());
            }
            self.next += 1;
            self.closest = f32::INFINITY;
            self.angle = f32::INFINITY;
            self.progress = now;
            self.last_turn = Some(now);
            if self.next >= self.plan.path.len() {
                return Ok(if self.plan.returning {
                    Action::Dock
                } else {
                    Action::Complete
                });
            }
            return Ok(Action::Brake);
        }
        if d < self.closest - 4.0 || err.abs() < self.angle - 0.05 {
            self.closest = self.closest.min(d);
            self.angle = self.angle.min(err.abs());
            self.progress = now;
        } else if now.duration_since(self.progress) > Duration::from_millis(1700) {
            return Err("Blocked. No progress toward the next waypoint.".into());
        }
        // The back wheels must clear the charger before any pivot.
        if apron && map.distance_to_charger_mm() < 155. {
            let yaw = normalize_angle(map.charger_pose.yaw_rad - pose.yaw_rad);
            if yaw.abs() > 0.20 || cross > 26. {
                return Err("Departure veered off the charger line.".into());
            }
            let corr = (yaw * 0.35).clamp(-0.045, 0.045);
            return Ok(Action::Wheels(0.43 - corr, 0.43 + corr));
        }
        if self
            .last_turn
            .is_some_and(|t| now.duration_since(t) < Duration::from_millis(185))
        {
            return Ok(Action::Brake);
        }
        if err.abs() > 0.2 {
            self.last_turn = Some(now);
            let speed = err.signum() * if err.abs() > 0.55 { 0.4 } else { 0.33 };
            return Ok(Action::Wheels(-speed, speed));
        }
        let speed = if d < 70. { 0.34 } else { 0.41 };
        let corr = (err * 0.43).clamp(-0.075, 0.075);
        Ok(Action::Wheels(speed - corr, speed + corr))
    }
}

impl BrainState {
    pub(super) async fn route_input(&self, launch: bool) -> Result<TelemetryFrame, String> {
        if !self.body_connected().await || !self.robot.read().await.connected {
            return Err("Body disconnected.".into());
        }
        if self.cfg.read().await.is_quiet_hours_now() {
            return Err("Quiet hours are active.".into());
        }
        let live = self.journal.live.read().await;
        let track = &live.tracking;
        if !track.anchored {
            return Err("Re-establish the map origin with two seconds on the charger.".into());
        }
        // Read the packet and monotonic receive time from one publication.
        // The regular status snapshot may be one frame behind this writer.
        let t = track.packet.clone().ok_or("No recent telemetry.")?;
        if !track.last.is_some_and(|(at, seq, stamp)| {
            at.elapsed() < Duration::from_millis(350) && t.timestamp_ms == stamp && t.seq == seq
        }) {
            return Err("Telemetry is stale. Check the body link.".into());
        }
        if launch
            && !track
                .stable_since
                .is_some_and(|at| at.elapsed() > Duration::from_millis(650))
        {
            return Err("Wait for Vector to be still.".into());
        }
        drop(live);
        let camera_ok = {
            let frame = self.latest_jpeg.read().await;
            !frame.1.is_empty() && frame.2.elapsed() < Duration::from_millis(850)
        };
        if !camera_ok {
            return Err("Camera offline or delayed.".into());
        }
        let vis = self.vision.read().await;
        if vis.frame_seq == 0
            || now_ms()
                .checked_sub(vis.frame_ms)
                .is_none_or(|age| age > 850)
        {
            return Err("Waiting for a recent decoded camera frame.".into());
        }
        if vis.visual_slip || vis.center_floor_blocked_mm.is_some_and(|r| r < 120.0) {
            return Err("Vision reports slip or an obstacle.".into());
        }
        check_safety(&t, launch)?;
        Ok(t)
    }

    /// Advisory only. Every launch rechecks under the same lock as Stop.
    pub(crate) async fn launch_blocker(&self) -> Option<String> {
        if self.cfg.read().await.is_quiet_hours_now() {
            return Some("Quiet hours are active.".into());
        }
        if self.journal.mission.lock().await.is_some()
            || !matches!(
                *self.mode.read().await,
                AutonomyMode::Idle | AutonomyMode::Charging
            )
        {
            return Some("Another activity is running.".into());
        }
        self.route_input(true).await.err()
    }

    /// The original point planner still uses A*. It must never preempt a
    /// return, a saved route, or a manual stop queued during planning.
    pub(crate) async fn start_goto(&self, body: &Value) -> Result<Value, String> {
        let ticket = self.journal.stop_count.load(Ordering::SeqCst);
        let _io = self.journal.io.lock().await;
        let guard = self.journal.mission.lock().await;
        if guard.is_some()
            || !matches!(
                *self.mode.read().await,
                AutonomyMode::Idle | AutonomyMode::Charging
            )
        {
            return Err("Stop the current activity before using Go To.".into());
        }
        let (label, x, y, epoch) = {
            let map = self.map.read().await;
            if body
                .get("epoch")
                .is_some_and(|e| e.as_u64() != Some(map.epoch as u64))
            {
                return Err("The map origin changed. Refresh the map.".into());
            }
            let (label, x, y) = if let Some(place) = body.get("place") {
                let name = place
                    .as_str()
                    .map(str::trim)
                    .filter(|n| !n.is_empty())
                    .ok_or("Enter a place name.")?;
                if body.get("x_mm").is_some() || body.get("y_mm").is_some() {
                    return Err("Choose a place or coordinates.".into());
                }
                map.lookup_place(name).ok_or("Unknown place.")?
            } else {
                let coord = |k: &str| body[k].as_f64().ok_or("Supply numeric x_mm and y_mm.");
                (
                    "point".to_owned(),
                    coord("x_mm")? as f32,
                    coord("y_mm")? as f32,
                )
            };
            if SpatialMap::world_to_cell(x, y).is_none() {
                return Err("Target outside the map.".into());
            }
            (label, x, y, map.epoch)
        };
        let hazards = {
            let live = self.journal.live.read().await;
            live.check(epoch)?;
            self.journal.hazards(&live.data.catalog)
        };
        self.route_input(true).await?;
        let path = {
            let map = self.map.read().await;
            let path = map
                .try_plan_path_mm(x, y)
                .filter(|p| !p.is_empty())
                .ok_or("No path to that target.")?;
            // A* can relax costs near a goal. Even the last segment must
            // respect pinned hazards and the footprint at keep-out lines.
            let mut prev = (map.pose.x_mm, map.pose.y_mm);
            for &(gx, gy) in &path {
                let distance = |hx, hy| dist_point_to_segment(hx, hy, prev.0, prev.1, gx, gy);
                if hazards.iter().any(|h| distance(h.x_mm, h.y_mm) < 350.)
                    || map
                        .hazards
                        .iter()
                        .any(|h| distance(h.x_mm, h.y_mm) <= h.radius_mm + CLEARANCE)
                {
                    return Err("Path too close to a hazard.".into());
                }
                let n = (((gx - prev.0).hypot(gy - prev.1) / 12.).ceil() as u32).max(1);
                for i in 0..=n {
                    let f = i as f32 / n as f32;
                    let px = prev.0 + (gx - prev.0) * f;
                    let py = prev.1 + (gy - prev.1) * f;
                    if map.keepout_lines.iter().any(|l| {
                        dist_point_to_segment(px, py, l.x1_mm, l.y1_mm, l.x2_mm, l.y2_mm)
                            <= l.margin_mm + CLEARANCE + 6.
                    }) {
                        return Err("Path too close to a no-go wall.".into());
                    }
                }
                prev = (gx, gy);
            }
            path
        };
        let len = path.len();
        let mut waypoints = self.nav_waypoints.write().await;
        if self.journal.stop_count.load(Ordering::SeqCst) != ticket {
            return Err("Go To cancelled.".into());
        }
        *waypoints = path.into();
        drop(waypoints);
        self.set_mode_locked(AutonomyMode::Navigating).await;
        drop(guard);
        self.log(
            "nav",
            format!("Goto {label} ({x:.0}, {y:.0}) mm ({len} waypoints)"),
        )
        .await;
        Ok(json!({"ok":true, "waypoints":len, "label":label}))
    }

    pub(super) async fn start_saved(
        &self,
        epoch: u32,
        id: u32,
        revision: u32,
    ) -> Result<Value, String> {
        let ticket = self.journal.stop_count.load(Ordering::SeqCst);
        let _io = self.journal.io.lock().await;
        let mut guard = self.journal.mission.lock().await;
        if guard.is_some()
            || !matches!(
                *self.mode.read().await,
                AutonomyMode::Idle | AutonomyMode::Charging
            )
        {
            return Err("Stop the current activity before starting a route.".into());
        }
        let (route, hazards) = {
            let live = self.journal.live.read().await;
            live.check(epoch)?;
            (
                live.data.catalog.saved(id, revision)?.clone(),
                self.journal.hazards(&live.data.catalog),
            )
        };
        let t = self.route_input(true).await?;
        let (plan, pose) = {
            let map = self.map.read().await;
            if map.epoch != epoch {
                return Err("Map origin changed.".into());
            }
            (
                Plan::build(
                    &map,
                    t.on_charger,
                    &route.points,
                    route.return_home,
                    &hazards,
                )?,
                map.pose,
            )
        };
        if self.journal.stop_count.load(Ordering::SeqCst) != ticket {
            return Err("Route start cancelled.".into());
        }
        self.nav_waypoints.write().await.clear();
        *guard = Some(Mission::new(route, plan, hazards, pose, Instant::now()));
        self.set_mode_locked(AutonomyMode::FollowingRoute).await;
        self.journal
            .event("route_started", &format!("Started route {id}"))
            .await;
        Ok(json!({"ok":true}))
    }

    /// Called by the autonomy loop. The lock is shared with stop, mode changes
    /// and manual commands, so an old tick cannot re-arm the wheels after stop.
    pub(crate) async fn tick_route(&self) {
        let mut guard = self.journal.mission.lock().await;
        if *self.mode.read().await != AutonomyMode::FollowingRoute {
            return;
        }
        let Some(m) = guard.as_mut() else {
            self.send_body_cmd(BodyCommand::EmergencyStop).await;
            self.set_mode_locked(AutonomyMode::Idle).await;
            return;
        };
        let before = m.next;
        let mut result = match self.route_input(false).await {
            Ok(t) => m.step(Instant::now(), &*self.map.read().await, &t),
            Err(e) => Err(e),
        };
        let (left, right) = match &result {
            Ok(Action::Wheels(l, r)) => (*l, *r),
            _ => (0., 0.),
        };
        if !self
            .send_body_cmd(BodyCommand::SetMotors {
                left,
                right,
                lift: 0.,
                head: 0.,
                ttl_ms: 165,
            })
            .await
        {
            result = Err("Motor command not delivered.".into());
        }
        if m.next != before {
            self.journal
                .event("waypoint", &format!("Reached waypoint {before}"))
                .await;
        }
        match result {
            Ok(Action::Complete) => {
                self.journal
                    .event("route_complete", "Reached destination")
                    .await;
                *guard = None;
                self.set_mode_locked(AutonomyMode::Idle).await;
            }
            Ok(Action::Dock) => {
                m.docking = true;
                m.last_tick = Instant::now();
                self.journal
                    .event(
                        "route_return",
                        "At charger approach. Starting visual docking.",
                    )
                    .await;
                self.set_mode_locked(AutonomyMode::VisualDocking).await;
            }
            Err(reason) => {
                let kind = if reason.starts_with("Blocked.") {
                    "blocked"
                } else {
                    "route_stopped"
                };
                self.send_body_cmd(BodyCommand::EmergencyStop).await;
                *guard = None;
                self.set_mode_locked(AutonomyMode::Idle).await;
                self.journal.event(kind, &reason).await;
                self.log("route", reason).await;
            }
            _ => {}
        }
    }

    pub(crate) async fn check_route_docking(&self) -> bool {
        let mut guard = self.journal.mission.lock().await;
        let Some(m) = guard.as_mut() else { return true };
        if !m.docking {
            return false;
        }
        let blocked = m.last_tick.elapsed() > Duration::from_millis(500)
            || m.started.elapsed() > Duration::from_secs(360)
            || self.cfg.read().await.is_quiet_hours_now()
            || self.latest_jpeg.read().await.2.elapsed() > Duration::from_millis(850)
            || now_ms()
                .checked_sub(self.vision.read().await.frame_ms)
                .is_none_or(|age| age > 850)
            || !self
                .journal
                .live
                .read()
                .await
                .tracking
                .last
                .is_some_and(|(r, _, _)| r.elapsed() < Duration::from_millis(350));
        if blocked {
            self.abort_locked(
                &mut guard,
                "Route docking interrupted by link, time or quiet hours",
            )
            .await;
            return false;
        }
        m.last_tick = Instant::now();
        true
    }

    pub(crate) async fn cancel_route_locked(
        &self,
        guard: &mut Option<Mission>,
        mode: AutonomyMode,
    ) {
        if let Some(m) = guard.take() {
            if m.docking && mode == AutonomyMode::Charging {
                self.journal
                    .event("route_complete", "Visual docking confirmed power")
                    .await;
            } else {
                self.send_body_cmd(BodyCommand::EmergencyStop).await;
                self.journal
                    .event("route_stopped", "Control mode changed")
                    .await;
            }
        }
    }

    async fn abort_locked(&self, guard: &mut Option<Mission>, reason: &str) {
        if guard.take().is_some() {
            self.send_body_cmd(BodyCommand::EmergencyStop).await;
            self.set_mode_locked(AutonomyMode::Idle).await;
            self.journal.event("route_stopped", reason).await;
        }
    }
    pub(crate) async fn stop_active_route(&self, reason: &str) {
        self.journal.stop_count.fetch_add(1, Ordering::SeqCst);
        let mut guard = self.journal.mission.lock().await;
        self.abort_locked(&mut guard, reason).await;
    }
    pub(crate) async fn manual_command(&self, cmd: BodyCommand) -> bool {
        if !matches!(
            cmd,
            BodyCommand::SetMotors { .. } | BodyCommand::EmergencyStop
        ) {
            return self.send_body_cmd(cmd).await;
        }
        self.journal.stop_count.fetch_add(1, Ordering::SeqCst);
        let mut guard = self.journal.mission.lock().await;
        self.abort_locked(&mut guard, "Manual override").await;
        // A wheel override must also end autonomous control when there
        // is no explicit route. Do not let the next tick re-arm motion.
        let mode = *self.mode.read().await;
        if matches!(mode, AutonomyMode::CuriousRoam | AutonomyMode::ReturningHome
            | AutonomyMode::VisualDocking | AutonomyMode::Navigating | AutonomyMode::Scan360)
        {
            self.nav_waypoints.write().await.clear();
            self.set_mode_locked(AutonomyMode::Idle).await;
        }
        self.send_body_cmd(cmd).await
    }
    pub(crate) async fn route_button(&self, released: bool) -> bool {
        let mut guard = self.journal.mission.lock().await;
        let active = guard.is_some();
        if active {
            self.journal.stop_count.fetch_add(1, Ordering::SeqCst);
            self.journal.button_stopped.store(true, Ordering::Release);
            self.abort_locked(&mut guard, "Stopped by back button")
                .await;
        }
        if released {
            self.journal.button_stopped.swap(false, Ordering::AcqRel)
        } else {
            active
        }
    }
    pub(crate) async fn reset_route_link(&self) {
        self.journal.button_stopped.store(false, Ordering::Release);
        self.stop_active_route("Body link changed").await;
        let mut live = self.journal.live.write().await;
        live.tracking = Tracking::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn mission(home: bool) -> (SpatialMap, TelemetryFrame, Mission, Instant) {
        let mut map = SpatialMap::default();
        map.grid.fill(-100);
        let mut t = TelemetryFrame {
            cliffs: [500; 4],
            battery_volts: 4.,
            ..Default::default()
        };
        t.imu.accel_g = [-1., 0., 0.];
        let route = Route {
            id: 1,
            revision: 1,
            name: "Test".into(),
            points: vec![Point {
                x_mm: 410.,
                y_mm: 0.,
            }],
            return_home: home,
        };
        let plan = Plan::build(&map, true, &route.points, home, &[]).unwrap();
        let now = Instant::now();
        let m = Mission::new(route, plan, vec![], map.pose, now);
        (map, t, m, now)
    }

    #[test]
    fn mission_reaches_destination_or_turns_back_then_hands_off() {
        for home in [false, true] {
            let (mut map, mut t, mut m, start) = mission(home);
            let mut end = None;
            for i in 1..180 {
                let now = start + Duration::from_millis(i * 100);
                t.seq += 1;
                t.timestamp_ms = i * 100;
                let act = m.step(now, &map, &t).unwrap();
                match act {
                    Action::Wheels(l, r) if l > 0. && r > 0. => {
                        map.pose.x_mm += map.pose.yaw_rad.cos() * 12.;
                        map.pose.y_mm += map.pose.yaw_rad.sin() * 12.;
                    }
                    Action::Wheels(l, r) => {
                        assert!(map.distance_to_charger_mm() >= 155. && home && l * r < 0.);
                        map.pose.yaw_rad = normalize_angle(map.pose.yaw_rad + r.signum() * 0.20);
                    }
                    Action::Brake => {}
                    _ => {
                        end = Some(act);
                        break;
                    }
                }
            }
            assert_eq!(
                end,
                Some(if home { Action::Dock } else { Action::Complete })
            );
        }
    }

    #[test]
    fn failure_to_move_and_new_obstacles_stop_instead_of_shortcutting() {
        for i in 0..13 {
            let (mut map, mut t, mut m, now) = mission(true);
            assert!(matches!(m.step(now, &map, &t), Ok(Action::Wheels(..))));
            t.seq += 1;
            let mut step = 100;
            match i {
                0 => t.cliff_mask = 4,
                1 => t.cliff_gray_mask = 1,
                2 => t.battery_flags = 0x20,
                3 => t.body_temp_c = 60,
                4 => t.safety_trip = SafetyTrip::PickedUp,
                5 => t.safety_trip = SafetyTrip::Stall,
                6 => t.button_pressed = true,
                7 => {
                    t.prox.raw_range_mm = 96;
                    t.prox.signal_rate_mcps = 6000;
                }
                8 => map.grid.fill(0),
                9 => map.pose.x_mm = 180.,
                10 => step = 500,
                11 => map.pose.yaw_rad = 0.23,
                _ => {
                    for j in 1..18 {
                        t.seq += 1;
                        assert!(m
                            .step(now + Duration::from_millis(j * 100), &map, &t)
                            .is_ok());
                    }
                    step = 1800;
                    t.seq += 1;
                }
            }
            assert!(
                m.step(now + Duration::from_millis(step), &map, &t).is_err(),
                "case {i}"
            );
        }
    }
}
