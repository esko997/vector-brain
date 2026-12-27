//! 2D physical rooms, furniture legs, stair cliffs, and physically modeled Vector charger dock.

#[derive(Debug, Clone)]
pub struct RectObstacle {
    pub x0: f32,
    pub y0: f32,
    pub x1: f32,
    pub y1: f32,
    pub color: [u8; 3],
    pub label: &'static str,
}

impl RectObstacle {
    pub fn new(x0: f32, y0: f32, x1: f32, y1: f32, color: [u8; 3], label: &'static str) -> Self {
        Self {
            x0: x0.min(x1),
            y0: y0.min(y1),
            x1: x0.max(x1),
            y1: y0.max(y1),
            color,
            label,
        }
    }

    pub fn contains_circle(&self, cx: f32, cy: f32, r: f32) -> bool {
        let nx = cx.clamp(self.x0, self.x1);
        let ny = cy.clamp(self.y0, self.y1);
        let dx = cx - nx;
        let dy = cy - ny;
        dx * dx + dy * dy < r * r
    }

    /// Ray-AABB intersection distance (mm), returns `Some(t)` for `t >= 0`.
    pub fn ray_hit(&self, ox: f32, oy: f32, dx: f32, dy: f32) -> Option<f32> {
        let (tx0, tx1) = if dx.abs() < 1e-6 {
            if ox < self.x0 || ox > self.x1 {
                return None;
            }
            (f32::NEG_INFINITY, f32::INFINITY)
        } else {
            let a = (self.x0 - ox) / dx;
            let b = (self.x1 - ox) / dx;
            (a.min(b), a.max(b))
        };

        let (ty0, ty1) = if dy.abs() < 1e-6 {
            if oy < self.y0 || oy > self.y1 {
                return None;
            }
            (f32::NEG_INFINITY, f32::INFINITY)
        } else {
            let a = (self.y0 - oy) / dy;
            let b = (self.y1 - oy) / dy;
            (a.min(b), a.max(b))
        };

        let tmin = tx0.max(ty0);
        let tmax = tx1.min(ty1);
        if tmax >= tmin.max(0.0) {
            Some(if tmin >= 0.0 { tmin } else { tmax })
        } else {
            None
        }
    }
}

#[derive(Debug, Clone)]
pub struct CliffRect {
    pub x0: f32,
    pub y0: f32,
    pub x1: f32,
    pub y1: f32,
}

impl CliffRect {
    pub fn contains(&self, x: f32, y: f32) -> bool {
        x >= self.x0 && x <= self.x1 && y >= self.y0 && y <= self.y1
    }
}

/// Provisional Vector 2.0 charger dock and chassis dimensions used by `--hardware-alcove`.
/// Derived from existing `ChargerDock` geometry and live alcove encoder deltas; pending caliper verification.
pub const PROVISIONAL_DOCK_BACKPLATE_X_MM: f32 = -48.0;
pub const PROVISIONAL_RAIL_FRONT_X_MM: f32 = 34.0;
/// Provisional half-opening between inner dock side rails (76 mm total opening).
pub const PROVISIONAL_RAIL_HALF_OPENING_MM: f32 = 38.0;
/// Provisional robot tread outer half-width (56 mm total width).
pub const PROVISIONAL_BODY_HALF_WIDTH_MM: f32 = 28.0;
/// Provisional nominal lateral half-clearance inside dock rails (`38 - 28 = ±10 mm`).
pub const PROVISIONAL_NOMINAL_CLEARANCE_MM: f32 =
    PROVISIONAL_RAIL_HALF_OPENING_MM - PROVISIONAL_BODY_HALF_WIDTH_MM;
/// Provisional matte-black charger ramp front lip X (~88 mm rear-sensor travel to x=0).
pub const PROVISIONAL_RAMP_LIP_X_MM: f32 = 60.0;
/// Provisional outer half-width of the matte-black charger dock base.
pub const PROVISIONAL_RAMP_HALF_WIDTH_MM: f32 = 52.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RailSide {
    /// +Y side rail (robot's left when facing +X out of the dock).
    Left,
    /// -Y side rail (robot's right when facing +X out of the dock).
    Right,
}

/// Physical Vector 2.0 charger dock anchored at `(0, 0)` facing `+X` out into the room.
/// Models the matte-black backplate (`x = -48 mm`), raised side rails that deflect/snag misaligned
/// rear entries, and rear charging contacts.
#[derive(Debug, Clone)]
pub struct ChargerDock {
    pub backplate_x: f32,
    pub rail_front_x: f32,
}

impl Default for ChargerDock {
    fn default() -> Self {
        Self {
            backplate_x: PROVISIONAL_DOCK_BACKPLATE_X_MM,
            rail_front_x: PROVISIONAL_RAIL_FRONT_X_MM,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DockContact {
    None,
    /// Rear treads grazed the gold pins slightly off-center (voltage ~2.2V, wiggle can seat it!)
    Partial,
    /// Solidly seated on the charging contacts (5.0V, on_charger = true)
    Full,
}

impl ChargerDock {
    /// Physical solid geometry of the charger dock (backstop + left/right side rails).
    pub fn rail_obstacles(&self) -> [RectObstacle; 3] {
        [
            // Rear backstop wall
            RectObstacle::new(-72.0, -52.0, -44.0, 52.0, [25, 25, 28], "dock_back"),
            // Left (+Y) side rail
            RectObstacle::new(-48.0, 38.0, self.rail_front_x, 52.0, [30, 30, 34], "dock_rail_l"),
            // Right (-Y) side rail
            RectObstacle::new(-48.0, -52.0, self.rail_front_x, -38.0, [30, 30, 34], "dock_rail_r"),
        ]
    }

    pub fn contact_state(&self, x: f32, y: f32, yaw_rad: f32) -> DockContact {
        let yaw_err = vector_brain::map::normalize_angle(yaw_rad).abs();
        if x >= -24.0 && x <= 26.0 && y.abs() <= 17.0 && yaw_err <= 0.28 {
            DockContact::Full
        } else if x >= -24.0 && x <= 32.0 && y.abs() <= 24.0 && yaw_err <= 0.40 {
            DockContact::Partial
        } else {
            DockContact::None
        }
    }

    /// Opt-in hardware contact check using tighter provisional lateral clearance windows.
    pub fn hardware_contact_state(
        &self,
        x: f32,
        y: f32,
        yaw_rad: f32,
        full_y_mm: f32,
        partial_y_mm: f32,
    ) -> DockContact {
        let yaw_err = vector_brain::map::normalize_angle(yaw_rad).abs();
        if x >= -24.0 && x <= 26.0 && y.abs() <= full_y_mm && yaw_err <= 0.24 {
            DockContact::Full
        } else if x >= -24.0 && x <= 32.0 && y.abs() <= partial_y_mm && yaw_err <= 0.36 {
            DockContact::Partial
        } else {
            DockContact::None
        }
    }

    /// True when a downward cliff sensor at `(sx, sy)` is over the matte-black charger ramp/tray.
    pub fn on_ramp_sensor(&self, sx: f32, sy: f32) -> bool {
        sx >= self.backplate_x
            && sx <= PROVISIONAL_RAMP_LIP_X_MM
            && sy.abs() <= PROVISIONAL_RAMP_HALF_WIDTH_MM
    }
}

#[derive(Debug, Clone)]
pub struct SlipZone {
    pub x0: f32,
    pub y0: f32,
    pub x1: f32,
    pub y1: f32,
    /// Fraction of wheel velocity lost to tread slip (0.82 = encoders advance while body crawls 18%!)
    pub slip_frac: f32,
    #[allow(dead_code)]
    pub label: &'static str,
}

impl SlipZone {
    pub fn contains(&self, x: f32, y: f32) -> bool {
        x >= self.x0 && x <= self.x1 && y >= self.y0 && y <= self.y1
    }
}

#[derive(Debug, Clone)]
pub struct World {
    pub name: &'static str,
    pub obstacles: Vec<RectObstacle>,
    pub cliffs: Vec<CliffRect>,
    pub slip_zones: Vec<SlipZone>,
    pub dock: ChargerDock,
    /// Ambient room luminance [0..140] (3.0 = pitch dark night room, 85.0 = normal indoor lighting)
    pub ambient_luma: f32,
}

impl World {
    /// 3.6m x 2.8m living room with sofa, 4-legged coffee table, and charger on west wall.
    pub fn living_room(ambient_luma: f32) -> Self {
        let dock = ChargerDock::default();
        let mut obs = Vec::new();
        // Outer room walls: x in [-100..3500], y in [-1400..1400]
        obs.push(RectObstacle::new(-160.0, -1460.0, -72.0, 1460.0, [135, 130, 122], "west_wall"));
        obs.push(RectObstacle::new(3500.0, -1460.0, 3580.0, 1460.0, [140, 132, 120], "east_wall"));
        obs.push(RectObstacle::new(-160.0, 1400.0, 3580.0, 1480.0, [128, 124, 118], "north_wall"));
        obs.push(RectObstacle::new(-160.0, -1480.0, 3580.0, -1400.0, [120, 115, 110], "south_wall"));

        // Dock physical backstop + side rails
        obs.extend(dock.rail_obstacles());

        // Coffee table (4 discrete legs so Vector can navigate around or between them!)
        for &(lx, ly) in &[
            (1150.0, -240.0),
            (1150.0, 260.0),
            (1850.0, -240.0),
            (1850.0, 260.0),
        ] {
            obs.push(RectObstacle::new(lx - 28.0, ly - 28.0, lx + 28.0, ly + 28.0, [70, 52, 38], "table_leg"));
        }

        // Sofa along south-east wall
        obs.push(RectObstacle::new(1100.0, -1400.0, 2650.0, -880.0, [82, 86, 96], "sofa"));
        // Bookshelf on north wall
        obs.push(RectObstacle::new(750.0, 1080.0, 1750.0, 1400.0, [92, 68, 48], "bookshelf"));

        Self {
            name: if ambient_luma < 12.0 { "dark_living_room" } else { "living_room" },
            obstacles: obs,
            cliffs: Vec::new(),
            slip_zones: Vec::new(),
            dock,
            ambient_luma,
        }
    }

    /// Two rooms separated by a dividing wall at x=1250mm with a 680mm doorway + stair cliff!
    pub fn two_room_doorway(ambient_luma: f32) -> Self {
        let mut w = Self::living_room(ambient_luma);
        w.name = "two_room_doorway";
        // Clear coffee table and put dividing wall with doorway y in [-120..+560]
        w.obstacles.retain(|o| o.label != "table_leg" && o.label != "sofa");
        w.obstacles.push(RectObstacle::new(1220.0, -1400.0, 1300.0, -120.0, [130, 125, 118], "divider_s"));
        w.obstacles.push(RectObstacle::new(1220.0, 560.0, 1300.0, 1400.0, [130, 125, 118], "divider_n"));
        // Dining chair legs in room 2
        for &(lx, ly) in &[(2050.0, 150.0), (2050.0, 550.0), (2450.0, 150.0), (2450.0, 550.0)] {
            w.obstacles.push(RectObstacle::new(lx - 26.0, ly - 26.0, lx + 26.0, ly + 26.0, [68, 50, 36], "chair_leg"));
        }
        // Real stair drop-off along far south edge of room 2
        w.cliffs.push(CliffRect { x0: 1320.0, y0: -1380.0, x1: 3450.0, y1: -980.0 });
        w
    }

    /// Narrow ~34 cm furniture alcove ("garage tunnel") flanking the charger dock on both sides
    /// (modeled after a real living-room dock tucked between a basket on +Y and a table on -Y,
    /// opening out into a larger sunlit room).
    pub fn narrow_alcove_dock(ambient_luma: f32) -> Self {
        let mut w = Self::living_room(ambient_luma);
        w.name = "narrow_alcove_dock";
        // Flanking left (+Y) basket & right (-Y) table legs creating a 340mm wide, 430mm deep tunnel
        w.obstacles.push(RectObstacle::new(-72.0, 170.0, 420.0, 760.0, [165, 148, 118], "alcove_left_basket"));
        w.obstacles.push(RectObstacle::new(-72.0, -640.0, 420.0, -170.0, [34, 32, 36], "alcove_right_table"));
        w
    }

    /// Realistic living-room dock alcove with a solid wicker basket on +Y, an OPEN 4-legged end
    /// table on -Y (Vector can accidentally drive UNDER the table and snag on the front-right leg!),
    /// and a shaggy white rug slip-trap out in the living room.
    pub fn alcove_4leg_table(ambient_luma: f32) -> Self {
        let mut w = Self::living_room(ambient_luma);
        w.name = "alcove_4leg_table";
        // Solid wicker basket on +Y (left when facing out of dock)
        w.obstacles.push(RectObstacle::new(-72.0, 175.0, 430.0, 740.0, [168, 150, 120], "alcove_left_basket"));
        // 4 discrete 44x44mm black end-table legs on -Y (open space underneath!)
        for &(lx, ly) in &[
            (25.0, -180.0),
            (410.0, -180.0),
            (25.0, -620.0),
            (410.0, -620.0),
        ] {
            w.obstacles.push(RectObstacle::new(
                lx - 22.0,
                ly - 22.0,
                lx + 22.0,
                ly + 22.0,
                [26, 26, 30],
                "alcove_table_leg",
            ));
        }
        // Shaggy white living-room rug slip zone
        w.slip_zones.push(SlipZone {
            x0: 880.0,
            y0: 320.0,
            x1: 2150.0,
            y1: 1180.0,
            slip_frac: 0.84,
            label: "shag_rug",
        });
        w
    }

    pub fn slip_factor(&self, x: f32, y: f32) -> f32 {
        self.slip_zones
            .iter()
            .filter(|z| z.contains(x, y))
            .map(|z| z.slip_frac)
            .fold(0.0f32, f32::max)
    }

    /// Check collision of a circular robot chassis (radius `r_mm`) against all solid obstacles.
    /// Inside the charger slot (aligned with `|y| <= 24`, facing outward), uses slightly tighter
    /// lateral clearance to model Vector's 56mm body sliding cleanly between the 76mm dock rails.
    pub fn collides(&self, x: f32, y: f32, yaw_rad: f32) -> bool {
        let r_body = 31.0; // Vector physical half-width ~30mm
        for o in &self.obstacles {
            if o.label.starts_with("dock_rail") {
                // Side rails: misaligned yaw effectively widens Vector's rear footprint
                let yaw_err = vector_brain::map::normalize_angle(yaw_rad).abs();
                let eff_r = 21.0 + 18.0 * yaw_err.sin().abs();
                if o.contains_circle(x, y, eff_r) {
                    return true;
                }
            } else if o.label == "dock_back" {
                if o.contains_circle(x, y, 22.0) {
                    return true;
                }
            } else if o.contains_circle(x, y, r_body) {
                return true;
            }
        }
        false
    }

    /// Cast a 2D eye-height (38mm) camera/ToF ray from `(ox, oy)` along `angle_rad`.
    /// Low floor-level dock side rails (~12mm tall) block Vector's treads in `collides()`
    /// but do NOT obstruct the 38mm-high camera or VL53L0X ToF view of the charger backplate!
    pub fn raycast(&self, ox: f32, oy: f32, angle_rad: f32) -> (f32, [u8; 3], &'static str) {
        let dx = angle_rad.cos();
        let dy = angle_rad.sin();
        let mut best_d = 4500.0f32;
        let mut best_col = [90u8, 86, 80];
        let mut best_lbl = "far";
        for o in &self.obstacles {
            if o.label.starts_with("dock_rail") {
                continue;
            }
            if let Some(t) = o.ray_hit(ox, oy, dx, dy) {
                if t > 8.0 && t < best_d {
                    best_d = t;
                    best_col = o.color;
                    best_lbl = o.label;
                }
            }
        }
        (best_d, best_col, best_lbl)
    }

    /// Opt-in hardware rail collision check identifying which raised side rail was struck
    /// under the provisional `lateral_clearance_mm` (nominal ±10 mm) slot width.
    pub fn rail_collision_side(
        &self,
        x: f32,
        y: f32,
        yaw_rad: f32,
        lateral_clearance_mm: f32,
    ) -> Option<RailSide> {
        let yaw_err = vector_brain::map::normalize_angle(yaw_rad).abs();
        let base_r = (PROVISIONAL_RAIL_HALF_OPENING_MM - lateral_clearance_mm).clamp(18.0, 32.0);
        let eff_r = base_r + 18.0 * yaw_err.sin().abs();
        let mut hit_l = false;
        let mut hit_r = false;
        for o in &self.obstacles {
            if o.label == "dock_rail_l" && o.contains_circle(x, y, eff_r) {
                hit_l = true;
            } else if o.label == "dock_rail_r" && o.contains_circle(x, y, eff_r) {
                hit_r = true;
            }
        }
        match (hit_l, hit_r) {
            (true, false) => Some(RailSide::Left),
            (false, true) => Some(RailSide::Right),
            (true, true) => Some(if y >= 0.0 { RailSide::Left } else { RailSide::Right }),
            (false, false) => None,
        }
    }

    /// Collision check against all non-rail solid obstacles (walls, furniture legs, dock backstop).
    pub fn collides_non_rail(&self, x: f32, y: f32) -> bool {
        let r_body = 31.0;
        for o in &self.obstacles {
            if o.label.starts_with("dock_rail") {
                continue;
            } else if o.label == "dock_back" {
                if o.contains_circle(x, y, 22.0) {
                    return true;
                }
            } else if o.contains_circle(x, y, r_body) {
                return true;
            }
        }
        false
    }

    /// Opt-in hardware collision check using provisional rail clearance without altering legacy `collides()`.
    pub fn collides_hardware(
        &self,
        x: f32,
        y: f32,
        yaw_rad: f32,
        lateral_clearance_mm: f32,
    ) -> bool {
        self.rail_collision_side(x, y, yaw_rad, lateral_clearance_mm).is_some()
            || self.collides_non_rail(x, y)
    }

    pub fn is_cliff(&self, x: f32, y: f32) -> bool {
        self.cliffs.iter().any(|c| c.contains(x, y))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn provisional_rail_geometry_and_side_classification() {
        assert!((PROVISIONAL_NOMINAL_CLEARANCE_MM - 10.0).abs() < 1e-4);
        let w = World::alcove_4leg_table(8.0);
        assert_eq!(w.rail_collision_side(10.0, 0.0, 0.0, PROVISIONAL_NOMINAL_CLEARANCE_MM), None);
        assert_eq!(
            w.rail_collision_side(10.0, 14.0, 0.0, PROVISIONAL_NOMINAL_CLEARANCE_MM),
            Some(RailSide::Left)
        );
        assert_eq!(
            w.rail_collision_side(10.0, -14.0, 0.0, PROVISIONAL_NOMINAL_CLEARANCE_MM),
            Some(RailSide::Right)
        );
        assert!(w.collides_hardware(10.0, 14.0, 0.0, PROVISIONAL_NOMINAL_CLEARANCE_MM));
        // Legacy collides() remains unchanged at ±17mm clearance for legacy suites
        assert!(!w.collides(10.0, 14.0, 0.0));
    }

    #[test]
    fn ramp_sensor_footprint_and_hardware_contact_windows() {
        let dock = ChargerDock::default();
        assert!(dock.on_ramp_sensor(55.0, 0.0));
        assert!(dock.on_ramp_sensor(0.0, -30.0));
        assert!(!dock.on_ramp_sensor(110.0, 0.0));
        assert!(!dock.on_ramp_sensor(20.0, 70.0));

        assert_eq!(dock.hardware_contact_state(0.0, 6.0, 0.0, 10.0, 15.0), DockContact::Full);
        assert_eq!(dock.hardware_contact_state(0.0, 13.0, 0.0, 10.0, 15.0), DockContact::Partial);
        assert_eq!(dock.hardware_contact_state(0.0, 18.0, 0.0, 10.0, 15.0), DockContact::None);
        // Legacy contact_state remains untouched
        assert_eq!(dock.contact_state(0.0, 15.0, 0.0), DockContact::Full);
    }
}
