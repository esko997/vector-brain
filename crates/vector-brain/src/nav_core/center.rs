//! Move an unposed but positively identified tag away from the image edge.
//! This can turn the camera in place. It cannot advance, stage or reverse.
use super::{NavAction, SafetyTrip, TelemetryFrame, VisionOverlay};

#[derive(Clone, Copy, Debug)]
struct Seen {
    frame: u64,
    time: u64,
    packet: u32,
    body_ms: u64,
    cx: f32,
    pos: [i32; 4],
    count: u8,
}

#[derive(Clone, Debug, Default)]
pub(super) struct Center {
    seen: Option<Seen>,
    moves: u8,
}

impl Center {
    pub fn clear(&mut self) {
        self.seen = None;
    }

    pub fn observe(
        &mut self,
        now: u64,
        t: &TelemetryFrame,
        v: &VisionOverlay,
    ) -> Option<NavAction> {
        let cx = v.charger_cx_norm;
        let [x, y, z] = t.imu.accel_g;
        let d = t.prox.filtered_range_mm();
        let identified = v.detected_tags.iter().any(|tag| {
            tag.id == 0
                && tag.bit_errors == 0
                && tag.quad.is_some()
                && (tag.cx_norm - cx).abs() < 0.03
                && d.is_some_and(|mm| (tag.dist_mm - mm as f32).abs() < 36.)
        });
        let ok = self.moves < 3
            && identified
            && v.charger_source == "apriltag"
            && v.charger_detected
            && v.charger_pose_3d.is_none()
            && (0.17..=0.54).contains(&cx.abs())
            && v.frame_seq != 0
            && v.frame_ms <= now
            && now - v.frame_ms < 450
            && t.safety_trip == SafetyTrip::None
            && !t.button_pressed
            && crate::power::reading(t, true).1.is_none()
            && t.body_temp_c < 55
            && !t.on_charger
            && t.charger_volts < 0.6
            && !v.visual_slip
            && v.center_floor_blocked_mm.is_none_or(|mm| mm > 120.)
            && d.is_some_and(|mm| (125..=245).contains(&mm))
            && t.cliff_mask == 0
            && t.cliff_gray_mask == 0
            && t.cliffs.iter().all(|v| *v > 320)
            && (-1.1..=-0.88).contains(&x)
            && y.abs() < 0.08
            && z.abs() < 0.32
            && t.imu.gyro_dps.iter().all(|v| v.abs() < 5.)
            && t.encoders.iter().all(|e| e.delta == 0);
        if !ok {
            self.clear();
            return None;
        }
        let mut seen = Seen {
            frame: v.frame_seq,
            time: v.frame_ms,
            packet: t.seq,
            body_ms: t.timestamp_ms,
            cx,
            pos: t.encoders.map(|e| e.pos),
            count: 1,
        };
        if let Some(prev) = self.seen {
            if seen.frame <= prev.frame
                || seen.time <= prev.time
                || seen.packet == prev.packet
                || seen.body_ms <= prev.body_ms
            {
                return None;
            }
            if (90..=475).contains(&(seen.time - prev.time))
                && seen.body_ms - prev.body_ms <= 500
                && (seen.cx - prev.cx).abs() <= 0.03
                && seen.pos == prev.pos
            {
                seen.count = prev.count + 1;
            }
        }
        if seen.count < 3 {
            self.seen = Some(seen);
            return None;
        }
        self.clear();
        self.moves += 1;
        let turn = 0.438 * cx.signum();
        let ttl = ((cx.abs() - 0.07) * 750.).round().clamp(65., 125.) as u32;
        Some(NavAction {
            motors: Some((turn, -turn, 0., 0., ttl)),
            dock_stage: Some("centering_tag"),
            log: Some((
                "dock",
                format!("Centering ID 0 at {cx:+.2}, {ttl}ms, awaiting pose"),
            )),
            ..Default::default()
        })
    }
}
