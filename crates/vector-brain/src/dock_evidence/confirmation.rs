//! A glimpse can slow a search. Only a confirmed observation can steer it.
//! Keep camera eligibility and temporal confirmation identical on the
//! robot and in the simulator. Mapping and optical flow use the full frame.
use crate::nav_core::{DockStage, DockingController};
use crate::vision::VisionResult;
use vector_proto::FlashlightMode;

#[derive(Default)]
pub struct ChargerFilter {
    candidate: Option<(u64, f32)>,
    blocked_through: Option<u64>,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Observation {
    pub glimpse: bool,
    pub confirmed: bool,
    pub rejected_by_id: bool,
}

impl DockingController {
    /// During a final turn, reverse and rail exit the charger cannot be
    /// reacquired in front. A relocation during the initial search shares
    /// RetryPullout but must still be able to spot a newly visible dock.
    pub fn using_outward_view(&self) -> bool {
        matches!(
            self.stage,
            DockStage::Spinning180 | DockStage::BackingOntoDock
        ) || (self.stage == DockStage::RetryPullout && self.retries > 0)
    }
}

impl ChargerFilter {
    /// Call on every tick in which the dock cannot be ahead, including
    /// ticks with no image. A delayed JPEG must not start the next search.
    /// Use the same clock as the exposure time passed to observe().
    pub fn block_through(&mut self, now_ms: u64) {
        self.candidate = None;
        self.blocked_through = Some(now_ms);
    }

    /// A marked survey never accepts an ambiguous print for guidance,
    /// even before the first successful search.
    pub fn weak_print(view: &VisionResult) -> bool {
        view.charger_source == "apriltag"
            && !view.tags.iter().any(|t| t.id == 0 && t.bit_errors <= 1)
    }

    pub fn observe(
        &mut self,
        view: &VisionResult,
        exposure_ms: u64,
        luma: f32,
        light: FlashlightMode,
        require_tag: bool,
        blocked: bool,
    ) -> Observation {
        let marker = view.charger_source == "apriltag";
        let lit = match view.charger_source {
            "apriltag" => true,
            "visual_memory" => luma >= 12.,
            _ => luma >= 8. || (light == FlashlightMode::FullWhite && luma >= 1.5),
        };
        let rejected_by_id = view.charger_detected && lit && require_tag && !marker;
        let cx = view.charger_cx_norm;
        let glimpse = view.charger_detected
            && lit
            && !rejected_by_id
            && !blocked
            && self.blocked_through.is_none_or(|end| exposure_ms > end)
            && (-1.0..=1.0).contains(&cx);
        let confirmed = self.accept(glimpse, marker, exposure_ms, cx);
        Observation {
            glimpse,
            confirmed,
            rejected_by_id,
        }
    }

    fn accept(&mut self, visible: bool, marker: bool, ms: u64, cx: f32) -> bool {
        let previous = self.candidate.take();
        if !visible || marker {
            return visible;
        }
        // Adjacent distinct camera observations. The angular allowance
        // covers the moving view during a slow scan.
        self.candidate = Some((ms, cx));
        previous
            .is_some_and(|(then, last)| ms > then && ms - then < 1_000 && (cx - last).abs() < 0.40)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn a_hidden_exposure_breaks_the_search_streak() {
        let mut f = ChargerFilter::default();
        assert!(!f.accept(true, false, 0, 0.1));
        assert!(f.accept(true, false, 200, 0.3));
        assert!(!f.accept(false, false, 400, 0.3));
        assert!(!f.accept(true, false, 600, 0.3));
        assert!(!f.accept(true, false, 600, 0.3));
        assert!(!f.accept(true, false, 1600, 0.3));
        assert!(!f.accept(true, false, 1800, -0.4));
        assert!(f.accept(true, true, 2000, 0.3));
        assert!(!f.accept(true, false, 2200, 0.3));
    }

    #[test]
    fn relocation_and_outward_pullout_are_distinct() {
        let mut ctrl = DockingController::default();
        ctrl.stage = DockStage::RetryPullout;
        assert!(!ctrl.using_outward_view());
        ctrl.retries = 1;
        assert!(ctrl.using_outward_view());
        ctrl.stage = DockStage::Searching;
        assert!(!ctrl.using_outward_view());
        ctrl.stage = DockStage::Spinning180;
        assert!(ctrl.using_outward_view());
        ctrl.stage = DockStage::BackingOntoDock;
        assert!(ctrl.using_outward_view());
    }

    #[test]
    fn a_rollout_breaks_the_streak_even_between_frames_and_excludes_late_images() {
        let gray = vec![0; 320 * 240];
        let mut view =
            crate::vision::analyze_rgb_gray(&vec![0; gray.len() * 3], &gray, 320, 240, 0., &[]);
        view.charger_detected = true;
        view.charger_source = "charger_cnn";
        let mut f = ChargerFilter::default();
        let read = |f: &mut ChargerFilter, ms: u64, v: &VisionResult| {
            f.observe(v, ms, 21., FlashlightMode::Off, false, false)
        };
        assert!(read(&mut f, 100, &view).glimpse);
        f.block_through(300);
        assert!(!read(&mut f, 450, &view).confirmed);
        f.block_through(500);
        f.block_through(800);
        assert!(!read(&mut f, 620, &view).glimpse);
        view.charger_source = "apriltag";
        assert!(!read(&mut f, 800, &view).confirmed);
        view.charger_source = "charger_cnn";
        assert!(!read(&mut f, 810, &view).confirmed);
        assert!(read(&mut f, 990, &view).confirmed);
        view.charger_source = "apriltag";
        f.block_through(1000);
        assert!(read(&mut f, 1040, &view).confirmed);
    }

    #[test]
    fn room_crops_cannot_become_targets_while_facing_out() {
        let gray = vec![0; 320 * 240];
        let mut v =
            crate::vision::analyze_rgb_gray(&vec![0; gray.len() * 3], &gray, 320, 240, 0., &[]);
        v.charger_detected = true;
        let mut f = ChargerFilter::default();
        for (source, lamp, threshold) in [
            ("native_chevron", FlashlightMode::Off, 8.),
            ("charger_cnn", FlashlightMode::FullWhite, 1.5),
            ("visual_memory", FlashlightMode::FullWhite, 12.),
        ] {
            v.charger_source = source;
            assert!(
                !f.observe(&v, 0, threshold - 0.1, lamp, false, false)
                    .glimpse
            );
            assert!(f.observe(&v, 200, threshold, lamp, false, false).glimpse);
            assert!(f.observe(&v, 400, threshold, lamp, false, false).confirmed);
            assert!(!f.observe(&v, 600, threshold, lamp, false, true).glimpse);
            assert!(!f.observe(&v, 800, threshold, lamp, false, false).confirmed);
            assert!(
                f.observe(&v, 1000, threshold, lamp, true, false)
                    .rejected_by_id
            );
        }
    }
}
