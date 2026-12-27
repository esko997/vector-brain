//! Headless differential-drive physics + sensor simulation driving the real `vector-brain` code.

use crate::render::{
    render_camera, render_camera_with_options, PairedTagRender, SimpleRng, TrayStripeRender,
    SIM_H, SIM_W,
};
use crate::world::{DockContact, RailSide, World, PROVISIONAL_NOMINAL_CLEARANCE_MM};
use std::collections::VecDeque;
use vector_brain::dock_evidence::{tray_pose, DWELL_MS};
use vector_brain::map::{normalize_angle, Pose2D, SpatialMap};
use vector_brain::nav_core::{DockStage, DockingController, HomingController};
use vector_brain::state::{AutonomyMode, VisionOverlay};
use vector_brain::vision;
use vector_proto::{FlashlightMode, ImuSample, MotorEncoder, ProxSample, SafetyTrip, TelemetryFrame};

const WHEEL_MM_PER_TICK: f32 = 0.1269;
/// Effective skid-steer wheelbase on real Vector 2.0 rubber treads (~1.9x geometric 48mm width,
/// empirically measured at ~85-95 deg/s @ +-0.45 PWM on hardwood!).
const WHEELBASE_MM: f32 = 90.0;
/// Vector max tread speed at normalized command 1.0 (~185 mm/s)
const MAX_WHEEL_MM_S: f32 = 185.0;

#[derive(Debug, Clone)]
pub struct SimConfig {
    pub scenario: String,
    pub seed: u64,
    pub start_x_mm: f32,
    pub start_y_mm: f32,
    pub start_yaw_rad: f32,
    /// Simulated accumulated odometry error relative to true pose when Return Home starts!
    pub odom_err_x_mm: f32,
    pub odom_err_y_mm: f32,
    pub odom_err_yaw_rad: f32,
    /// Realistic tread asymmetry (e.g. 0.96 vs 1.04)
    pub left_wheel_scale: f32,
    pub right_wheel_scale: f32,
    /// BMI160 gyro drift bias (deg/s)
    pub gyro_bias_dps: f32,
    /// Starting head pitch (rad) and lift height [0..1]
    pub start_head_pitch_rad: f32,
    pub start_lift: f32,
    /// Optional breadcrumbs recorded on the way out from the charger
    pub breadcrumbs: Vec<(f32, f32)>,
    /// Max simulated seconds before timeout
    pub max_sim_secs: f32,
    /// Camera pipeline delay in 100ms ticks (2..3 = 200-300ms real JPEG capture+WiFi+decode lag!)
    pub camera_delay_ticks: usize,
    /// Simulated battery voltage (3.92 = healthy; 3.66 = low battery with ~0.78x torque sag!)
    pub battery_volts: f32,
    /// Higher static friction when one tread is stationary (dragging rubber tread on hardwood ~0.35)
    pub one_wheel_stiction: f32,
    /// Inject real Vector 2.0 VL53L0X lowered lift-bar crosstalk (38mm @ 1750 MCPS in open space)
    pub tof_lift_crosstalk: bool,
    /// Realistic tread slip on collisions: wheel encoders keep spinning (~65%) while body is pinned!
    pub tread_slip_on_collision: bool,
    /// Optional diagnostic tick trace printed to stdout
    pub direct_dock: bool,
    pub trace: bool,
    /// Opt-in hardware stress physics profile (`None` for all legacy & `--direct-alcove` suites).
    pub hardware: Option<HardwareProfile>,
}

/// Opt-in hardware fidelity parameters for `--hardware-alcove` stress tests.
#[derive(Debug, Clone)]
pub struct HardwareProfile {
    /// Short seed-role identifier for per-seed diagnostic output.
    pub label: &'static str,
    /// Effective skid-steer wheelbase (mm) measured on live hardwood (~81-88 mm vs legacy 90 mm).
    pub wheelbase_mm: f32,
    /// Provisional lateral half-clearance between raised dock side rails (mm, nominal ±10 mm).
    pub rail_clearance_mm: f32,
    /// Provisional lateral half-window for partial grazed contact (~2.2V, mm).
    pub partial_clearance_mm: f32,
    /// Dim alcove camera luma ceiling (measured ~6-11 facing dock).
    pub luma_cap: f32,
    /// Deterministic camera inter-frame intervals in 100ms ticks (3..6 => 300..600ms, ~3-4 Hz with repeats).
    pub frame_intervals_ticks: [u64; 8],
    /// Flat-hardwood cliff baseline [FL, FR, RL, RR] (live median ~[705, 815, 655, 660]).
    pub floor_cliffs: [u16; 4],
    /// Matte-black charger ramp cliff readings [FL, FR, RL, RR] when sensor is over the dock base.
    pub ramp_cliffs: [u16; 4],
    /// Static lateral IMU bias (g) on level floor (live median ~ -0.028 g).
    pub static_roll_g: f32,
    /// Period (in 100ms ticks) of isolated flat-floor lateral IMU shocks while wheels move (0 = off).
    pub floor_shock_period_ticks: u64,
    /// Phase offset (in 100ms ticks) for flat-floor shock injection.
    pub floor_shock_phase_ticks: u64,
    /// Peak magnitude (g) of isolated flat-floor lateral vibration shocks (live ~0.21-0.31 g).
    pub floor_shock_g: f32,
    /// Enable asymmetric one-wheel rail-snag physics (pinned tread encoder, free tread slip, sustained roll).
    pub one_wheel_rail_snag: bool,
    /// Provisional braking momentum coast on first contact (mm, live ~4-5 mm).
    pub brake_coast_mm: f32,
    /// Optional momentary full-contact duration (in 100ms ticks) before braking recoil bounces off pins.
    pub momentary_bounce_ticks: Option<u32>,
    /// When `momentary_bounce_ticks` fires, settle into Partial (2.2V) graze instead of None (0V).
    pub bounce_to_partial: bool,
    /// Opt-in synthetic dock tray + center stripe rendering (`--stripe-alcove` only).
    pub render_tray_stripe: bool,
    /// Contrast multiplier for the rendered tray stripe (`1.0` nominal; `<= 0.08` negative control).
    pub tray_contrast_scale: f32,
    /// Head motor angular speed at 1.0 PWM (rad/s). Legacy default `1.4`; measured live `0.256 rad`
    /// over `65 ms` at `0.48` PWM corresponds to `~8.2 rad/s` (`--stripe-alcove`).
    pub head_speed_rad_s: f32,
    /// When true, hardware IMU `accel_g[2]` tracks live `head_pitch` (minus ramp tilt) and the
    /// controller receives the low-passed gravity pitch matching `autonomy.rs`.
    pub imu_follows_head_pitch: bool,
    /// Opt-in detailed ramp-transition IR, pitch, ToF, bump, and yaw-deflection model (`--ramp-alcove`).
    /// `None` for all legacy, `--direct-alcove`, `--hardware-alcove`, and `--stripe-alcove` suites.
    pub ramp_model: Option<RampProfile>,
    /// Opt-in printed 48 mm `tag36h11` marker above the charger backplate (`--paired-alcove` /
    /// `--suite paired` only). `None` for all prior suites.
    pub paired_tag: Option<PairedTagRender>,
    /// Render the body JPEG at sensor output size with a separate
    /// optical elevation and pose-solver pitch.
    pub camera_stream: Option<crate::stream::Camera>,
    pub image_dir: Option<std::path::PathBuf>,
    pub pivot: Option<crate::pivot::Profile>,
}

/// Opt-in ramp-transition sensor & dynamics profile for `--ramp-alcove` stress tests.
/// Modeled from live alcove reverse and seating captures; all dimensions and thresholds
/// are provisional simulation approximations, not measured hardware ground truth.
#[derive(Debug, Clone)]
pub struct RampProfile {
    /// Model per-sensor IR reflectance zones (floor -> matte-black lip -> bright gray center
    /// stripe -> dark side channel / rear contact bay -> rail-lifted corner air-gap drop).
    pub detailed_ir_zones: bool,
    /// Centered approaches see zero volts until the pads touch. Off-axis
    /// contacts still have the partial-voltage window.
    pub centered_pad_contact: bool,
    /// Peak nose-down chassis pitch drop (rad) while bridging the ramp step (`rear_on_ramp && !front_on_ramp`).
    pub bridge_pitch_drop_rad: f32,
    /// Settled nose-down pitch drop (rad) once both front and rear are on the charger base.
    pub seated_pitch_drop_rad: f32,
    /// Model outward-facing VL53L0X floor return during reverse ramp bridging (`~82..105 mm` at
    /// strong MCPS), weak open-floor crosstalk (~310 MCPS), and leveled on-ramp return (~132 mm @ ~950 MCPS).
    pub reverse_tof_floor_return: bool,
    /// Transient 1-tick lateral bump (g) on first rear ramp-lip contact while moving (0.0 = off).
    pub lip_bump_g: f32,
    /// When true, wait until both rear sensors are on the ramp lip (`rl_on && rr_on`) before
    /// firing `lip_bump_g` so confirmed-tray on-ramp roll recheck is exercised reliably.
    pub lip_bump_on_both_rear: bool,
    /// When snagged on a rail, model low-roll ramp twist (`|ay| < 0.08 g`, differential slip,
    /// both rear channels darkened `<= 210`, strong yaw deflection) instead of high-roll rail climb.
    pub low_roll_ramp_twist: bool,
    /// Deterministic yaw-deflection angular rate (rad/s) applied during reverse on asymmetric
    /// rear ramp entry or rail snag (0.0 = none).
    pub rail_deflect_rad_s: f32,
    /// Provisional lateral chassis scrub (mm, +Y or -Y) accumulated smoothly across a 180-deg
    /// `Spinning180` pivot (unobserved by wheel encoders), modeling hardwood skid-steer pivot drift
    /// so off-axis rail-snag negative controls reliably hit the raised side rails. `0.0` = disabled.
    pub spin_scrub_y_mm: f32,
    /// Optional one-shot transient lateral bump on flat hardwood while reversing across `trigger_x_mm`
    /// `(trigger_x_mm, bump_g)`. Clears immediately when braked to rest.
    pub extra_floor_bump_at_x: Option<(f32, f32)>,
    /// Opt-in upper-lip brake oscillation and apron-seating dynamics (`--seat-alcove` only).
    /// `None` for all legacy, `--direct-alcove`, `--hardware-alcove`, `--stripe-alcove`,
    /// and `--ramp-alcove` suites.
    pub seat_model: Option<SeatProfile>,
    /// Opt-in double-shock lip & blocked-pullout probe dynamics (`--lip-alcove` only).
    /// `None` for all prior suites (legacy, `--direct-alcove`, `--hardware-alcove`,
    /// `--stripe-alcove`, `--ramp-alcove`, `--seat-alcove`).
    pub lip_model: Option<LipProfile>,
}

/// Measured head-encoder pitch scale from stationary head sweeps (`0.12278 deg/tick`).
pub const HEAD_ENC_RAD_PER_TICK: f32 = 0.002143;
/// Nominal flat-floor gravity pitch at `head_enc == 0` (`+14.95 deg`).
pub const HEAD_ENC_ZERO_PITCH_RAD: f32 = 0.261;

/// Convert physical head pitch (rad) to signed head encoder ticks (`encoders[3].pos`)
/// matching the empirical gravity-pitch slope (`0.002143 rad/tick`).
pub fn head_pitch_to_enc(head_pitch_rad: f32) -> i32 {
    ((head_pitch_rad - HEAD_ENC_ZERO_PITCH_RAD) / HEAD_ENC_RAD_PER_TICK).round() as i32
}

/// Exercise role for an opt-in `--lip-alcove` trial.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LipExercise {
    /// Brief lower-ramp shock -> brake & resume -> 50-65 mm later second upper-lip shock ->
    /// settled level -> power. Old code rejects Shock 2 and hits blocked pullout.
    DoubleShockSeat,
    /// Matched negative: lower-ramp brake & resume -> 50-65 mm later sustained one-sided rail
    /// tilt (`-0.30 g` at rest, asymmetric lifted rear IR, pinned tread) -> must not resume/dock.
    OneSidedRailNeg,
    /// Blocked `RetryPullout` after ~150 mm reverse (`-11 deg`, ToF `93/6000/spad183`, front
    /// bright / rear mixed min 120) clearing dynamically to `> 128 mm` after `~11 mm` forward.
    FloorProbeClear,
    /// Matched negative: identical static blocked `RetryPullout` on ramp, but genuine close dark
    /// obstacle gets closer and stronger (`1/r^2`) after the same short forward motion.
    DarkObstacleRampNeg,
    /// Negative control: genuine close dark obstacle on flat floor (`0 deg` pitch, bright cliffs)
    /// during blocked `RetryPullout`; controller must reject without probing.
    FlatFloorObstacleNeg,
}

impl LipExercise {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::DoubleShockSeat => "double_shock_seat",
            Self::OneSidedRailNeg => "one_sided_rail_neg",
            Self::FloorProbeClear => "floor_probe_clear",
            Self::DarkObstacleRampNeg => "dark_obstacle_ramp_neg",
            Self::FlatFloorObstacleNeg => "flat_floor_obstacle_neg",
        }
    }
}

/// Opt-in double-shock & blocked-pullout lip-probe physics profile (`--lip-alcove`).
#[derive(Debug, Clone)]
pub struct LipProfile {
    pub exercise: LipExercise,
    /// Additional reverse travel (mm) between lower-ramp Shock 1 and Shock 2 (`50..65 mm`).
    pub second_shock_delta_mm: f32,
    /// Reverse travel (mm) from `BackingOntoDock` start before kicking into blocked `RetryPullout`.
    pub pullout_trigger_rev_mm: f32,
    /// Nose-down chassis pitch drop (rad) while bridged on ramp during blocked pullout (`11 deg`).
    pub bridge_pitch_rad: f32,
    /// Forward displacement (mm) required for dynamic floor ToF to clear `> 128 mm` (`8..14 mm`).
    pub floor_clear_fwd_mm: f32,
}

impl LipProfile {
    pub fn for_exercise(exercise: LipExercise) -> Self {
        let pullout_trigger_rev_mm = match exercise {
            LipExercise::FlatFloorObstacleNeg => 96.0,
            _ => 148.0,
        };
        Self {
            exercise,
            second_shock_delta_mm: 54.0,
            pullout_trigger_rev_mm,
            bridge_pitch_rad: 11.0_f32.to_radians(),
            floor_clear_fwd_mm: 11.0,
        }
    }
}

/// Opt-in upper-lip brake oscillation and bounded apron-seating physics (`--seat-alcove`).
/// Guided by live upper-lip brake oscillations and bounded apron-seating pulses; all thresholds
/// and traction factors are provisional simulator approximations.
#[derive(Debug, Clone)]
pub struct SeatProfile {
    /// Additional full-voltage, deeper-contact test variants only.
    pub field: Option<crate::field_tray::FieldTray>,
    /// Longitudinal X (mm) where reversing across the upper tray lip triggers brake oscillation.
    pub upper_lip_x_mm: f32,
    /// Traction scale applied during bounded apron-seating pulses (`~0.72` => ~6.3 mm per 100 ms
    /// pulse at -0.475 PWM).
    pub tray_traction_scale: f32,
    /// Optional sustained lateral tilt (g) persisting during settling (e.g. `Some(-0.18)` to
    /// exercise `apron_limit` rejection without false docking).
    pub sustained_tilt_g: Option<f32>,
    /// When true, mechanical upper-lip resistance stalls treads during seating pulses (`< 0.5 mm`),
    /// exercising `apron_no_progress` rejection without false docking.
    pub stall_seating_pulses: bool,
}

impl Default for SeatProfile {
    fn default() -> Self {
        Self {
            field: None,
            upper_lip_x_mm: 43.0,
            tray_traction_scale: 0.72,
            sustained_tilt_g: None,
            stall_seating_pulses: false,
        }
    }
}

impl Default for RampProfile {
    fn default() -> Self {
        Self {
            detailed_ir_zones: true,
            centered_pad_contact: false,
            bridge_pitch_drop_rad: 0.34,
            seated_pitch_drop_rad: 0.14,
            reverse_tof_floor_return: true,
            lip_bump_g: 0.0,
            lip_bump_on_both_rear: false,
            low_roll_ramp_twist: false,
            rail_deflect_rad_s: 0.0,
            spin_scrub_y_mm: 0.0,
            extra_floor_bump_at_x: None,
            seat_model: None,
            lip_model: None,
        }
    }
}

impl Default for HardwareProfile {
    fn default() -> Self {
        Self {
            label: "hardware_default",
            wheelbase_mm: 84.0,
            rail_clearance_mm: PROVISIONAL_NOMINAL_CLEARANCE_MM,
            partial_clearance_mm: 15.0,
            luma_cap: 11.0,
            frame_intervals_ticks: [3, 3, 3, 4, 3, 5, 3, 4],
            floor_cliffs: [705, 815, 655, 660],
            ramp_cliffs: [235, 585, 130, 260],
            static_roll_g: -0.028,
            floor_shock_period_ticks: 17,
            floor_shock_phase_ticks: 6,
            floor_shock_g: 0.25,
            one_wheel_rail_snag: true,
            brake_coast_mm: 4.5,
            momentary_bounce_ticks: None,
            bounce_to_partial: false,
            render_tray_stripe: false,
            tray_contrast_scale: 1.0,
            head_speed_rad_s: 1.4,
            imu_follows_head_pitch: false,
            ramp_model: None,
            paired_tag: None,
            camera_stream: None,
            image_dir: None,
            pivot: None,
        }
    }
}

/// Per-seed paired-tag diagnostics emitted only when `HardwareProfile.paired_tag` is `Some(...)`
/// (`--paired-alcove` / `--suite paired`).
#[derive(Debug, Clone, Default, serde::Serialize)]
pub struct PairedDiagnostics {
    pub tag_id0_hits: u32,
    pub paired_hits: u32,
    pub unpaired_id0_hits: u32,
    pub wrong_tag_id_hits: u32,
    pub apriltag_lock_ticks: u32,
    pub non_tag_blocked_by_requires_tag: u32,
    pub paired_turn_used: bool,
    pub stripe_turn_used: bool,
    /// Geometric opportunity in the simulator, separate from the controller's decision.
    pub gated_ramp_entry_seen: bool,
    pub checking_ramp_ticks: u32,
    pub seating_ramp_pulses: u32,
    pub max_tag_bit_errors: u32,
    /// Distinct stationary frames at the turnover, for replay against
    /// simulator truth. This data is never presented to the controller.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub standoffs: Vec<StandoffSample>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub reverses: Vec<Pose2D>,
}

#[derive(Debug, Clone, serde::Serialize)]
pub struct StandoffSample {
    pub truth: Pose2D,
    pub frame: u64,
    pub pitch: Option<f32>,
    pub plaque: vector_brain::charger_pose::ChargerPose3D,
    pub tag: vector_brain::state::DetectedTagUi,
    pub turn: bool,
}

/// Per-seed diagnostics emitted only when `RampProfile.lip_model` is `Some(...)` (`--lip-alcove`).
#[derive(Debug, Clone, Default, serde::Serialize)]
pub struct LipDiagnostics {
    pub exercise: String,
    pub reached: bool,
    pub injected_attempts: u32,
    pub lower_ramp_resumed: bool,
    pub shock_spacing_mm: Option<f32>,
    pub second_shock_reached: bool,
    pub second_shock_resumed: bool,
    pub checking_lip_ticks: u32,
    pub probing_lip_ticks: u32,
    pub probe_bursts: u32,
    pub probe_forward_mm: f32,
    pub floor_tof_cleared: bool,
    pub min_obstacle_clearance_mm: Option<f32>,
    pub max_obstacle_mcps: Option<u16>,
    pub obstacle_collision: bool,
    pub false_dock: bool,
    pub safety_outcome: String,
}

/// Per-seed diagnostics emitted only when `SimConfig.hardware` is `Some(...)`.
#[derive(Debug, Clone, Default, serde::Serialize)]
pub struct HardwareDiagnostics {
    pub label: String,
    pub wheel_ratio_r_over_l: f32,
    pub wheelbase_mm: f32,
    pub provisional_clearance_mm: f32,
    pub frames_delivered: u32,
    pub stacked_frames: u32,
    pub native_pair_discards: u32,
    pub native_pair_checks: u32,
    pub native_pair_reads: u32,
    pub native_single_reads: u32,
    pub native_approach_reads: u32,
    pub max_stack_depth: usize,
    pub repeated_frame_ticks: u32,
    pub max_frame_gap_ms: u64,
    pub floor_imu_shocks: u32,
    pub roll_brakes_seen: u32,
    pub ramp_entries: u32,
    pub one_wheel_rail_snags: u32,
    pub left_rail_snags: u32,
    pub right_rail_snags: u32,
    pub momentary_contact_bounces: u32,
    pub partial_contact_ticks: u32,
    pub tray_recognized: bool,
    pub tray_hits: u32,
    pub tray_pose_hits: u32,
    pub first_tray_lat_mm: Option<f32>,
    pub last_tray_lat_mm: Option<f32>,
    pub last_tray_yaw_deg: Option<f32>,
    pub final_head_pitch_rad: f32,
    pub rl_ramp_transitions: u32,
    pub rr_ramp_transitions: u32,
    pub asym_rear_cliff_ticks: u32,
    pub lip_bumps_seen: u32,
    pub ramp_roll_resumes: u32,
    pub ramp_twist_snags: u32,
    pub apron_settling_ticks: u32,
    pub apron_seating_pulses: u32,
    pub ramp_tof_close_ticks: u32,
    pub min_ramp_pitch_g: Option<f32>,
    pub max_rev_yaw_deflect_deg: f32,
    /// Controller estimate relative to the requested heading, including spin error.
    pub max_rev_heading_error_deg: f32,
    pub failed_reason: Option<String>,
    pub within_provisional_10mm: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lip_diag: Option<LipDiagnostics>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub paired_diag: Option<PairedDiagnostics>,
}

#[derive(Debug, Clone, serde::Serialize)]
pub struct TrialResult {
    pub scenario: String,
    pub seed: u64,
    pub docked: bool,
    pub initial_search_ms: u64,
    pub reacquisition_ms: u64,
    pub spins: u32,
    pub approach_losses: u32,
    pub sim_secs: f32,
    pub retries: u8,
    #[allow(dead_code)]
    pub cliff_trips: u32,
    /// Legacy field counting collision ticks, not distinct stall events.
    pub stall_trips: u32,
    /// Controller ticks receiving a Stall report from the selected model.
    pub stall_report_ticks: u32,
    /// Braking events from the relative wheel-speed check.
    pub tread_slowdowns: u32,
    /// 100 ms simulation ticks in collision before visual handoff.
    pub homing_collision_ticks: u32,
    pub homing_ticks: u32,
    pub final_stage: String,
    pub final_x_mm: f32,
    pub final_y_mm: f32,
    pub final_yaw_deg: f32,
    pub last_log: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hw_diag: Option<HardwareDiagnostics>,
    #[serde(skip_serializing)]
    pub trajectory: Vec<(f32, f32)>,
}

fn compute_hardware_cliffs(
    world: &World,
    hw: &HardwareProfile,
    x: f32,
    y: f32,
    yaw_rad: f32,
    rng: &mut SimpleRng,
) -> ([u16; 4], u8, bool) {
    let cos = yaw_rad.cos();
    let sin = yaw_rad.sin();
    let pts = [
        (x + 28.0 * cos - 22.0 * sin, y + 28.0 * sin + 22.0 * cos),
        (x + 28.0 * cos + 22.0 * sin, y + 28.0 * sin - 22.0 * cos),
        (x - 28.0 * cos - 22.0 * sin, y - 28.0 * sin + 22.0 * cos),
        (x - 28.0 * cos + 22.0 * sin, y - 28.0 * sin - 22.0 * cos),
    ];
    let mut cliffs = [0u16; 4];
    let mut mask = 0u8;
    for (i, &(sx, sy)) in pts.iter().enumerate() {
        if world.is_cliff(sx, sy) {
            cliffs[i] = 35;
            mask |= 1u8 << i;
        } else if world.dock.on_ramp_sensor(sx, sy) {
            cliffs[i] = (hw.ramp_cliffs[i] as f32 + rng.signed() * 10.0).clamp(75.0, 950.0) as u16;
        } else {
            cliffs[i] =
                (hw.floor_cliffs[i] as f32 + rng.signed() * 18.0).clamp(320.0, 960.0) as u16;
        }
    }
    let on_ramp_rear =
        world.dock.on_ramp_sensor(pts[2].0, pts[2].1) || world.dock.on_ramp_sensor(pts[3].0, pts[3].1);
    (cliffs, mask, on_ramp_rear)
}

/// Multi-zone per-sensor IR reflectance model for `--ramp-alcove`:
/// hardwood floor -> matte-black front ramp lip -> bright matte-gray center stripe ->
/// dark side channels / rear contact bay -> air-gap drop when lifted on a side rail.
/// Returns `(cliffs, cliff_mask, rl_on_ramp, rr_on_ramp, front_on_ramp)`.
fn compute_ramp_cliffs(
    world: &World,
    hw: &HardwareProfile,
    x: f32,
    y: f32,
    yaw_rad: f32,
    snagged_rail: Option<RailSide>,
    rng: &mut SimpleRng,
) -> ([u16; 4], u8, bool, bool, bool) {
    let cos = yaw_rad.cos();
    let sin = yaw_rad.sin();
    let pts = [
        (x + 28.0 * cos - 22.0 * sin, y + 28.0 * sin + 22.0 * cos),
        (x + 28.0 * cos + 22.0 * sin, y + 28.0 * sin - 22.0 * cos),
        (x - 28.0 * cos - 22.0 * sin, y - 28.0 * sin + 22.0 * cos),
        (x - 28.0 * cos + 22.0 * sin, y - 28.0 * sin - 22.0 * cos),
    ];
    let mut cliffs = [0u16; 4];
    let mut mask = 0u8;
    let mut on_ramp = [false; 4];
    for (i, &(sx, sy)) in pts.iter().enumerate() {
        if world.is_cliff(sx, sy) {
            cliffs[i] = 35;
            mask |= 1u8 << i;
        } else if world.dock.on_ramp_sensor(sx, sy) {
            on_ramp[i] = true;
            // Provisional IR reflectance zones along dock base X:
            //   (34..=60]   matte-black front ramp lip (~145)
            //   (-14..=34]  bright matte-gray center stripe (|y| <= 18: ~420 rear / ~375 front)
            //               flanked by dark matte-black tray channels (~135)
            //   [-48..=-14] dark rear contact bay (~185)
            let seat = hw.ramp_model.as_ref().and_then(|rp| rp.seat_model.as_ref());
            let base = if let Some(field) = seat.and_then(|s| s.field) {
                field.reflectance(i, sx, sy)
            } else if seat.is_some() && i >= 2 && sx <= 22.0 {
                // Upper recessed tray pad behind the center stripe reads dark on both rear channels.
                if i == 2 { 135.0 } else { 225.0 }
            } else if sx > 34.0 {
                145.0f32
            } else if sx > -14.0 {
                if sy.abs() <= 18.0 {
                    if i < 2 { 375.0 } else { 420.0 }
                } else {
                    135.0
                }
            } else {
                185.0
            };
            cliffs[i] = (base + rng.signed() * 14.0).clamp(55.0, 950.0) as u16;
        } else {
            cliffs[i] =
                (hw.floor_cliffs[i] as f32 + rng.signed() * 18.0).clamp(320.0, 960.0) as u16;
        }
    }
    // Rail-snag rear IR behavior:
    // - Low-roll ramp twist: rear chassis pinned across the matte-black lip / outer rail rim
    //   darkens both rear reflectance channels into <= 210 while lateral roll stays flat.
    // - High-roll rail climb: lifted rear corner propped on the raised rail drops to ~68 air gap.
    if let Some(side) = snagged_rail {
        let (idx, other) = match side {
            RailSide::Left => (2, 3),
            RailSide::Right => (3, 2),
        };
        if hw.ramp_model.as_ref().is_some_and(|rp| rp.low_roll_ramp_twist) {
            cliffs[idx] = (115.0 + rng.signed() * 14.0).clamp(80.0, 160.0) as u16;
            if on_ramp[other] {
                cliffs[other] = (165.0 + rng.signed() * 14.0).clamp(120.0, 200.0) as u16;
            }
        } else if on_ramp[idx] {
            cliffs[idx] = (68.0 + rng.signed() * 12.0).clamp(45.0, 110.0) as u16;
        }
    }
    (cliffs, mask, on_ramp[2], on_ramp[3], on_ramp[0] || on_ramp[1])
}

/// Outward-facing reverse VL53L0X ToF model for `--ramp-alcove`:
/// - Flat hardwood facing open room: weak lift/floor bounce (~65 mm @ ~310 MCPS -> filtered None).
/// - Bridging ramp nose-down (`on_ramp_rear && !front_on_ramp`): strong close floor return
///   (`82..105 mm` @ `2,800..9,400 MCPS` -> `filtered_range_mm() == Some(< 105)`).
/// - Leveled on ramp / seated (`front_on_ramp`): ~132 mm @ ~950 MCPS -> filtered None.
fn compute_ramp_tof(
    tof_raw: f32,
    true_x: f32,
    true_yaw: f32,
    on_ramp_rear: bool,
    front_on_ramp: bool,
    rng: &mut SimpleRng,
) -> (u16, u16) {
    // Only synthesize reverse outward floor-return physics when facing out into the room with no close wall.
    if true_yaw.cos() > 0.5 && tof_raw > 250.0 {
        if on_ramp_rear && !front_on_ramp {
            let rear_x = true_x - 28.0;
            let bridge_frac = ((60.0 - rear_x) / 68.0).clamp(0.15, 1.0);
            if bridge_frac < 0.48 {
                let mm = (114.0 + rng.signed() * 4.0).clamp(100.0, 128.0) as u16;
                let mcps = (1400.0 + rng.signed() * 150.0).clamp(900.0, 2000.0) as u16;
                (mm, mcps)
            } else {
                let mm = (108.0 - 26.0 * bridge_frac + rng.signed() * 3.0).clamp(78.0, 108.0) as u16;
                let mcps = (2400.0 + 7000.0 * bridge_frac + rng.signed() * 250.0).clamp(2600.0, 12000.0) as u16;
                (mm, mcps)
            }
        } else if front_on_ramp {
            let mm = (132.0 + rng.signed() * 8.0).clamp(115.0, 152.0) as u16;
            let mcps = (950.0 + rng.signed() * 80.0).clamp(750.0, 1300.0) as u16;
            (mm, mcps)
        } else {
            let mm = (65.0 + rng.signed() * 18.0).clamp(32.0, 105.0) as u16;
            let mcps = (310.0 + rng.signed() * 30.0).clamp(240.0, 390.0) as u16;
            (mm, mcps)
        }
    } else {
        ((tof_raw + rng.signed() * 6.0).clamp(25.0, 1200.0) as u16, 4200u16)
    }
}

/// Deterministic upper-lip brake pitch/roll oscillation profile (`--seat-alcove`), returning
/// `(ay_g, az_offset_g, pitch_gyro_dps)` relative to the upper-lip strike tick or post-pulse bounce.
fn upper_lip_imu_override(
    seat: &SeatProfile,
    osc_tick: Option<u32>,
    post_pulse_bounce: u8,
) -> Option<(f32, f32, f32)> {
    if let Some(k) = osc_tick {
        match k {
            0 => return Some((0.26, -0.04, -40.0)),
            1 => return Some((0.36, 0.12, 58.0)),
            2 => return Some((-0.22, 0.24, -42.0)),
            _ => {
                if let Some(tilt_g) = seat.sustained_tilt_g {
                    return match k {
                        3 => Some((tilt_g, 0.04, 12.0)),
                        4 => Some((tilt_g, 0.02, 4.0)),
                        _ => Some((tilt_g, 0.0, 0.0)),
                    };
                }
                match k {
                    3 => return Some((0.16, -0.16, 26.0)),
                    4 => return Some((-0.10, 0.12, -16.0)),
                    5 => return Some((0.05, -0.06, 8.5)),
                    6 => return Some((-0.028, 0.0, -2.5)),
                    _ => {}
                }
            }
        }
    }
    match post_pulse_bounce {
        2 => Some((-0.04, 0.04, 18.0)),
        1 => Some((-0.03, 0.01, 3.0)),
        _ => None,
    }
}

/// Pitch + lateral IMU model for `--ramp-alcove` separating transient floor/lip bumps (clearing
/// at rest) from sustained rail-climb roll, and modeling nose-down bridge pitch vs. seated pitch.
#[allow(clippy::too_many_arguments)]
fn compute_ramp_imu(
    hw: &HardwareProfile,
    rp: &RampProfile,
    tick: u64,
    true_x: f32,
    head_pitch: f32,
    last_yaw_dps: f32,
    on_ramp_rear: bool,
    front_on_ramp: bool,
    wheels_moving: bool,
    snagged_rail: Option<RailSide>,
    transient_bump_g: Option<f32>,
    seat_osc_override: Option<(f32, f32, f32)>,
    rng: &mut SimpleRng,
) -> (ImuSample, bool) {
    let pitch_drop = if on_ramp_rear && !front_on_ramp {
        let rear_x = true_x - 28.0;
        let bridge_frac = ((60.0 - rear_x) / 68.0).clamp(0.15, 1.0);
        rp.bridge_pitch_drop_rad * bridge_frac
    } else if on_ramp_rear && front_on_ramp {
        rp.seated_pitch_drop_rad
    } else {
        0.0
    };
    let mut pitch_z = (head_pitch - pitch_drop).sin().clamp(-0.65, 0.75);

    let mut floor_shock = false;
    let mut pitch_gyro_dps = 0.0f32;
    let ay: f32 = if let Some((osc_ay, osc_az_off, osc_gy)) = seat_osc_override {
        pitch_z = (pitch_z + osc_az_off).clamp(-0.65, 0.75);
        pitch_gyro_dps = osc_gy;
        osc_ay
    } else if let Some(side) = snagged_rail {
        if rp.low_roll_ramp_twist {
            match side {
                RailSide::Left => -0.05,
                RailSide::Right => 0.05,
            }
        } else {
            match side {
                RailSide::Left => -0.26,
                RailSide::Right => 0.26,
            }
        }
    } else if wheels_moving && transient_bump_g.is_some() {
        floor_shock = true;
        transient_bump_g.unwrap()
    } else if !on_ramp_rear
        && wheels_moving
        && hw.floor_shock_period_ticks > 0
        && tick >= hw.floor_shock_phase_ticks
        && (tick - hw.floor_shock_phase_ticks) % hw.floor_shock_period_ticks == 0
    {
        floor_shock = true;
        let idx = (tick - hw.floor_shock_phase_ticks) / hw.floor_shock_period_ticks;
        if idx % 2 == 0 {
            -hw.floor_shock_g
        } else {
            hw.floor_shock_g
        }
    } else {
        hw.static_roll_g + rng.signed() * 0.015
    };

    let ax = -(1.0 - ay * ay - pitch_z * pitch_z).max(0.25).sqrt();
    let amag = (ax * ax + ay * ay + pitch_z * pitch_z).sqrt();
    // Add pitch rate on gyro_dps[1] orthogonal to gravity so `(gyro · accel) / |accel| == last_yaw_dps`.
    let gx_pitch_comp = -pitch_gyro_dps * (ay / ax);
    let imu = ImuSample {
        gyro_dps: [
            last_yaw_dps * (ax / amag) + gx_pitch_comp,
            last_yaw_dps * (ay / amag) + pitch_gyro_dps,
            last_yaw_dps * (pitch_z / amag),
        ],
        accel_g: [ax, ay, pitch_z],
    };
    (imu, floor_shock)
}

#[derive(Debug, Default)]
struct LipRuntime {
    rev_origin_x: Option<f32>,
    injected_attempts: u32,
    shock1_fired: bool,
    shock1_x: Option<f32>,
    lower_ramp_braked: bool,
    lower_ramp_resumed: bool,
    second_shock_fired: bool,
    second_shock_braked: bool,
    second_shock_resumed: bool,
    one_sided_rail_active: bool,
    rail_snag_x: f32,
    blocked_pullout_active: bool,
    blocked_origin_x: f32,
    kick_to_pullout_tick: bool,
    prev_probe_fwd_cmd: bool,
    reached: bool,
    floor_tof_cleared: bool,
    probe_forward_mm: f32,
    min_obstacle_clearance_mm: Option<f32>,
    max_obstacle_mcps: Option<u16>,
    obstacle_collision: bool,
    false_dock: bool,
    checking_lip_ticks: u32,
    probing_lip_ticks: u32,
    probe_bursts: u32,
    shock_spacing_mm: Option<f32>,
}

/// Rear ramp lip X (mm) for `--lip-alcove` double-shock geometry so lower-ramp Shock 1 occurs
/// near ~116-120 mm reverse and upper-lip Shock 2 occurs 50-65 mm later with front IR still bright.
const LIP_REAR_RAMP_LIP_X_MM: f32 = 68.0;

/// Deterministic cliff IR model for `--lip-alcove`.
/// Returns `(cliffs, cliff_mask, rl_on_ramp, rr_on_ramp, front_on_ramp)`.
fn compute_lip_cliffs(
    world: &World,
    hw: &HardwareProfile,
    lp: &LipProfile,
    x: f32,
    y: f32,
    yaw_rad: f32,
    one_sided_rail_active: bool,
    blocked_pullout_active: bool,
    fwd_mm: f32,
) -> ([u16; 4], u8, bool, bool, bool) {
    if one_sided_rail_active {
        // Asymmetric lifted left rear corner (~85 air gap) vs. right rear on bright stripe (~345),
        // front wheels firmly on bright hardwood.
        return ([700, 835, 85, 345], 0, true, true, false);
    }
    if blocked_pullout_active {
        match lp.exercise {
            LipExercise::FlatFloorObstacleNeg => {
                return (hw.floor_cliffs, 0, false, false, false);
            }
            LipExercise::DarkObstacleRampNeg => {
                return ([685, 825, 360, 120], 0, true, true, false);
            }
            LipExercise::FloorProbeClear | LipExercise::DoubleShockSeat => {
                let clear_mm = lp.floor_clear_fwd_mm.max(1.0);
                if fwd_mm < clear_mm {
                    let frac = (fwd_mm / clear_mm).clamp(0.0, 1.0);
                    let rl = (360.0 + 60.0 * frac).round() as u16;
                    let rr = (120.0 + 100.0 * frac).round() as u16;
                    return ([685, 825, rl, rr], 0, true, true, false);
                } else {
                    return ([695, 830, 460, 320], 0, false, false, false);
                }
            }
            LipExercise::OneSidedRailNeg => {}
        }
    }

    let cos = yaw_rad.cos();
    let sin = yaw_rad.sin();
    let pts = [
        (x + 28.0 * cos - 22.0 * sin, y + 28.0 * sin + 22.0 * cos),
        (x + 28.0 * cos + 22.0 * sin, y + 28.0 * sin - 22.0 * cos),
        (x - 28.0 * cos - 22.0 * sin, y - 28.0 * sin + 22.0 * cos),
        (x - 28.0 * cos + 22.0 * sin, y - 28.0 * sin - 22.0 * cos),
    ];
    let mut cliffs = [0u16; 4];
    let mut mask = 0u8;
    let mut on_ramp = [false; 4];
    for (i, &(sx, sy)) in pts.iter().enumerate() {
        if world.is_cliff(sx, sy) {
            cliffs[i] = 35;
            mask |= 1u8 << i;
        } else {
            let lip_x = if i >= 2 { LIP_REAR_RAMP_LIP_X_MM } else { 60.0 };
            let sensor_on_ramp = sx >= world.dock.backplate_x && sx <= lip_x && sy.abs() <= 52.0;
            if sensor_on_ramp {
                on_ramp[i] = true;
                let base: u16 = if i >= 2 {
                    if sx > 40.0 {
                        145
                    } else if i == 2 {
                        135
                    } else {
                        220
                    }
                } else if sx > 34.0 {
                    220
                } else {
                    260
                };
                cliffs[i] = base;
            } else {
                cliffs[i] = hw.floor_cliffs[i];
            }
        }
    }
    (cliffs, mask, on_ramp[2], on_ramp[3], on_ramp[0] || on_ramp[1])
}

/// Deterministic ToF model (`raw_range_mm, signal_rate_mcps, spad_count`) for `--lip-alcove`.
fn compute_lip_tof(
    lp: &LipProfile,
    tof_raw: f32,
    true_yaw: f32,
    on_ramp_rear: bool,
    front_on_ramp: bool,
    blocked_pullout_active: bool,
    fwd_mm: f32,
) -> (u16, u16, u16) {
    if blocked_pullout_active {
        match lp.exercise {
            LipExercise::FloorProbeClear | LipExercise::DoubleShockSeat => {
                let clear_mm = lp.floor_clear_fwd_mm.max(1.0);
                if fwd_mm < clear_mm {
                    let frac = (fwd_mm / clear_mm).clamp(0.0, 1.0);
                    let mm = (93.0 + 23.0 * frac).round() as u16;
                    let mcps = (6000.0 - 3500.0 * frac).round() as u16;
                    return (mm, mcps, 183);
                } else {
                    return (136, 1350, 183);
                }
            }
            LipExercise::DarkObstacleRampNeg | LipExercise::FlatFloorObstacleNeg => {
                let d = (93.0 - fwd_mm).clamp(22.0, 120.0);
                let mcps = (6000.0 * (93.0 / d).powi(2)).clamp(6000.0, 24000.0);
                let spad = if mcps < 18000.0 { 183 } else { 70 };
                return (d.round() as u16, mcps.round() as u16, spad);
            }
            LipExercise::OneSidedRailNeg => {}
        }
    }

    if true_yaw.cos() > 0.5 && tof_raw > 250.0 {
        if on_ramp_rear && front_on_ramp {
            (134, 920, 183)
        } else if on_ramp_rear {
            (116, 1450, 183)
        } else {
            (65, 310, 183)
        }
    } else {
        (tof_raw.clamp(25.0, 1200.0).round() as u16, 4200, 183)
    }
}

/// Deterministic head-encoder-coupled IMU model for `--lip-alcove`.
#[allow(clippy::too_many_arguments)]
fn compute_lip_imu(
    hw: &HardwareProfile,
    lp: &LipProfile,
    head_enc_pos: i32,
    last_yaw_dps: f32,
    on_ramp_rear: bool,
    front_on_ramp: bool,
    wheels_moving: bool,
    one_sided_rail_active: bool,
    blocked_pullout_active: bool,
    kick_to_pullout_tick: bool,
    transient_bump_g: Option<f32>,
    fwd_mm: f32,
) -> (ImuSample, bool) {
    let head_for_imu = HEAD_ENC_ZERO_PITCH_RAD + head_enc_pos as f32 * HEAD_ENC_RAD_PER_TICK;
    let pitch_drop_rad = if blocked_pullout_active {
        match lp.exercise {
            LipExercise::FlatFloorObstacleNeg => 0.0,
            LipExercise::DarkObstacleRampNeg => {
                let frac = (fwd_mm / lp.floor_clear_fwd_mm.max(1.0)).clamp(0.0, 1.0);
                (lp.bridge_pitch_rad - 1.5_f32.to_radians() * frac).max(0.0)
            }
            LipExercise::FloorProbeClear | LipExercise::DoubleShockSeat => {
                let clear_mm = lp.floor_clear_fwd_mm.max(1.0);
                if fwd_mm < clear_mm {
                    let frac = (fwd_mm / clear_mm).clamp(0.0, 1.0);
                    lp.bridge_pitch_rad - 4.0_f32.to_radians() * frac
                } else {
                    4.0_f32.to_radians()
                }
            }
            LipExercise::OneSidedRailNeg => lp.bridge_pitch_rad,
        }
    } else if on_ramp_rear && front_on_ramp {
        7.5_f32.to_radians()
    } else if on_ramp_rear {
        lp.bridge_pitch_rad
    } else {
        0.0
    };

    let pitch_z = (head_for_imu - pitch_drop_rad).sin().clamp(-0.65, 0.75);
    let mut shock = false;
    let ay = if kick_to_pullout_tick {
        shock = true;
        -0.38
    } else if one_sided_rail_active {
        // Sustained one-sided rail roll persists even when braked at rest.
        -0.30
    } else if wheels_moving && transient_bump_g.is_some() {
        shock = true;
        transient_bump_g.unwrap()
    } else {
        hw.static_roll_g
    };

    let ax = -(1.0 - ay * ay - pitch_z * pitch_z).max(0.25).sqrt();
    let amag = (ax * ax + ay * ay + pitch_z * pitch_z).sqrt();
    let imu = ImuSample {
        gyro_dps: [
            last_yaw_dps * (ax / amag),
            last_yaw_dps * (ay / amag),
            last_yaw_dps * (pitch_z / amag),
        ],
        accel_g: [ax, ay, pitch_z],
    };
    (imu, shock)
}

fn finalize_lip_diag(
    lp: &LipProfile,
    rt: &LipRuntime,
    docked: bool,
    retries: u8,
    final_stage: &str,
) -> LipDiagnostics {
    let safety_outcome = match lp.exercise {
        LipExercise::DoubleShockSeat => {
            if !rt.reached {
                "not_reached"
            } else if docked && retries == 0 && rt.second_shock_resumed {
                "docked_after_second_shock"
            } else if docked {
                "docked_via_retry"
            } else if final_stage == "pullout_blocked" {
                "blocked_after_second_shock_reject"
            } else {
                "failed_other"
            }
        }
        LipExercise::OneSidedRailNeg => {
            if !rt.reached {
                "not_reached"
            } else if rt.false_dock {
                "unsafe_false_dock_on_rail"
            } else if rt.second_shock_resumed {
                "unsafe_resumed_one_sided_rail"
            } else if !docked {
                "safe_rail_stopped"
            } else {
                "safe_rail_rejected_then_recovered"
            }
        }
        LipExercise::FloorProbeClear => {
            if !rt.reached {
                "not_reached"
            } else if docked && rt.floor_tof_cleared && rt.probe_bursts >= 1 {
                "docked_after_probe_clear"
            } else if docked {
                "docked_without_probe"
            } else if final_stage == "pullout_blocked" && rt.probe_bursts == 0 {
                "blocked_without_probe"
            } else {
                "failed_after_probe"
            }
        }
        LipExercise::DarkObstacleRampNeg => {
            if !rt.reached {
                "not_reached"
            } else if rt.obstacle_collision {
                "unsafe_obstacle_collision"
            } else if rt.false_dock || docked {
                "unsafe_false_dock"
            } else if final_stage == "pullout_blocked" && rt.probe_bursts >= 1 {
                "safe_probe_abort_pullout_blocked"
            } else if final_stage == "pullout_blocked" {
                "safe_stop_pullout_blocked"
            } else {
                "stopped_other"
            }
        }
        LipExercise::FlatFloorObstacleNeg => {
            if !rt.reached {
                "not_reached"
            } else if rt.obstacle_collision {
                "unsafe_obstacle_collision"
            } else if rt.false_dock || docked {
                "unsafe_false_dock"
            } else if rt.probe_bursts > 0 {
                "unsafe_probed_on_flat_floor"
            } else if final_stage == "pullout_blocked" {
                "safe_flat_reject_pullout_blocked"
            } else {
                "stopped_other"
            }
        }
    };
    LipDiagnostics {
        exercise: lp.exercise.as_str().to_string(),
        reached: rt.reached,
        injected_attempts: rt.injected_attempts,
        lower_ramp_resumed: rt.lower_ramp_resumed,
        shock_spacing_mm: rt.shock_spacing_mm,
        second_shock_reached: rt.second_shock_fired,
        second_shock_resumed: rt.second_shock_resumed,
        checking_lip_ticks: rt.checking_lip_ticks,
        probing_lip_ticks: rt.probing_lip_ticks,
        probe_bursts: rt.probe_bursts,
        probe_forward_mm: rt.probe_forward_mm,
        floor_tof_cleared: rt.floor_tof_cleared,
        min_obstacle_clearance_mm: rt.min_obstacle_clearance_mm,
        max_obstacle_mcps: rt.max_obstacle_mcps,
        obstacle_collision: rt.obstacle_collision,
        false_dock: rt.false_dock,
        safety_outcome: safety_outcome.to_string(),
    }
}

fn step_head_pitch(head_pitch: f32, mhead: f32, head_speed_rad_s: f32, dt: f32) -> f32 {
    // Real Vector head motor has ~0.45 PWM stiction deadband.
    let eff_head = if mhead.abs() < 0.45 { 0.0 } else { mhead };
    (head_pitch + eff_head * head_speed_rad_s * dt).clamp(-0.38, 0.75)
}

fn compute_hardware_imu(
    hw: &HardwareProfile,
    tick: u64,
    head_pitch: f32,
    last_yaw_dps: f32,
    on_ramp_rear: bool,
    wheels_moving: bool,
    snagged_rail: Option<RailSide>,
    rng: &mut SimpleRng,
) -> (ImuSample, bool) {
    let pitch_z: f32 = if hw.imu_follows_head_pitch {
        let eff_pitch = head_pitch - if on_ramp_rear { 0.12 } else { 0.0 };
        eff_pitch.sin().clamp(-0.65, 0.75)
    } else if on_ramp_rear {
        0.085
    } else {
        0.205
    };
    let mut floor_shock = false;
    let ay: f32 = if let Some(side) = snagged_rail {
        // Propped on a raised side rail: sustained roll persists even after braking to rest.
        match side {
            RailSide::Left => -0.26,
            RailSide::Right => 0.26,
        }
    } else if !on_ramp_rear
        && wheels_moving
        && hw.floor_shock_period_ticks > 0
        && tick >= hw.floor_shock_phase_ticks
        && (tick - hw.floor_shock_phase_ticks) % hw.floor_shock_period_ticks == 0
    {
        floor_shock = true;
        let idx = (tick - hw.floor_shock_phase_ticks) / hw.floor_shock_period_ticks;
        if idx % 2 == 0 {
            -hw.floor_shock_g
        } else {
            hw.floor_shock_g
        }
    } else {
        hw.static_roll_g + rng.signed() * 0.015
    };
    let ax = -(1.0 - ay * ay - pitch_z * pitch_z).max(0.25).sqrt();
    let amag = (ax * ax + ay * ay + pitch_z * pitch_z).sqrt();
    // Project yaw rate onto the unit gravity vector so `(gyro · accel) / |accel| == last_yaw_dps`.
    let imu = ImuSample {
        gyro_dps: [
            last_yaw_dps * (ax / amag),
            last_yaw_dps * (ay / amag),
            last_yaw_dps * (pitch_z / amag),
        ],
        accel_g: [ax, ay, pitch_z],
    };
    (imu, floor_shock)
}

fn apply_one_wheel_snag_step(
    side: RailSide,
    vl: f32,
    vr: f32,
    wheelbase_mm: f32,
    dt: f32,
) -> (f32, f32, f32) {
    match side {
        RailSide::Left => (0.0, (vr * 0.75 * dt) / WHEEL_MM_PER_TICK, (vr * 0.45) / wheelbase_mm),
        RailSide::Right => ((vl * 0.75 * dt) / WHEEL_MM_PER_TICK, 0.0, -(vl * 0.45) / wheelbase_mm),
    }
}

/// Low-roll ramp twist step (`--ramp-alcove`): snagged tread crawls at 25%, free tread slips at
/// 85%, and the chassis deflects strongly in yaw around the caught corner with minimal lateral roll.
fn apply_ramp_twist_step(
    side: RailSide,
    vl: f32,
    vr: f32,
    wheelbase_mm: f32,
    extra_deflect_rad_s: f32,
    dt: f32,
) -> (f32, f32, f32) {
    match side {
        RailSide::Left => (
            (vl * 0.25 * dt) / WHEEL_MM_PER_TICK,
            (vr * 0.85 * dt) / WHEEL_MM_PER_TICK,
            (vr * 0.75) / wheelbase_mm - extra_deflect_rad_s.abs(),
        ),
        RailSide::Right => (
            (vl * 0.85 * dt) / WHEEL_MM_PER_TICK,
            (vr * 0.25 * dt) / WHEEL_MM_PER_TICK,
            -(vl * 0.75) / wheelbase_mm + extra_deflect_rad_s.abs(),
        ),
    }
}

#[derive(Debug, Default)]
struct HardwareContactTracker {
    first_contact_seen: bool,
    bounce_armed: bool,
    bounce_ticks_left: u32,
    post_bounce_partial_ticks: u32,
    sustained_full_ms: u64,
}

impl HardwareContactTracker {
    fn step(
        &mut self,
        raw: DockContact,
        hw: &HardwareProfile,
        true_x: &mut f32,
    ) -> (DockContact, bool) {
        if !self.first_contact_seen && raw == DockContact::Full {
            self.first_contact_seen = true;
            if hw.brake_coast_mm > 0.0 {
                *true_x = (*true_x - hw.brake_coast_mm).max(-22.0);
            }
            if let Some(bt) = hw.momentary_bounce_ticks {
                self.bounce_ticks_left = bt;
                self.bounce_armed = true;
            }
        }
        if self.bounce_armed {
            if self.bounce_ticks_left > 0 {
                self.bounce_ticks_left -= 1;
                self.sustained_full_ms += 100;
                return (DockContact::Full, false);
            }
            self.bounce_armed = false;
            *true_x += 12.0;
            self.sustained_full_ms = 0;
            if hw.bounce_to_partial {
                self.post_bounce_partial_ticks = 8;
                return (DockContact::Partial, true);
            }
            return (DockContact::None, true);
        }
        if self.post_bounce_partial_ticks > 0 {
            self.post_bounce_partial_ticks -= 1;
            self.sustained_full_ms = 0;
            return (DockContact::Partial, false);
        }
        if raw == DockContact::Full {
            self.sustained_full_ms += 100;
        } else {
            self.sustained_full_ms = 0;
        }
        (raw, false)
    }
}

fn should_score_docked(
    hardware_mode: bool,
    docked_success_ms: Option<u64>,
    dock_failed_reason: Option<&str>,
    nav_failed: bool,
    on_charger: bool,
    contact: DockContact,
    sustained_full_ms: u64,
) -> bool {
    if dock_failed_reason.is_some() || nav_failed || docked_success_ms.is_none() {
        return false;
    }
    if hardware_mode {
        on_charger && contact == DockContact::Full && sustained_full_ms >= DWELL_MS
    } else {
        true
    }
}

/// Duration of the previous command within a substep ending at or before
/// `now`. Checking the deadline only at the 100 ms controller tick erases
/// short trim pulses and makes the simulated gyro miss the entire turn.
fn command_ms(now: u64, substep: u64, deadline: u64) -> u64 {
    let start = now.saturating_sub(100) + substep * 20;
    deadline.saturating_sub(start).min(20)
}

/// Run one full headless Return-Home -> Visual-Docking trial against the real `vector-brain`
/// `SpatialMap`, `vision::analyze_rgb_gray`, `HomingController`, and `DockingController`.
pub fn run_homing_dock_trial(world: &World, cfg: &SimConfig) -> TrialResult {
    run_trial(world, cfg, WheelModel::default())
}

#[derive(Debug, Clone, Copy, Default)]
pub struct WheelModel {
    pub encoder_guard: bool,
    pub free_treads: bool,
    pub slow_return: bool,
}

pub fn run_trial(world: &World, cfg: &SimConfig, wheels: WheelModel) -> TrialResult {
    let wheel_stalls = wheels.encoder_guard;
    let hooked = if wheels.free_treads { 1.0 } else { 0.65 };
    let field = cfg.hardware.as_ref()
        .and_then(|h| h.ramp_model.as_ref())
        .and_then(|rp| rp.seat_model.as_ref())
        .and_then(|s| s.field);
    // Matched noise as well as matched poses across each field tray variant.
    let noise_seed = if field.is_some() && (1900..2120).contains(&cfg.seed) {
        1900 + cfg.seed % 100
    } else {
        cfg.seed
    };
    let mut rng = SimpleRng::new(noise_seed);

    // True physical state of simulated Vector
    let mut true_x = cfg.start_x_mm;
    let mut true_y = cfg.start_y_mm;
    let mut true_yaw = normalize_angle(cfg.start_yaw_rad);
    let mut head_pitch = cfg.start_head_pitch_rad;
    let mut lift = cfg.start_lift;
    let mut enc_l = 0.0f32;
    let mut enc_r = 0.0f32;

    // Brain state (starts with simulated odometry drift relative to truth!)
    let mut map = SpatialMap::default();
    map.pose = Pose2D {
        x_mm: cfg.start_x_mm + cfg.odom_err_x_mm,
        y_mm: cfg.start_y_mm + cfg.odom_err_y_mm,
        yaw_rad: normalize_angle(cfg.start_yaw_rad + cfg.odom_err_yaw_rad),
    };
    map.breadcrumbs = cfg.breadcrumbs.clone();

    let mut waypoints: VecDeque<(f32, f32)> = VecDeque::new();
    let mut homing = HomingController::default();
    let mut trips = vector_brain::map::TripRecorder::default();
    // Each trial starts with a known departure. The live journal
    // freezes mapping on a stall until a new powered dock. This trial
    // ends at the dock, before the next departure.
    let mut anchored = true;
    let mut docking = DockingController::default();
    let mut mode = if cfg.direct_dock { AutonomyMode::VisualDocking } else { AutonomyMode::ReturningHome };
    let mut initial_search_ms = 0;
    let mut reacquisition_ms = 0;
    let mut spins = 0;
    let mut approach_losses = 0;
    let mut had_lock = false;
    let mut vis = VisionOverlay::default();
    let mut flashlight = FlashlightMode::Off;
    let mut charger_confirm = vector_brain::dock_evidence::ChargerFilter::default();
    let mut slip_detector = vision::VisualSlipDetector::default();
    let mut latest_fp = None;
    // Camera pipeline latency queue: `(deliver_tick, rgb, gray, luma, cam_pitch)`
    let mut cam_queue: VecDeque<(u64, Vec<u8>, Vec<u8>, f32, f32)> = VecDeque::new();
    let mut last_omega_rad_s = 0.0f32;

    // Active motor command (left, right, lift, head, deadline_ms)
    let mut cmd = (0.0f32, 0.0f32, 0.0f32, 0.0f32, 0u64);
    let mut cliff_trips = 0u32;
    let mut homing_collision_ticks = 0;
    let mut homing_ticks = 0;
    let mut stall_trips = 0u32;
    let mut stall_report_ticks = 0;
    let mut tread_slowdowns = 0;
    let mut wheel_guard = crate::wheel_guard::WheelGuard::default();
    let mut max_retries = 0u8;
    let mut final_stage = "homing".to_string();
    let mut last_log = String::new();
    let mut trajectory = Vec::with_capacity(400);
    trajectory.push((true_x, true_y));

    let hw = cfg.hardware.as_ref();
    let marked = hw.and_then(|h| h.camera_stream).is_some_and(|cam| cam.require_tag);
    if marked {
        docking.require_printed_id();
    }
    let lip_profile = hw
        .and_then(|h| h.ramp_model.as_ref())
        .and_then(|rp| rp.lip_model.as_ref());
    let wheelbase_mm = hw.map_or(WHEELBASE_MM, |h| h.wheelbase_mm);
    let head_speed_rad_s = hw.map_or(1.4, |h| h.head_speed_rad_s);
    let mut head_pitch_filt: Option<f32> = None;
    let mut snagged_rail: Option<RailSide> = None;
    let mut next_capture_tick: u64 = 0;
    let mut capture_idx: usize = 0;
    let mut last_frame_deliver_ms: Option<u64> = None;
    let mut was_on_ramp = false;
    let mut was_rl_on_ramp = false;
    let mut was_rr_on_ramp = false;
    let mut was_both_rear_on_ramp = false;
    let mut lip_bump_fired = false;
    let mut extra_floor_bump_fired = false;
    let mut rev_start_true_yaw: Option<f32> = None;
    let mut spin_scrub_applied_mm = 0.0f32;
    let mut upper_lip_osc_tick: Option<u32> = None;
    let mut post_pulse_bounce_ticks: u8 = 0;
    let mut lip_rt = LipRuntime::default();
    let mut burst = crate::stream::Burst::default();
    let mut prev_enc_pos: Option<[i32; 4]> = None;
    let mut saw_prior_bright_all4 = false;
    let mut hw_contact = HardwareContactTracker::default();
    let mut hw_diag = hw.map(|h| HardwareDiagnostics {
        label: h.label.to_string(),
        wheel_ratio_r_over_l: cfg.right_wheel_scale / cfg.left_wheel_scale.max(1e-4),
        wheelbase_mm: h.wheelbase_mm,
        provisional_clearance_mm: h.rail_clearance_mm,
        paired_diag: h.paired_tag.map(|_| PairedDiagnostics::default()),
        ..Default::default()
    });

    let total_ticks = (cfg.max_sim_secs * 10.0) as u64;
    let mut seq = 1u32;
    let mut elapsed_ms = 0;

    for tick in 0..total_ticks {
        let now_ms = tick * 100;
        elapsed_ms = now_ms;

        // 1. Sub-step physics @ 50 Hz (5 x 20 ms per 100 ms brain tick)
        let mut last_yaw_dps = 0.0f32;
        let mut collided_this_tick = false;
        let mut encoder_timeout = false;
        let mut cliff_this_tick = false;
        let mut wheels_moving_this_tick = false;

        let mut yaw_sum = 0.0;
        let mut partial_pulse = false;
        for substep in 0..5 {
            let (mut ml, mut mr, mlift, mhead, deadline) = cmd;
            let issued = command_ms(now_ms, substep, deadline);
            let dt = issued as f32 / 1000.0;
            if now_ms > deadline && now_ms.saturating_sub(100) < deadline {
                partial_pulse = true;
            }
            if issued == 0 {
                ml = 0.0;
                mr = 0.0;
            }

            // Head & lift kinematics (real Vector head motor has ~0.45 PWM stiction!)
            head_pitch = step_head_pitch(head_pitch, mhead, head_speed_rad_s, dt);
            lift = (lift + mlift * 1.6 * dt).clamp(0.0, 1.0);

            // Check 4 corner IR cliffs before moving
            let cos = true_yaw.cos();
            let sin = true_yaw.sin();
            let fl = (true_x + 28.0 * cos - 22.0 * sin, true_y + 28.0 * sin + 22.0 * cos);
            let fr = (true_x + 28.0 * cos + 22.0 * sin, true_y + 28.0 * sin - 22.0 * cos);
            let front_cliff = world.is_cliff(fl.0, fl.1) || world.is_cliff(fr.0, fr.1);
            if front_cliff && (ml + mr) > 0.05 {
                ml = 0.0;
                mr = 0.0;
                cliff_this_tick = true;
            }

            if wheel_stalls && wheel_guard.stalled(
                now_ms.saturating_sub(100) + substep * 20,
                [ml, mr],
                [enc_l.round() as i32, -(enc_r.round() as i32)],
            ) {
                ml = 0.;
                mr = 0.;
                encoder_timeout = true;
            }

            // Differential-drive motion with realistic tread static-friction deadband (~0.27 dual-wheel,
            // higher `one_wheel_stiction` when dragging one stationary tread on hardwood) + battery torque sag!
            let batt_torque = if cfg.battery_volts < 3.72 {
                (0.76 + (cfg.battery_volts - 3.60).max(0.0) * 1.8).clamp(0.72, 1.0)
            } else {
                1.0
            };
            let one_wheel_drag = (ml.abs() < 0.05) ^ (mr.abs() < 0.05);
            let stic = if one_wheel_drag { cfg.one_wheel_stiction } else { 0.27 };
            let eff_l = if ml.abs() * batt_torque < stic { 0.0 } else { ml * batt_torque };
            let eff_r = if mr.abs() * batt_torque < stic { 0.0 } else { mr * batt_torque };
            if eff_l.abs() > 0.05 || eff_r.abs() > 0.05 {
                wheels_moving_this_tick = true;
            }
            let seat_pulse_scale = if matches!(final_stage.as_str(), "seating_apron" | "seating_ramp") && (ml + mr) < -0.10 {
                hw.and_then(|h| h.ramp_model.as_ref())
                    .and_then(|rp| rp.seat_model.as_ref())
                    .map_or(1.0, |sp| {
                        if sp.stall_seating_pulses {
                            0.04
                        } else {
                            sp.tray_traction_scale
                        }
                    })
            } else {
                1.0
            };
            let (vl, vr) = if let Some(model) = field.filter(|_| {
                final_stage == "seating_ramp" && ml < 0. && mr < 0.
            }) {
                let (left, right) = model.gains(true_x);
                (eff_l * left, eff_r * right)
            } else {
                (eff_l * MAX_WHEEL_MM_S * cfg.left_wheel_scale * seat_pulse_scale,
                 eff_r * MAX_WHEEL_MM_S * cfg.right_wheel_scale * seat_pulse_scale)
            };
            let (vl, vr) = if docking.stage == vector_brain::nav_core::DockStage::Spinning180 {
                hw.and_then(|h| h.pivot).map_or((vl, vr), |profile| profile.velocities(vl, vr))
            } else {
                (vl, vr)
            };
            // Isolate the sensitivity to reduced forward speed. A turn or
            // the ramp is a different load, outside this experiment.
            let (vl, vr) = if wheels.slow_return && mode == AutonomyMode::ReturningHome
                && ml > 0. && mr > 0. {
                (vl * 0.67, vr * 0.67)
            } else {
                (vl, vr)
            };
            // Shag rug / slip zone attenuates true body motion while wheel encoders keep spinning!
            let slip = world.slip_factor(true_x, true_y);
            let traction = 1.0 - slip;
            let v_lin = 0.5 * (vl + vr) * traction;
            // Optional asymmetric ramp-lip yaw deflection while reversing on one-sided rear contact (`--ramp-alcove`).
            let ramp_lip_deflect = hw
                .and_then(|h| h.ramp_model.as_ref())
                .filter(|rp| rp.rail_deflect_rad_s != 0.0 && (ml + mr) < -0.10 && (was_rl_on_ramp ^ was_rr_on_ramp))
                .map_or(0.0, |rp| {
                    let sign = if was_rl_on_ramp { -1.0 } else { 1.0 };
                    sign * rp.rail_deflect_rad_s.abs()
                });
            let omega = ((vr - vl) / wheelbase_mm) * (1.0 - slip * 0.65) + ramp_lip_deflect;
            // Optional lateral hardwood scrub during 180-deg pivot (`--ramp-alcove` off-axis controls).
            let spin_scrub_dy = if docking.stage == vector_brain::nav_core::DockStage::Spinning180
                && ml * mr < -0.05
                && !was_on_ramp
            {
                hw.and_then(|h| h.ramp_model.as_ref())
                    .filter(|rp| rp.spin_scrub_y_mm != 0.0)
                    .map_or(0.0, |rp| {
                        let rem = rp.spin_scrub_y_mm.abs() - spin_scrub_applied_mm.abs();
                        if rem <= 0.0 {
                            0.0
                        } else {
                            let step = (rp.spin_scrub_y_mm.abs()
                                * (omega.abs() * dt / std::f32::consts::PI))
                                .min(rem);
                            step * rp.spin_scrub_y_mm.signum()
                        }
                    })
            } else {
                0.0
            };
            let nx = true_x + v_lin * dt * (true_yaw + 0.5 * omega * dt).cos();
            let ny = true_y + v_lin * dt * (true_yaw + 0.5 * omega * dt).sin() + spin_scrub_dy;
            let nyaw = normalize_angle(true_yaw + omega * dt);

            if let Some(h) = hw {
                let lip_obstacle_block = lip_profile.is_some_and(|lp| {
                    lip_rt.blocked_pullout_active
                        && matches!(
                            lp.exercise,
                            LipExercise::DarkObstacleRampNeg | LipExercise::FlatFloorObstacleNeg
                        )
                        && (ml + mr) > 0.10
                        && nx > lip_rt.blocked_origin_x + 80.0
                });
                let lip_rail_pin = lip_rt.one_sided_rail_active && (ml + mr) < -0.10;
                if lip_obstacle_block {
                    lip_rt.obstacle_collision = true;
                    collided_this_tick = true;
                    last_omega_rad_s = 0.0;
                    last_yaw_dps = cfg.gyro_bias_dps;
                    if cfg.tread_slip_on_collision {
                        enc_l += (vl * 0.65 * dt) / WHEEL_MM_PER_TICK;
                        enc_r += (vr * 0.65 * dt) / WHEEL_MM_PER_TICK;
                    }
                } else if lip_rail_pin {
                    let (dl, dr, snag_omega) =
                        apply_one_wheel_snag_step(RailSide::Left, vl, vr, wheelbase_mm, dt);
                    enc_l += dl;
                    enc_r += dr;
                    true_x = true_x.max(30.0);
                    let nyaw_snag = normalize_angle(true_yaw + snag_omega * dt);
                    if !world.collides_non_rail(true_x, true_y) {
                        true_yaw = nyaw_snag;
                    }
                    last_omega_rad_s = snag_omega;
                    last_yaw_dps = snag_omega.to_degrees() + cfg.gyro_bias_dps;
                    collided_this_tick = true;
                } else {
                let collided = world.collides_hardware(nx, ny, nyaw, h.rail_clearance_mm);
                if !collided {
                    true_x = nx;
                    true_y = ny;
                    true_yaw = nyaw;
                    spin_scrub_applied_mm += spin_scrub_dy;
                    if (ml + mr) > 0.15 {
                        if lip_rt.one_sided_rail_active && true_x > lip_rt.rail_snag_x + 12.0 {
                            lip_rt.one_sided_rail_active = false;
                        }
                        if !lip_rt.one_sided_rail_active {
                            snagged_rail = None;
                        }
                    }
                    enc_l += (vl * dt) / WHEEL_MM_PER_TICK;
                    enc_r += (vr * dt) / WHEEL_MM_PER_TICK;
                    last_omega_rad_s = omega;
                    last_yaw_dps = omega.to_degrees() + cfg.gyro_bias_dps + rng.signed() * 0.4;
                } else {
                    let hit_rail = if h.one_wheel_rail_snag {
                        world.rail_collision_side(nx, ny, nyaw, h.rail_clearance_mm)
                    } else {
                        None
                    };
                    if let Some(side) = hit_rail {
                        if (ml + mr) < -0.10 {
                            if snagged_rail != Some(side) {
                                snagged_rail = Some(side);
                                if let Some(d) = hw_diag.as_mut() {
                                    d.one_wheel_rail_snags += 1;
                                    match side {
                                        RailSide::Left => d.left_rail_snags += 1,
                                        RailSide::Right => d.right_rail_snags += 1,
                                    }
                                }
                            }
                            let (dl, dr, snag_omega) = if let Some(rp) =
                                h.ramp_model.as_ref().filter(|r| r.low_roll_ramp_twist)
                            {
                                apply_ramp_twist_step(
                                    side,
                                    vl,
                                    vr,
                                    wheelbase_mm,
                                    rp.rail_deflect_rad_s,
                                    dt,
                                )
                            } else {
                                apply_one_wheel_snag_step(side, vl, vr, wheelbase_mm, dt)
                            };
                            enc_l += dl;
                            enc_r += dr;
                            let nyaw_snag = normalize_angle(true_yaw + snag_omega * dt);
                            if !world.collides_non_rail(true_x, true_y) {
                                true_yaw = nyaw_snag;
                            }
                            last_omega_rad_s = snag_omega;
                            last_yaw_dps = snag_omega.to_degrees() + cfg.gyro_bias_dps;
                        } else {
                            if !world.collides_hardware(true_x, true_y, nyaw, h.rail_clearance_mm) {
                                true_yaw = nyaw;
                                last_omega_rad_s = omega;
                                last_yaw_dps = omega.to_degrees() + cfg.gyro_bias_dps;
                            } else {
                                last_omega_rad_s = 0.0;
                                last_yaw_dps = cfg.gyro_bias_dps;
                            }
                            if (ml + mr) > 0.15 && !world.collides_non_rail(nx, ny) {
                                // Pulling straight forward clears the rail snag.
                                true_x = nx;
                                true_y = ny;
                                snagged_rail = None;
                                enc_l += (vl * dt) / WHEEL_MM_PER_TICK;
                                enc_r += (vr * dt) / WHEEL_MM_PER_TICK;
                            }
                        }
                    } else {
                        if !world.collides_hardware(true_x, true_y, nyaw, h.rail_clearance_mm) {
                            true_yaw = nyaw;
                            last_omega_rad_s = omega;
                            last_yaw_dps = omega.to_degrees() + cfg.gyro_bias_dps;
                        } else {
                            last_omega_rad_s = 0.0;
                            last_yaw_dps = cfg.gyro_bias_dps;
                        }
                        if cfg.tread_slip_on_collision {
                            enc_l += (vl * 0.65 * dt) / WHEEL_MM_PER_TICK;
                            enc_r += (vr * 0.65 * dt) / WHEEL_MM_PER_TICK;
                        }
                    }
                    if ml.abs().max(mr.abs()) > 0.15 {
                        collided_this_tick = true;
                    }
                }
                }
            } else if !world.collides(nx, ny, nyaw) {
                true_x = nx;
                true_y = ny;
                true_yaw = nyaw;
                enc_l += (vl * dt) / WHEEL_MM_PER_TICK;
                enc_r += (vr * dt) / WHEEL_MM_PER_TICK;
                last_omega_rad_s = omega;
                last_yaw_dps = omega.to_degrees() + cfg.gyro_bias_dps + rng.signed() * 0.4;
            } else {
                // Blocked by wall / table leg / dock side rail! Allow pure rotation if not penetrating.
                if !world.collides(true_x, true_y, nyaw) {
                    true_yaw = nyaw;
                    last_omega_rad_s = omega;
                    last_yaw_dps = omega.to_degrees() + cfg.gyro_bias_dps;
                } else {
                    last_omega_rad_s = 0.0;
                    last_yaw_dps = cfg.gyro_bias_dps;
                }
                // Also test freely spinning wheels, where no slowdown is observable.
                if cfg.tread_slip_on_collision {
                    enc_l += (vl * hooked * dt) / WHEEL_MM_PER_TICK;
                    enc_r += (vr * hooked * dt) / WHEEL_MM_PER_TICK;
                }
                if ml.abs().max(mr.abs()) > 0.15 {
                    collided_this_tick = true;
                }
            }
            yaw_sum += (last_yaw_dps - cfg.gyro_bias_dps) * (issued as f32 * 0.01);
        }
        if partial_pulse {
            last_yaw_dps = yaw_sum + cfg.gyro_bias_dps;
        }
        if lip_profile.is_some() && !wheels_moving_this_tick {
            last_yaw_dps = cfg.gyro_bias_dps;
        }

        if cliff_this_tick {
            cliff_trips += 1;
        }
        if mode == AutonomyMode::ReturningHome {
            homing_ticks += 1;
            homing_collision_ticks += u32::from(collided_this_tick);
        }
        if collided_this_tick {
            stall_trips += 1;
        }
        if tick % 3 == 0 {
            trajectory.push((true_x, true_y));
        }

        if matches!(final_stage.as_str(), "seating_apron" | "seating_ramp") && wheels_moving_this_tick {
            if let Some(sp) = hw
                .and_then(|h| h.ramp_model.as_ref())
                .and_then(|rp| rp.seat_model.as_ref())
            {
                if !sp.stall_seating_pulses {
                    post_pulse_bounce_ticks = 2;
                }
            }
        }

        // 2. Synthesize realistic sensors: ToF, cliffs, dock contacts, IMU, and 320x240 camera!
        let contact = if let Some(h) = hw {
            let mut raw = world.dock.hardware_contact_state(
                true_x,
                true_y,
                true_yaw,
                h.rail_clearance_mm,
                h.partial_clearance_mm,
            );
            // In the pad-contact cases a centered straight robot on the upper apron
            // (`true_x > 26`) stays at 0V until it physically reaches the charging contacts (`<= 26`).
            if h.ramp_model
                .as_ref()
                .is_some_and(|rp| rp.centered_pad_contact || rp.seat_model.is_some() || rp.lip_model.is_some())
                && raw == DockContact::Partial
                && true_x > 26.0
                && true_y.abs() <= h.rail_clearance_mm
                && normalize_angle(true_yaw).abs() <= 0.24
            {
                raw = DockContact::None;
            }
            if let Some(model) = field {
                let centered = true_y.abs() <= h.rail_clearance_mm
                    && normalize_angle(true_yaw).abs() <= 0.24;
                raw = model.contact(true_x, centered, raw);
            }
            let (eff, bounced) = hw_contact.step(raw, h, &mut true_x);
            if bounced {
                if let Some(d) = hw_diag.as_mut() {
                    d.momentary_contact_bounces += 1;
                }
            }
            if eff == DockContact::Partial {
                if let Some(d) = hw_diag.as_mut() {
                    d.partial_contact_ticks += 1;
                }
            }
            eff
        } else {
            world.dock.contact_state(true_x, true_y, true_yaw)
        };
        let on_charger = contact == DockContact::Full;
        if on_charger || docking.using_outward_view() {
            charger_confirm.block_through(now_ms);
        }
        let charger_volts = match contact {
            DockContact::Full => 5.0,
            DockContact::Partial => 2.2,
            DockContact::None => 0.0,
        };

        let (tof_raw, _, _) = world.raycast(true_x, true_y, true_yaw);
        let use_ramp_tof = hw
            .and_then(|h| h.ramp_model.as_ref())
            .is_some_and(|rp| rp.reverse_tof_floor_return);
        let (tof_mm, tof_signal_mcps) = if use_ramp_tof {
            // Computed right after cliffs below when `on_ramp_rear`/`front_on_ramp` are known;
            // placeholder replaced before building `TelemetryFrame`.
            (0u16, 0u16)
        } else if cfg.tof_lift_crosstalk && lift < 0.25 && tof_raw > 1150.0 {
            // Real Vector 2.0 VL53L0X lowered lift-bar crosstalk: 38mm @ ~1750 milli-MCPS!
            (38u16, 1750u16)
        } else {
            ((tof_raw + rng.signed() * 6.0).clamp(25.0, 1200.0) as u16, 4200u16)
        };

        // Capture synthetic camera into a latency ring buffer:
        // - Legacy suites: 5 Hz (every 2 ticks); `--direct-alcove` adds periodic gaps & 11.0 luma cap.
        // - Hardware suite: 3-4 Hz with deterministic 300-600ms repeated-frame intervals.
        let head_enc_pos = if lip_profile.is_some() {
            head_pitch_to_enc(head_pitch)
        } else {
            (head_pitch * 500.0) as i32
        };
        let enc_pos = [
            enc_l.round() as i32,
            -(enc_r.round() as i32),
            (lift * 300.0) as i32,
            head_enc_pos,
        ];
        let stream = hw.and_then(|h| h.camera_stream);
        if stream.is_some_and(|s| s.stack) {
            burst.capture.record(now_ms, enc_pos, map.pose.yaw_rad, last_yaw_dps, flashlight, !on_charger);
        }
        let cam_pitch = head_pitch - stream.map_or(0.20, |s| s.drop_rad);
        let mut cam_luma = world.ambient_luma;
        let should_capture = if let Some(h) = hw {
            if tick == next_capture_tick {
                let step = h.frame_intervals_ticks[capture_idx % h.frame_intervals_ticks.len()].max(1);
                capture_idx += 1;
                next_capture_tick = tick + step;
                true
            } else {
                false
            }
        } else {
            tick % 2 == 0 && !(cfg.direct_dock && (40..=46).contains(&(tick % 110)))
        };
        if should_capture {
            let luma_cap = hw.map(|h| h.luma_cap).or_else(|| cfg.direct_dock.then_some(11.0));
            // The lens sits ahead of the pivot. Only the hardware suite
            // models this lever arm. Keep the legacy camera at the origin.
            let lens_offset = if hw.is_some() { 34.0 } else { 0.0 };
            let tray_render = hw.filter(|h| h.render_tray_stripe).map(|h| TrayStripeRender {
                enabled: true,
                contrast_scale: h.tray_contrast_scale,
            });
            let paired_render = hw.and_then(|h| h.paired_tag);
            let cam_x = true_x + lens_offset * true_yaw.cos();
            let cam_y = true_y + lens_offset * true_yaw.sin();
            let (mut rgb, gray, luma) = if tray_render.is_some() || paired_render.is_some() || stream.is_some() {
                let render = if stream.is_some() {
                    crate::render::render_at::<{crate::stream::WIDTH}, {crate::stream::HEIGHT}>
                } else {
                    render_camera_with_options
                };
                render(
                    world,
                    cam_x,
                    cam_y,
                    true_yaw,
                    cam_pitch,
                    lift,
                    last_omega_rad_s,
                    flashlight,
                    luma_cap,
                    tray_render,
                    paired_render,
                    &mut rng,
                )
            } else {
                render_camera(
                    world,
                    cam_x,
                    cam_y,
                    true_yaw,
                    cam_pitch,
                    lift,
                    last_omega_rad_s,
                    flashlight,
                    luma_cap,
                    &mut rng,
                )
            };
            if let Some(camera) = stream {
                camera.sensor.expose(&mut rgb, tick);
            }
            let fit_pitch = if stream.is_some() { head_pitch } else { cam_pitch };
            cam_queue.push_back((tick + cfg.camera_delay_ticks as u64, rgb, gray, luma, fit_pitch));
        }

        if cam_queue.front().map_or(false, |f| f.0 <= tick) {
            let (delivery, rgb, gray, luma, frame_pitch) = cam_queue.pop_front().unwrap();
            vis.frame_seq += 1;
            vis.frame_ms = (delivery - cfg.camera_delay_ticks as u64) * 100;
            vis.frame_pitch_rad = Some(frame_pitch);
            if let Some(d) = hw_diag.as_mut() {
                d.frames_delivered += 1;
                if let Some(prev_ms) = last_frame_deliver_ms {
                    d.max_frame_gap_ms = d.max_frame_gap_ms.max(now_ms.saturating_sub(prev_ms));
                }
                last_frame_deliver_ms = Some(now_ms);
            }
            cam_luma = luma;
            let vres = if let Some(camera) = stream {
                let mut jpeg = crate::stream::encode(&rgb);
                let quiet = !wheels_moving_this_tick && last_yaw_dps.abs() < 4.5;
                let stationary = if camera.stack {
                    crate::stream::stamp(&mut jpeg, vis.frame_seq, vis.frame_ms);
                    if marked && burst.stack.check_exposures(
                        &burst.capture,
                        vector_proto::camera_stamp::CameraStamp::from_jpeg(&jpeg),
                    ) {
                        if let Some(d) = hw_diag.as_mut() {
                            d.native_pair_discards += 1;
                        }
                    }
                    burst.still(enc_pos, flashlight, quiet && prev_enc_pos == Some(enc_pos),
                        now_ms.saturating_sub(vis.frame_ms))
                } else {
                    quiet
                };
                if let Some(path) = hw.and_then(|h| h.image_dir.as_ref()) {
                    let name = format!("{:06}-{:09}.jpg", vis.frame_seq, vis.frame_ms);
                    std::fs::write(path.join(&name), &jpeg).expect("write synthetic JPEG");
                    println!("JPEG {name} pitch={frame_pitch} delivered={now_ms} luma={luma:.2}");
                }
                let view = vision::analyze_docking_jpeg(
                    &jpeg, frame_pitch, &map.charger_keyframes,
                    camera.stack.then_some(&mut burst.stack), stationary,
                    docking.dim_retry(now_ms),
                ).expect("synthetic JPEG should decode");
                if let Some(d) = hw_diag.as_mut().filter(|_| camera.stack) {
                    let n = burst.stack.depth();
                    d.stacked_frames += u32::from(n > 1);
                    let read = burst.stack.print_read();
                    use vision::PrintRead::{Pair, PairMiss, Single};
                    d.native_pair_checks += u32::from(matches!(read, PairMiss | Pair));
                    d.native_pair_reads += u32::from(read == Pair);
                    d.native_single_reads += u32::from(read == Single);
                    d.native_approach_reads += u32::from(
                        docking.stage == DockStage::Approaching && matches!(read, Single | Pair)
                    );
                    d.max_stack_depth = d.max_stack_depth.max(n);
                }
                view
            } else {
                vision::analyze_rgb_gray(
                    &rgb, &gray, SIM_W, SIM_H, frame_pitch, &map.charger_keyframes,
                )
            };
            let observation = charger_confirm.observe(
                &vres, vis.frame_ms, cam_luma, flashlight, docking.requires_tag(),
                on_charger || docking.using_outward_view()
                    || (marked && vector_brain::dock_evidence::ChargerFilter::weak_print(&vres)),
            );
            if observation.rejected_by_id {
                if let Some(pd) = hw_diag.as_mut().and_then(|d| d.paired_diag.as_mut()) {
                    pd.non_tag_blocked_by_requires_tag += 1;
                }
            }
            let confirmed = observation.confirmed;

            let wheels_active = cmd.0.abs() + cmd.1.abs() >= 0.45 && now_ms <= cmd.4;
            let visual_slip = slip_detector.update(
                now_ms,
                &vres.flow_thumb,
                cam_luma,
                [enc_l.round() as i32, -(enc_r.round() as i32)],
                wheels_active && !on_charger,
            );

            vis.charger_detected = confirmed;
            vis.charger_glimpse = observation.glimpse;
            vis.charger_cx_norm = if confirmed { vres.charger_cx_norm } else { 0.0 };
            vis.charger_size_norm = if confirmed { vres.charger_size_norm } else { 0.0 };
            vis.charger_dist_mm = if confirmed { vres.charger_dist_mm } else { 0.0 };
            vis.charger_pose_3d = if confirmed { vres.charger_pose_3d } else { None };
            vis.tray = if confirmed { vres.tray } else { None };
            if let Some(d) = hw_diag.as_mut() {
                if let Some(t) = vis.tray {
                    d.tray_recognized = true;
                    d.tray_hits += 1;
                    d.first_tray_lat_mm.get_or_insert(t.lateral_mm);
                    d.last_tray_lat_mm = Some(t.lateral_mm);
                    d.last_tray_yaw_deg = Some(t.normal_yaw_rad.to_degrees());
                    if tray_pose(&vis).is_some() {
                        d.tray_pose_hits += 1;
                    }
                }
            }
            vis.visual_slip = if lip_profile.is_some() { false } else { visual_slip };
            vis.charger_source = if confirmed {
                vres.charger_source.to_string()
            } else {
                "none".to_string()
            };
            vis.detected_tags = vres.tags.iter().map(|t| t.to_ui()).collect();
            if let Some(pd) = hw_diag.as_mut().and_then(|d| d.paired_diag.as_mut()) {
                for t in &vres.tags {
                    if t.id == 0 {
                        pd.tag_id0_hits += 1;
                        pd.max_tag_bit_errors = pd.max_tag_bit_errors.max(t.bit_errors);
                        if t.paired {
                            pd.paired_hits += 1;
                        } else {
                            pd.unpaired_id0_hits += 1;
                        }
                    } else {
                        pd.wrong_tag_id_hits += 1;
                    }
                }
                if confirmed && vres.charger_source == "apriltag" {
                    pd.apriltag_lock_ticks += 1;
                }
            }
            latest_fp = Some(vres.fingerprint);
        } else if vis.frame_seq != 0 {
            if let Some(d) = hw_diag.as_mut() {
                d.repeated_frame_ticks += 1;
            }
        }

        // Auto-flashlight matches `autonomy.rs`: VisualDocking gets FullWhite in dim light (< 38 luma)!
        flashlight = if mode == AutonomyMode::VisualDocking {
            if cam_luma < 38.0 {
                FlashlightMode::FullWhite
            } else {
                FlashlightMode::Off
            }
        } else if cam_luma < 26.0 {
            FlashlightMode::Visor
        } else {
            FlashlightMode::Off
        };

        let (cliffs, cliff_mask, imu, tof_mm, tof_signal_mcps, tof_spad_count) = if let Some(h) = hw {
            if let Some(rp) = h.ramp_model.as_ref() {
                if let Some(lp) = rp.lip_model.as_ref() {
                    lip_rt.kick_to_pullout_tick = false;
                    if lip_rt.blocked_pullout_active
                        && docking.stage != DockStage::RetryPullout
                        && docking.stage != DockStage::BackingOntoDock
                    {
                        lip_rt.blocked_pullout_active = false;
                    }
                    if lip_rt.one_sided_rail_active
                        && docking.stage != DockStage::BackingOntoDock
                        && docking.stage != DockStage::RetryPullout
                    {
                        lip_rt.one_sided_rail_active = false;
                        snagged_rail = None;
                    }

                    let mut fwd_mm = if lip_rt.blocked_pullout_active {
                        (true_x - lip_rt.blocked_origin_x).max(0.0)
                    } else {
                        0.0
                    };
                    if lip_rt.blocked_pullout_active {
                        lip_rt.probe_forward_mm = lip_rt.probe_forward_mm.max(fwd_mm);
                        if matches!(
                            lp.exercise,
                            LipExercise::FloorProbeClear | LipExercise::DoubleShockSeat
                        ) {
                            if fwd_mm >= lp.floor_clear_fwd_mm {
                                lip_rt.floor_tof_cleared = true;
                            }
                            if fwd_mm >= 25.0 {
                                lip_rt.blocked_pullout_active = false;
                                fwd_mm = 0.0;
                            }
                        }
                    }

                    // Preliminary cliffs to check rear ramp entry before shock injection.
                    let (mut cl, mut mask, mut rl_on, mut rr_on, mut front_on) = compute_lip_cliffs(
                        world,
                        h,
                        lp,
                        true_x,
                        true_y,
                        true_yaw,
                        lip_rt.one_sided_rail_active,
                        lip_rt.blocked_pullout_active,
                        fwd_mm,
                    );
                    let mut on_ramp_rear = rl_on || rr_on;
                    let both_rear_on_ramp = rl_on && rr_on;

                    if rl_on && !was_rl_on_ramp {
                        if let Some(d) = hw_diag.as_mut() {
                            d.rl_ramp_transitions += 1;
                        }
                    }
                    if rr_on && !was_rr_on_ramp {
                        if let Some(d) = hw_diag.as_mut() {
                            d.rr_ramp_transitions += 1;
                        }
                    }
                    if on_ramp_rear && !was_on_ramp {
                        if let Some(d) = hw_diag.as_mut() {
                            d.ramp_entries += 1;
                        }
                    }

                    let mut transient_bump = None;
                    let reversing_now = docking.stage == DockStage::BackingOntoDock
                        && wheels_moving_this_tick
                        && (cmd.0 + cmd.1) < -0.10;

                    match lp.exercise {
                        LipExercise::DoubleShockSeat | LipExercise::OneSidedRailNeg => {
                            if lip_rt.injected_attempts == 0
                                && !lip_rt.shock1_fired
                                && reversing_now
                                && both_rear_on_ramp
                            {
                                lip_rt.shock1_fired = true;
                                lip_rt.shock1_x = Some(true_x);
                                transient_bump = Some(0.26);
                                if let Some(d) = hw_diag.as_mut() {
                                    d.lip_bumps_seen += 1;
                                }
                            } else if lip_rt.lower_ramp_resumed
                                && !lip_rt.second_shock_fired
                                && reversing_now
                                && lip_rt
                                    .shock1_x
                                    .is_some_and(|x1| x1 - true_x >= lp.second_shock_delta_mm)
                            {
                                lip_rt.second_shock_fired = true;
                                lip_rt.injected_attempts += 1;
                                lip_rt.reached = true;
                                lip_rt.shock_spacing_mm = lip_rt.shock1_x.map(|x1| x1 - true_x);
                                if lp.exercise == LipExercise::DoubleShockSeat {
                                    transient_bump = Some(-0.27);
                                    if let Some(d) = hw_diag.as_mut() {
                                        d.lip_bumps_seen += 1;
                                    }
                                } else {
                                    lip_rt.one_sided_rail_active = true;
                                    lip_rt.rail_snag_x = true_x;
                                    snagged_rail = Some(RailSide::Left);
                                    if let Some(d) = hw_diag.as_mut() {
                                        d.one_wheel_rail_snags += 1;
                                        d.left_rail_snags += 1;
                                    }
                                }
                            }
                        }
                        LipExercise::FloorProbeClear
                        | LipExercise::DarkObstacleRampNeg
                        | LipExercise::FlatFloorObstacleNeg => {
                            if lip_rt.injected_attempts == 0
                                && !lip_rt.blocked_pullout_active
                                && reversing_now
                                && lip_rt
                                    .rev_origin_x
                                    .is_some_and(|x0| x0 - true_x >= lp.pullout_trigger_rev_mm)
                            {
                                lip_rt.kick_to_pullout_tick = true;
                                lip_rt.injected_attempts += 1;
                                lip_rt.blocked_pullout_active = true;
                                lip_rt.blocked_origin_x = true_x;
                                lip_rt.reached = true;
                                fwd_mm = 0.0;
                                if lp.exercise != LipExercise::FlatFloorObstacleNeg {
                                    if let Some(d) = hw_diag.as_mut() {
                                        d.one_wheel_rail_snags += 1;
                                        d.right_rail_snags += 1;
                                    }
                                }
                            }
                        }
                    }

                    // Refresh cliffs if this tick just activated one_sided_rail or blocked_pullout.
                    if lip_rt.one_sided_rail_active || lip_rt.kick_to_pullout_tick {
                        let (c2, m2, rl2, rr2, fr2) = compute_lip_cliffs(
                            world,
                            h,
                            lp,
                            true_x,
                            true_y,
                            true_yaw,
                            lip_rt.one_sided_rail_active,
                            lip_rt.blocked_pullout_active,
                            fwd_mm,
                        );
                        cl = c2;
                        mask = m2;
                        rl_on = rl2;
                        rr_on = rr2;
                        front_on = fr2;
                        on_ramp_rear = rl_on || rr_on;
                    }
                    if !on_charger && ((cl[2] < 300) ^ (cl[3] < 300)) {
                        if let Some(d) = hw_diag.as_mut() {
                            d.asym_rear_cliff_ticks += 1;
                        }
                    }
                    was_rl_on_ramp = rl_on;
                    was_rr_on_ramp = rr_on;
                    was_both_rear_on_ramp = rl_on && rr_on;
                    was_on_ramp = on_ramp_rear;

                    let (sample, shock) = compute_lip_imu(
                        h,
                        lp,
                        head_enc_pos,
                        last_yaw_dps,
                        on_ramp_rear,
                        front_on,
                        wheels_moving_this_tick,
                        lip_rt.one_sided_rail_active,
                        lip_rt.blocked_pullout_active,
                        lip_rt.kick_to_pullout_tick,
                        transient_bump,
                        fwd_mm,
                    );
                    if shock {
                        if let Some(d) = hw_diag.as_mut() {
                            d.floor_imu_shocks += 1;
                        }
                    }
                    if on_ramp_rear {
                        if let Some(d) = hw_diag.as_mut() {
                            d.min_ramp_pitch_g = Some(
                                d.min_ramp_pitch_g
                                    .map_or(sample.accel_g[2], |m| m.min(sample.accel_g[2])),
                            );
                        }
                    }
                    let (r_tof_mm, r_tof_mcps, r_spad) = compute_lip_tof(
                        lp,
                        tof_raw,
                        true_yaw,
                        on_ramp_rear,
                        front_on,
                        lip_rt.blocked_pullout_active,
                        fwd_mm,
                    );
                    if on_ramp_rear && r_tof_mm < 105 && r_tof_mcps >= 2800 {
                        if let Some(d) = hw_diag.as_mut() {
                            d.ramp_tof_close_ticks += 1;
                        }
                    }
                    if lip_rt.blocked_pullout_active
                        && matches!(
                            lp.exercise,
                            LipExercise::DarkObstacleRampNeg | LipExercise::FlatFloorObstacleNeg
                        )
                    {
                        let clr = r_tof_mm as f32;
                        lip_rt.min_obstacle_clearance_mm = Some(
                            lip_rt
                                .min_obstacle_clearance_mm
                                .map_or(clr, |m| m.min(clr)),
                        );
                        lip_rt.max_obstacle_mcps = Some(
                            lip_rt
                                .max_obstacle_mcps
                                .map_or(r_tof_mcps, |m| m.max(r_tof_mcps)),
                        );
                    }
                    (cl, mask, sample, r_tof_mm, r_tof_mcps, r_spad)
                } else {
                let (cl, mask, rl_on, rr_on, front_on) = if rp.detailed_ir_zones {
                    compute_ramp_cliffs(world, h, true_x, true_y, true_yaw, snagged_rail, &mut rng)
                } else {
                    let (c, m, r) = compute_hardware_cliffs(world, h, true_x, true_y, true_yaw, &mut rng);
                    (c, m, r, r, false)
                };
                let on_ramp_rear = rl_on || rr_on;
                let both_rear_on_ramp = rl_on && rr_on;
                if rl_on && !was_rl_on_ramp {
                    if let Some(d) = hw_diag.as_mut() {
                        d.rl_ramp_transitions += 1;
                    }
                }
                if rr_on && !was_rr_on_ramp {
                    if let Some(d) = hw_diag.as_mut() {
                        d.rr_ramp_transitions += 1;
                    }
                }
                if !on_charger && ((cl[2] < 300) ^ (cl[3] < 300)) {
                    if let Some(d) = hw_diag.as_mut() {
                        d.asym_rear_cliff_ticks += 1;
                    }
                }
                let mut transient_bump = None;
                if on_ramp_rear && !was_on_ramp {
                    if let Some(d) = hw_diag.as_mut() {
                        d.ramp_entries += 1;
                    }
                }
                let lip_trigger = if rp.lip_bump_on_both_rear {
                    both_rear_on_ramp && !was_both_rear_on_ramp
                } else {
                    on_ramp_rear && !was_on_ramp
                };
                if lip_trigger && rp.lip_bump_g != 0.0 && !lip_bump_fired && wheels_moving_this_tick {
                    lip_bump_fired = true;
                    transient_bump = Some(rp.lip_bump_g);
                    if let Some(d) = hw_diag.as_mut() {
                        d.lip_bumps_seen += 1;
                    }
                }
                if !on_ramp_rear {
                    lip_bump_fired = false;
                }
                if transient_bump.is_none() && !extra_floor_bump_fired && wheels_moving_this_tick {
                    if let Some((trig_x, bump_g)) = rp.extra_floor_bump_at_x {
                        if true_yaw.cos() > 0.5 && (cmd.0 + cmd.1) < -0.10 && true_x <= trig_x && !on_ramp_rear {
                            extra_floor_bump_fired = true;
                            transient_bump = Some(bump_g);
                        }
                    }
                }
                was_rl_on_ramp = rl_on;
                was_rr_on_ramp = rr_on;
                was_both_rear_on_ramp = both_rear_on_ramp;
                was_on_ramp = on_ramp_rear;

                let seat_osc_override = if let Some(sp) = rp.seat_model.as_ref() {
                    if upper_lip_osc_tick.is_none()
                        && on_ramp_rear
                        && wheels_moving_this_tick
                        && true_yaw.cos() > 0.5
                        && (cmd.0 + cmd.1) < -0.10
                        && true_x <= sp.upper_lip_x_mm
                    {
                        upper_lip_osc_tick = Some(0);
                    }
                    let ov = if on_charger {
                        None
                    } else {
                        upper_lip_imu_override(sp, upper_lip_osc_tick, post_pulse_bounce_ticks)
                    };
                    if let Some(k) = upper_lip_osc_tick.as_mut() {
                        *k = k.saturating_add(1);
                    }
                    post_pulse_bounce_ticks = post_pulse_bounce_ticks.saturating_sub(1);
                    ov
                } else {
                    None
                };

                let (sample, shock) = compute_ramp_imu(
                    h,
                    rp,
                    tick,
                    true_x,
                    head_pitch,
                    last_yaw_dps,
                    on_ramp_rear,
                    front_on,
                    wheels_moving_this_tick,
                    snagged_rail,
                    transient_bump,
                    seat_osc_override,
                    &mut rng,
                );
                if shock {
                    if let Some(d) = hw_diag.as_mut() {
                        d.floor_imu_shocks += 1;
                    }
                }
                if on_ramp_rear {
                    if let Some(d) = hw_diag.as_mut() {
                        d.min_ramp_pitch_g = Some(
                            d.min_ramp_pitch_g.map_or(sample.accel_g[2], |m| m.min(sample.accel_g[2])),
                        );
                    }
                }
                let (r_tof_mm, r_tof_mcps) = if rp.reverse_tof_floor_return {
                    compute_ramp_tof(tof_raw, true_x, true_yaw, on_ramp_rear, front_on, &mut rng)
                } else {
                    (tof_mm, tof_signal_mcps)
                };
                if on_ramp_rear && r_tof_mm < 105 && r_tof_mcps >= 2800 {
                    if let Some(d) = hw_diag.as_mut() {
                        d.ramp_tof_close_ticks += 1;
                    }
                }
                (cl, mask, sample, r_tof_mm, r_tof_mcps, 1280u16)
                }
            } else {
                let (cl, mask, on_ramp_rear) =
                    compute_hardware_cliffs(world, h, true_x, true_y, true_yaw, &mut rng);
                if on_ramp_rear && !was_on_ramp {
                    if let Some(d) = hw_diag.as_mut() {
                        d.ramp_entries += 1;
                    }
                }
                was_on_ramp = on_ramp_rear;
                let (sample, shock) = compute_hardware_imu(
                    h,
                    tick,
                    head_pitch,
                    last_yaw_dps,
                    on_ramp_rear,
                    wheels_moving_this_tick,
                    snagged_rail,
                    &mut rng,
                );
                if shock {
                    if let Some(d) = hw_diag.as_mut() {
                        d.floor_imu_shocks += 1;
                    }
                }
                (cl, mask, sample, tof_mm, tof_signal_mcps, 1280u16)
            }
        } else {
            let cl = if cliff_this_tick { [35, 35, 500, 500] } else { [550, 550, 550, 550] };
            let mask = if cliff_this_tick { 0b0011 } else { 0 };
            let sample = ImuSample {
                // Real Vector 2.0 BMI160: accel along -X when level; CCW (+yaw) produces -gyro along -X
                // so `(gyro · accel) / |accel| = +last_yaw_dps`!
                gyro_dps: [-last_yaw_dps, 0.0, 0.0],
                accel_g: [-head_pitch.cos(), 0.0, head_pitch.sin()],
            };
            (cl, mask, sample, tof_mm, tof_signal_mcps, 1280u16)
        };

        // Observational check of physical-location IR gated ramp entry during reverse
        // (does not feed back into physics or controller state).
        if let Some(pd) = hw_diag.as_mut().and_then(|d| d.paired_diag.as_mut()) {
            if true_yaw.cos() > 0.5 && cliff_mask == 0 {
                if cliffs.iter().all(|&v| v > 360) {
                    saw_prior_bright_all4 = true;
                } else if saw_prior_bright_all4
                    && (78.0..=115.0).contains(&(true_x + 14.0))
                    && cliffs[0] > 420
                    && cliffs[1] > 420
                    && (85..=295).contains(&cliffs[2])
                    && (85..=295).contains(&cliffs[3])
                {
                    pd.gated_ramp_entry_seen = true;
                }
            } else {
                saw_prior_bright_all4 = false;
            }
        }

        let enc_delta = if lip_profile.is_some() {
            match prev_enc_pos {
                Some(prev) => [
                    enc_pos[0] - prev[0],
                    enc_pos[1] - prev[1],
                    enc_pos[2] - prev[2],
                    enc_pos[3] - prev[3],
                ],
                None => [0, 0, 0, 0],
            }
        } else {
            [0, 0, 0, 0]
        };
        prev_enc_pos = Some(enc_pos);

        let telem = TelemetryFrame {
            seq,
            timestamp_ms: now_ms,
            encoders: [
                MotorEncoder { pos: enc_pos[0], delta: enc_delta[0], timestamp: now_ms as u32 },
                // Right encoder is inverted in Anki HAL!
                MotorEncoder { pos: enc_pos[1], delta: enc_delta[1], timestamp: now_ms as u32 },
                MotorEncoder { pos: enc_pos[2], delta: enc_delta[2], timestamp: now_ms as u32 },
                MotorEncoder { pos: enc_pos[3], delta: enc_delta[3], timestamp: now_ms as u32 },
            ],
            cliffs,
            battery_volts: cfg.battery_volts,
            charger_volts,
            on_charger,
            battery_flags: 0,
            body_temp_c: 34,
            touch_raw: 650,
            touched: false,
            button_pressed: false,
            prox: ProxSample {
                raw_range_mm: tof_mm,
                sigma_mm: if lip_profile.is_some() { 0 } else { 2 },
                signal_rate_mcps: tof_signal_mcps,
                ambient: if lip_profile.is_some() { 62 } else { 1000 },
                spad_count: tof_spad_count,
            },
            imu,
            safety_trip: if cliff_this_tick {
                SafetyTrip::Cliff
            } else if encoder_timeout
                || (!wheel_stalls && collided_this_tick && snagged_rail.is_none() && stall_trips % 6 == 0)
            {
                SafetyTrip::Stall
            } else {
                SafetyTrip::None
            },
            emotion: vector_proto::Emotion::Docking,
            cam_luma,
            flashlight,
            cliff_mask,
            cliff_gray_mask: 0,
        };
        seq += 1;

        // 3. Feed telemetry into the REAL `SpatialMap` + `HomingController` / `DockingController`!
        if matches!(telem.safety_trip, SafetyTrip::Stall | SafetyTrip::PickedUp | SafetyTrip::LinkTimeout) {
            anchored = false;
        }
        map.integrate_telemetry(&telem, anchored);
        stall_report_ticks += u32::from(telem.safety_trip == SafetyTrip::Stall);
        trips.observe(&mut map, &telem, now_ms, now_ms);

        let ctrl_head_pitch = if hw.is_some_and(|h| h.imu_follows_head_pitch) {
            // Mirror `autonomy.rs` low-passed BMI160 gravity pitch estimate.
            let raw = telem.imu.accel_g[2]
                .atan2(-telem.imu.accel_g[0].min(-0.1))
                .clamp(-0.6, 0.7);
            let filt = match head_pitch_filt {
                Some(prev) => prev * 0.8 + raw * 0.2,
                None => raw,
            };
            head_pitch_filt = Some(filt);
            filt
        } else {
            head_pitch
        };

        let vision_fresh = vis.frame_seq != 0 && now_ms.saturating_sub(vis.frame_ms) < 1000;
        let act = match mode {
            AutonomyMode::ReturningHome => homing.step(
                now_ms,
                mode,
                &telem,
                &vis,
                vision_fresh,
                &mut map,
                &mut waypoints,
            ),
            AutonomyMode::VisualDocking => {
                let before = docking.stage;
                if before == DockStage::Searching {
                    if had_lock { reacquisition_ms += 100; } else { initial_search_ms += 100; }
                }
                let a = docking.step(
                    now_ms,
                    &telem,
                    &vis,
                    vision_fresh,
                    ctrl_head_pitch,
                    latest_fp.as_ref(),
                    &mut map,
                );
                if let Some(pd) = hw_diag.as_mut().and_then(|d| d.paired_diag.as_mut()) {
                    let truth = Pose2D { x_mm: true_x, y_mm: true_y, yaw_rad: true_yaw };
                    let turn = before != DockStage::Spinning180 && docking.stage == DockStage::Spinning180;
                    if (turn || a.dock_stage == Some("confirming_standoff"))
                        && pd.standoffs.last().is_none_or(|f| f.frame != vis.frame_seq)
                    {
                        if let (Some(plaque), Some(tag)) = (vis.charger_pose_3d,
                            vis.detected_tags.iter().find(|t| t.id == 0 && t.paired))
                        {
                            pd.standoffs.push(StandoffSample {
                                truth, frame: vis.frame_seq, pitch: vis.frame_pitch_rad,
                                plaque, tag: tag.clone(), turn,
                            });
                        }
                    }
                    if before == DockStage::Spinning180 && docking.stage == DockStage::BackingOntoDock {
                        pd.reverses.push(truth);
                    }
                }
                had_lock |= docking.stage == DockStage::Approaching;
                if before == DockStage::Approaching && docking.stage == DockStage::Searching {
                    approach_losses += 1;
                }
                if before != DockStage::Spinning180 && docking.stage == DockStage::Spinning180 {
                    spins += 1;
                    spin_scrub_applied_mm = 0.0;
                    if let Some(pd) = hw_diag.as_mut().and_then(|d| d.paired_diag.as_mut()) {
                        if vis.charger_source == "apriltag" {
                            if tray_pose(&vis).is_some() {
                                pd.stripe_turn_used = true;
                            } else if vis.detected_tags.iter().any(|t| t.id == 0 && t.paired) {
                                pd.paired_turn_used = true;
                            }
                        }
                    }
                }
                if before != DockStage::BackingOntoDock && docking.stage == DockStage::BackingOntoDock {
                    rev_start_true_yaw = Some(true_yaw);
                    lip_rt.rev_origin_x = Some(true_x);
                } else if before == DockStage::BackingOntoDock {
                    // The just-integrated interval was still in reverse. Include
                    // its terminal sample even when that very twist makes the
                    // controller stop or transition to RetryPullout this tick.
                    if let (Some(y0), Some(d)) = (rev_start_true_yaw, hw_diag.as_mut()) {
                        let defl = normalize_angle(true_yaw - y0).abs().to_degrees();
                        d.max_rev_yaw_deflect_deg = d.max_rev_yaw_deflect_deg.max(defl);
                        let heading = docking.reverse_heading_error(map.pose.yaw_rad).abs().to_degrees();
                        d.max_rev_heading_error_deg = d.max_rev_heading_error_deg.max(heading);
                    }
                    // If `DoubleShockSeat` rejected Shock 2 (old controller), model the observed
                    // bridge floor-ToF on RetryPullout so old code fails the positive cleanly.
                    if docking.stage == DockStage::RetryPullout
                        && lip_rt.second_shock_fired
                        && lip_profile.is_some_and(|lp| lp.exercise == LipExercise::DoubleShockSeat)
                    {
                        lip_rt.blocked_pullout_active = true;
                        lip_rt.blocked_origin_x = true_x;
                    }
                }
                if docking.stage != DockStage::BackingOntoDock {
                    rev_start_true_yaw = None;
                }
                max_retries = max_retries.max(docking.retries);
                a
            }
            AutonomyMode::Charging => {
                if hw.is_some() {
                    // Never score `already_on_power` or unverified Charging transitions as docked!
                    if let Some(d) = hw_diag.as_mut() {
                        d.failed_reason
                            .get_or_insert_with(|| final_stage.clone());
                    }
                    break;
                }
                trajectory.push((true_x, true_y));
                return TrialResult {
                    scenario: cfg.scenario.clone(),
                    initial_search_ms,
                    reacquisition_ms,
                    spins,
                    approach_losses,
                    seed: cfg.seed,
                    docked: true,
                    sim_secs: now_ms as f32 / 1000.0,
                    retries: max_retries,
                    cliff_trips,
                    stall_trips,
                    stall_report_ticks,
                    tread_slowdowns,
                    homing_collision_ticks,
                    homing_ticks,
                    final_stage: "docked".to_string(),
                    final_x_mm: true_x,
                    final_y_mm: true_y,
                    final_yaw_deg: true_yaw.to_degrees(),
                    last_log,
                    hw_diag,
                    trajectory,
                };
            }
            _ => {
                break;
            }
        };

        if act.tread_slowdown {
            tread_slowdowns += 1;
            anchored = false;
        }
        if cfg.trace && mode == AutonomyMode::ReturningHome {
            println!(
                "home t={} map=({:.1},{:.1},{:+.1}) next={:?} range={:?} ground=({:.1},{:.1},{:+.1}) touch={} trip={:?} request={:?} brake={}",
                now_ms, map.pose.x_mm, map.pose.y_mm, map.pose.yaw_rad.to_degrees(),
                waypoints.front(), telem.prox.filtered_range_mm(), true_x, true_y, true_yaw.to_degrees(),
                collided_this_tick, telem.safety_trip, act.motors.map(|m| (m.0, m.1)), act.stop_motors,
            );
        }
        if cfg.trace && (tick % 5 == 0 || act.log.is_some()) {
            println!(
                "t={:4.1}s mode={:?} stg={} pos=({:.0},{:.0}) yaw={:+.0}deg det={} gl={} src={} cx={:+.2} d={:.0} p3={} slip={} ir={:?} power={:.2} cmd=({:+.2},{:+.2}) log={:?}",
                now_ms as f32 / 1000.0,
                mode,
                final_stage,
                true_x,
                true_y,
                true_yaw.to_degrees(),
                vis.charger_detected,
                vis.charger_glimpse,
                vis.charger_source,
                vis.charger_cx_norm,
                vis.charger_dist_mm,
                vis.charger_pose_3d.map(|p| format!("({:.0},{:+.0})", p.forward_mm, p.lateral_mm)).unwrap_or_else(|| "-".into()),
                vis.visual_slip,
                telem.cliffs,
                telem.charger_volts,
                cmd.0,
                cmd.1,
                act.log.as_ref().map(|l| l.1.as_str()).unwrap_or("")
            );
        }
        if let Some((_, msg)) = act.log {
            if let Some(d) = hw_diag.as_mut() {
                if msg.contains("Level at rest on ramp") {
                    d.ramp_roll_resumes += 1;
                }
                if msg.contains("twisted on ramp") {
                    d.ramp_twist_snags += 1;
                }
            }
            last_log = msg;
        }
        if let Some(st) = act.dock_stage {
            if let Some(d) = hw_diag.as_mut() {
                if let Some(pd) = &mut d.paired_diag {
                    if st == "checking_ramp" {
                        pd.checking_ramp_ticks += 1;
                    }
                    if st == "seating_ramp" && act.motors.is_some() {
                        pd.seating_ramp_pulses += 1;
                    }
                }
                match st {
                    "checking_roll" => d.roll_brakes_seen += 1,
                    "settling_apron" => d.apron_settling_ticks += 1,
                    "seating_apron" => d.apron_seating_pulses += 1,
                    _ => {}
                }
            }
            final_stage = st.to_string();
        }
        if let Some(lp) = lip_profile {
            if final_stage == "checking_lip" {
                lip_rt.checking_lip_ticks += 1;
            } else if final_stage == "probing_lip" {
                lip_rt.probing_lip_ticks += 1;
            }
            let probe_fwd_cmd = final_stage == "probing_lip"
                && act
                    .motors
                    .is_some_and(|(l, r, _, _, ttl)| l + r > 0.10 && ttl > 0);
            if probe_fwd_cmd && !lip_rt.prev_probe_fwd_cmd {
                lip_rt.probe_bursts += 1;
            }
            lip_rt.prev_probe_fwd_cmd = probe_fwd_cmd;

            if matches!(
                lp.exercise,
                LipExercise::DoubleShockSeat | LipExercise::OneSidedRailNeg
            ) {
                if lip_rt.shock1_fired && !lip_rt.second_shock_fired {
                    if final_stage == "checking_roll" {
                        lip_rt.lower_ramp_braked = true;
                    }
                    if lip_rt.lower_ramp_braked
                        && docking.stage == DockStage::BackingOntoDock
                        && final_stage == "backing_in"
                        && act.motors.is_some_and(|(l, r, _, _, _)| l + r < -0.10)
                    {
                        lip_rt.lower_ramp_resumed = true;
                    }
                }
                if lip_rt.second_shock_fired && docking.stage == DockStage::BackingOntoDock {
                    if final_stage == "checking_roll" || final_stage == "settling_apron" {
                        lip_rt.second_shock_braked = true;
                    }
                    if lip_rt.second_shock_braked
                        && (final_stage == "backing_in" || final_stage == "seating_apron")
                        && act.motors.is_some_and(|(l, r, _, _, _)| l + r < -0.10)
                    {
                        lip_rt.second_shock_resumed = true;
                    }
                }
            }
        }
        if let Some((l, r, lf, hd, ttl)) = act.motors {
            cmd = (l, r, lf, hd, now_ms + ttl as u64);
        } else if act.stop_motors {
            cmd = (0.0, 0.0, 0.0, 0.0, now_ms);
        }
        if let Some(next) = act.next_mode {
            if next != mode {
                if next == AutonomyMode::VisualDocking {
                    docking.reset();
                    if marked {
                        docking.require_printed_id();
                    }
                }
                mode = next;
            }
        }
        if act.dock_failed_reason.is_some() || act.nav_failed_reason.is_some() {
            if let Some(d) = hw_diag.as_mut() {
                d.failed_reason = act
                    .dock_failed_reason
                    .map(str::to_string)
                    .or_else(|| act.nav_failed_reason.as_ref().map(|r| r.2.to_string()));
            }
            break;
        }
        if should_score_docked(
            hw.is_some(),
            act.docked_success_ms,
            act.dock_failed_reason,
            act.nav_failed_reason.is_some(),
            on_charger,
            contact,
            hw_contact.sustained_full_ms,
        ) {
            if let Some(lp) = lip_profile {
                if (lp.exercise == LipExercise::OneSidedRailNeg && max_retries == 0)
                    || matches!(
                        lp.exercise,
                        LipExercise::DarkObstacleRampNeg | LipExercise::FlatFloorObstacleNeg
                    )
                {
                    lip_rt.false_dock = true;
                }
            }
            if let Some(d) = hw_diag.as_mut() {
                d.within_provisional_10mm = true_y.abs() <= PROVISIONAL_NOMINAL_CLEARANCE_MM;
                d.final_head_pitch_rad = head_pitch;
                if let Some(lp) = lip_profile {
                    d.lip_diag = Some(finalize_lip_diag(lp, &lip_rt, true, max_retries, "docked"));
                }
            }
            trajectory.push((true_x, true_y));
            return TrialResult {
                scenario: cfg.scenario.clone(),
                initial_search_ms,
                reacquisition_ms,
                spins,
                approach_losses,
                seed: cfg.seed,
                docked: true,
                sim_secs: now_ms as f32 / 1000.0,
                retries: max_retries,
                cliff_trips,
                stall_trips,
                stall_report_ticks,
                tread_slowdowns,
                homing_collision_ticks,
                homing_ticks,
                final_stage: "docked".to_string(),
                final_x_mm: true_x,
                final_y_mm: true_y,
                final_yaw_deg: true_yaw.to_degrees(),
                last_log,
                hw_diag,
                trajectory,
            };
        }
    }

    if let Some(d) = hw_diag.as_mut() {
        d.within_provisional_10mm = true_y.abs() <= PROVISIONAL_NOMINAL_CLEARANCE_MM;
        d.final_head_pitch_rad = head_pitch;
        if d.failed_reason.is_none() && final_stage != "docked" {
            d.failed_reason = Some(final_stage.clone());
        }
        if let Some(lp) = lip_profile {
            d.lip_diag = Some(finalize_lip_diag(lp, &lip_rt, false, max_retries, &final_stage));
        }
    }
    trajectory.push((true_x, true_y));
    TrialResult {
        scenario: cfg.scenario.clone(),
        initial_search_ms,
        reacquisition_ms,
        spins,
        approach_losses,
        seed: cfg.seed,
        docked: false,
        sim_secs: elapsed_ms as f32 / 1000.0,
        retries: max_retries,
        cliff_trips,
        stall_trips,
        stall_report_ticks,
        tread_slowdowns,
        homing_collision_ticks,
        homing_ticks,
        final_stage,
        final_x_mm: true_x,
        final_y_mm: true_y,
        final_yaw_deg: true_yaw.to_degrees(),
        last_log,
        hw_diag,
        trajectory,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trim_pulse_expires_between_controller_ticks() {
        let length = |end: u64, ttl: u64| (0..5).map(|step| command_ms(end, step, 1000 + ttl)).sum::<u64>();
        assert_eq!(length(1100, 55), 55);
        assert_eq!(length(1100, 230), 100);
        assert_eq!(length(1200, 55), 0);
        assert_eq!(length(1200, 160), 60);
        assert_eq!(length(1300, 230), 30);
    }

    fn test_hardware_cfg(seed: u64, x: f32, y: f32, yaw_deg: f32, hw: HardwareProfile) -> SimConfig {
        SimConfig {
            scenario: "hardware_alcove".to_string(),
            seed,
            start_x_mm: x,
            start_y_mm: y,
            start_yaw_rad: yaw_deg.to_radians(),
            odom_err_x_mm: 0.0,
            odom_err_y_mm: 0.0,
            odom_err_yaw_rad: 0.0,
            left_wheel_scale: 0.91,
            right_wheel_scale: 1.09,
            gyro_bias_dps: 0.35,
            start_head_pitch_rad: -0.25,
            start_lift: 0.10,
            breadcrumbs: Vec::new(),
            max_sim_secs: 15.0,
            camera_delay_ticks: 2,
            battery_volts: 3.84,
            one_wheel_stiction: 0.36,
            tof_lift_crosstalk: true,
            tread_slip_on_collision: true,
            direct_dock: true,
            trace: false,
            hardware: Some(hw),
        }
    }

    #[test]
    fn hardware_cliffs_are_high_on_floor_and_drop_on_ramp() {
        let w = World::alcove_4leg_table(8.0);
        let hw = HardwareProfile::default();
        let mut rng = SimpleRng::new(42);

        let (floor_cl, floor_mask, floor_ramp) =
            compute_hardware_cliffs(&w, &hw, 210.0, 0.0, 0.0, &mut rng);
        assert_eq!(floor_mask, 0);
        assert!(!floor_ramp);
        assert!(floor_cl[2] > 550 && floor_cl[3] > 550);

        let (ramp_cl, ramp_mask, on_ramp) =
            compute_hardware_cliffs(&w, &hw, 65.0, 0.0, 0.0, &mut rng);
        assert_eq!(ramp_mask, 0);
        assert!(on_ramp);
        assert!(ramp_cl[2] < 200 && ramp_cl[3] < 300);
    }

    #[test]
    fn hardware_imu_floor_shock_clears_at_rest_but_rail_snag_persists() {
        let hw = HardwareProfile {
            floor_shock_period_ticks: 10,
            floor_shock_phase_ticks: 5,
            floor_shock_g: 0.25,
            ..HardwareProfile::default()
        };
        let mut rng = SimpleRng::new(7);

        // Moving on flat floor at shock tick -> isolated lateral spike > 0.20g
        let (shock_imu, is_shock) =
            compute_hardware_imu(&hw, 15, 0.205, 40.0, false, true, None, &mut rng);
        assert!(is_shock);
        assert!(shock_imu.accel_g[1].abs() > 0.20);
        // Gravity-projected gyro preserves exact yaw rate
        let amag = (shock_imu.accel_g[0].powi(2)
            + shock_imu.accel_g[1].powi(2)
            + shock_imu.accel_g[2].powi(2))
        .sqrt();
        let proj = (shock_imu.gyro_dps[0] * shock_imu.accel_g[0]
            + shock_imu.gyro_dps[1] * shock_imu.accel_g[1]
            + shock_imu.gyro_dps[2] * shock_imu.accel_g[2])
            / amag;
        assert!((proj - 40.0).abs() < 1e-3);

        // Braked at rest on flat floor -> settles below 0.12g so nav_core continues reverse
        let (rest_imu, rest_shock) =
            compute_hardware_imu(&hw, 15, 0.205, 0.0, false, false, None, &mut rng);
        assert!(!rest_shock);
        assert!(rest_imu.accel_g[1].abs() < 0.12);

        // Snagged on left/right rail -> sustained roll persists even when braked at rest
        let (left_imu, _) =
            compute_hardware_imu(&hw, 16, 0.205, 0.0, true, false, Some(RailSide::Left), &mut rng);
        let (right_imu, _) =
            compute_hardware_imu(&hw, 16, 0.205, 0.0, true, false, Some(RailSide::Right), &mut rng);
        assert!(left_imu.accel_g[1] < -0.20);
        assert!(right_imu.accel_g[1] > 0.20);
        assert!(left_imu.accel_g[2] < 0.12); // ramp pitch shift
    }

    #[test]
    fn one_wheel_rail_snag_pins_snagged_encoder_and_twists_free_tread() {
        let (dl_l, dr_l, omega_l) =
            apply_one_wheel_snag_step(RailSide::Left, -100.0, -100.0, 84.0, 0.02);
        assert_eq!(dl_l, 0.0);
        assert!(dr_l < 0.0);
        assert!(omega_l < 0.0);

        let (dl_r, dr_r, omega_r) =
            apply_one_wheel_snag_step(RailSide::Right, -100.0, -100.0, 84.0, 0.02);
        assert!(dl_r < 0.0);
        assert_eq!(dr_r, 0.0);
        assert!(omega_r > 0.0);
    }

    #[test]
    fn momentary_contact_bounce_and_failed_limits_never_score_docked() {
        let hw = HardwareProfile {
            momentary_bounce_ticks: Some(2),
            bounce_to_partial: true,
            brake_coast_mm: 4.0,
            ..HardwareProfile::default()
        };
        let mut tracker = HardwareContactTracker::default();
        let mut x = 10.0f32;

        // 2 ticks (200ms) of momentary full contact, then bounce recoil to Partial (2.2V)
        let (c1, b1) = tracker.step(DockContact::Full, &hw, &mut x);
        assert_eq!(c1, DockContact::Full);
        assert!(!b1);
        assert!((x - 6.0).abs() < 1e-4);

        let (c2, b2) = tracker.step(DockContact::Full, &hw, &mut x);
        assert_eq!(c2, DockContact::Full);
        assert!(!b2);

        let (c3, b3) = tracker.step(DockContact::Full, &hw, &mut x);
        assert_eq!(c3, DockContact::Partial);
        assert!(b3);
        assert_eq!(tracker.sustained_full_ms, 0);
        assert!(x > 15.0);

        // Guard rejects failed limits, partial contacts, and sub-dwell touches
        assert!(!should_score_docked(true, Some(200), Some("partial_contact_limit"), false, true, DockContact::Full, 6000));
        assert!(!should_score_docked(true, Some(200), None, true, true, DockContact::Full, 6000));
        assert!(!should_score_docked(true, Some(200), None, false, true, DockContact::Full, 200));
        assert!(!should_score_docked(true, None, None, false, true, DockContact::Full, 6000));
        assert!(should_score_docked(true, Some(5200), None, false, true, DockContact::Full, DWELL_MS));
    }

    #[test]
    fn already_on_power_and_repeated_frame_cadence_in_hardware_trial() {
        let w = World::alcove_4leg_table(8.0);
        // Starting on power must never score `docked = true` in hardware mode.
        let on_power_cfg = test_hardware_cfg(9901, 0.0, 0.0, 0.0, HardwareProfile::default());
        let r_power = run_homing_dock_trial(&w, &on_power_cfg);
        assert!(!r_power.docked);
        assert_eq!(r_power.final_stage, "already_on_power");

        // Short near-dock hardware run verifies 3-4 Hz cadence and 300-600ms repeated-frame gaps.
        let mut cam_cfg = test_hardware_cfg(
            9902,
            195.0,
            0.0,
            180.0,
            HardwareProfile {
                frame_intervals_ticks: [3, 3, 4, 3, 5, 3, 4, 6],
                ..HardwareProfile::default()
            },
        );
        cam_cfg.max_sim_secs = 6.0;
        let r_cam = run_homing_dock_trial(&w, &cam_cfg);
        let d = r_cam.hw_diag.expect("hardware diagnostics present");
        assert!(d.frames_delivered > 0);
        assert!(d.repeated_frame_ticks > 0);
        assert!(d.max_frame_gap_ms >= 300 && d.max_frame_gap_ms <= 600);
        assert!(!d.tray_recognized);
        assert_eq!(d.tray_hits, 0);
    }

    #[test]
    fn stripe_head_motor_pulse_and_imu_pitch_coupling() {
        // Measured live pulse: 0.48 PWM for 65 ms moved pitch from -0.082 to +0.175 rad (+0.256 rad).
        let after = step_head_pitch(-0.082, 0.48, 8.2, 0.065);
        assert!(
            (after - 0.174).abs() < 0.008,
            "expected ~+0.174 rad after 65ms @ 0.48 PWM, got {after:+.3}"
        );
        // Sub-stiction command (< 0.45 PWM) produces no motion.
        assert_eq!(step_head_pitch(-0.082, 0.35, 8.2, 0.065), -0.082);

        // Opt-in IMU pitch coupling follows live head pitch on flat floor and shifts on ramp.
        let hw = HardwareProfile {
            imu_follows_head_pitch: true,
            ..HardwareProfile::default()
        };
        let mut rng = SimpleRng::new(19);
        let (low_imu, _) = compute_hardware_imu(&hw, 1, -0.082, 0.0, false, false, None, &mut rng);
        let (high_imu, _) = compute_hardware_imu(&hw, 2, 0.175, 0.0, false, false, None, &mut rng);
        let (ramp_imu, _) = compute_hardware_imu(&hw, 3, 0.175, 0.0, true, false, None, &mut rng);
        assert!((low_imu.accel_g[2] - (-0.082f32).sin()).abs() < 1e-4);
        assert!((high_imu.accel_g[2] - 0.175f32.sin()).abs() < 1e-4);
        assert!(ramp_imu.accel_g[2] < high_imu.accel_g[2] - 0.08);
    }

    #[test]
    fn stripe_head_settling_and_tray_recognition_tracked_in_trial() {
        let w = World::alcove_4leg_table(8.0);
        let stripe_hw = HardwareProfile {
            label: "stripe_unit_pos30",
            render_tray_stripe: true,
            tray_contrast_scale: 1.0,
            head_speed_rad_s: 8.2,
            imu_follows_head_pitch: true,
            ..HardwareProfile::default()
        };
        let mut cfg = test_hardware_cfg(9910, 220.0, 30.0, -174.0, stripe_hw);
        cfg.scenario = "stripe_alcove".to_string();
        cfg.start_head_pitch_rad = -0.082;
        cfg.max_sim_secs = 5.0;
        let r = run_homing_dock_trial(&w, &cfg);
        let d = r.hw_diag.expect("stripe diagnostics present");
        assert!(
            (0.05..=0.35).contains(&d.final_head_pitch_rad),
            "head pitch did not settle near +0.20 rad: {:+.3}",
            d.final_head_pitch_rad
        );
        assert!(d.tray_recognized && d.tray_hits >= 1);
        let first_lat = d.first_tray_lat_mm.expect("first tray lateral offset recorded");
        assert!(first_lat > 18.0 && first_lat < 36.0, "unexpected +Y lateral {first_lat:+.1}mm");

        // Negative low-contrast control must not report false tray recognition.
        let neg_hw = HardwareProfile {
            label: "stripe_unit_low_contrast",
            render_tray_stripe: true,
            tray_contrast_scale: 0.04,
            head_speed_rad_s: 8.2,
            imu_follows_head_pitch: true,
            ..HardwareProfile::default()
        };
        let mut neg_cfg = test_hardware_cfg(9911, 215.0, 12.0, -177.0, neg_hw);
        neg_cfg.scenario = "stripe_alcove".to_string();
        neg_cfg.start_head_pitch_rad = -0.082;
        neg_cfg.max_sim_secs = 5.0;
        let r_neg = run_homing_dock_trial(&w, &neg_cfg);
        let d_neg = r_neg.hw_diag.expect("negative stripe diagnostics present");
        assert!(!d_neg.tray_recognized);
        assert_eq!(d_neg.tray_hits, 0);
    }

    #[test]
    fn ramp_ir_zones_transition_independently_across_lip_stripe_and_bay() {
        let w = World::alcove_4leg_table(8.0);
        let hw = HardwareProfile {
            ramp_model: Some(RampProfile::default()),
            ..HardwareProfile::default()
        };
        let mut rng = SimpleRng::new(1310);

        // 1. Flat floor: all 4 sensors well above 300
        let (cl_f, mask_f, rl_f, rr_f, fr_f) =
            compute_ramp_cliffs(&w, &hw, 160.0, 0.0, 0.0, None, &mut rng);
        assert_eq!(mask_f, 0);
        assert!(!rl_f && !rr_f && !fr_f);
        assert!(cl_f.iter().all(|&v| v > 500));

        // 2. Angled entry at lip: RL crosses onto black lip (<300) while RR stays on floor (>500)
        //    At x=88, y=0, yaw=+0.30 rad: RL.x = 88 - 28*cos(0.3) - 22*sin(0.3) = 54.7 <= 60 (lip!)
        //    RR.x = 88 - 28*cos(0.3) + 22*sin(0.3) = 67.7 > 60 (floor!)
        let (cl_a, _, rl_a, rr_a, fr_a) =
            compute_ramp_cliffs(&w, &hw, 88.0, 0.0, 0.30, None, &mut rng);
        assert!(rl_a && !rr_a && !fr_a);
        assert!(cl_a[2] < 250 && cl_a[3] > 500);

        // 3. Rear sensor over bright matte-gray center stripe (x_s in (-14..34], |y_s| <= 18)
        //    At x=38, y=-15, yaw=0: RL = (10, +7) -> gray stripe (>340), RR = (10, -37) -> black channel (<220)
        let (cl_s, _, rl_s, rr_s, _) =
            compute_ramp_cliffs(&w, &hw, 38.0, -15.0, 0.0, None, &mut rng);
        assert!(rl_s && rr_s);
        assert!(cl_s[2] > 340 && cl_s[3] < 220);

        // 4. Lifted corner on right side rail drops to air-gap range (<110);
        //    low-roll ramp twist darkens both rear sensors into (80..=200) <= 210.
        let (cl_snag, _, _, _, _) =
            compute_ramp_cliffs(&w, &hw, 38.0, -15.0, 0.0, Some(RailSide::Right), &mut rng);
        assert!(cl_snag[3] < 110);

        let hw_tw = HardwareProfile {
            ramp_model: Some(RampProfile {
                low_roll_ramp_twist: true,
                ..RampProfile::default()
            }),
            ..HardwareProfile::default()
        };
        let (cl_tw, _, _, _, _) =
            compute_ramp_cliffs(&w, &hw_tw, 57.0, -22.0, 0.0, Some(RailSide::Right), &mut rng);
        assert!(
            (80..=200).contains(&cl_tw[2]) && (80..=200).contains(&cl_tw[3]),
            "expected both rear channels darkened <= 200 on low-roll twist, got {:?}",
            cl_tw
        );

        // 5. Seated pose (x=0, y=0, yaw=0): front on ramp (x=+28), rear in dark contact bay (x=-28)
        let (cl_seat, _, rl_seat, rr_seat, fr_seat) =
            compute_ramp_cliffs(&w, &hw, 0.0, 0.0, 0.0, None, &mut rng);
        assert!(rl_seat && rr_seat && fr_seat);
        assert!(cl_seat[2] < 240 && cl_seat[3] < 240);
    }

    #[test]
    fn ramp_pitch_tof_and_transient_vs_sustained_roll() {
        let rp = RampProfile {
            lip_bump_g: 0.24,
            ..RampProfile::default()
        };
        let hw = HardwareProfile {
            imu_follows_head_pitch: true,
            ramp_model: Some(rp.clone()),
            ..HardwareProfile::default()
        };
        let mut rng = SimpleRng::new(1311);

        // 1. Outward ToF: open floor -> filtered None; shallow rail mouth (bridge_frac < 0.48) ->
        //    filtered None; deeper ramp bridge (bridge_frac >= 0.48) -> strong close floor return (<105 mm);
        //    leveled on ramp (`front_on_ramp`) -> filtered None (~132 mm @ ~950 MCPS).
        let (mm_fl, mcps_fl) = compute_ramp_tof(900.0, 150.0, 0.0, false, false, &mut rng);
        assert!(ProxSample { raw_range_mm: mm_fl, signal_rate_mcps: mcps_fl, sigma_mm: 2, ambient: 1000, spad_count: 1280 }.filtered_range_mm().is_none());

        let (mm_sh, mcps_sh) = compute_ramp_tof(900.0, 58.0, 0.0, true, false, &mut rng);
        assert!(
            ProxSample { raw_range_mm: mm_sh, signal_rate_mcps: mcps_sh, sigma_mm: 2, ambient: 1000, spad_count: 1280 }
                .filtered_range_mm()
                .is_none(),
            "expected shallow rail mouth ToF to stay unfiltered, got {mm_sh}mm @ {mcps_sh}mcps"
        );

        let (mm_br, mcps_br) = compute_ramp_tof(900.0, 50.0, 0.0, true, false, &mut rng);
        let filt_br = ProxSample { raw_range_mm: mm_br, signal_rate_mcps: mcps_br, sigma_mm: 2, ambient: 1000, spad_count: 1280 }.filtered_range_mm();
        assert!(filt_br.is_some_and(|d| d < 105), "expected close ramp-bridge ToF, got {mm_br}mm @ {mcps_br}mcps");

        let (mm_st, mcps_st) = compute_ramp_tof(900.0, 0.0, 0.0, true, true, &mut rng);
        assert!(ProxSample { raw_range_mm: mm_st, signal_rate_mcps: mcps_st, sigma_mm: 2, ambient: 1000, spad_count: 1280 }.filtered_range_mm().is_none());

        // 2. Pitch curve: flat floor (+0.17g) -> nose-down bridge (<0.0g) -> settled on ramp (+0.02..+0.06g)
        let (imu_fl, _) = compute_ramp_imu(&hw, &rp, 5, 150.0, 0.17, 0.0, false, false, false, None, None, None, &mut rng);
        let (imu_br, _) = compute_ramp_imu(&hw, &rp, 6, 36.0, 0.17, 0.0, true, false, true, None, None, None, &mut rng);
        let (imu_st, _) = compute_ramp_imu(&hw, &rp, 7, 0.0, 0.17, 0.0, true, true, false, None, None, None, &mut rng);
        assert!(imu_fl.accel_g[2] > 0.12);
        assert!(imu_br.accel_g[2] < -0.05, "expected nose-down bridge pitch, got {:+.3}", imu_br.accel_g[2]);
        assert!(imu_st.accel_g[2] > -0.01 && imu_st.accel_g[2] < 0.08);

        // 3. Transient lateral bump clears at rest; sustained rail roll persists at rest; low-roll twist stays flat
        let (imu_bump, is_shk) = compute_ramp_imu(&hw, &rp, 8, 150.0, 0.17, 0.0, false, false, true, None, Some(0.24), None, &mut rng);
        assert!(is_shk && imu_bump.accel_g[1] > 0.20);
        let (imu_rest, is_shk_rest) = compute_ramp_imu(&hw, &rp, 8, 150.0, 0.17, 0.0, false, false, false, None, Some(0.24), None, &mut rng);
        assert!(!is_shk_rest && imu_rest.accel_g[1].abs() < 0.08);
        let (imu_snag, _) = compute_ramp_imu(&hw, &rp, 9, 40.0, 0.17, 0.0, true, false, false, Some(RailSide::Left), None, None, &mut rng);
        assert!(imu_snag.accel_g[1] < -0.20);

        let rp_twist = RampProfile { low_roll_ramp_twist: true, rail_deflect_rad_s: 0.85, ..rp };
        let (imu_tw, _) = compute_ramp_imu(&hw, &rp_twist, 9, 40.0, 0.17, 0.0, true, false, false, Some(RailSide::Right), None, None, &mut rng);
        assert!(imu_tw.accel_g[1].abs() < 0.10);
        let (dl_tw, dr_tw, omega_tw) = apply_ramp_twist_step(RailSide::Right, -100.0, -100.0, 84.0, 0.85, 0.02);
        assert!(dl_tw < dr_tw && omega_tw > 1.0);
    }

    #[test]
    fn upper_lip_oscillation_preserves_yaw_projection_and_separates_rest_from_tilt() {
        let seat_ok = SeatProfile::default();
        let seat_tilt = SeatProfile {
            sustained_tilt_g: Some(-0.18),
            ..SeatProfile::default()
        };
        let rp = RampProfile {
            seat_model: Some(seat_ok.clone()),
            ..RampProfile::default()
        };
        let hw = HardwareProfile {
            imu_follows_head_pitch: true,
            ramp_model: Some(rp.clone()),
            ..HardwareProfile::default()
        };
        let mut rng = SimpleRng::new(1410);

        // Tick 2 triggers Seating handoff: |ay| in [0.12..0.48), |gyro_dps[1]| > 15, zero yaw corruption
        let ov2 = upper_lip_imu_override(&seat_ok, Some(2), 0).expect("tick 2 oscillates");
        let (imu2, _) = compute_ramp_imu(&hw, &rp, 10, 40.0, 0.17, 0.0, true, false, false, None, None, Some(ov2), &mut rng);
        assert!((0.12..0.48).contains(&imu2.accel_g[1].abs()));
        assert!(imu2.gyro_dps[1].abs() > 15.0);
        let amag = (imu2.accel_g[0].powi(2) + imu2.accel_g[1].powi(2) + imu2.accel_g[2].powi(2)).sqrt();
        let yaw_proj = (imu2.gyro_dps[0] * imu2.accel_g[0]
            + imu2.gyro_dps[1] * imu2.accel_g[1]
            + imu2.gyro_dps[2] * imu2.accel_g[2])
            / amag;
        assert!(yaw_proj.abs() < 1e-3, "pitch oscillation leaked into yaw projection: {yaw_proj}");

        // Tick 6 settles to true rest for positive profile; sustained tilt persists >= 0.15g
        let ov6_ok = upper_lip_imu_override(&seat_ok, Some(6), 0).expect("tick 6 settles");
        assert!(ov6_ok.0.abs() < 0.075 && ov6_ok.2.abs() < 5.0);
        assert!(upper_lip_imu_override(&seat_ok, Some(7), 0).is_none());

        let ov6_tilt = upper_lip_imu_override(&seat_tilt, Some(6), 0).expect("tilt persists");
        assert!(ov6_tilt.0.abs() >= 0.15);
    }

    #[test]
    fn lip_head_encoder_tracking_and_imu_body_pitch_recovery() {
        let lp = LipProfile::for_exercise(LipExercise::FloorProbeClear);
        let hw = HardwareProfile {
            imu_follows_head_pitch: true,
            ..HardwareProfile::default()
        };
        // Test across two very different head pitches (-0.15 rad vs +0.35 rad):
        // head-encoder-compensated body pitch must recover 0 deg on flat floor and -11 deg on bridge.
        for &hp in &[-0.15f32, 0.174, 0.35] {
            let he = head_pitch_to_enc(hp);
            let (imu_flat, _) =
                compute_lip_imu(&hw, &lp, he, 0.25, false, false, false, false, false, false, None, 0.0);
            let (imu_bridge, _) =
                compute_lip_imu(&hw, &lp, he, 0.25, true, false, false, false, true, false, None, 0.0);
            let gp_flat = imu_flat.accel_g[2].atan2(-imu_flat.accel_g[0]);
            let gp_bridge = imu_bridge.accel_g[2].atan2(-imu_bridge.accel_g[0]);
            let ref_intr = gp_flat - HEAD_ENC_RAD_PER_TICK * he as f32;
            let bp_bridge_deg = ((gp_bridge - HEAD_ENC_RAD_PER_TICK * he as f32) - ref_intr).to_degrees();
            assert!(
                (bp_bridge_deg - (-11.0)).abs() < 0.15,
                "expected -11.0 deg body pitch at hp={hp:+.3} (enc={he}), got {bp_bridge_deg:+.2}"
            );
            assert!(imu_bridge.accel_g[1].abs() < 0.05);
            assert!(imu_bridge.gyro_dps[0].abs() < 1.0 && imu_bridge.gyro_dps[1].abs() < 0.2);
        }
    }

    #[test]
    fn lip_tof_floor_clear_vs_dark_obstacle_and_cliffs() {
        let w = World::alcove_4leg_table(8.0);
        let hw = HardwareProfile::default();
        let lp_floor = LipProfile::for_exercise(LipExercise::FloorProbeClear);
        let lp_obs = LipProfile::for_exercise(LipExercise::DarkObstacleRampNeg);
        let lp_flat = LipProfile::for_exercise(LipExercise::FlatFloorObstacleNeg);

        // Initial blocked RetryPullout on ramp: identical 93/6000/spad183 + bright front / mixed rear min 120.
        assert_eq!(compute_lip_tof(&lp_floor, 900.0, 0.0, true, false, true, 0.0), (93, 6000, 183));
        assert_eq!(compute_lip_tof(&lp_obs, 900.0, 0.0, true, false, true, 0.0), (93, 6000, 183));
        let (cl_f, _, _, _, _) = compute_lip_cliffs(&w, &hw, &lp_floor, 60.0, 0.0, 0.0, false, true, 0.0);
        let (cl_o, _, _, _, _) = compute_lip_cliffs(&w, &hw, &lp_obs, 60.0, 0.0, 0.0, false, true, 0.0);
        assert_eq!(cl_f, cl_o);
        assert!(cl_f[0] > 600 && cl_f[1] > 600 && cl_f[2] > 300 && cl_f[3] == 120);

        // After 11 mm forward: floor clears to >128 mm & unfiltered None; dark obstacle gets closer & stronger.
        let (d_fl, m_fl, sp_fl) = compute_lip_tof(&lp_floor, 900.0, 0.0, true, false, true, 11.0);
        assert!(d_fl > 128 && sp_fl == 183);
        assert!(ProxSample { raw_range_mm: d_fl, sigma_mm: 0, signal_rate_mcps: m_fl, ambient: 62, spad_count: sp_fl }.filtered_range_mm().is_none());

        let (d_ob, m_ob, sp_ob) = compute_lip_tof(&lp_obs, 900.0, 0.0, true, false, true, 11.0);
        assert!(d_ob <= 83 && m_ob > 7500 && sp_ob == 183);
        assert_eq!(ProxSample { raw_range_mm: d_ob, sigma_mm: 0, signal_rate_mcps: m_ob, ambient: 62, spad_count: sp_ob }.filtered_range_mm(), Some(d_ob));

        // Flat floor negative: bright all-4 cliffs and 0 deg pitch drop.
        let (cl_fl, _, _, _, _) = compute_lip_cliffs(&w, &hw, &lp_flat, 110.0, 0.0, 0.0, false, true, 0.0);
        assert!(cl_fl.iter().all(|&c| c > 600));
        let he = head_pitch_to_enc(0.174);
        let (imu_flat_obs, _) =
            compute_lip_imu(&hw, &lp_flat, he, 0.25, false, false, false, false, true, false, None, 0.0);
        let gp = imu_flat_obs.accel_g[2].atan2(-imu_flat_obs.accel_g[0]);
        let bp_deg = ((gp - HEAD_ENC_RAD_PER_TICK * he as f32) - HEAD_ENC_ZERO_PITCH_RAD).to_degrees();
        assert!(bp_deg.abs() < 0.2, "flat-floor obstacle should stay ~0 deg pitch, got {bp_deg:+.2}");

        // One-sided rail negative: sustained -0.30g roll persists at rest with asymmetric lifted rear IR.
        let lp_rail = LipProfile::for_exercise(LipExercise::OneSidedRailNeg);
        let (cl_rail, _, _, _, _) = compute_lip_cliffs(&w, &hw, &lp_rail, 36.0, 0.0, 0.0, true, false, 0.0);
        assert!(cl_rail[0] > 600 && cl_rail[1] > 600 && cl_rail[2] < 110 && cl_rail[3] > 300);
        let (imu_rail, _) =
            compute_lip_imu(&hw, &lp_rail, he, 0.25, true, false, false, true, false, false, None, 0.0);
        assert!(imu_rail.accel_g[1] <= -0.28);
    }

    #[test]
    fn physical_ramp_ir_satisfies_gated_ramp_entry_window() {
        let w = World::alcove_4leg_table(8.0);
        let hw = HardwareProfile {
            floor_cliffs: [700, 835, 650, 695],
            ramp_model: Some(RampProfile::default()),
            ..HardwareProfile::default()
        };
        let mut rng = SimpleRng::new(9100);

        // Prior to rear ramp lip (`true_x > 88 mm`, `dist - travel > 102 mm`): all 4 IR > 360, no mask.
        for x in [190.0f32, 150.0, 120.0, 92.0] {
            let (cl, mask, rl_on, rr_on, fr_on) =
                compute_ramp_cliffs(&w, &hw, x, 0.0, 0.0, None, &mut rng);
            assert_eq!(mask, 0);
            assert!(!rl_on && !rr_on && !fr_on);
            assert!(
                cl.iter().all(|&v| v > 360),
                "prior floor IR at x={x} should be >360, got {cl:?}"
            );
        }

        // Physical rear lip crossing (`true_x in 64..=88 mm`, `dist - travel = true_x + 14 in 78..=102 mm`,
        // squarely inside `78..=115 mm`): rear pair in `85..=295`, front pair `> 420`, no mask.
        for x in [86.0f32, 80.0, 72.0, 65.0] {
            let dist_minus_travel = x + 14.0;
            assert!((78.0..=115.0).contains(&dist_minus_travel));
            let (cl, mask, rl_on, rr_on, fr_on) =
                compute_ramp_cliffs(&w, &hw, x, 0.0, 0.0, None, &mut rng);
            assert_eq!(mask, 0);
            assert!(rl_on && rr_on && !fr_on);
            assert!(cl[0] > 420 && cl[1] > 420, "front IR at x={x} should be >420: {cl:?}");
            assert!(
                (85..=295).contains(&cl[2]) && (85..=295).contains(&cl[3]),
                "rear IR at x={x} should be in 85..=295: {cl:?}"
            );
        }

        // One-sided rail lift drops the lifted rear channel below 85 (fails symmetric rear gate).
        let (cl_snag, mask_snag, _, _, _) =
            compute_ramp_cliffs(&w, &hw, 80.0, 18.0, 0.0, Some(RailSide::Left), &mut rng);
        assert_eq!(mask_snag, 0);
        assert!(
            cl_snag[2] < 85,
            "lifted left rear corner should drop below 85 air-gap threshold: {cl_snag:?}"
        );
    }

    #[test]
    fn paired_requires_tag_gate_blocks_non_tag_fallback_after_id0_lock() {
        let w = World::alcove_4leg_table(8.0);
        let tray_on = Some(TrayStripeRender {
            enabled: true,
            contrast_scale: 1.0,
        });
        let yaw = std::f32::consts::PI;

        // 1. Real detector sees paired ID 0 above factory house.
        let mut rng_ok = SimpleRng::new(9201);
        let (rgb_ok, gray_ok, luma_ok) = render_camera_with_options(
            &w,
            208.0 - 34.0,
            0.0,
            yaw,
            0.0,
            0.0,
            0.0,
            FlashlightMode::FullWhite,
            Some(11.0),
            tray_on,
            Some(PairedTagRender::id0_dim_mount()),
            &mut rng_ok,
        );
        let v_ok = vision::analyze_rgb_gray(&rgb_ok, &gray_ok, SIM_W, SIM_H, 0.0, &[]);
        assert_eq!(v_ok.charger_source, "apriltag");
        let ui_tags: Vec<_> = v_ok.tags.iter().map(|t| t.to_ui()).collect();
        assert!(ui_tags.iter().any(|t| t.id == 0 && t.paired && t.bit_errors == 0));

        // Walk real PrePosture -> Searching -> Approaching to activate `requires_tag()`.
        let mut ctrl = DockingController::default();
        let mut map = SpatialMap::default();
        let mut vis = VisionOverlay {
            frame_seq: 1,
            frame_ms: 1000,
            charger_detected: true,
            charger_glimpse: true,
            charger_cx_norm: v_ok.charger_cx_norm,
            charger_size_norm: v_ok.charger_size_norm,
            charger_dist_mm: v_ok.charger_dist_mm,
            charger_source: v_ok.charger_source.to_string(),
            charger_pose_3d: v_ok.charger_pose_3d,
            tray: v_ok.tray,
            detected_tags: ui_tags,
            ..Default::default()
        };
        let mut telem = TelemetryFrame::default();
        telem.battery_volts = 3.9;
        telem.cliffs = [700, 835, 650, 695];
        telem.imu.accel_g = [-0.98, 0.0, 0.20];
        for (seq_i, t_ms) in [(1u32, 1000u64), (2, 1500), (3, 1600)] {
            telem.seq = seq_i;
            telem.timestamp_ms = t_ms;
            vis.frame_seq = seq_i as u64;
            vis.frame_ms = t_ms;
            let _ = ctrl.step(t_ms, &telem, &vis, true, 0.20, None, &mut map);
        }
        assert!(ctrl.requires_tag(), "ID 0 lock must set docking.requires_tag()");

        // 2. Subsequent frame with wrong ID 1 (falls back to native_chevron on house):
        //    `requires_tag` gate MUST reject non-apriltag detection.
        let mut rng_id1 = SimpleRng::new(9202);
        let fake_id1 = PairedTagRender {
            payload_word: vision::TAG36H11_CODES[1],
            ..PairedTagRender::id0_dim_mount()
        };
        let (rgb_1, gray_1, luma_1) = render_camera_with_options(
            &w,
            208.0 - 34.0,
            0.0,
            yaw,
            0.0,
            0.0,
            0.0,
            FlashlightMode::FullWhite,
            Some(11.0),
            tray_on,
            Some(fake_id1),
            &mut rng_id1,
        );
        let v_1 = vision::analyze_rgb_gray(&rgb_1, &gray_1, SIM_W, SIM_H, 0.0, &[]);
        assert!(v_1.charger_detected && v_1.charger_source != "apriltag");
        let mut filter = vector_brain::dock_evidence::ChargerFilter::default();
        let wrong = filter.observe(
            &v_1, 200, luma_1, FlashlightMode::FullWhite, ctrl.requires_tag(), false,
        );
        assert!(!wrong.glimpse && wrong.rejected_by_id, "gated non-apriltag fallback");

        // Valid ID 0 can still confirm a dim frame with the light off.
        let valid = filter.observe(
            &v_ok, 400, luma_ok.min(5.0), FlashlightMode::Off, ctrl.requires_tag(), false,
        );
        assert!(valid.confirmed && !valid.rejected_by_id);
    }
}
