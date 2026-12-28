package io.github.esko997.vectorbrain.protocol

import kotlinx.serialization.SerialName
import kotlinx.serialization.Serializable
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonElement

val VectorJson = Json {
    ignoreUnknownKeys = true
    isLenient = true
    coerceInputValues = true
    encodeDefaults = true
}

@Serializable
data class RobotInfo(
    val connected: Boolean = false,
    val esn: String = "",
    @SerialName("hw_version") val hwVersion: Long = 0,
    @SerialName("os_version") val osVersion: String = "",
    @SerialName("lcd_width") val lcdWidth: Int = 160,
    @SerialName("lcd_height") val lcdHeight: Int = 80,
)

@Serializable
data class Pose2D(
    @SerialName("x_mm") val xMm: Float = 0f,
    @SerialName("y_mm") val yMm: Float = 0f,
    @SerialName("yaw_rad") val yawRad: Float = 0f,
)

@Serializable
data class ProxSample(
    @SerialName("raw_range_mm") val rawRangeMm: Int = 0,
    @SerialName("sigma_mm") val sigmaMm: Int = 0,
    @SerialName("signal_rate_mcps") val signalRateMcps: Int = 0,
    val ambient: Int = 0,
    @SerialName("spad_count") val spadCount: Int = 0,
)

@Serializable
data class ImuSample(
    @SerialName("gyro_dps") val gyroDps: List<Float> = listOf(0f, 0f, 0f),
    @SerialName("accel_g") val accelG: List<Float> = listOf(0f, 0f, 0f),
)

@Serializable
data class TelemetryFrame(
    val seq: Long = 0,
    @SerialName("timestamp_ms") val timestampMs: Long = 0,
    val cliffs: List<Int> = listOf(0, 0, 0, 0),
    @SerialName("battery_volts") val batteryVolts: Float = 0f,
    @SerialName("charger_volts") val chargerVolts: Float = 0f,
    @SerialName("on_charger") val onCharger: Boolean = false,
    @SerialName("body_temp_c") val bodyTempC: Int = 0,
    @SerialName("touch_raw") val touchRaw: Int = 0,
    val touched: Boolean = false,
    @SerialName("button_pressed") val buttonPressed: Boolean = false,
    val prox: ProxSample = ProxSample(),
    val imu: ImuSample = ImuSample(),
    @SerialName("safety_trip") val safetyTrip: String = "none",
    val emotion: String = "neutral",
    @SerialName("cam_luma") val camLuma: Float = 0f,
    val flashlight: String = "off",
    @SerialName("cliff_mask") val cliffMask: Int = 0,
    @SerialName("cliff_gray_mask") val cliffGrayMask: Int = 0,
)

@Serializable
data class DetectedTagUi(
    val id: Int = 0,
    @SerialName("cx_norm") val cxNorm: Float = 0f,
    @SerialName("cy_norm") val cyNorm: Float = 0f,
    @SerialName("dist_mm") val distMm: Float = 0f,
)

@Serializable
data class VisionOverlay(
    @SerialName("charger_detected") val chargerDetected: Boolean = false,
    @SerialName("charger_cx_norm") val chargerCxNorm: Float = 0f,
    @SerialName("charger_size_norm") val chargerSizeNorm: Float = 0f,
    @SerialName("charger_dist_mm") val chargerDistMm: Float = 0f,
    @SerialName("charger_source") val chargerSource: String = "",
    @SerialName("detected_tags") val detectedTags: List<DetectedTagUi> = emptyList(),
    @SerialName("visual_reloc_kf") val visualRelocKf: Int? = null,
    @SerialName("visual_reloc_score") val visualRelocScore: Float = 0f,
    @SerialName("last_vlm_caption") val lastVlmCaption: String? = null,
    @SerialName("last_vlm_room") val lastVlmRoom: String? = null,
    @SerialName("last_vlm_objects") val lastVlmObjects: List<String> = emptyList(),
)

@Serializable
data class LogEntry(
    @SerialName("ts_ms") val tsMs: Long = 0,
    val kind: String = "",
    val message: String = "",
)

@Serializable
data class MappingSchedule(
    val enabled: Boolean = false,
    @SerialName("start_hour") val startHour: Int = 23,
    @SerialName("end_hour") val endHour: Int = 6,
    @SerialName("interval_mins") val intervalMins: Int = 90,
    @SerialName("max_run_mins") val maxRunMins: Int = 8,
    @SerialName("min_launch_volts") val minLaunchVolts: Float = 4.0f,
    @SerialName("silent_night_mode") val silentNightMode: Boolean = true,
    @SerialName("short_survey") val shortSurvey: Boolean? = null,
    @SerialName("short_require_tag") val shortRequireTag: Boolean? = null,
    @SerialName("last_run_ms") val lastRunMs: Long = 0,
    @SerialName("consecutive_dock_failures") val consecutiveDockFailures: Int = 0,
    @SerialName("completed_runs") val completedRuns: Int = 0,
) {
    val isPaused: Boolean get() = consecutiveDockFailures >= 2
    val supportsShortSurvey: Boolean get() = shortSurvey != null
    val isShortSurveyEnabled: Boolean get() = shortSurvey == true
    val supportsShortRequireTag: Boolean get() = shortRequireTag != null
    val isShortRequireTagEnabled: Boolean get() = shortRequireTag == true
}

@Serializable
data class DockStats(
    val attempts: Int = 0,
    val successes: Int = 0,
    @SerialName("last_stage") val lastStage: String = "",
    @SerialName("last_result") val lastResult: String = "",
    @SerialName("last_duration_ms") val lastDurationMs: Long = 0,
    @SerialName("active_run_scheduled") val activeRunScheduled: Boolean = false,
)

@Serializable
data class BatteryStatus(
    val volts: Float = 0f,
    val percent: Int? = null,
    val state: String = "healthy",
    @SerialName("est_runtime_mins") val estRuntimeMins: Int? = null,
    @SerialName("on_charger") val onCharger: Boolean = false,
    @SerialName("return_volts") val returnVolts: Float = 3.65f,
    val reading: String? = null,
    val warning: String? = null,
)

@Serializable
data class ChargeProgress(
    val phase: String = "",
    @SerialName("high_s") val highS: Long = 0L,
    @SerialName("high_required_s") val highRequiredS: Long = 0L,
    @SerialName("since_cutoff_s") val sinceCutoffS: Long? = null,
    @SerialName("settle_required_s") val settleRequiredS: Long = 0L,
    @SerialName("remaining_s") val remainingS: Long? = null,
    @SerialName("expires_before_interval") val expiresBeforeInterval: Boolean = false,
)

@Serializable
data class CallStatus(
    val state: String = "idle",
    val name: String? = null,
    val seconds: Long = 0L,
)

@Serializable
data class StatusResponse(
    val robot: RobotInfo = RobotInfo(),
    val mode: String = "idle",
    val pose: Pose2D = Pose2D(),
    val telemetry: TelemetryFrame = TelemetryFrame(),
    val battery: BatteryStatus? = null,
    @SerialName("charge_progress") val chargeProgress: ChargeProgress? = null,
    @SerialName("mapping_storage_issue") val mappingStorageIssue: String? = null,
    val call: CallStatus? = null,
    val vision: VisionOverlay = VisionOverlay(),
    @SerialName("flashlight_policy") val flashlightPolicy: String = "auto",
    @SerialName("quiet_enabled") val quietEnabled: Boolean = false,
    @SerialName("quiet_now") val quietNow: Boolean = false,
    @SerialName("map_revision") val mapRevision: Long = 0,
    val schedule: MappingSchedule = MappingSchedule(),
    @SerialName("dock_stats") val dockStats: DockStats = DockStats(),
    val logs: List<LogEntry> = emptyList(),
)

@Serializable
data class ModeCapability(
    val id: String,
    val label: String,
    val primary: Boolean = false,
)

@Serializable
data class EmotionCapability(
    val id: String,
    val label: String,
    val chirp: String = "ack",
)

@Serializable
data class PolicyCapability(
    val id: String,
    val label: String,
)

@Serializable
data class FeatureFlags(
    @SerialName("two_point_cliff_calib") val twoPointCliffCalib: Boolean = true,
    @SerialName("keepout_lines") val keepoutLines: Boolean = true,
    @SerialName("clear_hazards") val clearHazards: Boolean = true,
    @SerialName("quiet_hours") val quietHours: Boolean = true,
    @SerialName("scheduled_mapping") val scheduledMapping: Boolean = true,
    @SerialName("short_require_tag") val shortRequireTag: Boolean = false,
    @SerialName("dock_stats") val dockStats: Boolean = true,
    @SerialName("battery_gauge") val batteryGauge: Boolean = true,
    @SerialName("map_reset") val mapReset: Boolean = true,
    @SerialName("map_routes") val mapRoutes: Boolean = false,
    @SerialName("range_survey") val rangeSurvey: Boolean = false,
    val call: Boolean = false,
    val ask: Boolean = true,
    val say: Boolean = true,
)

@Serializable
data class CapabilitiesResponse(
    @SerialName("api_version") val apiVersion: Int = 1,
    val modes: List<ModeCapability> = defaultModes(),
    val emotions: List<EmotionCapability> = defaultEmotions(),
    @SerialName("flashlight_policies") val flashlightPolicies: List<PolicyCapability> = defaultPolicies(),
    val features: FeatureFlags = FeatureFlags(),
) {
    companion object {
        fun defaultModes() = listOf(
            ModeCapability("curious_roam", "Frontier Roam", primary = true),
            ModeCapability("scan_360", "Scan 360°"),
            ModeCapability("returning_home", "Return Home"),
            ModeCapability("visual_docking", "Visual Dock"),
            ModeCapability("idle", "Idle / Hold"),
            ModeCapability("quiet_sleep", "Sleep"),
        )

        fun defaultEmotions() = listOf(
            EmotionCapability("happy", "Happy", "happy"),
            EmotionCapability("curious", "Curious", "curious"),
            EmotionCapability("listening", "Listening", "listening"),
            EmotionCapability("thinking", "Thinking", "thinking"),
            EmotionCapability("alert", "Alert", "alert"),
            EmotionCapability("startled", "Startled", "startled"),
            EmotionCapability("sleepy", "Sleepy", "sleepy"),
            EmotionCapability("neutral", "Neutral", "ack"),
        )

        fun defaultPolicies() = listOf(
            PolicyCapability("auto", "Auto"),
            PolicyCapability("visor", "Visor"),
            PolicyCapability("full_white", "Full White"),
            PolicyCapability("off", "Off"),
        )
    }
}

@Serializable
data class AprilTagLandmark(
    val id: Int = 0,
    val room: String = "",
    @SerialName("x_mm") val xMm: Float = 0f,
    @SerialName("y_mm") val yMm: Float = 0f,
    @SerialName("yaw_rad") val yawRad: Float = 0f,
    @SerialName("last_seen_ms") val lastSeenMs: Long = 0,
    val observations: Int = 0,
)

@Serializable
data class RoomAnnotation(
    val name: String = "",
    @SerialName("x_mm") val xMm: Float = 0f,
    @SerialName("y_mm") val yMm: Float = 0f,
    val caption: String = "",
    @SerialName("updated_ms") val updatedMs: Long = 0,
)

@Serializable
data class RememberedObject(
    val name: String = "",
    val room: String? = null,
    @SerialName("x_mm") val xMm: Float = 0f,
    @SerialName("y_mm") val yMm: Float = 0f,
    val observations: Int = 0,
    @SerialName("last_seen_ms") val lastSeenMs: Long = 0,
)

@Serializable
data class HazardZone(
    val kind: String = "",
    @SerialName("x_mm") val xMm: Float = 0f,
    @SerialName("y_mm") val yMm: Float = 0f,
    @SerialName("radius_mm") val radiusMm: Float = 100f,
    val hits: Int = 0,
    @SerialName("last_seen_ms") val lastSeenMs: Long = 0,
)

@Serializable
data class KeepOutLine(
    val id: Int = 0,
    val label: String = "No-Go",
    @SerialName("x1_mm") val x1Mm: Float = 0f,
    @SerialName("y1_mm") val y1Mm: Float = 0f,
    @SerialName("x2_mm") val x2Mm: Float = 0f,
    @SerialName("y2_mm") val y2Mm: Float = 0f,
    @SerialName("margin_mm") val marginMm: Float = 150f,
    @SerialName("auto_learned") val autoLearned: Boolean = false,
)

@Serializable
data class KeyframeSummary(
    val id: Int = 0,
    @SerialName("x_mm") val xMm: Float = 0f,
    @SerialName("y_mm") val yMm: Float = 0f,
    @SerialName("yaw_rad") val yawRad: Float = 0f,
    val hits: Int = 0,
)

@Serializable
data class MapSummary(
    val epoch: Int? = null,
    @SerialName("width_cells") val widthCells: Int = 200,
    @SerialName("height_cells") val heightCells: Int = 200,
    @SerialName("cell_mm") val cellMm: Float = 40f,
    val pose: Pose2D = Pose2D(),
    @SerialName("charger_pose") val chargerPose: Pose2D = Pose2D(),
    @SerialName("explored_area_m2") val exploredAreaM2: Float = 0f,
    @SerialName("bounding_width_m") val boundingWidthM: Float = 0f,
    @SerialName("bounding_height_m") val boundingHeightM: Float = 0f,
    val landmarks: List<AprilTagLandmark> = emptyList(),
    val rooms: List<RoomAnnotation> = emptyList(),
    val objects: List<RememberedObject> = emptyList(),
    val hazards: List<HazardZone> = emptyList(),
    @SerialName("keepout_lines") val keepoutLines: List<KeepOutLine> = emptyList(),
    val keyframes: List<KeyframeSummary> = emptyList(),
    @SerialName("charger_templates") val chargerTemplates: Int = 0,
    @SerialName("active_frontier") val activeFrontier: JsonArray? = null,
    val cells: List<Int> = emptyList(),
) {
    fun activeFrontierPoint(): Pair<Float, Float>? {
        val arr = activeFrontier ?: return null
        if (arr.size < 2) return null
        val x = arr[0].toString().toFloatOrNull() ?: return null
        val y = arr[1].toString().toFloatOrNull() ?: return null
        return x to y
    }
}

@Serializable
data class AskResponse(
    val ok: Boolean = false,
    val reply: String? = null,
    val error: String? = null,
)

@Serializable
data class OkResponse(
    val ok: Boolean = false,
    val policy: String? = null,
    val mode: String? = null,
    @SerialName("quiet_enabled") val quietEnabled: Boolean? = null,
    @SerialName("quiet_now") val quietNow: Boolean? = null,
    val error: String? = null,
)

@Serializable
data class ScheduleResponse(
    val ok: Boolean = true,
    val schedule: MappingSchedule = MappingSchedule(),
    @SerialName("dock_stats") val dockStats: DockStats = DockStats(),
    val error: String? = null,
    @SerialName("mapping_storage_issue") val mappingStorageIssue: String? = null,
)

@Serializable
data class WorldPoint(
    @SerialName("x_mm") val xMm: Float = 0f,
    @SerialName("y_mm") val yMm: Float = 0f,
    @SerialName("break_before") val breakBefore: Boolean = false,
)

@Serializable
data class JournalCell(
    @SerialName("x_mm") val xMm: Float = 0f,
    @SerialName("y_mm") val yMm: Float = 0f,
    @SerialName("travel_mm") val travelMm: Float = 0f,
    val visits: Int = 0,
    val stuck: Int = 0,
)

@Serializable
data class JournalEvent(
    @SerialName("at_ms") val atMs: Long = 0L,
    @SerialName("x_mm") val xMm: Float? = null,
    @SerialName("y_mm") val yMm: Float? = null,
    val located: Boolean = true,
    val kind: String = "",
    val detail: String = "",
) {
    val hasCoordinates: Boolean get() = located && xMm != null && yMm != null
}

@Serializable
data class JournalStats(
    @SerialName("travel_mm") val travelMm: Float = 0f,
    @SerialName("unlocated_travel_mm") val unlocatedTravelMm: Float = 0f,
    @SerialName("unlocated_stuck") val unlocatedStuck: Int = 0,
    val stuck: Int = 0,
    @SerialName("dock_attempts") val dockAttempts: Int = 0,
    @SerialName("dock_successes") val dockSuccesses: Int = 0,
    @SerialName("dock_failures") val dockFailures: Int = 0,
    @SerialName("since_ms") val sinceMs: Long = 0L,
)

@Serializable
data class WalkthroughLandmark(
    val id: String = "",
    val label: String = "",
    @SerialName("at_s") val atS: Float = 0f,
    val x: Float = 0.5f,
    val y: Float = 0.5f,
    val kind: String = "place",
    @SerialName("x_mm") val xMm: Float? = null,
    @SerialName("y_mm") val yMm: Float? = null,
    val note: String? = null,
    val links: List<String> = emptyList(),
) {
    val isMapped: Boolean get() = xMm != null && yMm != null
    val isDock: Boolean
        get() = kind.equals("dock", ignoreCase = true) || id.equals("dock", ignoreCase = true)
    val isHazard: Boolean
        get() = kind.equals("hazard", ignoreCase = true)
}

@Serializable
data class SavedRoute(
    val id: Int = 0,
    val revision: Int = 1,
    val name: String = "",
    val points: List<WorldPoint> = emptyList(),
    @SerialName("return_home") val returnHome: Boolean = true,
)

@Serializable
data class ActiveRouteStatus(
    val id: Int = 0,
    val name: String = "",
    val index: Int = 0,
    val total: Int = 0,
    val phase: String = "",
    val path: List<WorldPoint> = emptyList(),
)

@Serializable
data class JournalLiveStatus(
    val connected: Boolean = false,
    val anchored: Boolean = false,
    @SerialName("age_ms") val ageMs: Long? = null,
    val quiet: Boolean = false,
    val mode: String = "",
    @SerialName("on_charger") val onCharger: Boolean = false,
    val blocked: String? = null,
)

@Serializable
data class JournalResponse(
    val version: Int = 1,
    val epoch: Int = 1,
    val window: String = "all",
    @SerialName("since_ms") val sinceMs: Long = 0L,
    @SerialName("now_ms") val nowMs: Long = 0L,
    @SerialName("cell_mm") val cellMm: Float = 80f,
    val cells: List<JournalCell> = emptyList(),
    val trail: List<WorldPoint> = emptyList(),
    val events: List<JournalEvent> = emptyList(),
    val stats: JournalStats = JournalStats(),
    val landmarks: List<WalkthroughLandmark> = emptyList(),
    val routes: List<SavedRoute> = emptyList(),
    val active: ActiveRouteStatus? = null,
    @SerialName("storage_error") val storageError: String? = null,
    val live: JournalLiveStatus? = null,
)

@Serializable
data class RouteSaveResponse(
    val ok: Boolean = false,
    val route: SavedRoute? = null,
    val error: String? = null,
)

@Serializable
data class RoutePreviewResponse(
    val ok: Boolean = false,
    val path: List<WorldPoint> = emptyList(),
    @SerialName("length_mm") val lengthMm: Float = 0f,
    val error: String? = null,
)

@Serializable
data class SurveyResidual(
    @SerialName("contact_ms") val contactMs: Long = 0L,
    @SerialName("dx_mm") val dxMm: Float? = null,
    @SerialName("dy_mm") val dyMm: Float? = null,
    @SerialName("dyaw_rad") val dyawRad: Float? = null,
)

@Serializable
data class SurveyStatusMark(
    @SerialName("at_ms") val atMs: Long = 0L,
    val reason: String = "",
    val residual: SurveyResidual? = null,
)

@Serializable
data class SurveyTripStatus(
    @SerialName("departed_ms") val departedMs: Long = 0L,
    @SerialName("sampling_end") val samplingEnd: SurveyStatusMark? = null,
    @SerialName("return_check") val returnCheck: SurveyStatusMark? = null,
)

@Serializable
data class SurveyView(
    @SerialName("at_ms") val atMs: Long = 0L,
    @SerialName("stamp_ms") val stampMs: Long = 0L,
    @SerialName("x_mm") val xMm: Float = 0f,
    @SerialName("y_mm") val yMm: Float = 0f,
    @SerialName("yaw_rad") val yawRad: Float = 0f,
    @SerialName("range_mm") val rangeMm: Int = 0,
    @SerialName("signal_rate_mcps") val signalRateMcps: Int = 0,
    @SerialName("spad_count") val spadCount: Int = 0,
    val ambient: Int = 0,
    @SerialName("sigma_mm") val sigmaMm: Int = 0,
    val samples: Int = 1,
    @SerialName("spread_mm") val spreadMm: Int = 0,
)

@Serializable
data class SurveyTrip(
    val id: Long = 0L,
    val views: List<SurveyView> = emptyList(),
    val status: SurveyTripStatus? = null,
)

@Serializable
data class SurveyData(
    val trips: List<SurveyTrip> = emptyList(),
)

@Serializable
data class SurveyResponse(
    val version: Int = 1,
    val epoch: Int = 1,
    val window: String = "all",
    @SerialName("since_ms") val sinceMs: Long = 0L,
    @SerialName("now_ms") val nowMs: Long = 0L,
    val survey: SurveyData = SurveyData(),
    @SerialName("storage_error") val storageError: String? = null,
)

@Serializable
data class CockpitWsEvent(
    val type: String = "",
    val entry: LogEntry? = null,
    val mode: String? = null,
    val policy: String? = null,
    @SerialName("quiet_enabled") val quietEnabled: Boolean? = null,
    @SerialName("quiet_now") val quietNow: Boolean? = null,
    val revision: Long? = null,
    val schedule: MappingSchedule? = null,
    @SerialName("dock_stats") val dockStats: DockStats? = null,
    val raw: JsonElement? = null,
)
