package io.github.esko997.vectorbrain.data

import io.github.esko997.vectorbrain.protocol.CapabilitiesResponse
import io.github.esko997.vectorbrain.protocol.MappingSchedule
import io.github.esko997.vectorbrain.protocol.ScheduleResponse
import io.github.esko997.vectorbrain.protocol.StatusResponse
import java.util.Locale

enum class RechargeTone {
    Neutral,
    Ok,
    Warn,
}

data class RechargeDisplay(
    val message: String,
    val tone: RechargeTone,
)

object ScheduleLogic {
    const val SHORT_SURVEY_BADGE = "Short Survey"
    const val SHORT_SURVEY_OPTION_LABEL = "Short survey · return after rollout"
    const val SHORT_SURVEY_OPTION_HINT =
        "Returns after clearing the base instead of roaming. Rollout distance varies by brain version and tag setting; docking maneuvers may take more space. Saving preserves Auto Map on/off."
    const val SHORT_REQUIRE_TAG_LABEL = "Require charger tag 0"
    const val SHORT_REQUIRE_TAG_HINT =
        "Short surveys only. Tag ID 0 must be mounted above the charger; rollout distance varies by brain version. If a scan misses the tag, Vector can stop off power. Changes apply at the next launch."

    /**
     * Only show the short survey option when the server explicitly advertises the
     * `short_survey` boolean field on its schedule payload.
     */
    fun shouldShowShortSurveyOption(schedule: MappingSchedule): Boolean =
        schedule.supportsShortSurvey

    /**
     * Only show the optional `short_require_tag` control when Short survey is checked
     * and the server supports `short_require_tag` (via capability or schedule field).
     */
    fun supportsShortRequireTag(
        schedule: MappingSchedule,
        capabilities: CapabilitiesResponse,
    ): Boolean = capabilities.features.shortRequireTag || schedule.supportsShortRequireTag

    fun shouldShowShortRequireTagOption(
        schedule: MappingSchedule,
        capabilities: CapabilitiesResponse,
        shortSurveyDraft: Boolean,
    ): Boolean = shortSurveyDraft && supportsShortRequireTag(schedule, capabilities)

    /**
     * Returns the boolean value to send for `short_survey` when saving schedule settings,
     * or `null` (omitted from JSON) for older servers that do not support `short_survey`.
     */
    fun shortSurveyValueToSave(schedule: MappingSchedule, draftChecked: Boolean): Boolean? =
        if (schedule.supportsShortSurvey) draftChecked else null

    /**
     * Returns the boolean value to send for `short_require_tag` independently of `short_survey`,
     * or `null` (omitted from JSON) for older servers that do not support `short_require_tag`.
     */
    fun shortRequireTagValueToSave(
        schedule: MappingSchedule,
        capabilities: CapabilitiesResponse,
        draftChecked: Boolean,
    ): Boolean? = if (supportsShortRequireTag(schedule, capabilities)) draftChecked else null

    fun nextToggleEnabled(schedule: MappingSchedule): Boolean =
        if (schedule.isPaused) true else !schedule.enabled

    fun formatSummaryLine(schedule: MappingSchedule, activeRunScheduled: Boolean): String {
        val start = String.format(Locale.US, "%02d", schedule.startHour)
        val end = String.format(Locale.US, "%02d", schedule.endHour)
        val silentTag = if (schedule.silentNightMode) "Silent" else "Audible"
        val surveyTag = when {
            schedule.isShortSurveyEnabled && schedule.isShortRequireTagEnabled -> " · Short survey (tag 0 req)"
            schedule.isShortSurveyEnabled -> " · Short survey"
            else -> ""
        }
        val activeTag = if (activeRunScheduled) " · ACTIVE RUN" else ""
        return "$start:00–$end:00 · every ${schedule.intervalMins}m · max ${schedule.maxRunMins}m · $silentTag$surveyTag · runs: ${schedule.completedRuns}$activeTag"
    }

    fun formatSaveToast(schedule: MappingSchedule): String {
        val start = String.format(Locale.US, "%02d", schedule.startHour)
        val end = String.format(Locale.US, "%02d", schedule.endHour)
        val surveySuffix = when {
            schedule.isShortSurveyEnabled && schedule.isShortRequireTagEnabled -> ", short survey + tag 0 req"
            schedule.isShortSurveyEnabled -> ", short survey"
            else -> ""
        }
        return "Schedule saved ($start:00–$end:00, every ${schedule.intervalMins}m$surveySuffix)"
    }

    fun normalizeStorageIssue(issue: String?): String? =
        issue?.trim()?.takeIf { it.isNotEmpty() }

    fun formatToggleToast(response: ScheduleResponse): String = if (response.ok) {
        if (response.schedule.enabled) "Auto Map enabled" else "Auto Map disabled"
    } else {
        normalizeStorageIssue(response.error)
            ?: normalizeStorageIssue(response.mappingStorageIssue)
            ?: "Failed to save Auto Map setting"
    }

    fun formatSaveScheduleToast(response: ScheduleResponse): String = if (response.ok) {
        formatSaveToast(response.schedule)
    } else {
        normalizeStorageIssue(response.error)
            ?: normalizeStorageIssue(response.mappingStorageIssue)
            ?: "Failed to save schedule"
    }

    /**
     * Applies a `/api/schedule` response to the current StatusResponse, always refreshing
     * the real server schedule (including `enabled = false` after a failed write), dock stats,
     * and `mapping_storage_issue` (clearing it when the server reports null/recovered).
     */
    fun applyScheduleResponse(
        current: StatusResponse,
        response: ScheduleResponse,
    ): StatusResponse = current.copy(
        schedule = response.schedule,
        dockStats = response.dockStats,
        mappingStorageIssue = normalizeStorageIssue(response.mappingStorageIssue),
    )

    /**
     * Formats read-only recharge evidence or waiting reason for an enabled Short survey
     * while on the charger with no battery warnings, matching cockpit.html & docs/battery-status.md.
     */
    fun formatRechargeStatus(status: StatusResponse): RechargeDisplay? {
        if (!status.robot.connected) return null
        if (!status.schedule.enabled || !status.schedule.isShortSurveyEnabled) return null
        if (!status.battery?.warning.isNullOrBlank()) return null
        if (!status.telemetry.onCharger) return null

        val p = status.chargeProgress
        var tone = RechargeTone.Neutral
        var message = when (p?.phase?.lowercase(Locale.US)) {
            "high" -> "High charge voltage for ${p.highS} s of ${p.highRequiredS} s required before cutoff."
            "charging" -> "Watching the recharge after this survey."
            "settling" -> "Charge cutoff observed. Checking stable power for ${p.sinceCutoffS ?: 0} of ${p.settleRequiredS} s."
            "observed" -> {
                tone = RechargeTone.Ok
                "Recharge verified. Evidence expires in ${p.remainingS ?: 0} s. Schedule and safety checks still apply."
            }
            else -> if (status.battery?.reading == "full_float") {
                tone = RechargeTone.Warn
                "Waiting for measured charge. Dock power alone cannot start a survey."
            } else {
                ""
            }
        }
        if (message.isEmpty()) return null
        if (p?.expiresBeforeInterval == true) {
            tone = RechargeTone.Warn
            message += " This evidence expires before the next scheduled interval."
        }
        return RechargeDisplay(message = message, tone = tone)
    }
}
