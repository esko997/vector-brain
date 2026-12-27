package io.github.esko997.vectorbrain.data

import io.github.esko997.vectorbrain.protocol.MappingSchedule
import java.util.Locale

object ScheduleLogic {
    /**
     * Only show the short survey option when the server explicitly advertises the
     * `short_survey` boolean field on its schedule payload.
     */
    fun shouldShowShortSurveyOption(schedule: MappingSchedule): Boolean =
        schedule.supportsShortSurvey

    /**
     * Returns the boolean value to send for `short_survey` when saving schedule settings,
     * or `null` (omitted from JSON) for older servers that do not support `short_survey`.
     */
    fun shortSurveyValueToSave(schedule: MappingSchedule, draftChecked: Boolean): Boolean? =
        if (schedule.supportsShortSurvey) draftChecked else null

    fun nextToggleEnabled(schedule: MappingSchedule): Boolean =
        if (schedule.isPaused) true else !schedule.enabled

    fun formatSummaryLine(schedule: MappingSchedule, activeRunScheduled: Boolean): String {
        val start = String.format(Locale.US, "%02d", schedule.startHour)
        val end = String.format(Locale.US, "%02d", schedule.endHour)
        val silentTag = if (schedule.silentNightMode) "Silent" else "Audible"
        val surveyTag = if (schedule.isShortSurveyEnabled) " · Short survey (~44cm)" else ""
        val activeTag = if (activeRunScheduled) " · ACTIVE RUN" else ""
        return "$start:00–$end:00 · every ${schedule.intervalMins}m · max ${schedule.maxRunMins}m · $silentTag$surveyTag · runs: ${schedule.completedRuns}$activeTag"
    }

    fun formatSaveToast(schedule: MappingSchedule): String {
        val start = String.format(Locale.US, "%02d", schedule.startHour)
        val end = String.format(Locale.US, "%02d", schedule.endHour)
        val surveySuffix = if (schedule.isShortSurveyEnabled) ", short survey" else ""
        return "Schedule saved ($start:00–$end:00, every ${schedule.intervalMins}m$surveySuffix)"
    }
}
