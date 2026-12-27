package io.github.esko997.vectorbrain

import io.github.esko997.vectorbrain.data.ScheduleLogic
import io.github.esko997.vectorbrain.protocol.MappingSchedule
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class ScheduleLogicTest {
    @Test
    fun hidesShortSurveyOnUnsupportedServersAndOmitsOnSave() {
        val legacySchedule = MappingSchedule(
            enabled = false,
            startHour = 23,
            endHour = 6,
            intervalMins = 90,
            maxRunMins = 8,
            silentNightMode = true,
            shortSurvey = null,
        )
        assertFalse(legacySchedule.supportsShortSurvey)
        assertFalse(legacySchedule.isShortSurveyEnabled)
        assertFalse(ScheduleLogic.shouldShowShortSurveyOption(legacySchedule))
        assertNull(ScheduleLogic.shortSurveyValueToSave(legacySchedule, draftChecked = true))
        assertNull(ScheduleLogic.shortSurveyValueToSave(legacySchedule, draftChecked = false))

        val summary = ScheduleLogic.formatSummaryLine(legacySchedule, activeRunScheduled = false)
        assertFalse(summary.lowercase().contains("short survey"))
        val toast = ScheduleLogic.formatSaveToast(legacySchedule)
        assertFalse(toast.lowercase().contains("short survey"))
    }

    @Test
    fun showsShortSurveyOnSupportedServersAndHighlightsWhenEnabled() {
        val supportedOff = MappingSchedule(
            enabled = false,
            startHour = 23,
            endHour = 6,
            intervalMins = 90,
            maxRunMins = 8,
            silentNightMode = true,
            shortSurvey = false,
            completedRuns = 3,
        )
        assertTrue(supportedOff.supportsShortSurvey)
        assertFalse(supportedOff.isShortSurveyEnabled)
        assertTrue(ScheduleLogic.shouldShowShortSurveyOption(supportedOff))
        assertEquals(true, ScheduleLogic.shortSurveyValueToSave(supportedOff, draftChecked = true))
        assertEquals(false, ScheduleLogic.shortSurveyValueToSave(supportedOff, draftChecked = false))
        assertFalse(ScheduleLogic.formatSummaryLine(supportedOff, activeRunScheduled = false).lowercase().contains("short survey"))

        val supportedOn = supportedOff.copy(shortSurvey = true)
        assertTrue(supportedOn.supportsShortSurvey)
        assertTrue(supportedOn.isShortSurveyEnabled)
        val summary = ScheduleLogic.formatSummaryLine(supportedOn, activeRunScheduled = true)
        assertTrue(summary.contains("Short survey (~44cm)"))
        assertTrue(summary.contains("ACTIVE RUN"))
        assertTrue(summary.contains("runs: 3"))

        val toast = ScheduleLogic.formatSaveToast(supportedOn)
        assertTrue(toast.contains("short survey"))
    }

    @Test
    fun nextToggleEnabledHandlesOffOnAndPaused() {
        assertTrue(ScheduleLogic.nextToggleEnabled(MappingSchedule(enabled = false, consecutiveDockFailures = 0)))
        assertFalse(ScheduleLogic.nextToggleEnabled(MappingSchedule(enabled = true, consecutiveDockFailures = 0)))
        assertTrue(ScheduleLogic.nextToggleEnabled(MappingSchedule(enabled = true, consecutiveDockFailures = 2)))
    }
}
