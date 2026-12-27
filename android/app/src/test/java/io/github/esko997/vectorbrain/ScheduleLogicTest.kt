package io.github.esko997.vectorbrain

import io.github.esko997.vectorbrain.data.RechargeTone
import io.github.esko997.vectorbrain.data.ScheduleLogic
import io.github.esko997.vectorbrain.protocol.BatteryStatus
import io.github.esko997.vectorbrain.protocol.CapabilitiesResponse
import io.github.esko997.vectorbrain.protocol.ChargeProgress
import io.github.esko997.vectorbrain.protocol.FeatureFlags
import io.github.esko997.vectorbrain.protocol.MappingSchedule
import io.github.esko997.vectorbrain.protocol.RobotInfo
import io.github.esko997.vectorbrain.protocol.ScheduleResponse
import io.github.esko997.vectorbrain.protocol.StatusResponse
import io.github.esko997.vectorbrain.protocol.TelemetryFrame
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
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
        assertTrue(summary.contains("Short survey"))
        assertFalse(summary.contains("44"))
        assertTrue(summary.contains("ACTIVE RUN"))
        assertTrue(summary.contains("runs: 3"))

        val toast = ScheduleLogic.formatSaveToast(supportedOn)
        assertTrue(toast.contains("short survey"))
        assertFalse(toast.contains("44"))
    }

    @Test
    fun nextToggleEnabledHandlesOffOnAndPaused() {
        assertTrue(ScheduleLogic.nextToggleEnabled(MappingSchedule(enabled = false, consecutiveDockFailures = 0)))
        assertFalse(ScheduleLogic.nextToggleEnabled(MappingSchedule(enabled = true, consecutiveDockFailures = 0)))
        assertTrue(ScheduleLogic.nextToggleEnabled(MappingSchedule(enabled = true, consecutiveDockFailures = 2)))
    }

    @Test
    fun shortRequireTagVisibilityAndIndependentPersistenceAndBackwardsCompat() {
        val oldCaps = CapabilitiesResponse(features = FeatureFlags(shortRequireTag = false))
        val newCaps = CapabilitiesResponse(features = FeatureFlags(shortRequireTag = true))
        val oldSched = MappingSchedule(shortSurvey = true, shortRequireTag = null)

        // Old server without capability or schedule field -> hidden and omitted (null) on save
        assertFalse(ScheduleLogic.shouldShowShortRequireTagOption(oldSched, oldCaps, shortSurveyDraft = true))
        assertNull(ScheduleLogic.shortRequireTagValueToSave(oldSched, oldCaps, draftChecked = true))

        // New server -> visible ONLY when shortSurveyDraft is checked, but persists independently
        val newSched = MappingSchedule(shortSurvey = true, shortRequireTag = true)
        assertTrue(ScheduleLogic.shouldShowShortRequireTagOption(newSched, newCaps, shortSurveyDraft = true))
        assertFalse(ScheduleLogic.shouldShowShortRequireTagOption(newSched, newCaps, shortSurveyDraft = false))
        assertEquals(true, ScheduleLogic.shortRequireTagValueToSave(newSched, newCaps, draftChecked = true))
        assertEquals(false, ScheduleLogic.shortRequireTagValueToSave(newSched, newCaps, draftChecked = false))

        // Summary & toast surface tag 0 requirement when short survey + require tag are both enabled
        val summary = ScheduleLogic.formatSummaryLine(newSched, activeRunScheduled = false)
        assertTrue(summary.contains("Short survey (tag 0 req)"))
        assertFalse(summary.contains("44"))
        val toast = ScheduleLogic.formatSaveToast(newSched)
        assertTrue(toast.contains("tag 0 req"))
        assertFalse(toast.contains("44"))

        // Labels, badges, and settings copy must never promise a fixed 44 cm rollout distance
        val allCopy = listOf(
            ScheduleLogic.SHORT_SURVEY_BADGE,
            ScheduleLogic.SHORT_SURVEY_OPTION_LABEL,
            ScheduleLogic.SHORT_SURVEY_OPTION_HINT,
            ScheduleLogic.SHORT_REQUIRE_TAG_LABEL,
            ScheduleLogic.SHORT_REQUIRE_TAG_HINT,
        )
        assertTrue(allCopy.none { it.contains("44") })
        val surveyHintLower = ScheduleLogic.SHORT_SURVEY_OPTION_HINT.lowercase()
        assertTrue(surveyHintLower.contains("clearing the base"))
        assertTrue(surveyHintLower.contains("varies"))
        val tagHintLower = ScheduleLogic.SHORT_REQUIRE_TAG_HINT.lowercase()
        assertTrue(tagHintLower.contains("tag id 0"))
        assertTrue(tagHintLower.contains("off power"))
        assertTrue(tagHintLower.contains("varies"))
    }

    @Test
    fun formatsRechargeEvidencePhasesFullFloatReasonAndExpiryWarning() {
        val base = StatusResponse(
            robot = RobotInfo(connected = true, esn = "deadbeef"),
            telemetry = TelemetryFrame(onCharger = true),
            battery = BatteryStatus(volts = 4.10f, reading = "charging", warning = null),
            schedule = MappingSchedule(enabled = true, shortSurvey = true),
        )

        // Charging phase
        val charging = ScheduleLogic.formatRechargeStatus(
            base.copy(chargeProgress = ChargeProgress(phase = "charging")),
        )
        assertNotNull(charging)
        assertTrue(charging!!.message.contains("Watching the recharge"))
        assertEquals(RechargeTone.Neutral, charging.tone)

        // High voltage phase
        val high = ScheduleLogic.formatRechargeStatus(
            base.copy(chargeProgress = ChargeProgress(phase = "high", highS = 120, highRequiredS = 285)),
        )
        assertTrue(high!!.message.contains("120 s of 285 s"))

        // Settling phase
        val settling = ScheduleLogic.formatRechargeStatus(
            base.copy(chargeProgress = ChargeProgress(phase = "settling", sinceCutoffS = 14, settleRequiredS = 30)),
        )
        assertTrue(settling!!.message.contains("14 of 30 s"))

        // Observed phase with expiry before interval warning
        val observedExpiring = ScheduleLogic.formatRechargeStatus(
            base.copy(
                chargeProgress = ChargeProgress(
                    phase = "observed",
                    remainingS = 1500,
                    expiresBeforeInterval = true,
                ),
            ),
        )
        assertTrue(observedExpiring!!.message.contains("1500 s"))
        assertTrue(observedExpiring.message.contains("expires before the next scheduled interval"))
        assertEquals(RechargeTone.Warn, observedExpiring.tone)

        // Full float without charge_progress explains waiting for measured charge
        val fullFloat = ScheduleLogic.formatRechargeStatus(
            base.copy(
                battery = BatteryStatus(volts = 3.57f, reading = "full_float", warning = null),
                chargeProgress = null,
            ),
        )
        assertTrue(fullFloat!!.message.contains("Dock power alone cannot start a survey"))
        assertEquals(RechargeTone.Warn, fullFloat.tone)

        // Suppressed when disconnected, off charger, disabled schedule, non-short survey, or battery warning
        assertNull(ScheduleLogic.formatRechargeStatus(base.copy(robot = RobotInfo(connected = false), chargeProgress = ChargeProgress(phase = "charging"))))
        assertNull(ScheduleLogic.formatRechargeStatus(base.copy(telemetry = TelemetryFrame(onCharger = false), chargeProgress = ChargeProgress(phase = "charging"))))
        assertNull(ScheduleLogic.formatRechargeStatus(base.copy(schedule = MappingSchedule(enabled = false, shortSurvey = true), chargeProgress = ChargeProgress(phase = "charging"))))
        assertNull(ScheduleLogic.formatRechargeStatus(base.copy(battery = BatteryStatus(volts = 4.0f, warning = "overheat"), chargeProgress = ChargeProgress(phase = "charging"))))
    }

    @Test
    fun handlesFailedScheduleWriteRefreshesEnabledAndClearsStorageIssueOnRecovery() {
        val issueMsg = "Schedule save failed. Automatic departures are off for now. Save again after fixing storage."
        val failedResp = ScheduleResponse(
            ok = false,
            schedule = MappingSchedule(enabled = false, startHour = 23, endHour = 6, intervalMins = 90),
            error = issueMsg,
            mappingStorageIssue = issueMsg,
        )

        // Failed POST /api/schedule must NEVER claim success
        val saveToast = ScheduleLogic.formatSaveScheduleToast(failedResp)
        assertFalse(saveToast.lowercase().contains("schedule saved"))
        assertEquals(issueMsg, saveToast)

        val toggleToast = ScheduleLogic.formatToggleToast(failedResp)
        assertFalse(toggleToast.lowercase().contains("auto map enabled"))
        assertFalse(toggleToast.lowercase().contains("auto map disabled"))
        assertEquals(issueMsg, toggleToast)

        // Applying failed response refreshes real enabled=false and surfaces mapping_storage_issue
        val before = StatusResponse(
            schedule = MappingSchedule(enabled = true, startHour = 23, endHour = 6, intervalMins = 90),
            mappingStorageIssue = null,
        )
        val afterFail = ScheduleLogic.applyScheduleResponse(before, failedResp)
        assertFalse(afterFail.schedule.enabled)
        assertEquals(issueMsg, afterFail.mappingStorageIssue)

        // Applying recovered response (ok=true, mapping_storage_issue=null) clears the warning and reports success
        val recoveredResp = ScheduleResponse(
            ok = true,
            schedule = MappingSchedule(enabled = true, startHour = 23, endHour = 6, intervalMins = 90),
            error = null,
            mappingStorageIssue = null,
        )
        val afterRecover = ScheduleLogic.applyScheduleResponse(afterFail, recoveredResp)
        assertTrue(afterRecover.schedule.enabled)
        assertNull(afterRecover.mappingStorageIssue)
        assertTrue(ScheduleLogic.formatSaveScheduleToast(recoveredResp).startsWith("Schedule saved"))
        assertEquals("Auto Map enabled", ScheduleLogic.formatToggleToast(recoveredResp))
    }
}
