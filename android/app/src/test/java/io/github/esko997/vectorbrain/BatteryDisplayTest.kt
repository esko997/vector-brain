package io.github.esko997.vectorbrain

import io.github.esko997.vectorbrain.data.BatteryDisplayFormatter
import io.github.esko997.vectorbrain.data.BatterySeverity
import io.github.esko997.vectorbrain.protocol.BatteryStatus
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class BatteryDisplayTest {
    @Test
    fun heldOffDockSuppressesPercentAndEtaAndShowsHeldVoltage() {
        val d = BatteryDisplayFormatter.format(
            BatteryStatus(
                volts = 4.069f,
                percent = 88,
                state = "healthy",
                estRuntimeMins = 35,
                onCharger = false,
                reading = "held",
                warning = null,
            ),
            fallbackVolts = 4.069f,
        )
        assertEquals("4.07V held", d.valueText)
        assertEquals("HELD", d.badgeText)
        assertEquals("4.07V held", d.headerPillText)
        assertFalse(d.valueText.contains("%"))
        assertFalse(d.badgeText.contains("m"))
        assertEquals(0f, d.fillFraction, 1e-5f)
        assertEquals(BatterySeverity.Muted, d.severity)
        assertFalse(d.hasWarning)
    }

    @Test
    fun warningsFlagFirstEvenWhenHeldVoltageIsHigh() {
        val cases = listOf(
            "low" to ("LOW" to BatterySeverity.Warn),
            "shutdown" to ("SHUTDOWN" to BatterySeverity.Danger),
            "overheat" to ("OVERHEAT" to BatterySeverity.Danger),
            "charger_overheat" to ("CHG HOT" to BatterySeverity.Danger),
            "short" to ("SHORT" to BatterySeverity.Danger),
        )
        for ((warn, expected) in cases) {
            val d = BatteryDisplayFormatter.format(
                BatteryStatus(
                    volts = 4.07f,
                    percent = 90,
                    state = "healthy",
                    estRuntimeMins = 36,
                    onCharger = false,
                    reading = "held",
                    warning = warn,
                ),
                fallbackVolts = 4.07f,
            )
            assertEquals("4.07V held", d.valueText)
            assertEquals(expected.first, d.badgeText)
            assertEquals("${expected.first} · 4.07V", d.headerPillText)
            assertEquals(expected.second, d.severity)
            assertEquals(0f, d.fillFraction, 1e-5f)
            assertTrue(d.hasWarning)
        }
    }

    @Test
    fun fullIsShownOnlyOnFullFloatNotChargingOrExternal() {
        val fullFloat = BatteryDisplayFormatter.format(
            BatteryStatus(
                volts = 3.57f,
                percent = 100,
                state = "full",
                onCharger = true,
                reading = "full_float",
                warning = null,
            ),
            fallbackVolts = 3.57f,
        )
        assertEquals("FULL", fullFloat.badgeText)
        assertEquals("FULL", fullFloat.headerPillText)
        assertEquals("100% (3.57V)", fullFloat.valueText)
        assertEquals(1f, fullFloat.fillFraction, 1e-5f)
        assertEquals(BatterySeverity.Healthy, fullFloat.severity)

        // Actively charging at 100% / state="full" must still show CHG, not FULL
        val chargingAt100 = BatteryDisplayFormatter.format(
            BatteryStatus(
                volts = 4.21f,
                percent = 100,
                state = "full",
                onCharger = true,
                reading = "charging",
                warning = null,
            ),
            fallbackVolts = 4.21f,
        )
        assertEquals("CHG", chargingAt100.badgeText)
        assertEquals("100% CHG", chargingAt100.headerPillText)
        assertEquals("100% (4.21V)", chargingAt100.valueText)
        assertEquals(1f, chargingAt100.fillFraction, 1e-5f)
        assertEquals(BatterySeverity.Charging, chargingAt100.severity)

        // Warning still overrides FULL even on full_float
        val fullWithWarning = BatteryDisplayFormatter.format(
            BatteryStatus(
                volts = 3.57f,
                percent = 100,
                state = "full",
                onCharger = true,
                reading = "full_float",
                warning = "overheat",
            ),
            fallbackVolts = 3.57f,
        )
        assertEquals("OVERHEAT", fullWithWarning.badgeText)
        assertEquals("OVERHEAT · FULL", fullWithWarning.headerPillText)
        assertEquals(BatterySeverity.Danger, fullWithWarning.severity)
        assertTrue(fullWithWarning.hasWarning)
    }

    @Test
    fun externalAndUnknownSuppressPercentAndEta() {
        val ext = BatteryDisplayFormatter.format(
            BatteryStatus(
                volts = 3.60f,
                percent = 80,
                state = "full",
                estRuntimeMins = 32,
                onCharger = true,
                reading = "external",
                warning = null,
            ),
            fallbackVolts = 3.60f,
        )
        assertEquals("3.60V", ext.valueText)
        assertEquals("EXT", ext.badgeText)
        assertEquals("3.60V EXT", ext.headerPillText)
        assertEquals(0f, ext.fillFraction, 1e-5f)
        assertEquals(BatterySeverity.Muted, ext.severity)

        val extHot = BatteryDisplayFormatter.format(
            BatteryStatus(
                volts = 3.60f,
                onCharger = true,
                reading = "external",
                warning = "charger_overheat",
            ),
            fallbackVolts = 3.60f,
        )
        assertEquals("CHG HOT", extHot.badgeText)
        assertEquals("CHG HOT · 3.60V", extHot.headerPillText)
        assertEquals(BatterySeverity.Danger, extHot.severity)

        val unk = BatteryDisplayFormatter.format(
            BatteryStatus(
                volts = 0f,
                percent = 50,
                estRuntimeMins = 20,
                onCharger = false,
                reading = "unknown",
                warning = null,
            ),
            fallbackVolts = 0f,
        )
        assertEquals("--", unk.valueText)
        assertEquals("--", unk.badgeText)
        assertNull(unk.headerPillText)
        assertEquals(0f, unk.fillFraction, 1e-5f)
    }

    @Test
    fun legacyPayloadsWithoutReadingOrWarningKeepLegacyDisplay() {
        val legacyOffDock = BatteryDisplayFormatter.format(
            BatteryStatus(
                volts = 3.85f,
                percent = 65,
                state = "healthy",
                estRuntimeMins = 26,
                onCharger = false,
            ),
            fallbackVolts = 3.85f,
        )
        assertEquals("65% (3.85V)", legacyOffDock.valueText)
        assertEquals("~26m", legacyOffDock.badgeText)
        assertEquals("65%", legacyOffDock.headerPillText)
        assertEquals(0.65f, legacyOffDock.fillFraction, 1e-5f)
        assertEquals(BatterySeverity.Healthy, legacyOffDock.severity)

        val legacyCharging = BatteryDisplayFormatter.format(
            BatteryStatus(
                volts = 3.89f,
                percent = 50,
                state = "charging",
                estRuntimeMins = 20,
                onCharger = true,
            ),
            fallbackVolts = 3.89f,
        )
        assertEquals("50% (3.89V)", legacyCharging.valueText)
        assertEquals("CHG", legacyCharging.badgeText)
        assertEquals("50% CHG", legacyCharging.headerPillText)
        assertEquals(BatterySeverity.Charging, legacyCharging.severity)

        val legacyFull = BatteryDisplayFormatter.format(
            BatteryStatus(
                volts = 4.20f,
                percent = 100,
                state = "full",
                estRuntimeMins = 40,
                onCharger = true,
            ),
            fallbackVolts = 4.20f,
        )
        assertEquals("FULL", legacyFull.badgeText)
        assertEquals("100% FULL", legacyFull.headerPillText)

        val noBatteryObj = BatteryDisplayFormatter.format(null, fallbackVolts = 3.72f)
        assertEquals("3.72 V", noBatteryObj.valueText)
        assertEquals("--", noBatteryObj.badgeText)
        assertNull(noBatteryObj.headerPillText)
    }
}
