package io.github.esko997.vectorbrain.data

import io.github.esko997.vectorbrain.protocol.BatteryStatus
import java.util.Locale

enum class BatterySeverity {
    Danger,
    Warn,
    Charging,
    Healthy,
    Muted,
}

data class BatteryDisplay(
    val valueText: String,
    val badgeText: String,
    val headerPillText: String?,
    val fillFraction: Float,
    val severity: BatterySeverity,
    val hasWarning: Boolean = false,
)

object BatteryDisplayFormatter {
    fun format(battery: BatteryStatus?, fallbackVolts: Float): BatteryDisplay {
        if (battery == null) {
            return BatteryDisplay(
                valueText = "${fmtVolts(fallbackVolts)} V",
                badgeText = "--",
                headerPillText = null,
                fillFraction = 0f,
                severity = BatterySeverity.Muted,
                hasWarning = false,
            )
        }

        val warningInfo = warningPresentation(battery.warning)
        val reading = battery.reading?.trim()?.lowercase(Locale.US)?.takeIf { it.isNotEmpty() }

        // Legacy server support: payloads without reading or warning keep legacy SoC / ETA behavior.
        if (reading == null && warningInfo == null) {
            return formatLegacy(battery)
        }

        val voltsStr = fmtVolts(battery.volts)
        val hasVolts = battery.volts.isFinite() && battery.volts > 0f

        return when (reading) {
            "held" -> {
                val heldValue = if (hasVolts) "${voltsStr}V held" else "held"
                val header = when {
                    warningInfo != null && hasVolts -> "${warningInfo.label} · ${voltsStr}V"
                    warningInfo != null -> warningInfo.label
                    else -> heldValue
                }
                BatteryDisplay(
                    valueText = heldValue,
                    badgeText = warningInfo?.label ?: "HELD",
                    headerPillText = header,
                    fillFraction = 0f,
                    severity = warningInfo?.severity ?: BatterySeverity.Muted,
                    hasWarning = warningInfo != null,
                )
            }

            "full_float" -> {
                val pct = battery.percent?.coerceIn(0, 100)
                val value = when {
                    pct != null && hasVolts -> "$pct% (${voltsStr}V)"
                    hasVolts -> "FULL (${voltsStr}V)"
                    else -> "FULL"
                }
                val header = if (warningInfo != null) "${warningInfo.label} · FULL" else "FULL"
                BatteryDisplay(
                    valueText = value,
                    badgeText = warningInfo?.label ?: "FULL",
                    headerPillText = header,
                    fillFraction = if (warningInfo != null) 0f else 1f,
                    severity = warningInfo?.severity ?: BatterySeverity.Healthy,
                    hasWarning = warningInfo != null,
                )
            }

            "charging" -> {
                val pct = if (battery.onCharger) battery.percent?.coerceIn(0, 100) else null
                val value = when {
                    pct != null && hasVolts -> "$pct% (${voltsStr}V)"
                    pct != null -> "$pct%"
                    hasVolts -> "${voltsStr}V"
                    else -> "--"
                }
                val header = when {
                    warningInfo != null && pct != null -> "${warningInfo.label} · $pct%"
                    warningInfo != null -> "${warningInfo.label} · CHG"
                    pct != null -> "$pct% CHG"
                    hasVolts -> "${voltsStr}V CHG"
                    else -> "CHG"
                }
                BatteryDisplay(
                    valueText = value,
                    badgeText = warningInfo?.label ?: "CHG",
                    headerPillText = header,
                    fillFraction = if (pct != null) (pct / 100f).coerceIn(0f, 1f) else 0f,
                    severity = warningInfo?.severity ?: BatterySeverity.Charging,
                    hasWarning = warningInfo != null,
                )
            }

            "external" -> {
                val value = if (hasVolts) "${voltsStr}V" else "EXT"
                val header = when {
                    warningInfo != null && hasVolts -> "${warningInfo.label} · ${voltsStr}V"
                    warningInfo != null -> "${warningInfo.label} · EXT"
                    hasVolts -> "${voltsStr}V EXT"
                    else -> "EXT"
                }
                BatteryDisplay(
                    valueText = value,
                    badgeText = warningInfo?.label ?: "EXT",
                    headerPillText = header,
                    fillFraction = 0f,
                    severity = warningInfo?.severity ?: BatterySeverity.Muted,
                    hasWarning = warningInfo != null,
                )
            }

            "unknown" -> {
                val value = if (hasVolts) "${voltsStr}V" else "--"
                val header = when {
                    warningInfo != null && hasVolts -> "${warningInfo.label} · ${voltsStr}V"
                    warningInfo != null -> warningInfo.label
                    hasVolts -> "${voltsStr}V"
                    else -> null
                }
                BatteryDisplay(
                    valueText = value,
                    badgeText = warningInfo?.label ?: "--",
                    headerPillText = header,
                    fillFraction = 0f,
                    severity = warningInfo?.severity ?: BatterySeverity.Muted,
                    hasWarning = warningInfo != null,
                )
            }

            else -> {
                // Warning-only payload (reading absent or unrecognized): flag warning first, no guessed %/ETA/FULL.
                val value = when {
                    hasVolts && !battery.onCharger -> "${voltsStr}V held"
                    hasVolts -> "${voltsStr}V"
                    else -> "--"
                }
                val header = when {
                    warningInfo != null && hasVolts -> "${warningInfo.label} · ${voltsStr}V"
                    warningInfo != null -> warningInfo.label
                    hasVolts -> "${voltsStr}V"
                    else -> null
                }
                BatteryDisplay(
                    valueText = value,
                    badgeText = warningInfo?.label ?: "--",
                    headerPillText = header,
                    fillFraction = 0f,
                    severity = warningInfo?.severity ?: BatterySeverity.Muted,
                    hasWarning = warningInfo != null,
                )
            }
        }
    }

    private fun formatLegacy(battery: BatteryStatus): BatteryDisplay {
        val voltsStr = fmtVolts(battery.volts)
        val pct = battery.percent?.coerceIn(0, 100)
        val etaLabel = when {
            battery.onCharger -> if (battery.state == "full") "FULL" else "CHG"
            battery.estRuntimeMins != null -> "~${battery.estRuntimeMins}m"
            else -> "--"
        }
        val valueText = if (pct != null) {
            "$pct% (${voltsStr}V)"
        } else {
            "$voltsStr V"
        }
        val severity = when {
            battery.state == "critical" -> BatterySeverity.Danger
            battery.state == "low" -> BatterySeverity.Warn
            battery.onCharger -> BatterySeverity.Charging
            else -> BatterySeverity.Healthy
        }
        val suffix = when {
            battery.onCharger && battery.state == "full" -> " FULL"
            battery.onCharger -> " CHG"
            else -> ""
        }
        val headerPill = if (pct != null) {
            "$pct%$suffix"
        } else {
            "${voltsStr}V$suffix"
        }
        return BatteryDisplay(
            valueText = valueText,
            badgeText = etaLabel,
            headerPillText = headerPill,
            fillFraction = ((pct ?: 0) / 100f).coerceIn(0f, 1f),
            severity = severity,
            hasWarning = battery.state == "critical" || battery.state == "low",
        )
    }

    private data class WarningInfo(val label: String, val severity: BatterySeverity)

    private fun warningPresentation(warning: String?): WarningInfo? {
        val norm = warning?.trim()?.lowercase(Locale.US)?.takeIf { it.isNotEmpty() } ?: return null
        return when (norm) {
            "low" -> WarningInfo("LOW", BatterySeverity.Warn)
            "shutdown" -> WarningInfo("SHUTDOWN", BatterySeverity.Danger)
            "overheat" -> WarningInfo("OVERHEAT", BatterySeverity.Danger)
            "charger_overheat" -> WarningInfo("CHG HOT", BatterySeverity.Danger)
            "short" -> WarningInfo("SHORT", BatterySeverity.Danger)
            else -> WarningInfo(norm.uppercase(Locale.US), BatterySeverity.Danger)
        }
    }

    private fun fmtVolts(volts: Float): String =
        if (volts.isFinite()) String.format(Locale.US, "%.2f", volts) else "--"
}
