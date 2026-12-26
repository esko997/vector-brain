package io.github.esko997.vectorbrain.ui.components

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.esko997.vectorbrain.protocol.BatteryStatus
import io.github.esko997.vectorbrain.protocol.CapabilitiesResponse
import io.github.esko997.vectorbrain.protocol.StatusResponse
import io.github.esko997.vectorbrain.ui.theme.CockpitColors

@OptIn(ExperimentalLayoutApi::class)
@Composable
fun TelemetryCard(
    status: StatusResponse,
    capabilities: CapabilitiesResponse,
    onCalibrateCliffs: (stage: String) -> Unit,
    onSelectFlashlight: (policy: String) -> Unit,
    onToggleQuiet: () -> Unit,
    modifier: Modifier = Modifier,
) {
    val t = status.telemetry
    val tripOk = t.safetyTrip == "none"

    Surface(
        modifier = modifier.fillMaxWidth(),
        shape = RoundedCornerShape(12.dp),
        color = CockpitColors.Panel,
        border = BorderStroke(1.dp, CockpitColors.Border),
    ) {
        Column(
            modifier = Modifier.padding(10.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    text = "LIVE TELEMETRY",
                    fontSize = 11.sp,
                    fontWeight = FontWeight.SemiBold,
                    letterSpacing = 0.8.sp,
                    color = CockpitColors.Muted,
                )
                StatusPill(
                    text = t.safetyTrip,
                    tone = if (tripOk) PillTone.Ok else PillTone.Warn,
                )
            }

            // 2 rows x 3 stats matching cockpit.html
            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                BatteryStatTile(
                    battery = status.battery,
                    fallbackVolts = t.batteryVolts,
                    modifier = Modifier.weight(1f),
                )
                StatTile(
                    "Charger",
                    if (t.onCharger) "CHG ${"%.1f".format(t.chargerVolts)}V" else "Off dock",
                    Modifier.weight(1f),
                    highlight = t.onCharger,
                )
                StatTile("Temp", "${t.bodyTempC} °C", Modifier.weight(1f))
            }
            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                StatTile("ToF Prox", "${t.prox.rawRangeMm} mm", Modifier.weight(1f))
                StatTile("Cam Light", "${t.camLuma.toInt()} (${t.flashlight})", Modifier.weight(1f))
                StatTile(
                    "Pose (m)",
                    "${"%.2f".format(status.pose.xMm / 1000f)}, ${"%.2f".format(status.pose.yMm / 1000f)}",
                    Modifier.weight(1f),
                )
            }

            // IR Cliff Sensors
            Text(
                text = "IR CLIFF SENSORS [FL, FR, BL, BR]",
                fontSize = 11.sp,
                fontWeight = FontWeight.SemiBold,
                letterSpacing = 0.8.sp,
                color = CockpitColors.Muted,
            )
            val labels = listOf("FL", "FR", "BL", "BR")
            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                for (i in 0 until 4) {
                    val value = t.cliffs.getOrElse(i) { 0 }
                    val tripped = (t.cliffMask and (1 shl i)) != 0
                    val gray = (t.cliffGrayMask and (1 shl i)) != 0
                    CliffBar(
                        label = labels[i],
                        value = value,
                        tripped = tripped,
                        grayZone = gray,
                        modifier = Modifier.weight(1f),
                    )
                }
            }

            // Two-point cliff calibration
            Text(
                text = "DARK-FLOOR CLIFF CALIBRATION",
                fontSize = 11.sp,
                fontWeight = FontWeight.SemiBold,
                letterSpacing = 0.8.sp,
                color = CockpitColors.Muted,
            )
            FlowRow(
                horizontalArrangement = Arrangement.spacedBy(6.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                CockpitActionButton(
                    text = "1. Calib Air",
                    onClick = { onCalibrateCliffs("air") },
                )
                CockpitActionButton(
                    text = "2. Calib Dark Floor",
                    primary = true,
                    onClick = { onCalibrateCliffs("dark_floor") },
                )
                CockpitActionButton(
                    text = if (status.quietEnabled) "Quiet: ON" else "Quiet: OFF",
                    active = status.quietEnabled,
                    onClick = onToggleQuiet,
                )
            }

            // Flashlight Policy
            Text(
                text = "FLASHLIGHT POLICY",
                fontSize = 11.sp,
                fontWeight = FontWeight.SemiBold,
                letterSpacing = 0.8.sp,
                color = CockpitColors.Muted,
            )
            FlowRow(
                horizontalArrangement = Arrangement.spacedBy(6.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                for (pol in capabilities.flashlightPolicies) {
                    CockpitActionButton(
                        text = pol.label,
                        active = status.flashlightPolicy == pol.id,
                        onClick = { onSelectFlashlight(pol.id) },
                    )
                }
            }
        }
    }
}

@Composable
private fun BatteryStatTile(
    battery: BatteryStatus?,
    fallbackVolts: Float,
    modifier: Modifier = Modifier,
) {
    val etaLabel = when {
        battery == null -> "--"
        battery.onCharger -> if (battery.state == "full") "FULL" else "CHG"
        else -> "~${battery.estRuntimeMins}m"
    }
    val valueText = if (battery != null) {
        "${battery.percent}% (${"%.2f".format(battery.volts)}V)"
    } else {
        "${"%.2f".format(fallbackVolts)} V"
    }
    val barColor = when {
        battery == null -> CockpitColors.Accent
        battery.state == "critical" -> CockpitColors.Danger
        battery.state == "low" -> CockpitColors.Warn
        battery.onCharger -> CockpitColors.Blue
        else -> CockpitColors.Accent
    }
    val fillFraction = ((battery?.percent ?: 0) / 100f).coerceIn(0f, 1f)

    Surface(
        modifier = modifier,
        shape = RoundedCornerShape(7.dp),
        color = CockpitColors.PanelInner,
        border = BorderStroke(
            1.dp,
            if (battery?.state == "critical") CockpitColors.DangerBorder else CockpitColors.BorderSubtle,
        ),
    ) {
        Column(modifier = Modifier.padding(horizontal = 8.dp, vertical = 6.dp)) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(text = "Battery", fontSize = 10.sp, color = CockpitColors.Muted)
                Text(
                    text = etaLabel,
                    fontSize = 10.sp,
                    fontFamily = FontFamily.Monospace,
                    fontWeight = FontWeight.Medium,
                    color = barColor,
                )
            }
            Text(
                text = valueText,
                fontSize = 12.sp,
                fontWeight = FontWeight.SemiBold,
                fontFamily = FontFamily.Monospace,
                color = CockpitColors.Text,
                maxLines = 1,
            )
            Box(
                modifier = Modifier
                    .padding(top = 4.dp)
                    .fillMaxWidth()
                    .height(6.dp)
                    .clip(RoundedCornerShape(3.dp))
                    .background(CockpitColors.BorderSubtle),
            ) {
                if (fillFraction > 0f) {
                    Box(
                        modifier = Modifier
                            .fillMaxWidth(fillFraction)
                            .height(6.dp)
                            .clip(RoundedCornerShape(3.dp))
                            .background(barColor),
                    )
                }
            }
        }
    }
}

@Composable
private fun StatTile(
    label: String,
    value: String,
    modifier: Modifier = Modifier,
    highlight: Boolean = false,
) {
    Surface(
        modifier = modifier,
        shape = RoundedCornerShape(7.dp),
        color = CockpitColors.PanelInner,
        border = BorderStroke(1.dp, CockpitColors.BorderSubtle),
    ) {
        Column(modifier = Modifier.padding(horizontal = 8.dp, vertical = 6.dp)) {
            Text(text = label, fontSize = 10.sp, color = CockpitColors.Muted)
            Text(
                text = value,
                fontSize = 13.sp,
                fontWeight = FontWeight.SemiBold,
                fontFamily = FontFamily.Monospace,
                color = if (highlight) CockpitColors.Accent else CockpitColors.Text,
                maxLines = 1,
            )
        }
    }
}

@Composable
private fun CliffBar(
    label: String,
    value: Int,
    tripped: Boolean,
    grayZone: Boolean,
    modifier: Modifier = Modifier,
) {
    val barColor = when {
        tripped -> CockpitColors.Danger
        grayZone -> CockpitColors.Warn
        else -> CockpitColors.Accent
    }
    val borderColor = when {
        tripped -> CockpitColors.DangerBorder
        grayZone -> CockpitColors.Warn
        else -> CockpitColors.BorderSubtle
    }
    val fraction = (value / 600f).coerceIn(0.03f, 1f)

    Surface(
        modifier = modifier,
        shape = RoundedCornerShape(6.dp),
        color = CockpitColors.PanelInner,
        border = BorderStroke(1.dp, borderColor),
    ) {
        Column(
            modifier = Modifier.padding(6.dp),
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(4.dp),
        ) {
            Text(
                text = "$label $value",
                fontSize = 11.sp,
                fontFamily = FontFamily.Monospace,
                color = if (tripped) CockpitColors.Danger else CockpitColors.Text,
            )
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .height(6.dp)
                    .clip(RoundedCornerShape(3.dp))
                    .background(CockpitColors.BorderSubtle),
            ) {
                Box(
                    modifier = Modifier
                        .fillMaxWidth(fraction)
                        .height(6.dp)
                        .clip(RoundedCornerShape(3.dp))
                        .background(barColor),
                )
            }
        }
    }
}
