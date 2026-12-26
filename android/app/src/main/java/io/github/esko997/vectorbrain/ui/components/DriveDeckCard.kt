package io.github.esko997.vectorbrain.ui.components

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.gestures.waitForUpOrCancellation
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.rounded.KeyboardArrowDown
import androidx.compose.material.icons.rounded.KeyboardArrowUp
import androidx.compose.material.icons.rounded.Stop
import androidx.compose.material3.Icon
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.hapticfeedback.HapticFeedbackType
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalHapticFeedback
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.esko997.vectorbrain.ui.theme.CockpitColors
import kotlin.math.hypot

@Composable
fun DriveDeckCard(
    driveLeft: Float,
    driveRight: Float,
    drivingActive: Boolean,
    onJoystickChange: (x: Float, y: Float) -> Unit,
    onAuxHold: (lift: Float, head: Float) -> Unit,
    onStop: () -> Unit,
    onEmergencyStop: () -> Unit,
    joystickSize: Dp = 152.dp,
    modifier: Modifier = Modifier,
) {
    val haptics = LocalHapticFeedback.current

    Surface(
        modifier = modifier.fillMaxWidth(),
        shape = RoundedCornerShape(12.dp),
        color = CockpitColors.Panel,
        border = BorderStroke(1.dp, CockpitColors.Border),
    ) {
        Column(
            modifier = Modifier.padding(10.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    text = "MANUAL DRIVE",
                    fontSize = 11.sp,
                    fontWeight = FontWeight.SemiBold,
                    letterSpacing = 0.8.sp,
                    color = CockpitColors.Muted,
                )
                Text(
                    text = "L ${"%+.2f".format(driveLeft)}  R ${"%+.2f".format(driveRight)}",
                    fontSize = 11.sp,
                    fontFamily = FontFamily.Monospace,
                    color = if (drivingActive) CockpitColors.Accent else CockpitColors.Muted,
                )
            }

            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                VirtualJoystick(
                    size = joystickSize,
                    onMove = onJoystickChange,
                    onRelease = onStop,
                )

                Column(
                    modifier = Modifier
                        .weight(1f)
                        .padding(start = 12.dp),
                    verticalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    AuxControlRow(
                        label = "HEAD",
                        onDownStart = { onAuxHold(0f, -0.45f) },
                        onUpStart = { onAuxHold(0f, 0.45f) },
                        onRelease = onStop,
                    )
                    AuxControlRow(
                        label = "LIFT",
                        onDownStart = { onAuxHold(-0.45f, 0f) },
                        onUpStart = { onAuxHold(0.45f, 0f) },
                        onRelease = onStop,
                    )
                    Surface(
                        onClick = {
                            haptics.performHapticFeedback(HapticFeedbackType.LongPress)
                            onEmergencyStop()
                        },
                        shape = RoundedCornerShape(8.dp),
                        color = CockpitColors.DangerContainer,
                        border = BorderStroke(1.dp, CockpitColors.DangerBorder),
                        modifier = Modifier
                            .fillMaxWidth()
                            .height(44.dp),
                    ) {
                        Row(
                            verticalAlignment = Alignment.CenterVertically,
                            horizontalArrangement = Arrangement.Center,
                        ) {
                            Icon(
                                imageVector = Icons.Rounded.Stop,
                                contentDescription = "Stop",
                                tint = Color(0xFFFFD0D6),
                                modifier = Modifier.size(18.dp),
                            )
                            Text(
                                text = "STOP / IDLE",
                                color = Color(0xFFFFD0D6),
                                fontSize = 12.sp,
                                fontWeight = FontWeight.Bold,
                                letterSpacing = 0.6.sp,
                                modifier = Modifier.padding(start = 4.dp),
                            )
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun VirtualJoystick(
    size: Dp,
    onMove: (x: Float, y: Float) -> Unit,
    onRelease: () -> Unit,
) {
    var knobNorm by remember { mutableStateOf(Offset.Zero) }
    var active by remember { mutableStateOf(false) }

    Box(
        modifier = Modifier
            .size(size)
            .pointerInput(Unit) {
                awaitEachGesture {
                    val down = awaitFirstDown(requireUnconsumed = false)
                    active = true
                    val center = Offset(this.size.width / 2f, this.size.height / 2f)
                    val maxR = (minOf(this.size.width, this.size.height) / 2f) * 0.72f

                    fun updatePos(pos: Offset) {
                        val dx = pos.x - center.x
                        val dy = center.y - pos.y // +Y is forward/up
                        val dist = hypot(dx, dy)
                        val scale = if (dist > maxR && dist > 0f) maxR / dist else 1f
                        val nx = ((dx * scale) / maxR).coerceIn(-1f, 1f)
                        val ny = ((dy * scale) / maxR).coerceIn(-1f, 1f)
                        knobNorm = Offset(nx, ny)
                        onMove(nx, ny)
                    }

                    updatePos(down.position)
                    down.consume()

                    while (true) {
                        val event = awaitPointerEvent()
                        val change = event.changes.firstOrNull { it.id == down.id }
                        if (change == null || !change.pressed) {
                            break
                        }
                        updatePos(change.position)
                        change.consume()
                    }
                    active = false
                    knobNorm = Offset.Zero
                    onRelease()
                }
            },
    ) {
        Canvas(modifier = Modifier.matchParentSize()) {
            val center = Offset(this.size.width / 2f, this.size.height / 2f)
            val outerR = minOf(this.size.width, this.size.height) / 2f - 4.dp.toPx()
            val travelR = outerR * 0.72f

            // Outer housing
            drawCircle(
                color = CockpitColors.PanelInner,
                radius = outerR,
                center = center,
            )
            drawCircle(
                color = if (active) CockpitColors.Accent else CockpitColors.Border,
                radius = outerR,
                center = center,
                style = Stroke(width = 1.5.dp.toPx()),
            )
            // Crosshair
            drawLine(
                color = CockpitColors.BorderSubtle,
                start = Offset(center.x - outerR * 0.75f, center.y),
                end = Offset(center.x + outerR * 0.75f, center.y),
                strokeWidth = 1.dp.toPx(),
            )
            drawLine(
                color = CockpitColors.BorderSubtle,
                start = Offset(center.x, center.y - outerR * 0.75f),
                end = Offset(center.x, center.y + outerR * 0.75f),
                strokeWidth = 1.dp.toPx(),
            )
            // Deadzone ring
            drawCircle(
                color = CockpitColors.BorderSubtle,
                radius = travelR * 0.25f,
                center = center,
                style = Stroke(width = 1.dp.toPx()),
            )
            // Direction tether
            val knobPos = Offset(
                center.x + knobNorm.x * travelR,
                center.y - knobNorm.y * travelR,
            )
            if (active) {
                drawLine(
                    color = CockpitColors.Accent.copy(alpha = 0.55f),
                    start = center,
                    end = knobPos,
                    strokeWidth = 3.dp.toPx(),
                )
            }
            // Thumb puck
            val knobR = outerR * 0.30f
            drawCircle(
                color = if (active) CockpitColors.AccentContainer else CockpitColors.ButtonBg,
                radius = knobR,
                center = knobPos,
            )
            drawCircle(
                color = if (active) CockpitColors.Accent else CockpitColors.Blue,
                radius = knobR,
                center = knobPos,
                style = Stroke(width = 2.dp.toPx()),
            )
            drawCircle(
                color = if (active) CockpitColors.Accent else CockpitColors.Muted,
                radius = 4.dp.toPx(),
                center = knobPos,
            )
        }
    }
}

@Composable
private fun AuxControlRow(
    label: String,
    onDownStart: () -> Unit,
    onUpStart: () -> Unit,
    onRelease: () -> Unit,
) {
    Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.spacedBy(6.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Text(
            text = label,
            fontSize = 11.sp,
            fontWeight = FontWeight.SemiBold,
            fontFamily = FontFamily.Monospace,
            color = CockpitColors.Muted,
            modifier = Modifier.padding(end = 2.dp),
        )
        HoldButton(
            label = "Down",
            icon = Icons.Rounded.KeyboardArrowDown,
            onPress = onDownStart,
            onRelease = onRelease,
            modifier = Modifier.weight(1f),
        )
        HoldButton(
            label = "Up",
            icon = Icons.Rounded.KeyboardArrowUp,
            onPress = onUpStart,
            onRelease = onRelease,
            modifier = Modifier.weight(1f),
        )
    }
}

@Composable
private fun HoldButton(
    label: String,
    icon: ImageVector,
    onPress: () -> Unit,
    onRelease: () -> Unit,
    modifier: Modifier = Modifier,
) {
    var pressed by remember { mutableStateOf(false) }

    Surface(
        shape = RoundedCornerShape(8.dp),
        color = if (pressed) CockpitColors.BlueContainer else CockpitColors.ButtonBg,
        border = BorderStroke(1.dp, if (pressed) CockpitColors.Blue else CockpitColors.ButtonBorder),
        modifier = modifier
            .height(42.dp)
            .pointerInput(Unit) {
                awaitEachGesture {
                    val down = awaitFirstDown(requireUnconsumed = false)
                    down.consume()
                    pressed = true
                    onPress()
                    waitForUpOrCancellation()
                    pressed = false
                    onRelease()
                }
            },
    ) {
        Row(
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.Center,
            modifier = Modifier.padding(horizontal = 4.dp),
        ) {
            Icon(
                imageVector = icon,
                contentDescription = label,
                tint = CockpitColors.Text,
                modifier = Modifier.size(16.dp),
            )
            Text(
                text = label,
                color = CockpitColors.Text,
                fontSize = 11.sp,
                fontWeight = FontWeight.Medium,
            )
        }
    }
}
