package io.github.esko997.vectorbrain.ui.components

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.gestures.detectTransformGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.FilterQuality
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.PathEffect
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.drawscope.rotate
import androidx.compose.ui.graphics.nativeCanvas
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.IntOffset
import androidx.compose.ui.unit.IntSize
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.esko997.vectorbrain.data.DriveMath
import io.github.esko997.vectorbrain.data.MapRoutesLogic
import io.github.esko997.vectorbrain.data.PendingGotoTarget
import io.github.esko997.vectorbrain.protocol.MapSummary
import io.github.esko997.vectorbrain.ui.theme.CockpitColors
import kotlin.math.hypot

@OptIn(ExperimentalLayoutApi::class)
@Composable
fun WorldMapCard(
    map: MapSummary?,
    mapBitmap: ImageBitmap?,
    lastGotoTargetMm: Pair<Float, Float>?,
    pendingGotoTarget: PendingGotoTarget?,
    gotoBlockedReason: String?,
    onRequestGoto: (xMm: Float, yMm: Float) -> Unit,
    onConfirmGoto: () -> Unit,
    onDismissGoto: () -> Unit,
    onAddKeepout: (x1Mm: Float, y1Mm: Float, x2Mm: Float, y2Mm: Float) -> Unit,
    onClearKeepouts: () -> Unit,
    onClearHazards: () -> Unit,
    onResetMap: (scope: String) -> Unit,
    modifier: Modifier = Modifier,
) {
    var drawWallMode by remember { mutableStateOf(false) }
    var showRelocateDialog by remember { mutableStateOf(false) }
    var zoom by remember { mutableFloatStateOf(1f) }
    var pan by remember { mutableStateOf(Offset.Zero) }
    var dragStartWorld by remember { mutableStateOf<Pair<Float, Float>?>(null) }
    var dragCurWorld by remember { mutableStateOf<Pair<Float, Float>?>(null) }

    val dimText = if (map != null) {
        "${"%.1f".format(map.boundingWidthM)} × ${"%.1f".format(map.boundingHeightM)} m (${"%.1f".format(map.exploredAreaM2)} m²)"
    } else {
        "0.0 × 0.0 m"
    }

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
                    text = if (drawWallMode) "2D MAP — DRAG NO-GO WALL" else "2D WORLD MODEL (TAP TO CONFIRM GO TO)",
                    fontSize = 11.sp,
                    fontWeight = FontWeight.SemiBold,
                    letterSpacing = 0.7.sp,
                    color = if (drawWallMode) CockpitColors.Danger else CockpitColors.Muted,
                )
                StatusPill(text = dimText)
            }

            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .aspectRatio(1f)
                    .clip(RoundedCornerShape(8.dp))
                    .background(Color(0xFF070B10))
                    .pointerInput(map, drawWallMode, zoom, pan) {
                        fun canvasOffsetToWorld(pos: Offset, m: MapSummary): Pair<Float, Float> {
                            val w = this.size.width.toFloat().coerceAtLeast(1f)
                            val h = this.size.height.toFloat().coerceAtLeast(1f)
                            val cx = w / 2f
                            val cy = h / 2f
                            val unzoomedX = (pos.x - cx - pan.x) / zoom + cx
                            val unzoomedY = (pos.y - cy - pan.y) / zoom + cy
                            val nx = (unzoomedX / w).coerceIn(0f, 1f)
                            val ny = (unzoomedY / h).coerceIn(0f, 1f)
                            return DriveMath.normalizedToWorldMm(nx, ny, m.widthCells, m.heightCells, m.cellMm)
                        }

                        if (drawWallMode) {
                            awaitEachGesture {
                                val m = map ?: return@awaitEachGesture
                                val down = awaitFirstDown(requireUnconsumed = false)
                                down.consume()
                                val startW = canvasOffsetToWorld(down.position, m)
                                dragStartWorld = startW
                                dragCurWorld = startW

                                var lastPos = down.position
                                while (true) {
                                    val ev = awaitPointerEvent()
                                    val ch = ev.changes.firstOrNull { it.id == down.id }
                                    if (ch == null || !ch.pressed) break
                                    lastPos = ch.position
                                    dragCurWorld = canvasOffsetToWorld(lastPos, m)
                                    ch.consume()
                                }
                                val endW = canvasOffsetToWorld(lastPos, m)
                                if (hypot(endW.first - startW.first, endW.second - startW.second) >= 60f) {
                                    onAddKeepout(startW.first, startW.second, endW.first, endW.second)
                                }
                                dragStartWorld = null
                                dragCurWorld = null
                            }
                        } else {
                            detectTapGestures(
                                onDoubleTap = {
                                    zoom = 1f
                                    pan = Offset.Zero
                                },
                                onTap = { offset ->
                                    val m = map ?: return@detectTapGestures
                                    val (wx, wy) = canvasOffsetToWorld(offset, m)
                                    onRequestGoto(wx, wy)
                                },
                            )
                        }
                    }
                    .pointerInput(drawWallMode) {
                        if (!drawWallMode) {
                            detectTransformGestures { _, gesturePan, gestureZoom, _ ->
                                val nextZoom = (zoom * gestureZoom).coerceIn(1f, 4f)
                                zoom = nextZoom
                                if (nextZoom <= 1.02f) {
                                    pan = Offset.Zero
                                } else {
                                    val maxPan = (this.size.width * (nextZoom - 1f)) / 2f
                                    pan = Offset(
                                        (pan.x + gesturePan.x).coerceIn(-maxPan, maxPan),
                                        (pan.y + gesturePan.y).coerceIn(-maxPan, maxPan),
                                    )
                                }
                            }
                        }
                    },
                contentAlignment = Alignment.Center,
            ) {
                if (map == null || mapBitmap == null) {
                    Text(
                        text = "Loading floorplan...",
                        color = CockpitColors.Muted,
                        fontSize = 12.sp,
                        fontFamily = FontFamily.Monospace,
                    )
                } else {
                    Canvas(modifier = Modifier.fillMaxSize()) {
                        val w = size.width
                        val h = size.height
                        val cx = w / 2f
                        val cy = h / 2f

                        fun toScreen(wxMm: Float, wyMm: Float): Offset {
                            val (nx, ny) = DriveMath.worldMmToNormalized(
                                wxMm,
                                wyMm,
                                map.widthCells,
                                map.heightCells,
                                map.cellMm,
                            )
                            val ux = nx * w
                            val uy = ny * h
                            return Offset(
                                (ux - cx) * zoom + cx + pan.x,
                                (uy - cy) * zoom + cy + pan.y,
                            )
                        }

                        val scaledW = (w * zoom).toInt().coerceAtLeast(1)
                        val scaledH = (h * zoom).toInt().coerceAtLeast(1)
                        val leftPx = (cx - (w * zoom) / 2f + pan.x).toInt()
                        val topPx = (cy - (h * zoom) / 2f + pan.y).toInt()

                        drawImage(
                            image = mapBitmap,
                            dstOffset = IntOffset(leftPx, topPx),
                            dstSize = IntSize(scaledW, scaledH),
                            filterQuality = FilterQuality.None,
                        )

                        val pxPerMm = (w / (map.widthCells * map.cellMm)) * zoom

                        // Charger origin square
                        val chargerPt = toScreen(map.chargerPose.xMm, map.chargerPose.yMm)
                        drawRect(
                            color = CockpitColors.Accent,
                            topLeft = Offset(chargerPt.x - 5.dp.toPx(), chargerPt.y - 5.dp.toPx()),
                            size = Size(10.dp.toPx(), 10.dp.toPx()),
                        )

                        // Visual keyframes (subtle cyan dots)
                        for (kf in map.keyframes) {
                            drawCircle(
                                color = CockpitColors.Blue.copy(alpha = 0.45f),
                                radius = 2.5.dp.toPx(),
                                center = toScreen(kf.xMm, kf.yMm),
                            )
                        }

                        // Hazard keep-out zones (purple ring + X)
                        for (hz in map.hazards) {
                            val p = toScreen(hz.xMm, hz.yMm)
                            val r = maxOf(5.dp.toPx(), hz.radiusMm * pxPerMm)
                            drawCircle(
                                color = CockpitColors.HazardPurple.copy(alpha = 0.75f),
                                radius = r,
                                center = p,
                                style = Stroke(width = 1.5.dp.toPx()),
                            )
                            val d = 3.dp.toPx()
                            drawLine(CockpitColors.HazardPurple, Offset(p.x - d, p.y - d), Offset(p.x + d, p.y + d), 1.5.dp.toPx())
                            drawLine(CockpitColors.HazardPurple, Offset(p.x + d, p.y - d), Offset(p.x - d, p.y + d), 1.5.dp.toPx())
                        }

                        // Virtual No-Go cliff/stair barrier lines
                        val dash = PathEffect.dashPathEffect(floatArrayOf(12f, 8f), 0f)
                        for (kl in map.keepoutLines) {
                            val p1 = toScreen(kl.x1Mm, kl.y1Mm)
                            val p2 = toScreen(kl.x2Mm, kl.y2Mm)
                            val marginPx = maxOf(4.dp.toPx(), kl.marginMm * pxPerMm)
                            drawLine(
                                color = CockpitColors.Danger.copy(alpha = 0.22f),
                                start = p1,
                                end = p2,
                                strokeWidth = marginPx * 2f,
                                cap = StrokeCap.Round,
                            )
                            drawLine(
                                color = if (kl.autoLearned) CockpitColors.Warn else CockpitColors.Danger,
                                start = p1,
                                end = p2,
                                strokeWidth = 2.5.dp.toPx(),
                                pathEffect = dash,
                            )
                            val paint = android.graphics.Paint().apply {
                                color = android.graphics.Color.parseColor("#FFD0D6")
                                textSize = 10.sp.toPx()
                                isFakeBoldText = true
                                isAntiAlias = true
                            }
                            drawContext.canvas.nativeCanvas.drawText(
                                kl.label.ifBlank { "No-Go" },
                                (p1.x + p2.x) / 2f + 6f,
                                (p1.y + p2.y) / 2f - 6f,
                                paint,
                            )
                        }

                        // Live drag preview for No-Go wall
                        val ds = dragStartWorld
                        val dc = dragCurWorld
                        if (ds != null && dc != null) {
                            drawLine(
                                color = CockpitColors.Danger,
                                start = toScreen(ds.first, ds.second),
                                end = toScreen(dc.first, dc.second),
                                strokeWidth = 3.dp.toPx(),
                                pathEffect = dash,
                            )
                        }

                        // Semantic objects (amber dots + labels)
                        val objPaint = android.graphics.Paint().apply {
                            color = android.graphics.Color.parseColor("#FB923C")
                            textSize = 10.sp.toPx()
                            isAntiAlias = true
                        }
                        for (obj in map.objects) {
                            val p = toScreen(obj.xMm, obj.yMm)
                            drawCircle(CockpitColors.ObjectAmber, 3.5.dp.toPx(), p)
                            drawContext.canvas.nativeCanvas.drawText(obj.name, p.x + 8f, p.y + 4f, objPaint)
                        }

                        // Active frontier exploration target (green diamond)
                        map.activeFrontierPoint()?.let { (fx, fy) ->
                            val fp = toScreen(fx, fy)
                            val r = 6.dp.toPx()
                            val path = Path().apply {
                                moveTo(fp.x, fp.y - r)
                                lineTo(fp.x + r, fp.y)
                                lineTo(fp.x, fp.y + r)
                                lineTo(fp.x - r, fp.y)
                                close()
                            }
                            drawPath(path, CockpitColors.Accent, style = Stroke(width = 2.dp.toPx()))
                        }

                        // Last confirmed tap-to-go target reticle
                        lastGotoTargetMm?.let { (gx, gy) ->
                            val gp = toScreen(gx, gy)
                            drawCircle(
                                color = CockpitColors.Accent.copy(alpha = 0.7f),
                                radius = 7.dp.toPx(),
                                center = gp,
                                style = Stroke(width = 1.5.dp.toPx()),
                            )
                        }

                        // Pending (unconfirmed) tap-to-go target crosshair
                        pendingGotoTarget?.let { target ->
                            val gp = toScreen(target.xMm, target.yMm)
                            val r = 9.dp.toPx()
                            drawCircle(
                                color = CockpitColors.Warn,
                                radius = r,
                                center = gp,
                                style = Stroke(width = 2.dp.toPx()),
                            )
                            drawLine(
                                color = CockpitColors.Warn,
                                start = Offset(gp.x - r - 3.dp.toPx(), gp.y),
                                end = Offset(gp.x + r + 3.dp.toPx(), gp.y),
                                strokeWidth = 1.5.dp.toPx(),
                            )
                            drawLine(
                                color = CockpitColors.Warn,
                                start = Offset(gp.x, gp.y - r - 3.dp.toPx()),
                                end = Offset(gp.x, gp.y + r + 3.dp.toPx()),
                                strokeWidth = 1.5.dp.toPx(),
                            )
                        }

                        // AprilTag landmarks
                        val lmPaint = android.graphics.Paint().apply {
                            color = android.graphics.Color.parseColor("#38BDF8")
                            textSize = 11.sp.toPx()
                            typeface = android.graphics.Typeface.MONOSPACE
                            isAntiAlias = true
                        }
                        for (lm in map.landmarks) {
                            val p = toScreen(lm.xMm, lm.yMm)
                            drawCircle(CockpitColors.Blue, 4.5.dp.toPx(), p)
                            drawContext.canvas.nativeCanvas.drawText("#${lm.id} ${lm.room}", p.x + 9f, p.y + 4f, lmPaint)
                        }

                        // Room labels
                        val roomPaint = android.graphics.Paint().apply {
                            color = android.graphics.Color.parseColor("#FDE68A")
                            textSize = 11.sp.toPx()
                            isFakeBoldText = true
                            isAntiAlias = true
                        }
                        for (rm in map.rooms) {
                            val p = toScreen(rm.xMm, rm.yMm)
                            drawContext.canvas.nativeCanvas.drawText(rm.name, p.x + 6f, p.y - 8f, roomPaint)
                        }

                        // Vector pose arrow
                        val vp = toScreen(map.pose.xMm, map.pose.yMm)
                        val yawDeg = Math.toDegrees(-map.pose.yawRad.toDouble()).toFloat()
                        rotate(degrees = yawDeg, pivot = vp) {
                            val arrow = Path().apply {
                                moveTo(vp.x + 10.dp.toPx(), vp.y)
                                lineTo(vp.x - 6.dp.toPx(), vp.y - 5.5.dp.toPx())
                                lineTo(vp.x - 6.dp.toPx(), vp.y + 5.5.dp.toPx())
                                close()
                            }
                            drawPath(arrow, Color.White)
                        }
                    }
                }
            }

            // Stats & map action bar
            FlowRow(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(8.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                MapMetricChip("KF", map?.keyframes?.size ?: 0)
                MapMetricChip("Obj", map?.objects?.size ?: 0)
                MapMetricChip("Haz", map?.hazards?.size ?: 0)
                MapMetricChip("Walls", map?.keepoutLines?.size ?: 0)
                MapMetricChip("Dock", map?.chargerTemplates ?: 0)
            }

            FlowRow(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(6.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                CockpitActionButton(
                    text = if (drawWallMode) "Done Drawing" else "Draw No-Go Wall",
                    active = drawWallMode,
                    danger = drawWallMode,
                    onClick = {
                        val next = !drawWallMode
                        drawWallMode = next
                        if (next) onDismissGoto()
                    },
                )
                CockpitActionButton(
                    text = "Clear Walls",
                    onClick = onClearKeepouts,
                )
                CockpitActionButton(
                    text = "Clear Hazards",
                    onClick = onClearHazards,
                )
                CockpitActionButton(
                    text = "Relocate Dock",
                    onClick = { showRelocateDialog = true },
                )
                if (zoom > 1.05f) {
                    CockpitActionButton(
                        text = "Reset Zoom (${"%.1f".format(zoom)}x)",
                        onClick = {
                            zoom = 1f
                            pan = Offset.Zero
                        },
                    )
                }
            }
        }
    }

    if (pendingGotoTarget != null) {
        val summaryLines = MapRoutesLogic.confirmGotoSummaryLines(pendingGotoTarget, map?.pose)
        AlertDialog(
            onDismissRequest = onDismissGoto,
            containerColor = CockpitColors.Panel,
            title = {
                Text(
                    text = "Confirm Go To",
                    color = CockpitColors.Text,
                    fontWeight = FontWeight.SemiBold,
                )
            },
            text = {
                Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    summaryLines.forEachIndexed { idx, line ->
                        Text(
                            text = line,
                            color = when {
                                idx == 0 -> CockpitColors.Text
                                idx == summaryLines.lastIndex -> CockpitColors.Warn
                                else -> CockpitColors.Accent
                            },
                            fontSize = if (idx == 0) 13.sp else 12.sp,
                            fontWeight = if (idx == 0 || idx == summaryLines.lastIndex) FontWeight.Medium else FontWeight.Normal,
                            fontFamily = if (idx == 1 && summaryLines.size > 2) FontFamily.Monospace else FontFamily.Default,
                        )
                    }
                    if (gotoBlockedReason != null) {
                        Text(
                            text = gotoBlockedReason,
                            color = CockpitColors.Danger,
                            fontSize = 12.sp,
                            fontWeight = FontWeight.SemiBold,
                        )
                    }
                }
            },
            confirmButton = {
                CockpitActionButton(
                    text = "Confirm & Go",
                    primary = true,
                    enabled = gotoBlockedReason == null,
                    onClick = onConfirmGoto,
                )
            },
            dismissButton = {
                TextButton(onClick = onDismissGoto) {
                    Text("Cancel", color = CockpitColors.Muted)
                }
            },
        )
    }

    if (showRelocateDialog) {
        AlertDialog(
            onDismissRequest = { showRelocateDialog = false },
            containerColor = CockpitColors.Panel,
            title = {
                Text(
                    text = "Relocate Charger Dock",
                    color = CockpitColors.Text,
                    fontWeight = FontWeight.SemiBold,
                )
            },
            text = {
                Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    Text(
                        text = "Place Vector on the charger in its new location first. Resetting the 2D floorplan clears the map, keyframes, hazards, and No-Go walls and anchors (0,0) here. Cliff calibration and mapping schedule are preserved.",
                        color = CockpitColors.Muted,
                        fontSize = 12.sp,
                    )
                    CockpitActionButton(
                        text = "Re-learn Dock Visuals Only (Keep Map)",
                        onClick = {
                            showRelocateDialog = false
                            onResetMap("dock_templates")
                        },
                        modifier = Modifier.fillMaxWidth(),
                    )
                }
            },
            confirmButton = {
                CockpitActionButton(
                    text = "Reset Map & Relocate",
                    danger = true,
                    onClick = {
                        showRelocateDialog = false
                        onResetMap("full")
                    },
                )
            },
            dismissButton = {
                TextButton(onClick = { showRelocateDialog = false }) {
                    Text("Cancel", color = CockpitColors.Muted)
                }
            },
        )
    }
}

@Composable
private fun MapMetricChip(label: String, value: Int) {
    Text(
        text = "$label: $value",
        color = CockpitColors.Muted,
        fontSize = 11.sp,
        fontFamily = FontFamily.Monospace,
    )
}

@Composable
fun CockpitActionButton(
    text: String,
    primary: Boolean = false,
    active: Boolean = false,
    danger: Boolean = false,
    enabled: Boolean = true,
    onClick: () -> Unit,
    modifier: Modifier = Modifier,
) {
    val bg = when {
        danger -> CockpitColors.DangerContainer
        active -> CockpitColors.BlueContainer
        primary -> CockpitColors.AccentContainer
        else -> CockpitColors.ButtonBg
    }
    val border = when {
        danger -> CockpitColors.DangerBorder
        active -> CockpitColors.Blue
        primary -> CockpitColors.AccentBorder
        else -> CockpitColors.ButtonBorder
    }
    val fg = when {
        danger -> Color(0xFFFFD0D6)
        active -> Color(0xFFD4F1FF)
        primary -> Color(0xFFB7FFEA)
        else -> CockpitColors.Text
    }
    Surface(
        onClick = onClick,
        enabled = enabled,
        shape = RoundedCornerShape(7.dp),
        color = bg,
        border = BorderStroke(1.dp, border),
        modifier = modifier,
    ) {
        Text(
            text = text,
            color = if (enabled) fg else CockpitColors.Muted,
            fontSize = 12.sp,
            fontWeight = if (danger || primary || active) FontWeight.SemiBold else FontWeight.Medium,
            maxLines = 1,
            modifier = Modifier.padding(horizontal = 10.dp, vertical = 7.dp),
        )
    }
}
