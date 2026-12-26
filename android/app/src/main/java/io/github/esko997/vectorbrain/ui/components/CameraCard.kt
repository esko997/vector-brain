package io.github.esko997.vectorbrain.ui.components

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.nativeCanvas
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.esko997.vectorbrain.protocol.VisionOverlay
import io.github.esko997.vectorbrain.ui.theme.CockpitColors

@Composable
fun CameraCard(
    frame: ImageBitmap?,
    vision: VisionOverlay,
    connected: Boolean,
    modifier: Modifier = Modifier,
) {
    val badgeText: String
    val badgeOk: Boolean
    when {
        vision.chargerDetected -> {
            val distStr = if (vision.chargerDistMm > 0f) " ${"%.2f".format(vision.chargerDistMm / 1000f)}m" else ""
            badgeText = "CHARGER$distStr (${vision.chargerSource.ifBlank { "vis" }})"
            badgeOk = true
        }
        vision.detectedTags.isNotEmpty() -> {
            badgeText = "TAGS: ${vision.detectedTags.joinToString(",") { it.id.toString() }}"
            badgeOk = true
        }
        vision.visualRelocKf != null -> {
            badgeText = "RELOC KF#${vision.visualRelocKf} (${(vision.visualRelocScore * 100).toInt()}%)"
            badgeOk = true
        }
        !vision.lastVlmCaption.isNullOrBlank() -> {
            badgeText = vision.lastVlmCaption.take(30)
            badgeOk = false
        }
        else -> {
            badgeText = if (connected) "scanning" else "no signal"
            badgeOk = false
        }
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
                    text = "LIVE 2MP CAMERA",
                    fontSize = 11.sp,
                    fontWeight = FontWeight.SemiBold,
                    letterSpacing = 0.8.sp,
                    color = CockpitColors.Muted,
                )
                StatusPill(
                    text = badgeText,
                    tone = if (badgeOk) PillTone.Ok else PillTone.Neutral,
                )
            }

            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .aspectRatio(4f / 3f)
                    .clip(RoundedCornerShape(8.dp))
                    .background(Color(0xFF05080C)),
                contentAlignment = Alignment.Center,
            ) {
                if (frame != null) {
                    Image(
                        bitmap = frame,
                        contentDescription = "Vector live camera",
                        contentScale = ContentScale.Crop,
                        modifier = Modifier.fillMaxSize(),
                    )
                } else {
                    Text(
                        text = if (connected) "Waiting for camera frame..." else "Camera offline",
                        color = CockpitColors.Muted,
                        fontSize = 12.sp,
                        fontFamily = FontFamily.Monospace,
                    )
                }

                Canvas(modifier = Modifier.fillMaxSize()) {
                    val w = size.width
                    val h = size.height
                    if (vision.chargerDetected) {
                        val cx = (vision.chargerCxNorm * 0.5f + 0.5f) * w
                        val sz = maxOf(42f, vision.chargerSizeNorm * w)
                        val top = h * 0.55f - sz / 2f
                        val left = cx - sz / 2f
                        drawRect(
                            color = CockpitColors.Accent,
                            topLeft = Offset(left, top),
                            size = Size(sz, sz),
                            style = Stroke(width = 3.dp.toPx()),
                        )
                        val paint = android.graphics.Paint().apply {
                            color = android.graphics.Color.parseColor("#00E5A8")
                            textSize = 12.sp.toPx()
                            isFakeBoldText = true
                            typeface = android.graphics.Typeface.MONOSPACE
                            isAntiAlias = true
                        }
                        val chargerLabel = if (vision.chargerDistMm > 0f) {
                            "CHARGER ${"%.2f".format(vision.chargerDistMm / 1000f)}m"
                        } else {
                            "CHARGER"
                        }
                        drawContext.canvas.nativeCanvas.drawText(chargerLabel, left, (top - 8f).coerceAtLeast(18f), paint)
                    }
                    for (t in vision.detectedTags) {
                        val tx = (t.cxNorm * 0.5f + 0.5f) * w
                        val ty = (t.cyNorm * 0.5f + 0.5f) * h
                        drawCircle(
                            color = CockpitColors.Blue,
                            radius = 18.dp.toPx(),
                            center = Offset(tx, ty),
                            style = Stroke(width = 2.dp.toPx()),
                        )
                        val paint = android.graphics.Paint().apply {
                            color = android.graphics.Color.parseColor("#38BDF8")
                            textSize = 11.sp.toPx()
                            isFakeBoldText = true
                            typeface = android.graphics.Typeface.MONOSPACE
                            isAntiAlias = true
                        }
                        drawContext.canvas.nativeCanvas.drawText(
                            "TAG ${t.id} (${"%.2f".format(t.distMm / 1000f)}m)",
                            tx - 40f,
                            (ty - 24.dp.toPx()).coerceAtLeast(18f),
                            paint,
                        )
                    }
                }
            }
        }
    }
}

enum class PillTone { Neutral, Ok, Warn, Bad }

@Composable
fun StatusPill(
    text: String,
    tone: PillTone = PillTone.Neutral,
    modifier: Modifier = Modifier,
) {
    val bg = when (tone) {
        PillTone.Ok -> CockpitColors.AccentContainer
        PillTone.Warn -> CockpitColors.WarnContainer
        PillTone.Bad -> CockpitColors.DangerContainer
        PillTone.Neutral -> Color(0xFF1C2736)
    }
    val fg = when (tone) {
        PillTone.Ok -> CockpitColors.Accent
        PillTone.Warn -> CockpitColors.Warn
        PillTone.Bad -> CockpitColors.Danger
        PillTone.Neutral -> CockpitColors.Muted
    }
    val border = when (tone) {
        PillTone.Ok -> CockpitColors.AccentBorder
        PillTone.Warn -> Color(0xFF6B4B10)
        PillTone.Bad -> CockpitColors.DangerBorder
        PillTone.Neutral -> CockpitColors.Border
    }
    Surface(
        modifier = modifier,
        shape = RoundedCornerShape(999.dp),
        color = bg,
        border = BorderStroke(1.dp, border),
    ) {
        Text(
            text = text,
            color = fg,
            fontSize = 11.sp,
            fontWeight = FontWeight.Medium,
            fontFamily = FontFamily.Monospace,
            maxLines = 1,
            modifier = Modifier.padding(horizontal = 8.dp, vertical = 3.dp),
        )
    }
}
