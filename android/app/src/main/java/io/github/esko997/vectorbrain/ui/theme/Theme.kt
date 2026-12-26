package io.github.esko997.vectorbrain.ui.theme

import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.ui.graphics.Color

object CockpitColors {
    val Bg = Color(0xFF0B0F14)
    val HeaderBg = Color(0xFF0E141C)
    val Panel = Color(0xFF131A24)
    val PanelInner = Color(0xFF0D131B)
    val LogBg = Color(0xFF080C11)
    val Border = Color(0xFF223042)
    val BorderSubtle = Color(0xFF1C2736)
    val Text = Color(0xFFE6EEF8)
    val Muted = Color(0xFF8AA0B8)
    val Accent = Color(0xFF00E5A8)
    val AccentContainer = Color(0xFF0B2B23)
    val AccentBorder = Color(0xFF0F5F4B)
    val Blue = Color(0xFF38BDF8)
    val BlueContainer = Color(0xFF12405E)
    val Warn = Color(0xFFFFB020)
    val WarnContainer = Color(0xFF2C2008)
    val Danger = Color(0xFFFF4757)
    val DangerContainer = Color(0xFF5A151F)
    val DangerBorder = Color(0xFF8F2232)
    val HazardPurple = Color(0xFFC084FC)
    val ObjectAmber = Color(0xFFFB923C)
    val RoomYellow = Color(0xFFFDE68A)
    val ButtonBg = Color(0xFF1B2636)
    val ButtonBorder = Color(0xFF2A3A50)
}

private val CockpitDarkScheme = darkColorScheme(
    primary = CockpitColors.Accent,
    onPrimary = Color(0xFF042018),
    primaryContainer = CockpitColors.AccentContainer,
    onPrimaryContainer = Color(0xFFB7FFEA),
    secondary = CockpitColors.Blue,
    onSecondary = Color(0xFF041C2A),
    secondaryContainer = CockpitColors.BlueContainer,
    onSecondaryContainer = Color(0xFFD4F1FF),
    error = CockpitColors.Danger,
    onError = Color(0xFFFFFFFF),
    errorContainer = CockpitColors.DangerContainer,
    onErrorContainer = Color(0xFFFFD0D6),
    background = CockpitColors.Bg,
    onBackground = CockpitColors.Text,
    surface = CockpitColors.Panel,
    onSurface = CockpitColors.Text,
    surfaceVariant = CockpitColors.PanelInner,
    onSurfaceVariant = CockpitColors.Muted,
    outline = CockpitColors.Border,
    outlineVariant = CockpitColors.BorderSubtle,
)

@Composable
fun VectorCockpitTheme(content: @Composable () -> Unit) {
    MaterialTheme(
        colorScheme = CockpitDarkScheme,
        content = content,
    )
}
