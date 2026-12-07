package com.swarmwatch.app.frontend

// ClickHouse-derived dark tactical palette with WCAG AA (>= 4.5:1) contrast

import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.ui.graphics.Color

object SwarmColors {
    val BgCockpit = Color(0xFF0A0A0A)
    val BgPanel = Color(0xFF121212)
    val BgElevated = Color(0xFF1A1A1A)
    val Hairline = Color(0xFF2A2A2A)
    val TextPrimary = Color(0xFFFFFFFF)
    val TextSecondary = Color(0xFFCCCCCC)
    val TextMuted = Color(0xFF888888)
    val Cyan = Color(0xFF3B82F6)
    val Gold = Color(0xFFFAFF69)
    val Nominal = Color(0xFF22C55E)
    val Caution = Color(0xFFF59E0B)
    val Critical = Color(0xFFEF4444)
}

private val DarkScheme = darkColorScheme(
    primary = SwarmColors.Gold,
    onPrimary = Color(0xFF0A0A0A),
    secondary = SwarmColors.Cyan,
    background = SwarmColors.BgCockpit,
    surface = SwarmColors.BgPanel,
    onBackground = SwarmColors.TextPrimary,
    onSurface = SwarmColors.TextPrimary,
    error = SwarmColors.Critical
)

@Composable
fun SwarmWatchTheme(content: @Composable () -> Unit) {
    MaterialTheme(colorScheme = DarkScheme, content = content)
}
