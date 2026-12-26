package io.github.esko997.vectorbrain.data

import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.sign

data class WheelCommand(
    val left: Float,
    val right: Float,
)

object DriveMath {
    /**
     * Converts normalized joystick input (x in [-1, 1] right, y in [-1, 1] up)
     * into smooth differential tank-drive wheel commands clamped to [-maxSpeed, maxSpeed].
     */
    fun joystickToWheels(
        x: Float,
        y: Float,
        deadzone: Float = 0.08f,
        maxSpeed: Float = 0.65f,
        turnScale: Float = 0.72f,
    ): WheelCommand {
        val mag = hypot(x, y)
        if (mag < deadzone) return WheelCommand(0f, 0f)

        val clampedMag = mag.coerceAtMost(1f)
        val scaledMag = ((clampedMag - deadzone) / (1f - deadzone)).coerceIn(0f, 1f)
        // Mild exponential response for fine low-speed control near obstacles
        val curved = 0.35f * scaledMag + 0.65f * scaledMag * scaledMag
        val nx = (x / mag) * curved
        val ny = (y / mag) * curved

        val throttle = ny
        val turn = nx * turnScale

        var left = throttle + turn
        var right = throttle - turn
        val peak = maxOf(abs(left), abs(right), 1f)
        left = (left / peak) * maxSpeed
        right = (right / peak) * maxSpeed

        // Avoid tiny sub-threshold jitter
        if (abs(left) < 0.02f) left = 0f
        if (abs(right) < 0.02f) right = 0f
        return WheelCommand(left, right)
    }

    /**
     * Converts normalized canvas position (nx, ny in [0, 1], origin top-left)
     * to world coordinates in millimeters (matching cockpit.html).
     */
    fun normalizedToWorldMm(
        nx: Float,
        ny: Float,
        widthCells: Int,
        heightCells: Int,
        cellMm: Float,
    ): Pair<Float, Float> {
        val wx = (nx * widthCells - widthCells / 2f) * cellMm
        val wy = ((1f - ny) * heightCells - heightCells / 2f) * cellMm
        return wx to wy
    }

    /**
     * Converts world coordinates in millimeters to normalized canvas coordinates [0, 1] (origin top-left).
     */
    fun worldMmToNormalized(
        wxMm: Float,
        wyMm: Float,
        widthCells: Int,
        heightCells: Int,
        cellMm: Float,
    ): Pair<Float, Float> {
        val nx = (wxMm / cellMm + widthCells / 2f) / widthCells
        val ny = (heightCells - (wyMm / cellMm + heightCells / 2f)) / heightCells
        return nx to ny
    }

    fun normalizeServerUrl(raw: String): String {
        val trimmed = raw.trim().trimEnd('/')
        if (trimmed.isEmpty()) return ""
        return if (trimmed.startsWith("http://") || trimmed.startsWith("https://")) {
            trimmed
        } else {
            "http://$trimmed"
        }
    }

    fun httpToWsUrl(baseHttpUrl: String, path: String): String {
        val clean = normalizeServerUrl(baseHttpUrl)
        val wsBase = when {
            clean.startsWith("https://") -> "wss://" + clean.removePrefix("https://")
            clean.startsWith("http://") -> "ws://" + clean.removePrefix("http://")
            else -> "ws://$clean"
        }
        return "$wsBase$path"
    }
}
