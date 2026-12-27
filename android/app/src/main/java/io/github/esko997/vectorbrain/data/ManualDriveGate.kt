package io.github.esko997.vectorbrain.data

enum class MotorDispatch {
    None,
    SendMotors,
    SendStopZero,
    SendEmergencyStop,
}

/**
 * Tracks whether the Android app has an active or unstopped manual drive session so that
 * lifecycle pauses, backgrounding, tab switches, server changes, and deadzone joystick
 * touches never emit unsolicited zero `set_motors` commands that would abort autonomous
 * docking or navigation on the brain.
 *
 * Explicit emergency / Stop requests (`emergency = true`) always dispatch unconditionally.
 */
class ManualDriveGate {
    private var drivingActive: Boolean = false
    private var driveLoopRunning: Boolean = false
    private var nonzeroSentSinceLastStop: Boolean = false

    @Synchronized
    fun onDriveInput(
        left: Float,
        right: Float,
        lift: Float,
        head: Float,
    ): MotorDispatch {
        val active = left != 0f || right != 0f || lift != 0f || head != 0f
        if (active) {
            drivingActive = true
            val shouldStartLoop = !driveLoopRunning
            driveLoopRunning = true
            return if (shouldStartLoop) MotorDispatch.SendMotors else MotorDispatch.None
        }
        val wasDriving = drivingActive || driveLoopRunning || nonzeroSentSinceLastStop
        drivingActive = false
        driveLoopRunning = false
        nonzeroSentSinceLastStop = false
        return if (wasDriving) MotorDispatch.SendStopZero else MotorDispatch.None
    }

    /**
     * Called by the drive heartbeat coroutine right before sending a `set_motors` command.
     * Returns `true` if the command should be sent, or `false` if the loop has already been
     * stopped or no prior nonzero motion exists for a zero command.
     */
    @Synchronized
    fun onLoopTickDispatched(
        left: Float,
        right: Float,
        lift: Float,
        head: Float,
    ): Boolean {
        if (!driveLoopRunning) return false
        val nonzero = left != 0f || right != 0f || lift != 0f || head != 0f
        if (nonzero) {
            nonzeroSentSinceLastStop = true
            return true
        }
        val hadNonzero = nonzeroSentSinceLastStop
        drivingActive = false
        driveLoopRunning = false
        nonzeroSentSinceLastStop = false
        return hadNonzero
    }

    /**
     * Evaluates a stop request. When `emergency = true` (explicit E-STOP / STOP button),
     * always returns `SendEmergencyStop`. Otherwise returns `SendStopZero` ONLY if the
     * app was actually driving (`drivingActive`, `driveLoopRunning`, or a nonzero command
     * was sent since the last stop).
     */
    @Synchronized
    fun onStopRequested(emergency: Boolean): MotorDispatch {
        val wasDriving = drivingActive || driveLoopRunning || nonzeroSentSinceLastStop
        drivingActive = false
        driveLoopRunning = false
        nonzeroSentSinceLastStop = false
        return when {
            emergency -> MotorDispatch.SendEmergencyStop
            wasDriving -> MotorDispatch.SendStopZero
            else -> MotorDispatch.None
        }
    }

    @Synchronized
    fun onServerChanged() {
        drivingActive = false
        driveLoopRunning = false
        nonzeroSentSinceLastStop = false
    }

    @Synchronized
    fun isDrivingOrPendingStop(): Boolean =
        drivingActive || driveLoopRunning || nonzeroSentSinceLastStop
}
