package io.github.esko997.vectorbrain

import io.github.esko997.vectorbrain.data.DriveMath
import io.github.esko997.vectorbrain.data.ManualDriveGate
import io.github.esko997.vectorbrain.data.MotorDispatch
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class ManualDriveGateTest {
    @Test
    fun idlePauseBackgroundTabSwitchAndDeadzoneReleaseSendNothing() {
        val gate = ManualDriveGate()
        assertFalse(gate.isDrivingOrPendingStop())

        // ON_PAUSE followed immediately by ON_STOP (onBackground) while not driving -> no motor commands
        assertEquals(MotorDispatch.None, gate.onStopRequested(emergency = false))
        assertEquals(MotorDispatch.None, gate.onStopRequested(emergency = false))

        // Tab switch / server switch while idle -> no motor commands
        gate.onServerChanged()
        assertEquals(MotorDispatch.None, gate.onStopRequested(emergency = false))

        // Joystick touch inside deadzone + release with no prior motion -> no motor commands
        val deadzoneWheels = DriveMath.joystickToWheels(0.03f, -0.02f)
        assertEquals(0f, deadzoneWheels.left, 1e-5f)
        assertEquals(0f, deadzoneWheels.right, 1e-5f)
        assertEquals(
            MotorDispatch.None,
            gate.onDriveInput(deadzoneWheels.left, deadzoneWheels.right, 0f, 0f),
        )
        assertEquals(MotorDispatch.None, gate.onStopRequested(emergency = false))
    }

    @Test
    fun activeDriveSendsSingleStopOnReleaseAndSuppressesFollowupLifecycleStops() {
        val gate = ManualDriveGate()

        // Start driving forward -> launches drive loop
        assertEquals(MotorDispatch.SendMotors, gate.onDriveInput(0.5f, 0.5f, 0f, 0f))
        assertTrue(gate.isDrivingOrPendingStop())

        // Subsequent motion updates keep existing loop without spawning another
        assertEquals(MotorDispatch.None, gate.onDriveInput(0.6f, 0.4f, 0f, 0f))
        assertTrue(gate.onLoopTickDispatched(0.6f, 0.4f, 0f, 0f))

        // Joystick release sends exactly one zero stop
        assertEquals(MotorDispatch.SendStopZero, gate.onStopRequested(emergency = false))
        assertFalse(gate.isDrivingOrPendingStop())

        // Racing loop tick after stop must NOT dispatch a stray motor command
        assertFalse(gate.onLoopTickDispatched(0.6f, 0.4f, 0f, 0f))

        // Subsequent ON_PAUSE, ON_STOP, and tab switches send nothing
        assertEquals(MotorDispatch.None, gate.onStopRequested(emergency = false))
        assertEquals(MotorDispatch.None, gate.onStopRequested(emergency = false))
    }

    @Test
    fun draggingBackToDeadzoneSendsSingleStopAndReleaseDoesNotDuplicate() {
        val gate = ManualDriveGate()

        assertEquals(MotorDispatch.SendMotors, gate.onDriveInput(0.4f, 0.4f, 0f, 0f))
        assertTrue(gate.onLoopTickDispatched(0.4f, 0.4f, 0f, 0f))

        // Returning stick to deadzone stops motion once
        assertEquals(MotorDispatch.SendStopZero, gate.onDriveInput(0f, 0f, 0f, 0f))
        assertFalse(gate.isDrivingOrPendingStop())

        // Lifting finger immediately after does not emit a second stop
        assertEquals(MotorDispatch.None, gate.onStopRequested(emergency = false))
    }

    @Test
    fun pauseBeforeFirstLoopTickAndAuxHoldStillSendSingleStop() {
        val gate = ManualDriveGate()

        // Nonzero drive input started the loop, then ON_PAUSE fires before first tick
        assertEquals(MotorDispatch.SendMotors, gate.onDriveInput(0.35f, -0.35f, 0f, 0f))
        assertEquals(MotorDispatch.SendStopZero, gate.onStopRequested(emergency = false))
        // 8 ms later ON_STOP fires -> no duplicate stop
        assertEquals(MotorDispatch.None, gate.onStopRequested(emergency = false))

        // Aux hold (head/lift) followed by release sends one stop
        assertEquals(MotorDispatch.SendMotors, gate.onDriveInput(0f, 0f, 0f, 0.45f))
        assertTrue(gate.onLoopTickDispatched(0f, 0f, 0f, 0.45f))
        assertEquals(MotorDispatch.SendStopZero, gate.onStopRequested(emergency = false))
        assertEquals(MotorDispatch.None, gate.onStopRequested(emergency = false))
    }

    @Test
    fun explicitEmergencyStopAlwaysSendsUnconditionallyEvenWhenIdle() {
        val gate = ManualDriveGate()

        // Never drove -> explicit E-STOP / STOP button still sends unconditionally
        assertEquals(MotorDispatch.SendEmergencyStop, gate.onStopRequested(emergency = true))
        assertEquals(MotorDispatch.SendEmergencyStop, gate.onStopRequested(emergency = true))

        // While actively driving -> explicit E-STOP sends emergency stop and clears drive state
        assertEquals(MotorDispatch.SendMotors, gate.onDriveInput(0.5f, 0.5f, 0f, 0f))
        assertTrue(gate.onLoopTickDispatched(0.5f, 0.5f, 0f, 0f))
        assertEquals(MotorDispatch.SendEmergencyStop, gate.onStopRequested(emergency = true))
        assertFalse(gate.isDrivingOrPendingStop())

        // Follow-up lifecycle pause after emergency stop sends nothing
        assertEquals(MotorDispatch.None, gate.onStopRequested(emergency = false))
    }
}
