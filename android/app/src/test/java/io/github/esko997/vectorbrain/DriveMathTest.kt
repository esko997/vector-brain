package io.github.esko997.vectorbrain

import io.github.esko997.vectorbrain.data.DriveMath
import io.github.esko997.vectorbrain.data.DriveSpeedMode
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

class DriveMathTest {
    @Test
    fun deadzoneReturnsZero() {
        val cmd = DriveMath.joystickToWheels(0.03f, -0.04f)
        assertEquals(0f, cmd.left, 1e-5f)
        assertEquals(0f, cmd.right, 1e-5f)
    }

    @Test
    fun straightForwardDrivesEqualPositiveWheels() {
        val cmd = DriveMath.joystickToWheels(0f, 1f, maxSpeed = 0.65f)
        assertEquals(0.65f, cmd.left, 1e-3f)
        assertEquals(0.65f, cmd.right, 1e-3f)
    }

    @Test
    fun pureRightTurnPivotsInPlace() {
        val cmd = DriveMath.joystickToWheels(1f, 0f, maxSpeed = 0.65f, turnScale = 0.72f)
        assertTrue(cmd.left > 0.4f)
        assertEquals(-cmd.left, cmd.right, 1e-3f)
    }

    @Test
    fun mapCoordinateRoundTripMatchesCockpitOrigin() {
        val (cx, cy) = DriveMath.normalizedToWorldMm(0.5f, 0.5f, 200, 200, 40f)
        assertEquals(0f, cx, 1e-3f)
        assertEquals(0f, cy, 1e-3f)

        val (nx, ny) = DriveMath.worldMmToNormalized(1200f, -800f, 200, 200, 40f)
        val (rx, ry) = DriveMath.normalizedToWorldMm(nx, ny, 200, 200, 40f)
        assertEquals(1200f, rx, 1e-2f)
        assertEquals(-800f, ry, 1e-2f)
    }

    @Test
    fun urlNormalizationAndWebsocketConversion() {
        assertEquals("http://192.168.1.50:8765", DriveMath.normalizeServerUrl("192.168.1.50:8765/"))
        assertEquals("ws://192.168.1.50:8765/ws/cockpit", DriveMath.httpToWsUrl("http://192.168.1.50:8765/", "/ws/cockpit"))
        assertEquals("wss://vector.example.com/ws/cockpit", DriveMath.httpToWsUrl("https://vector.example.com", "/ws/cockpit"))
    }

    @Test
    fun regularModeMatchesLegacyJoystickCurveAcrossInputGrid() {
        val coords = listOf(-1.2f, -1.0f, -0.75f, -0.5f, -0.25f, -0.07f, -0.04f, 0f, 0.04f, 0.07f, 0.25f, 0.5f, 0.75f, 1.0f, 1.2f)
        for (x in coords) {
            for (y in coords) {
                val legacy = DriveMath.joystickToWheels(x, y)
                val regular = DriveMath.joystickToWheels(x, y, DriveSpeedMode.Regular)
                assertEquals("left mismatch at ($x,$y)", legacy.left, regular.left, 1e-6f)
                assertEquals("right mismatch at ($x,$y)", legacy.right, regular.right, 1e-6f)
            }
        }
    }

    @Test
    fun sportModeReachesFullPowerNeverExceedsOneAndPreservesDeadzone() {
        // Full forward and full reverse reach exact 1.0 / -1.0
        val fwd = DriveMath.joystickToWheels(0f, 1f, DriveSpeedMode.Sport)
        assertEquals(1.0f, fwd.left, 1e-5f)
        assertEquals(1.0f, fwd.right, 1e-5f)

        val rev = DriveMath.joystickToWheels(0f, -1f, DriveSpeedMode.Sport)
        assertEquals(-1.0f, rev.left, 1e-5f)
        assertEquals(-1.0f, rev.right, 1e-5f)

        // Deadzone unchanged (< 0.08 returns zero)
        val dead = DriveMath.joystickToWheels(0.05f, -0.05f, DriveSpeedMode.Sport)
        assertEquals(0f, dead.left, 1e-6f)
        assertEquals(0f, dead.right, 1e-6f)

        // Full diagonal stays steerable (inner tread remains positive, outer reaches 1.0)
        val diag = DriveMath.joystickToWheels(0.7071f, 0.7071f, DriveSpeedMode.Sport)
        assertEquals(1.0f, diag.left, 1e-3f)
        assertTrue("Inner tread should remain positive in Sport diagonal arc", diag.right > 0.2f && diag.right < 0.4f)

        // Pure in-place pivot is capped by Sport turnScale (0.56) for controllability
        val pivot = DriveMath.joystickToWheels(1f, 0f, DriveSpeedMode.Sport)
        assertEquals(0.56f, pivot.left, 1e-3f)
        assertEquals(-0.56f, pivot.right, 1e-3f)

        // Dense grid never exceeds 1.0 in magnitude
        val coords = listOf(-1.5f, -1.0f, -0.8f, -0.5f, -0.2f, -0.05f, 0f, 0.05f, 0.2f, 0.5f, 0.8f, 1.0f, 1.5f)
        for (x in coords) {
            for (y in coords) {
                val cmd = DriveMath.joystickToWheels(x, y, DriveSpeedMode.Sport)
                assertTrue("left exceeded 1.0 at ($x,$y): ${cmd.left}", abs(cmd.left) <= 1.0f + 1e-6f)
                assertTrue("right exceeded 1.0 at ($x,$y): ${cmd.right}", abs(cmd.right) <= 1.0f + 1e-6f)
            }
        }
    }

    @Test
    fun buildWebMapUrlPreservesBasePathAndRejectsUnsafeInputs() {
        assertEquals("http://192.168.1.50:8765/map#motion", DriveMath.buildWebMapUrl("http://192.168.1.50:8765"))
        assertEquals("http://192.168.1.50:8765/map#motion", DriveMath.buildWebMapUrl("http://192.168.1.50:8765/"))
        assertEquals("https://vector.example.com/map#motion", DriveMath.buildWebMapUrl("HTTPS://vector.example.com"))
        assertEquals("https://vector.example.com/brain/map#motion", DriveMath.buildWebMapUrl("https://vector.example.com/brain"))
        assertEquals("https://vector.example.com/brain/map#motion", DriveMath.buildWebMapUrl("https://vector.example.com/brain/"))
        assertEquals("https://vector.example.com/brain/map#motion", DriveMath.buildWebMapUrl("https://vector.example.com/brain/map"))
        assertEquals("http://[::1]:8765/sub/map#motion", DriveMath.buildWebMapUrl("http://[::1]:8765/sub/"))

        // Reject credentials in URL
        assertNull(DriveMath.buildWebMapUrl("http://user:pass@192.168.1.50:8765"))
        assertNull(DriveMath.buildWebMapUrl("https://token@vector.example.com/brain"))
        assertNull(DriveMath.buildWebMapUrl("http://@vector.example.com"))

        // Reject missing/non-http(s) schemes, blank hosts, queries, input fragments, and traversal
        assertNull(DriveMath.buildWebMapUrl(""))
        assertNull(DriveMath.buildWebMapUrl("   "))
        assertNull(DriveMath.buildWebMapUrl("192.168.1.50:8765"))
        assertNull(DriveMath.buildWebMapUrl("http://"))
        assertNull(DriveMath.buildWebMapUrl("javascript:alert(1)"))
        assertNull(DriveMath.buildWebMapUrl("file:///etc/passwd"))
        assertNull(DriveMath.buildWebMapUrl("intent://scan/#Intent"))
        assertNull(DriveMath.buildWebMapUrl("ftp://vector.example.com/brain"))
        assertNull(DriveMath.buildWebMapUrl("http://vector.example.com/brain/../admin"))
        assertNull(DriveMath.buildWebMapUrl("http://vector.example.com/%2e%2e/admin"))
        assertNull(DriveMath.buildWebMapUrl("http://vector.example.com:8765?debug=1"))
        assertNull(DriveMath.buildWebMapUrl("http://vector.example.com:8765#top"))
        assertNull(DriveMath.buildWebMapUrl("http://vector.example.com/map#motion"))
        assertNull(DriveMath.buildWebMapUrl("http://vector.example.com:99999"))
    }
}
