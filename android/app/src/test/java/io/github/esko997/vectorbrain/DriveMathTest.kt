package io.github.esko997.vectorbrain

import io.github.esko997.vectorbrain.data.DriveMath
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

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
