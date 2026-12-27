package io.github.esko997.vectorbrain

import io.github.esko997.vectorbrain.data.MapRoutesLogic
import io.github.esko997.vectorbrain.data.RouteDraftState
import io.github.esko997.vectorbrain.protocol.BatteryStatus
import io.github.esko997.vectorbrain.protocol.JournalCell
import io.github.esko997.vectorbrain.protocol.RobotInfo
import io.github.esko997.vectorbrain.protocol.SavedRoute
import io.github.esko997.vectorbrain.protocol.StatusResponse
import io.github.esko997.vectorbrain.protocol.TelemetryFrame
import io.github.esko997.vectorbrain.protocol.WalkthroughLandmark
import io.github.esko997.vectorbrain.protocol.WorldPoint
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class MapRoutesLogicTest {
    @Test
    fun routeDraftSupportsAddUndoCapAndPreviewInvalidation() {
        var draft = RouteDraftState()
        assertFalse(draft.canPreview)
        assertFalse(draft.canSave)

        draft = draft.addPoint(300f, 100f).addPoint(500f, 200f)
        assertEquals(2, draft.points.size)
        assertTrue(draft.dirty)
        assertTrue(draft.canPreview)
        assertFalse(draft.canSave) // still needs a name

        draft = draft.withName("Window").withPreview(
            listOf(WorldPoint(0f, 0f), WorldPoint(300f, 100f)),
            lengthMm = 1234f,
        )
        assertTrue(draft.canSave)
        assertEquals(1234f, draft.previewLengthMm!!, 1e-3f)

        // Undo clears stale preview and drops the last point
        draft = draft.undoLastPoint()
        assertEquals(1, draft.points.size)
        assertTrue(draft.previewPath.isEmpty())
        assertNull(draft.previewLengthMm)

        // Cap at 32 waypoints
        repeat(40) { i -> draft = draft.addPoint(i * 10f, 0f) }
        assertEquals(MapRoutesLogic.MAX_ROUTE_POINTS, draft.points.size)
    }

    @Test
    fun onlySavedCleanRoutesMayStartWhenLinkAndSafetyAreClear() {
        val saved = SavedRoute(
            id = 1,
            name = "Window",
            points = listOf(WorldPoint(300f, 100f)),
            returnHome = true,
        )
        val onlineClear = StatusResponse(
            robot = RobotInfo(connected = true, esn = "deadbeef"),
            telemetry = TelemetryFrame(safetyTrip = "none"),
            battery = BatteryStatus(volts = 4.0f, reading = "held", warning = null),
        )
        val loadedDraft = RouteDraftState().loadSaved(saved)
        assertTrue(loadedDraft.hasSavedCleanRoute)
        assertTrue(MapRoutesLogic.canStartSavedRoute(saved, loadedDraft, serverReachable = true, status = onlineClear))

        // Unsaved edits to loaded route block direct start until saved
        val editedDraft = loadedDraft.addPoint(600f, 100f)
        assertFalse(MapRoutesLogic.canStartSavedRoute(saved, editedDraft, serverReachable = true, status = onlineClear))

        // Re-saving makes it runnable again
        val resaved = saved.copy(points = editedDraft.points)
        val cleanAgain = editedDraft.onSaved(resaved)
        assertTrue(MapRoutesLogic.canStartSavedRoute(resaved, cleanAgain, serverReachable = true, status = onlineClear))

        // Offline server, offline robot, safety trip, and severe battery warnings all block
        assertNotNull(MapRoutesLogic.computeBlockedReason(false, onlineClear))
        assertFalse(MapRoutesLogic.canStartSavedRoute(saved, loadedDraft, false, onlineClear))

        val offlineRobot = onlineClear.copy(robot = RobotInfo(connected = false))
        assertNotNull(MapRoutesLogic.computeBlockedReason(true, offlineRobot))

        val cliffTripped = onlineClear.copy(telemetry = TelemetryFrame(safetyTrip = "cliff"))
        assertTrue(MapRoutesLogic.computeBlockedReason(true, cliffTripped)!!.contains("cliff"))

        val overheat = onlineClear.copy(battery = BatteryStatus(volts = 4.0f, reading = "held", warning = "overheat"))
        assertTrue(MapRoutesLogic.computeBlockedReason(true, overheat)!!.contains("overheat"))
    }

    @Test
    fun mappedLandmarksStrictlyExcludeSchematicOnlyEntries() {
        val landmarks = listOf(
            WalkthroughLandmark(id = "hall", label = "Hallway", atS = 26f, x = 0.4f, y = 0.2f, kind = "place", xMm = null, yMm = null),
            WalkthroughLandmark(id = "dock", label = "Charger", atS = 0f, x = 0.1f, y = 0.8f, kind = "dock", xMm = 0f, yMm = 0f),
            WalkthroughLandmark(id = "stairs", label = "Stairs", atS = 45f, x = 0.9f, y = 0.5f, kind = "hazard", xMm = 1200f, yMm = null),
            WalkthroughLandmark(id = "desk", label = "Desk", atS = 14f, x = 0.5f, y = 0.4f, kind = "place", xMm = 450f, yMm = -120f),
        )
        val mapped = MapRoutesLogic.mappedLandmarks(landmarks)
        assertEquals(listOf("dock", "desk"), mapped.map { it.id })

        val ordered = MapRoutesLogic.orderedWalkthroughLandmarks(landmarks)
        assertEquals(listOf("dock", "desk", "hall", "stairs"), ordered.map { it.id })
    }

    @Test
    fun heatmapAndDistanceHelpersNormalizeProperly() {
        val cells = listOf(
            JournalCell(xMm = 40f, yMm = 40f, travelMm = 100f, visits = 4, stuck = 1),
            JournalCell(xMm = 120f, yMm = 40f, travelMm = 400f, visits = 10, stuck = 3),
        )
        assertEquals(400f, MapRoutesLogic.maxTravelMetric(cells), 1e-3f)
        assertEquals(3, MapRoutesLogic.maxStuckCount(cells))
        assertEquals(0f, MapRoutesLogic.heatmapAlpha(0f, 400f), 1e-5f)
        assertEquals(0.85f, MapRoutesLogic.heatmapAlpha(400f, 400f), 1e-3f)
        assertTrue(MapRoutesLogic.heatmapAlpha(100f, 400f) in 0.2f..0.4f)

        assertEquals("450 mm", MapRoutesLogic.formatDistance(450f))
        assertEquals("1.23 m", MapRoutesLogic.formatDistance(1234f))
    }
}
