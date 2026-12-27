package io.github.esko997.vectorbrain

import io.github.esko997.vectorbrain.data.MapRoutesLogic
import io.github.esko997.vectorbrain.data.PendingGotoTarget
import io.github.esko997.vectorbrain.data.RouteDraftState
import io.github.esko997.vectorbrain.protocol.ActiveRouteStatus
import io.github.esko997.vectorbrain.protocol.BatteryStatus
import io.github.esko997.vectorbrain.protocol.JournalCell
import io.github.esko997.vectorbrain.protocol.JournalLiveStatus
import io.github.esko997.vectorbrain.protocol.JournalResponse
import io.github.esko997.vectorbrain.protocol.JournalStats
import io.github.esko997.vectorbrain.protocol.MapSummary
import io.github.esko997.vectorbrain.protocol.OkResponse
import io.github.esko997.vectorbrain.protocol.Pose2D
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
    fun routeDraftSupportsReorderAndRemoveAndInvalidatesPreview() {
        val p1 = WorldPoint(100f, 0f)
        val p2 = WorldPoint(200f, 0f)
        val p3 = WorldPoint(300f, 0f)
        val saved = SavedRoute(id = 4, revision = 1, name = "Loop", points = listOf(p1, p2, p3))
        var draft = RouteDraftState()
            .loadSaved(saved)
            .withPreview(listOf(WorldPoint(0f, 0f), p1, p2, p3), lengthMm = 400f)

        // Boundary moves are no-ops and preserve clean preview
        assertEquals(draft, draft.movePointUp(0))
        assertEquals(draft, draft.movePointDown(2))
        assertEquals(draft, draft.removePointAt(-1))
        assertEquals(draft, draft.removePointAt(3))

        // Move index 2 up -> [p1, p3, p2], marks dirty and clears preview
        draft = draft.movePointUp(2)
        assertEquals(listOf(p1, p3, p2), draft.points)
        assertTrue(draft.dirty)
        assertTrue(draft.previewPath.isEmpty())
        assertNull(draft.previewLengthMm)
        assertFalse(draft.hasVisiblePreviewFor(saved))

        // Move index 0 down -> [p3, p1, p2]
        draft = draft.movePointDown(0)
        assertEquals(listOf(p3, p1, p2), draft.points)

        // Remove middle point -> [p3, p2]
        draft = draft.removePointAt(1)
        assertEquals(listOf(p3, p2), draft.points)
        assertTrue(draft.dirty)
        assertTrue(draft.canSave)
    }

    @Test
    fun savedRouteMustBeLoadedCleanAndPreviewedBeforeConfirmation() {
        val saved = SavedRoute(
            id = 1,
            revision = 2,
            name = "Window",
            points = listOf(WorldPoint(300f, 100f)),
            returnHome = true,
        )
        val onlineClear = StatusResponse(
            robot = RobotInfo(connected = true, esn = "deadbeef"),
            telemetry = TelemetryFrame(safetyTrip = "none"),
            battery = BatteryStatus(volts = 4.0f, reading = "held", warning = null),
        )

        // Loaded without preview yet -> cannot confirm start
        val loadedNoPreview = RouteDraftState().loadSaved(saved)
        assertTrue(loadedNoPreview.hasSavedCleanRoute)
        assertFalse(loadedNoPreview.hasVisiblePreviewFor(saved))
        assertFalse(MapRoutesLogic.canStartSavedRoute(saved, loadedNoPreview, serverReachable = true, status = onlineClear))

        // Once previewed for (id=1, rev=2) -> allowed
        val previewed = loadedNoPreview.withPreview(
            listOf(WorldPoint(0f, 0f), WorldPoint(300f, 100f)),
            lengthMm = 316f,
        )
        assertTrue(previewed.hasVisiblePreviewFor(saved))
        assertTrue(MapRoutesLogic.canStartSavedRoute(saved, previewed, serverReachable = true, status = onlineClear))

        // Different revision cannot reuse old preview
        val newerRev = saved.copy(revision = 3)
        assertFalse(previewed.hasVisiblePreviewFor(newerRev))
        assertFalse(MapRoutesLogic.canStartSavedRoute(newerRev, previewed, serverReachable = true, status = onlineClear))

        // Unsaved edits clear preview and block direct start until saved + previewed again
        val editedDraft = previewed.addPoint(600f, 100f)
        assertFalse(editedDraft.hasVisiblePreviewFor(saved))
        assertFalse(MapRoutesLogic.canStartSavedRoute(saved, editedDraft, serverReachable = true, status = onlineClear))

        // Previewing edited draft then saving preserves matching geometry preview on new revision
        val editedPreviewed = editedDraft.withPreview(
            listOf(WorldPoint(0f, 0f), WorldPoint(300f, 100f), WorldPoint(600f, 100f)),
            lengthMm = 640f,
        )
        val resaved = saved.copy(revision = 3, points = editedDraft.points)
        val cleanAgain = editedPreviewed.onSaved(resaved)
        assertTrue(cleanAgain.hasVisiblePreviewFor(resaved))
        assertTrue(MapRoutesLogic.canStartSavedRoute(resaved, cleanAgain, serverReachable = true, status = onlineClear))

        // Offline server, offline robot, safety trip, and severe battery warnings all block
        assertNotNull(MapRoutesLogic.computeBlockedReason(false, onlineClear))
        assertFalse(MapRoutesLogic.canStartSavedRoute(saved, previewed, false, onlineClear))

        val offlineRobot = onlineClear.copy(robot = RobotInfo(connected = false))
        assertNotNull(MapRoutesLogic.computeBlockedReason(true, offlineRobot))

        val cliffTripped = onlineClear.copy(telemetry = TelemetryFrame(safetyTrip = "cliff"))
        assertTrue(MapRoutesLogic.computeBlockedReason(true, cliffTripped)!!.contains("cliff"))

        val overheat = onlineClear.copy(battery = BatteryStatus(volts = 4.0f, reading = "held", warning = "overheat"))
        assertTrue(MapRoutesLogic.computeBlockedReason(true, overheat)!!.contains("overheat"))

        // Low battery warning must ALSO block Start (while saves remain allowed)
        val lowBatt = onlineClear.copy(battery = BatteryStatus(volts = 3.65f, reading = "held", warning = "low"))
        assertTrue(MapRoutesLogic.computeBlockedReason(true, lowBatt)!!.contains("low"))
        assertFalse(MapRoutesLogic.canStartSavedRoute(saved, previewed, true, lowBatt))
        assertTrue(previewed.canSave)

        // Server storage_error and live.blocked must block Start (while saves remain allowed)
        val storageErrJournal = JournalResponse(epoch = 2, storageError = "disk full")
        assertTrue(MapRoutesLogic.computeBlockedReason(true, onlineClear, storageErrJournal)!!.contains("disk full"))
        assertFalse(MapRoutesLogic.canStartSavedRoute(saved, previewed, true, onlineClear, storageErrJournal))

        val liveBlockedJournal = JournalResponse(
            epoch = 2,
            live = JournalLiveStatus(connected = true, anchored = false, blocked = "unanchored"),
        )
        assertTrue(MapRoutesLogic.computeBlockedReason(true, onlineClear, liveBlockedJournal)!!.contains("unanchored"))
        assertFalse(MapRoutesLogic.canStartSavedRoute(saved, previewed, true, onlineClear, liveBlockedJournal))

        // Map vs Journal epoch mismatch blocks Start and prevents joining; null map.epoch (legacy) is allowed
        val mapEpoch1 = MapSummary(epoch = 1)
        val mapEpoch2 = MapSummary(epoch = 2)
        val mapLegacy = MapSummary(epoch = null)
        val journalEpoch2 = JournalResponse(epoch = 2, live = JournalLiveStatus(connected = true, anchored = true))
        assertTrue(MapRoutesLogic.isMapJournalEpochMismatch(mapEpoch1, journalEpoch2))
        assertFalse(MapRoutesLogic.isMapJournalEpochMismatch(mapEpoch2, journalEpoch2))
        assertFalse(MapRoutesLogic.isMapJournalEpochMismatch(mapLegacy, journalEpoch2))
        assertFalse(MapRoutesLogic.canStartSavedRoute(saved, previewed, true, onlineClear, journalEpoch2, mapEpoch1))
        assertTrue(MapRoutesLogic.canStartSavedRoute(saved, previewed, true, onlineClear, journalEpoch2, mapEpoch2))
        assertTrue(MapRoutesLogic.canStartSavedRoute(saved, previewed, true, onlineClear, journalEpoch2, mapLegacy))

        // Journal refresh failure disables Run/confirmation while keeping saves and STOP available
        assertTrue(
            MapRoutesLogic.computeBlockedReason(
                serverReachable = true,
                status = onlineClear,
                journal = journalEpoch2,
                map = mapEpoch2,
                journalRefreshFailed = true,
            )!!.contains("refresh failed"),
        )
        assertFalse(
            MapRoutesLogic.canStartSavedRoute(
                route = saved,
                draft = previewed,
                serverReachable = true,
                status = onlineClear,
                journal = journalEpoch2,
                map = mapEpoch2,
                journalRefreshFailed = true,
            ),
        )
        assertTrue(previewed.canSave)
    }

    @Test
    fun stopBannerAvailableForActiveUncertainStartOrRefreshFailure() {
        val active = ActiveRouteStatus(id = 1, name = "Patrol", index = 0, total = 2, phase = "following")
        assertFalse(MapRoutesLogic.shouldShowStopBanner(null, routeStartUncertain = false, journalRefreshFailed = false))
        assertTrue(MapRoutesLogic.shouldShowStopBanner(active, routeStartUncertain = false, journalRefreshFailed = false))
        assertTrue(MapRoutesLogic.shouldShowStopBanner(null, routeStartUncertain = true, journalRefreshFailed = false))
        assertTrue(MapRoutesLogic.shouldShowStopBanner(null, routeStartUncertain = false, journalRefreshFailed = true))
    }

    @Test
    fun unlocatedCoverageSummaryExplainsTotalsVsHeatmapOmission() {
        assertNull(MapRoutesLogic.unlocatedCoverageSummary(null))
        assertNull(MapRoutesLogic.unlocatedCoverageSummary(JournalStats(travelMm = 500f, unlocatedTravelMm = 0f, unlocatedStuck = 0)))

        val summary = MapRoutesLogic.unlocatedCoverageSummary(
            JournalStats(travelMm = 1800f, unlocatedTravelMm = 450f, unlocatedStuck = 2, stuck = 3),
        )
        assertNotNull(summary)
        val lower = summary!!.lowercase()
        assertTrue(lower.contains("450 mm"))
        assertTrue(lower.contains("2 stuck"))
        assertTrue(lower.contains("totals"))
        assertTrue(lower.contains("omitted from heatmap"))
    }

    @Test
    fun schematicLinksExcludeHazardsAndDeduplicate() {
        val dock = WalkthroughLandmark(id = "dock", label = "Dock", atS = 0f, x = 0.1f, y = 0.8f, kind = "dock", links = listOf("hall", "stairs"))
        val hall = WalkthroughLandmark(id = "hall", label = "Hall", atS = 15f, x = 0.4f, y = 0.5f, kind = "place", links = listOf("dock", "desk", "stairs"))
        val desk = WalkthroughLandmark(id = "desk", label = "Desk", atS = 30f, x = 0.7f, y = 0.3f, kind = "place", links = listOf("hall"))
        val stairs = WalkthroughLandmark(id = "stairs", label = "Stairs", atS = 20f, x = 0.6f, y = 0.8f, kind = "hazard", note = "Drop-off edge", links = listOf("hall", "dock"))

        val pairs = MapRoutesLogic.schematicLinkPairs(listOf(dock, hall, desk, stairs))
        val pairIds = pairs.map { it.first.id to it.second.id }
        assertEquals(2, pairIds.size)
        assertTrue(pairIds.all { it.first != "stairs" && it.second != "stairs" })
        assertTrue(pairIds.contains("dock" to "hall") || pairIds.contains("hall" to "dock"))
        assertTrue(pairIds.contains("hall" to "desk") || pairIds.contains("desk" to "hall"))
    }

    @Test
    fun confirmStartSummaryMentionsMeasuredLegsWatchAndDockingOnlyWhenReturnHome() {
        val withReturn = SavedRoute(id = 1, revision = 2, name = "Patrol", points = listOf(WorldPoint(300f, 100f)), returnHome = true)
        val textReturn = MapRoutesLogic.confirmStartSummaryLines(withReturn, 1200f).joinToString("\n").lowercase()
        assertTrue(textReturn.contains("direct measured legs"))
        assertTrue(textReturn.contains("visual docking handoff"))
        assertTrue(textReturn.contains("watch") && textReturn.contains("keep the area clear"))

        val noReturn = withReturn.copy(returnHome = false)
        val textNoReturn = MapRoutesLogic.confirmStartSummaryLines(noReturn, 800f).joinToString("\n").lowercase()
        assertTrue(textNoReturn.contains("direct measured legs"))
        assertFalse(textNoReturn.contains("visual docking handoff"))
        assertTrue(textNoReturn.contains("watch") && textNoReturn.contains("keep the area clear"))
    }

    @Test
    fun reconcileClearsStaleSelectionOnEpochOrRevisionChange() {
        val rev2 = SavedRoute(id = 1, revision = 2, name = "Window", points = listOf(WorldPoint(300f, 100f)))
        val previewedDraft = RouteDraftState()
            .loadSaved(rev2)
            .withPreview(listOf(WorldPoint(0f, 0f), WorldPoint(300f, 100f)), 316f)

        // Same epoch & same revision -> selection and dialog remain intact
        val sameJournal = JournalResponse(epoch = 5, routes = listOf(rev2))
        val unchanged = MapRoutesLogic.reconcileWithJournal(
            draft = previewedDraft,
            prevEpoch = 5,
            journal = sameJournal,
            pendingConfirmStart = rev2,
            pendingDelete = null,
            pinningLandmarkId = null,
        )
        assertEquals(1, unchanged.draft.editingRouteId)
        assertEquals(rev2, unchanged.pendingConfirmStart)
        assertNull(unchanged.staleNotice)

        // Revision bumped by another client -> clears draft and pending confirmation dialog
        val rev3 = rev2.copy(revision = 3)
        val bumpedJournal = JournalResponse(epoch = 5, routes = listOf(rev3))
        val onRevChange = MapRoutesLogic.reconcileWithJournal(
            draft = previewedDraft,
            prevEpoch = 5,
            journal = bumpedJournal,
            pendingConfirmStart = rev2,
            pendingDelete = rev2,
            pinningLandmarkId = null,
        )
        assertNull(onRevChange.draft.editingRouteId)
        assertTrue(onRevChange.draft.points.isEmpty())
        assertNull(onRevChange.pendingConfirmStart)
        assertNull(onRevChange.pendingDelete)
        assertNotNull(onRevChange.staleNotice)

        // Map epoch changed -> clears everything including landmark pin
        val newEpochJournal = JournalResponse(epoch = 6, routes = listOf(rev2))
        val onEpochChange = MapRoutesLogic.reconcileWithJournal(
            draft = previewedDraft,
            prevEpoch = 5,
            journal = newEpochJournal,
            pendingConfirmStart = rev2,
            pendingDelete = null,
            pinningLandmarkId = "hall",
        )
        assertNull(onEpochChange.draft.editingRouteId)
        assertNull(onEpochChange.pendingConfirmStart)
        assertNull(onEpochChange.pinningLandmarkId)
        assertTrue(onEpochChange.staleNotice!!.contains("epoch"))
    }

    @Test
    fun trailSplitsOnBreakBeforePoints() {
        val trail = listOf(
            WorldPoint(0f, 0f, breakBefore = false),
            WorldPoint(100f, 0f, breakBefore = false),
            WorldPoint(500f, 500f, breakBefore = true),
            WorldPoint(600f, 500f, breakBefore = false),
            WorldPoint(900f, 200f, breakBefore = true),
        )
        val segments = MapRoutesLogic.splitTrailSegments(trail)
        assertEquals(3, segments.size)
        assertEquals(2, segments[0].size)
        assertEquals(2, segments[1].size)
        assertEquals(1, segments[2].size)
        assertEquals(500f, segments[1][0].xMm, 1e-3f)
    }

    @Test
    fun mappedLandmarksExcludeSchematicOnlyAndDockCannotUnpin() {
        val dock = WalkthroughLandmark(id = "dock", label = "Charger", atS = 0f, x = 0.1f, y = 0.8f, kind = "dock", xMm = 0f, yMm = 0f)
        val hall = WalkthroughLandmark(id = "hall", label = "Hallway", atS = 26f, x = 0.4f, y = 0.2f, kind = "place", xMm = null, yMm = null)
        val stairs = WalkthroughLandmark(id = "stairs", label = "Stairs", atS = 45f, x = 0.9f, y = 0.5f, kind = "hazard", xMm = 1200f, yMm = null)
        val desk = WalkthroughLandmark(id = "desk", label = "Desk", atS = 14f, x = 0.5f, y = 0.4f, kind = "place", xMm = 450f, yMm = -120f)
        val landmarks = listOf(hall, dock, stairs, desk)

        val mapped = MapRoutesLogic.mappedLandmarks(landmarks)
        assertEquals(listOf("dock", "desk"), mapped.map { it.id })

        val ordered = MapRoutesLogic.orderedWalkthroughLandmarks(landmarks)
        assertEquals(listOf("dock", "desk", "hall", "stairs"), ordered.map { it.id })

        // Dock is always pre-pinned and cannot be unpinned; mapped non-dock can be unpinned
        assertTrue(dock.isDock)
        assertFalse(MapRoutesLogic.canUnpinLandmark(dock))
        assertTrue(MapRoutesLogic.canUnpinLandmark(desk))
        assertFalse(MapRoutesLogic.canUnpinLandmark(hall))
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
        // Square-root normalized travel intensity matching web: sqrt(100 / 400) = 0.5 -> 0.16 + 0.69 * 0.5 = 0.505
        assertEquals(0.505f, MapRoutesLogic.heatmapAlpha(100f, 400f), 1e-3f)
        // Low-traffic cell sqrt(16 / 400) = 0.2 -> 0.16 + 0.69 * 0.2 = 0.298
        assertEquals(0.298f, MapRoutesLogic.heatmapAlpha(16f, 400f), 1e-3f)

        assertEquals("450 mm", MapRoutesLogic.formatDistance(450f))
        assertEquals("1.23 m", MapRoutesLogic.formatDistance(1234f))
    }

    @Test
    fun legacyGotoConfirmationRequiresValidEpochAndClearSafetyChecks() {
        val onlineClear = StatusResponse(
            robot = RobotInfo(connected = true, esn = "deadbeef"),
            telemetry = TelemetryFrame(safetyTrip = "none"),
            battery = BatteryStatus(volts = 4.0f, reading = "held", warning = null),
            quietNow = false,
        )
        val mapEpoch2 = MapSummary(epoch = 2)
        val mapEpoch3 = MapSummary(epoch = 3)
        val mapLegacy = MapSummary(epoch = null)

        val target = PendingGotoTarget(xMm = 600f, yMm = -250f, mapEpoch = 2)
        assertTrue(MapRoutesLogic.isPendingGotoValidForMap(target, mapEpoch2))
        assertTrue(MapRoutesLogic.isPendingGotoValidForMap(target, mapLegacy))
        assertFalse(MapRoutesLogic.isPendingGotoValidForMap(target, mapEpoch3))
        assertFalse(MapRoutesLogic.isPendingGotoValidForMap(null, mapEpoch2))
        assertFalse(MapRoutesLogic.isPendingGotoValidForMap(PendingGotoTarget(Float.NaN, 0f, 2), mapEpoch2))

        // Unblocked when online, idle or charging, clear, and matching epoch
        assertNull(MapRoutesLogic.computeLegacyGotoBlockedReason(true, onlineClear))
        assertNull(MapRoutesLogic.computeLegacyGotoBlockedReason(true, onlineClear.copy(mode = "charging")))
        assertTrue(MapRoutesLogic.canConfirmLegacyGoto(target, mapEpoch2, true, onlineClear))
        assertTrue(MapRoutesLogic.canConfirmLegacyGoto(target, mapEpoch2, true, onlineClear.copy(mode = "charging")))
        assertFalse(MapRoutesLogic.canConfirmLegacyGoto(target, mapEpoch3, true, onlineClear))

        // Blocked on server unreachable, offline robot, busy modes, quiet hours, safety trip, or battery warning
        assertNotNull(MapRoutesLogic.computeLegacyGotoBlockedReason(false, onlineClear))
        assertNotNull(MapRoutesLogic.computeLegacyGotoBlockedReason(true, onlineClear.copy(robot = RobotInfo(connected = false))))
        val roamingStatus = onlineClear.copy(mode = "curious_roam")
        assertTrue(MapRoutesLogic.computeLegacyGotoBlockedReason(true, roamingStatus)!!.contains("curious_roam"))
        assertFalse(MapRoutesLogic.canConfirmLegacyGoto(target, mapEpoch2, true, roamingStatus))
        val dockingStatus = onlineClear.copy(mode = "dock")
        assertTrue(MapRoutesLogic.computeLegacyGotoBlockedReason(true, dockingStatus)!!.contains("dock"))
        assertFalse(MapRoutesLogic.canConfirmLegacyGoto(target, mapEpoch2, true, dockingStatus))
        val quietStatus = onlineClear.copy(quietNow = true)
        assertTrue(MapRoutesLogic.computeLegacyGotoBlockedReason(true, quietStatus)!!.lowercase().contains("quiet hours"))
        assertFalse(MapRoutesLogic.canConfirmLegacyGoto(target, mapEpoch2, true, quietStatus))

        val cliffStatus = onlineClear.copy(telemetry = TelemetryFrame(safetyTrip = "cliff"))
        assertTrue(MapRoutesLogic.computeLegacyGotoBlockedReason(true, cliffStatus)!!.contains("cliff"))

        val lowBattStatus = onlineClear.copy(battery = BatteryStatus(volts = 3.65f, reading = "held", warning = "low"))
        assertTrue(MapRoutesLogic.computeLegacyGotoBlockedReason(true, lowBattStatus)!!.contains("low"))
        assertFalse(MapRoutesLogic.canConfirmLegacyGoto(target, mapEpoch2, true, lowBattStatus))

        // Confirmation summary displays target meters, distance from pose, and watch/clear reminder
        val lines = MapRoutesLogic.confirmGotoSummaryLines(
            target = PendingGotoTarget(xMm = 300f, yMm = 400f, mapEpoch = 2),
            currentPose = Pose2D(xMm = 0f, yMm = 0f, yawRad = 0f),
        )
        val joined = lines.joinToString("\n").lowercase()
        assertTrue(joined.contains("0.30, 0.40"))
        assertTrue(joined.contains("500 mm"))
        assertTrue(joined.contains("watch") && joined.contains("keep the area clear"))

        // HTTP 200 ok:false must NOT claim Navigating or overwrite lastGotoTargetMm; ok:true persists it
        val prevTarget = 100f to 200f
        val rejected = MapRoutesLogic.resolveLegacyGotoResponse(
            previousTargetMm = prevTarget,
            requested = target,
            response = OkResponse(ok = false, error = "No path to target."),
        )
        assertFalse(rejected.accepted)
        assertEquals(prevTarget, rejected.targetMm)
        assertEquals("No path to target.", rejected.message)
        assertFalse(rejected.message.lowercase().contains("navigating"))

        val rejectedBlank = MapRoutesLogic.resolveLegacyGotoResponse(
            previousTargetMm = null,
            requested = target,
            response = OkResponse(ok = false, error = null),
        )
        assertFalse(rejectedBlank.accepted)
        assertNull(rejectedBlank.targetMm)
        assertEquals("Go To rejected", rejectedBlank.message)

        val accepted = MapRoutesLogic.resolveLegacyGotoResponse(
            previousTargetMm = prevTarget,
            requested = target,
            response = OkResponse(ok = true),
        )
        assertTrue(accepted.accepted)
        assertEquals(600f to -250f, accepted.targetMm)
        assertTrue(accepted.message.contains("Navigating to (0.60, -0.25) m"))
    }

    @Test
    fun quietHoursBlockerIsExplicitOnNewMapEvenWithoutLiveBlockedString() {
        val onlineClear = StatusResponse(
            robot = RobotInfo(connected = true, esn = "deadbeef"),
            telemetry = TelemetryFrame(safetyTrip = "none"),
            battery = BatteryStatus(volts = 4.0f, reading = "held", warning = null),
            quietNow = false,
        )
        val liveQuietOnly = JournalResponse(
            epoch = 2,
            live = JournalLiveStatus(connected = true, anchored = true, quiet = true, blocked = null),
        )
        assertTrue(MapRoutesLogic.isQuietHoursActive(onlineClear, liveQuietOnly))
        assertTrue(
            MapRoutesLogic.computeBlockedReason(true, onlineClear, liveQuietOnly)!!
                .lowercase()
                .contains("quiet hours are active"),
        )

        val liveQuietCode = JournalResponse(
            epoch = 2,
            live = JournalLiveStatus(connected = true, anchored = true, quiet = true, blocked = "quiet_hours"),
        )
        assertEquals(
            "Blocked: quiet hours are active",
            MapRoutesLogic.computeBlockedReason(true, onlineClear, liveQuietCode),
        )

        val statusQuietOnly = onlineClear.copy(quietNow = true)
        assertTrue(MapRoutesLogic.isQuietHoursActive(statusQuietOnly, null))
        assertEquals(
            "Blocked: quiet hours are active",
            MapRoutesLogic.computeBlockedReason(true, statusQuietOnly, null),
        )
    }
}
