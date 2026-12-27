package io.github.esko997.vectorbrain.data

import io.github.esko997.vectorbrain.protocol.ActiveRouteStatus
import io.github.esko997.vectorbrain.protocol.JournalCell
import io.github.esko997.vectorbrain.protocol.JournalResponse
import io.github.esko997.vectorbrain.protocol.JournalStats
import io.github.esko997.vectorbrain.protocol.MapSummary
import io.github.esko997.vectorbrain.protocol.OkResponse
import io.github.esko997.vectorbrain.protocol.Pose2D
import io.github.esko997.vectorbrain.protocol.SavedRoute
import io.github.esko997.vectorbrain.protocol.StatusResponse
import io.github.esko997.vectorbrain.protocol.WalkthroughLandmark
import io.github.esko997.vectorbrain.protocol.WorldPoint
import java.util.Locale
import kotlin.math.hypot
import kotlin.math.sqrt

data class PendingGotoTarget(
    val xMm: Float,
    val yMm: Float,
    val mapEpoch: Int? = null,
)

data class LegacyGotoOutcome(
    val accepted: Boolean,
    val targetMm: Pair<Float, Float>?,
    val message: String,
)

data class RouteDraftState(
    val editingRouteId: Int? = null,
    val editingRouteRevision: Int? = null,
    val name: String = "",
    val points: List<WorldPoint> = emptyList(),
    val returnHome: Boolean = true,
    val dirty: Boolean = false,
    val previewPath: List<WorldPoint> = emptyList(),
    val previewLengthMm: Float? = null,
    val previewedForRouteId: Int? = null,
    val previewedForRevision: Int? = null,
) {
    val canSave: Boolean
        get() = name.trim().isNotEmpty() &&
            points.size in 1..MapRoutesLogic.MAX_ROUTE_POINTS &&
            (editingRouteId == null || editingRouteRevision != null)

    val canPreview: Boolean
        get() = points.size in 1..MapRoutesLogic.MAX_ROUTE_POINTS

    val hasSavedCleanRoute: Boolean
        get() = editingRouteId != null && editingRouteRevision != null && !dirty && points.isNotEmpty()

    val hasVisiblePreviewForCurrentSavedRoute: Boolean
        get() = hasSavedCleanRoute &&
            previewPath.isNotEmpty() &&
            previewedForRouteId == editingRouteId &&
            previewedForRevision == editingRouteRevision

    fun hasVisiblePreviewFor(route: SavedRoute): Boolean =
        hasVisiblePreviewForCurrentSavedRoute &&
            editingRouteId == route.id &&
            editingRouteRevision == route.revision

    fun addPoint(xMm: Float, yMm: Float): RouteDraftState {
        if (points.size >= MapRoutesLogic.MAX_ROUTE_POINTS) return this
        return copy(
            points = points + WorldPoint(xMm = xMm, yMm = yMm),
            dirty = true,
            previewPath = emptyList(),
            previewLengthMm = null,
            previewedForRouteId = null,
            previewedForRevision = null,
        )
    }

    fun undoLastPoint(): RouteDraftState {
        if (points.isEmpty()) return this
        return copy(
            points = points.dropLast(1),
            dirty = true,
            previewPath = emptyList(),
            previewLengthMm = null,
            previewedForRouteId = null,
            previewedForRevision = null,
        )
    }

    fun movePointUp(index: Int): RouteDraftState {
        if (index <= 0 || index >= points.size) return this
        val next = points.toMutableList()
        val tmp = next[index - 1]
        next[index - 1] = next[index]
        next[index] = tmp
        return copy(
            points = next,
            dirty = true,
            previewPath = emptyList(),
            previewLengthMm = null,
            previewedForRouteId = null,
            previewedForRevision = null,
        )
    }

    fun movePointDown(index: Int): RouteDraftState {
        if (index < 0 || index >= points.size - 1) return this
        val next = points.toMutableList()
        val tmp = next[index + 1]
        next[index + 1] = next[index]
        next[index] = tmp
        return copy(
            points = next,
            dirty = true,
            previewPath = emptyList(),
            previewLengthMm = null,
            previewedForRouteId = null,
            previewedForRevision = null,
        )
    }

    fun removePointAt(index: Int): RouteDraftState {
        if (index < 0 || index >= points.size) return this
        val next = points.toMutableList()
        next.removeAt(index)
        return copy(
            points = next,
            dirty = true,
            previewPath = emptyList(),
            previewLengthMm = null,
            previewedForRouteId = null,
            previewedForRevision = null,
        )
    }

    fun clearAll(): RouteDraftState = RouteDraftState(returnHome = returnHome)

    fun withName(newName: String): RouteDraftState = copy(
        name = newName,
        dirty = editingRouteId != null || newName.isNotEmpty() || points.isNotEmpty(),
    )

    fun withReturnHome(newReturnHome: Boolean): RouteDraftState = copy(
        returnHome = newReturnHome,
        dirty = true,
        previewPath = emptyList(),
        previewLengthMm = null,
        previewedForRouteId = null,
        previewedForRevision = null,
    )

    fun loadSaved(route: SavedRoute): RouteDraftState = RouteDraftState(
        editingRouteId = route.id,
        editingRouteRevision = route.revision,
        name = route.name,
        points = route.points,
        returnHome = route.returnHome,
        dirty = false,
        previewPath = emptyList(),
        previewLengthMm = null,
        previewedForRouteId = null,
        previewedForRevision = null,
    )

    fun onSaved(route: SavedRoute): RouteDraftState {
        val sameGeometry = points == route.points && returnHome == route.returnHome && previewPath.isNotEmpty()
        return copy(
            editingRouteId = route.id,
            editingRouteRevision = route.revision,
            name = route.name,
            points = route.points,
            returnHome = route.returnHome,
            dirty = false,
            previewPath = if (sameGeometry) previewPath else emptyList(),
            previewLengthMm = if (sameGeometry) previewLengthMm else null,
            previewedForRouteId = if (sameGeometry) route.id else null,
            previewedForRevision = if (sameGeometry) route.revision else null,
        )
    }

    fun withPreview(path: List<WorldPoint>, lengthMm: Float): RouteDraftState = copy(
        previewPath = path,
        previewLengthMm = lengthMm,
        previewedForRouteId = if (hasSavedCleanRoute) editingRouteId else null,
        previewedForRevision = if (hasSavedCleanRoute) editingRouteRevision else null,
    )
}

data class JournalReconcileResult(
    val draft: RouteDraftState,
    val pendingConfirmStart: SavedRoute?,
    val pendingDelete: SavedRoute?,
    val pinningLandmarkId: String?,
    val staleNotice: String?,
)

object MapRoutesLogic {
    const val MAX_ROUTE_POINTS = 32

    /**
     * Returns ONLY landmarks with measured (x_mm, y_mm) coordinates suitable for overlay on the
     * occupancy grid. Schematic normalized (x, y) coordinates are strictly excluded from motion
     * and measured-grid placement.
     */
    fun mappedLandmarks(landmarks: List<WalkthroughLandmark>): List<WalkthroughLandmark> =
        landmarks.filter { lm ->
            val x = lm.xMm
            val y = lm.yMm
            x != null && y != null && x.isFinite() && y.isFinite()
        }

    /**
     * Orders walkthrough landmarks along their walkthrough sequence (`at_s`).
     */
    fun orderedWalkthroughLandmarks(landmarks: List<WalkthroughLandmark>): List<WalkthroughLandmark> =
        landmarks.sortedBy { it.atS }

    /**
     * Dock is always pre-pinned and cannot be unpinned.
     */
    fun canUnpinLandmark(landmark: WalkthroughLandmark): Boolean =
        landmark.isMapped && !landmark.isDock

    /**
     * Resolves unique undirected schematic link edges from `WalkthroughLandmark.links`,
     * strictly excluding any edge that connects to or from a hazard landmark.
     */
    fun schematicLinkPairs(
        landmarks: List<WalkthroughLandmark>,
    ): List<Pair<WalkthroughLandmark, WalkthroughLandmark>> {
        if (landmarks.isEmpty()) return emptyList()
        val byId = landmarks.associateBy { it.id }
        val seen = mutableSetOf<Pair<String, String>>()
        val result = mutableListOf<Pair<WalkthroughLandmark, WalkthroughLandmark>>()
        for (src in landmarks) {
            if (src.id.isBlank() || src.isHazard) continue
            for (targetId in src.links) {
                if (targetId.isBlank() || targetId == src.id) continue
                val dst = byId[targetId] ?: continue
                if (dst.isHazard) continue
                val key = if (src.id <= dst.id) src.id to dst.id else dst.id to src.id
                if (seen.add(key)) {
                    result.add(src to dst)
                }
            }
        }
        return result
    }

    /**
     * Returns true when both MapSummary and JournalResponse report an epoch and they differ,
     * preventing mismatched occupancy-grid and journal overlays from being joined.
     * Older servers omitting MapSummary.epoch (null) are treated as compatible (false).
     */
    fun isMapJournalEpochMismatch(map: MapSummary?, journal: JournalResponse?): Boolean {
        val mapEpoch = map?.epoch ?: return false
        val journalEpoch = journal?.epoch ?: return false
        return mapEpoch != journalEpoch
    }

    /**
     * Splits a trail into contiguous polyline segments, skipping the connecting line into any
     * point marked with `breakBefore = true`.
     */
    fun splitTrailSegments(trail: List<WorldPoint>): List<List<WorldPoint>> {
        if (trail.isEmpty()) return emptyList()
        val segments = mutableListOf<MutableList<WorldPoint>>()
        var current = mutableListOf<WorldPoint>()
        for (pt in trail) {
            if (pt.breakBefore && current.isNotEmpty()) {
                segments.add(current)
                current = mutableListOf()
            }
            current.add(pt)
        }
        if (current.isNotEmpty()) {
            segments.add(current)
        }
        return segments
    }

    /**
     * Reconciles local route selection, preview, confirmation dialogs, and landmark pinning
     * against a freshly fetched journal snapshot so stale epoch/revision state is cleared.
     */
    fun reconcileWithJournal(
        draft: RouteDraftState,
        prevEpoch: Int?,
        journal: JournalResponse,
        pendingConfirmStart: SavedRoute?,
        pendingDelete: SavedRoute?,
        pinningLandmarkId: String?,
    ): JournalReconcileResult {
        if (prevEpoch != null && prevEpoch != journal.epoch) {
            val hadSelection = draft.editingRouteId != null ||
                draft.points.isNotEmpty() ||
                pendingConfirmStart != null ||
                pendingDelete != null ||
                pinningLandmarkId != null
            return JournalReconcileResult(
                draft = RouteDraftState(returnHome = draft.returnHome),
                pendingConfirmStart = null,
                pendingDelete = null,
                pinningLandmarkId = null,
                staleNotice = if (hadSelection) {
                    "Map epoch changed ($prevEpoch → ${journal.epoch}); cleared stale selection."
                } else {
                    null
                },
            )
        }

        var nextDraft = draft
        var nextConfirm = pendingConfirmStart
        var nextDelete = pendingDelete
        var notice: String? = null

        val routesById = journal.routes.associateBy { it.id }

        if (draft.editingRouteId != null) {
            val serverRoute = routesById[draft.editingRouteId]
            if (serverRoute == null) {
                notice = "Saved route '${draft.name}' (#${draft.editingRouteId}) was deleted on the server; selection cleared."
                nextDraft = RouteDraftState(returnHome = draft.returnHome)
            } else if (draft.editingRouteRevision != null && serverRoute.revision != draft.editingRouteRevision) {
                notice = "Route '${serverRoute.name}' (#${serverRoute.id}) changed on server (rev ${draft.editingRouteRevision} → ${serverRoute.revision}); reload and preview before running."
                nextDraft = RouteDraftState(returnHome = draft.returnHome)
            }
        }

        if (nextConfirm != null) {
            val serverRoute = routesById[nextConfirm.id]
            if (serverRoute == null || serverRoute.revision != nextConfirm.revision) {
                if (notice == null) {
                    notice = "Route '${nextConfirm.name}' changed before confirmation; please reload and preview."
                }
                nextConfirm = null
            }
        }

        if (nextDelete != null) {
            val serverRoute = routesById[nextDelete.id]
            if (serverRoute == null || serverRoute.revision != nextDelete.revision) {
                if (notice == null) {
                    notice = "Route '${nextDelete.name}' changed on server; delete cancelled."
                }
                nextDelete = null
            }
        }

        val nextPin = pinningLandmarkId?.takeIf { id ->
            val lm = journal.landmarks.firstOrNull { it.id == id }
            lm != null && !lm.isDock
        }

        return JournalReconcileResult(
            draft = nextDraft,
            pendingConfirmStart = nextConfirm,
            pendingDelete = nextDelete,
            pinningLandmarkId = nextPin,
            staleNotice = notice,
        )
    }

    /**
     * Computes square-root normalized heatmap overlay alpha in [0.16, 0.85] (0f when value <= 0),
     * matching web `Math.sqrt(value / maximum)` intensity scaling so low-traffic cells stay visible.
     */
    fun heatmapAlpha(value: Float, maxValue: Float): Float {
        if (value <= 0f || maxValue <= 0f) return 0f
        val norm = sqrt((value / maxValue).coerceIn(0f, 1f).toDouble()).toFloat()
        return 0.16f + 0.69f * norm
    }

    /**
     * Succinct explanation for unlocated travel and incidents when present:
     * unlocated travel and stuck incidents still count toward totals, but are omitted from the heatmap.
     */
    fun unlocatedCoverageSummary(stats: JournalStats?): String? {
        if (stats == null) return null
        val travel = stats.unlocatedTravelMm.takeIf { it.isFinite() && it > 0f } ?: 0f
        val stuck = stats.unlocatedStuck.coerceAtLeast(0)
        if (travel <= 0f && stuck <= 0) return null
        return "Unlocated: ${formatDistance(travel)} travel, $stuck stuck — counted in totals, omitted from heatmap."
    }

    fun shouldShowStopBanner(
        active: ActiveRouteStatus?,
        routeStartUncertain: Boolean,
        journalRefreshFailed: Boolean,
    ): Boolean = active != null || routeStartUncertain || journalRefreshFailed

    fun maxTravelMetric(cells: List<JournalCell>): Float =
        cells.maxOfOrNull { travelMetric(it) } ?: 0f

    fun travelMetric(cell: JournalCell): Float =
        if (cell.travelMm > 0f) cell.travelMm else cell.visits.toFloat()

    fun maxStuckCount(cells: List<JournalCell>): Int =
        cells.maxOfOrNull { it.stuck } ?: 0

    fun isQuietHoursActive(status: StatusResponse, journal: JournalResponse? = null): Boolean =
        journal?.live?.quiet == true || status.quietNow

    /**
     * Returns true when a staged legacy Go To target has finite coordinates and matches the
     * currently displayed map epoch (when both report an epoch).
     */
    fun isPendingGotoValidForMap(pending: PendingGotoTarget?, map: MapSummary?): Boolean {
        if (pending == null) return false
        if (!pending.xMm.isFinite() || !pending.yMm.isFinite()) return false
        val pendingEpoch = pending.mapEpoch
        val currentEpoch = map?.epoch
        if (pendingEpoch != null && currentEpoch != null && pendingEpoch != currentEpoch) {
            return false
        }
        return true
    }

    /**
     * Returns a human-readable blocker if legacy map Go To should not move Vector right now,
     * or null when link, mode (idle/charging), quiet hours, safety, and battery checks are clear.
     */
    fun computeLegacyGotoBlockedReason(
        serverReachable: Boolean,
        status: StatusResponse,
    ): String? {
        if (!serverReachable) return "Server unreachable"
        if (!status.robot.connected) return "Vector offline"
        val mode = status.mode.trim().lowercase(Locale.US)
        if (mode.isNotEmpty() && mode != "idle" && mode != "charging") {
            return "Blocked: busy (${status.mode.trim()})"
        }
        if (status.quietNow) return "Blocked: quiet hours are active"
        val trip = status.telemetry.safetyTrip.trim().lowercase(Locale.US)
        if (trip.isNotEmpty() && trip != "none") {
            return "Blocked: safety trip ($trip)"
        }
        val warn = status.battery?.warning?.trim()?.lowercase(Locale.US)?.takeIf { it.isNotEmpty() }
        if (warn != null) {
            return "Blocked: battery warning ($warn)"
        }
        return null
    }

    /**
     * Resolves an HTTP 200 POST /api/goto response: only persists the target and reports
     * navigation when `response.ok == true`; on `ok == false`, keeps `previousTargetMm`
     * unchanged and surfaces the server error.
     */
    fun resolveLegacyGotoResponse(
        previousTargetMm: Pair<Float, Float>?,
        requested: PendingGotoTarget,
        response: OkResponse,
    ): LegacyGotoOutcome = if (response.ok) {
        LegacyGotoOutcome(
            accepted = true,
            targetMm = requested.xMm to requested.yMm,
            message = "Navigating to (${String.format(Locale.US, "%.2f", requested.xMm / 1000f)}, ${String.format(Locale.US, "%.2f", requested.yMm / 1000f)}) m",
        )
    } else {
        LegacyGotoOutcome(
            accepted = false,
            targetMm = previousTargetMm,
            message = response.error?.trim()?.takeIf { it.isNotEmpty() } ?: "Go To rejected",
        )
    }

    fun canConfirmLegacyGoto(
        pending: PendingGotoTarget?,
        map: MapSummary?,
        serverReachable: Boolean,
        status: StatusResponse,
    ): Boolean = isPendingGotoValidForMap(pending, map) &&
        computeLegacyGotoBlockedReason(serverReachable, status) == null

    fun confirmGotoSummaryLines(
        target: PendingGotoTarget,
        currentPose: Pose2D? = null,
    ): List<String> {
        val lines = mutableListOf<String>()
        val tx = String.format(Locale.US, "%.2f", target.xMm / 1000f)
        val ty = String.format(Locale.US, "%.2f", target.yMm / 1000f)
        lines.add("Send Vector to ($tx, $ty) m?")
        if (currentPose != null && currentPose.xMm.isFinite() && currentPose.yMm.isFinite()) {
            val distMm = hypot(target.xMm - currentPose.xMm, target.yMm - currentPose.yMm)
            lines.add("Straight-line distance: ${formatDistance(distMm)}")
        }
        lines.add("Vector will drive toward this map point. Please watch Vector and keep the area clear.")
        return lines
    }

    /**
     * Returns a human-readable blocker if Vector should not start a saved route right now,
     * or null if link, refresh, storage, epoch, quiet-hours, and safety checks look clear. (Server still rechecks plan & safety on start.)
     * Note: saves and STOP remain available regardless of start blockers.
     */
    fun computeBlockedReason(
        serverReachable: Boolean,
        status: StatusResponse,
        journal: JournalResponse? = null,
        map: MapSummary? = null,
        journalRefreshFailed: Boolean = false,
    ): String? {
        if (!serverReachable) return "Server unreachable"
        if (!status.robot.connected) return "Vector offline"
        if (journalRefreshFailed) {
            return "Blocked: journal refresh failed — waiting for a fresh update"
        }
        val storageErr = journal?.storageError?.trim()?.takeIf { it.isNotEmpty() }
        if (storageErr != null) {
            return "Blocked: storage error ($storageErr)"
        }
        val liveBlocked = journal?.live?.blocked?.trim()?.takeIf { it.isNotEmpty() }
        if (liveBlocked != null) {
            return if (liveBlocked.lowercase(Locale.US).contains("quiet")) {
                "Blocked: quiet hours are active"
            } else {
                "Blocked: $liveBlocked"
            }
        }
        if (isQuietHoursActive(status, journal)) {
            return "Blocked: quiet hours are active"
        }
        if (journal?.live != null && !journal.live.connected) {
            return "Blocked: robot not connected to journal"
        }
        if (isMapJournalEpochMismatch(map, journal)) {
            return "Blocked: map epoch (${map?.epoch}) differs from journal epoch (${journal?.epoch})"
        }
        val trip = status.telemetry.safetyTrip.trim().lowercase(Locale.US)
        if (trip.isNotEmpty() && trip != "none") {
            return "Blocked: safety trip ($trip)"
        }
        val warn = status.battery?.warning?.trim()?.lowercase(Locale.US)?.takeIf { it.isNotEmpty() }
        if (warn != null) {
            return "Blocked: battery warning ($warn)"
        }
        return null
    }

    /**
     * Requires the exact saved route (id + revision) to be loaded cleanly, visibly previewed on
     * the map, and clear of link/refresh/storage/epoch/safety/battery blocks before confirmation can proceed.
     */
    fun canStartSavedRoute(
        route: SavedRoute?,
        draft: RouteDraftState,
        serverReachable: Boolean,
        status: StatusResponse,
        journal: JournalResponse? = null,
        map: MapSummary? = null,
        journalRefreshFailed: Boolean = false,
    ): Boolean {
        if (route == null || route.id <= 0 || route.points.isEmpty()) return false
        if (computeBlockedReason(serverReachable, status, journal, map, journalRefreshFailed) != null) return false
        return draft.hasVisiblePreviewFor(route)
    }

    /**
     * Builds operator confirmation lines for starting a saved route: mentions direct measured legs,
     * mentions visual docking handoff ONLY when `returnHome` is true, and asks the operator to
     * watch Vector and keep the area clear.
     */
    fun confirmStartSummaryLines(route: SavedRoute, previewLengthMm: Float?): List<String> {
        val lines = mutableListOf<String>()
        lines.add("Start saved route \"${route.name}\" (#${route.id} · rev ${route.revision})?")
        val returnText = if (route.returnHome) "Yes" else "No"
        lines.add("Waypoints: ${route.points.size} · Return home: $returnText")
        if (previewLengthMm != null) {
            lines.add("Previewed path distance: ${formatDistance(previewLengthMm)}")
        }
        if (route.returnHome) {
            lines.add("Vector will drive direct measured legs between waypoints, then return with visual docking handoff.")
        } else {
            lines.add("Vector will drive direct measured legs between waypoints and stop at the final point.")
        }
        lines.add("Please watch Vector during the run and keep the area clear. Server verifies rev ${route.revision} and rechecks planning and safety.")
        return lines
    }

    fun formatDistance(mm: Float): String {
        if (!mm.isFinite()) return "--"
        return if (mm >= 1000f) {
            String.format(Locale.US, "%.2f m", mm / 1000f)
        } else {
            String.format(Locale.US, "%.0f mm", mm)
        }
    }
}
