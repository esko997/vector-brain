package io.github.esko997.vectorbrain.data

import io.github.esko997.vectorbrain.protocol.JournalCell
import io.github.esko997.vectorbrain.protocol.JournalResponse
import io.github.esko997.vectorbrain.protocol.MapSummary
import io.github.esko997.vectorbrain.protocol.SavedRoute
import io.github.esko997.vectorbrain.protocol.StatusResponse
import io.github.esko997.vectorbrain.protocol.WalkthroughLandmark
import io.github.esko997.vectorbrain.protocol.WorldPoint
import java.util.Locale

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
     * Computes normalized heatmap overlay alpha in [0.16, 0.85] (0f when value <= 0).
     */
    fun heatmapAlpha(value: Float, maxValue: Float): Float {
        if (value <= 0f || maxValue <= 0f) return 0f
        val ratio = (value / maxValue).coerceIn(0f, 1f)
        return 0.16f + 0.69f * ratio
    }

    fun maxTravelMetric(cells: List<JournalCell>): Float =
        cells.maxOfOrNull { travelMetric(it) } ?: 0f

    fun travelMetric(cell: JournalCell): Float =
        if (cell.travelMm > 0f) cell.travelMm else cell.visits.toFloat()

    fun maxStuckCount(cells: List<JournalCell>): Int =
        cells.maxOfOrNull { it.stuck } ?: 0

    /**
     * Returns a human-readable blocker if Vector should not start a saved route right now,
     * or null if link, storage, epoch, and safety checks look clear. (Server still rechecks plan & safety on start.)
     * Note: saves and STOP remain available regardless of start blockers.
     */
    fun computeBlockedReason(
        serverReachable: Boolean,
        status: StatusResponse,
        journal: JournalResponse? = null,
        map: MapSummary? = null,
    ): String? {
        if (!serverReachable) return "Server unreachable"
        if (!status.robot.connected) return "Vector offline"
        val storageErr = journal?.storageError?.trim()?.takeIf { it.isNotEmpty() }
        if (storageErr != null) {
            return "Blocked: storage error ($storageErr)"
        }
        val liveBlocked = journal?.live?.blocked?.trim()?.takeIf { it.isNotEmpty() }
        if (liveBlocked != null) {
            return "Blocked: $liveBlocked"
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
     * the map, and clear of link/storage/epoch/safety/battery blocks before confirmation can proceed.
     */
    fun canStartSavedRoute(
        route: SavedRoute?,
        draft: RouteDraftState,
        serverReachable: Boolean,
        status: StatusResponse,
        journal: JournalResponse? = null,
        map: MapSummary? = null,
    ): Boolean {
        if (route == null || route.id <= 0 || route.points.isEmpty()) return false
        if (computeBlockedReason(serverReachable, status, journal, map) != null) return false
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
