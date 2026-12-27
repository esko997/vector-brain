package io.github.esko997.vectorbrain.data

import io.github.esko997.vectorbrain.protocol.JournalCell
import io.github.esko997.vectorbrain.protocol.SavedRoute
import io.github.esko997.vectorbrain.protocol.StatusResponse
import io.github.esko997.vectorbrain.protocol.WalkthroughLandmark
import io.github.esko997.vectorbrain.protocol.WorldPoint
import java.util.Locale

data class RouteDraftState(
    val editingRouteId: Int? = null,
    val name: String = "",
    val points: List<WorldPoint> = emptyList(),
    val returnHome: Boolean = true,
    val dirty: Boolean = false,
    val previewPath: List<WorldPoint> = emptyList(),
    val previewLengthMm: Float? = null,
) {
    val canSave: Boolean
        get() = name.trim().isNotEmpty() && points.size in 1..MapRoutesLogic.MAX_ROUTE_POINTS

    val canPreview: Boolean
        get() = points.size in 1..MapRoutesLogic.MAX_ROUTE_POINTS

    val hasSavedCleanRoute: Boolean
        get() = editingRouteId != null && !dirty && points.isNotEmpty()

    fun addPoint(xMm: Float, yMm: Float): RouteDraftState {
        if (points.size >= MapRoutesLogic.MAX_ROUTE_POINTS) return this
        return copy(
            points = points + WorldPoint(xMm = xMm, yMm = yMm),
            dirty = true,
            previewPath = emptyList(),
            previewLengthMm = null,
        )
    }

    fun undoLastPoint(): RouteDraftState {
        if (points.isEmpty()) return this
        return copy(
            points = points.dropLast(1),
            dirty = true,
            previewPath = emptyList(),
            previewLengthMm = null,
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
    )

    fun loadSaved(route: SavedRoute): RouteDraftState = RouteDraftState(
        editingRouteId = route.id,
        name = route.name,
        points = route.points,
        returnHome = route.returnHome,
        dirty = false,
        previewPath = emptyList(),
        previewLengthMm = null,
    )

    fun onSaved(route: SavedRoute): RouteDraftState = copy(
        editingRouteId = route.id,
        name = route.name,
        points = route.points,
        returnHome = route.returnHome,
        dirty = false,
    )

    fun withPreview(path: List<WorldPoint>, lengthMm: Float): RouteDraftState = copy(
        previewPath = path,
        previewLengthMm = lengthMm,
    )
}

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
     * or null if link and safety checks look clear. (Server still rechecks plan & safety on start.)
     */
    fun computeBlockedReason(
        serverReachable: Boolean,
        status: StatusResponse,
    ): String? {
        if (!serverReachable) return "Server unreachable"
        if (!status.robot.connected) return "Vector offline"
        val trip = status.telemetry.safetyTrip.trim().lowercase(Locale.US)
        if (trip.isNotEmpty() && trip != "none") {
            return "Blocked: safety trip ($trip)"
        }
        val warn = status.battery?.warning?.trim()?.lowercase(Locale.US)?.takeIf { it.isNotEmpty() }
        if (warn != null && warn != "low") {
            return "Blocked: battery warning ($warn)"
        }
        return null
    }

    fun canStartSavedRoute(
        route: SavedRoute?,
        draft: RouteDraftState,
        serverReachable: Boolean,
        status: StatusResponse,
    ): Boolean {
        if (route == null || route.id <= 0 || route.points.isEmpty()) return false
        if (computeBlockedReason(serverReachable, status) != null) return false
        // If starting the currently edited draft route, require clean saved state (no unsaved edits).
        if (draft.editingRouteId == route.id && draft.dirty) return false
        return true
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
