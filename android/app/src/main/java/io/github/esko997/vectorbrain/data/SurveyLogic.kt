package io.github.esko997.vectorbrain.data

import io.github.esko997.vectorbrain.protocol.JournalResponse
import io.github.esko997.vectorbrain.protocol.SurveyResponse
import io.github.esko997.vectorbrain.protocol.SurveyTrip
import io.github.esko997.vectorbrain.protocol.SurveyView
import java.util.Locale
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.sin

data class ProjectedRangePoint(
    val id: String,
    val tripId: Long,
    val view: SurveyView,
    val endpointXMm: Float,
    val endpointYMm: Float,
    val tripsWithin30Mm: Int,
)

enum class TripReturnState {
    Measured,
    Interrupted,
    Pending,
    Unknown,
}

data class TripReturnSummary(
    val tripId: Long,
    val viewCount: Int,
    val departedMs: Long?,
    val state: TripReturnState,
    val headline: String,
    val detail: String,
    val magnitudeMm: Float? = null,
    val dxMm: Float? = null,
    val dyMm: Float? = null,
    val dyawDeg: Float? = null,
    val samplingEndReason: String? = null,
    val returnReason: String? = null,
)

object SurveyLogic {
    const val COMPARISON_RADIUS_MM = 30f
    const val MIN_OFFSET_MM = -40f
    const val MAX_OFFSET_MM = 80f

    /**
     * Guards against stale or mismatched `/api/survey` responses by checking version,
     * epoch, window, and `since_ms` against the currently displayed journal snapshot.
     */
    fun isSurveyMatchingJournal(
        survey: SurveyResponse?,
        journal: JournalResponse?,
        expectedWindow: String,
    ): Boolean {
        if (survey == null || journal == null) return false
        if (survey.version != 1) return false
        if (journal.window != expectedWindow) return false
        return survey.epoch == journal.epoch &&
            survey.window == journal.window &&
            survey.sinceMs == journal.sinceMs
    }

    /**
     * Projects read-only proximity endpoints at an optional display forward offset and counts
     * distinct departures (trips) within the 30 mm comparison radius. All views from the same
     * trip contribute a single vote. Display offset never alters navigation or raw measurements.
     */
    fun projectEndpoints(
        trips: List<SurveyTrip>,
        forwardOffsetMm: Float = 0f,
        onlyRepeated: Boolean = false,
    ): List<ProjectedRangePoint> {
        val bias = if (forwardOffsetMm.isFinite()) {
            forwardOffsetMm.coerceIn(MIN_OFFSET_MM, MAX_OFFSET_MM)
        } else {
            0f
        }
        data class RawProjected(
            val id: String,
            val tripId: Long,
            val view: SurveyView,
            val xMm: Float,
            val yMm: Float,
            val ix: Int,
            val iy: Int,
        )

        val cells = HashMap<Long, MutableList<RawProjected>>()
        val all = ArrayList<RawProjected>()
        fun cellKey(ix: Int, iy: Int): Long = (ix.toLong() shl 32) or (iy.toLong() and 0xffffffffL)

        for (trip in trips) {
            trip.views.forEachIndexed { idx, view ->
                if (!view.xMm.isFinite() || !view.yMm.isFinite() || !view.yawRad.isFinite() || view.rangeMm <= 0) {
                    return@forEachIndexed
                }
                val d = view.rangeMm.toFloat() + bias
                val ex = view.xMm + d * cos(view.yawRad.toDouble()).toFloat()
                val ey = view.yMm + d * sin(view.yawRad.toDouble()).toFloat()
                if (!ex.isFinite() || !ey.isFinite()) return@forEachIndexed
                val ix = floor(ex / COMPARISON_RADIUS_MM).toInt()
                val iy = floor(ey / COMPARISON_RADIUS_MM).toInt()
                val p = RawProjected(
                    id = "${trip.id}/$idx",
                    tripId = trip.id,
                    view = view,
                    xMm = ex,
                    yMm = ey,
                    ix = ix,
                    iy = iy,
                )
                cells.getOrPut(cellKey(ix, iy)) { ArrayList() }.add(p)
                all.add(p)
            }
        }

        val rSq = COMPARISON_RADIUS_MM * COMPARISON_RADIUS_MM
        val result = ArrayList<ProjectedRangePoint>(all.size)
        for (p in all) {
            val seenTrips = HashSet<Long>()
            seenTrips.add(p.tripId)
            for (dx in -1..1) {
                for (dy in -1..1) {
                    val bucket = cells[cellKey(p.ix + dx, p.iy + dy)] ?: continue
                    for (q in bucket) {
                        if (q.tripId !in seenTrips) {
                            val ddx = q.xMm - p.xMm
                            val ddy = q.yMm - p.yMm
                            if (ddx * ddx + ddy * ddy <= rSq) {
                                seenTrips.add(q.tripId)
                            }
                        }
                    }
                }
            }
            val count = seenTrips.size
            if (!onlyRepeated || count >= 2) {
                result.add(
                    ProjectedRangePoint(
                        id = p.id,
                        tripId = p.tripId,
                        view = p.view,
                        endpointXMm = p.xMm,
                        endpointYMm = p.yMm,
                        tripsWithin30Mm = count,
                    ),
                )
            }
        }
        return result
    }

    /**
     * Returns true ONLY when the trip matches the brain's measuredReturn rule:
     * `return_check.reason == "settled_contact"` with all three explicit finite
     * `dx_mm`, `dy_mm`, and `dyaw_rad` values.
     */
    fun isMeasuredReturnTrip(trip: SurveyTrip): Boolean =
        summarizeTrip(trip).state == TripReturnState.Measured

    /**
     * Filters projected endpoints AFTER all-window distinct trip counts (`tripsWithin30Mm`)
     * have already been computed across every trip in the window, retaining all-window support.
     */
    fun filterProjectedPoints(
        allWindowPoints: List<ProjectedRangePoint>,
        trips: List<SurveyTrip>,
        onlyRepeated: Boolean = false,
        onlyMeasuredTrips: Boolean = false,
        selectedTripId: Long? = null,
    ): List<ProjectedRangePoint> {
        val measuredIds = if (onlyMeasuredTrips) {
            trips.asSequence().filter { isMeasuredReturnTrip(it) }.map { it.id }.toSet()
        } else {
            null
        }
        return allWindowPoints.filter { pt ->
            (!onlyRepeated || pt.tripsWithin30Mm >= 2) &&
                (measuredIds == null || pt.tripId in measuredIds) &&
                (selectedTripId == null || pt.tripId == selectedTripId)
        }
    }

    fun filterTrips(
        trips: List<SurveyTrip>,
        onlyMeasuredTrips: Boolean,
    ): List<SurveyTrip> = if (onlyMeasuredTrips) {
        trips.filter { isMeasuredReturnTrip(it) }
    } else {
        trips
    }

    /**
     * Summarizes a retained survey trip's optional `status` (commit c45fa23 shape) strictly
     * matching the brain's measuredReturn rule:
     * - ONLY `return_check.reason == "settled_contact"` AND explicit finite `dx_mm`, `dy_mm`,
     *   and `dyaw_rad` count as `Measured`.
     * - Any non-`settled_contact` return reason is `Interrupted` and never displays a stale residual.
     * - Missing/incomplete residuals under `settled_contact` or missing `status` are `Unknown`.
     */
    fun summarizeTrip(trip: SurveyTrip): TripReturnSummary {
        val status = trip.status
        val samplingReason = status?.samplingEnd?.reason?.trim()?.takeIf { it.isNotEmpty() }
        val returnCheck = status?.returnCheck
        val returnReason = returnCheck?.reason?.trim()?.takeIf { it.isNotEmpty() }

        if (status == null) {
            return TripReturnSummary(
                tripId = trip.id,
                viewCount = trip.views.size,
                departedMs = null,
                state = TripReturnState.Unknown,
                headline = "Return status unknown",
                detail = "No trip return status recorded.",
            )
        }

        if (returnCheck == null) {
            val detail = if (samplingReason != null) {
                "Sampling ended (${formatReason(samplingReason)}); awaiting settled contact."
            } else {
                "Awaiting settled dock contact."
            }
            return TripReturnSummary(
                tripId = trip.id,
                viewCount = trip.views.size,
                departedMs = status.departedMs.takeIf { it > 0L },
                state = TripReturnState.Pending,
                headline = "Return pending",
                detail = detail,
                samplingEndReason = samplingReason,
            )
        }

        if (returnReason == "settled_contact") {
            val residual = returnCheck.residual
            val dx = residual?.dxMm
            val dy = residual?.dyMm
            val dyaw = residual?.dyawRad
            if (dx != null && dy != null && dyaw != null &&
                dx.isFinite() && dy.isFinite() && dyaw.isFinite()
            ) {
                val mag = hypot(dx.toDouble(), dy.toDouble()).toFloat()
                val yawDeg = Math.toDegrees(dyaw.toDouble()).toFloat()
                val magText = String.format(Locale.US, "%.0f", mag)
                val dxText = formatSignedMm(dx)
                val dyText = formatSignedMm(dy)
                val yawText = formatSignedDeg(yawDeg)
                val endPart = samplingReason?.let { " · ended: ${formatReason(it)}" } ?: ""
                return TripReturnSummary(
                    tripId = trip.id,
                    viewCount = trip.views.size,
                    departedMs = status.departedMs.takeIf { it > 0L },
                    state = TripReturnState.Measured,
                    headline = "Estimated offset at contact: $magText mm (dx $dxText, dy $dyText mm · yaw $yawText°)",
                    detail = "Pose at first contact$endPart · includes slip & contact footprint; does not verify docking or charge.",
                    magnitudeMm = mag,
                    dxMm = dx,
                    dyMm = dy,
                    dyawDeg = yawDeg,
                    samplingEndReason = samplingReason,
                    returnReason = returnReason,
                )
            }
            return TripReturnSummary(
                tripId = trip.id,
                viewCount = trip.views.size,
                departedMs = status.departedMs.takeIf { it > 0L },
                state = TripReturnState.Unknown,
                headline = "Return status unknown",
                detail = "Settled contact lacked complete dx/dy/yaw offset.",
                samplingEndReason = samplingReason,
                returnReason = returnReason,
            )
        }

        if (returnReason != null) {
            val endPart = samplingReason?.let { "Ended: ${formatReason(it)} · " } ?: ""
            return TripReturnSummary(
                tripId = trip.id,
                viewCount = trip.views.size,
                departedMs = status.departedMs.takeIf { it > 0L },
                state = TripReturnState.Interrupted,
                headline = "Interrupted (${formatReason(returnReason)})",
                detail = "${endPart}No contact offset recorded.",
                samplingEndReason = samplingReason,
                returnReason = returnReason,
            )
        }

        return TripReturnSummary(
            tripId = trip.id,
            viewCount = trip.views.size,
            departedMs = status.departedMs.takeIf { it > 0L },
            state = TripReturnState.Unknown,
            headline = "Return status unknown",
            detail = "No return reason or complete contact offset recorded.",
            samplingEndReason = samplingReason,
        )
    }

    fun formatReason(raw: String): String =
        raw.trim().replace('_', ' ').ifEmpty { "unknown" }

    fun formatSignedMm(v: Float): String {
        val sign = if (v >= 0f) "+" else ""
        return sign + String.format(Locale.US, "%.0f", v)
    }

    fun formatSignedDeg(v: Float): String {
        val sign = if (v >= 0f) "+" else ""
        return sign + String.format(Locale.US, "%.1f", v)
    }
}
