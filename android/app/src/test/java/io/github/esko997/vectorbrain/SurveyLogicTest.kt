package io.github.esko997.vectorbrain

import io.github.esko997.vectorbrain.data.SurveyLogic
import io.github.esko997.vectorbrain.data.TripReturnState
import io.github.esko997.vectorbrain.protocol.JournalResponse
import io.github.esko997.vectorbrain.protocol.SurveyData
import io.github.esko997.vectorbrain.protocol.SurveyResidual
import io.github.esko997.vectorbrain.protocol.SurveyResponse
import io.github.esko997.vectorbrain.protocol.SurveyStatusMark
import io.github.esko997.vectorbrain.protocol.SurveyTrip
import io.github.esko997.vectorbrain.protocol.SurveyTripStatus
import io.github.esko997.vectorbrain.protocol.SurveyView
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class SurveyLogicTest {
    @Test
    fun matchesJournalByEpochWindowSinceAndVersion() {
        val journal = JournalResponse(version = 1, epoch = 4, window = "7d", sinceMs = 1_700_000_000_000L)
        val matching = SurveyResponse(version = 1, epoch = 4, window = "7d", sinceMs = 1_700_000_000_000L)

        assertTrue(SurveyLogic.isSurveyMatchingJournal(matching, journal, "7d"))
        assertFalse(SurveyLogic.isSurveyMatchingJournal(matching, journal, "24h"))
        assertFalse(SurveyLogic.isSurveyMatchingJournal(matching.copy(epoch = 5), journal, "7d"))
        assertFalse(SurveyLogic.isSurveyMatchingJournal(matching.copy(window = "all"), journal, "7d"))
        assertFalse(SurveyLogic.isSurveyMatchingJournal(matching.copy(sinceMs = 1_700_000_003_600L), journal, "7d"))
        assertFalse(SurveyLogic.isSurveyMatchingJournal(matching.copy(version = 2), journal, "7d"))
        assertFalse(SurveyLogic.isSurveyMatchingJournal(null, journal, "7d"))
        assertFalse(SurveyLogic.isSurveyMatchingJournal(matching, null, "7d"))
    }

    @Test
    fun projectsRangeEndpointsCountsDistinctTripsWithin30MmAndAppliesDisplayOffset() {
        // Trip 1 has two views near (400, 0): both must count as a single trip vote
        val trip1 = SurveyTrip(
            id = 1,
            views = listOf(
                SurveyView(atMs = 1000, xMm = 100f, yMm = 0f, yawRad = 0f, rangeMm = 300, samples = 3, spreadMm = 4),
                SurveyView(atMs = 1100, xMm = 105f, yMm = 5f, yawRad = 0f, rangeMm = 300, samples = 2, spreadMm = 2),
                // Isolated view far away
                SurveyView(atMs = 1200, xMm = 0f, yMm = 500f, yawRad = 0f, rangeMm = 200, samples = 1, spreadMm = 0),
                // Invalid non-finite / zero range views ignored
                SurveyView(atMs = 1300, xMm = Float.NaN, yMm = 0f, yawRad = 0f, rangeMm = 200),
                SurveyView(atMs = 1400, xMm = 0f, yMm = 0f, yawRad = 0f, rangeMm = 0),
            ),
        )
        // Trip 2 hits (415, 10) -> within 30 mm of trip 1's (400, 0) & (405, 5)
        val trip2 = SurveyTrip(
            id = 2,
            views = listOf(
                SurveyView(atMs = 2000, xMm = 115f, yMm = 10f, yawRad = 0f, rangeMm = 300, samples = 4, spreadMm = 6),
            ),
        )

        val allPoints = SurveyLogic.projectEndpoints(listOf(trip1, trip2), forwardOffsetMm = 0f, onlyRepeated = false)
        assertEquals(4, allPoints.size)
        val t1v0 = allPoints.first { it.id == "1/0" }
        assertEquals(400f, t1v0.endpointXMm, 1e-3f)
        assertEquals(0f, t1v0.endpointYMm, 1e-3f)
        assertEquals(2, t1v0.tripsWithin30Mm) // trip 1 + trip 2, NOT 3!

        val isolated = allPoints.first { it.id == "1/2" }
        assertEquals(1, isolated.tripsWithin30Mm)

        // Only repeated points excludes the isolated single-trip view
        val repeated = SurveyLogic.projectEndpoints(listOf(trip1, trip2), forwardOffsetMm = 0f, onlyRepeated = true)
        assertEquals(3, repeated.size)
        assertTrue(repeated.all { it.tripsWithin30Mm >= 2 })

        // Forward offset shifts endpoint along yaw without altering raw view range
        val shifted = SurveyLogic.projectEndpoints(listOf(trip1), forwardOffsetMm = 25f, onlyRepeated = false)
        val shiftedV0 = shifted.first { it.id == "1/0" }
        assertEquals(425f, shiftedV0.endpointXMm, 1e-3f)
        assertEquals(300, shiftedV0.view.rangeMm)
    }

    @Test
    fun summarizesOptionalTripStatusMeasuredInterruptedPendingAndUnknownWithoutImplyingVerification() {
        // 1. Measured pre-snap residual (c45fa23 shape)
        val measuredTrip = SurveyTrip(
            id = 10,
            views = listOf(SurveyView(rangeMm = 200)),
            status = SurveyTripStatus(
                departedMs = 1_700_000_000_000L,
                samplingEnd = SurveyStatusMark(atMs = 1_700_000_020_000L, reason = "docking_turn"),
                returnCheck = SurveyStatusMark(
                    atMs = 1_700_000_035_000L,
                    reason = "settled_contact",
                    residual = SurveyResidual(
                        contactMs = 1_700_000_033_000L,
                        dxMm = -84f,
                        dyMm = 73f,
                        dyawRad = Math.toRadians(3.0).toFloat(),
                    ),
                ),
            ),
        )
        val measured = SurveyLogic.summarizeTrip(measuredTrip)
        assertEquals(TripReturnState.Measured, measured.state)
        assertNotNull(measured.magnitudeMm)
        assertEquals(111.288f, measured.magnitudeMm!!, 0.1f)
        assertEquals(-84f, measured.dxMm!!, 1e-3f)
        assertEquals(73f, measured.dyMm!!, 1e-3f)
        assertEquals(3.0f, measured.dyawDeg!!, 0.05f)
        assertTrue(measured.headline.contains("Estimated offset at contact"))
        assertTrue(measured.headline.contains("111 mm"))
        assertTrue(measured.headline.contains("-84"))
        assertTrue(measured.headline.contains("+73"))
        assertTrue(measured.headline.contains("+3.0°"))
        assertFalse(measured.headline.lowercase().contains("verified"))
        assertFalse(measured.headline.lowercase().contains("pre-snap"))
        assertTrue(measured.detail.contains("Pose at first contact"))
        assertTrue(measured.detail.lowercase().contains("does not verify docking or charge"))

        // 1b. Complete explicit 0, 0, 0 on settled_contact IS a valid measurement
        val exactZeroTrip = SurveyTrip(
            id = 100,
            views = listOf(SurveyView(rangeMm = 200)),
            status = SurveyTripStatus(
                departedMs = 1_700_000_050_000L,
                samplingEnd = SurveyStatusMark(atMs = 1_700_000_060_000L, reason = "docking_turn"),
                returnCheck = SurveyStatusMark(
                    atMs = 1_700_000_070_000L,
                    reason = "settled_contact",
                    residual = SurveyResidual(contactMs = 1_700_000_068_000L, dxMm = 0f, dyMm = 0f, dyawRad = 0f),
                ),
            ),
        )
        val exactZero = SurveyLogic.summarizeTrip(exactZeroTrip)
        assertEquals(TripReturnState.Measured, exactZero.state)
        assertTrue(SurveyLogic.isMeasuredReturnTrip(exactZeroTrip))
        assertEquals(0f, exactZero.magnitudeMm!!, 1e-5f)
        assertEquals(0f, exactZero.dxMm!!, 1e-5f)
        assertEquals(0f, exactZero.dyMm!!, 1e-5f)
        assertEquals(0f, exactZero.dyawDeg!!, 1e-5f)
        assertTrue(exactZero.headline.contains("0 mm"))

        // 1c. Incomplete residual on settled_contact MUST NOT count as measured or show a plausible zero
        val incompleteResidualTrip = SurveyTrip(
            id = 101,
            views = listOf(SurveyView(rangeMm = 200)),
            status = SurveyTripStatus(
                departedMs = 1_700_000_080_000L,
                returnCheck = SurveyStatusMark(
                    atMs = 1_700_000_090_000L,
                    reason = "settled_contact",
                    residual = SurveyResidual(contactMs = 1_700_000_088_000L, dxMm = 12f, dyMm = null, dyawRad = 0f),
                ),
            ),
        )
        val incomplete = SurveyLogic.summarizeTrip(incompleteResidualTrip)
        assertEquals(TripReturnState.Unknown, incomplete.state)
        assertFalse(SurveyLogic.isMeasuredReturnTrip(incompleteResidualTrip))
        assertNull(incomplete.magnitudeMm)
        assertNull(incomplete.dxMm)
        assertFalse(incomplete.headline.contains("12"))

        // 2. Interrupted trip (return_check without residual)
        val interruptedTrip = SurveyTrip(
            id = 11,
            views = listOf(SurveyView(rangeMm = 200)),
            status = SurveyTripStatus(
                departedMs = 1_700_000_100_000L,
                samplingEnd = SurveyStatusMark(atMs = 1_700_000_115_000L, reason = "tread_slowdown"),
                returnCheck = SurveyStatusMark(atMs = 1_700_000_115_000L, reason = "tread_slowdown", residual = null),
            ),
        )
        val interrupted = SurveyLogic.summarizeTrip(interruptedTrip)
        assertEquals(TripReturnState.Interrupted, interrupted.state)
        assertNull(interrupted.magnitudeMm)
        assertTrue(interrupted.headline.lowercase().contains("interrupted"))
        assertTrue(interrupted.headline.lowercase().contains("tread slowdown"))

        // 2b. Interrupted reason WITH a stale complete residual MUST NOT display a measurement
        val interruptedWithStaleResidual = SurveyTrip(
            id = 111,
            views = listOf(SurveyView(rangeMm = 200)),
            status = SurveyTripStatus(
                departedMs = 1_700_000_150_000L,
                samplingEnd = SurveyStatusMark(atMs = 1_700_000_160_000L, reason = "stall"),
                returnCheck = SurveyStatusMark(
                    atMs = 1_700_000_160_000L,
                    reason = "stall",
                    residual = SurveyResidual(contactMs = 1_700_000_159_000L, dxMm = 15f, dyMm = -20f, dyawRad = 0.1f),
                ),
            ),
        )
        val staleInterrupted = SurveyLogic.summarizeTrip(interruptedWithStaleResidual)
        assertEquals(TripReturnState.Interrupted, staleInterrupted.state)
        assertFalse(SurveyLogic.isMeasuredReturnTrip(interruptedWithStaleResidual))
        assertNull(staleInterrupted.magnitudeMm)
        assertNull(staleInterrupted.dxMm)
        assertNull(staleInterrupted.dyMm)
        assertNull(staleInterrupted.dyawDeg)
        assertFalse(staleInterrupted.headline.contains("25 mm"))
        assertFalse(staleInterrupted.headline.contains("15"))
        assertTrue(staleInterrupted.headline.lowercase().contains("interrupted"))

        // 3. Pending trip (status present, return_check absent)
        val pendingTrip = SurveyTrip(
            id = 12,
            views = listOf(SurveyView(rangeMm = 200)),
            status = SurveyTripStatus(
                departedMs = 1_700_000_200_000L,
                samplingEnd = SurveyStatusMark(atMs = 1_700_000_220_000L, reason = "docking_turn"),
                returnCheck = null,
            ),
        )
        val pending = SurveyLogic.summarizeTrip(pendingTrip)
        assertEquals(TripReturnState.Pending, pending.state)
        assertNull(pending.magnitudeMm)
        assertTrue(pending.headline.lowercase().contains("pending"))

        // 4. Unknown (older server / archive without trip.status)
        val unknownTrip = SurveyTrip(
            id = 13,
            views = listOf(SurveyView(rangeMm = 200)),
            status = null,
        )
        val unknown = SurveyLogic.summarizeTrip(unknownTrip)
        assertEquals(TripReturnState.Unknown, unknown.state)
        assertNull(unknown.magnitudeMm)
        assertTrue(unknown.headline.lowercase().contains("unknown"))
    }

    @Test
    fun measuredTripsFilterRetainsAllWindowDistinctTripSupport() {
        val measuredTrip = SurveyTrip(
            id = 1,
            views = listOf(
                SurveyView(atMs = 1000, xMm = 100f, yMm = 0f, yawRad = 0f, rangeMm = 300),
                SurveyView(atMs = 1100, xMm = 0f, yMm = 600f, yawRad = 0f, rangeMm = 200),
            ),
            status = SurveyTripStatus(
                departedMs = 900,
                returnCheck = SurveyStatusMark(
                    atMs = 1500,
                    reason = "settled_contact",
                    residual = SurveyResidual(contactMs = 1490, dxMm = 0f, dyMm = 0f, dyawRad = 0f),
                ),
            ),
        )
        // Interrupted trip hits within 30 mm of measuredTrip's first point (400, 0)
        val interruptedTrip = SurveyTrip(
            id = 2,
            views = listOf(
                SurveyView(atMs = 2000, xMm = 110f, yMm = 10f, yawRad = 0f, rangeMm = 300),
            ),
            status = SurveyTripStatus(
                departedMs = 1900,
                returnCheck = SurveyStatusMark(atMs = 2500, reason = "stall", residual = null),
            ),
        )
        val trips = listOf(measuredTrip, interruptedTrip)
        val allWindowPoints = SurveyLogic.projectEndpoints(trips, forwardOffsetMm = 0f, onlyRepeated = false)

        // Filtering to measured trips only hides trip #2's points, while keeping trip #1's all-window count = 2
        val measuredOnly = SurveyLogic.filterProjectedPoints(
            allWindowPoints = allWindowPoints,
            trips = trips,
            onlyRepeated = false,
            onlyMeasuredTrips = true,
        )
        assertEquals(2, measuredOnly.size)
        assertTrue(measuredOnly.all { it.tripId == 1L })
        assertEquals(2, measuredOnly.first { it.id == "1/0" }.tripsWithin30Mm)

        // Combining onlyMeasuredTrips + onlyRepeated retains trip #1's point supported by trip #2 in the window
        val measuredAndRepeated = SurveyLogic.filterProjectedPoints(
            allWindowPoints = allWindowPoints,
            trips = trips,
            onlyRepeated = true,
            onlyMeasuredTrips = true,
        )
        assertEquals(1, measuredAndRepeated.size)
        assertEquals("1/0", measuredAndRepeated[0].id)
        assertEquals(2, measuredAndRepeated[0].tripsWithin30Mm)

        // Trip list filter keeps only measured trips
        assertEquals(listOf(1L), SurveyLogic.filterTrips(trips, onlyMeasuredTrips = true).map { it.id })
        assertEquals(listOf(1L, 2L), SurveyLogic.filterTrips(trips, onlyMeasuredTrips = false).map { it.id })
    }
}
