package io.github.esko997.vectorbrain

import io.github.esko997.vectorbrain.data.VectorApiClient
import io.github.esko997.vectorbrain.protocol.WorldPoint
import kotlinx.coroutines.runBlocking
import okhttp3.mockwebserver.MockResponse
import okhttp3.mockwebserver.MockWebServer
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

class VectorApiClientTest {
    private lateinit var server: MockWebServer
    private lateinit var client: VectorApiClient

    @Before
    fun setUp() {
        server = MockWebServer()
        server.start()
        client = VectorApiClient()
    }

    @After
    fun tearDown() {
        server.shutdown()
    }

    @Test
    fun fetchStatusAndCapabilitiesAndPostCommands() = runBlocking {
        val base = server.url("").toString().trimEnd('/')

        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"robot":{"connected":true,"esn":"deadbeef"},"mode":"idle","flashlight_policy":"auto","map_revision":3}"""),
        )
        val st = client.fetchStatus(base).getOrThrow()
        assertTrue(st.robot.connected)
        assertEquals(3L, st.mapRevision)

        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"ok":true,"policy":"visor"}"""),
        )
        val fl = client.cycleFlashlight(base).getOrThrow()
        assertEquals("visor", fl.policy)
        val req = server.takeRequest()
        assertEquals("/api/status", req.path)
        val flReq = server.takeRequest()
        assertEquals("/api/flashlight", flReq.path)
        assertTrue(flReq.body.readUtf8().contains("\"cycle\":true"))

        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"ok":true,"schedule":{"enabled":true,"start_hour":23,"end_hour":6,"interval_mins":90,"max_run_mins":8,"silent_night_mode":true,"consecutive_dock_failures":0,"completed_runs":1},"dock_stats":{"attempts":2,"successes":2,"last_stage":"docked"}}"""),
        )
        val sched = client.updateSchedule(
            baseUrl = base,
            enabled = true,
            startHour = 23,
            endHour = 6,
            intervalMins = 90,
            maxRunMins = 8,
            silentNightMode = true,
            resetFailures = true,
        ).getOrThrow()
        assertTrue(sched.ok)
        assertTrue(sched.schedule.enabled)
        assertEquals(2, sched.dockStats.successes)
        val schedReq = server.takeRequest()
        assertEquals("/api/schedule", schedReq.path)
        val schedBody = schedReq.body.readUtf8()
        assertTrue(schedBody.contains("\"interval_mins\":90"))
        assertTrue(schedBody.contains("\"reset_failures\":true"))

        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"ok":true,"scope":"full"}"""),
        )
        val resetRes = client.resetMap(base, "full").getOrThrow()
        assertTrue(resetRes.ok)
        val resetReq = server.takeRequest()
        assertEquals("/api/map/reset", resetReq.path)
        assertTrue(resetReq.body.readUtf8().contains("\"scope\":\"full\""))
    }

    @Test
    fun mapAndRoutesJournalAnchorPreviewSaveStartDeleteStop() = runBlocking {
        val base = server.url("").toString().trimEnd('/')

        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"version":1,"epoch":3,"window":"7d","cell_mm":80,"cells":[],"trail":[],"events":[],"stats":{"travel_mm":500},"landmarks":[],"routes":[],"active":null}"""),
        )
        val j = client.fetchJournal(base, "7d").getOrThrow()
        assertEquals(3, j.epoch)
        assertEquals("/api/journal?window=7d", server.takeRequest().path)

        // Pin & unpin landmark
        server.enqueue(MockResponse().setHeader("Content-Type", "application/json").setBody("""{"ok":true}"""))
        assertTrue(client.anchorLandmark(base, epoch = 3, id = "hall", xMm = 250f, yMm = 40f).getOrThrow().ok)
        val pinReq = server.takeRequest()
        assertEquals("/api/journal/anchor", pinReq.path)
        val pinBody = pinReq.body.readUtf8()
        assertTrue(pinBody.contains("\"epoch\":3") && pinBody.contains("\"id\":\"hall\"") && pinBody.contains("250"))

        server.enqueue(MockResponse().setHeader("Content-Type", "application/json").setBody("""{"ok":true}"""))
        assertTrue(client.anchorLandmark(base, epoch = 3, id = "hall", xMm = null, yMm = null).getOrThrow().ok)
        val unpinReq = server.takeRequest()
        val unpinBody = unpinReq.body.readUtf8()
        assertTrue(unpinBody.contains("\"x_mm\":null") && unpinBody.contains("\"y_mm\":null"))

        // Preview, save, confirmed start, error surface, delete, stop
        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"ok":true,"path":[{"x_mm":0,"y_mm":0},{"x_mm":300,"y_mm":100}],"length_mm":316.2}"""),
        )
        val prev = client.previewRoute(base, 3, listOf(WorldPoint(300f, 100f)), returnHome = true, name = "Window").getOrThrow()
        assertTrue(prev.ok)
        assertEquals(2, prev.path.size)
        assertEquals("/api/routes/preview", server.takeRequest().path)

        // New save (no id) must NOT send revision
        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"ok":true,"route":{"id":1,"revision":1,"name":"Window","points":[{"x_mm":300,"y_mm":100}],"return_home":true}}"""),
        )
        val saved = client.saveRoute(base, 3, "Window", listOf(WorldPoint(300f, 100f)), returnHome = true).getOrThrow()
        assertTrue(saved.ok)
        assertEquals(1, saved.route?.id)
        assertEquals(1, saved.route?.revision)
        val newSaveReq = server.takeRequest()
        assertEquals("/api/routes/save", newSaveReq.path)
        val newSaveBody = newSaveReq.body.readUtf8()
        assertFalse(newSaveBody.contains("\"revision\""))
        assertFalse(newSaveBody.contains("\"id\""))

        // Update save (with id) MUST require revision and send both id & revision
        val missingRev = client.saveRoute(base, 3, "Window", listOf(WorldPoint(300f, 100f)), returnHome = true, id = 1, revision = null)
        assertTrue(missingRev.isFailure)

        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"ok":true,"route":{"id":1,"revision":2,"name":"Window2","points":[{"x_mm":300,"y_mm":100}],"return_home":true}}"""),
        )
        val updated = client.saveRoute(base, 3, "Window2", listOf(WorldPoint(300f, 100f)), returnHome = true, id = 1, revision = 1).getOrThrow()
        assertTrue(updated.ok)
        assertEquals(2, updated.route?.revision)
        val updReq = server.takeRequest()
        val updBody = updReq.body.readUtf8()
        assertTrue(updBody.contains("\"id\":1") && updBody.contains("\"revision\":1"))

        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"ok":false,"error":"robot blocked by cliff"}"""),
        )
        val started = client.startSavedRoute(base, epoch = 3, id = 1, revision = 2, confirm = true).getOrThrow()
        assertFalse(started.ok)
        assertEquals("robot blocked by cliff", started.error)
        val startReq = server.takeRequest()
        assertEquals("/api/routes/start", startReq.path)
        val startBody = startReq.body.readUtf8()
        assertTrue(startBody.contains("\"confirm\":true") && startBody.contains("\"id\":1") && startBody.contains("\"revision\":2") && startBody.contains("\"epoch\":3"))

        server.enqueue(MockResponse().setHeader("Content-Type", "application/json").setBody("""{"ok":true}"""))
        assertTrue(client.deleteRoute(base, epoch = 3, id = 1, revision = 2).getOrThrow().ok)
        val delReq = server.takeRequest()
        assertEquals("/api/routes/delete", delReq.path)
        val delBody = delReq.body.readUtf8()
        assertTrue(delBody.contains("\"id\":1") && delBody.contains("\"revision\":2") && delBody.contains("\"epoch\":3"))

        server.enqueue(MockResponse().setHeader("Content-Type", "application/json").setBody("""{"ok":true}"""))
        assertTrue(client.stopRoute(base).getOrThrow().ok)
        assertEquals("/api/routes/stop", server.takeRequest().path)
    }

    @Test
    fun gotoPointSendsOptionalEpochAndHandlesRejection() = runBlocking {
        val base = server.url("").toString().trimEnd('/')

        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"ok":true}"""),
        )
        val okResp = client.gotoPoint(base, 420f, -150f, epoch = 5).getOrThrow()
        assertTrue(okResp.ok)
        val reqWithEpoch = server.takeRequest()
        assertEquals("/api/goto", reqWithEpoch.path)
        val bodyWithEpoch = reqWithEpoch.body.readUtf8()
        assertTrue(bodyWithEpoch.contains("\"x_mm\":420"))
        assertTrue(bodyWithEpoch.contains("\"y_mm\":-150"))
        assertTrue(bodyWithEpoch.contains("\"epoch\":5"))

        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"ok":false,"error":"Map epoch changed."}"""),
        )
        val errResp = client.gotoPoint(base, 100f, 50f, epoch = null).getOrThrow()
        assertFalse(errResp.ok)
        assertEquals("Map epoch changed.", errResp.error)
        val reqNoEpoch = server.takeRequest()
        assertEquals("/api/goto", reqNoEpoch.path)
        val bodyNoEpoch = reqNoEpoch.body.readUtf8()
        assertFalse(bodyNoEpoch.contains("\"epoch\""))
    }

    @Test
    fun updateScheduleSupportsShortSurveyPreservesOtherSettingsAndOldServerCompat() = runBlocking {
        val base = server.url("").toString().trimEnd('/')

        // 1. Saving short_survey=true on a supported server without touching enabled/reset_failures
        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"ok":true,"schedule":{"enabled":false,"start_hour":23,"end_hour":6,"interval_mins":90,"max_run_mins":8,"min_launch_volts":4.0,"silent_night_mode":true,"short_survey":true,"consecutive_dock_failures":0,"completed_runs":1},"dock_stats":{"attempts":2,"successes":2}}"""),
        )
        val enabledShort = client.updateSchedule(
            baseUrl = base,
            enabled = null,
            startHour = 23,
            endHour = 6,
            intervalMins = 90,
            maxRunMins = 8,
            silentNightMode = true,
            shortSurvey = true,
            resetFailures = false,
        ).getOrThrow()
        assertTrue(enabledShort.ok)
        assertFalse(enabledShort.schedule.enabled)
        assertEquals(true, enabledShort.schedule.shortSurvey)
        assertTrue(enabledShort.schedule.supportsShortSurvey)
        assertTrue(enabledShort.schedule.isShortSurveyEnabled)
        val shortReq = server.takeRequest()
        assertEquals("/api/schedule", shortReq.path)
        val shortBody = shortReq.body.readUtf8()
        assertTrue(shortBody.contains("\"short_survey\":true"))
        assertFalse(shortBody.contains("\"enabled\""))
        assertFalse(shortBody.contains("\"reset_failures\""))
        assertFalse(shortBody.contains("\"min_launch_volts\""))

        // 2. Saving on an older server (shortSurvey = null) omits short_survey and decodes null
        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"ok":true,"schedule":{"enabled":false,"start_hour":22,"end_hour":5,"interval_mins":60,"max_run_mins":10,"silent_night_mode":false},"dock_stats":{"attempts":0,"successes":0}}"""),
        )
        val legacyResp = client.updateSchedule(
            baseUrl = base,
            enabled = null,
            startHour = 22,
            endHour = 5,
            intervalMins = 60,
            maxRunMins = 10,
            silentNightMode = false,
            shortSurvey = null,
            resetFailures = false,
        ).getOrThrow()
        assertTrue(legacyResp.ok)
        assertEquals(null, legacyResp.schedule.shortSurvey)
        assertFalse(legacyResp.schedule.supportsShortSurvey)
        val legacyReq = server.takeRequest()
        assertEquals("/api/schedule", legacyReq.path)
        val legacyBody = legacyReq.body.readUtf8()
        assertFalse(legacyBody.contains("\"short_survey\""))
        assertFalse(legacyBody.contains("\"enabled\""))

        // 3. Toggling enabled omits short_survey so the server preserves the user's short_survey value
        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"ok":true,"schedule":{"enabled":true,"start_hour":23,"end_hour":6,"interval_mins":90,"max_run_mins":8,"silent_night_mode":true,"short_survey":true},"dock_stats":{"attempts":2,"successes":2}}"""),
        )
        val toggled = client.updateSchedule(
            baseUrl = base,
            enabled = true,
            resetFailures = true,
        ).getOrThrow()
        assertTrue(toggled.schedule.enabled)
        assertTrue(toggled.schedule.isShortSurveyEnabled)
        val toggleReq = server.takeRequest()
        val toggleBody = toggleReq.body.readUtf8()
        assertTrue(toggleBody.contains("\"enabled\":true"))
        assertFalse(toggleBody.contains("\"short_survey\""))
        assertFalse(toggleBody.contains("\"short_require_tag\""))

        // 4. Saving short_require_tag independently omits enabled & reset_failures and preserves server state on partial saves
        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"ok":true,"schedule":{"enabled":false,"start_hour":23,"end_hour":6,"interval_mins":90,"max_run_mins":8,"silent_night_mode":true,"short_survey":true,"short_require_tag":true},"dock_stats":{"attempts":2,"successes":2}}"""),
        )
        val withTag = client.updateSchedule(
            baseUrl = base,
            enabled = null,
            startHour = 23,
            endHour = 6,
            intervalMins = 90,
            maxRunMins = 8,
            silentNightMode = true,
            shortSurvey = true,
            shortRequireTag = true,
            resetFailures = false,
        ).getOrThrow()
        assertTrue(withTag.schedule.isShortRequireTagEnabled)
        assertFalse(withTag.schedule.enabled)
        val tagBody = server.takeRequest().body.readUtf8()
        assertTrue(tagBody.contains("\"short_require_tag\":true"))
        assertFalse(tagBody.contains("\"enabled\""))

        // 5. Failed schedule write returns HTTP 200 ok:false, disabled schedule, error, and mapping_storage_issue
        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"ok":false,"error":"Schedule save failed. Automatic departures are off for now.","mapping_storage_issue":"Schedule save failed. Automatic departures are off for now.","schedule":{"enabled":false,"start_hour":23,"end_hour":6,"interval_mins":90,"max_run_mins":8},"dock_stats":{"attempts":2,"successes":2}}"""),
        )
        val failedSave = client.updateSchedule(baseUrl = base, enabled = true, resetFailures = true).getOrThrow()
        assertFalse(failedSave.ok)
        assertFalse(failedSave.schedule.enabled)
        assertEquals("Schedule save failed. Automatic departures are off for now.", failedSave.error)
        assertEquals("Schedule save failed. Automatic departures are off for now.", failedSave.mappingStorageIssue)
        assertEquals("/api/schedule", server.takeRequest().path)

        // 6. GET /api/schedule with null mapping_storage_issue reflects recovery cleanly
        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"schedule":{"enabled":true,"start_hour":23,"end_hour":6,"interval_mins":90,"max_run_mins":8},"dock_stats":{"attempts":2,"successes":2},"mapping_storage_issue":null}"""),
        )
        val fetched = client.fetchSchedule(base).getOrThrow()
        assertTrue(fetched.ok)
        assertTrue(fetched.schedule.enabled)
        assertEquals(null, fetched.mappingStorageIssue)
        assertEquals("/api/schedule", server.takeRequest().path)
    }

    @Test
    fun fetchSurveyPassesWindowAndDecodesTripsAndOptionalStatus() = runBlocking {
        val base = server.url("").toString().trimEnd('/')
        server.enqueue(
            MockResponse()
                .setHeader("Content-Type", "application/json")
                .setBody("""{"version":1,"epoch":5,"window":"24h","since_ms":1700000000000,"now_ms":1700000100000,"survey":{"trips":[{"id":7,"views":[{"at_ms":1700000050000,"stamp_ms":2000,"x_mm":150,"y_mm":0,"yaw_rad":0,"range_mm":280,"signal_rate_mcps":10,"spad_count":20,"ambient":2,"sigma_mm":1,"samples":3,"spread_mm":5}],"status":{"departed_ms":1700000040000,"return_check":{"at_ms":1700000090000,"reason":"stall"}}}]}}"""),
        )
        val resp = client.fetchSurvey(base, "24h").getOrThrow()
        assertEquals("/api/survey?window=24h", server.takeRequest().path)
        assertEquals(5, resp.epoch)
        assertEquals("24h", resp.window)
        assertEquals(1, resp.survey.trips.size)
        assertEquals("stall", resp.survey.trips[0].status?.returnCheck?.reason)
    }
}
