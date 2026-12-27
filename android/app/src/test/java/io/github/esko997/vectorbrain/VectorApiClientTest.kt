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
}
