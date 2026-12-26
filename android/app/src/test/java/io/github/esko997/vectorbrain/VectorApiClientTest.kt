package io.github.esko997.vectorbrain

import io.github.esko997.vectorbrain.data.VectorApiClient
import kotlinx.coroutines.runBlocking
import okhttp3.mockwebserver.MockResponse
import okhttp3.mockwebserver.MockWebServer
import org.junit.After
import org.junit.Assert.assertEquals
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
}
