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
    }
}
