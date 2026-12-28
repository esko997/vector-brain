package io.github.esko997.vectorbrain.data

import io.github.esko997.vectorbrain.protocol.AskResponse
import io.github.esko997.vectorbrain.protocol.CapabilitiesResponse
import io.github.esko997.vectorbrain.protocol.CockpitWsEvent
import io.github.esko997.vectorbrain.protocol.JournalResponse
import io.github.esko997.vectorbrain.protocol.MapSummary
import io.github.esko997.vectorbrain.protocol.OkResponse
import io.github.esko997.vectorbrain.protocol.RoutePreviewResponse
import io.github.esko997.vectorbrain.protocol.RouteSaveResponse
import io.github.esko997.vectorbrain.protocol.ScheduleResponse
import io.github.esko997.vectorbrain.protocol.StatusResponse
import io.github.esko997.vectorbrain.protocol.SurveyResponse
import io.github.esko997.vectorbrain.protocol.VectorJson
import io.github.esko997.vectorbrain.protocol.WorldPoint
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.buildJsonArray
import kotlinx.serialization.json.buildJsonObject
import okhttp3.MediaType.Companion.toMediaType
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.RequestBody.Companion.toRequestBody
import okhttp3.Response
import okhttp3.WebSocket
import okhttp3.WebSocketListener
import okio.ByteString
import java.io.IOException
import java.util.concurrent.TimeUnit

class VectorApiClient(
    private val http: OkHttpClient = defaultHttpClient(),
) {
    private val jsonMedia = "application/json; charset=utf-8".toMediaType()

    suspend fun fetchStatus(baseUrl: String): Result<StatusResponse> = getJson(baseUrl, "/api/status")

    suspend fun fetchCapabilities(baseUrl: String): Result<CapabilitiesResponse> =
        getJson(baseUrl, "/api/capabilities")

    suspend fun fetchMap(baseUrl: String): Result<MapSummary> = getJson(baseUrl, "/api/map")

    suspend fun fetchJournal(baseUrl: String, window: String = "all"): Result<JournalResponse> {
        val safeWindow = when (window) {
            "24h", "7d", "all" -> window
            else -> "all"
        }
        return getJson(baseUrl, "/api/journal?window=$safeWindow")
    }

    suspend fun fetchSurvey(baseUrl: String, window: String = "all"): Result<SurveyResponse> {
        val safeWindow = when (window) {
            "24h", "7d", "all" -> window
            else -> "all"
        }
        return getJson(baseUrl, "/api/survey?window=$safeWindow")
    }

    suspend fun anchorLandmark(
        baseUrl: String,
        epoch: Int,
        id: String,
        xMm: Float?,
        yMm: Float?,
    ): Result<OkResponse> = postJson(
        baseUrl,
        "/api/journal/anchor",
        buildJsonObject {
            put("epoch", JsonPrimitive(epoch))
            put("id", JsonPrimitive(id))
            put("x_mm", if (xMm != null && yMm != null) JsonPrimitive(xMm) else JsonNull)
            put("y_mm", if (xMm != null && yMm != null) JsonPrimitive(yMm) else JsonNull)
        },
    )

    suspend fun saveRoute(
        baseUrl: String,
        epoch: Int,
        name: String,
        points: List<WorldPoint>,
        returnHome: Boolean,
        id: Int? = null,
        revision: Int? = null,
    ): Result<RouteSaveResponse> {
        if (id != null && revision == null) {
            return Result.failure(IllegalArgumentException("revision is required when updating an existing route"))
        }
        return postJson(
            baseUrl,
            "/api/routes/save",
            buildJsonObject {
                put("epoch", JsonPrimitive(epoch))
                if (id != null) {
                    put("id", JsonPrimitive(id))
                    put("revision", JsonPrimitive(revision!!))
                }
                put("name", JsonPrimitive(name))
                put(
                    "points",
                    buildJsonArray {
                        for (pt in points) {
                            add(
                                buildJsonObject {
                                    put("x_mm", JsonPrimitive(pt.xMm))
                                    put("y_mm", JsonPrimitive(pt.yMm))
                                },
                            )
                        }
                    },
                )
                put("return_home", JsonPrimitive(returnHome))
            },
        )
    }

    suspend fun previewRoute(
        baseUrl: String,
        epoch: Int,
        points: List<WorldPoint>,
        returnHome: Boolean,
        name: String? = null,
    ): Result<RoutePreviewResponse> = postJson(
        baseUrl,
        "/api/routes/preview",
        buildJsonObject {
            put("epoch", JsonPrimitive(epoch))
            name?.trim()?.takeIf { it.isNotEmpty() }?.let { put("name", JsonPrimitive(it)) }
            put(
                "points",
                buildJsonArray {
                    for (pt in points) {
                        add(
                            buildJsonObject {
                                put("x_mm", JsonPrimitive(pt.xMm))
                                put("y_mm", JsonPrimitive(pt.yMm))
                            },
                        )
                    }
                },
            )
            put("return_home", JsonPrimitive(returnHome))
        },
    )

    suspend fun startSavedRoute(
        baseUrl: String,
        epoch: Int,
        id: Int,
        revision: Int,
        confirm: Boolean = true,
    ): Result<OkResponse> = postJson(
        baseUrl,
        "/api/routes/start",
        buildJsonObject {
            put("epoch", JsonPrimitive(epoch))
            put("id", JsonPrimitive(id))
            put("revision", JsonPrimitive(revision))
            put("confirm", JsonPrimitive(confirm))
        },
    )

    suspend fun deleteRoute(
        baseUrl: String,
        epoch: Int,
        id: Int,
        revision: Int,
    ): Result<OkResponse> = postJson(
        baseUrl,
        "/api/routes/delete",
        buildJsonObject {
            put("epoch", JsonPrimitive(epoch))
            put("id", JsonPrimitive(id))
            put("revision", JsonPrimitive(revision))
        },
    )

    suspend fun stopRoute(baseUrl: String): Result<OkResponse> =
        postJson(baseUrl, "/api/routes/stop", buildJsonObject {})

    suspend fun fetchSnapshotJpeg(baseUrl: String): Result<ByteArray> = withContext(Dispatchers.IO) {
        val url = "${DriveMath.normalizeServerUrl(baseUrl)}/api/snapshot.jpg?t=${System.currentTimeMillis()}"
        runCatching {
            val req = Request.Builder().url(url).get().build()
            http.newCall(req).execute().use { resp ->
                if (!resp.isSuccessful) throw IOException("HTTP ${resp.code}")
                resp.body?.bytes() ?: throw IOException("Empty snapshot body")
            }
        }
    }

    suspend fun setMotors(
        baseUrl: String,
        left: Float,
        right: Float,
        lift: Float = 0f,
        head: Float = 0f,
        ttlMs: Int = 350,
    ): Result<OkResponse> = postJson(
        baseUrl,
        "/api/command",
        buildJsonObject {
            put("type", JsonPrimitive("set_motors"))
            put("left", JsonPrimitive(left))
            put("right", JsonPrimitive(right))
            put("lift", JsonPrimitive(lift))
            put("head", JsonPrimitive(head))
            put("ttl_ms", JsonPrimitive(ttlMs))
        },
    )

    suspend fun emergencyStop(baseUrl: String): Result<OkResponse> {
        val stopRes = postJson<OkResponse>(
            baseUrl,
            "/api/command",
            buildJsonObject { put("type", JsonPrimitive("emergency_stop")) },
        )
        postJson<OkResponse>(
            baseUrl,
            "/api/mode",
            buildJsonObject { put("mode", JsonPrimitive("idle")) },
        )
        return stopRes
    }

    suspend fun emote(baseUrl: String, emotion: String, chirp: String?): Result<OkResponse> {
        val faceRes = postJson<OkResponse>(
            baseUrl,
            "/api/command",
            buildJsonObject {
                put("type", JsonPrimitive("set_face"))
                put("emotion", JsonPrimitive(emotion))
                put("gaze_x", JsonPrimitive(0f))
                put("gaze_y", JsonPrimitive(0f))
            },
        )
        if (!chirp.isNullOrBlank()) {
            postJson<OkResponse>(
                baseUrl,
                "/api/command",
                buildJsonObject {
                    put("type", JsonPrimitive("play_chirp"))
                    put("preset", JsonPrimitive(chirp))
                },
            )
        }
        return faceRes
    }

    suspend fun setMode(baseUrl: String, mode: String): Result<OkResponse> = postJson(
        baseUrl,
        "/api/mode",
        buildJsonObject { put("mode", JsonPrimitive(mode)) },
    )

    suspend fun gotoPoint(
        baseUrl: String,
        xMm: Float,
        yMm: Float,
        epoch: Int? = null,
    ): Result<OkResponse> = postJson(
        baseUrl,
        "/api/goto",
        buildJsonObject {
            put("x_mm", JsonPrimitive(xMm))
            put("y_mm", JsonPrimitive(yMm))
            if (epoch != null) put("epoch", JsonPrimitive(epoch))
        },
    )

    suspend fun ask(baseUrl: String, text: String): Result<AskResponse> = postJson(
        baseUrl,
        "/api/ask",
        buildJsonObject { put("text", JsonPrimitive(text)) },
        readTimeoutSec = 45,
    )

    suspend fun say(baseUrl: String, text: String, emotion: String = "speaking"): Result<OkResponse> =
        postJson(
            baseUrl,
            "/api/say",
            buildJsonObject {
                put("text", JsonPrimitive(text))
                put("emotion", JsonPrimitive(emotion))
            },
        )

    suspend fun calibrateCliffs(baseUrl: String, stage: String): Result<OkResponse> = postJson(
        baseUrl,
        "/api/calibrate-cliffs",
        buildJsonObject { put("stage", JsonPrimitive(stage)) },
    )

    suspend fun clearHazards(baseUrl: String): Result<OkResponse> =
        postJson(baseUrl, "/api/hazards/clear", buildJsonObject {})

    suspend fun addKeepoutLine(
        baseUrl: String,
        x1Mm: Float,
        y1Mm: Float,
        x2Mm: Float,
        y2Mm: Float,
        label: String = "Stairs / Cliff",
        marginMm: Float = 150f,
    ): Result<OkResponse> = postJson(
        baseUrl,
        "/api/keepouts",
        buildJsonObject {
            put("x1_mm", JsonPrimitive(x1Mm))
            put("y1_mm", JsonPrimitive(y1Mm))
            put("x2_mm", JsonPrimitive(x2Mm))
            put("y2_mm", JsonPrimitive(y2Mm))
            put("label", JsonPrimitive(label))
            put("margin_mm", JsonPrimitive(marginMm))
        },
    )

    suspend fun clearKeepouts(baseUrl: String): Result<OkResponse> =
        postJson(baseUrl, "/api/keepouts/clear", buildJsonObject {})

    suspend fun resetMap(baseUrl: String, scope: String = "full"): Result<OkResponse> = postJson(
        baseUrl,
        "/api/map/reset",
        buildJsonObject { put("scope", JsonPrimitive(scope)) },
    )

    suspend fun cycleFlashlight(baseUrl: String): Result<OkResponse> = postJson(
        baseUrl,
        "/api/flashlight",
        buildJsonObject { put("cycle", JsonPrimitive(true)) },
    )

    suspend fun setFlashlightPolicy(baseUrl: String, policy: String): Result<OkResponse> = postJson(
        baseUrl,
        "/api/flashlight",
        buildJsonObject { put("policy", JsonPrimitive(policy)) },
    )

    suspend fun toggleQuiet(baseUrl: String): Result<OkResponse> = postJson(
        baseUrl,
        "/api/quiet",
        buildJsonObject { put("toggle", JsonPrimitive(true)) },
    )

    suspend fun fetchSchedule(baseUrl: String): Result<ScheduleResponse> =
        getJson(baseUrl, "/api/schedule")

    suspend fun updateSchedule(
        baseUrl: String,
        enabled: Boolean? = null,
        startHour: Int? = null,
        endHour: Int? = null,
        intervalMins: Int? = null,
        maxRunMins: Int? = null,
        minLaunchVolts: Float? = null,
        silentNightMode: Boolean? = null,
        shortSurvey: Boolean? = null,
        shortRequireTag: Boolean? = null,
        resetFailures: Boolean = false,
    ): Result<ScheduleResponse> = postJson(
        baseUrl,
        "/api/schedule",
        buildJsonObject {
            enabled?.let { put("enabled", JsonPrimitive(it)) }
            startHour?.let { put("start_hour", JsonPrimitive(it.coerceIn(0, 23))) }
            endHour?.let { put("end_hour", JsonPrimitive(it.coerceIn(0, 23))) }
            intervalMins?.let { put("interval_mins", JsonPrimitive(it.coerceIn(20, 720))) }
            maxRunMins?.let { put("max_run_mins", JsonPrimitive(it.coerceIn(2, 25))) }
            minLaunchVolts?.let { put("min_launch_volts", JsonPrimitive(it.coerceIn(3.85f, 4.20f))) }
            silentNightMode?.let { put("silent_night_mode", JsonPrimitive(it)) }
            shortSurvey?.let { put("short_survey", JsonPrimitive(it)) }
            shortRequireTag?.let { put("short_require_tag", JsonPrimitive(it)) }
            if (resetFailures) put("reset_failures", JsonPrimitive(true))
        },
    )

    fun openCockpitWebSocket(
        baseUrl: String,
        onEvent: (CockpitWsEvent) -> Unit,
        onStateChanged: (connected: Boolean) -> Unit,
    ): WebSocket {
        val wsUrl = DriveMath.httpToWsUrl(baseUrl, "/ws/cockpit")
        val req = Request.Builder().url(wsUrl).build()
        return http.newWebSocket(
            req,
            object : WebSocketListener() {
                override fun onOpen(webSocket: WebSocket, response: Response) {
                    onStateChanged(true)
                }

                override fun onMessage(webSocket: WebSocket, text: String) {
                    runCatching {
                        VectorJson.decodeFromString<CockpitWsEvent>(text)
                    }.onSuccess { onEvent(it) }
                }

                override fun onClosed(webSocket: WebSocket, code: Int, reason: String) {
                    onStateChanged(false)
                }

                override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
                    onStateChanged(false)
                }
            },
        )
    }

    /**
     * Opens the calling WebSocket (`GET /ws/call?name=<caller>`) per CALLING-SPEC.md.
     * Opening the socket starts ringing; closing it from either side ends the call.
     */
    fun openCallWebSocket(
        baseUrl: String,
        callerName: String,
        onTextMessage: (String) -> Unit,
        onBinaryMessage: (ByteArray) -> Unit,
        onClosed: (wasClean: Boolean) -> Unit,
    ): WebSocket? {
        val wsUrl = CallProtocol.buildCallWsUrl(baseUrl, callerName) ?: return null
        val req = Request.Builder().url(wsUrl).build()
        return http.newWebSocket(
            req,
            object : WebSocketListener() {
                override fun onMessage(webSocket: WebSocket, text: String) {
                    onTextMessage(text)
                }

                override fun onMessage(webSocket: WebSocket, bytes: ByteString) {
                    onBinaryMessage(bytes.toByteArray())
                }

                override fun onClosing(webSocket: WebSocket, code: Int, reason: String) {
                    webSocket.close(1000, null)
                }

                override fun onClosed(webSocket: WebSocket, code: Int, reason: String) {
                    onClosed(true)
                }

                override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
                    onClosed(false)
                }
            },
        )
    }

    private suspend inline fun <reified T> getJson(baseUrl: String, path: String): Result<T> =
        withContext(Dispatchers.IO) {
            val url = "${DriveMath.normalizeServerUrl(baseUrl)}$path"
            runCatching {
                val req = Request.Builder().url(url).get().build()
                http.newCall(req).execute().use { resp ->
                    if (!resp.isSuccessful) throw IOException("HTTP ${resp.code}")
                    val body = resp.body?.string() ?: throw IOException("Empty response")
                    VectorJson.decodeFromString<T>(body)
                }
            }
        }

    private suspend inline fun <reified T> postJson(
        baseUrl: String,
        path: String,
        payload: JsonObject,
        readTimeoutSec: Long? = null,
    ): Result<T> = withContext(Dispatchers.IO) {
        val url = "${DriveMath.normalizeServerUrl(baseUrl)}$path"
        val client = if (readTimeoutSec != null) {
            http.newBuilder().readTimeout(readTimeoutSec, TimeUnit.SECONDS).build()
        } else {
            http
        }
        runCatching {
            val req = Request.Builder()
                .url(url)
                .post(payload.toString().toRequestBody(jsonMedia))
                .build()
            client.newCall(req).execute().use { resp ->
                if (!resp.isSuccessful) throw IOException("HTTP ${resp.code}")
                val body = resp.body?.string() ?: "{}"
                VectorJson.decodeFromString<T>(body)
            }
        }
    }

    companion object {
        fun defaultHttpClient(): OkHttpClient = OkHttpClient.Builder()
            .connectTimeout(4, TimeUnit.SECONDS)
            .readTimeout(6, TimeUnit.SECONDS)
            .writeTimeout(4, TimeUnit.SECONDS)
            .pingInterval(15, TimeUnit.SECONDS)
            .build()
    }
}
