package io.github.esko997.vectorbrain.ui

import android.app.Application
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.asImageBitmap
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import io.github.esko997.vectorbrain.data.DriveMath
import io.github.esko997.vectorbrain.data.MapRoutesLogic
import io.github.esko997.vectorbrain.data.RouteDraftState
import io.github.esko997.vectorbrain.data.ServerPrefs
import io.github.esko997.vectorbrain.data.VectorApiClient
import io.github.esko997.vectorbrain.protocol.CapabilitiesResponse
import io.github.esko997.vectorbrain.protocol.CockpitWsEvent
import io.github.esko997.vectorbrain.protocol.JournalResponse
import io.github.esko997.vectorbrain.protocol.LogEntry
import io.github.esko997.vectorbrain.protocol.MapSummary
import io.github.esko997.vectorbrain.protocol.SavedRoute
import io.github.esko997.vectorbrain.protocol.StatusResponse
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import okhttp3.WebSocket
import java.util.concurrent.atomic.AtomicBoolean

data class CockpitUiState(
    val serverUrl: String = "",
    val recentUrls: List<String> = emptyList(),
    val serverReachable: Boolean = false,
    val wsConnected: Boolean = false,
    val lastError: String? = null,
    val status: StatusResponse = StatusResponse(),
    val capabilities: CapabilitiesResponse = CapabilitiesResponse(),
    val logs: List<LogEntry> = emptyList(),
    val cameraFrame: ImageBitmap? = null,
    val map: MapSummary? = null,
    val mapBitmap: ImageBitmap? = null,
    val lastGotoTargetMm: Pair<Float, Float>? = null,
    val askingInFlight: Boolean = false,
    val lastReply: String? = null,
    val statusToast: String? = null,
    val showServerDialog: Boolean = false,
    val drivingActive: Boolean = false,
    val driveLeft: Float = 0f,
    val driveRight: Float = 0f,
    // Map & Routes page state
    val journal: JournalResponse? = null,
    val journalWindow: String = "all",
    val journalUnsupported: Boolean = false,
    val journalError: String? = null,
    val routeDraft: RouteDraftState = RouteDraftState(),
    val pinningLandmarkId: String? = null,
    val routeMutationInFlight: Boolean = false,
)

class CockpitViewModel(application: Application) : AndroidViewModel(application) {
    private val prefs = ServerPrefs(application)
    private val api = VectorApiClient()

    private val _ui = MutableStateFlow(
        CockpitUiState(
            serverUrl = prefs.getServerUrl(),
            recentUrls = prefs.getRecentUrls(),
            showServerDialog = prefs.getServerUrl().isBlank(),
        ),
    )
    val ui: StateFlow<CockpitUiState> = _ui.asStateFlow()

    private var foreground = false
    private var mapRoutesVisible = false
    private var statusJob: Job? = null
    private var camJob: Job? = null
    private var mapJob: Job? = null
    private var journalJob: Job? = null
    private var wsReconnectJob: Job? = null
    private var driveJob: Job? = null
    private var cockpitWs: WebSocket? = null

    private var lastKnownMapRevision: Long = -1L
    private var lastKnownJournalEpoch: Int? = null
    private val logsBootstrapped = AtomicBoolean(false)

    @Volatile private var curLeft: Float = 0f
    @Volatile private var curRight: Float = 0f
    @Volatile private var curLift: Float = 0f
    @Volatile private var curHead: Float = 0f

    fun onForeground() {
        foreground = true
        val url = _ui.value.serverUrl
        if (url.isNotBlank()) {
            startLoops(url)
        }
    }

    fun onBackground() {
        foreground = false
        stopDriveImmediate(emergency = _ui.value.drivingActive)
        stopLoops()
    }

    fun openServerDialog() {
        _ui.update { it.copy(showServerDialog = true, recentUrls = prefs.getRecentUrls()) }
    }

    fun dismissServerDialog() {
        _ui.update { it.copy(showServerDialog = false) }
    }

    fun saveServerUrl(rawUrl: String) {
        val normalized = prefs.setServerUrl(rawUrl)
        logsBootstrapped.set(false)
        lastKnownMapRevision = -1L
        lastKnownJournalEpoch = null
        _ui.update {
            it.copy(
                serverUrl = normalized,
                recentUrls = prefs.getRecentUrls(),
                showServerDialog = false,
                serverReachable = false,
                wsConnected = false,
                lastError = null,
                logs = emptyList(),
                cameraFrame = null,
                map = null,
                mapBitmap = null,
                journal = null,
                journalUnsupported = false,
                journalError = null,
                routeDraft = RouteDraftState(),
                pinningLandmarkId = null,
            )
        }
        stopLoops()
        if (foreground && normalized.isNotBlank()) {
            startLoops(normalized)
        }
    }

    suspend fun probeServerUrl(rawUrl: String): Result<StatusResponse> {
        val normalized = DriveMath.normalizeServerUrl(rawUrl)
        if (normalized.isBlank()) return Result.failure(IllegalArgumentException("Enter a URL"))
        return api.fetchStatus(normalized)
    }

    private fun startLoops(url: String) {
        stopLoops()
        connectWebSocket(url)

        viewModelScope.launch {
            api.fetchCapabilities(url).onSuccess { caps ->
                _ui.update {
                    it.copy(
                        capabilities = caps,
                        journalUnsupported = !caps.features.mapRoutes,
                    )
                }
                if (caps.features.mapRoutes && mapRoutesVisible && foreground) {
                    startJournalLoop(url)
                }
            }
        }

        statusJob = viewModelScope.launch {
            while (isActive && foreground) {
                val res = api.fetchStatus(url)
                res.onSuccess { st ->
                    val firstLoad = logsBootstrapped.compareAndSet(false, true)
                    val revChanged = st.mapRevision > 0 && st.mapRevision != lastKnownMapRevision
                    if (revChanged) lastKnownMapRevision = st.mapRevision

                    _ui.update { cur ->
                        val nextLogs = if (firstLoad || cur.logs.isEmpty()) {
                            st.logs.takeLast(100)
                        } else {
                            cur.logs
                        }
                        cur.copy(
                            serverReachable = true,
                            lastError = null,
                            status = st,
                            logs = nextLogs,
                        )
                    }
                    if (revChanged) {
                        refreshMapOnce(url)
                    }
                }.onFailure { err ->
                    _ui.update {
                        it.copy(
                            serverReachable = false,
                            lastError = err.message ?: "Connection failed",
                        )
                    }
                }
                delay(300)
            }
        }

        camJob = viewModelScope.launch {
            while (isActive && foreground) {
                val res = api.fetchSnapshotJpeg(url)
                res.onSuccess { bytes ->
                    val img = withContext(Dispatchers.Default) {
                        BitmapFactory.decodeByteArray(bytes, 0, bytes.size)?.asImageBitmap()
                    }
                    if (img != null) {
                        _ui.update { it.copy(cameraFrame = img) }
                    }
                }
                delay(280)
            }
        }

        mapJob = viewModelScope.launch {
            while (isActive && foreground) {
                refreshMapOnce(url)
                delay(1500)
            }
        }

        if (mapRoutesVisible && _ui.value.capabilities.features.mapRoutes) {
            startJournalLoop(url)
        }
    }

    private fun startJournalLoop(url: String) {
        journalJob?.cancel()
        journalJob = viewModelScope.launch {
            while (isActive && foreground && mapRoutesVisible) {
                if (_ui.value.capabilities.features.mapRoutes && !_ui.value.journalUnsupported) {
                    refreshJournalOnce(url, _ui.value.journalWindow)
                }
                delay(4000)
            }
        }
    }

    private fun stopLoops() {
        statusJob?.cancel()
        camJob?.cancel()
        mapJob?.cancel()
        journalJob?.cancel()
        wsReconnectJob?.cancel()
        statusJob = null
        camJob = null
        mapJob = null
        journalJob = null
        wsReconnectJob = null
        cockpitWs?.close(1000, "paused")
        cockpitWs = null
    }

    private fun connectWebSocket(url: String) {
        cockpitWs?.close(1000, "reconnect")
        cockpitWs = api.openCockpitWebSocket(
            baseUrl = url,
            onEvent = { ev -> handleWsEvent(url, ev) },
            onStateChanged = { connected ->
                _ui.update { it.copy(wsConnected = connected) }
                if (!connected && foreground && _ui.value.serverUrl == url) {
                    wsReconnectJob?.cancel()
                    wsReconnectJob = viewModelScope.launch {
                        delay(2000)
                        if (foreground && _ui.value.serverUrl == url) {
                            connectWebSocket(url)
                        }
                    }
                }
            },
        )
    }

    private fun handleWsEvent(url: String, ev: CockpitWsEvent) {
        when (ev.type) {
            "log" -> {
                val entry = ev.entry ?: return
                _ui.update { cur ->
                    val updated = (cur.logs + entry).takeLast(100)
                    cur.copy(logs = updated)
                }
            }
            "mode" -> {
                val m = ev.mode ?: return
                _ui.update { cur -> cur.copy(status = cur.status.copy(mode = m)) }
            }
            "flashlight" -> {
                val p = ev.policy ?: return
                _ui.update { cur -> cur.copy(status = cur.status.copy(flashlightPolicy = p)) }
            }
            "quiet" -> {
                val en = ev.quietEnabled
                val now = ev.quietNow
                _ui.update { cur ->
                    cur.copy(
                        status = cur.status.copy(
                            quietEnabled = en ?: cur.status.quietEnabled,
                            quietNow = now ?: cur.status.quietNow,
                        ),
                    )
                }
            }
            "map_updated" -> {
                ev.revision?.let { lastKnownMapRevision = it }
                viewModelScope.launch {
                    refreshMapOnce(url)
                    if (mapRoutesVisible && _ui.value.capabilities.features.mapRoutes) {
                        refreshJournalOnce(url, _ui.value.journalWindow)
                    }
                }
            }
            "schedule" -> {
                _ui.update { cur ->
                    cur.copy(
                        status = cur.status.copy(
                            schedule = ev.schedule ?: cur.status.schedule,
                            dockStats = ev.dockStats ?: cur.status.dockStats,
                        ),
                    )
                }
            }
        }
    }

    private suspend fun refreshMapOnce(url: String) {
        api.fetchMap(url).onSuccess { summary ->
            val bmp = withContext(Dispatchers.Default) { buildOccupancyBitmap(summary) }
            _ui.update { it.copy(map = summary, mapBitmap = bmp) }
        }
    }

    private fun buildOccupancyBitmap(m: MapSummary): ImageBitmap? {
        val w = m.widthCells
        val h = m.heightCells
        if (w <= 0 || h <= 0 || m.cells.size < w * h) return null
        val pixels = IntArray(w * h)
        for (y in 0 until h) {
            val py = h - 1 - y
            val rowSrc = y * w
            val rowDst = py * w
            for (x in 0 until w) {
                val v = m.cells[rowSrc + x]
                pixels[rowDst + x] = when {
                    v < -6 -> 0xFF143444.toInt() // explored free space
                    v > 12 -> 0xFFE65A5A.toInt() // obstacle / wall
                    else -> 0xFF090D13.toInt()   // unknown
                }
            }
        }
        return Bitmap.createBitmap(pixels, w, h, Bitmap.Config.ARGB_8888).asImageBitmap()
    }

    // --- Manual Drive (Deadman Heartbeat) ---

    fun setJoystickDrive(x: Float, y: Float) {
        val wheels = DriveMath.joystickToWheels(x, y)
        curLeft = wheels.left
        curRight = wheels.right
        val active = wheels.left != 0f || wheels.right != 0f || curLift != 0f || curHead != 0f
        _ui.update { it.copy(drivingActive = active, driveLeft = wheels.left, driveRight = wheels.right) }
        ensureDriveLoop(active)
    }

    fun setAuxDrive(lift: Float, head: Float) {
        curLift = lift
        curHead = head
        val active = curLeft != 0f || curRight != 0f || curLift != 0f || curHead != 0f
        _ui.update { it.copy(drivingActive = active) }
        ensureDriveLoop(active)
    }

    fun stopDriveImmediate(emergency: Boolean = false) {
        curLeft = 0f
        curRight = 0f
        curLift = 0f
        curHead = 0f
        driveJob?.cancel()
        driveJob = null
        _ui.update { it.copy(drivingActive = false, driveLeft = 0f, driveRight = 0f) }
        val url = _ui.value.serverUrl
        if (url.isBlank()) return
        viewModelScope.launch {
            if (emergency) {
                api.emergencyStop(url)
            } else {
                api.setMotors(url, 0f, 0f, 0f, 0f, ttlMs = 100)
            }
        }
    }

    private fun ensureDriveLoop(active: Boolean) {
        val url = _ui.value.serverUrl
        if (url.isBlank()) return
        if (!active) {
            driveJob?.cancel()
            driveJob = null
            viewModelScope.launch {
                api.setMotors(url, 0f, 0f, 0f, 0f, ttlMs = 100)
            }
            return
        }
        if (driveJob?.isActive == true) return
        driveJob = viewModelScope.launch {
            while (isActive) {
                val l = curLeft
                val r = curRight
                val li = curLift
                val hd = curHead
                api.setMotors(url, l, r, li, hd, ttlMs = 350)
                if (l == 0f && r == 0f && li == 0f && hd == 0f) break
                delay(150)
            }
        }
    }

    // --- High-level Controls ---

    fun emergencyStop() {
        stopDriveImmediate(emergency = true)
        showToast("E-STOP sent")
    }

    fun setMode(mode: String) {
        val url = _ui.value.serverUrl.ifBlank { return }
        viewModelScope.launch {
            api.setMode(url, mode).onSuccess {
                _ui.update { cur -> cur.copy(status = cur.status.copy(mode = mode)) }
            }
        }
    }

    fun emote(emotion: String, chirp: String?) {
        val url = _ui.value.serverUrl.ifBlank { return }
        viewModelScope.launch { api.emote(url, emotion, chirp) }
    }

    fun cycleFlashlight() {
        val url = _ui.value.serverUrl.ifBlank { return }
        viewModelScope.launch {
            api.cycleFlashlight(url).onSuccess { resp ->
                resp.policy?.let { p ->
                    _ui.update { cur -> cur.copy(status = cur.status.copy(flashlightPolicy = p)) }
                }
            }
        }
    }

    fun setFlashlightPolicy(policy: String) {
        val url = _ui.value.serverUrl.ifBlank { return }
        viewModelScope.launch {
            api.setFlashlightPolicy(url, policy).onSuccess { resp ->
                resp.policy?.let { p ->
                    _ui.update { cur -> cur.copy(status = cur.status.copy(flashlightPolicy = p)) }
                }
            }
        }
    }

    fun toggleQuiet() {
        val url = _ui.value.serverUrl.ifBlank { return }
        viewModelScope.launch {
            api.toggleQuiet(url).onSuccess { resp ->
                _ui.update { cur ->
                    cur.copy(
                        status = cur.status.copy(
                            quietEnabled = resp.quietEnabled ?: cur.status.quietEnabled,
                            quietNow = resp.quietNow ?: cur.status.quietNow,
                        ),
                    )
                }
            }
        }
    }

    fun toggleSchedule() {
        val url = _ui.value.serverUrl.ifBlank { return }
        val curSched = _ui.value.status.schedule
        val targetEnabled = if (curSched.isPaused) true else !curSched.enabled
        viewModelScope.launch {
            api.updateSchedule(
                baseUrl = url,
                enabled = targetEnabled,
                resetFailures = true,
            ).onSuccess { resp ->
                _ui.update { cur ->
                    cur.copy(
                        status = cur.status.copy(
                            schedule = resp.schedule,
                            dockStats = resp.dockStats,
                        ),
                    )
                }
                showToast(if (resp.schedule.enabled) "Auto Map enabled" else "Auto Map disabled")
            }
        }
    }

    fun saveSchedule(
        enabled: Boolean,
        startHour: Int,
        endHour: Int,
        intervalMins: Int,
        maxRunMins: Int,
        silentNightMode: Boolean,
    ) {
        val url = _ui.value.serverUrl.ifBlank { return }
        viewModelScope.launch {
            api.updateSchedule(
                baseUrl = url,
                enabled = enabled,
                startHour = startHour,
                endHour = endHour,
                intervalMins = intervalMins,
                maxRunMins = maxRunMins,
                silentNightMode = silentNightMode,
                resetFailures = true,
            ).onSuccess { resp ->
                _ui.update { cur ->
                    cur.copy(
                        status = cur.status.copy(
                            schedule = resp.schedule,
                            dockStats = resp.dockStats,
                        ),
                    )
                }
                showToast(
                    "Schedule saved (${"%02d".format(resp.schedule.startHour)}:00–${"%02d".format(resp.schedule.endHour)}:00, every ${resp.schedule.intervalMins}m)",
                )
            }
        }
    }

    fun calibrateCliffs(stage: String) {
        val url = _ui.value.serverUrl.ifBlank { return }
        viewModelScope.launch {
            api.calibrateCliffs(url, stage).onSuccess {
                val label = if (stage == "air") "Mid-air cliff calibration requested" else "Dark-floor cliff calibration requested"
                showToast(label)
            }
        }
    }

    fun clearHazards() {
        val url = _ui.value.serverUrl.ifBlank { return }
        viewModelScope.launch {
            api.clearHazards(url).onSuccess {
                refreshMapOnce(url)
                showToast("Cleared hazards")
            }
        }
    }

    fun addKeepoutLine(x1Mm: Float, y1Mm: Float, x2Mm: Float, y2Mm: Float) {
        val url = _ui.value.serverUrl.ifBlank { return }
        viewModelScope.launch {
            api.addKeepoutLine(url, x1Mm, y1Mm, x2Mm, y2Mm).onSuccess {
                refreshMapOnce(url)
                showToast("Added No-Go barrier")
            }
        }
    }

    fun clearKeepouts() {
        val url = _ui.value.serverUrl.ifBlank { return }
        viewModelScope.launch {
            api.clearKeepouts(url).onSuccess {
                refreshMapOnce(url)
                showToast("Cleared No-Go walls")
            }
        }
    }

    fun resetMap(scope: String = "full") {
        val url = _ui.value.serverUrl.ifBlank { return }
        viewModelScope.launch {
            api.resetMap(url, scope).onSuccess {
                if (scope == "full") {
                    _ui.update { it.copy(lastGotoTargetMm = null) }
                }
                refreshMapOnce(url)
                val msg = if (scope == "dock_templates") {
                    "Cleared dock templates (will re-learn)"
                } else {
                    "Relocated dock — map reset to (0,0)"
                }
                showToast(msg)
            }
        }
    }

    fun gotoWorldPoint(xMm: Float, yMm: Float) {
        val url = _ui.value.serverUrl.ifBlank { return }
        _ui.update { it.copy(lastGotoTargetMm = xMm to yMm) }
        viewModelScope.launch {
            api.gotoPoint(url, xMm, yMm).onSuccess {
                showToast("Navigating to (${"%.2f".format(xMm / 1000f)}, ${"%.2f".format(yMm / 1000f)}) m")
            }
        }
    }

    fun askVector(text: String) {
        val trimmed = text.trim()
        val url = _ui.value.serverUrl
        if (trimmed.isEmpty() || url.isBlank()) return
        _ui.update { it.copy(askingInFlight = true) }
        viewModelScope.launch {
            api.ask(url, trimmed)
                .onSuccess { resp ->
                    _ui.update {
                        it.copy(
                            askingInFlight = false,
                            lastReply = resp.reply ?: resp.error,
                        )
                    }
                }
                .onFailure { err ->
                    _ui.update {
                        it.copy(
                            askingInFlight = false,
                            lastReply = "Error: ${err.message}",
                        )
                    }
                }
        }
    }

    fun sayVector(text: String) {
        val trimmed = text.trim()
        val url = _ui.value.serverUrl
        if (trimmed.isEmpty() || url.isBlank()) return
        viewModelScope.launch {
            api.say(url, trimmed).onSuccess { showToast("Speaking: ${trimmed.take(28)}") }
        }
    }

    fun clearToast() {
        _ui.update { it.copy(statusToast = null) }
    }

    // --- Map & Routes Page ---

    fun setMapRoutesVisible(visible: Boolean) {
        if (mapRoutesVisible == visible) return
        mapRoutesVisible = visible
        val url = _ui.value.serverUrl
        if (visible && foreground && url.isNotBlank() && _ui.value.capabilities.features.mapRoutes) {
            startJournalLoop(url)
        } else if (!visible) {
            journalJob?.cancel()
            journalJob = null
            _ui.update { it.copy(pinningLandmarkId = null) }
        }
    }

    fun setJournalWindow(window: String) {
        if (window !in listOf("24h", "7d", "all")) return
        _ui.update { it.copy(journalWindow = window) }
        val url = _ui.value.serverUrl.ifBlank { return }
        if (_ui.value.capabilities.features.mapRoutes && !_ui.value.journalUnsupported) {
            viewModelScope.launch { refreshJournalOnce(url, window) }
        }
    }

    fun refreshJournalNow() {
        val url = _ui.value.serverUrl.ifBlank { return }
        if (_ui.value.capabilities.features.mapRoutes) {
            viewModelScope.launch { refreshJournalOnce(url, _ui.value.journalWindow) }
        }
    }

    fun dismissJournalError() {
        _ui.update { it.copy(journalError = null) }
    }

    fun addRoutePoint(xMm: Float, yMm: Float) {
        if (_ui.value.routeDraft.points.size >= MapRoutesLogic.MAX_ROUTE_POINTS) {
            showToast("Max ${MapRoutesLogic.MAX_ROUTE_POINTS} waypoints reached")
            return
        }
        _ui.update { it.copy(routeDraft = it.routeDraft.addPoint(xMm, yMm), journalError = null) }
    }

    fun undoRoutePoint() {
        _ui.update { it.copy(routeDraft = it.routeDraft.undoLastPoint()) }
    }

    fun clearRouteDraft() {
        _ui.update { it.copy(routeDraft = it.routeDraft.clearAll(), journalError = null) }
    }

    fun setRouteName(name: String) {
        _ui.update { it.copy(routeDraft = it.routeDraft.withName(name)) }
    }

    fun setRouteReturnHome(returnHome: Boolean) {
        _ui.update { it.copy(routeDraft = it.routeDraft.withReturnHome(returnHome)) }
    }

    fun loadSavedRoute(route: SavedRoute) {
        _ui.update { it.copy(routeDraft = it.routeDraft.loadSaved(route), journalError = null) }
        showToast("Loaded route '${route.name}'")
    }

    fun previewRouteDraft() {
        val url = _ui.value.serverUrl.ifBlank { return }
        val draft = _ui.value.routeDraft
        if (!draft.canPreview) {
            _ui.update { it.copy(journalError = "Tap 1–${MapRoutesLogic.MAX_ROUTE_POINTS} points on the map first") }
            return
        }
        val epoch = currentJournalEpoch()
        _ui.update { it.copy(routeMutationInFlight = true, journalError = null) }
        viewModelScope.launch {
            api.previewRoute(
                baseUrl = url,
                epoch = epoch,
                points = draft.points,
                returnHome = draft.returnHome,
                name = draft.name,
            ).onSuccess { resp ->
                if (resp.ok) {
                    _ui.update {
                        it.copy(
                            routeMutationInFlight = false,
                            routeDraft = it.routeDraft.withPreview(resp.path, resp.lengthMm),
                        )
                    }
                    showToast("Preview ready (${MapRoutesLogic.formatDistance(resp.lengthMm)})")
                } else {
                    _ui.update {
                        it.copy(
                            routeMutationInFlight = false,
                            journalError = resp.error ?: "Preview failed",
                        )
                    }
                }
            }.onFailure { err ->
                _ui.update {
                    it.copy(
                        routeMutationInFlight = false,
                        journalError = err.message ?: "Preview request failed",
                    )
                }
            }
        }
    }

    fun saveRouteDraft() {
        val url = _ui.value.serverUrl.ifBlank { return }
        val draft = _ui.value.routeDraft
        val trimmedName = draft.name.trim()
        if (trimmedName.isEmpty()) {
            _ui.update { it.copy(journalError = "Enter a route name before saving") }
            return
        }
        if (draft.points.isEmpty() || draft.points.size > MapRoutesLogic.MAX_ROUTE_POINTS) {
            _ui.update { it.copy(journalError = "Route requires 1–${MapRoutesLogic.MAX_ROUTE_POINTS} points") }
            return
        }
        val epoch = currentJournalEpoch()
        _ui.update { it.copy(routeMutationInFlight = true, journalError = null) }
        viewModelScope.launch {
            api.saveRoute(
                baseUrl = url,
                epoch = epoch,
                name = trimmedName,
                points = draft.points,
                returnHome = draft.returnHome,
                id = draft.editingRouteId,
            ).onSuccess { resp ->
                if (resp.ok && resp.route != null) {
                    _ui.update {
                        it.copy(
                            routeMutationInFlight = false,
                            routeDraft = it.routeDraft.onSaved(resp.route),
                        )
                    }
                    refreshJournalOnce(url, _ui.value.journalWindow)
                    showToast("Saved route '${resp.route.name}'")
                } else {
                    _ui.update {
                        it.copy(
                            routeMutationInFlight = false,
                            journalError = resp.error ?: "Save failed",
                        )
                    }
                }
            }.onFailure { err ->
                _ui.update {
                    it.copy(
                        routeMutationInFlight = false,
                        journalError = err.message ?: "Save request failed",
                    )
                }
            }
        }
    }

    /**
     * Starts an explicitly user-confirmed SAVED route. Never called automatically.
     */
    fun startConfirmedSavedRoute(route: SavedRoute) {
        val url = _ui.value.serverUrl.ifBlank { return }
        val blocker = MapRoutesLogic.computeBlockedReason(_ui.value.serverReachable, _ui.value.status)
        if (blocker != null) {
            _ui.update { it.copy(journalError = blocker) }
            return
        }
        val epoch = currentJournalEpoch()
        _ui.update { it.copy(routeMutationInFlight = true, journalError = null) }
        viewModelScope.launch {
            api.startSavedRoute(
                baseUrl = url,
                epoch = epoch,
                id = route.id,
                confirm = true,
            ).onSuccess { resp ->
                _ui.update { it.copy(routeMutationInFlight = false) }
                if (resp.ok) {
                    refreshJournalOnce(url, _ui.value.journalWindow)
                    showToast("Started route '${route.name}'")
                } else {
                    _ui.update { it.copy(journalError = resp.error ?: "Route start rejected") }
                }
            }.onFailure { err ->
                _ui.update {
                    it.copy(
                        routeMutationInFlight = false,
                        journalError = err.message ?: "Failed to start route",
                    )
                }
            }
        }
    }

    fun stopActiveRoute() {
        val url = _ui.value.serverUrl.ifBlank { return }
        _ui.update { it.copy(routeMutationInFlight = true, journalError = null) }
        viewModelScope.launch {
            api.stopRoute(url).onSuccess { resp ->
                _ui.update { it.copy(routeMutationInFlight = false) }
                if (resp.ok) {
                    refreshJournalOnce(url, _ui.value.journalWindow)
                    showToast("Stopped active route")
                } else {
                    _ui.update { it.copy(journalError = resp.error ?: "Failed to stop route") }
                }
            }.onFailure { err ->
                _ui.update {
                    it.copy(
                        routeMutationInFlight = false,
                        journalError = err.message ?: "Stop route request failed",
                    )
                }
            }
        }
    }

    fun deleteSavedRoute(route: SavedRoute) {
        val url = _ui.value.serverUrl.ifBlank { return }
        val epoch = currentJournalEpoch()
        _ui.update { it.copy(routeMutationInFlight = true, journalError = null) }
        viewModelScope.launch {
            api.deleteRoute(url, epoch = epoch, id = route.id).onSuccess { resp ->
                if (resp.ok) {
                    _ui.update { cur ->
                        val nextDraft = if (cur.routeDraft.editingRouteId == route.id) {
                            cur.routeDraft.copy(editingRouteId = null, dirty = cur.routeDraft.points.isNotEmpty())
                        } else {
                            cur.routeDraft
                        }
                        cur.copy(routeMutationInFlight = false, routeDraft = nextDraft)
                    }
                    refreshJournalOnce(url, _ui.value.journalWindow)
                    showToast("Deleted route '${route.name}'")
                } else {
                    _ui.update {
                        it.copy(
                            routeMutationInFlight = false,
                            journalError = resp.error ?: "Delete failed",
                        )
                    }
                }
            }.onFailure { err ->
                _ui.update {
                    it.copy(
                        routeMutationInFlight = false,
                        journalError = err.message ?: "Delete request failed",
                    )
                }
            }
        }
    }

    fun startPinLandmark(landmarkId: String) {
        _ui.update { it.copy(pinningLandmarkId = landmarkId, journalError = null) }
    }

    fun cancelPinLandmark() {
        _ui.update { it.copy(pinningLandmarkId = null) }
    }

    fun pinLandmarkAt(xMm: Float, yMm: Float) {
        val id = _ui.value.pinningLandmarkId ?: return
        val url = _ui.value.serverUrl.ifBlank { return }
        val epoch = currentJournalEpoch()
        _ui.update { it.copy(pinningLandmarkId = null, routeMutationInFlight = true, journalError = null) }
        viewModelScope.launch {
            api.anchorLandmark(url, epoch = epoch, id = id, xMm = xMm, yMm = yMm).onSuccess { resp ->
                _ui.update { it.copy(routeMutationInFlight = false) }
                if (resp.ok) {
                    refreshJournalOnce(url, _ui.value.journalWindow)
                    showToast("Pinned landmark '$id'")
                } else {
                    _ui.update { it.copy(journalError = resp.error ?: "Failed to pin landmark") }
                }
            }.onFailure { err ->
                _ui.update {
                    it.copy(
                        routeMutationInFlight = false,
                        journalError = err.message ?: "Anchor request failed",
                    )
                }
            }
        }
    }

    fun unpinLandmark(landmarkId: String) {
        val url = _ui.value.serverUrl.ifBlank { return }
        val epoch = currentJournalEpoch()
        _ui.update { it.copy(routeMutationInFlight = true, journalError = null) }
        viewModelScope.launch {
            api.anchorLandmark(url, epoch = epoch, id = landmarkId, xMm = null, yMm = null).onSuccess { resp ->
                _ui.update { it.copy(routeMutationInFlight = false) }
                if (resp.ok) {
                    refreshJournalOnce(url, _ui.value.journalWindow)
                    showToast("Unpinned landmark '$landmarkId'")
                } else {
                    _ui.update { it.copy(journalError = resp.error ?: "Failed to unpin landmark") }
                }
            }.onFailure { err ->
                _ui.update {
                    it.copy(
                        routeMutationInFlight = false,
                        journalError = err.message ?: "Unpin request failed",
                    )
                }
            }
        }
    }

    private fun currentJournalEpoch(): Int = _ui.value.journal?.epoch ?: 1

    private suspend fun refreshJournalOnce(url: String, window: String) {
        api.fetchJournal(url, window).onSuccess { resp ->
            val prevEpoch = lastKnownJournalEpoch
            val epochChanged = prevEpoch != null && prevEpoch != resp.epoch
            lastKnownJournalEpoch = resp.epoch
            _ui.update { cur ->
                val nextDraft = if (epochChanged) {
                    RouteDraftState(returnHome = cur.routeDraft.returnHome)
                } else {
                    cur.routeDraft
                }
                cur.copy(
                    journal = resp,
                    journalUnsupported = false,
                    routeDraft = nextDraft,
                )
            }
        }.onFailure { err ->
            val msg = err.message.orEmpty()
            if (msg.contains("HTTP 404") || msg.contains("HTTP 405")) {
                _ui.update { it.copy(journalUnsupported = true) }
            }
        }
    }

    private fun showToast(msg: String) {
        _ui.update { it.copy(statusToast = msg) }
        viewModelScope.launch {
            delay(2400)
            _ui.update { if (it.statusToast == msg) it.copy(statusToast = null) else it }
        }
    }

    override fun onCleared() {
        super.onCleared()
        stopLoops()
    }
}
