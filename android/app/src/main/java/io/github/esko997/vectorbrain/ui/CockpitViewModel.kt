package io.github.esko997.vectorbrain.ui

import android.app.Application
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.asImageBitmap
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import io.github.esko997.vectorbrain.data.CallAction
import io.github.esko997.vectorbrain.data.CallAudioDeviceSnapshot
import io.github.esko997.vectorbrain.data.CallAudioEngine
import io.github.esko997.vectorbrain.data.CallAudioRoutePreference
import io.github.esko997.vectorbrain.data.CallAudioRouteState
import io.github.esko997.vectorbrain.data.CallAudioRouting
import io.github.esko997.vectorbrain.data.CallPhase
import io.github.esko997.vectorbrain.data.CallProtocol
import io.github.esko997.vectorbrain.data.CallSnapshot
import io.github.esko997.vectorbrain.data.CallStateMachine
import io.github.esko997.vectorbrain.data.DriveMath
import io.github.esko997.vectorbrain.data.DriveSpeedMode
import io.github.esko997.vectorbrain.data.IncomingAudioMeter
import io.github.esko997.vectorbrain.data.ManualDriveGate
import io.github.esko997.vectorbrain.data.MapRoutesLogic
import io.github.esko997.vectorbrain.data.MotorDispatch
import io.github.esko997.vectorbrain.data.PendingGotoTarget
import io.github.esko997.vectorbrain.data.ProjectedRangePoint
import io.github.esko997.vectorbrain.data.RouteDraftState
import io.github.esko997.vectorbrain.data.ScheduleLogic
import io.github.esko997.vectorbrain.data.ServerPrefs
import io.github.esko997.vectorbrain.data.SurveyLogic
import io.github.esko997.vectorbrain.data.VectorApiClient
import io.github.esko997.vectorbrain.protocol.ActiveRouteStatus
import io.github.esko997.vectorbrain.protocol.CapabilitiesResponse
import io.github.esko997.vectorbrain.protocol.CockpitWsEvent
import io.github.esko997.vectorbrain.protocol.JournalResponse
import io.github.esko997.vectorbrain.protocol.LogEntry
import io.github.esko997.vectorbrain.protocol.MapSummary
import io.github.esko997.vectorbrain.protocol.SavedRoute
import io.github.esko997.vectorbrain.protocol.StatusResponse
import io.github.esko997.vectorbrain.protocol.SurveyResponse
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
import okio.ByteString
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicLong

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
    val pendingGotoTarget: PendingGotoTarget? = null,
    val askingInFlight: Boolean = false,
    val lastReply: String? = null,
    val statusToast: String? = null,
    val showServerDialog: Boolean = false,
    val drivingActive: Boolean = false,
    val driveLeft: Float = 0f,
    val driveRight: Float = 0f,
    val driveSpeedMode: DriveSpeedMode = DriveSpeedMode.Regular,
    // Map & Routes page state
    val journal: JournalResponse? = null,
    val journalWindow: String = "all",
    val journalUnsupported: Boolean = false,
    val journalRefreshFailed: Boolean = false,
    val lastKnownActiveRoute: ActiveRouteStatus? = null,
    val routeStartUncertain: Boolean = false,
    val stopInFlight: Boolean = false,
    val journalError: String? = null,
    val routeDraft: RouteDraftState = RouteDraftState(),
    val pinningLandmarkId: String? = null,
    val pendingConfirmStartRoute: SavedRoute? = null,
    val pendingDeleteRoute: SavedRoute? = null,
    val routeMutationInFlight: Boolean = false,
    // Read-only range survey state (never mixed with routes/navigation)
    val survey: SurveyResponse? = null,
    val surveyUnsupported: Boolean = false,
    val surveyLoading: Boolean = false,
    val surveyError: String? = null,
    val showSurveyRanges: Boolean = false,
    val surveyOnlyRepeated: Boolean = false,
    val surveyOnlyMeasuredTrips: Boolean = false,
    val surveyForwardOffsetMm: Float = 0f,
    val selectedSurveyPointId: String? = null,
    val selectedSurveyTripId: Long? = null,
    // Calling through Vector state (strictly isolated from motors/autonomy)
    val callerName: String = "",
    val callState: CallSnapshot = CallSnapshot(),
    val callAudioRoute: CallAudioRouteState = CallAudioRouteState(),
    val callIncomingAudio: IncomingAudioMeter = IncomingAudioMeter(),
    val showCallScreen: Boolean = false,
)

class CockpitViewModel(application: Application) : AndroidViewModel(application) {
    private val prefs = ServerPrefs(application)
    private val api = VectorApiClient()

    private val _ui = MutableStateFlow(
        CockpitUiState(
            serverUrl = prefs.getServerUrl(),
            recentUrls = prefs.getRecentUrls(),
            callerName = prefs.getCallerName(),
            showServerDialog = prefs.getServerUrl().isBlank(),
        ),
    )
    val ui: StateFlow<CockpitUiState> = _ui.asStateFlow()

    private var foreground = false
    private var mapRoutesVisible = false
    private var surveyTabVisible = false
    private var statusJob: Job? = null
    private var camJob: Job? = null
    private var mapJob: Job? = null
    private var journalJob: Job? = null
    private var wsReconnectJob: Job? = null
    private var driveJob: Job? = null
    private var callTimerJob: Job? = null
    private var cockpitWs: WebSocket? = null
    @Volatile private var callWs: WebSocket? = null
    private var callAudioEngine: CallAudioEngine? = null
    private val callMachine = CallStateMachine()
    private val callSessionSeq = AtomicLong(0L)
    private val incomingAudioLock = Any()
    private var incomingFramesCount: Long = 0L
    private var lastIncomingFrameMs: Long? = null
    private var recentIncomingPeak: Float = 0f
    private var lastMeterEmitMs: Long = 0L
    @Volatile private var pendingCallRoutePreference: CallAudioRoutePreference = CallAudioRoutePreference.Auto

    private var lastKnownMapRevision: Long = -1L
    private var lastKnownJournalEpoch: Int? = null
    private var capabilitiesLoadedForUrl: String? = null
    private var startSentAtMs: Long = 0L
    private val logsBootstrapped = AtomicBoolean(false)
    private val surveyRequestToken = AtomicLong(0L)
    private val driveGate = ManualDriveGate()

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
        hangupCallIfActive()
        stopDriveImmediate(emergency = _ui.value.drivingActive)
        stopLoops()
        _ui.update {
            it.copy(
                pinningLandmarkId = null,
                pendingConfirmStartRoute = null,
                pendingDeleteRoute = null,
                survey = null,
                surveyUnsupported = false,
                surveyLoading = false,
                surveyError = null,
                showSurveyRanges = false,
                surveyOnlyMeasuredTrips = false,
                selectedSurveyPointId = null,
                selectedSurveyTripId = null,
            )
        }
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
        surveyRequestToken.incrementAndGet()
        hangupCallIfActive()
        clearLocalDriveState()
        lastKnownMapRevision = -1L
        lastKnownJournalEpoch = null
        capabilitiesLoadedForUrl = null
        _ui.update {
            it.copy(
                serverUrl = normalized,
                recentUrls = prefs.getRecentUrls(),
                showServerDialog = false,
                showCallScreen = false,
                callState = callMachine.resetToIdle(),
                serverReachable = false,
                wsConnected = false,
                lastError = null,
                drivingActive = false,
                driveLeft = 0f,
                driveRight = 0f,
                status = it.status.copy(mappingStorageIssue = null),
                logs = emptyList(),
                cameraFrame = null,
                map = null,
                mapBitmap = null,
                lastGotoTargetMm = null,
                pendingGotoTarget = null,
                journal = null,
                journalUnsupported = false,
                journalRefreshFailed = false,
                lastKnownActiveRoute = null,
                routeStartUncertain = false,
                stopInFlight = false,
                journalError = null,
                routeDraft = RouteDraftState(),
                pinningLandmarkId = null,
                pendingConfirmStartRoute = null,
                pendingDeleteRoute = null,
                survey = null,
                surveyUnsupported = false,
                surveyLoading = false,
                surveyError = null,
                showSurveyRanges = false,
                surveyOnlyMeasuredTrips = false,
                selectedSurveyPointId = null,
                selectedSurveyTripId = null,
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

        fetchCapabilitiesFor(url)

        statusJob = viewModelScope.launch {
            while (isActive && foreground) {
                val res = api.fetchStatus(url)
                res.onSuccess { st ->
                    if (_ui.value.serverUrl != url) return@onSuccess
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
                    if (capabilitiesLoadedForUrl != url) {
                        fetchCapabilitiesFor(url)
                    }
                    if (revChanged) {
                        refreshMapOnce(url)
                    }
                }.onFailure { err ->
                    if (_ui.value.serverUrl != url) return@onFailure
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
            if (_ui.value.serverUrl != url) return@onSuccess
            val bmp = withContext(Dispatchers.Default) { buildOccupancyBitmap(summary) }
            var applied = false
            _ui.update { cur ->
                if (cur.serverUrl != url) {
                    applied = false
                    cur
                } else {
                    applied = true
                    val validPending = if (MapRoutesLogic.isPendingGotoValidForMap(cur.pendingGotoTarget, summary)) {
                        cur.pendingGotoTarget
                    } else {
                        null
                    }
                    cur.copy(map = summary, mapBitmap = bmp, pendingGotoTarget = validPending)
                }
            }
            if (!applied) return@onSuccess
            if (mapRoutesVisible &&
                _ui.value.capabilities.features.mapRoutes &&
                MapRoutesLogic.isMapJournalEpochMismatch(summary, _ui.value.journal)
            ) {
                refreshJournalOnce(url, _ui.value.journalWindow)
            }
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

    private fun clearLocalDriveState() {
        curLeft = 0f
        curRight = 0f
        curLift = 0f
        curHead = 0f
        driveJob?.cancel()
        driveJob = null
        driveGate.onServerChanged()
        _ui.update { it.copy(drivingActive = false, driveLeft = 0f, driveRight = 0f) }
    }

    /**
     * Switches manual joystick speed profile (Regular vs Sport) without touching
     * current motor commands or ManualDriveGate; the new cap takes effect on the
     * next joystick input, and never persists across app restarts.
     */
    fun setDriveSpeedMode(mode: DriveSpeedMode) {
        _ui.update { it.copy(driveSpeedMode = mode) }
    }

    fun setJoystickDrive(x: Float, y: Float) {
        val url = _ui.value.serverUrl
        val wheels = DriveMath.joystickToWheels(x, y, _ui.value.driveSpeedMode)
        if (url.isBlank()) {
            clearLocalDriveState()
            return
        }
        curLeft = wheels.left
        curRight = wheels.right
        val active = curLeft != 0f || curRight != 0f || curLift != 0f || curHead != 0f
        _ui.update { it.copy(drivingActive = active, driveLeft = wheels.left, driveRight = wheels.right) }
        applyDriveDispatch(url, driveGate.onDriveInput(curLeft, curRight, curLift, curHead))
    }

    fun setAuxDrive(lift: Float, head: Float) {
        val url = _ui.value.serverUrl
        if (url.isBlank()) {
            clearLocalDriveState()
            return
        }
        curLift = lift
        curHead = head
        val active = curLeft != 0f || curRight != 0f || curLift != 0f || curHead != 0f
        _ui.update { it.copy(drivingActive = active) }
        applyDriveDispatch(url, driveGate.onDriveInput(curLeft, curRight, curLift, curHead))
    }

    fun stopDriveImmediate(emergency: Boolean = false) {
        curLeft = 0f
        curRight = 0f
        curLift = 0f
        curHead = 0f
        driveJob?.cancel()
        driveJob = null
        val dispatch = driveGate.onStopRequested(emergency = emergency)
        _ui.update { it.copy(drivingActive = false, driveLeft = 0f, driveRight = 0f) }
        val url = _ui.value.serverUrl
        if (url.isBlank()) return
        when (dispatch) {
            MotorDispatch.SendEmergencyStop -> viewModelScope.launch { api.emergencyStop(url) }
            MotorDispatch.SendStopZero -> viewModelScope.launch { api.setMotors(url, 0f, 0f, 0f, 0f, ttlMs = 100) }
            MotorDispatch.None, MotorDispatch.SendMotors -> Unit
        }
    }

    private fun applyDriveDispatch(url: String, dispatch: MotorDispatch) {
        when (dispatch) {
            MotorDispatch.None -> Unit
            MotorDispatch.SendStopZero -> {
                driveJob?.cancel()
                driveJob = null
                viewModelScope.launch {
                    api.setMotors(url, 0f, 0f, 0f, 0f, ttlMs = 100)
                }
            }
            MotorDispatch.SendEmergencyStop -> {
                driveJob?.cancel()
                driveJob = null
                viewModelScope.launch {
                    api.emergencyStop(url)
                }
            }
            MotorDispatch.SendMotors -> {
                if (driveJob?.isActive == true) return
                driveJob = viewModelScope.launch {
                    while (isActive) {
                        val l = curLeft
                        val r = curRight
                        val li = curLift
                        val hd = curHead
                        if (!driveGate.onLoopTickDispatched(l, r, li, hd)) break
                        api.setMotors(url, l, r, li, hd, ttlMs = 350)
                        if (l == 0f && r == 0f && li == 0f && hd == 0f) break
                        delay(150)
                    }
                }
            }
        }
    }

    // --- High-level Controls ---

    fun emergencyStop() {
        _ui.update { it.copy(pendingGotoTarget = null) }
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
        val targetEnabled = ScheduleLogic.nextToggleEnabled(curSched)
        viewModelScope.launch {
            api.updateSchedule(
                baseUrl = url,
                enabled = targetEnabled,
                resetFailures = true,
            ).onSuccess { resp ->
                if (_ui.value.serverUrl != url) return@onSuccess
                _ui.update { cur ->
                    if (cur.serverUrl != url) {
                        cur
                    } else {
                        cur.copy(status = ScheduleLogic.applyScheduleResponse(cur.status, resp))
                    }
                }
                showToast(ScheduleLogic.formatToggleToast(resp))
            }.onFailure { err ->
                if (_ui.value.serverUrl != url) return@onFailure
                showToast(err.message ?: "Failed to update Auto Map")
            }
        }
    }

    /**
     * Saves schedule parameters without touching `enabled` or `consecutive_dock_failures`
     * (never enables or unpauses a schedule automatically) and preserves all other server settings.
     */
    fun saveSchedule(
        startHour: Int,
        endHour: Int,
        intervalMins: Int,
        maxRunMins: Int,
        silentNightMode: Boolean,
        shortSurvey: Boolean?,
        shortRequireTag: Boolean?,
    ) {
        val url = _ui.value.serverUrl.ifBlank { return }
        viewModelScope.launch {
            api.updateSchedule(
                baseUrl = url,
                enabled = null,
                startHour = startHour,
                endHour = endHour,
                intervalMins = intervalMins,
                maxRunMins = maxRunMins,
                silentNightMode = silentNightMode,
                shortSurvey = shortSurvey,
                shortRequireTag = shortRequireTag,
                resetFailures = false,
            ).onSuccess { resp ->
                if (_ui.value.serverUrl != url) return@onSuccess
                _ui.update { cur ->
                    if (cur.serverUrl != url) {
                        cur
                    } else {
                        cur.copy(status = ScheduleLogic.applyScheduleResponse(cur.status, resp))
                    }
                }
                showToast(ScheduleLogic.formatSaveScheduleToast(resp))
            }.onFailure { err ->
                if (_ui.value.serverUrl != url) return@onFailure
                showToast(err.message ?: "Failed to save schedule")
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
                if (_ui.value.serverUrl != url) return@onSuccess
                if (scope == "full") {
                    surveyRequestToken.incrementAndGet()
                    _ui.update {
                        it.copy(
                            lastGotoTargetMm = null,
                            pendingGotoTarget = null,
                            routeDraft = RouteDraftState(returnHome = it.routeDraft.returnHome),
                            pinningLandmarkId = null,
                            pendingConfirmStartRoute = null,
                            pendingDeleteRoute = null,
                            survey = null,
                            surveyError = null,
                            selectedSurveyPointId = null,
                            selectedSurveyTripId = null,
                        )
                    }
                }
                refreshMapOnce(url)
                if (mapRoutesVisible && _ui.value.capabilities.features.mapRoutes) {
                    refreshJournalOnce(url, _ui.value.journalWindow)
                }
                val msg = if (scope == "dock_templates") {
                    "Cleared dock templates (will re-learn)"
                } else {
                    "Relocated dock — map reset to (0,0)"
                }
                showToast(msg)
            }
        }
    }

    /**
     * Stages a legacy map tap for explicit operator confirmation; never moves Vector on tap alone.
     */
    fun requestConfirmGoto(xMm: Float, yMm: Float) {
        if (!xMm.isFinite() || !yMm.isFinite()) return
        val epoch = _ui.value.map?.epoch
        _ui.update { it.copy(pendingGotoTarget = PendingGotoTarget(xMm = xMm, yMm = yMm, mapEpoch = epoch)) }
    }

    fun dismissConfirmGoto() {
        _ui.update { it.copy(pendingGotoTarget = null) }
    }

    /**
     * Sends `/api/goto` ONLY after explicit user confirmation and safety/epoch recheck.
     */
    fun confirmPendingGoto() {
        val cur = _ui.value
        val pending = cur.pendingGotoTarget ?: return
        val url = cur.serverUrl.ifBlank {
            _ui.update { it.copy(pendingGotoTarget = null) }
            return
        }
        if (!MapRoutesLogic.isPendingGotoValidForMap(pending, cur.map)) {
            _ui.update { it.copy(pendingGotoTarget = null) }
            showToast("Map changed — tap again to confirm Go To")
            return
        }
        val blocker = MapRoutesLogic.computeLegacyGotoBlockedReason(cur.serverReachable, cur.status)
        if (blocker != null) {
            showToast(blocker)
            return
        }
        val epoch = pending.mapEpoch ?: cur.map?.epoch
        _ui.update { it.copy(pendingGotoTarget = null) }
        viewModelScope.launch {
            api.gotoPoint(url, pending.xMm, pending.yMm, epoch = epoch).onSuccess { resp ->
                if (_ui.value.serverUrl != url) return@onSuccess
                val outcome = MapRoutesLogic.resolveLegacyGotoResponse(
                    previousTargetMm = _ui.value.lastGotoTargetMm,
                    requested = pending,
                    response = resp,
                )
                if (outcome.accepted) {
                    _ui.update { state ->
                        if (state.serverUrl != url) state else state.copy(lastGotoTargetMm = outcome.targetMm)
                    }
                }
                showToast(outcome.message)
            }.onFailure { err ->
                if (_ui.value.serverUrl != url) return@onFailure
                showToast(err.message ?: "Go To request failed")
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
            _ui.update {
                it.copy(
                    pinningLandmarkId = null,
                    pendingConfirmStartRoute = null,
                    pendingDeleteRoute = null,
                )
            }
        }
    }

    fun setJournalWindow(window: String) {
        if (window !in listOf("24h", "7d", "all")) return
        surveyRequestToken.incrementAndGet()
        _ui.update {
            it.copy(
                journalWindow = window,
                survey = null,
                surveyError = null,
                selectedSurveyPointId = null,
                selectedSurveyTripId = null,
            )
        }
        val url = _ui.value.serverUrl.ifBlank { return }
        if (_ui.value.capabilities.features.mapRoutes && !_ui.value.journalUnsupported) {
            viewModelScope.launch { refreshJournalOnce(url, window) }
        }
    }

    fun setSurveyTabVisible(visible: Boolean) {
        if (surveyTabVisible == visible) return
        surveyTabVisible = visible
        if (visible) {
            refreshSurveyNow()
        }
    }

    fun setShowSurveyRanges(show: Boolean) {
        _ui.update {
            it.copy(
                showSurveyRanges = show,
                selectedSurveyPointId = if (show) it.selectedSurveyPointId else null,
            )
        }
        if (show) {
            refreshSurveyNow()
        }
    }

    fun setSurveyOnlyRepeated(onlyRepeated: Boolean) {
        _ui.update { it.copy(surveyOnlyRepeated = onlyRepeated) }
    }

    fun setSurveyOnlyMeasuredTrips(onlyMeasured: Boolean) {
        _ui.update { cur ->
            val keepTrip = if (onlyMeasured && cur.selectedSurveyTripId != null) {
                val trip = cur.survey?.survey?.trips?.firstOrNull { it.id == cur.selectedSurveyTripId }
                if (trip != null && SurveyLogic.isMeasuredReturnTrip(trip)) cur.selectedSurveyTripId else null
            } else {
                cur.selectedSurveyTripId
            }
            cur.copy(
                surveyOnlyMeasuredTrips = onlyMeasured,
                selectedSurveyTripId = keepTrip,
            )
        }
    }

    fun adjustSurveyForwardOffset(deltaMm: Float) {
        _ui.update { cur ->
            val next = (cur.surveyForwardOffsetMm + deltaMm)
                .coerceIn(SurveyLogic.MIN_OFFSET_MM, SurveyLogic.MAX_OFFSET_MM)
            cur.copy(surveyForwardOffsetMm = next)
        }
    }

    fun resetSurveyForwardOffset() {
        _ui.update { it.copy(surveyForwardOffsetMm = 0f) }
    }

    fun selectSurveyPoint(pointId: String?) {
        _ui.update { it.copy(selectedSurveyPointId = pointId) }
    }

    fun selectSurveyTrip(tripId: Long?) {
        _ui.update { cur ->
            val next = if (cur.selectedSurveyTripId == tripId) null else tripId
            cur.copy(selectedSurveyTripId = next)
        }
    }

    fun stepSurveyPoint(delta: Int, points: List<ProjectedRangePoint>) {
        if (points.isEmpty()) return
        val curId = _ui.value.selectedSurveyPointId
        val idx = points.indexOfFirst { it.id == curId }
        val base = if (idx < 0 && delta < 0) 0 else idx
        val nextIdx = ((base + delta) % points.size + points.size) % points.size
        _ui.update { it.copy(selectedSurveyPointId = points[nextIdx].id) }
    }

    fun refreshSurveyNow() {
        val cur = _ui.value
        val url = cur.serverUrl.ifBlank { return }
        if (!cur.capabilities.features.rangeSurvey || cur.surveyUnsupported) return
        viewModelScope.launch {
            if (cur.journal == null && cur.capabilities.features.mapRoutes && !cur.journalUnsupported) {
                refreshJournalOnce(url, cur.journalWindow)
            } else {
                refreshSurveyOnce(url, cur.journalWindow)
            }
        }
    }

    fun refreshJournalNow() {
        val url = _ui.value.serverUrl.ifBlank { return }
        viewModelScope.launch {
            refreshMapOnce(url)
            if (_ui.value.capabilities.features.mapRoutes) {
                refreshJournalOnce(url, _ui.value.journalWindow)
            }
        }
    }

    fun dismissJournalError() {
        _ui.update { it.copy(journalError = null) }
    }

    fun addRoutePoint(xMm: Float, yMm: Float) {
        if (MapRoutesLogic.isMapJournalEpochMismatch(_ui.value.map, _ui.value.journal)) {
            _ui.update {
                it.copy(journalError = "Map and journal epochs differ — syncing before adding waypoints")
            }
            refreshJournalNow()
            return
        }
        if (_ui.value.routeDraft.points.size >= MapRoutesLogic.MAX_ROUTE_POINTS) {
            showToast("Max ${MapRoutesLogic.MAX_ROUTE_POINTS} waypoints reached")
            return
        }
        _ui.update {
            it.copy(
                routeDraft = it.routeDraft.addPoint(xMm, yMm),
                pendingConfirmStartRoute = null,
                journalError = null,
            )
        }
    }

    fun undoRoutePoint() {
        _ui.update {
            it.copy(
                routeDraft = it.routeDraft.undoLastPoint(),
                pendingConfirmStartRoute = null,
            )
        }
    }

    fun moveRoutePointUp(index: Int) {
        _ui.update {
            it.copy(
                routeDraft = it.routeDraft.movePointUp(index),
                pendingConfirmStartRoute = null,
            )
        }
    }

    fun moveRoutePointDown(index: Int) {
        _ui.update {
            it.copy(
                routeDraft = it.routeDraft.movePointDown(index),
                pendingConfirmStartRoute = null,
            )
        }
    }

    fun removeRoutePointAt(index: Int) {
        _ui.update {
            it.copy(
                routeDraft = it.routeDraft.removePointAt(index),
                pendingConfirmStartRoute = null,
            )
        }
    }

    fun clearRouteDraft() {
        _ui.update {
            it.copy(
                routeDraft = it.routeDraft.clearAll(),
                pendingConfirmStartRoute = null,
                journalError = null,
            )
        }
    }

    fun setRouteName(name: String) {
        _ui.update {
            it.copy(
                routeDraft = it.routeDraft.withName(name),
                pendingConfirmStartRoute = null,
            )
        }
    }

    fun setRouteReturnHome(returnHome: Boolean) {
        _ui.update {
            it.copy(
                routeDraft = it.routeDraft.withReturnHome(returnHome),
                pendingConfirmStartRoute = null,
            )
        }
    }

    /**
     * Loads a saved route onto the map and triggers a read-only preview so the planned path is
     * visible before the user can confirm running it.
     */
    fun loadSavedRoute(route: SavedRoute) {
        _ui.update {
            it.copy(
                routeDraft = it.routeDraft.loadSaved(route),
                pendingConfirmStartRoute = null,
                journalError = null,
            )
        }
        showToast("Loaded '${route.name}' (rev ${route.revision}) — previewing...")
        previewRouteDraft()
    }

    fun previewRouteDraft() {
        val url = _ui.value.serverUrl.ifBlank { return }
        val draft = _ui.value.routeDraft
        if (!draft.canPreview) {
            _ui.update { it.copy(journalError = "Tap 1–${MapRoutesLogic.MAX_ROUTE_POINTS} points on the map first") }
            return
        }
        val epoch = currentJournalEpoch()
        val expectedId = draft.editingRouteId
        val expectedRev = draft.editingRouteRevision
        val expectedPts = draft.points
        val expectedReturnHome = draft.returnHome
        _ui.update { it.copy(routeMutationInFlight = true, journalError = null) }
        viewModelScope.launch {
            api.previewRoute(
                baseUrl = url,
                epoch = epoch,
                points = expectedPts,
                returnHome = expectedReturnHome,
                name = draft.name,
            ).onSuccess { resp ->
                if (_ui.value.serverUrl != url) return@onSuccess
                val curDraft = _ui.value.routeDraft
                val stillMatches = curDraft.editingRouteId == expectedId &&
                    curDraft.editingRouteRevision == expectedRev &&
                    curDraft.points == expectedPts &&
                    curDraft.returnHome == expectedReturnHome &&
                    currentJournalEpoch() == epoch
                if (resp.ok && stillMatches) {
                    _ui.update {
                        it.copy(
                            routeMutationInFlight = false,
                            routeDraft = it.routeDraft.withPreview(resp.path, resp.lengthMm),
                        )
                    }
                    showToast("Preview ready (${MapRoutesLogic.formatDistance(resp.lengthMm)})")
                } else if (!resp.ok) {
                    _ui.update {
                        it.copy(
                            routeMutationInFlight = false,
                            journalError = resp.error ?: "Preview failed",
                        )
                    }
                } else {
                    _ui.update { it.copy(routeMutationInFlight = false) }
                }
            }.onFailure { err ->
                if (_ui.value.serverUrl != url) return@onFailure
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
        val updatingId = draft.editingRouteId
        val updatingRev = if (updatingId != null) draft.editingRouteRevision else null
        if (updatingId != null && updatingRev == null) {
            _ui.update { it.copy(journalError = "Missing saved route revision; reload route before updating") }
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
                id = updatingId,
                revision = updatingRev,
            ).onSuccess { resp ->
                if (_ui.value.serverUrl != url) return@onSuccess
                if (resp.ok && resp.route != null) {
                    val savedRoute = resp.route
                    _ui.update {
                        it.copy(
                            routeMutationInFlight = false,
                            routeDraft = it.routeDraft.onSaved(savedRoute),
                            pendingConfirmStartRoute = null,
                        )
                    }
                    refreshJournalOnce(url, _ui.value.journalWindow)
                    showToast("Saved '${savedRoute.name}' (rev ${savedRoute.revision})")
                    if (!_ui.value.routeDraft.hasVisiblePreviewFor(savedRoute)) {
                        previewRouteDraft()
                    }
                } else {
                    _ui.update {
                        it.copy(
                            routeMutationInFlight = false,
                            journalError = resp.error ?: "Save failed",
                        )
                    }
                }
            }.onFailure { err ->
                if (_ui.value.serverUrl != url) return@onFailure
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
     * Opens explicit confirmation ONLY when the exact saved route (id + revision) is loaded cleanly
     * and visibly previewed on the map. Otherwise loads & previews it first (never auto-starts).
     */
    fun requestConfirmStartRoute(route: SavedRoute) {
        val blocker = MapRoutesLogic.computeBlockedReason(
            serverReachable = _ui.value.serverReachable,
            status = _ui.value.status,
            journal = _ui.value.journal,
            map = _ui.value.map,
            journalRefreshFailed = _ui.value.journalRefreshFailed,
        )
        if (blocker != null) {
            _ui.update { it.copy(journalError = blocker, pendingConfirmStartRoute = null) }
            return
        }
        if (!_ui.value.routeDraft.hasVisiblePreviewFor(route)) {
            loadSavedRoute(route)
            _ui.update {
                it.copy(
                    journalError = "Previewing '${route.name}' (rev ${route.revision}) on map — review the path, then tap Run to confirm.",
                )
            }
            return
        }
        _ui.update { it.copy(pendingConfirmStartRoute = route, journalError = null) }
    }

    fun dismissConfirmStartRoute() {
        _ui.update { it.copy(pendingConfirmStartRoute = null) }
    }

    /**
     * Starts an explicitly user-confirmed SAVED route with its displayed revision. Never auto-starts.
     */
    fun confirmStartPendingRoute() {
        val route = _ui.value.pendingConfirmStartRoute ?: return
        _ui.update { it.copy(pendingConfirmStartRoute = null) }
        startConfirmedSavedRoute(route)
    }

    fun startConfirmedSavedRoute(route: SavedRoute) {
        val url = _ui.value.serverUrl.ifBlank { return }
        val blocker = MapRoutesLogic.computeBlockedReason(
            serverReachable = _ui.value.serverReachable,
            status = _ui.value.status,
            journal = _ui.value.journal,
            map = _ui.value.map,
            journalRefreshFailed = _ui.value.journalRefreshFailed,
        )
        if (blocker != null) {
            _ui.update { it.copy(journalError = blocker, pendingConfirmStartRoute = null) }
            return
        }
        if (!_ui.value.routeDraft.hasVisiblePreviewFor(route)) {
            _ui.update { it.copy(journalError = "Route path must be loaded and previewed before starting") }
            return
        }
        val epoch = currentJournalEpoch()
        startSentAtMs = System.currentTimeMillis()
        // Mark start uncertain immediately so STOP remains available even while request is in flight or fails
        _ui.update {
            it.copy(
                routeMutationInFlight = true,
                routeStartUncertain = true,
                journalError = null,
            )
        }
        viewModelScope.launch {
            api.startSavedRoute(
                baseUrl = url,
                epoch = epoch,
                id = route.id,
                revision = route.revision,
                confirm = true,
            ).onSuccess { resp ->
                if (_ui.value.serverUrl != url) return@onSuccess
                if (resp.ok) {
                    _ui.update {
                        it.copy(
                            routeMutationInFlight = false,
                            lastKnownActiveRoute = ActiveRouteStatus(
                                id = route.id,
                                name = route.name,
                                index = 0,
                                total = route.points.size,
                                phase = "starting",
                            ),
                        )
                    }
                    refreshJournalOnce(url, _ui.value.journalWindow)
                    showToast("Started route '${route.name}' (rev ${route.revision})")
                } else {
                    // Explicit server rejection: no movement started, clear uncertain start
                    _ui.update {
                        it.copy(
                            routeMutationInFlight = false,
                            routeStartUncertain = false,
                            journalError = resp.error ?: "Route start rejected",
                        )
                    }
                }
            }.onFailure { err ->
                if (_ui.value.serverUrl != url) return@onFailure
                // Transport/timeout error: start outcome is uncertain — KEEP routeStartUncertain=true so STOP stays visible!
                _ui.update {
                    it.copy(
                        routeMutationInFlight = false,
                        routeStartUncertain = true,
                        journalError = "${err.message ?: "Failed to start route"} — check Vector physically or tap STOP ROUTE",
                    )
                }
            }
        }
    }

    fun stopActiveRoute() {
        val url = _ui.value.serverUrl.ifBlank { return }
        _ui.update { it.copy(stopInFlight = true, journalError = null) }
        viewModelScope.launch {
            api.stopRoute(url).onSuccess { resp ->
                if (_ui.value.serverUrl != url) return@onSuccess
                _ui.update { it.copy(stopInFlight = false) }
                if (resp.ok) {
                    _ui.update {
                        it.copy(
                            lastKnownActiveRoute = null,
                            routeStartUncertain = false,
                        )
                    }
                    refreshJournalOnce(url, _ui.value.journalWindow)
                    showToast("Stopped active route")
                } else {
                    _ui.update {
                        it.copy(
                            routeStartUncertain = true,
                            journalError = resp.error ?: "Failed to stop route",
                        )
                    }
                }
            }.onFailure { err ->
                if (_ui.value.serverUrl != url) return@onFailure
                _ui.update {
                    it.copy(
                        stopInFlight = false,
                        routeStartUncertain = true,
                        journalError = "${err.message ?: "Stop route request failed"} — check Vector physically and retry STOP",
                    )
                }
            }
        }
    }

    fun requestConfirmDeleteRoute(route: SavedRoute) {
        _ui.update { it.copy(pendingDeleteRoute = route, journalError = null) }
    }

    fun dismissConfirmDeleteRoute() {
        _ui.update { it.copy(pendingDeleteRoute = null) }
    }

    fun confirmDeletePendingRoute() {
        val route = _ui.value.pendingDeleteRoute ?: return
        _ui.update { it.copy(pendingDeleteRoute = null) }
        deleteSavedRoute(route)
    }

    fun deleteSavedRoute(route: SavedRoute) {
        val url = _ui.value.serverUrl.ifBlank { return }
        val epoch = currentJournalEpoch()
        _ui.update { it.copy(routeMutationInFlight = true, journalError = null) }
        viewModelScope.launch {
            api.deleteRoute(url, epoch = epoch, id = route.id, revision = route.revision).onSuccess { resp ->
                if (_ui.value.serverUrl != url) return@onSuccess
                if (resp.ok) {
                    _ui.update { cur ->
                        val nextDraft = if (cur.routeDraft.editingRouteId == route.id) {
                            RouteDraftState(returnHome = cur.routeDraft.returnHome)
                        } else {
                            cur.routeDraft
                        }
                        val nextConfirm = cur.pendingConfirmStartRoute?.takeIf { it.id != route.id }
                        cur.copy(
                            routeMutationInFlight = false,
                            routeDraft = nextDraft,
                            pendingConfirmStartRoute = nextConfirm,
                        )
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
                if (_ui.value.serverUrl != url) return@onFailure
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
        val lm = _ui.value.journal?.landmarks?.firstOrNull { it.id == landmarkId }
        if (lm?.isDock == true) {
            showToast("Dock is always pre-pinned")
            return
        }
        _ui.update { it.copy(pinningLandmarkId = landmarkId, journalError = null) }
    }

    fun cancelPinLandmark() {
        _ui.update { it.copy(pinningLandmarkId = null) }
    }

    fun pinLandmarkAt(xMm: Float, yMm: Float) {
        val id = _ui.value.pinningLandmarkId ?: return
        if (MapRoutesLogic.isMapJournalEpochMismatch(_ui.value.map, _ui.value.journal)) {
            _ui.update {
                it.copy(
                    pinningLandmarkId = null,
                    journalError = "Map and journal epochs differ — syncing before pinning landmark",
                )
            }
            refreshJournalNow()
            return
        }
        val url = _ui.value.serverUrl.ifBlank { return }
        val epoch = currentJournalEpoch()
        _ui.update { it.copy(pinningLandmarkId = null, routeMutationInFlight = true, journalError = null) }
        viewModelScope.launch {
            api.anchorLandmark(url, epoch = epoch, id = id, xMm = xMm, yMm = yMm).onSuccess { resp ->
                if (_ui.value.serverUrl != url) return@onSuccess
                _ui.update { it.copy(routeMutationInFlight = false) }
                if (resp.ok) {
                    refreshJournalOnce(url, _ui.value.journalWindow)
                    showToast("Pinned landmark '$id'")
                } else {
                    _ui.update { it.copy(journalError = resp.error ?: "Failed to pin landmark") }
                }
            }.onFailure { err ->
                if (_ui.value.serverUrl != url) return@onFailure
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
        val lm = _ui.value.journal?.landmarks?.firstOrNull { it.id == landmarkId }
        if (lm != null && !MapRoutesLogic.canUnpinLandmark(lm)) {
            showToast("Dock is always pre-pinned and cannot be unpinned")
            return
        }
        val url = _ui.value.serverUrl.ifBlank { return }
        val epoch = currentJournalEpoch()
        _ui.update { it.copy(routeMutationInFlight = true, journalError = null) }
        viewModelScope.launch {
            api.anchorLandmark(url, epoch = epoch, id = landmarkId, xMm = null, yMm = null).onSuccess { resp ->
                if (_ui.value.serverUrl != url) return@onSuccess
                _ui.update { it.copy(routeMutationInFlight = false) }
                if (resp.ok) {
                    refreshJournalOnce(url, _ui.value.journalWindow)
                    showToast("Unpinned landmark '$landmarkId'")
                } else {
                    _ui.update { it.copy(journalError = resp.error ?: "Failed to unpin landmark") }
                }
            }.onFailure { err ->
                if (_ui.value.serverUrl != url) return@onFailure
                _ui.update {
                    it.copy(
                        routeMutationInFlight = false,
                        journalError = err.message ?: "Unpin request failed",
                    )
                }
            }
        }
    }

    private fun fetchCapabilitiesFor(url: String) {
        viewModelScope.launch {
            api.fetchCapabilities(url).onSuccess { caps ->
                if (_ui.value.serverUrl != url) return@onSuccess
                capabilitiesLoadedForUrl = url
                _ui.update {
                    it.copy(
                        capabilities = caps,
                        journalUnsupported = !caps.features.mapRoutes,
                        surveyUnsupported = !caps.features.rangeSurvey,
                    )
                }
                if (caps.features.mapRoutes && mapRoutesVisible && foreground && journalJob?.isActive != true) {
                    startJournalLoop(url)
                }
            }
        }
    }

    private fun currentJournalEpoch(): Int = _ui.value.journal?.epoch ?: 1

    private suspend fun refreshJournalOnce(url: String, window: String) {
        api.fetchJournal(url, window).onSuccess { resp ->
            if (_ui.value.serverUrl != url) return@onSuccess
            val prevEpoch = lastKnownJournalEpoch
            lastKnownJournalEpoch = resp.epoch
            _ui.update { cur ->
                val reconciled = MapRoutesLogic.reconcileWithJournal(
                    draft = cur.routeDraft,
                    prevEpoch = prevEpoch,
                    journal = resp,
                    pendingConfirmStart = cur.pendingConfirmStartRoute,
                    pendingDelete = cur.pendingDeleteRoute,
                    pinningLandmarkId = cur.pinningLandmarkId,
                )
                val nowMs = System.currentTimeMillis()
                val settledUncertain = resp.active != null ||
                    (!cur.routeMutationInFlight && cur.routeStartUncertain && nowMs - startSentAtMs > 6000L)
                val surveyStillMatches = SurveyLogic.isSurveyMatchingJournal(cur.survey, resp, window)
                cur.copy(
                    journal = resp,
                    journalUnsupported = false,
                    journalRefreshFailed = false,
                    lastKnownActiveRoute = resp.active,
                    routeStartUncertain = if (settledUncertain) false else cur.routeStartUncertain,
                    routeDraft = reconciled.draft,
                    pendingConfirmStartRoute = reconciled.pendingConfirmStart,
                    pendingDeleteRoute = reconciled.pendingDelete,
                    pinningLandmarkId = reconciled.pinningLandmarkId,
                    journalError = reconciled.staleNotice ?: cur.journalError,
                    survey = if (surveyStillMatches) cur.survey else null,
                    selectedSurveyPointId = if (surveyStillMatches) cur.selectedSurveyPointId else null,
                    selectedSurveyTripId = if (surveyStillMatches) cur.selectedSurveyTripId else null,
                )
            }
            val after = _ui.value
            if (after.serverUrl == url &&
                after.journalWindow == window &&
                after.capabilities.features.rangeSurvey &&
                !after.surveyUnsupported &&
                (after.showSurveyRanges || surveyTabVisible)
            ) {
                refreshSurveyOnce(url, window)
            }
        }.onFailure { err ->
            if (_ui.value.serverUrl != url) return@onFailure
            val msg = err.message.orEmpty()
            if (msg.contains("HTTP 404") || msg.contains("HTTP 405")) {
                _ui.update {
                    it.copy(
                        journalUnsupported = true,
                        journalRefreshFailed = false,
                        pendingConfirmStartRoute = null,
                    )
                }
            } else {
                // Disable Run and dismiss open start confirmation on refresh failure,
                // while preserving lastKnownActiveRoute & routeStartUncertain so STOP stays available.
                _ui.update {
                    it.copy(
                        journalRefreshFailed = true,
                        pendingConfirmStartRoute = null,
                    )
                }
            }
        }
    }

    private suspend fun refreshSurveyOnce(url: String, window: String) {
        val token = surveyRequestToken.incrementAndGet()
        _ui.update { cur ->
            if (cur.serverUrl != url || cur.journalWindow != window) cur else cur.copy(surveyLoading = true)
        }
        api.fetchSurvey(url, window).onSuccess { resp ->
            _ui.update { cur ->
                if (token != surveyRequestToken.get() || cur.serverUrl != url || cur.journalWindow != window) {
                    cur
                } else if (!SurveyLogic.isSurveyMatchingJournal(resp, cur.journal, window)) {
                    cur.copy(
                        survey = null,
                        surveyLoading = false,
                        surveyError = "Waiting for matching map and range survey (epoch/window/since mismatch).",
                        selectedSurveyPointId = null,
                        selectedSurveyTripId = null,
                    )
                } else {
                    val validTripIds = resp.survey.trips.map { it.id }.toSet()
                    val keptTrip = cur.selectedSurveyTripId?.takeIf { it in validTripIds }
                    cur.copy(
                        survey = resp,
                        surveyUnsupported = false,
                        surveyLoading = false,
                        surveyError = resp.storageError?.trim()?.takeIf { it.isNotEmpty() },
                        selectedSurveyTripId = keptTrip,
                    )
                }
            }
        }.onFailure { err ->
            _ui.update { cur ->
                if (token != surveyRequestToken.get() || cur.serverUrl != url || cur.journalWindow != window) {
                    cur
                } else {
                    val msg = err.message.orEmpty()
                    if (msg.contains("HTTP 404") || msg.contains("HTTP 405")) {
                        cur.copy(
                            survey = null,
                            surveyUnsupported = true,
                            surveyLoading = false,
                            surveyError = null,
                        )
                    } else {
                        cur.copy(
                            surveyLoading = false,
                            surveyError = "Range survey unavailable: ${err.message ?: "request failed"}",
                        )
                    }
                }
            }
        }
    }

    // --- Calling through Vector (CALLING-SPEC.md; never sends motor commands or stops) ---

    fun openCallScreen() {
        if (!_ui.value.capabilities.features.call) return
        val snap = if (callMachine.snapshot().phase == CallPhase.Ended) {
            callMachine.resetToIdle()
        } else {
            callMachine.snapshot()
        }
        _ui.update { it.copy(showCallScreen = true, callState = snap) }
    }

    fun closeCallScreen() {
        hangupCallIfActive()
        val snap = callMachine.resetToIdle()
        _ui.update { it.copy(showCallScreen = false, callState = snap) }
    }

    fun saveCallerName(raw: String): String {
        val clean = prefs.setCallerName(raw)
        _ui.update { it.copy(callerName = clean) }
        return clean
    }

    fun startCall(rawCallerName: String) {
        val url = _ui.value.serverUrl.ifBlank { return }
        if (!_ui.value.capabilities.features.call) return
        val cleanName = saveCallerName(rawCallerName)
        if (cleanName.isEmpty()) return

        hangupCallIfActive()
        resetIncomingAudioMeter()
        pendingCallRoutePreference = CallAudioRoutePreference.Auto
        val sessionId = callSessionSeq.incrementAndGet()
        val connectingSnap = callMachine.startCall(cleanName)
        _ui.update {
            it.copy(
                callState = connectingSnap,
                callAudioRoute = CallAudioRouteState(),
                callIncomingAudio = IncomingAudioMeter(),
            )
        }

        val ws = api.openCallWebSocket(
            baseUrl = url,
            callerName = cleanName,
            onTextMessage = { text ->
                if (callSessionSeq.get() != sessionId) return@openCallWebSocket
                val msg = CallProtocol.parseServerMessage(text) ?: return@openCallWebSocket
                val (snap, action) = callMachine.onServerMessage(msg, System.currentTimeMillis())
                _ui.update { it.copy(callState = snap) }
                applyCallAction(sessionId, action)
            },
            onBinaryMessage = { pcmBytes ->
                if (callSessionSeq.get() != sessionId) return@openCallWebSocket
                callAudioEngine?.enqueueIncomingPcm(pcmBytes)
            },
            onClosed = { wasClean ->
                if (callSessionSeq.get() != sessionId) return@openCallWebSocket
                val (snap, action) = callMachine.onSocketClosed(wasClean)
                _ui.update { it.copy(callState = snap) }
                applyCallAction(sessionId, action)
            },
        )
        if (ws == null) {
            val (snap, action) = callMachine.onSocketClosed(wasClean = false)
            _ui.update { it.copy(callState = snap) }
            applyCallAction(sessionId, action)
            return
        }
        callWs = ws
    }

    fun setCallTalking(pressed: Boolean) {
        val sessionId = callSessionSeq.get()
        val (snap, action) = callMachine.onTalkChanged(pressed)
        val meter = snapshotIncomingAudioMeter(System.currentTimeMillis(), snap.talking)
        _ui.update { it.copy(callState = snap, callIncomingAudio = meter) }
        applyCallAction(sessionId, action)
    }

    fun toggleCallAudioRoute() {
        val engine = callAudioEngine
        if (engine != null) {
            val updated = engine.toggleRoute()
            pendingCallRoutePreference = updated.preference
            _ui.update { it.copy(callAudioRoute = updated) }
            return
        }
        val cur = _ui.value.callAudioRoute
        val nextPref = CallAudioRouting.nextPreferenceOnToggle(
            cur.activeRoute,
            CallAudioDeviceSnapshot(externalHeadsetAvailable = cur.externalHeadsetAvailable),
        )
        pendingCallRoutePreference = nextPref
        val updated = CallAudioRouting.buildState(
            nextPref,
            CallAudioDeviceSnapshot(externalHeadsetAvailable = cur.externalHeadsetAvailable),
        )
        _ui.update { it.copy(callAudioRoute = updated) }
    }

    fun hangupCall() {
        val sessionId = callSessionSeq.get()
        val (snap, action) = callMachine.onHangupRequested()
        _ui.update { it.copy(callState = snap) }
        applyCallAction(sessionId, action)
    }

    fun hangupCallIfActive() {
        if (callMachine.snapshot().isLiveSession) {
            hangupCall()
        } else {
            teardownCallResources()
        }
    }

    fun onCallMicPermissionDenied() {
        val snap = callMachine.onMicPermissionDenied()
        _ui.update { it.copy(callState = snap) }
    }

    fun clearCallMicPermissionError() {
        val snap = callMachine.clearMicPermissionError()
        _ui.update { it.copy(callState = snap) }
    }

    fun resetCallEnded() {
        val snap = callMachine.resetToIdle()
        _ui.update { it.copy(callState = snap) }
    }

    private fun applyCallAction(sessionId: Long, action: CallAction) {
        if (action.clearPlaybackBuffer) {
            callAudioEngine?.clearPlayback()
        }
        action.sendText?.let { text ->
            if (callSessionSeq.get() == sessionId) {
                callWs?.send(text)
            }
        }
        if (action.startAudio && callSessionSeq.get() == sessionId) {
            startCallAudioAndTimer(sessionId)
        }
        if (action.stopAudio || action.closeSocket) {
            teardownCallResources()
        }
    }

    private fun startCallAudioAndTimer(sessionId: Long) {
        callAudioEngine?.stop()
        resetIncomingAudioMeter()
        val engine = CallAudioEngine(
            context = getApplication<Application>().applicationContext,
            initialPreference = pendingCallRoutePreference,
            shouldSendMic = { callSessionSeq.get() == sessionId && callMachine.shouldSendMicAudio() },
            shouldPlayIncoming = { callSessionSeq.get() == sessionId && callMachine.shouldPlayIncomingAudio() },
            onMicFrame = { pcm ->
                if (callSessionSeq.get() == sessionId && callMachine.shouldSendMicAudio()) {
                    callWs?.send(ByteString.of(*pcm))
                }
            },
            onIncomingPcmPeak = { peak ->
                if (callSessionSeq.get() == sessionId) {
                    recordIncomingAudioPeak(peak, System.currentTimeMillis())
                }
            },
            onRouteChanged = { routeState ->
                if (callSessionSeq.get() == sessionId) {
                    pendingCallRoutePreference = routeState.preference
                    _ui.update { it.copy(callAudioRoute = routeState) }
                }
            },
            onAudioError = { errMsg ->
                if (callSessionSeq.get() == sessionId) {
                    showToast(errMsg)
                    hangupCall()
                }
            },
        )
        callAudioEngine = engine
        if (!engine.start()) {
            callAudioEngine = null
            return
        }
        callTimerJob?.cancel()
        callTimerJob = viewModelScope.launch {
            while (isActive && callSessionSeq.get() == sessionId) {
                val now = System.currentTimeMillis()
                val snap = callMachine.onTick(now)
                val meter = snapshotIncomingAudioMeter(now, snap.talking, decayIfQuiet = true)
                _ui.update { it.copy(callState = snap, callIncomingAudio = meter) }
                if (snap.phase != CallPhase.InCall) break
                delay(250)
            }
        }
    }

    private fun recordIncomingAudioPeak(peakNorm: Float, nowMs: Long) {
        val meterToEmit: IncomingAudioMeter? = synchronized(incomingAudioLock) {
            incomingFramesCount += 1L
            lastIncomingFrameMs = nowMs
            recentIncomingPeak = maxOf(recentIncomingPeak * 0.65f, peakNorm)
            if (incomingFramesCount == 1L || nowMs - lastMeterEmitMs >= 100L) {
                lastMeterEmitMs = nowMs
                val talking = callMachine.snapshot().talking
                val status = CallAudioRouting.classifyIncomingAudio(
                    talking = talking,
                    framesReceived = incomingFramesCount,
                    lastFrameAtMs = lastIncomingFrameMs,
                    peakNorm = recentIncomingPeak,
                    nowMs = nowMs,
                )
                IncomingAudioMeter(
                    status = status,
                    peakNorm = if (talking) 0f else recentIncomingPeak,
                    framesReceived = incomingFramesCount,
                    lastFrameAtMs = lastIncomingFrameMs,
                )
            } else {
                null
            }
        }
        if (meterToEmit != null) {
            _ui.update { it.copy(callIncomingAudio = meterToEmit) }
        }
    }

    private fun snapshotIncomingAudioMeter(
        nowMs: Long,
        talking: Boolean,
        decayIfQuiet: Boolean = false,
    ): IncomingAudioMeter = synchronized(incomingAudioLock) {
        val lastMs = lastIncomingFrameMs
        if (decayIfQuiet && (lastMs == null || nowMs - lastMs > 250L)) {
            recentIncomingPeak *= 0.45f
            if (recentIncomingPeak < 0.002f) recentIncomingPeak = 0f
        }
        val status = CallAudioRouting.classifyIncomingAudio(
            talking = talking,
            framesReceived = incomingFramesCount,
            lastFrameAtMs = lastMs,
            peakNorm = recentIncomingPeak,
            nowMs = nowMs,
        )
        IncomingAudioMeter(
            status = status,
            peakNorm = if (talking || status == io.github.esko997.vectorbrain.data.IncomingAudioStatus.NoFrames) 0f else recentIncomingPeak,
            framesReceived = incomingFramesCount,
            lastFrameAtMs = lastMs,
        )
    }

    private fun resetIncomingAudioMeter() {
        synchronized(incomingAudioLock) {
            incomingFramesCount = 0L
            lastIncomingFrameMs = null
            recentIncomingPeak = 0f
            lastMeterEmitMs = 0L
        }
    }

    private fun teardownCallResources() {
        callTimerJob?.cancel()
        callTimerJob = null
        val engine = callAudioEngine
        callAudioEngine = null
        engine?.stop()
        val ws = callWs
        callWs = null
        ws?.close(1000, "call ended")
        resetIncomingAudioMeter()
        pendingCallRoutePreference = CallAudioRoutePreference.Auto
        _ui.update { it.copy(callIncomingAudio = IncomingAudioMeter()) }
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
        hangupCallIfActive()
        stopLoops()
    }
}
