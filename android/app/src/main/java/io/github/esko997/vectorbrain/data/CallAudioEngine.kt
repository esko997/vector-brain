package io.github.esko997.vectorbrain.data

import android.annotation.SuppressLint
import android.content.Context
import android.media.AudioAttributes
import android.media.AudioDeviceCallback
import android.media.AudioDeviceInfo
import android.media.AudioFocusRequest
import android.media.AudioFormat
import android.media.AudioManager
import android.media.AudioRecord
import android.media.AudioTrack
import android.media.MediaRecorder
import android.os.Build
import java.util.concurrent.ArrayBlockingQueue
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Half-duplex 16 kHz mono 16-bit LE PCM audio engine for calling through Vector:
 * - Acquires transient voice-communication audio focus, switches AudioManager to
 *   `MODE_IN_COMMUNICATION`, and routes output to loudspeaker by default unless a
 *   Bluetooth or wired headset is connected (with live Speaker/Earpiece/Headset toggle).
 * - Restores AudioManager mode, communication device, speakerphone, and audio focus on
 *   every exit path (hangup, ended, error, background, or failed startup).
 * - Captures from `VOICE_COMMUNICATION` in 20 ms (640 B) frames and emits frames ONLY
 *   when `shouldSendMic()` returns true (while talk is held in call).
 * - Plays incoming 16 kHz mono PCM frames on a low-latency `AudioTrack` off the WebSocket
 *   callback thread and reports per-frame peak amplitude for the "Hearing Vector" meter.
 */
class CallAudioEngine(
    context: Context,
    initialPreference: CallAudioRoutePreference = CallAudioRoutePreference.Auto,
    private val shouldSendMic: () -> Boolean,
    private val shouldPlayIncoming: () -> Boolean,
    private val onMicFrame: (ByteArray) -> Unit,
    private val onIncomingPcmPeak: (Float) -> Unit = {},
    private val onRouteChanged: (CallAudioRouteState) -> Unit = {},
    private val onAudioError: (String) -> Unit = {},
) {
    private val appContext = context.applicationContext
    private val audioManager = appContext.getSystemService(Context.AUDIO_SERVICE) as? AudioManager

    private val running = AtomicBoolean(false)
    private val audioConfigured = AtomicBoolean(false)
    private val playbackQueue = ArrayBlockingQueue<ByteArray>(MAX_QUEUED_FRAMES)
    private val trackLock = Any()
    private val routeLock = Any()

    @Volatile private var audioRecord: AudioRecord? = null
    @Volatile private var audioTrack: AudioTrack? = null
    private var captureThread: Thread? = null
    private var playbackThread: Thread? = null

    private var routePreference: CallAudioRoutePreference = initialPreference
    private var currentRouteState: CallAudioRouteState = CallAudioRouteState(preference = initialPreference)
    private var previousMode: Int = AudioManager.MODE_NORMAL
    private var previousSpeakerphoneOn: Boolean = false
    private var bluetoothScoStarted: Boolean = false
    private var focusRequest: AudioFocusRequest? = null
    private var deviceCallback: AudioDeviceCallback? = null

    @SuppressLint("MissingPermission")
    fun start(): Boolean {
        if (!running.compareAndSet(false, true)) return true

        configureAudioForCall()

        val frameBytes = CallProtocol.PCM_BYTES_PER_FRAME
        val minRecBuf = AudioRecord.getMinBufferSize(
            CallProtocol.SAMPLE_RATE_HZ,
            AudioFormat.CHANNEL_IN_MONO,
            AudioFormat.ENCODING_PCM_16BIT,
        )
        val recBufSize = maxOf(minRecBuf.coerceAtLeast(frameBytes), frameBytes * 4)

        val minPlayBuf = AudioTrack.getMinBufferSize(
            CallProtocol.SAMPLE_RATE_HZ,
            AudioFormat.CHANNEL_OUT_MONO,
            AudioFormat.ENCODING_PCM_16BIT,
        )
        val playBufSize = maxOf(minPlayBuf.coerceAtLeast(frameBytes), frameBytes * 4)

        val record = runCatching {
            AudioRecord(
                MediaRecorder.AudioSource.VOICE_COMMUNICATION,
                CallProtocol.SAMPLE_RATE_HZ,
                AudioFormat.CHANNEL_IN_MONO,
                AudioFormat.ENCODING_PCM_16BIT,
                recBufSize,
            )
        }.getOrElse { err ->
            running.set(false)
            restoreAudioAfterCall()
            onAudioError("Microphone unavailable: ${err.message ?: "permission denied"}")
            return false
        }

        if (record.state != AudioRecord.STATE_INITIALIZED) {
            runCatching { record.release() }
            running.set(false)
            restoreAudioAfterCall()
            onAudioError("Could not initialize microphone for call audio.")
            return false
        }

        val track = runCatching {
            AudioTrack.Builder()
                .setAudioAttributes(callAudioAttributes())
                .setAudioFormat(
                    AudioFormat.Builder()
                        .setSampleRate(CallProtocol.SAMPLE_RATE_HZ)
                        .setEncoding(AudioFormat.ENCODING_PCM_16BIT)
                        .setChannelMask(AudioFormat.CHANNEL_OUT_MONO)
                        .build(),
                )
                .setTransferMode(AudioTrack.MODE_STREAM)
                .setPerformanceMode(AudioTrack.PERFORMANCE_MODE_LOW_LATENCY)
                .setBufferSizeInBytes(playBufSize)
                .build()
        }.getOrElse { err ->
            runCatching { record.release() }
            running.set(false)
            restoreAudioAfterCall()
            onAudioError("Speaker track unavailable: ${err.message ?: "audio init failed"}")
            return false
        }

        if (track.state != AudioTrack.STATE_INITIALIZED) {
            runCatching { record.release() }
            runCatching { track.release() }
            running.set(false)
            restoreAudioAfterCall()
            onAudioError("Could not initialize call audio playback.")
            return false
        }

        audioRecord = record
        audioTrack = track
        playbackQueue.clear()

        val started = runCatching {
            record.startRecording()
            track.play()
        }.isSuccess
        if (!started) {
            stop()
            onAudioError("Could not start call audio streams.")
            return false
        }

        captureThread = Thread({ captureLoop(record, frameBytes) }, "vector-call-mic").apply {
            isDaemon = true
            start()
        }
        playbackThread = Thread({ playbackLoop(track) }, "vector-call-spk").apply {
            isDaemon = true
            start()
        }
        return true
    }

    fun toggleRoute(): CallAudioRouteState {
        val updated = synchronized(routeLock) {
            val am = audioManager
            val snapshot = if (am != null) inspectDevices(am) else CallAudioDeviceSnapshot()
            routePreference = CallAudioRouting.nextPreferenceOnToggle(currentRouteState.activeRoute, snapshot)
            if (am != null && audioConfigured.get()) {
                applyAudioRouteLocked(am)
            } else {
                currentRouteState = CallAudioRouting.buildState(routePreference, snapshot)
            }
            currentRouteState
        }
        onRouteChanged(updated)
        return updated
    }

    fun enqueueIncomingPcm(bytes: ByteArray) {
        if (!running.get() || bytes.size < 2) return
        val alignedLen = bytes.size and 1.inv()
        val payload = if (alignedLen == bytes.size) bytes else bytes.copyOf(alignedLen)
        val peak = CallAudioRouting.computePcm16PeakNorm(payload)
        onIncomingPcmPeak(peak)
        if (!shouldPlayIncoming()) return
        while (!playbackQueue.offer(payload)) {
            playbackQueue.poll()
        }
    }

    fun clearPlayback() {
        playbackQueue.clear()
        synchronized(trackLock) {
            val track = audioTrack ?: return
            if (!running.get()) return
            runCatching {
                track.pause()
                track.flush()
                track.play()
            }
        }
    }

    fun stop() {
        running.set(false)
        playbackQueue.clear()

        val rec = audioRecord
        audioRecord = null
        runCatching { rec?.stop() }

        val trk = audioTrack
        audioTrack = null
        synchronized(trackLock) {
            runCatching { trk?.pause() }
            runCatching { trk?.flush() }
            runCatching { trk?.stop() }
        }

        captureThread?.interrupt()
        playbackThread?.interrupt()
        runCatching { captureThread?.join(250) }
        runCatching { playbackThread?.join(250) }
        captureThread = null
        playbackThread = null

        runCatching { rec?.release() }
        synchronized(trackLock) {
            runCatching { trk?.release() }
        }

        restoreAudioAfterCall()
    }

    private fun callAudioAttributes(): AudioAttributes =
        AudioAttributes.Builder()
            .setUsage(AudioAttributes.USAGE_VOICE_COMMUNICATION)
            .setContentType(AudioAttributes.CONTENT_TYPE_SPEECH)
            .build()

    @Suppress("DEPRECATION")
    private fun configureAudioForCall() {
        val am = audioManager ?: return
        if (!audioConfigured.compareAndSet(false, true)) return

        val stateToNotify = synchronized(routeLock) {
            previousMode = runCatching { am.mode }.getOrDefault(AudioManager.MODE_NORMAL)
            if (Build.VERSION.SDK_INT < Build.VERSION_CODES.S) {
                previousSpeakerphoneOn = runCatching { am.isSpeakerphoneOn }.getOrDefault(false)
            }
            val req = AudioFocusRequest.Builder(AudioManager.AUDIOFOCUS_GAIN_TRANSIENT)
                .setAudioAttributes(callAudioAttributes())
                .setOnAudioFocusChangeListener { /* half-duplex call retains explicit user control */ }
                .build()
            focusRequest = req
            runCatching { am.requestAudioFocus(req) }
            runCatching { am.mode = AudioManager.MODE_IN_COMMUNICATION }

            val cb = object : AudioDeviceCallback() {
                override fun onAudioDevicesAdded(addedDevices: Array<out AudioDeviceInfo>?) {
                    refreshAudioRouteIfActive()
                }

                override fun onAudioDevicesRemoved(removedDevices: Array<out AudioDeviceInfo>?) {
                    refreshAudioRouteIfActive()
                }
            }
            deviceCallback = cb
            runCatching { am.registerAudioDeviceCallback(cb, null) }

            applyAudioRouteLocked(am)
            currentRouteState
        }
        onRouteChanged(stateToNotify)
    }

    private fun refreshAudioRouteIfActive() {
        val am = audioManager ?: return
        if (!audioConfigured.get()) return
        val updated = synchronized(routeLock) {
            if (!audioConfigured.get()) return
            applyAudioRouteLocked(am)
            currentRouteState
        }
        onRouteChanged(updated)
    }

    @Suppress("DEPRECATION")
    private fun applyAudioRouteLocked(am: AudioManager) {
        val snapshot = inspectDevices(am)
        val state = CallAudioRouting.buildState(routePreference, snapshot)
        currentRouteState = state

        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            val devices = runCatching { am.availableCommunicationDevices }.getOrDefault(emptyList())
            val target = when (state.activeRoute) {
                CallAudioRoute.ExternalHeadset -> findExternalHeadsetDevice(devices)
                CallAudioRoute.Speaker -> devices.firstOrNull { it.type == AudioDeviceInfo.TYPE_BUILTIN_SPEAKER }
                CallAudioRoute.Earpiece -> devices.firstOrNull { it.type == AudioDeviceInfo.TYPE_BUILTIN_EARPIECE }
            }
            if (target != null) {
                runCatching { am.setCommunicationDevice(target) }
            } else {
                runCatching { am.clearCommunicationDevice() }
            }
        } else {
            when (state.activeRoute) {
                CallAudioRoute.Speaker -> {
                    if (bluetoothScoStarted) {
                        runCatching { am.stopBluetoothSco() }
                        runCatching { am.isBluetoothScoOn = false }
                        bluetoothScoStarted = false
                    }
                    runCatching { am.isSpeakerphoneOn = true }
                }
                CallAudioRoute.ExternalHeadset -> {
                    runCatching { am.isSpeakerphoneOn = false }
                    val outputs = runCatching { am.getDevices(AudioManager.GET_DEVICES_OUTPUTS) }.getOrDefault(emptyArray())
                    val hasBtSco = outputs.any { it.type == AudioDeviceInfo.TYPE_BLUETOOTH_SCO }
                    if (hasBtSco && !bluetoothScoStarted) {
                        runCatching {
                            am.startBluetoothSco()
                            am.isBluetoothScoOn = true
                            bluetoothScoStarted = true
                        }
                    }
                }
                CallAudioRoute.Earpiece -> {
                    if (bluetoothScoStarted) {
                        runCatching { am.stopBluetoothSco() }
                        runCatching { am.isBluetoothScoOn = false }
                        bluetoothScoStarted = false
                    }
                    runCatching { am.isSpeakerphoneOn = false }
                }
            }
        }
    }

    @Suppress("DEPRECATION")
    private fun restoreAudioAfterCall() {
        val am = audioManager ?: return
        if (!audioConfigured.compareAndSet(true, false)) return

        synchronized(routeLock) {
            deviceCallback?.let { cb ->
                runCatching { am.unregisterAudioDeviceCallback(cb) }
            }
            deviceCallback = null

            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
                runCatching { am.clearCommunicationDevice() }
            } else {
                if (bluetoothScoStarted) {
                    runCatching { am.stopBluetoothSco() }
                    runCatching { am.isBluetoothScoOn = false }
                    bluetoothScoStarted = false
                }
                runCatching { am.isSpeakerphoneOn = previousSpeakerphoneOn }
            }

            runCatching { am.mode = previousMode }

            focusRequest?.let { req ->
                runCatching { am.abandonAudioFocusRequest(req) }
            }
            focusRequest = null
        }
    }

    private fun inspectDevices(am: AudioManager): CallAudioDeviceSnapshot {
        val devices: List<AudioDeviceInfo> = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            runCatching { am.availableCommunicationDevices }.getOrDefault(emptyList())
        } else {
            runCatching { am.getDevices(AudioManager.GET_DEVICES_OUTPUTS).toList() }.getOrDefault(emptyList())
        }
        if (devices.isEmpty()) {
            return CallAudioDeviceSnapshot()
        }
        val hasExternal = findExternalHeadsetDevice(devices) != null
        val hasSpeaker = devices.any { it.type == AudioDeviceInfo.TYPE_BUILTIN_SPEAKER }
        val hasEarpiece = devices.any { it.type == AudioDeviceInfo.TYPE_BUILTIN_EARPIECE }
        return CallAudioDeviceSnapshot(
            speakerAvailable = hasSpeaker,
            earpieceAvailable = hasEarpiece,
            externalHeadsetAvailable = hasExternal,
        )
    }

    private fun findExternalHeadsetDevice(devices: List<AudioDeviceInfo>): AudioDeviceInfo? {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            devices.firstOrNull {
                it.type == AudioDeviceInfo.TYPE_BLE_HEADSET ||
                    it.type == AudioDeviceInfo.TYPE_BLUETOOTH_SCO
            }?.let { return it }
        } else {
            devices.firstOrNull { it.type == AudioDeviceInfo.TYPE_BLUETOOTH_SCO }?.let { return it }
        }
        return devices.firstOrNull {
            it.type == AudioDeviceInfo.TYPE_WIRED_HEADSET ||
                it.type == AudioDeviceInfo.TYPE_WIRED_HEADPHONES ||
                it.type == AudioDeviceInfo.TYPE_USB_HEADSET
        }
    }

    private fun captureLoop(record: AudioRecord, frameBytes: Int) {
        val frame = ByteArray(frameBytes)
        while (running.get()) {
            var filled = 0
            while (filled < frameBytes && running.get()) {
                val read = runCatching {
                    record.read(frame, filled, frameBytes - filled)
                }.getOrDefault(-1)
                if (read <= 0) {
                    if (!running.get()) return
                    Thread.yield()
                    break
                }
                filled += read
            }
            if (filled == frameBytes && running.get() && shouldSendMic()) {
                onMicFrame(frame.copyOf())
            }
        }
    }

    private fun playbackLoop(track: AudioTrack) {
        while (running.get()) {
            val chunk = try {
                playbackQueue.poll(60, TimeUnit.MILLISECONDS)
            } catch (_: InterruptedException) {
                if (!running.get()) return
                continue
            } ?: continue

            if (!running.get() || !shouldPlayIncoming()) continue
            synchronized(trackLock) {
                if (!running.get() || audioTrack !== track) return@synchronized
                runCatching {
                    track.write(chunk, 0, chunk.size, AudioTrack.WRITE_BLOCKING)
                }
            }
        }
    }

    companion object {
        private const val MAX_QUEUED_FRAMES = 32
    }
}
