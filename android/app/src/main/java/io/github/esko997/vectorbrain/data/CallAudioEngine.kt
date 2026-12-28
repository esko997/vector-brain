package io.github.esko997.vectorbrain.data

import android.annotation.SuppressLint
import android.media.AudioAttributes
import android.media.AudioFormat
import android.media.AudioRecord
import android.media.AudioTrack
import android.media.MediaRecorder
import java.util.concurrent.ArrayBlockingQueue
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Half-duplex 16 kHz mono 16-bit LE PCM audio engine for calling through Vector:
 * - Captures from `VOICE_COMMUNICATION` in 20 ms (640 B) frames and emits frames ONLY
 *   when `shouldSendMic()` returns true (while talk is held in call).
 * - Plays incoming 16 kHz mono PCM frames on a low-latency `AudioTrack` off the WebSocket
 *   callback thread, dropping incoming frames when `shouldPlayIncoming()` is false.
 */
class CallAudioEngine(
    private val shouldSendMic: () -> Boolean,
    private val shouldPlayIncoming: () -> Boolean,
    private val onMicFrame: (ByteArray) -> Unit,
    private val onAudioError: (String) -> Unit = {},
) {
    private val running = AtomicBoolean(false)
    private val playbackQueue = ArrayBlockingQueue<ByteArray>(MAX_QUEUED_FRAMES)
    private val trackLock = Any()

    @Volatile private var audioRecord: AudioRecord? = null
    @Volatile private var audioTrack: AudioTrack? = null
    private var captureThread: Thread? = null
    private var playbackThread: Thread? = null

    @SuppressLint("MissingPermission")
    fun start(): Boolean {
        if (!running.compareAndSet(false, true)) return true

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
            onAudioError("Microphone unavailable: ${err.message ?: "permission denied"}")
            return false
        }

        if (record.state != AudioRecord.STATE_INITIALIZED) {
            runCatching { record.release() }
            running.set(false)
            onAudioError("Could not initialize microphone for call audio.")
            return false
        }

        val track = runCatching {
            AudioTrack.Builder()
                .setAudioAttributes(
                    AudioAttributes.Builder()
                        .setUsage(AudioAttributes.USAGE_VOICE_COMMUNICATION)
                        .setContentType(AudioAttributes.CONTENT_TYPE_SPEECH)
                        .build(),
                )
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
            onAudioError("Speaker track unavailable: ${err.message ?: "audio init failed"}")
            return false
        }

        if (track.state != AudioTrack.STATE_INITIALIZED) {
            runCatching { record.release() }
            runCatching { track.release() }
            running.set(false)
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

    fun enqueueIncomingPcm(bytes: ByteArray) {
        if (!running.get() || bytes.size < 2 || !shouldPlayIncoming()) return
        val alignedLen = bytes.size and 1.inv()
        val payload = if (alignedLen == bytes.size) bytes else bytes.copyOf(alignedLen)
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
