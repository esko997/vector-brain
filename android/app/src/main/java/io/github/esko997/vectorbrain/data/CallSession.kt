package io.github.esko997.vectorbrain.data

import io.github.esko997.vectorbrain.protocol.VectorJson
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.net.URLEncoder
import java.util.Locale

enum class CallPhase {
    Idle,
    Connecting,
    Ringing,
    InCall,
    Ended,
}

sealed class CallServerMessage {
    data object Ringing : CallServerMessage()
    data object Answered : CallServerMessage()
    data class Ended(val reason: String) : CallServerMessage()
    data class Unknown(val type: String) : CallServerMessage()
}

data class CallSnapshot(
    val phase: CallPhase = CallPhase.Idle,
    val callerName: String = "",
    val talking: Boolean = false,
    val answeredAtMs: Long? = null,
    val elapsedSeconds: Long = 0L,
    val endedReason: String? = null,
    val endedMessage: String? = null,
    val micPermissionError: String? = null,
) {
    val isLiveSession: Boolean
        get() = phase == CallPhase.Connecting || phase == CallPhase.Ringing || phase == CallPhase.InCall
}

data class CallAction(
    val sendText: String? = null,
    val closeSocket: Boolean = false,
    val startAudio: Boolean = false,
    val stopAudio: Boolean = false,
    val clearPlaybackBuffer: Boolean = false,
)

object CallProtocol {
    const val SAMPLE_RATE_HZ = 16_000
    const val PCM_FRAME_MS = 20
    const val PCM_SAMPLES_PER_FRAME = SAMPLE_RATE_HZ * PCM_FRAME_MS / 1000 // 320 samples
    const val PCM_BYTES_PER_FRAME = PCM_SAMPLES_PER_FRAME * 2 // 640 bytes (16-bit LE mono)
    const val MAX_CALLER_NAME_CHARS = 14

    fun sanitizeCallerName(raw: String): String {
        val cleaned = raw
            .filter { !it.isISOControl() }
            .trim()
            .replace(Regex("\\s+"), " ")
        return cleaned.take(MAX_CALLER_NAME_CHARS).trim()
    }

    fun buildCallWsUrl(baseHttpUrl: String, callerName: String): String? {
        val normalizedBase = DriveMath.normalizeServerUrl(baseHttpUrl)
        if (normalizedBase.isEmpty()) return null
        val cleanName = sanitizeCallerName(callerName)
        if (cleanName.isEmpty()) return null
        val encodedName = URLEncoder.encode(cleanName, "UTF-8").replace("+", "%20")
        return DriveMath.httpToWsUrl(normalizedBase, "/ws/call?name=$encodedName")
    }

    fun encodeTalkMessage(on: Boolean): String = buildJsonObject {
        put("type", JsonPrimitive("talk"))
        put("on", JsonPrimitive(on))
    }.toString()

    fun encodeHangupMessage(): String = buildJsonObject {
        put("type", JsonPrimitive("hangup"))
    }.toString()

    fun parseServerMessage(text: String): CallServerMessage? {
        val obj: JsonObject = runCatching {
            VectorJson.parseToJsonElement(text).jsonObject
        }.getOrNull() ?: return null
        val type = obj["type"]?.jsonPrimitive?.contentOrNull?.trim()?.lowercase(Locale.US)
            ?: return null
        return when (type) {
            "ringing" -> CallServerMessage.Ringing
            "answered" -> CallServerMessage.Answered
            "ended" -> {
                val reason = obj["reason"]?.jsonPrimitive?.contentOrNull?.trim().orEmpty()
                CallServerMessage.Ended(reason)
            }
            else -> CallServerMessage.Unknown(type)
        }
    }

    fun endedReasonText(reason: String?): String = when (reason?.trim()?.lowercase(Locale.US)) {
        "hangup" -> "Call ended."
        "timeout" -> "No answer. Vector stopped ringing after 30 seconds."
        "busy" -> "Vector is already on another call."
        "robot_offline" -> "Vector is offline and could not be reached."
        "button" -> "Call ended from Vector's back button."
        "replaced" -> "Call ended because another call took over."
        "connection_lost" -> "Connection to Vector was lost."
        "local_hangup" -> "You hung up."
        null, "" -> "Call ended."
        else -> "Call ended (${reason.trim().replace('_', ' ')})."
    }

    fun formatDuration(seconds: Long): String {
        val safe = seconds.coerceAtLeast(0L)
        val mins = safe / 60L
        val secs = safe % 60L
        return String.format(Locale.US, "%02d:%02d", mins, secs)
    }
}

/**
 * Pure, thread-safe state machine for calling through Vector per CALLING-SPEC.md.
 * Strictly gates push-to-talk and half-duplex audio; never issues motor or autonomy commands.
 */
class CallStateMachine {
    private var state: CallSnapshot = CallSnapshot()

    @Synchronized
    fun snapshot(): CallSnapshot = state

    @Synchronized
    fun startCall(callerName: String): CallSnapshot {
        val cleanName = CallProtocol.sanitizeCallerName(callerName)
        state = CallSnapshot(
            phase = CallPhase.Connecting,
            callerName = cleanName,
            talking = false,
            answeredAtMs = null,
            elapsedSeconds = 0L,
            endedReason = null,
            endedMessage = null,
            micPermissionError = null,
        )
        return state
    }

    @Synchronized
    fun onServerMessage(message: CallServerMessage, nowMs: Long): Pair<CallSnapshot, CallAction> {
        return when (message) {
            CallServerMessage.Ringing -> {
                if (state.phase == CallPhase.Connecting || state.phase == CallPhase.Ringing) {
                    state = state.copy(phase = CallPhase.Ringing, talking = false)
                }
                state to CallAction()
            }
            CallServerMessage.Answered -> {
                if (state.phase == CallPhase.Connecting || state.phase == CallPhase.Ringing) {
                    state = state.copy(
                        phase = CallPhase.InCall,
                        talking = false,
                        answeredAtMs = nowMs,
                        elapsedSeconds = 0L,
                    )
                    state to CallAction(startAudio = true)
                } else {
                    state to CallAction()
                }
            }
            is CallServerMessage.Ended -> {
                if (state.phase == CallPhase.Idle || state.phase == CallPhase.Ended) {
                    state to CallAction()
                } else {
                    val reason = message.reason.ifBlank { "hangup" }
                    state = state.copy(
                        phase = CallPhase.Ended,
                        talking = false,
                        endedReason = reason,
                        endedMessage = CallProtocol.endedReasonText(reason),
                    )
                    state to CallAction(
                        closeSocket = true,
                        stopAudio = true,
                        clearPlaybackBuffer = true,
                    )
                }
            }
            is CallServerMessage.Unknown -> state to CallAction()
        }
    }

    @Synchronized
    fun onTalkChanged(pressed: Boolean): Pair<CallSnapshot, CallAction> {
        if (state.phase != CallPhase.InCall) {
            if (state.talking) {
                state = state.copy(talking = false)
            }
            return state to CallAction()
        }
        if (state.talking == pressed) {
            return state to CallAction()
        }
        state = state.copy(talking = pressed)
        return state to CallAction(
            sendText = CallProtocol.encodeTalkMessage(pressed),
            clearPlaybackBuffer = pressed,
        )
    }

    @Synchronized
    fun onHangupRequested(): Pair<CallSnapshot, CallAction> {
        if (!state.isLiveSession) {
            return state to CallAction()
        }
        state = state.copy(
            phase = CallPhase.Ended,
            talking = false,
            endedReason = "local_hangup",
            endedMessage = CallProtocol.endedReasonText("local_hangup"),
        )
        return state to CallAction(
            sendText = CallProtocol.encodeHangupMessage(),
            closeSocket = true,
            stopAudio = true,
            clearPlaybackBuffer = true,
        )
    }

    @Synchronized
    fun onSocketClosed(wasClean: Boolean): Pair<CallSnapshot, CallAction> {
        if (!state.isLiveSession) {
            return state to CallAction()
        }
        val reason = if (wasClean) "hangup" else "connection_lost"
        state = state.copy(
            phase = CallPhase.Ended,
            talking = false,
            endedReason = reason,
            endedMessage = CallProtocol.endedReasonText(reason),
        )
        return state to CallAction(
            stopAudio = true,
            clearPlaybackBuffer = true,
        )
    }

    @Synchronized
    fun onTick(nowMs: Long): CallSnapshot {
        val answered = state.answeredAtMs
        if (state.phase == CallPhase.InCall && answered != null) {
            val secs = ((nowMs - answered) / 1000L).coerceAtLeast(0L)
            if (secs != state.elapsedSeconds) {
                state = state.copy(elapsedSeconds = secs)
            }
        }
        return state
    }

    @Synchronized
    fun onMicPermissionDenied(): CallSnapshot {
        state = state.copy(
            micPermissionError = "Microphone access is required to call through Vector. Allow microphone permission to place a call.",
        )
        return state
    }

    @Synchronized
    fun clearMicPermissionError(): CallSnapshot {
        if (state.micPermissionError != null) {
            state = state.copy(micPermissionError = null)
        }
        return state
    }

    @Synchronized
    fun resetToIdle(): CallSnapshot {
        state = CallSnapshot(callerName = state.callerName)
        return state
    }

    @Synchronized
    fun shouldSendMicAudio(): Boolean =
        state.phase == CallPhase.InCall && state.talking

    @Synchronized
    fun shouldPlayIncomingAudio(): Boolean =
        state.phase == CallPhase.InCall && !state.talking
}
