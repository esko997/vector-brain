package io.github.esko997.vectorbrain.data

import kotlin.math.abs

enum class CallAudioRoute {
    Speaker,
    Earpiece,
    ExternalHeadset,
}

enum class CallAudioRoutePreference {
    Auto,
    Speaker,
    Earpiece,
}

data class CallAudioDeviceSnapshot(
    val speakerAvailable: Boolean = true,
    val earpieceAvailable: Boolean = true,
    val externalHeadsetAvailable: Boolean = false,
)

data class CallAudioRouteState(
    val preference: CallAudioRoutePreference = CallAudioRoutePreference.Auto,
    val activeRoute: CallAudioRoute = CallAudioRoute.Speaker,
    val externalHeadsetAvailable: Boolean = false,
)

enum class IncomingAudioStatus {
    TalkingMuted,
    NoFrames,
    Silent,
    Audible,
}

data class IncomingAudioMeter(
    val status: IncomingAudioStatus = IncomingAudioStatus.NoFrames,
    val peakNorm: Float = 0f,
    val framesReceived: Long = 0L,
    val lastFrameAtMs: Long? = null,
)

object CallAudioRouting {
    const val AUDIBLE_PEAK_THRESHOLD = 0.012f
    const val FRAME_STALE_MS = 1_500L

    /**
     * Resolves the effective output route for a voice call:
     * - `Auto`: respects a connected Bluetooth/wired headset first; otherwise defaults to
     *   loudspeaker so Vector's microphone is clearly audible.
     * - `Speaker`: explicitly uses loudspeaker when available.
     * - `Earpiece`: uses connected headset if present, otherwise built-in earpiece.
     */
    fun resolveRoute(
        preference: CallAudioRoutePreference,
        devices: CallAudioDeviceSnapshot,
    ): CallAudioRoute = when (preference) {
        CallAudioRoutePreference.Auto -> when {
            devices.externalHeadsetAvailable -> CallAudioRoute.ExternalHeadset
            devices.speakerAvailable -> CallAudioRoute.Speaker
            devices.earpieceAvailable -> CallAudioRoute.Earpiece
            else -> CallAudioRoute.Speaker
        }
        CallAudioRoutePreference.Speaker -> when {
            devices.speakerAvailable -> CallAudioRoute.Speaker
            devices.externalHeadsetAvailable -> CallAudioRoute.ExternalHeadset
            else -> CallAudioRoute.Earpiece
        }
        CallAudioRoutePreference.Earpiece -> when {
            devices.externalHeadsetAvailable -> CallAudioRoute.ExternalHeadset
            devices.earpieceAvailable -> CallAudioRoute.Earpiece
            else -> CallAudioRoute.Speaker
        }
    }

    /**
     * Computes the next user preference when tapping the Speaker/Earpiece toggle.
     * When a headset is connected, toggling off Speaker returns to Auto (ExternalHeadset);
     * without a headset, toggles cleanly between Speaker and Earpiece.
     */
    fun nextPreferenceOnToggle(
        currentRoute: CallAudioRoute,
        devices: CallAudioDeviceSnapshot,
    ): CallAudioRoutePreference = when (currentRoute) {
        CallAudioRoute.Speaker -> if (devices.externalHeadsetAvailable) {
            CallAudioRoutePreference.Auto
        } else {
            CallAudioRoutePreference.Earpiece
        }
        CallAudioRoute.Earpiece,
        CallAudioRoute.ExternalHeadset,
        -> CallAudioRoutePreference.Speaker
    }

    fun buildState(
        preference: CallAudioRoutePreference,
        devices: CallAudioDeviceSnapshot,
    ): CallAudioRouteState = CallAudioRouteState(
        preference = preference,
        activeRoute = resolveRoute(preference, devices),
        externalHeadsetAvailable = devices.externalHeadsetAvailable,
    )

    fun routeLabel(route: CallAudioRoute): String = when (route) {
        CallAudioRoute.Speaker -> "Speaker"
        CallAudioRoute.Earpiece -> "Earpiece"
        CallAudioRoute.ExternalHeadset -> "Headset"
    }

    fun toggleButtonLabel(state: CallAudioRouteState): String = when (state.activeRoute) {
        CallAudioRoute.Speaker -> if (state.externalHeadsetAvailable) "Speaker · Tap for Headset" else "Speaker · Tap for Earpiece"
        CallAudioRoute.Earpiece -> "Earpiece · Tap for Speaker"
        CallAudioRoute.ExternalHeadset -> "Headset · Tap for Speaker"
    }

    /**
     * Computes normalized peak amplitude in `[0f, 1f]` for raw 16-bit signed little-endian mono PCM.
     */
    fun computePcm16PeakNorm(bytes: ByteArray): Float {
        val len = bytes.size and 1.inv()
        if (len <= 0) return 0f
        var maxAbs = 0
        var i = 0
        while (i < len) {
            val lo = bytes[i].toInt() and 0xFF
            val hi = bytes[i + 1].toInt()
            val sample = (hi shl 8) or lo
            val mag = abs(sample)
            if (mag > maxAbs) maxAbs = mag
            i += 2
        }
        return (maxAbs / 32768f).coerceIn(0f, 1f)
    }

    /**
     * Classifies incoming robot audio so the operator can tell "no frames arriving"
     * from "frames arriving but silent" vs "hearing Vector".
     */
    fun classifyIncomingAudio(
        talking: Boolean,
        framesReceived: Long,
        lastFrameAtMs: Long?,
        peakNorm: Float,
        nowMs: Long,
    ): IncomingAudioStatus {
        if (talking) return IncomingAudioStatus.TalkingMuted
        if (framesReceived <= 0L || lastFrameAtMs == null || nowMs - lastFrameAtMs > FRAME_STALE_MS) {
            return IncomingAudioStatus.NoFrames
        }
        return if (peakNorm >= AUDIBLE_PEAK_THRESHOLD) {
            IncomingAudioStatus.Audible
        } else {
            IncomingAudioStatus.Silent
        }
    }

    fun statusLabel(meter: IncomingAudioMeter): String = when (meter.status) {
        IncomingAudioStatus.TalkingMuted -> "Vector mic muted while talking"
        IncomingAudioStatus.NoFrames -> if (meter.framesReceived == 0L) {
            "No audio frames from Vector yet"
        } else {
            "No audio frames arriving"
        }
        IncomingAudioStatus.Silent -> "Receiving audio (${meter.framesReceived} frames) · quiet"
        IncomingAudioStatus.Audible -> "Hearing Vector"
    }
}
