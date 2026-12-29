package io.github.esko997.vectorbrain

import io.github.esko997.vectorbrain.data.CallAudioDeviceSnapshot
import io.github.esko997.vectorbrain.data.CallAudioRoute
import io.github.esko997.vectorbrain.data.CallAudioRoutePreference
import io.github.esko997.vectorbrain.data.CallAudioRouting
import io.github.esko997.vectorbrain.data.IncomingAudioMeter
import io.github.esko997.vectorbrain.data.IncomingAudioStatus
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class CallAudioRoutingTest {
    @Test
    fun defaultsToSpeakerWithoutHeadsetAndRespectsConnectedHeadset() {
        val phoneOnly = CallAudioDeviceSnapshot(
            speakerAvailable = true,
            earpieceAvailable = true,
            externalHeadsetAvailable = false,
        )
        assertEquals(
            CallAudioRoute.Speaker,
            CallAudioRouting.resolveRoute(CallAudioRoutePreference.Auto, phoneOnly),
        )

        val withHeadset = CallAudioDeviceSnapshot(
            speakerAvailable = true,
            earpieceAvailable = true,
            externalHeadsetAvailable = true,
        )
        assertEquals(
            CallAudioRoute.ExternalHeadset,
            CallAudioRouting.resolveRoute(CallAudioRoutePreference.Auto, withHeadset),
        )
    }

    @Test
    fun toggleSwitchesBetweenSpeakerAndEarpieceOrHeadsetAndHandlesDeviceChanges() {
        val phoneOnly = CallAudioDeviceSnapshot(
            speakerAvailable = true,
            earpieceAvailable = true,
            externalHeadsetAvailable = false,
        )
        val withHeadset = CallAudioDeviceSnapshot(
            speakerAvailable = true,
            earpieceAvailable = true,
            externalHeadsetAvailable = true,
        )

        // Phone only: Auto (Speaker) -> toggle -> Earpiece -> toggle -> Speaker
        val initial = CallAudioRouting.buildState(CallAudioRoutePreference.Auto, phoneOnly)
        assertEquals(CallAudioRoute.Speaker, initial.activeRoute)
        assertTrue(CallAudioRouting.toggleButtonLabel(initial).contains("Earpiece"))

        val toEarpiecePref = CallAudioRouting.nextPreferenceOnToggle(initial.activeRoute, phoneOnly)
        assertEquals(CallAudioRoutePreference.Earpiece, toEarpiecePref)
        val earpieceState = CallAudioRouting.buildState(toEarpiecePref, phoneOnly)
        assertEquals(CallAudioRoute.Earpiece, earpieceState.activeRoute)
        assertTrue(CallAudioRouting.toggleButtonLabel(earpieceState).contains("Speaker"))

        val backToSpeakerPref = CallAudioRouting.nextPreferenceOnToggle(earpieceState.activeRoute, phoneOnly)
        assertEquals(CallAudioRoutePreference.Speaker, backToSpeakerPref)
        assertEquals(CallAudioRoute.Speaker, CallAudioRouting.resolveRoute(backToSpeakerPref, phoneOnly))

        // Connected headset: Auto (Headset) -> toggle -> Speaker -> toggle -> Auto (Headset)
        val headsetInitial = CallAudioRouting.buildState(CallAudioRoutePreference.Auto, withHeadset)
        assertEquals(CallAudioRoute.ExternalHeadset, headsetInitial.activeRoute)
        assertTrue(CallAudioRouting.toggleButtonLabel(headsetInitial).contains("Headset"))

        val forceSpeakerPref = CallAudioRouting.nextPreferenceOnToggle(headsetInitial.activeRoute, withHeadset)
        assertEquals(CallAudioRoutePreference.Speaker, forceSpeakerPref)
        val forcedSpeaker = CallAudioRouting.buildState(forceSpeakerPref, withHeadset)
        assertEquals(CallAudioRoute.Speaker, forcedSpeaker.activeRoute)
        assertTrue(CallAudioRouting.toggleButtonLabel(forcedSpeaker).contains("Headset"))

        val backToHeadsetPref = CallAudioRouting.nextPreferenceOnToggle(forcedSpeaker.activeRoute, withHeadset)
        assertEquals(CallAudioRoutePreference.Auto, backToHeadsetPref)
        assertEquals(CallAudioRoute.ExternalHeadset, CallAudioRouting.resolveRoute(backToHeadsetPref, withHeadset))

        // Mid-call headset unplug while in Auto falls back cleanly to Speaker
        assertEquals(CallAudioRoute.Speaker, CallAudioRouting.resolveRoute(backToHeadsetPref, phoneOnly))

        // Device without earpiece falls back to Speaker even if Earpiece preference was chosen
        val tabletNoEarpiece = CallAudioDeviceSnapshot(
            speakerAvailable = true,
            earpieceAvailable = false,
            externalHeadsetAvailable = false,
        )
        assertEquals(CallAudioRoute.Speaker, CallAudioRouting.resolveRoute(CallAudioRoutePreference.Earpiece, tabletNoEarpiece))
    }

    @Test
    fun computesSigned16BitLittleEndianPcmPeakNormAccurately() {
        assertEquals(0f, CallAudioRouting.computePcm16PeakNorm(ByteArray(0)), 1e-6f)
        assertEquals(0f, CallAudioRouting.computePcm16PeakNorm(ByteArray(640)), 1e-6f)

        // +16384 in s16le = [0x00, 0x40] -> 0.5
        val halfScale = byteArrayOf(0x00, 0x00, 0x00, 0x40)
        assertEquals(0.5f, CallAudioRouting.computePcm16PeakNorm(halfScale), 1e-4f)

        // -32768 in s16le = [0x00, 0x80] -> 1.0
        val minInt16 = byteArrayOf(0x00, 0x80.toByte())
        assertEquals(1.0f, CallAudioRouting.computePcm16PeakNorm(minInt16), 1e-4f)

        // +32767 in s16le = [0xFF, 0x7F] with trailing odd byte ignored safely
        val maxInt16Odd = byteArrayOf(0xFF.toByte(), 0x7F, 0x55)
        assertEquals(32767f / 32768f, CallAudioRouting.computePcm16PeakNorm(maxInt16Odd), 1e-4f)
    }

    @Test
    fun incomingAudioClassificationDistinguishesNoFramesSilentAudibleAndTalking() {
        // Never received a frame
        assertEquals(
            IncomingAudioStatus.NoFrames,
            CallAudioRouting.classifyIncomingAudio(
                talking = false,
                framesReceived = 0L,
                lastFrameAtMs = null,
                peakNorm = 0f,
                nowMs = 5_000L,
            ),
        )
        assertTrue(
            CallAudioRouting.statusLabel(IncomingAudioMeter(IncomingAudioStatus.NoFrames, 0f, 0L, null))
                .lowercase()
                .contains("no audio frames"),
        )

        // Frames arriving, but silent/near-zero
        assertEquals(
            IncomingAudioStatus.Silent,
            CallAudioRouting.classifyIncomingAudio(
                talking = false,
                framesReceived = 25L,
                lastFrameAtMs = 4_900L,
                peakNorm = 0.002f,
                nowMs = 5_000L,
            ),
        )
        assertTrue(
            CallAudioRouting.statusLabel(IncomingAudioMeter(IncomingAudioStatus.Silent, 0.002f, 25L, 4_900L))
                .lowercase()
                .contains("quiet"),
        )

        // Frames arriving with audible peak
        assertEquals(
            IncomingAudioStatus.Audible,
            CallAudioRouting.classifyIncomingAudio(
                talking = false,
                framesReceived = 30L,
                lastFrameAtMs = 4_950L,
                peakNorm = 0.25f,
                nowMs = 5_000L,
            ),
        )
        assertEquals(
            "Hearing Vector",
            CallAudioRouting.statusLabel(IncomingAudioMeter(IncomingAudioStatus.Audible, 0.25f, 30L, 4_950L)),
        )

        // Stale frames (> FRAME_STALE_MS ago) return to NoFrames
        assertEquals(
            IncomingAudioStatus.NoFrames,
            CallAudioRouting.classifyIncomingAudio(
                talking = false,
                framesReceived = 30L,
                lastFrameAtMs = 3_000L,
                peakNorm = 0.25f,
                nowMs = 5_000L,
            ),
        )

        // While push-to-talk is held, reports TalkingMuted
        assertEquals(
            IncomingAudioStatus.TalkingMuted,
            CallAudioRouting.classifyIncomingAudio(
                talking = true,
                framesReceived = 30L,
                lastFrameAtMs = 4_950L,
                peakNorm = 0.25f,
                nowMs = 5_000L,
            ),
        )
    }
}
