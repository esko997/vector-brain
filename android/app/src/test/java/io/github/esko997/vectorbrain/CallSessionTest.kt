package io.github.esko997.vectorbrain

import io.github.esko997.vectorbrain.data.CallPhase
import io.github.esko997.vectorbrain.data.CallProtocol
import io.github.esko997.vectorbrain.data.CallServerMessage
import io.github.esko997.vectorbrain.data.CallStateMachine
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class CallSessionTest {
    @Test
    fun callerNameSanitizationUrlBuildingAndMessageEncoding() {
        assertEquals("SAM", CallProtocol.sanitizeCallerName("  SAM  "))
        assertEquals("ALEX SMITH", CallProtocol.sanitizeCallerName("ALEX   SMITH\n"))
        assertEquals("ABCDEFGHIJKLMN", CallProtocol.sanitizeCallerName("ABCDEFGHIJKLMNOPQRST"))
        assertEquals("", CallProtocol.sanitizeCallerName("   \t\r\n "))

        assertEquals(
            "ws://vector.example.test:8765/ws/call?name=SAM",
            CallProtocol.buildCallWsUrl("http://vector.example.test:8765/", "SAM"),
        )
        assertEquals(
            "wss://vector.example.com/ws/call?name=ALEX%20S",
            CallProtocol.buildCallWsUrl("https://vector.example.com", "ALEX S"),
        )
        assertNull(CallProtocol.buildCallWsUrl("", "SAM"))
        assertNull(CallProtocol.buildCallWsUrl("http://vector.example.test:8765", "   "))

        assertEquals("""{"type":"talk","on":true}""", CallProtocol.encodeTalkMessage(true))
        assertEquals("""{"type":"talk","on":false}""", CallProtocol.encodeTalkMessage(false))
        assertEquals("""{"type":"hangup"}""", CallProtocol.encodeHangupMessage())
        assertEquals(640, CallProtocol.PCM_BYTES_PER_FRAME) // 20 ms @ 16 kHz mono 16-bit
        assertEquals("00:00", CallProtocol.formatDuration(0))
        assertEquals("01:05", CallProtocol.formatDuration(65))
    }

    @Test
    fun parsesAllBrainToPhoneMessagesAndRejectsMalformedJson() {
        assertEquals(CallServerMessage.Ringing, CallProtocol.parseServerMessage("""{"type":"ringing"}"""))
        assertEquals(CallServerMessage.Answered, CallProtocol.parseServerMessage("""{"type":"answered"}"""))
        assertEquals(
            CallServerMessage.Ended("timeout"),
            CallProtocol.parseServerMessage("""{"type":"ended","reason":"timeout"}"""),
        )
        assertEquals(
            CallServerMessage.Ended("button"),
            CallProtocol.parseServerMessage("""{"type":"ended","reason":"button"}"""),
        )
        assertEquals(
            CallServerMessage.Unknown("future_event"),
            CallProtocol.parseServerMessage("""{"type":"future_event"}"""),
        )
        assertNull(CallProtocol.parseServerMessage("not json"))
        assertNull(CallProtocol.parseServerMessage("""{"missing_type":1}"""))
    }

    @Test
    fun endedReasonsProducePlainWordMessagesForEverySpecReason() {
        val specReasons = listOf("hangup", "timeout", "busy", "robot_offline", "button", "replaced")
        for (reason in specReasons) {
            val text = CallProtocol.endedReasonText(reason)
            assertTrue("Expected non-blank plain message for $reason", text.isNotBlank())
            assertFalse("Raw underscore should not leak for $reason: $text", text.contains("_"))
        }
        assertTrue(CallProtocol.endedReasonText("timeout").lowercase().contains("no answer"))
        assertTrue(CallProtocol.endedReasonText("busy").lowercase().contains("another call"))
        assertTrue(CallProtocol.endedReasonText("robot_offline").lowercase().contains("offline"))
        assertTrue(CallProtocol.endedReasonText("button").lowercase().contains("back button"))
        assertTrue(CallProtocol.endedReasonText("replaced").lowercase().contains("another call"))
        assertTrue(CallProtocol.endedReasonText("connection_lost").lowercase().contains("lost"))
        assertTrue(CallProtocol.endedReasonText("local_hangup").lowercase().contains("hung up"))
    }

    @Test
    fun stateTransitionsCoverConnectingRingingInCallTimerAndEveryEndedReason() {
        val reasons = listOf("hangup", "timeout", "busy", "robot_offline", "button", "replaced")
        for (reason in reasons) {
            val sm = CallStateMachine()
            assertEquals(CallPhase.Idle, sm.snapshot().phase)

            val connecting = sm.startCall("ALEX")
            assertEquals(CallPhase.Connecting, connecting.phase)
            assertEquals("ALEX", connecting.callerName)
            assertFalse(sm.shouldSendMicAudio())
            assertFalse(sm.shouldPlayIncomingAudio())

            val (ringing, ringAction) = sm.onServerMessage(CallServerMessage.Ringing, nowMs = 1000L)
            assertEquals(CallPhase.Ringing, ringing.phase)
            assertFalse(ringAction.startAudio)
            assertFalse(sm.shouldSendMicAudio())
            assertFalse(sm.shouldPlayIncomingAudio())

            val (inCall, ansAction) = sm.onServerMessage(CallServerMessage.Answered, nowMs = 5000L)
            assertEquals(CallPhase.InCall, inCall.phase)
            assertTrue(ansAction.startAudio)
            assertFalse(inCall.talking)
            assertFalse(sm.shouldSendMicAudio())
            assertTrue(sm.shouldPlayIncomingAudio())

            val ticked = sm.onTick(nowMs = 12_500L)
            assertEquals(7L, ticked.elapsedSeconds)

            val (ended, endAction) = sm.onServerMessage(CallServerMessage.Ended(reason), nowMs = 13_000L)
            assertEquals(CallPhase.Ended, ended.phase)
            assertEquals(reason, ended.endedReason)
            assertEquals(CallProtocol.endedReasonText(reason), ended.endedMessage)
            assertTrue(endAction.closeSocket)
            assertTrue(endAction.stopAudio)
            assertTrue(endAction.clearPlaybackBuffer)
            assertFalse(sm.shouldSendMicAudio())
            assertFalse(sm.shouldPlayIncomingAudio())

            // Follow-up socket close after server ended must preserve the server's ended reason
            val (afterClose, closeAction) = sm.onSocketClosed(wasClean = true)
            assertEquals(reason, afterClose.endedReason)
            assertFalse(closeAction.stopAudio)
        }
    }

    @Test
    fun talkGatingOnlyAllowsTalkingDuringInCallAndEnforcesHalfDuplex() {
        val sm = CallStateMachine()

        // Idle, Connecting, and Ringing reject talk presses without emitting JSON
        assertNull(sm.onTalkChanged(true).second.sendText)
        assertFalse(sm.shouldSendMicAudio())

        sm.startCall("SAM")
        assertNull(sm.onTalkChanged(true).second.sendText)
        assertFalse(sm.shouldSendMicAudio())

        sm.onServerMessage(CallServerMessage.Ringing, nowMs = 1000L)
        assertNull(sm.onTalkChanged(true).second.sendText)
        assertFalse(sm.shouldSendMicAudio())

        // Answered -> listening by default (half-duplex: incoming plays, mic blocked)
        sm.onServerMessage(CallServerMessage.Answered, nowMs = 2000L)
        assertTrue(sm.shouldPlayIncomingAudio())
        assertFalse(sm.shouldSendMicAudio())

        // Press talk -> sends talk=true, flushes playback buffer, opens mic, mutes incoming
        val (talkingSnap, pressAction) = sm.onTalkChanged(true)
        assertTrue(talkingSnap.talking)
        assertEquals("""{"type":"talk","on":true}""", pressAction.sendText)
        assertTrue(pressAction.clearPlaybackBuffer)
        assertTrue(sm.shouldSendMicAudio())
        assertFalse(sm.shouldPlayIncomingAudio())

        // Duplicate press while already talking -> no duplicate JSON frame
        assertNull(sm.onTalkChanged(true).second.sendText)

        // Release talk -> sends talk=false, closes mic, resumes incoming playback
        val (listenSnap, releaseAction) = sm.onTalkChanged(false)
        assertFalse(listenSnap.talking)
        assertEquals("""{"type":"talk","on":false}""", releaseAction.sendText)
        assertFalse(sm.shouldSendMicAudio())
        assertTrue(sm.shouldPlayIncomingAudio())

        // Duplicate release -> no duplicate JSON frame
        assertNull(sm.onTalkChanged(false).second.sendText)

        // Local hangup sends hangup JSON, closes socket, stops audio, and blocks further talk
        val (hungUp, hangupAction) = sm.onHangupRequested()
        assertEquals(CallPhase.Ended, hungUp.phase)
        assertEquals("""{"type":"hangup"}""", hangupAction.sendText)
        assertTrue(hangupAction.closeSocket)
        assertTrue(hangupAction.stopAudio)
        assertTrue(hangupAction.clearPlaybackBuffer)
        assertFalse(sm.shouldSendMicAudio())
        assertFalse(sm.shouldPlayIncomingAudio())
        assertNull(sm.onTalkChanged(true).second.sendText)

        // Second hangup is a no-op
        assertNull(sm.onHangupRequested().second.sendText)
    }

    @Test
    fun unexpectedDisconnectAndMicPermissionRefusalHandledPlainly() {
        val sm = CallStateMachine()
        val denied = sm.onMicPermissionDenied()
        assertNotNull(denied.micPermissionError)
        assertTrue(denied.micPermissionError!!.lowercase().contains("microphone"))
        assertEquals(CallPhase.Idle, denied.phase)

        sm.startCall("SAM")
        val (dropped, action) = sm.onSocketClosed(wasClean = false)
        assertEquals(CallPhase.Ended, dropped.phase)
        assertEquals("connection_lost", dropped.endedReason)
        assertTrue(action.stopAudio)
        assertTrue(action.clearPlaybackBuffer)

        val reset = sm.resetToIdle()
        assertEquals(CallPhase.Idle, reset.phase)
        assertEquals("SAM", reset.callerName)
    }
}
