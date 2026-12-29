package io.github.esko997.vectorbrain.ui.components

import android.Manifest
import android.content.pm.PackageManager
import androidx.activity.compose.BackHandler
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.background
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.gestures.waitForUpOrCancellation
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardActions
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.VolumeUp
import androidx.compose.material.icons.rounded.Call
import androidx.compose.material.icons.rounded.CallEnd
import androidx.compose.material.icons.rounded.HeadsetMic
import androidx.compose.material.icons.rounded.Mic
import androidx.compose.material.icons.rounded.MicOff
import androidx.compose.material.icons.rounded.PhoneInTalk
import androidx.compose.material3.Icon
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.OutlinedTextFieldDefaults
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.hapticfeedback.HapticFeedbackType
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalHapticFeedback
import androidx.compose.ui.platform.LocalView
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.ImeAction
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.core.content.ContextCompat
import io.github.esko997.vectorbrain.data.CallAudioRoute
import io.github.esko997.vectorbrain.data.CallAudioRouteState
import io.github.esko997.vectorbrain.data.CallAudioRouting
import io.github.esko997.vectorbrain.data.CallPhase
import io.github.esko997.vectorbrain.data.CallProtocol
import io.github.esko997.vectorbrain.data.CallSnapshot
import io.github.esko997.vectorbrain.data.IncomingAudioMeter
import io.github.esko997.vectorbrain.data.IncomingAudioStatus
import io.github.esko997.vectorbrain.protocol.CallStatus
import io.github.esko997.vectorbrain.ui.theme.CockpitColors

@Composable
fun CallScreen(
    callState: CallSnapshot,
    callAudioRoute: CallAudioRouteState,
    incomingAudio: IncomingAudioMeter,
    savedCallerName: String,
    serverCallStatus: CallStatus?,
    robotConnected: Boolean,
    serverReachable: Boolean,
    onSaveCallerName: (String) -> Unit,
    onStartCall: (String) -> Unit,
    onTalkChanged: (Boolean) -> Unit,
    onToggleAudioRoute: () -> Unit,
    onHangup: () -> Unit,
    onMicPermissionDenied: () -> Unit,
    onClearMicPermissionError: () -> Unit,
    onResetEnded: () -> Unit,
    onCloseScreen: () -> Unit,
    modifier: Modifier = Modifier,
) {
    val context = LocalContext.current
    val view = LocalView.current
    val haptics = LocalHapticFeedback.current

    var nameDraft by rememberSaveable { mutableStateOf(savedCallerName) }
    var namePromptError by remember { mutableStateOf<String?>(null) }
    var pendingCallName by remember { mutableStateOf<String?>(null) }

    LaunchedEffect(savedCallerName) {
        if (nameDraft.isBlank() && savedCallerName.isNotBlank()) {
            nameDraft = savedCallerName
        }
    }

    // Keep screen awake during a call screen session, and hang up if leaving this screen
    BackHandler { onCloseScreen() }

    DisposableEffect(view) {
        val prev = view.keepScreenOn
        view.keepScreenOn = true
        onDispose {
            view.keepScreenOn = prev
            onTalkChanged(false)
            onHangup()
        }
    }

    val micPermissionLauncher = rememberLauncherForActivityResult(
        contract = ActivityResultContracts.RequestPermission(),
    ) { granted ->
        val targetName = pendingCallName
        pendingCallName = null
        if (granted && !targetName.isNullOrBlank()) {
            onClearMicPermissionError()
            onStartCall(targetName)
        } else if (!granted) {
            onMicPermissionDenied()
        }
    }

    fun requestStartCall() {
        val cleanName = CallProtocol.sanitizeCallerName(nameDraft)
        if (cleanName.isEmpty()) {
            namePromptError = "Enter your name first so Vector can show who is calling."
            return
        }
        namePromptError = null
        nameDraft = cleanName
        onSaveCallerName(cleanName)

        val hasMic = ContextCompat.checkSelfPermission(
            context,
            Manifest.permission.RECORD_AUDIO,
        ) == PackageManager.PERMISSION_GRANTED
        if (hasMic) {
            onClearMicPermissionError()
            onStartCall(cleanName)
        } else {
            pendingCallName = cleanName
            micPermissionLauncher.launch(Manifest.permission.RECORD_AUDIO)
        }
    }

    Column(
        modifier = modifier
            .fillMaxSize()
            .verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        // Header row
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text(
                text = "CALL THROUGH VECTOR",
                fontSize = 12.sp,
                fontWeight = FontWeight.Bold,
                letterSpacing = 0.8.sp,
                color = CockpitColors.Text,
            )
            CockpitActionButton(
                text = if (callState.isLiveSession) "Hang Up & Close" else "Back",
                danger = callState.isLiveSession,
                onClick = onCloseScreen,
            )
        }

        if (!serverReachable) {
            CallNoticeCard(
                text = "Server is unreachable. Check your connection before calling.",
                warn = true,
            )
        } else if (!robotConnected) {
            CallNoticeCard(
                text = "Vector is currently offline.",
                warn = true,
            )
        }

        callState.micPermissionError?.let { err ->
            CallNoticeCard(text = err, warn = true)
        }

        if (serverCallStatus != null && serverCallStatus.state != "idle" && !callState.isLiveSession) {
            val who = serverCallStatus.name?.takeIf { it.isNotBlank() } ?: "another caller"
            CallNoticeCard(
                text = "Vector is currently ${serverCallStatus.state} with $who.",
                warn = true,
            )
        }

        when (callState.phase) {
            CallPhase.Idle -> {
                Surface(
                    shape = RoundedCornerShape(12.dp),
                    color = CockpitColors.Panel,
                    border = BorderStroke(1.dp, CockpitColors.Border),
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    Column(
                        modifier = Modifier.padding(14.dp),
                        verticalArrangement = Arrangement.spacedBy(10.dp),
                    ) {
                        Text(
                            text = "CALLER NAME",
                            fontSize = 11.sp,
                            fontWeight = FontWeight.SemiBold,
                            letterSpacing = 0.8.sp,
                            color = CockpitColors.Muted,
                        )
                        Text(
                            text = "Shown on Vector's screen while ringing and during the call (up to ${CallProtocol.MAX_CALLER_NAME_CHARS} characters).",
                            color = CockpitColors.Muted,
                            fontSize = 12.sp,
                        )
                        OutlinedTextField(
                            value = nameDraft,
                            onValueChange = { next ->
                                nameDraft = next.filter { !it.isISOControl() }.take(CallProtocol.MAX_CALLER_NAME_CHARS)
                                namePromptError = null
                            },
                            label = { Text("Your name", fontSize = 11.sp) },
                            placeholder = { Text("e.g. SAM", fontSize = 12.sp, color = CockpitColors.Muted) },
                            singleLine = true,
                            keyboardOptions = KeyboardOptions(imeAction = ImeAction.Done),
                            keyboardActions = KeyboardActions(onDone = { requestStartCall() }),
                            colors = OutlinedTextFieldDefaults.colors(
                                focusedContainerColor = CockpitColors.PanelInner,
                                unfocusedContainerColor = CockpitColors.PanelInner,
                                focusedBorderColor = CockpitColors.Accent,
                                unfocusedBorderColor = CockpitColors.Border,
                                focusedTextColor = CockpitColors.Text,
                                unfocusedTextColor = CockpitColors.Text,
                            ),
                            modifier = Modifier.fillMaxWidth(),
                        )
                        namePromptError?.let { err ->
                            Text(text = err, color = CockpitColors.Warn, fontSize = 11.sp)
                        }

                        Surface(
                            onClick = { requestStartCall() },
                            enabled = serverReachable,
                            shape = RoundedCornerShape(10.dp),
                            color = CockpitColors.AccentContainer,
                            border = BorderStroke(1.dp, CockpitColors.AccentBorder),
                            modifier = Modifier
                                .fillMaxWidth()
                                .height(54.dp),
                        ) {
                            Row(
                                verticalAlignment = Alignment.CenterVertically,
                                horizontalArrangement = Arrangement.Center,
                            ) {
                                Icon(
                                    imageVector = Icons.Rounded.Call,
                                    contentDescription = "Call Vector",
                                    tint = if (serverReachable) CockpitColors.Accent else CockpitColors.Muted,
                                    modifier = Modifier.size(20.dp),
                                )
                                Text(
                                    text = "CALL VECTOR",
                                    color = if (serverReachable) Color(0xFFB7FFEA) else CockpitColors.Muted,
                                    fontSize = 14.sp,
                                    fontWeight = FontWeight.Bold,
                                    letterSpacing = 0.8.sp,
                                    modifier = Modifier.padding(start = 8.dp),
                                )
                            }
                        }

                        Text(
                            text = "Voice-only walkie-talkie call. Someone taps Vector's back to answer. Calling never moves Vector or changes his mode.",
                            color = CockpitColors.Muted,
                            fontSize = 11.sp,
                        )
                    }
                }
            }

            CallPhase.Connecting -> {
                CallStateCard(
                    badge = "CONNECTING",
                    badgeTone = PillTone.Neutral,
                    headline = "Connecting to Vector...",
                    subtitle = "Caller name: ${callState.callerName.uppercase()}",
                    onHangup = onHangup,
                )
            }

            CallPhase.Ringing -> {
                CallStateCard(
                    badge = "RINGING",
                    badgeTone = PillTone.Warn,
                    headline = "Waiting for someone to tap Vector's back",
                    subtitle = "Showing ${callState.callerName.uppercase()} on Vector's screen",
                    onHangup = onHangup,
                )
            }

            CallPhase.InCall -> {
                Surface(
                    shape = RoundedCornerShape(12.dp),
                    color = CockpitColors.Panel,
                    border = BorderStroke(
                        1.dp,
                        if (callState.talking) CockpitColors.Accent else CockpitColors.Border,
                    ),
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    Column(
                        modifier = Modifier.padding(16.dp),
                        horizontalAlignment = Alignment.CenterHorizontally,
                        verticalArrangement = Arrangement.spacedBy(12.dp),
                    ) {
                        Row(
                            modifier = Modifier.fillMaxWidth(),
                            horizontalArrangement = Arrangement.SpaceBetween,
                            verticalAlignment = Alignment.CenterVertically,
                        ) {
                            StatusPill(text = "IN CALL · ${callState.callerName.uppercase()}", tone = PillTone.Ok)
                            Text(
                                text = CallProtocol.formatDuration(callState.elapsedSeconds),
                                color = CockpitColors.Text,
                                fontSize = 18.sp,
                                fontWeight = FontWeight.Bold,
                                fontFamily = FontFamily.Monospace,
                            )
                        }

                        Text(
                            text = if (callState.talking) {
                                "Talking — Vector is playing your voice"
                            } else {
                                "Listening — hold the button below to talk"
                            },
                            color = if (callState.talking) CockpitColors.Accent else CockpitColors.Muted,
                            fontSize = 13.sp,
                            fontWeight = FontWeight.Medium,
                            textAlign = TextAlign.Center,
                        )

                        // Speaker / Earpiece / Headset toggle (defaults to Speaker unless headset connected)
                        Surface(
                            onClick = onToggleAudioRoute,
                            shape = RoundedCornerShape(8.dp),
                            color = if (callAudioRoute.activeRoute == CallAudioRoute.Speaker) {
                                CockpitColors.BlueContainer
                            } else {
                                CockpitColors.PanelInner
                            },
                            border = BorderStroke(
                                1.dp,
                                if (callAudioRoute.activeRoute == CallAudioRoute.Speaker) {
                                    CockpitColors.Blue
                                } else {
                                    CockpitColors.BorderSubtle
                                },
                            ),
                            modifier = Modifier.fillMaxWidth(),
                        ) {
                            Row(
                                modifier = Modifier
                                    .fillMaxWidth()
                                    .padding(horizontal = 12.dp, vertical = 9.dp),
                                verticalAlignment = Alignment.CenterVertically,
                                horizontalArrangement = Arrangement.Center,
                            ) {
                                Icon(
                                    imageVector = when (callAudioRoute.activeRoute) {
                                        CallAudioRoute.Speaker -> Icons.AutoMirrored.Rounded.VolumeUp
                                        CallAudioRoute.ExternalHeadset -> Icons.Rounded.HeadsetMic
                                        CallAudioRoute.Earpiece -> Icons.Rounded.PhoneInTalk
                                    },
                                    contentDescription = CallAudioRouting.routeLabel(callAudioRoute.activeRoute),
                                    tint = if (callAudioRoute.activeRoute == CallAudioRoute.Speaker) {
                                        CockpitColors.Blue
                                    } else {
                                        CockpitColors.Text
                                    },
                                    modifier = Modifier.size(18.dp),
                                )
                                Text(
                                    text = CallAudioRouting.toggleButtonLabel(callAudioRoute),
                                    color = CockpitColors.Text,
                                    fontSize = 12.sp,
                                    fontWeight = FontWeight.SemiBold,
                                    modifier = Modifier.padding(start = 8.dp),
                                )
                            }
                        }

                        // Incoming "Hearing Vector" peak level indicator
                        HearingVectorIndicator(meter = incomingAudio)

                        // Large push-to-talk hold button (strictly half-duplex: talk on press, off on release/cancel)
                        Surface(
                            shape = RoundedCornerShape(16.dp),
                            color = if (callState.talking) CockpitColors.AccentContainer else CockpitColors.PanelInner,
                            border = BorderStroke(
                                2.dp,
                                if (callState.talking) CockpitColors.Accent else CockpitColors.Blue,
                            ),
                            modifier = Modifier
                                .fillMaxWidth()
                                .height(156.dp)
                                .pointerInput(Unit) {
                                    awaitEachGesture {
                                        val down = awaitFirstDown(requireUnconsumed = false)
                                        down.consume()
                                        haptics.performHapticFeedback(HapticFeedbackType.LongPress)
                                        onTalkChanged(true)
                                        waitForUpOrCancellation()
                                        onTalkChanged(false)
                                    }
                                },
                        ) {
                            Box(
                                contentAlignment = Alignment.Center,
                                modifier = Modifier.fillMaxSize(),
                            ) {
                                Column(
                                    horizontalAlignment = Alignment.CenterHorizontally,
                                    verticalArrangement = Arrangement.spacedBy(8.dp),
                                ) {
                                    Icon(
                                        imageVector = if (callState.talking) Icons.Rounded.Mic else Icons.Rounded.MicOff,
                                        contentDescription = "Hold to talk",
                                        tint = if (callState.talking) CockpitColors.Accent else CockpitColors.Blue,
                                        modifier = Modifier.size(44.dp),
                                    )
                                    Text(
                                        text = if (callState.talking) "TALKING..." else "HOLD TO TALK",
                                        color = if (callState.talking) Color(0xFFB7FFEA) else CockpitColors.Text,
                                        fontSize = 18.sp,
                                        fontWeight = FontWeight.Bold,
                                        letterSpacing = 1.sp,
                                    )
                                    Text(
                                        text = if (callState.talking) "Release to listen" else "Press and hold to speak",
                                        color = CockpitColors.Muted,
                                        fontSize = 12.sp,
                                    )
                                }
                            }
                        }

                        Spacer(modifier = Modifier.height(4.dp))

                        HangupButton(onClick = onHangup)
                    }
                }
            }

            CallPhase.Ended -> {
                Surface(
                    shape = RoundedCornerShape(12.dp),
                    color = CockpitColors.Panel,
                    border = BorderStroke(1.dp, CockpitColors.Border),
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    Column(
                        modifier = Modifier.padding(16.dp),
                        horizontalAlignment = Alignment.CenterHorizontally,
                        verticalArrangement = Arrangement.spacedBy(12.dp),
                    ) {
                        StatusPill(text = "CALL ENDED", tone = PillTone.Neutral)
                        Text(
                            text = callState.endedMessage ?: CallProtocol.endedReasonText(callState.endedReason),
                            color = CockpitColors.Text,
                            fontSize = 15.sp,
                            fontWeight = FontWeight.SemiBold,
                            textAlign = TextAlign.Center,
                        )
                        if (callState.elapsedSeconds > 0L) {
                            Text(
                                text = "Duration: ${CallProtocol.formatDuration(callState.elapsedSeconds)}",
                                color = CockpitColors.Muted,
                                fontSize = 12.sp,
                                fontFamily = FontFamily.Monospace,
                            )
                        }
                        Row(
                            modifier = Modifier.fillMaxWidth(),
                            horizontalArrangement = Arrangement.spacedBy(8.dp),
                        ) {
                            CockpitActionButton(
                                text = "Call Again",
                                primary = true,
                                onClick = {
                                    onResetEnded()
                                    requestStartCall()
                                },
                                modifier = Modifier.weight(1f),
                            )
                            CockpitActionButton(
                                text = "Done",
                                onClick = onCloseScreen,
                                modifier = Modifier.weight(1f),
                            )
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun CallStateCard(
    badge: String,
    badgeTone: PillTone,
    headline: String,
    subtitle: String,
    onHangup: () -> Unit,
) {
    Surface(
        shape = RoundedCornerShape(12.dp),
        color = CockpitColors.Panel,
        border = BorderStroke(1.dp, CockpitColors.Border),
        modifier = Modifier.fillMaxWidth(),
    ) {
        Column(
            modifier = Modifier.padding(18.dp),
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(12.dp),
        ) {
            StatusPill(text = badge, tone = badgeTone)
            Text(
                text = headline,
                color = CockpitColors.Text,
                fontSize = 16.sp,
                fontWeight = FontWeight.SemiBold,
                textAlign = TextAlign.Center,
            )
            Text(
                text = subtitle,
                color = CockpitColors.Muted,
                fontSize = 12.sp,
                fontFamily = FontFamily.Monospace,
                textAlign = TextAlign.Center,
            )
            Spacer(modifier = Modifier.height(6.dp))
            HangupButton(onClick = onHangup)
        }
    }
}

@Composable
private fun HangupButton(onClick: () -> Unit) {
    Surface(
        onClick = onClick,
        shape = RoundedCornerShape(10.dp),
        color = CockpitColors.DangerContainer,
        border = BorderStroke(1.dp, CockpitColors.DangerBorder),
        modifier = Modifier
            .fillMaxWidth()
            .height(52.dp),
    ) {
        Row(
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.Center,
        ) {
            Icon(
                imageVector = Icons.Rounded.CallEnd,
                contentDescription = "Hang up",
                tint = Color(0xFFFFD0D6),
                modifier = Modifier.size(20.dp),
            )
            Text(
                text = "HANG UP",
                color = Color(0xFFFFD0D6),
                fontSize = 14.sp,
                fontWeight = FontWeight.Bold,
                letterSpacing = 0.8.sp,
                modifier = Modifier.padding(start = 8.dp),
            )
        }
    }
}

@Composable
private fun HearingVectorIndicator(meter: IncomingAudioMeter) {
    val dotColor = when (meter.status) {
        IncomingAudioStatus.Audible -> CockpitColors.Accent
        IncomingAudioStatus.Silent -> CockpitColors.Warn
        IncomingAudioStatus.NoFrames,
        IncomingAudioStatus.TalkingMuted,
        -> CockpitColors.Muted
    }
    val fillFraction = when (meter.status) {
        IncomingAudioStatus.Audible -> meter.peakNorm.coerceIn(0.06f, 1f)
        IncomingAudioStatus.Silent -> meter.peakNorm.coerceIn(0f, 0.05f)
        IncomingAudioStatus.NoFrames,
        IncomingAudioStatus.TalkingMuted,
        -> 0f
    }

    Surface(
        shape = RoundedCornerShape(8.dp),
        color = CockpitColors.PanelInner,
        border = BorderStroke(
            1.dp,
            if (meter.status == IncomingAudioStatus.Audible) CockpitColors.AccentBorder else CockpitColors.BorderSubtle,
        ),
        modifier = Modifier.fillMaxWidth(),
    ) {
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .padding(horizontal = 10.dp, vertical = 8.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                Box(
                    modifier = Modifier
                        .size(8.dp)
                        .clip(CircleShape)
                        .background(dotColor),
                )
                Text(
                    text = CallAudioRouting.statusLabel(meter),
                    color = if (meter.status == IncomingAudioStatus.Audible) CockpitColors.Accent else CockpitColors.Muted,
                    fontSize = 11.sp,
                    fontWeight = if (meter.status == IncomingAudioStatus.Audible) FontWeight.SemiBold else FontWeight.Normal,
                    fontFamily = FontFamily.Monospace,
                )
            }
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .height(6.dp)
                    .clip(RoundedCornerShape(3.dp))
                    .background(CockpitColors.Bg),
            ) {
                if (fillFraction > 0f) {
                    Box(
                        modifier = Modifier
                            .fillMaxHeight()
                            .fillMaxWidth(fillFraction)
                            .clip(RoundedCornerShape(3.dp))
                            .background(dotColor),
                    )
                }
            }
        }
    }
}

@Composable
private fun CallNoticeCard(text: String, warn: Boolean) {
    Surface(
        shape = RoundedCornerShape(8.dp),
        color = if (warn) CockpitColors.WarnContainer else CockpitColors.PanelInner,
        border = BorderStroke(1.dp, if (warn) CockpitColors.Warn else CockpitColors.BorderSubtle),
        modifier = Modifier.fillMaxWidth(),
    ) {
        Text(
            text = text,
            color = if (warn) CockpitColors.Warn else CockpitColors.Text,
            fontSize = 12.sp,
            modifier = Modifier.padding(horizontal = 10.dp, vertical = 8.dp),
        )
    }
}
