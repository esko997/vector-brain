package io.github.esko997.vectorbrain.ui

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.statusBarsPadding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.Chat
import androidx.compose.material.icons.rounded.Call
import androidx.compose.material.icons.rounded.FlashlightOn
import androidx.compose.material.icons.rounded.Gamepad
import androidx.compose.material.icons.rounded.Map
import androidx.compose.material.icons.rounded.Route
import androidx.compose.material.icons.rounded.Sensors
import androidx.compose.material.icons.rounded.Settings
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.NavigationBar
import androidx.compose.material3.NavigationBarItem
import androidx.compose.material3.NavigationBarItemDefaults
import androidx.compose.material3.Scaffold
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.hapticfeedback.HapticFeedbackType
import androidx.compose.ui.platform.LocalHapticFeedback
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.esko997.vectorbrain.data.BatteryDisplayFormatter
import io.github.esko997.vectorbrain.data.BatterySeverity
import io.github.esko997.vectorbrain.data.MapRoutesLogic
import io.github.esko997.vectorbrain.data.ScheduleLogic
import io.github.esko997.vectorbrain.ui.components.AutonomyAndVoiceCard
import io.github.esko997.vectorbrain.ui.components.CallScreen
import io.github.esko997.vectorbrain.ui.components.CameraCard
import io.github.esko997.vectorbrain.ui.components.CockpitActionButton
import io.github.esko997.vectorbrain.ui.components.DriveDeckCard
import io.github.esko997.vectorbrain.ui.components.EmotionsCard
import io.github.esko997.vectorbrain.ui.components.LogStreamCard
import io.github.esko997.vectorbrain.ui.components.MapRoutesPage
import io.github.esko997.vectorbrain.ui.components.PillTone
import io.github.esko997.vectorbrain.ui.components.ServerSettingsDialog
import io.github.esko997.vectorbrain.ui.components.StatusPill
import io.github.esko997.vectorbrain.ui.components.TelemetryCard
import io.github.esko997.vectorbrain.ui.components.WorldMapCard
import io.github.esko997.vectorbrain.ui.theme.CockpitColors

private data class CompactTab(val label: String, val icon: ImageVector)

@Composable
fun CockpitScreen(viewModel: CockpitViewModel) {
    val state by viewModel.ui.collectAsState()
    var compactTab by rememberSaveable { mutableIntStateOf(0) }
    var expandedRightTab by rememberSaveable { mutableIntStateOf(0) }
    var expandedShowMapRoutes by rememberSaveable { mutableStateOf(false) }

    val compactTabs = remember {
        listOf(
            CompactTab("Drive", Icons.Rounded.Gamepad),
            CompactTab("Map", Icons.Rounded.Map),
            CompactTab("Routes", Icons.Rounded.Route),
            CompactTab("Voice", Icons.AutoMirrored.Rounded.Chat),
            CompactTab("Sensors", Icons.Rounded.Sensors),
        )
    }

    DisposableEffect(Unit) {
        onDispose { viewModel.setMapRoutesVisible(false) }
    }

    BoxWithConstraints(
        modifier = Modifier
            .fillMaxSize()
            .background(CockpitColors.Bg),
    ) {
        val isExpanded = maxWidth >= 600.dp // Z Fold 8 unfolded inner screen vs folded cover screen
        val mapRoutesVisible = !state.showCallScreen && (if (isExpanded) expandedShowMapRoutes else compactTab == 2)

        LaunchedEffect(mapRoutesVisible) {
            viewModel.setMapRoutesVisible(mapRoutesVisible)
        }

        Scaffold(
            containerColor = CockpitColors.Bg,
            topBar = {
                CockpitHeader(
                    state = state,
                    isExpanded = isExpanded,
                    showingMapRoutes = expandedShowMapRoutes,
                    onToggleCall = {
                        if (state.showCallScreen) {
                            viewModel.closeCallScreen()
                        } else {
                            viewModel.dismissConfirmGoto()
                            viewModel.openCallScreen()
                        }
                    },
                    onToggleMapRoutes = {
                        if (state.showCallScreen) viewModel.closeCallScreen()
                        val next = !expandedShowMapRoutes
                        if (next) {
                            viewModel.stopDriveImmediate()
                            viewModel.dismissConfirmGoto()
                            compactTab = 2
                        } else if (compactTab == 2) {
                            compactTab = 1
                        }
                        expandedShowMapRoutes = next
                    },
                    onCycleFlashlight = viewModel::cycleFlashlight,
                    onToggleQuiet = viewModel::toggleQuiet,
                    onOpenSettings = viewModel::openServerDialog,
                    onEmergencyStop = viewModel::emergencyStop,
                )
            },
            bottomBar = {
                if (!isExpanded) {
                    NavigationBar(
                        containerColor = CockpitColors.HeaderBg,
                        tonalElevation = 0.dp,
                    ) {
                        compactTabs.forEachIndexed { idx, tab ->
                            NavigationBarItem(
                                selected = !state.showCallScreen && compactTab == idx,
                                onClick = {
                                    if (state.showCallScreen) viewModel.closeCallScreen()
                                    if (compactTab == 0 && idx != 0) viewModel.stopDriveImmediate()
                                    if (compactTab == 1 && idx != 1) viewModel.dismissConfirmGoto()
                                    compactTab = idx
                                    expandedShowMapRoutes = (idx == 2)
                                },
                                icon = { Icon(tab.icon, contentDescription = tab.label) },
                                label = { Text(tab.label, fontSize = 11.sp) },
                                colors = NavigationBarItemDefaults.colors(
                                    selectedIconColor = CockpitColors.Accent,
                                    selectedTextColor = CockpitColors.Accent,
                                    indicatorColor = CockpitColors.AccentContainer,
                                    unselectedIconColor = CockpitColors.Muted,
                                    unselectedTextColor = CockpitColors.Muted,
                                ),
                            )
                        }
                    }
                }
            },
        ) { innerPadding ->
            Box(
                modifier = Modifier
                    .fillMaxSize()
                    .padding(innerPadding),
            ) {
                Column(modifier = Modifier.fillMaxSize()) {
                    if (!state.serverReachable && state.serverUrl.isNotBlank()) {
                        ConnectionBanner(
                            serverUrl = state.serverUrl,
                            error = state.lastError,
                            onConfigure = viewModel::openServerDialog,
                        )
                    } else if (state.serverUrl.isBlank()) {
                        ConnectionBanner(
                            serverUrl = "Not configured",
                            error = "Tap Configure to enter your vector-brain URL",
                            onConfigure = viewModel::openServerDialog,
                        )
                    }

                    if (state.showCallScreen && state.capabilities.features.call) {
                        CallScreen(
                            callState = state.callState,
                            callAudioRoute = state.callAudioRoute,
                            incomingAudio = state.callIncomingAudio,
                            savedCallerName = state.callerName,
                            serverCallStatus = state.status.call,
                            robotConnected = state.status.robot.connected,
                            serverReachable = state.serverReachable,
                            onSaveCallerName = viewModel::saveCallerName,
                            onStartCall = viewModel::startCall,
                            onTalkChanged = viewModel::setCallTalking,
                            onToggleAudioRoute = viewModel::toggleCallAudioRoute,
                            onHangup = viewModel::hangupCall,
                            onMicPermissionDenied = viewModel::onCallMicPermissionDenied,
                            onClearMicPermissionError = viewModel::clearCallMicPermissionError,
                            onResetEnded = viewModel::resetCallEnded,
                            onCloseScreen = viewModel::closeCallScreen,
                            modifier = Modifier
                                .fillMaxSize()
                                .padding(horizontal = 12.dp, vertical = 10.dp),
                        )
                    } else if (isExpanded) {
                        if (expandedShowMapRoutes) {
                            MapRoutesPage(
                                state = state,
                                isExpanded = true,
                                viewModel = viewModel,
                                modifier = Modifier
                                    .fillMaxSize()
                                    .padding(10.dp),
                            )
                        } else {
                            ExpandedFoldCockpit(
                                state = state,
                                rightSubTab = expandedRightTab,
                                onSelectRightSubTab = { expandedRightTab = it },
                                viewModel = viewModel,
                                modifier = Modifier
                                    .fillMaxSize()
                                    .padding(10.dp),
                            )
                        }
                    } else if (compactTab == 2) {
                        MapRoutesPage(
                            state = state,
                            isExpanded = false,
                            viewModel = viewModel,
                            modifier = Modifier
                                .fillMaxSize()
                                .padding(horizontal = 10.dp, vertical = 8.dp),
                        )
                    } else {
                        CompactCoverCockpit(
                            state = state,
                            selectedTab = compactTab,
                            viewModel = viewModel,
                            modifier = Modifier
                                .fillMaxSize()
                                .padding(horizontal = 10.dp, vertical = 8.dp),
                        )
                    }
                }

                // Floating action feedback toast
                state.statusToast?.let { toast ->
                    Surface(
                        shape = RoundedCornerShape(999.dp),
                        color = CockpitColors.Panel,
                        border = BorderStroke(1.dp, CockpitColors.AccentBorder),
                        modifier = Modifier
                            .align(Alignment.BottomCenter)
                            .padding(bottom = 14.dp),
                    ) {
                        Text(
                            text = toast,
                            color = CockpitColors.Accent,
                            fontSize = 12.sp,
                            fontFamily = FontFamily.Monospace,
                            modifier = Modifier.padding(horizontal = 14.dp, vertical = 7.dp),
                        )
                    }
                }
            }
        }
    }

    if (state.showServerDialog) {
        ServerSettingsDialog(
            currentUrl = state.serverUrl,
            recentUrls = state.recentUrls,
            onProbe = viewModel::probeServerUrl,
            onSave = viewModel::saveServerUrl,
            onDismiss = viewModel::dismissServerDialog,
        )
    }
}

@Composable
private fun CockpitHeader(
    state: CockpitUiState,
    isExpanded: Boolean,
    showingMapRoutes: Boolean,
    onToggleCall: () -> Unit,
    onToggleMapRoutes: () -> Unit,
    onCycleFlashlight: () -> Unit,
    onToggleQuiet: () -> Unit,
    onOpenSettings: () -> Unit,
    onEmergencyStop: () -> Unit,
) {
    val haptics = LocalHapticFeedback.current
    val robotConnected = state.serverReachable && state.status.robot.connected
    val connLabel = when {
        !state.serverReachable -> "NO SERVER"
        robotConnected -> if (isExpanded && state.status.robot.esn.isNotBlank()) "ONLINE (${state.status.robot.esn})" else "ONLINE"
        else -> "OFFLINE"
    }

    Surface(
        color = CockpitColors.HeaderBg,
        border = BorderStroke(0.dp, Color.Transparent),
    ) {
        Column(modifier = Modifier.statusBarsPadding()) {
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .padding(horizontal = 10.dp, vertical = 8.dp),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                if (isExpanded) {
                    Text(
                        text = "VECTOR BRAIN",
                        color = CockpitColors.Text,
                        fontSize = 14.sp,
                        fontWeight = FontWeight.Bold,
                        letterSpacing = 0.8.sp,
                    )
                }
                StatusPill(
                    text = connLabel,
                    tone = if (robotConnected) PillTone.Ok else PillTone.Bad,
                )
                StatusPill(
                    text = state.status.mode,
                    tone = if (state.status.mode == "idle") PillTone.Neutral else PillTone.Ok,
                )
                val battDisplay = BatteryDisplayFormatter.format(
                    battery = state.status.battery,
                    fallbackVolts = state.status.telemetry.batteryVolts,
                )
                battDisplay.headerPillText?.let { pillText ->
                    val battTone = when (battDisplay.severity) {
                        BatterySeverity.Danger -> PillTone.Bad
                        BatterySeverity.Warn -> PillTone.Warn
                        BatterySeverity.Charging, BatterySeverity.Healthy -> PillTone.Ok
                        BatterySeverity.Muted -> PillTone.Neutral
                    }
                    if (isExpanded || battDisplay.hasWarning) {
                        StatusPill(
                            text = pillText,
                            tone = battTone,
                        )
                    }
                }

                Spacer(modifier = Modifier.weight(1f))

                val callSupported = state.capabilities.features.call
                val callLive = state.callState.isLiveSession || (state.status.call?.state in listOf("ringing", "active"))

                if (isExpanded) {
                    if (callSupported) {
                        CockpitActionButton(
                            text = if (state.callState.isLiveSession) "In Call" else "Call",
                            primary = callLive,
                            active = state.showCallScreen,
                            onClick = onToggleCall,
                        )
                    }
                    CockpitActionButton(
                        text = if (showingMapRoutes) "Cockpit" else "Map & Routes",
                        active = showingMapRoutes && !state.showCallScreen,
                        onClick = onToggleMapRoutes,
                    )
                    CockpitActionButton(
                        text = "Light: ${state.status.flashlightPolicy}",
                        active = state.status.flashlightPolicy != "off",
                        onClick = onCycleFlashlight,
                    )
                    CockpitActionButton(
                        text = if (state.status.quietEnabled) "Quiet: ON" else "Quiet",
                        active = state.status.quietEnabled,
                        onClick = onToggleQuiet,
                    )
                } else {
                    if (callSupported) {
                        IconButton(
                            onClick = onToggleCall,
                            modifier = Modifier.size(34.dp),
                        ) {
                            Icon(
                                imageVector = Icons.Rounded.Call,
                                contentDescription = "Call Vector",
                                tint = if (state.showCallScreen || callLive) CockpitColors.Accent else CockpitColors.Text,
                                modifier = Modifier.size(20.dp),
                            )
                        }
                    }
                    IconButton(
                        onClick = onCycleFlashlight,
                        modifier = Modifier.size(34.dp),
                    ) {
                        Icon(
                            imageVector = Icons.Rounded.FlashlightOn,
                            contentDescription = "Cycle Flashlight",
                            tint = if (state.status.flashlightPolicy != "off") CockpitColors.Accent else CockpitColors.Muted,
                            modifier = Modifier.size(20.dp),
                        )
                    }
                }

                IconButton(
                    onClick = onOpenSettings,
                    modifier = Modifier.size(34.dp),
                ) {
                    Icon(
                        imageVector = Icons.Rounded.Settings,
                        contentDescription = "Server Settings",
                        tint = CockpitColors.Muted,
                        modifier = Modifier.size(20.dp),
                    )
                }

                CockpitActionButton(
                    text = "E-STOP",
                    danger = true,
                    onClick = {
                        haptics.performHapticFeedback(HapticFeedbackType.LongPress)
                        onEmergencyStop()
                    },
                )
            }
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .height(1.dp)
                    .background(CockpitColors.Border),
            )
        }
    }
}

@Composable
private fun ConnectionBanner(
    serverUrl: String,
    error: String?,
    onConfigure: () -> Unit,
) {
    Surface(
        color = CockpitColors.WarnContainer,
        border = BorderStroke(1.dp, Color(0xFF6B4B10)),
        modifier = Modifier
            .fillMaxWidth()
            .padding(horizontal = 10.dp, vertical = 6.dp),
        shape = RoundedCornerShape(8.dp),
    ) {
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .padding(horizontal = 10.dp, vertical = 7.dp),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.SpaceBetween,
        ) {
            Column(modifier = Modifier.weight(1f)) {
                Text(
                    text = "Connecting to $serverUrl",
                    color = CockpitColors.Warn,
                    fontSize = 12.sp,
                    fontWeight = FontWeight.SemiBold,
                )
                if (!error.isNullOrBlank()) {
                    Text(
                        text = error,
                        color = CockpitColors.Muted,
                        fontSize = 11.sp,
                        fontFamily = FontFamily.Monospace,
                        maxLines = 1,
                    )
                }
            }
            Spacer(modifier = Modifier.width(8.dp))
            CockpitActionButton(text = "Configure", onClick = onConfigure)
        }
    }
}

/**
 * Unfolded Galaxy Z Fold 8 Dual-Pane Tactical Cockpit:
 * Left pane: Live Camera + Analog Touch Drive Deck + Emotions & Chirps
 * Right pane: Interactive 2D World Model Map + Sub-tabbed Controls / Telemetry / Logs
 */
@Composable
private fun ExpandedFoldCockpit(
    state: CockpitUiState,
    rightSubTab: Int,
    onSelectRightSubTab: (Int) -> Unit,
    viewModel: CockpitViewModel,
    modifier: Modifier = Modifier,
) {
    Row(
        modifier = modifier,
        horizontalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        // Left Pane: Camera + Drive + Emotions
        Column(
            modifier = Modifier
                .weight(1.05f)
                .fillMaxHeight()
                .verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(10.dp),
        ) {
            CameraCard(
                frame = state.cameraFrame,
                vision = state.status.vision,
                connected = state.serverReachable && state.status.robot.connected,
            )
            DriveDeckCard(
                driveLeft = state.driveLeft,
                driveRight = state.driveRight,
                drivingActive = state.drivingActive,
                driveSpeedMode = state.driveSpeedMode,
                onSelectDriveSpeedMode = viewModel::setDriveSpeedMode,
                onJoystickChange = viewModel::setJoystickDrive,
                onAuxHold = viewModel::setAuxDrive,
                onStop = { viewModel.stopDriveImmediate(emergency = false) },
                onEmergencyStop = viewModel::emergencyStop,
                joystickSize = 156.dp,
            )
            EmotionsCard(
                capabilities = state.capabilities,
                onEmote = viewModel::emote,
            )
        }

        // Right Pane: 2D Map + Sub-tabbed Controls / Telemetry / Logs
        Column(
            modifier = Modifier
                .weight(1f)
                .fillMaxHeight()
                .verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(10.dp),
        ) {
            WorldMapCard(
                map = state.map,
                mapBitmap = state.mapBitmap,
                lastGotoTargetMm = state.lastGotoTargetMm,
                pendingGotoTarget = state.pendingGotoTarget,
                gotoBlockedReason = MapRoutesLogic.computeLegacyGotoBlockedReason(
                    serverReachable = state.serverReachable,
                    status = state.status,
                ),
                onRequestGoto = viewModel::requestConfirmGoto,
                onConfirmGoto = viewModel::confirmPendingGoto,
                onDismissGoto = viewModel::dismissConfirmGoto,
                onAddKeepout = viewModel::addKeepoutLine,
                onClearKeepouts = viewModel::clearKeepouts,
                onClearHazards = viewModel::clearHazards,
                onResetMap = viewModel::resetMap,
            )

            // Segmented Switcher for Controls / Telemetry / Logs
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                val labels = listOf("Controls & Voice", "Telemetry & Cliffs", "Log (${state.logs.size})")
                labels.forEachIndexed { idx, label ->
                    CockpitActionButton(
                        text = label,
                        active = rightSubTab == idx,
                        onClick = { onSelectRightSubTab(idx) },
                        modifier = Modifier.weight(1f),
                    )
                }
            }

            when (rightSubTab) {
                0 -> AutonomyAndVoiceCard(
                    currentMode = state.status.mode,
                    capabilities = state.capabilities,
                    schedule = state.status.schedule,
                    dockStats = state.status.dockStats,
                    mappingStorageIssue = state.status.mappingStorageIssue,
                    rechargeDisplay = ScheduleLogic.formatRechargeStatus(state.status),
                    askingInFlight = state.askingInFlight,
                    lastReply = state.lastReply,
                    onSetMode = viewModel::setMode,
                    onToggleSchedule = viewModel::toggleSchedule,
                    onSaveSchedule = viewModel::saveSchedule,
                    onAsk = viewModel::askVector,
                    onSay = viewModel::sayVector,
                )
                1 -> TelemetryCard(
                    status = state.status,
                    capabilities = state.capabilities,
                    onCalibrateCliffs = viewModel::calibrateCliffs,
                    onSelectFlashlight = viewModel::setFlashlightPolicy,
                    onToggleQuiet = viewModel::toggleQuiet,
                )
                else -> LogStreamCard(
                    logs = state.logs,
                    wsConnected = state.wsConnected,
                    listHeight = 220.dp,
                )
            }
        }
    }
}

/**
 * Folded Z Fold 8 Cover Screen (or standard phone) 4-Tab Layout.
 */
@Composable
private fun CompactCoverCockpit(
    state: CockpitUiState,
    selectedTab: Int,
    viewModel: CockpitViewModel,
    modifier: Modifier = Modifier,
) {
    Column(
        modifier = modifier.verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        when (selectedTab) {
            0 -> { // Drive
                CameraCard(
                    frame = state.cameraFrame,
                    vision = state.status.vision,
                    connected = state.serverReachable && state.status.robot.connected,
                )
                DriveDeckCard(
                    driveLeft = state.driveLeft,
                    driveRight = state.driveRight,
                    drivingActive = state.drivingActive,
                    driveSpeedMode = state.driveSpeedMode,
                    onSelectDriveSpeedMode = viewModel::setDriveSpeedMode,
                    onJoystickChange = viewModel::setJoystickDrive,
                    onAuxHold = viewModel::setAuxDrive,
                    onStop = { viewModel.stopDriveImmediate(emergency = false) },
                    onEmergencyStop = viewModel::emergencyStop,
                    joystickSize = 142.dp,
                )
                EmotionsCard(
                    capabilities = state.capabilities,
                    onEmote = viewModel::emote,
                )
            }
            1 -> { // Map
                WorldMapCard(
                    map = state.map,
                    mapBitmap = state.mapBitmap,
                    lastGotoTargetMm = state.lastGotoTargetMm,
                    pendingGotoTarget = state.pendingGotoTarget,
                    gotoBlockedReason = MapRoutesLogic.computeLegacyGotoBlockedReason(
                        serverReachable = state.serverReachable,
                        status = state.status,
                    ),
                    onRequestGoto = viewModel::requestConfirmGoto,
                    onConfirmGoto = viewModel::confirmPendingGoto,
                    onDismissGoto = viewModel::dismissConfirmGoto,
                    onAddKeepout = viewModel::addKeepoutLine,
                    onClearKeepouts = viewModel::clearKeepouts,
                    onClearHazards = viewModel::clearHazards,
                    onResetMap = viewModel::resetMap,
                )
                AutonomyAndVoiceCard(
                    currentMode = state.status.mode,
                    capabilities = state.capabilities,
                    schedule = state.status.schedule,
                    dockStats = state.status.dockStats,
                    mappingStorageIssue = state.status.mappingStorageIssue,
                    rechargeDisplay = ScheduleLogic.formatRechargeStatus(state.status),
                    askingInFlight = state.askingInFlight,
                    lastReply = state.lastReply,
                    onSetMode = viewModel::setMode,
                    onToggleSchedule = viewModel::toggleSchedule,
                    onSaveSchedule = viewModel::saveSchedule,
                    onAsk = viewModel::askVector,
                    onSay = viewModel::sayVector,
                )
            }
            3 -> { // Voice & Log
                AutonomyAndVoiceCard(
                    currentMode = state.status.mode,
                    capabilities = state.capabilities,
                    schedule = state.status.schedule,
                    dockStats = state.status.dockStats,
                    mappingStorageIssue = state.status.mappingStorageIssue,
                    rechargeDisplay = ScheduleLogic.formatRechargeStatus(state.status),
                    askingInFlight = state.askingInFlight,
                    lastReply = state.lastReply,
                    onSetMode = viewModel::setMode,
                    onToggleSchedule = viewModel::toggleSchedule,
                    onSaveSchedule = viewModel::saveSchedule,
                    onAsk = viewModel::askVector,
                    onSay = viewModel::sayVector,
                )
                LogStreamCard(
                    logs = state.logs,
                    wsConnected = state.wsConnected,
                    listHeight = 320.dp,
                )
            }
            else -> { // Sensors (tab 4)
                TelemetryCard(
                    status = state.status,
                    capabilities = state.capabilities,
                    onCalibrateCliffs = viewModel::calibrateCliffs,
                    onSelectFlashlight = viewModel::setFlashlightPolicy,
                    onToggleQuiet = viewModel::toggleQuiet,
                )
            }
        }
    }
}
