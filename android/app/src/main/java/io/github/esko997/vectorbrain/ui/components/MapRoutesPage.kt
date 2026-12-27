package io.github.esko997.vectorbrain.ui.components

import android.content.Intent
import android.net.Uri
import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.gestures.detectTransformGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Checkbox
import androidx.compose.material3.CheckboxDefaults
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.OutlinedTextFieldDefaults
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.FilterQuality
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.PathEffect
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.drawscope.rotate
import androidx.compose.ui.graphics.nativeCanvas
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.IntOffset
import androidx.compose.ui.unit.IntSize
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.esko997.vectorbrain.data.DriveMath
import io.github.esko997.vectorbrain.data.MapRoutesLogic
import io.github.esko997.vectorbrain.data.ProjectedRangePoint
import io.github.esko997.vectorbrain.data.RouteDraftState
import io.github.esko997.vectorbrain.data.SurveyLogic
import io.github.esko997.vectorbrain.data.TripReturnState
import io.github.esko997.vectorbrain.protocol.ActiveRouteStatus
import io.github.esko997.vectorbrain.protocol.JournalResponse
import io.github.esko997.vectorbrain.protocol.MapSummary
import io.github.esko997.vectorbrain.protocol.SavedRoute
import io.github.esko997.vectorbrain.protocol.StatusResponse
import io.github.esko997.vectorbrain.protocol.SurveyResponse
import io.github.esko997.vectorbrain.protocol.WalkthroughLandmark
import io.github.esko997.vectorbrain.ui.CockpitUiState
import io.github.esko997.vectorbrain.ui.CockpitViewModel
import io.github.esko997.vectorbrain.ui.theme.CockpitColors
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.math.hypot

@Composable
fun MapRoutesPage(
    state: CockpitUiState,
    isExpanded: Boolean,
    viewModel: CockpitViewModel,
    modifier: Modifier = Modifier,
) {
    var showTravelHeat by rememberSaveable { mutableStateOf(true) }
    var showStuckHeat by rememberSaveable { mutableStateOf(true) }
    var showTrail by rememberSaveable { mutableStateOf(true) }
    var showMappedLandmarks by rememberSaveable { mutableStateOf(true) }
    var rightTab by rememberSaveable { mutableIntStateOf(0) } // 0=Routes, 1=Landmarks, 2=Activity, 3=Survey

    LaunchedEffect(rightTab) {
        viewModel.setSurveyTabVisible(rightTab == 3)
    }

    val journal = state.journal
    val epochMismatch = MapRoutesLogic.isMapJournalEpochMismatch(state.map, journal)
    val rangeSurveySupported = state.capabilities.features.rangeSurvey && !state.surveyUnsupported
    val matchingSurvey = if (!epochMismatch && SurveyLogic.isSurveyMatchingJournal(state.survey, journal, state.journalWindow)) {
        state.survey
    } else {
        null
    }
    val surveyTrips = matchingSurvey?.survey?.trips.orEmpty()
    val visibleSurveyTrips = remember(surveyTrips, state.surveyOnlyMeasuredTrips) {
        SurveyLogic.filterTrips(surveyTrips, onlyMeasuredTrips = state.surveyOnlyMeasuredTrips)
    }
    val allProjectedRangePoints = remember(surveyTrips, state.surveyForwardOffsetMm) {
        SurveyLogic.projectEndpoints(
            trips = surveyTrips,
            forwardOffsetMm = state.surveyForwardOffsetMm,
            onlyRepeated = false,
        )
    }
    val visibleProjectedRangePoints = remember(
        allProjectedRangePoints,
        surveyTrips,
        state.surveyOnlyRepeated,
        state.surveyOnlyMeasuredTrips,
        state.selectedSurveyTripId,
    ) {
        SurveyLogic.filterProjectedPoints(
            allWindowPoints = allProjectedRangePoints,
            trips = surveyTrips,
            onlyRepeated = state.surveyOnlyRepeated,
            onlyMeasuredTrips = state.surveyOnlyMeasuredTrips,
            selectedTripId = state.selectedSurveyTripId,
        )
    }
    val surveyInspectMode = rightTab == 3
    val blockedReason = MapRoutesLogic.computeBlockedReason(
        serverReachable = state.serverReachable,
        status = state.status,
        journal = journal,
        map = state.map,
        journalRefreshFailed = state.journalRefreshFailed,
    )
    val mapRoutesSupported = state.capabilities.features.mapRoutes && !state.journalUnsupported
    val effectiveActive = journal?.active ?: state.lastKnownActiveRoute
    val storageError = journal?.storageError?.trim()?.takeIf { it.isNotEmpty() }
    val liveBlocked = journal?.live?.blocked?.trim()?.takeIf { it.isNotEmpty() }
    val quietHoursActive = MapRoutesLogic.isQuietHoursActive(state.status, journal) ||
        (liveBlocked != null && liveBlocked.lowercase(Locale.US).contains("quiet"))

    Column(
        modifier = modifier,
        verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        // Older server graceful notice
        if (!mapRoutesSupported) {
            NoticeBanner(
                title = "Stored 2D map only (older server)",
                detail = "This vector-brain server does not advertise features.map_routes yet. Pan/zoom map inspection still works; upgrade server for heatmaps, landmarks, and saved routes.",
                tone = PillTone.Neutral,
            )
        }

        // Server journal storage_error banner (blocks Start; saves & STOP stay available)
        if (storageError != null) {
            NoticeBanner(
                title = "Journal storage error",
                detail = "$storageError — Route start is blocked; saving and STOP remain available.",
                tone = PillTone.Bad,
            )
        }

        // Quiet-hours blocker banner (clear, explicit explanation; saves & STOP stay available)
        if (quietHoursActive) {
            NoticeBanner(
                title = "Quiet hours are active",
                detail = "Route start is blocked during quiet hours; turn off Quiet or wait until quiet hours end. Saving and STOP remain available.",
                tone = PillTone.Warn,
            )
        }

        // Server live.blocked banner (when not already shown by the quiet-hours banner)
        if (liveBlocked != null && !liveBlocked.lowercase(Locale.US).contains("quiet")) {
            NoticeBanner(
                title = "Robot start blocked: $liveBlocked",
                detail = "Route start is blocked until cleared; saving and STOP remain available.",
                tone = PillTone.Warn,
            )
        }

        // Map vs Journal epoch mismatch banner (prevents joining mismatched grid & journal)
        if (epochMismatch) {
            NoticeBanner(
                title = "Map/journal epoch mismatch (map #${state.map?.epoch} vs journal #${journal?.epoch})",
                detail = "Journal overlays are paused until map and journal epochs match.",
                tone = PillTone.Warn,
                actionText = "Sync",
                onAction = viewModel::refreshJournalNow,
            )
        }

        // Link / battery / safety blocked warning banner (when not already shown above)
        if (blockedReason != null && storageError == null && !quietHoursActive && liveBlocked == null && !epochMismatch) {
            NoticeBanner(
                title = blockedReason,
                detail = "Route start is disabled until clear; saving and STOP remain available.",
                tone = PillTone.Warn,
            )
        }

        // Mutation / API error banner
        state.journalError?.let { err ->
            NoticeBanner(
                title = "Map & Routes error",
                detail = err,
                tone = PillTone.Bad,
                actionText = "Dismiss",
                onAction = viewModel::dismissJournalError,
            )
        }

        // Always offer STOP for active route, uncertain start, or any journal refresh failure
        if (effectiveActive != null) {
            ActiveRouteBanner(
                active = effectiveActive,
                refreshFailed = state.journalRefreshFailed,
                stopInFlight = state.stopInFlight,
                onStop = viewModel::stopActiveRoute,
            )
        } else if (state.routeStartUncertain) {
            NoticeBanner(
                title = "Route start unconfirmed",
                detail = "Check Vector physically. Use STOP ROUTE to halt or retry.",
                tone = PillTone.Warn,
                actionText = "STOP ROUTE",
                actionDanger = true,
                actionEnabled = !state.stopInFlight,
                onAction = viewModel::stopActiveRoute,
            )
        } else if (state.journalRefreshFailed) {
            NoticeBanner(
                title = "Journal refresh failed — Run disabled until fresh update",
                detail = "STOP ROUTE remains available if Vector is currently moving.",
                tone = PillTone.Warn,
                actionText = "STOP ROUTE",
                actionDanger = true,
                actionEnabled = !state.stopInFlight,
                onAction = viewModel::stopActiveRoute,
            )
        }

        if (isExpanded) {
            // Unfolded Z Fold 8 Dual-Pane Map & Routes Studio
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .weight(1f),
                horizontalArrangement = Arrangement.spacedBy(10.dp),
            ) {
                Column(
                    modifier = Modifier
                        .weight(1.15f)
                        .fillMaxHeight()
                        .verticalScroll(rememberScrollState()),
                    verticalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    StoredMapRoutesCanvasCard(
                        serverUrl = state.serverUrl,
                        map = state.map,
                        mapBitmap = state.mapBitmap,
                        journal = journal,
                        epochMismatch = epochMismatch,
                        routeDraft = state.routeDraft,
                        pinningLandmarkId = state.pinningLandmarkId,
                        mapRoutesSupported = mapRoutesSupported,
                        rangeSurveySupported = rangeSurveySupported,
                        surveyInspectMode = surveyInspectMode,
                        showSurveyRanges = state.showSurveyRanges || surveyInspectMode,
                        projectedRangePoints = visibleProjectedRangePoints,
                        selectedSurveyPointId = state.selectedSurveyPointId,
                        journalWindow = state.journalWindow,
                        showTravelHeat = showTravelHeat,
                        showStuckHeat = showStuckHeat,
                        showTrail = showTrail,
                        showMappedLandmarks = showMappedLandmarks,
                        onToggleTravel = { showTravelHeat = !showTravelHeat },
                        onToggleStuck = { showStuckHeat = !showStuckHeat },
                        onToggleTrail = { showTrail = !showTrail },
                        onToggleLandmarks = { showMappedLandmarks = !showMappedLandmarks },
                        onToggleRanges = { viewModel.setShowSurveyRanges(!state.showSurveyRanges) },
                        onSelectRangePoint = viewModel::selectSurveyPoint,
                        onSelectWindow = viewModel::setJournalWindow,
                        onTapWorld = { xMm, yMm ->
                            if (state.pinningLandmarkId != null) {
                                viewModel.pinLandmarkAt(xMm, yMm)
                            } else if (mapRoutesSupported) {
                                viewModel.addRoutePoint(xMm, yMm)
                            }
                        },
                        onUndoPoint = viewModel::undoRoutePoint,
                        onClearPoints = viewModel::clearRouteDraft,
                        onCancelPin = viewModel::cancelPinLandmark,
                    )
                }

                Column(
                    modifier = Modifier
                        .weight(1f)
                        .fillMaxHeight()
                        .verticalScroll(rememberScrollState()),
                    verticalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    MapRoutesSubTabs(
                        selected = rightTab,
                        routesCount = journal?.routes?.size ?: 0,
                        landmarksCount = journal?.landmarks?.size ?: 0,
                        eventsCount = journal?.events?.size ?: 0,
                        surveyTripsCount = surveyTrips.size,
                        showSurveyTab = rangeSurveySupported || rightTab == 3,
                        onSelect = { rightTab = it },
                    )
                    when (rightTab) {
                        0 -> RoutesEditorAndListCard(
                            draft = state.routeDraft,
                            savedRoutes = journal?.routes.orEmpty(),
                            activeRoute = effectiveActive,
                            routeStartUncertain = state.routeStartUncertain,
                            journal = journal,
                            map = state.map,
                            journalRefreshFailed = state.journalRefreshFailed,
                            mapRoutesSupported = mapRoutesSupported,
                            inFlight = state.routeMutationInFlight,
                            stopInFlight = state.stopInFlight,
                            serverReachable = state.serverReachable,
                            status = state.status,
                            onNameChange = viewModel::setRouteName,
                            onReturnHomeChange = viewModel::setRouteReturnHome,
                            onUndo = viewModel::undoRoutePoint,
                            onClear = viewModel::clearRouteDraft,
                            onMovePointUp = viewModel::moveRoutePointUp,
                            onMovePointDown = viewModel::moveRoutePointDown,
                            onRemovePointAt = viewModel::removeRoutePointAt,
                            onPreview = viewModel::previewRouteDraft,
                            onSave = viewModel::saveRouteDraft,
                            onLoadRoute = viewModel::loadSavedRoute,
                            onRequestRunRoute = viewModel::requestConfirmStartRoute,
                            onRequestDeleteRoute = viewModel::requestConfirmDeleteRoute,
                            onStopRoute = viewModel::stopActiveRoute,
                        )
                        1 -> WalkthroughLandmarksCard(
                            landmarks = journal?.landmarks.orEmpty(),
                            pinningLandmarkId = state.pinningLandmarkId,
                            mapRoutesSupported = mapRoutesSupported,
                            inFlight = state.routeMutationInFlight,
                            onStartPin = viewModel::startPinLandmark,
                            onCancelPin = viewModel::cancelPinLandmark,
                            onUnpin = viewModel::unpinLandmark,
                        )
                        2 -> ActivityDiagnosticsCard(
                            journal = journal,
                            state = state,
                            blockedReason = blockedReason,
                            onRefresh = viewModel::refreshJournalNow,
                        )
                        else -> RangeSurveyCard(
                            survey = matchingSurvey,
                            visibleTrips = visibleSurveyTrips,
                            rangeSurveySupported = rangeSurveySupported,
                            loading = state.surveyLoading,
                            error = state.surveyError,
                            showOnMap = state.showSurveyRanges,
                            onlyRepeated = state.surveyOnlyRepeated,
                            onlyMeasuredTrips = state.surveyOnlyMeasuredTrips,
                            forwardOffsetMm = state.surveyForwardOffsetMm,
                            allPointsCount = allProjectedRangePoints.size,
                            visiblePoints = visibleProjectedRangePoints,
                            selectedPointId = state.selectedSurveyPointId,
                            selectedTripId = state.selectedSurveyTripId,
                            onToggleShowOnMap = { viewModel.setShowSurveyRanges(!state.showSurveyRanges) },
                            onRefresh = viewModel::refreshSurveyNow,
                            onToggleOnlyRepeated = viewModel::setSurveyOnlyRepeated,
                            onToggleOnlyMeasuredTrips = viewModel::setSurveyOnlyMeasuredTrips,
                            onAdjustOffset = viewModel::adjustSurveyForwardOffset,
                            onResetOffset = viewModel::resetSurveyForwardOffset,
                            onStepPoint = { delta -> viewModel.stepSurveyPoint(delta, visibleProjectedRangePoints) },
                            onSelectTrip = viewModel::selectSurveyTrip,
                        )
                    }
                }
            }
        } else {
            // Folded Cover Screen single-column layout
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .weight(1f)
                    .verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(10.dp),
            ) {
                StoredMapRoutesCanvasCard(
                    serverUrl = state.serverUrl,
                    map = state.map,
                    mapBitmap = state.mapBitmap,
                    journal = journal,
                    epochMismatch = epochMismatch,
                    routeDraft = state.routeDraft,
                    pinningLandmarkId = state.pinningLandmarkId,
                    mapRoutesSupported = mapRoutesSupported,
                    rangeSurveySupported = rangeSurveySupported,
                    surveyInspectMode = surveyInspectMode,
                    showSurveyRanges = state.showSurveyRanges || surveyInspectMode,
                    projectedRangePoints = visibleProjectedRangePoints,
                    selectedSurveyPointId = state.selectedSurveyPointId,
                    journalWindow = state.journalWindow,
                    showTravelHeat = showTravelHeat,
                    showStuckHeat = showStuckHeat,
                    showTrail = showTrail,
                    showMappedLandmarks = showMappedLandmarks,
                    onToggleTravel = { showTravelHeat = !showTravelHeat },
                    onToggleStuck = { showStuckHeat = !showStuckHeat },
                    onToggleTrail = { showTrail = !showTrail },
                    onToggleLandmarks = { showMappedLandmarks = !showMappedLandmarks },
                    onToggleRanges = { viewModel.setShowSurveyRanges(!state.showSurveyRanges) },
                    onSelectRangePoint = viewModel::selectSurveyPoint,
                    onSelectWindow = viewModel::setJournalWindow,
                    onTapWorld = { xMm, yMm ->
                        if (state.pinningLandmarkId != null) {
                            viewModel.pinLandmarkAt(xMm, yMm)
                        } else if (mapRoutesSupported) {
                            viewModel.addRoutePoint(xMm, yMm)
                        }
                    },
                    onUndoPoint = viewModel::undoRoutePoint,
                    onClearPoints = viewModel::clearRouteDraft,
                    onCancelPin = viewModel::cancelPinLandmark,
                )

                MapRoutesSubTabs(
                    selected = rightTab,
                    routesCount = journal?.routes?.size ?: 0,
                    landmarksCount = journal?.landmarks?.size ?: 0,
                    eventsCount = journal?.events?.size ?: 0,
                    surveyTripsCount = surveyTrips.size,
                    showSurveyTab = rangeSurveySupported || rightTab == 3,
                    onSelect = { rightTab = it },
                )

                when (rightTab) {
                    0 -> RoutesEditorAndListCard(
                        draft = state.routeDraft,
                        savedRoutes = journal?.routes.orEmpty(),
                        activeRoute = effectiveActive,
                        routeStartUncertain = state.routeStartUncertain,
                        journal = journal,
                        map = state.map,
                        journalRefreshFailed = state.journalRefreshFailed,
                        mapRoutesSupported = mapRoutesSupported,
                        inFlight = state.routeMutationInFlight,
                        stopInFlight = state.stopInFlight,
                        serverReachable = state.serverReachable,
                        status = state.status,
                        onNameChange = viewModel::setRouteName,
                        onReturnHomeChange = viewModel::setRouteReturnHome,
                        onUndo = viewModel::undoRoutePoint,
                        onClear = viewModel::clearRouteDraft,
                        onMovePointUp = viewModel::moveRoutePointUp,
                        onMovePointDown = viewModel::moveRoutePointDown,
                        onRemovePointAt = viewModel::removeRoutePointAt,
                        onPreview = viewModel::previewRouteDraft,
                        onSave = viewModel::saveRouteDraft,
                        onLoadRoute = viewModel::loadSavedRoute,
                        onRequestRunRoute = viewModel::requestConfirmStartRoute,
                        onRequestDeleteRoute = viewModel::requestConfirmDeleteRoute,
                        onStopRoute = viewModel::stopActiveRoute,
                    )
                    1 -> WalkthroughLandmarksCard(
                        landmarks = journal?.landmarks.orEmpty(),
                        pinningLandmarkId = state.pinningLandmarkId,
                        mapRoutesSupported = mapRoutesSupported,
                        inFlight = state.routeMutationInFlight,
                        onStartPin = viewModel::startPinLandmark,
                        onCancelPin = viewModel::cancelPinLandmark,
                        onUnpin = viewModel::unpinLandmark,
                    )
                    2 -> ActivityDiagnosticsCard(
                        journal = journal,
                        state = state,
                        blockedReason = blockedReason,
                        onRefresh = viewModel::refreshJournalNow,
                    )
                    else -> RangeSurveyCard(
                        survey = matchingSurvey,
                        visibleTrips = visibleSurveyTrips,
                        rangeSurveySupported = rangeSurveySupported,
                        loading = state.surveyLoading,
                        error = state.surveyError,
                        showOnMap = state.showSurveyRanges,
                        onlyRepeated = state.surveyOnlyRepeated,
                        onlyMeasuredTrips = state.surveyOnlyMeasuredTrips,
                        forwardOffsetMm = state.surveyForwardOffsetMm,
                        allPointsCount = allProjectedRangePoints.size,
                        visiblePoints = visibleProjectedRangePoints,
                        selectedPointId = state.selectedSurveyPointId,
                        selectedTripId = state.selectedSurveyTripId,
                        onToggleShowOnMap = { viewModel.setShowSurveyRanges(!state.showSurveyRanges) },
                        onRefresh = viewModel::refreshSurveyNow,
                        onToggleOnlyRepeated = viewModel::setSurveyOnlyRepeated,
                        onToggleOnlyMeasuredTrips = viewModel::setSurveyOnlyMeasuredTrips,
                        onAdjustOffset = viewModel::adjustSurveyForwardOffset,
                        onResetOffset = viewModel::resetSurveyForwardOffset,
                        onStepPoint = { delta -> viewModel.stepSurveyPoint(delta, visibleProjectedRangePoints) },
                        onSelectTrip = viewModel::selectSurveyTrip,
                    )
                }
            }
        }
    }

    // Explicit confirmation dialog before starting any SAVED route (disabled on refresh failure & auto-clears on epoch/URL/revision change!)
    if (!state.journalRefreshFailed) {
        state.pendingConfirmStartRoute?.let { route ->
            val previewLen = if (state.routeDraft.hasVisiblePreviewFor(route)) {
                state.routeDraft.previewLengthMm
            } else {
                null
            }
            val summaryLines = MapRoutesLogic.confirmStartSummaryLines(route, previewLen)
            AlertDialog(
                onDismissRequest = viewModel::dismissConfirmStartRoute,
                containerColor = CockpitColors.Panel,
                title = {
                    Text(
                        text = "Confirm Route Start",
                        color = CockpitColors.Text,
                        fontWeight = FontWeight.SemiBold,
                    )
                },
                text = {
                    Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                        summaryLines.forEachIndexed { idx, line ->
                            Text(
                                text = line,
                                color = when {
                                    idx == 0 -> CockpitColors.Text
                                    line.startsWith("Previewed path") -> CockpitColors.Accent
                                    idx == summaryLines.lastIndex -> CockpitColors.Warn
                                    else -> CockpitColors.Muted
                                },
                                fontSize = if (idx == 0) 13.sp else 12.sp,
                                fontWeight = if (idx == 0 || idx == summaryLines.lastIndex) FontWeight.Medium else FontWeight.Normal,
                                fontFamily = if (idx == 1 || line.startsWith("Previewed path")) FontFamily.Monospace else FontFamily.Default,
                            )
                        }
                    }
                },
                confirmButton = {
                    CockpitActionButton(
                        text = "Confirm & Run",
                        primary = true,
                        enabled = !state.journalRefreshFailed && !state.routeMutationInFlight,
                        onClick = viewModel::confirmStartPendingRoute,
                    )
                },
                dismissButton = {
                    TextButton(onClick = viewModel::dismissConfirmStartRoute) {
                        Text("Cancel", color = CockpitColors.Muted)
                    }
                },
            )
        }
    }

    state.pendingDeleteRoute?.let { route ->
        AlertDialog(
            onDismissRequest = viewModel::dismissConfirmDeleteRoute,
            containerColor = CockpitColors.Panel,
            title = {
                Text(
                    text = "Delete Saved Route",
                    color = CockpitColors.Text,
                    fontWeight = FontWeight.SemiBold,
                )
            },
            text = {
                Text(
                    text = "Delete saved route \"${route.name}\" (#${route.id} · rev ${route.revision})?",
                    color = CockpitColors.Muted,
                    fontSize = 12.sp,
                )
            },
            confirmButton = {
                CockpitActionButton(
                    text = "Delete",
                    danger = true,
                    onClick = viewModel::confirmDeletePendingRoute,
                )
            },
            dismissButton = {
                TextButton(onClick = viewModel::dismissConfirmDeleteRoute) {
                    Text("Cancel", color = CockpitColors.Muted)
                }
            },
        )
    }
}

@Composable
private fun NoticeBanner(
    title: String,
    detail: String,
    tone: PillTone,
    actionText: String? = null,
    actionDanger: Boolean = false,
    actionEnabled: Boolean = true,
    onAction: (() -> Unit)? = null,
) {
    val bg = when (tone) {
        PillTone.Bad -> CockpitColors.DangerContainer
        PillTone.Warn -> CockpitColors.WarnContainer
        PillTone.Ok -> CockpitColors.AccentContainer
        PillTone.Neutral -> CockpitColors.Panel
    }
    val border = when (tone) {
        PillTone.Bad -> CockpitColors.DangerBorder
        PillTone.Warn -> Color(0xFF6B4B10)
        PillTone.Ok -> CockpitColors.AccentBorder
        PillTone.Neutral -> CockpitColors.Border
    }
    val titleColor = when (tone) {
        PillTone.Bad -> Color(0xFFFFD0D6)
        PillTone.Warn -> CockpitColors.Warn
        PillTone.Ok -> CockpitColors.Accent
        PillTone.Neutral -> CockpitColors.Text
    }
    Surface(
        shape = RoundedCornerShape(8.dp),
        color = bg,
        border = BorderStroke(1.dp, border),
        modifier = Modifier.fillMaxWidth(),
    ) {
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .padding(horizontal = 10.dp, vertical = 7.dp),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.SpaceBetween,
        ) {
            Column(modifier = Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(2.dp)) {
                Text(text = title, color = titleColor, fontSize = 12.sp, fontWeight = FontWeight.SemiBold)
                Text(text = detail, color = CockpitColors.Muted, fontSize = 11.sp)
            }
            if (actionText != null && onAction != null) {
                Spacer(modifier = Modifier.width(8.dp))
                CockpitActionButton(
                    text = actionText,
                    danger = actionDanger,
                    enabled = actionEnabled,
                    onClick = onAction,
                )
            }
        }
    }
}

@Composable
private fun ActiveRouteBanner(
    active: ActiveRouteStatus,
    refreshFailed: Boolean,
    stopInFlight: Boolean,
    onStop: () -> Unit,
) {
    Surface(
        shape = RoundedCornerShape(8.dp),
        color = CockpitColors.AccentContainer,
        border = BorderStroke(1.dp, if (refreshFailed) CockpitColors.Warn else CockpitColors.AccentBorder),
        modifier = Modifier.fillMaxWidth(),
    ) {
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .padding(horizontal = 10.dp, vertical = 8.dp),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.SpaceBetween,
        ) {
            Column(modifier = Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(2.dp)) {
                Text(
                    text = "RUNNING ROUTE: ${active.name} (#${active.id})",
                    color = CockpitColors.Accent,
                    fontSize = 12.sp,
                    fontWeight = FontWeight.Bold,
                    fontFamily = FontFamily.Monospace,
                )
                val step = if (active.total > 0) "${(active.index + 1).coerceAtMost(active.total)}/${active.total}" else "--"
                val staleSuffix = if (refreshFailed) " · journal refresh failed" else ""
                Text(
                    text = "Step $step · phase: ${active.phase.ifBlank { "active" }}$staleSuffix",
                    color = if (refreshFailed) CockpitColors.Warn else CockpitColors.Text,
                    fontSize = 11.sp,
                    fontFamily = FontFamily.Monospace,
                )
            }
            Spacer(modifier = Modifier.width(8.dp))
            CockpitActionButton(
                text = "STOP ROUTE",
                danger = true,
                enabled = !stopInFlight,
                onClick = onStop,
            )
        }
    }
}

@Composable
private fun MapRoutesSubTabs(
    selected: Int,
    routesCount: Int,
    landmarksCount: Int,
    eventsCount: Int,
    surveyTripsCount: Int,
    showSurveyTab: Boolean,
    onSelect: (Int) -> Unit,
) {
    Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.spacedBy(6.dp),
    ) {
        CockpitActionButton(
            text = "Routes ($routesCount)",
            active = selected == 0,
            onClick = { onSelect(0) },
            modifier = Modifier.weight(1f),
        )
        CockpitActionButton(
            text = "Landmarks ($landmarksCount)",
            active = selected == 1,
            onClick = { onSelect(1) },
            modifier = Modifier.weight(1f),
        )
        CockpitActionButton(
            text = "Activity ($eventsCount)",
            active = selected == 2,
            onClick = { onSelect(2) },
            modifier = Modifier.weight(1f),
        )
        if (showSurveyTab) {
            CockpitActionButton(
                text = "Survey ($surveyTripsCount)",
                active = selected == 3,
                onClick = { onSelect(3) },
                modifier = Modifier.weight(1f),
            )
        }
    }
}

@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun StoredMapRoutesCanvasCard(
    serverUrl: String,
    map: MapSummary?,
    mapBitmap: ImageBitmap?,
    journal: JournalResponse?,
    epochMismatch: Boolean,
    routeDraft: RouteDraftState,
    pinningLandmarkId: String?,
    mapRoutesSupported: Boolean,
    rangeSurveySupported: Boolean,
    surveyInspectMode: Boolean,
    showSurveyRanges: Boolean,
    projectedRangePoints: List<ProjectedRangePoint>,
    selectedSurveyPointId: String?,
    journalWindow: String,
    showTravelHeat: Boolean,
    showStuckHeat: Boolean,
    showTrail: Boolean,
    showMappedLandmarks: Boolean,
    onToggleTravel: () -> Unit,
    onToggleStuck: () -> Unit,
    onToggleTrail: () -> Unit,
    onToggleLandmarks: () -> Unit,
    onToggleRanges: () -> Unit,
    onSelectRangePoint: (String?) -> Unit,
    onSelectWindow: (String) -> Unit,
    onTapWorld: (xMm: Float, yMm: Float) -> Unit,
    onUndoPoint: () -> Unit,
    onClearPoints: () -> Unit,
    onCancelPin: () -> Unit,
) {
    var zoom by remember { mutableFloatStateOf(1f) }
    var pan by remember { mutableStateOf(Offset.Zero) }

    LaunchedEffect(serverUrl, journal?.epoch) {
        zoom = 1f
        pan = Offset.Zero
    }

    val heading = when {
        epochMismatch -> "MAP / JOURNAL EPOCH MISMATCH — OVERLAYS PAUSED"
        surveyInspectMode -> "STORED MAP — READ-ONLY RANGE SURVEY (TAP DOT TO INSPECT)"
        pinningLandmarkId != null -> "TAP MAP TO PIN LANDMARK '$pinningLandmarkId'"
        mapRoutesSupported -> "STORED MAP (TAP TO ADD WAYPOINTS · PINCH TO ZOOM)"
        else -> "STORED MAP (PINCH TO ZOOM / DRAG TO PAN)"
    }

    val dimText = if (map != null) {
        "${"%.1f".format(Locale.US, map.boundingWidthM)} × ${"%.1f".format(Locale.US, map.boundingHeightM)} m"
    } else {
        "0.0 × 0.0 m"
    }

    Surface(
        shape = RoundedCornerShape(12.dp),
        color = CockpitColors.Panel,
        border = BorderStroke(
            1.dp,
            if (pinningLandmarkId != null) CockpitColors.Blue else CockpitColors.Border,
        ),
        modifier = Modifier.fillMaxWidth(),
    ) {
        Column(
            modifier = Modifier.padding(10.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    text = heading,
                    fontSize = 11.sp,
                    fontWeight = FontWeight.SemiBold,
                    letterSpacing = 0.6.sp,
                    color = if (pinningLandmarkId != null) CockpitColors.Blue else CockpitColors.Muted,
                    modifier = Modifier.weight(1f),
                )
                StatusPill(text = dimText)
            }

            // Heatmap / overlay toggles & window selector
            if (mapRoutesSupported) {
                FlowRow(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                    verticalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    CockpitActionButton(text = "Travel", active = showTravelHeat, onClick = onToggleTravel)
                    CockpitActionButton(text = "Stuck", active = showStuckHeat, danger = showStuckHeat, onClick = onToggleStuck)
                    CockpitActionButton(text = "Trail", active = showTrail, onClick = onToggleTrail)
                    CockpitActionButton(text = "Landmarks", active = showMappedLandmarks, onClick = onToggleLandmarks)
                    if (rangeSurveySupported) {
                        CockpitActionButton(text = "Ranges", active = showSurveyRanges, onClick = onToggleRanges)
                    }
                    for (w in listOf("24h", "7d", "all")) {
                        CockpitActionButton(
                            text = w,
                            primary = journalWindow == w,
                            onClick = { onSelectWindow(w) },
                        )
                    }
                }
            }

            // Stored Map Canvas
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .aspectRatio(1f)
                    .clip(RoundedCornerShape(8.dp))
                    .background(Color(0xFF070B10))
                    .pointerInput(
                        map,
                        zoom,
                        pan,
                        pinningLandmarkId,
                        mapRoutesSupported,
                        epochMismatch,
                        surveyInspectMode,
                        projectedRangePoints,
                    ) {
                        detectTapGestures(
                            onDoubleTap = {
                                zoom = 1f
                                pan = Offset.Zero
                            },
                            onTap = { offset ->
                                if (epochMismatch) return@detectTapGestures
                                val m = map ?: return@detectTapGestures
                                val w = this.size.width.toFloat().coerceAtLeast(1f)
                                val h = this.size.height.toFloat().coerceAtLeast(1f)
                                val cx = w / 2f
                                val cy = h / 2f
                                if (surveyInspectMode) {
                                    // Strictly read-only inspection: never mix survey taps with route waypoints
                                    var nearestId: String? = null
                                    var bestPx = 28f * density
                                    for (pt in projectedRangePoints) {
                                        val (nx, ny) = DriveMath.worldMmToNormalized(
                                            pt.endpointXMm,
                                            pt.endpointYMm,
                                            m.widthCells,
                                            m.heightCells,
                                            m.cellMm,
                                        )
                                        val sx = (nx * w - cx) * zoom + cx + pan.x
                                        val sy = (ny * h - cy) * zoom + cy + pan.y
                                        val dist = hypot(sx - offset.x, sy - offset.y)
                                        if (dist < bestPx) {
                                            bestPx = dist
                                            nearestId = pt.id
                                        }
                                    }
                                    onSelectRangePoint(nearestId)
                                    return@detectTapGestures
                                }
                                val ux = (offset.x - cx - pan.x) / zoom + cx
                                val uy = (offset.y - cy - pan.y) / zoom + cy
                                val nx = (ux / w).coerceIn(0f, 1f)
                                val ny = (uy / h).coerceIn(0f, 1f)
                                val (wx, wy) = DriveMath.normalizedToWorldMm(nx, ny, m.widthCells, m.heightCells, m.cellMm)
                                onTapWorld(wx, wy)
                            },
                        )
                    }
                    .pointerInput(Unit) {
                        detectTransformGestures { _, gesturePan, gestureZoom, _ ->
                            val nextZoom = (zoom * gestureZoom).coerceIn(1f, 5f)
                            zoom = nextZoom
                            if (nextZoom <= 1.02f) {
                                pan = Offset.Zero
                            } else {
                                val maxPan = (this.size.width * (nextZoom - 1f)) / 2f
                                pan = Offset(
                                    (pan.x + gesturePan.x).coerceIn(-maxPan, maxPan),
                                    (pan.y + gesturePan.y).coerceIn(-maxPan, maxPan),
                                )
                            }
                        }
                    },
                contentAlignment = Alignment.Center,
            ) {
                if (map == null || mapBitmap == null) {
                    Text(
                        text = "Loading stored map...",
                        color = CockpitColors.Muted,
                        fontSize = 12.sp,
                        fontFamily = FontFamily.Monospace,
                    )
                } else {
                    Canvas(modifier = Modifier.fillMaxSize()) {
                        val w = size.width
                        val h = size.height
                        val cx = w / 2f
                        val cy = h / 2f

                        fun toScreen(wxMm: Float, wyMm: Float): Offset {
                            val (nx, ny) = DriveMath.worldMmToNormalized(
                                wxMm,
                                wyMm,
                                map.widthCells,
                                map.heightCells,
                                map.cellMm,
                            )
                            return Offset(
                                (nx * w - cx) * zoom + cx + pan.x,
                                (ny * h - cy) * zoom + cy + pan.y,
                            )
                        }

                        val scaledW = (w * zoom).toInt().coerceAtLeast(1)
                        val scaledH = (h * zoom).toInt().coerceAtLeast(1)
                        val leftPx = (cx - (w * zoom) / 2f + pan.x).toInt()
                        val topPx = (cy - (h * zoom) / 2f + pan.y).toInt()

                        drawImage(
                            image = mapBitmap,
                            dstOffset = IntOffset(leftPx, topPx),
                            dstSize = IntSize(scaledW, scaledH),
                            filterQuality = FilterQuality.None,
                        )

                        val pxPerMm = (w / (map.widthCells * map.cellMm)) * zoom

                        // Travel & Stuck Heatmaps (skipped when map and journal epochs differ)
                        if (!epochMismatch && journal != null && journal.cells.isNotEmpty()) {
                            val cellPx = maxOf(4f, journal.cellMm * pxPerMm)
                            val maxTravel = MapRoutesLogic.maxTravelMetric(journal.cells)
                            val maxStuck = MapRoutesLogic.maxStuckCount(journal.cells).toFloat()

                            if (showTravelHeat && maxTravel > 0f) {
                                for (cell in journal.cells) {
                                    val metric = MapRoutesLogic.travelMetric(cell)
                                    val alpha = MapRoutesLogic.heatmapAlpha(metric, maxTravel)
                                    if (alpha > 0f) {
                                        val center = toScreen(cell.xMm, cell.yMm)
                                        drawRect(
                                            color = CockpitColors.Accent.copy(alpha = alpha * 0.55f),
                                            topLeft = Offset(center.x - cellPx / 2f, center.y - cellPx / 2f),
                                            size = Size(cellPx, cellPx),
                                        )
                                    }
                                }
                            }
                            if (showStuckHeat && maxStuck > 0f) {
                                for (cell in journal.cells) {
                                    if (cell.stuck <= 0) continue
                                    val alpha = MapRoutesLogic.heatmapAlpha(cell.stuck.toFloat(), maxStuck)
                                    val center = toScreen(cell.xMm, cell.yMm)
                                    drawRect(
                                        color = CockpitColors.Danger.copy(alpha = alpha * 0.72f),
                                        topLeft = Offset(center.x - cellPx / 2f, center.y - cellPx / 2f),
                                        size = Size(cellPx, cellPx),
                                    )
                                }
                            }
                        }

                        // Journal Trail polyline (skip connecting line into each break_before point; skip on epoch mismatch)
                        if (!epochMismatch && showTrail && journal != null && journal.trail.isNotEmpty()) {
                            for (segment in MapRoutesLogic.splitTrailSegments(journal.trail)) {
                                if (segment.size < 2) continue
                                val trailPath = Path()
                                segment.forEachIndexed { idx, pt ->
                                    val p = toScreen(pt.xMm, pt.yMm)
                                    if (idx == 0) trailPath.moveTo(p.x, p.y) else trailPath.lineTo(p.x, p.y)
                                }
                                drawPath(
                                    path = trailPath,
                                    color = CockpitColors.Blue.copy(alpha = 0.55f),
                                    style = Stroke(width = 1.5.dp.toPx()),
                                )
                            }
                        }

                        // Read-only range survey endpoints (strictly separate from navigation/routes; skipped on epoch mismatch)
                        if (!epochMismatch && showSurveyRanges && projectedRangePoints.isNotEmpty()) {
                            val selectedPt = projectedRangePoints.firstOrNull { it.id == selectedSurveyPointId }
                            if (selectedPt != null) {
                                val origin = toScreen(selectedPt.view.xMm, selectedPt.view.yMm)
                                val end = toScreen(selectedPt.endpointXMm, selectedPt.endpointYMm)
                                drawLine(
                                    color = CockpitColors.HazardPurple,
                                    start = origin,
                                    end = end,
                                    strokeWidth = 2.dp.toPx(),
                                )
                                drawCircle(
                                    color = Color.White,
                                    radius = 3.5.dp.toPx(),
                                    center = origin,
                                )
                                drawCircle(
                                    color = CockpitColors.HazardPurple,
                                    radius = 3.5.dp.toPx(),
                                    center = origin,
                                    style = Stroke(width = 1.4.dp.toPx()),
                                )
                                drawCircle(
                                    color = CockpitColors.HazardPurple.copy(alpha = 0.7f),
                                    radius = maxOf(6.dp.toPx(), SurveyLogic.COMPARISON_RADIUS_MM * pxPerMm),
                                    center = end,
                                    style = Stroke(width = 1.4.dp.toPx()),
                                )
                            }
                            for (pt in projectedRangePoints) {
                                val p = toScreen(pt.endpointXMm, pt.endpointYMm)
                                val fill = if (pt.tripsWithin30Mm >= 2) CockpitColors.Accent else CockpitColors.ObjectAmber
                                drawCircle(color = fill, radius = 3.5.dp.toPx(), center = p)
                                drawCircle(
                                    color = Color.White,
                                    radius = 3.5.dp.toPx(),
                                    center = p,
                                    style = Stroke(width = 0.8.dp.toPx()),
                                )
                            }
                            if (selectedPt != null) {
                                val end = toScreen(selectedPt.endpointXMm, selectedPt.endpointYMm)
                                drawCircle(
                                    color = CockpitColors.HazardPurple,
                                    radius = 7.dp.toPx(),
                                    center = end,
                                    style = Stroke(width = 2.dp.toPx()),
                                )
                            }
                        }

                        // Existing keep-out lines
                        val dash = PathEffect.dashPathEffect(floatArrayOf(10f, 8f), 0f)
                        for (kl in map.keepoutLines) {
                            val p1 = toScreen(kl.x1Mm, kl.y1Mm)
                            val p2 = toScreen(kl.x2Mm, kl.y2Mm)
                            drawLine(
                                color = if (kl.autoLearned) CockpitColors.Warn else CockpitColors.Danger,
                                start = p1,
                                end = p2,
                                strokeWidth = 2.dp.toPx(),
                                pathEffect = dash,
                            )
                        }

                        // Charger origin square
                        val chargerPt = toScreen(map.chargerPose.xMm, map.chargerPose.yMm)
                        drawRect(
                            color = CockpitColors.Accent,
                            topLeft = Offset(chargerPt.x - 5.dp.toPx(), chargerPt.y - 5.dp.toPx()),
                            size = Size(10.dp.toPx(), 10.dp.toPx()),
                        )

                        // Measured-only Walkthrough Landmarks (NEVER schematic normalized x,y; skip on epoch mismatch)
                        if (!epochMismatch && showMappedLandmarks && journal != null) {
                            val lmPaint = android.graphics.Paint().apply {
                                textSize = 10.sp.toPx()
                                isFakeBoldText = true
                                isAntiAlias = true
                            }
                            for (lm in MapRoutesLogic.mappedLandmarks(journal.landmarks)) {
                                val p = toScreen(lm.xMm!!, lm.yMm!!)
                                val color = landmarkKindColor(lm.kind)
                                drawCircle(color = color, radius = 5.5.dp.toPx(), center = p)
                                drawCircle(
                                    color = Color.White,
                                    radius = 5.5.dp.toPx(),
                                    center = p,
                                    style = Stroke(width = 1.2.dp.toPx()),
                                )
                                lmPaint.color = android.graphics.Color.parseColor("#E6EEF8")
                                drawContext.canvas.nativeCanvas.drawText(lm.label, p.x + 8.dp.toPx(), p.y + 3.dp.toPx(), lmPaint)
                            }
                        }

                        // Room labels
                        val roomPaint = android.graphics.Paint().apply {
                            color = android.graphics.Color.parseColor("#FDE68A")
                            textSize = 10.sp.toPx()
                            isFakeBoldText = true
                            isAntiAlias = true
                        }
                        for (rm in map.rooms) {
                            val p = toScreen(rm.xMm, rm.yMm)
                            drawContext.canvas.nativeCanvas.drawText(rm.name, p.x + 4f, p.y - 6f, roomPaint)
                        }

                        // Server-computed route preview path (bright solid mint polyline)
                        if (routeDraft.previewPath.size >= 2) {
                            val prevPath = Path()
                            routeDraft.previewPath.forEachIndexed { idx, pt ->
                                val p = toScreen(pt.xMm, pt.yMm)
                                if (idx == 0) prevPath.moveTo(p.x, p.y) else prevPath.lineTo(p.x, p.y)
                            }
                            drawPath(
                                path = prevPath,
                                color = CockpitColors.Accent,
                                style = Stroke(width = 3.dp.toPx(), cap = StrokeCap.Round),
                            )
                        }

                        // Draft route waypoints & connecting guide segments (hidden while inspecting read-only survey ranges)
                        if (!surveyInspectMode && routeDraft.points.isNotEmpty()) {
                            val pts = routeDraft.points.map { toScreen(it.xMm, it.yMm) }
                            val wpDash = PathEffect.dashPathEffect(floatArrayOf(8f, 6f), 0f)
                            for (i in 0 until pts.size - 1) {
                                drawLine(
                                    color = CockpitColors.Blue,
                                    start = pts[i],
                                    end = pts[i + 1],
                                    strokeWidth = 2.dp.toPx(),
                                    pathEffect = wpDash,
                                )
                            }
                            if (routeDraft.returnHome) {
                                drawLine(
                                    color = CockpitColors.Accent.copy(alpha = 0.65f),
                                    start = pts.last(),
                                    end = chargerPt,
                                    strokeWidth = 1.5.dp.toPx(),
                                    pathEffect = wpDash,
                                )
                            }
                            val numPaint = android.graphics.Paint().apply {
                                color = android.graphics.Color.parseColor("#0B0F14")
                                textSize = 10.sp.toPx()
                                isFakeBoldText = true
                                textAlign = android.graphics.Paint.Align.CENTER
                                isAntiAlias = true
                            }
                            pts.forEachIndexed { idx, p ->
                                drawCircle(color = CockpitColors.Blue, radius = 9.dp.toPx(), center = p)
                                drawCircle(
                                    color = Color.White,
                                    radius = 9.dp.toPx(),
                                    center = p,
                                    style = Stroke(width = 1.2.dp.toPx()),
                                )
                                drawContext.canvas.nativeCanvas.drawText(
                                    "${idx + 1}",
                                    p.x,
                                    p.y + 3.5.dp.toPx(),
                                    numPaint,
                                )
                            }
                        }

                        // Vector live pose arrow
                        val vp = toScreen(map.pose.xMm, map.pose.yMm)
                        val yawDeg = Math.toDegrees(-map.pose.yawRad.toDouble()).toFloat()
                        rotate(degrees = yawDeg, pivot = vp) {
                            val arrow = Path().apply {
                                moveTo(vp.x + 10.dp.toPx(), vp.y)
                                lineTo(vp.x - 6.dp.toPx(), vp.y - 5.5.dp.toPx())
                                lineTo(vp.x - 6.dp.toPx(), vp.y + 5.5.dp.toPx())
                                close()
                            }
                            drawPath(arrow, Color.White)
                        }
                    }
                }
            }

            // Map zoom + waypoint quick controls
            FlowRow(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(6.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                CockpitActionButton(
                    text = "+",
                    onClick = { zoom = (zoom * 1.4f).coerceAtMost(5f) },
                )
                CockpitActionButton(
                    text = "-",
                    onClick = {
                        val next = (zoom / 1.4f).coerceAtLeast(1f)
                        zoom = next
                        if (next <= 1.02f) pan = Offset.Zero
                    },
                )
                if (zoom > 1.05f) {
                    CockpitActionButton(
                        text = "Reset (${"%.1f".format(Locale.US, zoom)}x)",
                        onClick = {
                            zoom = 1f
                            pan = Offset.Zero
                        },
                    )
                }
                if (pinningLandmarkId != null) {
                    CockpitActionButton(
                        text = "Cancel Pin",
                        danger = true,
                        onClick = onCancelPin,
                    )
                } else if (mapRoutesSupported) {
                    CockpitActionButton(
                        text = "Undo Pt",
                        enabled = routeDraft.points.isNotEmpty(),
                        onClick = onUndoPoint,
                    )
                    CockpitActionButton(
                        text = "Clear Pts",
                        enabled = routeDraft.points.isNotEmpty(),
                        onClick = onClearPoints,
                    )
                    routeDraft.previewLengthMm?.let { len ->
                        StatusPill(
                            text = "Preview: ${MapRoutesLogic.formatDistance(len)}",
                            tone = PillTone.Ok,
                        )
                    }
                }
            }
        }
    }
}

@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun RoutesEditorAndListCard(
    draft: RouteDraftState,
    savedRoutes: List<SavedRoute>,
    activeRoute: ActiveRouteStatus?,
    routeStartUncertain: Boolean,
    journal: JournalResponse?,
    map: MapSummary?,
    journalRefreshFailed: Boolean,
    mapRoutesSupported: Boolean,
    inFlight: Boolean,
    stopInFlight: Boolean,
    serverReachable: Boolean,
    status: StatusResponse,
    onNameChange: (String) -> Unit,
    onReturnHomeChange: (Boolean) -> Unit,
    onUndo: () -> Unit,
    onClear: () -> Unit,
    onMovePointUp: (Int) -> Unit,
    onMovePointDown: (Int) -> Unit,
    onRemovePointAt: (Int) -> Unit,
    onPreview: () -> Unit,
    onSave: () -> Unit,
    onLoadRoute: (SavedRoute) -> Unit,
    onRequestRunRoute: (SavedRoute) -> Unit,
    onRequestDeleteRoute: (SavedRoute) -> Unit,
    onStopRoute: () -> Unit,
) {
    var waypointsExpanded by rememberSaveable { mutableStateOf(false) }
    val loadedSavedRoute = savedRoutes.firstOrNull {
        it.id == draft.editingRouteId && it.revision == draft.editingRouteRevision
    }
    val canRunCurrent = mapRoutesSupported &&
        MapRoutesLogic.canStartSavedRoute(
            route = loadedSavedRoute,
            draft = draft,
            serverReachable = serverReachable,
            status = status,
            journal = journal,
            map = map,
            journalRefreshFailed = journalRefreshFailed,
        )

    Surface(
        shape = RoundedCornerShape(12.dp),
        color = CockpitColors.Panel,
        border = BorderStroke(1.dp, CockpitColors.Border),
        modifier = Modifier.fillMaxWidth(),
    ) {
        Column(
            modifier = Modifier.padding(10.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    text = if (draft.editingRouteId != null) {
                        "ROUTE EDITOR (#${draft.editingRouteId} · rev ${draft.editingRouteRevision ?: "?"})"
                    } else {
                        "NEW ROUTE BUILDER"
                    },
                    fontSize = 11.sp,
                    fontWeight = FontWeight.SemiBold,
                    letterSpacing = 0.8.sp,
                    color = CockpitColors.Muted,
                )
                val badge = buildString {
                    append("${draft.points.size}/${MapRoutesLogic.MAX_ROUTE_POINTS} pts")
                    if (draft.dirty) append(" · unsaved")
                }
                StatusPill(
                    text = badge,
                    tone = if (draft.dirty) PillTone.Warn else PillTone.Neutral,
                )
            }

            OutlinedTextField(
                value = draft.name,
                onValueChange = onNameChange,
                enabled = mapRoutesSupported && !inFlight,
                label = { Text("Route name", fontSize = 11.sp) },
                placeholder = { Text("e.g. Window patrol", fontSize = 12.sp, color = CockpitColors.Muted) },
                singleLine = true,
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

            Row(
                modifier = Modifier.fillMaxWidth(),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.SpaceBetween,
            ) {
                Row(verticalAlignment = Alignment.CenterVertically) {
                    Checkbox(
                        checked = draft.returnHome,
                        onCheckedChange = onReturnHomeChange,
                        enabled = mapRoutesSupported && !inFlight,
                        colors = CheckboxDefaults.colors(
                            checkedColor = CockpitColors.Accent,
                            uncheckedColor = CockpitColors.Muted,
                            checkmarkColor = CockpitColors.Bg,
                        ),
                    )
                    Text(text = "Return home to dock", color = CockpitColors.Text, fontSize = 12.sp)
                }
                draft.previewLengthMm?.let { len ->
                    Text(
                        text = MapRoutesLogic.formatDistance(len),
                        color = CockpitColors.Accent,
                        fontSize = 11.sp,
                        fontFamily = FontFamily.Monospace,
                    )
                }
            }

            FlowRow(
                horizontalArrangement = Arrangement.spacedBy(6.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                CockpitActionButton(
                    text = "Undo",
                    enabled = mapRoutesSupported && !inFlight && draft.points.isNotEmpty(),
                    onClick = onUndo,
                )
                CockpitActionButton(
                    text = "Clear",
                    enabled = mapRoutesSupported && !inFlight && (draft.points.isNotEmpty() || draft.editingRouteId != null),
                    onClick = onClear,
                )
                CockpitActionButton(
                    text = "Preview",
                    active = draft.previewPath.isNotEmpty(),
                    enabled = mapRoutesSupported && !inFlight && draft.canPreview,
                    onClick = onPreview,
                )
                CockpitActionButton(
                    text = if (draft.editingRouteId != null) "Update" else "Save",
                    primary = true,
                    enabled = mapRoutesSupported && !inFlight && draft.canSave,
                    onClick = onSave,
                )
                CockpitActionButton(
                    text = "Run Saved",
                    active = canRunCurrent,
                    enabled = !inFlight && canRunCurrent,
                    onClick = { loadedSavedRoute?.let(onRequestRunRoute) },
                )
                if (mapRoutesSupported || activeRoute != null || routeStartUncertain || journalRefreshFailed) {
                    CockpitActionButton(
                        text = "Stop",
                        danger = true,
                        enabled = !stopInFlight,
                        onClick = onStopRoute,
                    )
                }
            }

            // Expandable waypoint reorder/remove list
            if (draft.points.isNotEmpty()) {
                val allowPointEdit = mapRoutesSupported && !inFlight
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Text(
                        text = "WAYPOINTS (${draft.points.size})",
                        fontSize = 11.sp,
                        fontWeight = FontWeight.SemiBold,
                        letterSpacing = 0.8.sp,
                        color = CockpitColors.Muted,
                    )
                    CockpitActionButton(
                        text = if (waypointsExpanded) "Hide List" else "Reorder / Remove",
                        active = waypointsExpanded,
                        onClick = { waypointsExpanded = !waypointsExpanded },
                    )
                }
                if (waypointsExpanded) {
                    Column(verticalArrangement = Arrangement.spacedBy(5.dp)) {
                        draft.points.forEachIndexed { idx, pt ->
                            Surface(
                                shape = RoundedCornerShape(7.dp),
                                color = CockpitColors.PanelInner,
                                border = BorderStroke(1.dp, CockpitColors.BorderSubtle),
                                modifier = Modifier.fillMaxWidth(),
                            ) {
                                Row(
                                    modifier = Modifier
                                        .fillMaxWidth()
                                        .padding(horizontal = 8.dp, vertical = 5.dp),
                                    verticalAlignment = Alignment.CenterVertically,
                                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                                ) {
                                    StatusPill(text = "#${idx + 1}", tone = PillTone.Neutral)
                                    Text(
                                        text = "${pt.xMm.toInt()}, ${pt.yMm.toInt()} mm",
                                        color = CockpitColors.Text,
                                        fontSize = 11.sp,
                                        fontFamily = FontFamily.Monospace,
                                        modifier = Modifier.weight(1f),
                                    )
                                    CockpitActionButton(
                                        text = "↑",
                                        enabled = allowPointEdit && idx > 0,
                                        onClick = { onMovePointUp(idx) },
                                    )
                                    CockpitActionButton(
                                        text = "↓",
                                        enabled = allowPointEdit && idx < draft.points.lastIndex,
                                        onClick = { onMovePointDown(idx) },
                                    )
                                    CockpitActionButton(
                                        text = "×",
                                        danger = true,
                                        enabled = allowPointEdit,
                                        onClick = { onRemovePointAt(idx) },
                                    )
                                }
                            }
                        }
                    }
                }
            }

            if (draft.editingRouteId != null && draft.dirty) {
                Text(
                    text = "Save changes and preview path before running this route.",
                    color = CockpitColors.Warn,
                    fontSize = 11.sp,
                )
            } else if (draft.hasSavedCleanRoute && !draft.hasVisiblePreviewForCurrentSavedRoute) {
                Text(
                    text = "Tap Preview so the saved path is visible on the map before confirming Run.",
                    color = CockpitColors.Muted,
                    fontSize = 11.sp,
                )
            }

            // Saved routes list
            Text(
                text = "SAVED ROUTES (${savedRoutes.size})",
                fontSize = 11.sp,
                fontWeight = FontWeight.SemiBold,
                letterSpacing = 0.8.sp,
                color = CockpitColors.Muted,
            )

            if (savedRoutes.isEmpty()) {
                Text(
                    text = if (mapRoutesSupported) "No saved routes yet. Tap the map to add points, name it, and tap Save." else "Requires a server with map_routes enabled.",
                    color = CockpitColors.Muted,
                    fontSize = 12.sp,
                )
            } else {
                Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    for (route in savedRoutes) {
                        val isLoaded = draft.editingRouteId == route.id && draft.editingRouteRevision == route.revision
                        val isPreviewed = draft.hasVisiblePreviewFor(route)
                        val isRunning = activeRoute?.id == route.id
                        val canRunItem = mapRoutesSupported &&
                            MapRoutesLogic.canStartSavedRoute(
                                route = route,
                                draft = draft,
                                serverReachable = serverReachable,
                                status = status,
                                journal = journal,
                                map = map,
                                journalRefreshFailed = journalRefreshFailed,
                            )
                        Surface(
                            shape = RoundedCornerShape(8.dp),
                            color = CockpitColors.PanelInner,
                            border = BorderStroke(
                                1.dp,
                                when {
                                    isRunning -> CockpitColors.AccentBorder
                                    isLoaded -> CockpitColors.Blue
                                    else -> CockpitColors.BorderSubtle
                                },
                            ),
                            modifier = Modifier.fillMaxWidth(),
                        ) {
                            Column(
                                modifier = Modifier.padding(8.dp),
                                verticalArrangement = Arrangement.spacedBy(6.dp),
                            ) {
                                Row(
                                    modifier = Modifier.fillMaxWidth(),
                                    horizontalArrangement = Arrangement.SpaceBetween,
                                    verticalAlignment = Alignment.CenterVertically,
                                ) {
                                    Text(
                                        text = "${route.name} (#${route.id} · r${route.revision})",
                                        color = CockpitColors.Text,
                                        fontSize = 13.sp,
                                        fontWeight = FontWeight.SemiBold,
                                    )
                                    val meta = "${route.points.size} pts" + if (route.returnHome) " · Home" else ""
                                    StatusPill(
                                        text = if (isRunning) "RUNNING" else meta,
                                        tone = if (isRunning) PillTone.Ok else PillTone.Neutral,
                                    )
                                }
                                FlowRow(
                                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                                    verticalArrangement = Arrangement.spacedBy(6.dp),
                                ) {
                                    CockpitActionButton(
                                        text = if (isPreviewed) "Previewed" else "Load & Preview",
                                        active = isLoaded,
                                        enabled = !inFlight,
                                        onClick = { onLoadRoute(route) },
                                    )
                                    CockpitActionButton(
                                        text = "Run",
                                        primary = canRunItem,
                                        enabled = !inFlight && canRunItem,
                                        onClick = { onRequestRunRoute(route) },
                                    )
                                    CockpitActionButton(
                                        text = "Delete",
                                        danger = true,
                                        enabled = !inFlight && !isRunning,
                                        onClick = { onRequestDeleteRoute(route) },
                                    )
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun WalkthroughLandmarksCard(
    landmarks: List<WalkthroughLandmark>,
    pinningLandmarkId: String?,
    mapRoutesSupported: Boolean,
    inFlight: Boolean,
    onStartPin: (String) -> Unit,
    onCancelPin: () -> Unit,
    onUnpin: (String) -> Unit,
) {
    val ordered = MapRoutesLogic.orderedWalkthroughLandmarks(landmarks)

    Surface(
        shape = RoundedCornerShape(12.dp),
        color = CockpitColors.Panel,
        border = BorderStroke(1.dp, CockpitColors.Border),
        modifier = Modifier.fillMaxWidth(),
    ) {
        Column(
            modifier = Modifier.padding(10.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    text = "WALKTHROUGH LANDMARKS",
                    fontSize = 11.sp,
                    fontWeight = FontWeight.SemiBold,
                    letterSpacing = 0.8.sp,
                    color = CockpitColors.Muted,
                )
                val mappedCount = MapRoutesLogic.mappedLandmarks(ordered).size
                StatusPill(
                    text = "$mappedCount/${ordered.size} pinned",
                    tone = if (mappedCount > 0) PillTone.Ok else PillTone.Neutral,
                )
            }

            // Normalized schematic walkthrough preview (explicitly non-metric, never used for motion)
            if (ordered.isNotEmpty()) {
                Text(
                    text = "Schematic walkthrough (pin on measured map to anchor — never used as motion points)",
                    color = CockpitColors.Muted,
                    fontSize = 11.sp,
                )
                Box(
                    modifier = Modifier
                        .fillMaxWidth()
                        .height(128.dp)
                        .clip(RoundedCornerShape(8.dp))
                        .background(CockpitColors.LogBg),
                ) {
                    Canvas(modifier = Modifier.fillMaxSize()) {
                        val pad = 18.dp.toPx()
                        val drawW = (size.width - pad * 2).coerceAtLeast(1f)
                        val drawH = (size.height - pad * 2).coerceAtLeast(1f)
                        val posById = ordered.associate { lm ->
                            lm.id to Offset(
                                pad + lm.x.coerceIn(0f, 1f) * drawW,
                                pad + lm.y.coerceIn(0f, 1f) * drawH,
                            )
                        }
                        // Draw schematic graph strictly using landmark links; NEVER visually connect to a hazard
                        for ((src, dst) in MapRoutesLogic.schematicLinkPairs(ordered)) {
                            val p1 = posById[src.id] ?: continue
                            val p2 = posById[dst.id] ?: continue
                            drawLine(
                                color = CockpitColors.Blue.copy(alpha = 0.6f),
                                start = p1,
                                end = p2,
                                strokeWidth = 2.dp.toPx(),
                            )
                        }
                        val paint = android.graphics.Paint().apply {
                            color = android.graphics.Color.parseColor("#E6EEF8")
                            textSize = 9.5.sp.toPx()
                            isAntiAlias = true
                        }
                        for (lm in ordered) {
                            val pt = posById[lm.id] ?: continue
                            val col = landmarkKindColor(lm.kind)
                            drawCircle(color = col, radius = 5.dp.toPx(), center = pt)
                            if (lm.isMapped || lm.isDock) {
                                drawCircle(
                                    color = Color.White,
                                    radius = 7.dp.toPx(),
                                    center = pt,
                                    style = Stroke(width = 1.2.dp.toPx()),
                                )
                            }
                            drawContext.canvas.nativeCanvas.drawText(lm.label, pt.x + 8.dp.toPx(), pt.y + 3.dp.toPx(), paint)
                        }
                    }
                }
            }

            if (ordered.isEmpty()) {
                Text(
                    text = if (mapRoutesSupported) "No walkthrough landmarks recorded in this journal." else "Walkthrough landmarks unavailable on older server.",
                    color = CockpitColors.Muted,
                    fontSize = 12.sp,
                )
            } else {
                Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    for (lm in ordered) {
                        val isPinning = pinningLandmarkId == lm.id
                        Surface(
                            shape = RoundedCornerShape(8.dp),
                            color = CockpitColors.PanelInner,
                            border = BorderStroke(
                                1.dp,
                                if (isPinning) CockpitColors.Blue else CockpitColors.BorderSubtle,
                            ),
                            modifier = Modifier.fillMaxWidth(),
                        ) {
                            Row(
                                modifier = Modifier
                                    .fillMaxWidth()
                                    .padding(8.dp),
                                verticalAlignment = Alignment.CenterVertically,
                                horizontalArrangement = Arrangement.SpaceBetween,
                            ) {
                                Column(modifier = Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(2.dp)) {
                                    Row(
                                        horizontalArrangement = Arrangement.spacedBy(6.dp),
                                        verticalAlignment = Alignment.CenterVertically,
                                    ) {
                                        Text(
                                            text = lm.label.ifBlank { lm.id },
                                            color = CockpitColors.Text,
                                            fontSize = 12.sp,
                                            fontWeight = FontWeight.SemiBold,
                                        )
                                        StatusPill(
                                            text = lm.kind,
                                            tone = when (lm.kind) {
                                                "dock" -> PillTone.Ok
                                                "hazard" -> PillTone.Warn
                                                else -> PillTone.Neutral
                                            },
                                        )
                                    }
                                    val coordText = when {
                                        lm.isDock && lm.isMapped -> "Pre-pinned (${"%.2f".format(Locale.US, lm.xMm!! / 1000f)}m, ${"%.2f".format(Locale.US, lm.yMm!! / 1000f)}m) · @${lm.atS.toInt()}s"
                                        lm.isDock -> "Pre-pinned dock · @${lm.atS.toInt()}s"
                                        lm.isMapped -> "Pinned (${"%.2f".format(Locale.US, lm.xMm!! / 1000f)}m, ${"%.2f".format(Locale.US, lm.yMm!! / 1000f)}m) · @${lm.atS.toInt()}s"
                                        else -> "Unpinned schematic · @${lm.atS.toInt()}s"
                                    }
                                    Text(
                                        text = coordText,
                                        color = if (lm.isMapped || lm.isDock) CockpitColors.Accent else CockpitColors.Muted,
                                        fontSize = 11.sp,
                                        fontFamily = FontFamily.Monospace,
                                    )
                                    val noteText = lm.note?.trim().orEmpty()
                                    if (noteText.isNotEmpty()) {
                                        Text(
                                            text = noteText,
                                            color = if (lm.isHazard) CockpitColors.Warn else CockpitColors.Text,
                                            fontSize = 11.sp,
                                        )
                                    }
                                }
                                Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                                    if (lm.isDock) {
                                        StatusPill(text = "Pre-pinned", tone = PillTone.Ok)
                                    } else {
                                        CockpitActionButton(
                                            text = if (isPinning) "Tap Map..." else "Pin",
                                            active = isPinning,
                                            enabled = mapRoutesSupported && !inFlight,
                                            onClick = { if (isPinning) onCancelPin() else onStartPin(lm.id) },
                                        )
                                        if (MapRoutesLogic.canUnpinLandmark(lm)) {
                                            CockpitActionButton(
                                                text = "Unpin",
                                                enabled = mapRoutesSupported && !inFlight,
                                                onClick = { onUnpin(lm.id) },
                                            )
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun ActivityDiagnosticsCard(
    journal: JournalResponse?,
    state: CockpitUiState,
    blockedReason: String?,
    onRefresh: () -> Unit,
) {
    val timeFmt = remember { SimpleDateFormat("MM-dd HH:mm:ss", Locale.getDefault()) }
    val stats = journal?.stats

    Surface(
        shape = RoundedCornerShape(12.dp),
        color = CockpitColors.Panel,
        border = BorderStroke(1.dp, CockpitColors.Border),
        modifier = Modifier.fillMaxWidth(),
    ) {
        Column(
            modifier = Modifier.padding(10.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    text = "ACTIVITY & DIAGNOSTICS",
                    fontSize = 11.sp,
                    fontWeight = FontWeight.SemiBold,
                    letterSpacing = 0.8.sp,
                    color = CockpitColors.Muted,
                )
                CockpitActionButton(text = "Refresh", onClick = onRefresh)
            }

            // Stats summary row
            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                DiagTile("Travel", MapRoutesLogic.formatDistance(stats?.travelMm ?: 0f), Modifier.weight(1f))
                DiagTile("Stuck", "${stats?.stuck ?: 0}", Modifier.weight(1f), warn = (stats?.stuck ?: 0) > 0)
                val dockText = if ((stats?.dockFailures ?: 0) > 0) {
                    "${stats?.dockSuccesses ?: 0}/${stats?.dockAttempts ?: 0} (${stats?.dockFailures}f)"
                } else {
                    "${stats?.dockSuccesses ?: 0}/${stats?.dockAttempts ?: 0}"
                }
                DiagTile("Dock OK", dockText, Modifier.weight(1f))
            }
            val coverageMsg = MapRoutesLogic.unlocatedCoverageSummary(stats)
            if (coverageMsg != null) {
                Text(
                    text = coverageMsg,
                    color = CockpitColors.Warn,
                    fontSize = 11.sp,
                )
            } else {
                Text(
                    text = "Unlocated travel and incidents still count toward totals, but are omitted from the heatmap.",
                    color = CockpitColors.Muted,
                    fontSize = 11.sp,
                )
            }
            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                val epochLabel = when {
                    state.map?.epoch != null && journal != null && state.map.epoch != journal.epoch ->
                        "M${state.map.epoch}/J${journal.epoch}"
                    journal != null -> "${journal.epoch}"
                    state.map?.epoch != null -> "${state.map.epoch}"
                    else -> "--"
                }
                DiagTile(
                    "Epoch",
                    epochLabel,
                    Modifier.weight(1f),
                    warn = MapRoutesLogic.isMapJournalEpochMismatch(state.map, journal),
                )
                DiagTile("Window", journal?.window ?: state.journalWindow, Modifier.weight(1f))
                DiagTile(
                    "Link",
                    when {
                        !state.serverReachable -> "No Server"
                        !state.status.robot.connected -> "Bot Offline"
                        blockedReason != null -> "Blocked"
                        else -> "Ready"
                    },
                    Modifier.weight(1f),
                    warn = blockedReason != null,
                )
            }

            journal?.live?.let { live ->
                val ageText = live.ageMs?.let { "${it}ms" } ?: "--"
                Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                    DiagTile("Anchored", if (live.anchored) "Yes" else "No", Modifier.weight(1f), warn = !live.anchored)
                    DiagTile("Live Age", ageText, Modifier.weight(1f))
                    DiagTile(
                        "Quiet Hours",
                        if (live.quiet || state.status.quietNow) "Active" else "Off",
                        Modifier.weight(1f),
                        warn = live.quiet || state.status.quietNow,
                    )
                }
            }

            journal?.storageError?.trim()?.takeIf { it.isNotEmpty() }?.let { err ->
                Text(
                    text = "Storage error: $err",
                    color = CockpitColors.Danger,
                    fontSize = 11.sp,
                    fontFamily = FontFamily.Monospace,
                )
            }
            journal?.live?.blocked?.trim()?.takeIf { it.isNotEmpty() }?.let { blk ->
                Text(
                    text = "Live blocked: $blk",
                    color = CockpitColors.Warn,
                    fontSize = 11.sp,
                    fontFamily = FontFamily.Monospace,
                )
            }

            if (stats != null && stats.sinceMs > 0L) {
                Text(
                    text = "Journal window since: ${timeFmt.format(Date(stats.sinceMs))}",
                    color = CockpitColors.Muted,
                    fontSize = 11.sp,
                    fontFamily = FontFamily.Monospace,
                )
            }

            val webMapUrl = remember(state.serverUrl) { DriveMath.buildWebMapUrl(state.serverUrl) }
            var openBrowserError by remember(state.serverUrl) { mutableStateOf<String?>(null) }
            if (webMapUrl != null) {
                val context = LocalContext.current
                Surface(
                    shape = RoundedCornerShape(8.dp),
                    color = CockpitColors.PanelInner,
                    border = BorderStroke(1.dp, CockpitColors.BorderSubtle),
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    Column(
                        modifier = Modifier.padding(8.dp),
                        verticalArrangement = Arrangement.spacedBy(5.dp),
                    ) {
                        Row(
                            modifier = Modifier.fillMaxWidth(),
                            horizontalArrangement = Arrangement.SpaceBetween,
                            verticalAlignment = Alignment.CenterVertically,
                        ) {
                            Text(
                                text = "WEB MOTION RECORDING",
                                color = CockpitColors.Muted,
                                fontSize = 10.sp,
                                fontWeight = FontWeight.SemiBold,
                                letterSpacing = 0.7.sp,
                            )
                            CockpitActionButton(
                                text = "Open motion history",
                                onClick = {
                                    openBrowserError = null
                                    val intent = Intent(Intent.ACTION_VIEW, Uri.parse(webMapUrl)).apply {
                                        addCategory(Intent.CATEGORY_BROWSABLE)
                                    }
                                    val launched = runCatching {
                                        context.startActivity(intent)
                                    }.isSuccess
                                    if (!launched) {
                                        openBrowserError = "No browser available to open $webMapUrl"
                                    }
                                },
                            )
                        }
                        Text(
                            text = "Opens /map in your browser. Choose Activity → Recent motion to export dock traces.",
                            color = CockpitColors.Muted,
                            fontSize = 11.sp,
                        )
                        openBrowserError?.let { err ->
                            Text(
                                text = err,
                                color = CockpitColors.Warn,
                                fontSize = 11.sp,
                            )
                        }
                    }
                }
            }

            Text(
                text = "RECENT EVENTS (${journal?.events?.size ?: 0})",
                fontSize = 11.sp,
                fontWeight = FontWeight.SemiBold,
                letterSpacing = 0.8.sp,
                color = CockpitColors.Muted,
            )

            val events = journal?.events.orEmpty().reversed().take(40)
            if (events.isEmpty()) {
                Text(
                    text = "No activity events in this window.",
                    color = CockpitColors.Muted,
                    fontSize = 12.sp,
                )
            } else {
                Column(
                    modifier = Modifier
                        .fillMaxWidth()
                        .clip(RoundedCornerShape(8.dp))
                        .background(CockpitColors.LogBg)
                        .padding(8.dp),
                    verticalArrangement = Arrangement.spacedBy(5.dp),
                ) {
                    for (ev in events) {
                        val ts = if (ev.atMs > 0L) timeFmt.format(Date(ev.atMs)) else "--"
                        val coord = if (ev.hasCoordinates) {
                            " (${"%.2f".format(Locale.US, ev.xMm!! / 1000f)}, ${"%.2f".format(Locale.US, ev.yMm!! / 1000f)}m)"
                        } else {
                            " (position uncertain)"
                        }
                        Text(
                            text = "$ts [${ev.kind}]$coord ${ev.detail}",
                            color = if (ev.kind in listOf("stall", "stuck", "blocked", "cliff", "error")) CockpitColors.Warn else CockpitColors.Text,
                            fontSize = 11.sp,
                            fontFamily = FontFamily.Monospace,
                            lineHeight = 15.sp,
                        )
                    }
                }
            }
        }
    }
}

@Composable
private fun DiagTile(
    label: String,
    value: String,
    modifier: Modifier = Modifier,
    warn: Boolean = false,
) {
    Surface(
        modifier = modifier,
        shape = RoundedCornerShape(7.dp),
        color = CockpitColors.PanelInner,
        border = BorderStroke(1.dp, if (warn) CockpitColors.Warn else CockpitColors.BorderSubtle),
    ) {
        Column(modifier = Modifier.padding(horizontal = 8.dp, vertical = 6.dp)) {
            Text(text = label, fontSize = 10.sp, color = CockpitColors.Muted)
            Text(
                text = value,
                fontSize = 12.sp,
                fontWeight = FontWeight.SemiBold,
                fontFamily = FontFamily.Monospace,
                color = if (warn) CockpitColors.Warn else CockpitColors.Text,
                maxLines = 1,
            )
        }
    }
}

private fun landmarkKindColor(kind: String): Color = when (kind.lowercase(Locale.US)) {
    "dock" -> CockpitColors.Accent
    "hazard" -> CockpitColors.Danger
    else -> CockpitColors.Blue
}

@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun RangeSurveyCard(
    survey: SurveyResponse?,
    visibleTrips: List<io.github.esko997.vectorbrain.protocol.SurveyTrip>,
    rangeSurveySupported: Boolean,
    loading: Boolean,
    error: String?,
    showOnMap: Boolean,
    onlyRepeated: Boolean,
    onlyMeasuredTrips: Boolean,
    forwardOffsetMm: Float,
    allPointsCount: Int,
    visiblePoints: List<ProjectedRangePoint>,
    selectedPointId: String?,
    selectedTripId: Long?,
    onToggleShowOnMap: () -> Unit,
    onRefresh: () -> Unit,
    onToggleOnlyRepeated: (Boolean) -> Unit,
    onToggleOnlyMeasuredTrips: (Boolean) -> Unit,
    onAdjustOffset: (Float) -> Unit,
    onResetOffset: () -> Unit,
    onStepPoint: (Int) -> Unit,
    onSelectTrip: (Long) -> Unit,
) {
    val timeFmt = remember { SimpleDateFormat("MM-dd HH:mm:ss", Locale.getDefault()) }
    val allTrips = survey?.survey?.trips.orEmpty()
    val selectedPoint = visiblePoints.firstOrNull { it.id == selectedPointId }

    Surface(
        shape = RoundedCornerShape(12.dp),
        color = CockpitColors.Panel,
        border = BorderStroke(1.dp, CockpitColors.Border),
        modifier = Modifier.fillMaxWidth(),
    ) {
        Column(
            modifier = Modifier.padding(10.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    text = "RANGE SURVEY (READ-ONLY)",
                    fontSize = 11.sp,
                    fontWeight = FontWeight.SemiBold,
                    letterSpacing = 0.8.sp,
                    color = CockpitColors.Muted,
                )
                Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                    CockpitActionButton(
                        text = if (showOnMap) "Overlay: ON" else "Overlay: OFF",
                        active = showOnMap,
                        enabled = rangeSurveySupported,
                        onClick = onToggleShowOnMap,
                    )
                    CockpitActionButton(
                        text = if (loading) "..." else "Refresh",
                        enabled = rangeSurveySupported && !loading,
                        onClick = onRefresh,
                    )
                }
            }

            if (!rangeSurveySupported) {
                Text(
                    text = "This server does not advertise features.range_survey yet.",
                    color = CockpitColors.Muted,
                    fontSize = 12.sp,
                )
                return@Column
            }

            Text(
                text = "Read-only proximity observations. Display offset and endpoints never modify routes, Go To, or the navigation grid.",
                color = CockpitColors.Muted,
                fontSize = 11.sp,
            )

            error?.let { err ->
                Text(
                    text = err,
                    color = CockpitColors.Warn,
                    fontSize = 11.sp,
                    fontFamily = FontFamily.Monospace,
                )
            }

            // Optional endpoint filters & display offset controls
            Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Checkbox(
                        checked = onlyRepeated,
                        onCheckedChange = onToggleOnlyRepeated,
                        colors = CheckboxDefaults.colors(
                            checkedColor = CockpitColors.Accent,
                            uncheckedColor = CockpitColors.Muted,
                            checkmarkColor = CockpitColors.Bg,
                        ),
                    )
                    Text(
                        text = "Only repeated points (≥2 trips within 30 mm)",
                        color = CockpitColors.Text,
                        fontSize = 12.sp,
                    )
                }
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Checkbox(
                        checked = onlyMeasuredTrips,
                        onCheckedChange = onToggleOnlyMeasuredTrips,
                        colors = CheckboxDefaults.colors(
                            checkedColor = CockpitColors.Accent,
                            uncheckedColor = CockpitColors.Muted,
                            checkmarkColor = CockpitColors.Bg,
                        ),
                    )
                    Text(
                        text = "Measured trips only (keeps all-window repeat counts)",
                        color = CockpitColors.Text,
                        fontSize = 12.sp,
                    )
                }
            }

            FlowRow(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(6.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                StatusPill(
                    text = "Display offset: ${forwardOffsetMm.toInt()} mm",
                    tone = if (forwardOffsetMm != 0f) PillTone.Warn else PillTone.Neutral,
                )
                CockpitActionButton(text = "-10", onClick = { onAdjustOffset(-10f) })
                CockpitActionButton(text = "0 mm", active = forwardOffsetMm == 0f, onClick = onResetOffset)
                CockpitActionButton(text = "+10", onClick = { onAdjustOffset(10f) })
                CockpitActionButton(
                    text = "Prev",
                    enabled = visiblePoints.isNotEmpty(),
                    onClick = { onStepPoint(-1) },
                )
                CockpitActionButton(
                    text = "Next",
                    enabled = visiblePoints.isNotEmpty(),
                    onClick = { onStepPoint(1) },
                )
            }

            val summaryText = if (allPointsCount > 0) {
                val tripLabel = if (onlyMeasuredTrips) {
                    "${visibleTrips.size}/${allTrips.size} measured trips"
                } else if (allTrips.size == 1) {
                    "1 trip"
                } else {
                    "${allTrips.size} trips"
                }
                val filterNote = if (selectedTripId != null) " · trip #$selectedTripId" else ""
                "${visiblePoints.size} of $allPointsCount views · $tripLabel · epoch #${survey?.epoch ?: "--"} (${survey?.window ?: "--"})$filterNote"
            } else {
                "No qualifying ranges in this window. A trip needs a steady start on the charger."
            }
            Text(
                text = summaryText,
                color = CockpitColors.Muted,
                fontSize = 11.sp,
                fontFamily = FontFamily.Monospace,
            )

            // Selected range endpoint inspector
            if (selectedPoint != null) {
                val r = selectedPoint.view
                val ts = if (r.atMs > 0L) timeFmt.format(Date(r.atMs)) else "--"
                val tripPlural = if (selectedPoint.tripsWithin30Mm == 1) "trip" else "trips"
                Surface(
                    shape = RoundedCornerShape(8.dp),
                    color = CockpitColors.PanelInner,
                    border = BorderStroke(1.dp, CockpitColors.HazardPurple),
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    Column(
                        modifier = Modifier.padding(8.dp),
                        verticalArrangement = Arrangement.spacedBy(3.dp),
                    ) {
                        Text(
                            text = "SELECTED VIEW · Trip #${selectedPoint.tripId} · $ts",
                            color = CockpitColors.Text,
                            fontSize = 11.sp,
                            fontWeight = FontWeight.SemiBold,
                            fontFamily = FontFamily.Monospace,
                        )
                        Text(
                            text = "Measured ${r.rangeMm} mm · ${selectedPoint.tripsWithin30Mm} $tripPlural within 30 mm (comparison radius, not accuracy)",
                            color = CockpitColors.Accent,
                            fontSize = 11.sp,
                        )
                        Text(
                            text = "Endpoint (${"%.2f".format(Locale.US, selectedPoint.endpointXMm / 1000f)}, ${"%.2f".format(Locale.US, selectedPoint.endpointYMm / 1000f)}) m · ${r.samples} samples · spread ${r.spreadMm} mm",
                            color = CockpitColors.Muted,
                            fontSize = 11.sp,
                            fontFamily = FontFamily.Monospace,
                        )
                        Text(
                            text = "Sensor: sigma ${r.sigmaMm} mm · sig ${r.signalRateMcps} mcps · spads ${r.spadCount} · amb ${r.ambient}",
                            color = CockpitColors.Muted,
                            fontSize = 10.sp,
                            fontFamily = FontFamily.Monospace,
                        )
                    }
                }
            }

            // Trips & Return Quality Inspection (supports optional c45fa23 trip.status)
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    text = if (onlyMeasuredTrips) {
                        "TRIPS & POSE AT FIRST CONTACT (${visibleTrips.size}/${allTrips.size})"
                    } else {
                        "TRIPS & POSE AT FIRST CONTACT (${visibleTrips.size})"
                    },
                    fontSize = 11.sp,
                    fontWeight = FontWeight.SemiBold,
                    letterSpacing = 0.8.sp,
                    color = CockpitColors.Muted,
                )
                if (selectedTripId != null) {
                    CockpitActionButton(
                        text = "Show All Trips",
                        onClick = { onSelectTrip(selectedTripId) },
                    )
                }
            }

            if (visibleTrips.isEmpty()) {
                Text(
                    text = if (onlyMeasuredTrips && allTrips.isNotEmpty()) {
                        "No trips with settled contact offset in this window."
                    } else {
                        "No retained survey trips in this window."
                    },
                    color = CockpitColors.Muted,
                    fontSize = 12.sp,
                )
            } else {
                Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    for (trip in visibleTrips.reversed()) {
                        val summary = SurveyLogic.summarizeTrip(trip)
                        val isSelected = selectedTripId == trip.id
                        val badgeText = when (summary.state) {
                            TripReturnState.Measured -> "MEASURED"
                            TripReturnState.Interrupted -> "INTERRUPTED"
                            TripReturnState.Pending -> "PENDING"
                            TripReturnState.Unknown -> "UNKNOWN"
                        }
                        val badgeTone = when (summary.state) {
                            TripReturnState.Measured -> PillTone.Neutral
                            TripReturnState.Interrupted -> PillTone.Warn
                            TripReturnState.Pending -> PillTone.Neutral
                            TripReturnState.Unknown -> PillTone.Neutral
                        }
                        Surface(
                            onClick = { onSelectTrip(trip.id) },
                            shape = RoundedCornerShape(8.dp),
                            color = CockpitColors.PanelInner,
                            border = BorderStroke(
                                1.dp,
                                if (isSelected) CockpitColors.Blue else CockpitColors.BorderSubtle,
                            ),
                            modifier = Modifier.fillMaxWidth(),
                        ) {
                            Column(
                                modifier = Modifier.padding(8.dp),
                                verticalArrangement = Arrangement.spacedBy(3.dp),
                            ) {
                                Row(
                                    modifier = Modifier.fillMaxWidth(),
                                    horizontalArrangement = Arrangement.SpaceBetween,
                                    verticalAlignment = Alignment.CenterVertically,
                                ) {
                                    val depText = summary.departedMs?.let { " · ${timeFmt.format(Date(it))}" } ?: ""
                                    Text(
                                        text = "Trip #${summary.tripId} (${summary.viewCount} views)$depText",
                                        color = CockpitColors.Text,
                                        fontSize = 12.sp,
                                        fontWeight = FontWeight.SemiBold,
                                        fontFamily = FontFamily.Monospace,
                                    )
                                    StatusPill(text = badgeText, tone = badgeTone)
                                }
                                Text(
                                    text = summary.headline,
                                    color = when (summary.state) {
                                        TripReturnState.Interrupted -> CockpitColors.Warn
                                        TripReturnState.Measured -> CockpitColors.Text
                                        else -> CockpitColors.Muted
                                    },
                                    fontSize = 11.sp,
                                    fontFamily = FontFamily.Monospace,
                                )
                                Text(
                                    text = summary.detail,
                                    color = CockpitColors.Muted,
                                    fontSize = 10.sp,
                                )
                            }
                        }
                    }
                }
            }
        }
    }
}
