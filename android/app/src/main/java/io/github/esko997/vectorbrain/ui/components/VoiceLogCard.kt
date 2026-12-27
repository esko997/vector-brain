package io.github.esko997.vectorbrain.ui.components

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.lazy.rememberLazyListState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardActions
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material3.Checkbox
import androidx.compose.material3.CheckboxDefaults
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.OutlinedTextFieldDefaults
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.text.SpanStyle
import androidx.compose.ui.text.buildAnnotatedString
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.ImeAction
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.withStyle
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.esko997.vectorbrain.data.RechargeDisplay
import io.github.esko997.vectorbrain.data.RechargeTone
import io.github.esko997.vectorbrain.data.ScheduleLogic
import io.github.esko997.vectorbrain.protocol.CapabilitiesResponse
import io.github.esko997.vectorbrain.protocol.DockStats
import io.github.esko997.vectorbrain.protocol.LogEntry
import io.github.esko997.vectorbrain.protocol.MappingSchedule
import io.github.esko997.vectorbrain.ui.theme.CockpitColors
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

@OptIn(ExperimentalLayoutApi::class)
@Composable
fun AutonomyAndVoiceCard(
    currentMode: String,
    capabilities: CapabilitiesResponse,
    schedule: MappingSchedule,
    dockStats: DockStats,
    mappingStorageIssue: String? = null,
    rechargeDisplay: RechargeDisplay? = null,
    askingInFlight: Boolean,
    lastReply: String?,
    onSetMode: (String) -> Unit,
    onToggleSchedule: () -> Unit,
    onSaveSchedule: (startHour: Int, endHour: Int, intervalMins: Int, maxRunMins: Int, silentNightMode: Boolean, shortSurvey: Boolean?, shortRequireTag: Boolean?) -> Unit,
    onAsk: (String) -> Unit,
    onSay: (String) -> Unit,
    modifier: Modifier = Modifier,
) {
    var prompt by remember { mutableStateOf("") }
    var editScheduleExpanded by remember { mutableStateOf(false) }
    var startHourDraft by remember { mutableStateOf(schedule.startHour.toString()) }
    var endHourDraft by remember { mutableStateOf(schedule.endHour.toString()) }
    var intervalDraft by remember { mutableStateOf(schedule.intervalMins.toString()) }
    var maxRunDraft by remember { mutableStateOf(schedule.maxRunMins.toString()) }
    var silentDraft by remember { mutableStateOf(schedule.silentNightMode) }
    var shortSurveyDraft by remember { mutableStateOf(schedule.isShortSurveyEnabled) }
    var shortRequireTagDraft by remember { mutableStateOf(schedule.isShortRequireTagEnabled) }

    // Keep editor drafts hydrated with server state whenever the editor isn't actively open
    LaunchedEffect(schedule, editScheduleExpanded) {
        if (!editScheduleExpanded) {
            startHourDraft = schedule.startHour.toString()
            endHourDraft = schedule.endHour.toString()
            intervalDraft = schedule.intervalMins.toString()
            maxRunDraft = schedule.maxRunMins.toString()
            silentDraft = schedule.silentNightMode
            shortSurveyDraft = schedule.isShortSurveyEnabled
            shortRequireTagDraft = schedule.isShortRequireTagEnabled
        }
    }

    Surface(
        modifier = modifier.fillMaxWidth(),
        shape = RoundedCornerShape(12.dp),
        color = CockpitColors.Panel,
        border = BorderStroke(1.dp, CockpitColors.Border),
    ) {
        Column(
            modifier = Modifier.padding(10.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp),
        ) {
            Text(
                text = "AUTONOMY MODES",
                fontSize = 11.sp,
                fontWeight = FontWeight.SemiBold,
                letterSpacing = 0.8.sp,
                color = CockpitColors.Muted,
            )
            FlowRow(
                horizontalArrangement = Arrangement.spacedBy(6.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                for (m in capabilities.modes) {
                    CockpitActionButton(
                        text = m.label,
                        primary = m.primary && currentMode != m.id,
                        active = currentMode == m.id,
                        onClick = { onSetMode(m.id) },
                    )
                }
            }

            if (capabilities.features.scheduledMapping || capabilities.features.dockStats) {
                val dockStageSuffix = if (dockStats.lastStage.isNotBlank()) " · ${dockStats.lastStage}" else ""
                val dockTone = when {
                    dockStats.lastResult == "failed" -> PillTone.Warn
                    dockStats.successes > 0 -> PillTone.Ok
                    else -> PillTone.Neutral
                }
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Text(
                        text = "SCHEDULED NIGHTLY MAPPING",
                        fontSize = 11.sp,
                        fontWeight = FontWeight.SemiBold,
                        letterSpacing = 0.8.sp,
                        color = CockpitColors.Muted,
                    )
                    StatusPill(
                        text = "Dock: ${dockStats.successes}/${dockStats.attempts}$dockStageSuffix",
                        tone = dockTone,
                    )
                }

                FlowRow(
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                    verticalArrangement = Arrangement.spacedBy(6.dp),
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    val toggleLabel = when {
                        schedule.isPaused -> "Auto Map: PAUSED"
                        schedule.enabled -> "Auto Map: ON"
                        else -> "Auto Map: OFF"
                    }
                    CockpitActionButton(
                        text = toggleLabel,
                        active = schedule.enabled && !schedule.isPaused,
                        danger = schedule.isPaused,
                        onClick = onToggleSchedule,
                    )
                    CockpitActionButton(
                        text = if (editScheduleExpanded) "Hide" else "Configure",
                        active = editScheduleExpanded,
                        onClick = { editScheduleExpanded = !editScheduleExpanded },
                    )
                    if (schedule.isShortSurveyEnabled) {
                        StatusPill(
                            text = "Short Survey (~44cm)",
                            tone = PillTone.Ok,
                        )
                        if (schedule.isShortRequireTagEnabled) {
                            StatusPill(
                                text = "Tag 0 Req",
                                tone = PillTone.Warn,
                            )
                        }
                    }
                }

                Text(
                    text = ScheduleLogic.formatSummaryLine(schedule, dockStats.activeRunScheduled),
                    fontSize = 11.sp,
                    fontFamily = FontFamily.Monospace,
                    color = if (dockStats.activeRunScheduled) CockpitColors.Accent else CockpitColors.Muted,
                )

                ScheduleLogic.normalizeStorageIssue(mappingStorageIssue)?.let { issue ->
                    Surface(
                        shape = RoundedCornerShape(7.dp),
                        color = CockpitColors.WarnContainer,
                        border = BorderStroke(1.dp, CockpitColors.Warn),
                        modifier = Modifier.fillMaxWidth(),
                    ) {
                        Text(
                            text = issue,
                            color = CockpitColors.Warn,
                            fontSize = 11.sp,
                            fontWeight = FontWeight.Medium,
                            modifier = Modifier.padding(horizontal = 8.dp, vertical = 6.dp),
                        )
                    }
                }

                rechargeDisplay?.let { rc ->
                    Surface(
                        shape = RoundedCornerShape(7.dp),
                        color = when (rc.tone) {
                            RechargeTone.Warn -> CockpitColors.WarnContainer
                            RechargeTone.Ok -> CockpitColors.AccentContainer
                            RechargeTone.Neutral -> CockpitColors.PanelInner
                        },
                        border = BorderStroke(
                            1.dp,
                            when (rc.tone) {
                                RechargeTone.Warn -> CockpitColors.Warn
                                RechargeTone.Ok -> CockpitColors.AccentBorder
                                RechargeTone.Neutral -> CockpitColors.BorderSubtle
                            },
                        ),
                        modifier = Modifier.fillMaxWidth(),
                    ) {
                        Text(
                            text = rc.message,
                            color = when (rc.tone) {
                                RechargeTone.Warn -> CockpitColors.Warn
                                RechargeTone.Ok -> CockpitColors.Accent
                                RechargeTone.Neutral -> CockpitColors.Text
                            },
                            fontSize = 11.sp,
                            modifier = Modifier.padding(horizontal = 8.dp, vertical = 6.dp),
                        )
                    }
                }

                if (editScheduleExpanded) {
                    Surface(
                        shape = RoundedCornerShape(8.dp),
                        color = CockpitColors.PanelInner,
                        border = BorderStroke(1.dp, CockpitColors.BorderSubtle),
                        modifier = Modifier.fillMaxWidth(),
                    ) {
                        Column(
                            modifier = Modifier.padding(8.dp),
                            verticalArrangement = Arrangement.spacedBy(8.dp),
                        ) {
                            Row(
                                modifier = Modifier.fillMaxWidth(),
                                horizontalArrangement = Arrangement.spacedBy(6.dp),
                            ) {
                                ScheduleNumberField("Start Hr", startHourDraft, { startHourDraft = it }, Modifier.weight(1f))
                                ScheduleNumberField("End Hr", endHourDraft, { endHourDraft = it }, Modifier.weight(1f))
                                ScheduleNumberField("Every (m)", intervalDraft, { intervalDraft = it }, Modifier.weight(1f))
                                ScheduleNumberField("Max (m)", maxRunDraft, { maxRunDraft = it }, Modifier.weight(1f))
                            }
                            if (ScheduleLogic.shouldShowShortSurveyOption(schedule)) {
                                Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
                                    Row(verticalAlignment = Alignment.CenterVertically) {
                                        Checkbox(
                                            checked = shortSurveyDraft,
                                            onCheckedChange = { shortSurveyDraft = it },
                                            colors = CheckboxDefaults.colors(
                                                checkedColor = CockpitColors.Accent,
                                                uncheckedColor = CockpitColors.Muted,
                                                checkmarkColor = CockpitColors.Bg,
                                            ),
                                        )
                                        Text(
                                            text = "Short survey (~44 cm outbound)",
                                            color = CockpitColors.Text,
                                            fontSize = 12.sp,
                                        )
                                    }
                                    Text(
                                        text = "After guarded charger departure (~44 cm or less), request home right away instead of roaming. Bounds the outbound leg only, not docking maneuvers. Saving preserves Auto Map on/off.",
                                        color = CockpitColors.Muted,
                                        fontSize = 11.sp,
                                        modifier = Modifier.padding(start = 12.dp),
                                    )
                                }
                            }
                            if (ScheduleLogic.shouldShowShortRequireTagOption(schedule, capabilities, shortSurveyDraft)) {
                                Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
                                    Row(verticalAlignment = Alignment.CenterVertically) {
                                        Checkbox(
                                            checked = shortRequireTagDraft,
                                            onCheckedChange = { shortRequireTagDraft = it },
                                            colors = CheckboxDefaults.colors(
                                                checkedColor = CockpitColors.Warn,
                                                uncheckedColor = CockpitColors.Muted,
                                                checkmarkColor = CockpitColors.Bg,
                                            ),
                                        )
                                        Text(
                                            text = "Require charger tag 0",
                                            color = CockpitColors.Text,
                                            fontSize = 12.sp,
                                        )
                                    }
                                    if (shortRequireTagDraft) {
                                        Text(
                                            text = "Short surveys only. Mount ID 0 above the charger. If a scan misses the tag, Vector stops away from power. Changes apply at the next launch.",
                                            color = CockpitColors.Warn,
                                            fontSize = 11.sp,
                                            modifier = Modifier.padding(start = 12.dp),
                                        )
                                    }
                                }
                            }
                            Row(
                                modifier = Modifier.fillMaxWidth(),
                                horizontalArrangement = Arrangement.SpaceBetween,
                                verticalAlignment = Alignment.CenterVertically,
                            ) {
                                Row(verticalAlignment = Alignment.CenterVertically) {
                                    Checkbox(
                                        checked = silentDraft,
                                        onCheckedChange = { silentDraft = it },
                                        colors = CheckboxDefaults.colors(
                                            checkedColor = CockpitColors.Accent,
                                            uncheckedColor = CockpitColors.Muted,
                                            checkmarkColor = CockpitColors.Bg,
                                        ),
                                    )
                                    Text(
                                        text = "Silent night mode",
                                        color = CockpitColors.Text,
                                        fontSize = 12.sp,
                                    )
                                }
                                CockpitActionButton(
                                    text = "Save Schedule",
                                    primary = true,
                                    onClick = {
                                        val sh = (startHourDraft.toIntOrNull() ?: schedule.startHour).coerceIn(0, 23)
                                        val eh = (endHourDraft.toIntOrNull() ?: schedule.endHour).coerceIn(0, 23)
                                        val iv = (intervalDraft.toIntOrNull() ?: schedule.intervalMins).coerceIn(20, 720)
                                        val mr = (maxRunDraft.toIntOrNull() ?: schedule.maxRunMins).coerceIn(2, 25)
                                        val ss = ScheduleLogic.shortSurveyValueToSave(schedule, shortSurveyDraft)
                                        val srt = ScheduleLogic.shortRequireTagValueToSave(schedule, capabilities, shortRequireTagDraft)
                                        onSaveSchedule(sh, eh, iv, mr, silentDraft, ss, srt)
                                        editScheduleExpanded = false
                                    },
                                )
                            }
                        }
                    }
                }
            }

            Text(
                text = "ASK / SPEAK AS VECTOR",
                fontSize = 11.sp,
                fontWeight = FontWeight.SemiBold,
                letterSpacing = 0.8.sp,
                color = CockpitColors.Muted,
            )
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(6.dp),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                OutlinedTextField(
                    value = prompt,
                    onValueChange = { prompt = it },
                    placeholder = { Text("Ask Vector (Familiar / LLM)...", fontSize = 12.sp, color = CockpitColors.Muted) },
                    singleLine = true,
                    keyboardOptions = KeyboardOptions(imeAction = ImeAction.Send),
                    keyboardActions = KeyboardActions(
                        onSend = {
                            if (prompt.isNotBlank()) {
                                onAsk(prompt)
                                prompt = ""
                            }
                        },
                    ),
                    colors = OutlinedTextFieldDefaults.colors(
                        focusedContainerColor = CockpitColors.PanelInner,
                        unfocusedContainerColor = CockpitColors.PanelInner,
                        focusedBorderColor = CockpitColors.Accent,
                        unfocusedBorderColor = CockpitColors.Border,
                        focusedTextColor = CockpitColors.Text,
                        unfocusedTextColor = CockpitColors.Text,
                    ),
                    modifier = Modifier.weight(1f),
                )
                CockpitActionButton(
                    text = if (askingInFlight) "..." else "Ask",
                    primary = true,
                    enabled = !askingInFlight && prompt.isNotBlank(),
                    onClick = {
                        onAsk(prompt)
                        prompt = ""
                    },
                )
                CockpitActionButton(
                    text = "Say",
                    enabled = prompt.isNotBlank(),
                    onClick = {
                        onSay(prompt)
                        prompt = ""
                    },
                )
            }
            if (!lastReply.isNullOrBlank()) {
                Surface(
                    shape = RoundedCornerShape(7.dp),
                    color = CockpitColors.PanelInner,
                    border = BorderStroke(1.dp, CockpitColors.BorderSubtle),
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    Text(
                        text = lastReply,
                        color = CockpitColors.Text,
                        fontSize = 12.sp,
                        modifier = Modifier.padding(8.dp),
                    )
                }
            }
        }
    }
}

@Composable
private fun ScheduleNumberField(
    label: String,
    value: String,
    onChange: (String) -> Unit,
    modifier: Modifier = Modifier,
) {
    OutlinedTextField(
        value = value,
        onValueChange = { next -> onChange(next.filter { it.isDigit() }.take(3)) },
        label = { Text(label, fontSize = 10.sp) },
        singleLine = true,
        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
        colors = OutlinedTextFieldDefaults.colors(
            focusedContainerColor = CockpitColors.Bg,
            unfocusedContainerColor = CockpitColors.Bg,
            focusedBorderColor = CockpitColors.Accent,
            unfocusedBorderColor = CockpitColors.Border,
            focusedTextColor = CockpitColors.Text,
            unfocusedTextColor = CockpitColors.Text,
        ),
        modifier = modifier,
    )
}

@OptIn(ExperimentalLayoutApi::class)
@Composable
fun EmotionsCard(
    capabilities: CapabilitiesResponse,
    onEmote: (emotion: String, chirp: String?) -> Unit,
    modifier: Modifier = Modifier,
) {
    Surface(
        modifier = modifier.fillMaxWidth(),
        shape = RoundedCornerShape(12.dp),
        color = CockpitColors.Panel,
        border = BorderStroke(1.dp, CockpitColors.Border),
    ) {
        Column(
            modifier = Modifier.padding(10.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Text(
                text = "EMOTIONS & CHIRPS",
                fontSize = 11.sp,
                fontWeight = FontWeight.SemiBold,
                letterSpacing = 0.8.sp,
                color = CockpitColors.Muted,
            )
            FlowRow(
                horizontalArrangement = Arrangement.spacedBy(6.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                for (em in capabilities.emotions) {
                    CockpitActionButton(
                        text = em.label,
                        onClick = { onEmote(em.id, em.chirp) },
                    )
                }
            }
        }
    }
}

@Composable
fun LogStreamCard(
    logs: List<LogEntry>,
    wsConnected: Boolean,
    listHeight: Dp = 200.dp,
    modifier: Modifier = Modifier,
) {
    val listState = rememberLazyListState()
    val formatter = remember { SimpleDateFormat("HH:mm:ss", Locale.getDefault()) }

    LaunchedEffect(logs.size) {
        if (logs.isNotEmpty()) {
            listState.animateScrollToItem(logs.lastIndex)
        }
    }

    Surface(
        modifier = modifier.fillMaxWidth(),
        shape = RoundedCornerShape(12.dp),
        color = CockpitColors.Panel,
        border = BorderStroke(1.dp, CockpitColors.Border),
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
                    text = "EVENT & CONVERSATION LOG",
                    fontSize = 11.sp,
                    fontWeight = FontWeight.SemiBold,
                    letterSpacing = 0.8.sp,
                    color = CockpitColors.Muted,
                )
                StatusPill(
                    text = if (wsConnected) "WS LIVE" else "WS SYNCING",
                    tone = if (wsConnected) PillTone.Ok else PillTone.Warn,
                )
            }

            LazyColumn(
                state = listState,
                modifier = Modifier
                    .fillMaxWidth()
                    .height(listHeight)
                    .clip(RoundedCornerShape(7.dp))
                    .background(CockpitColors.LogBg)
                    .padding(8.dp),
                verticalArrangement = Arrangement.spacedBy(3.dp),
            ) {
                items(logs) { entry ->
                    val ts = if (entry.tsMs > 0) formatter.format(Date(entry.tsMs)) else "--:--:--"
                    Text(
                        text = buildAnnotatedString {
                            withStyle(SpanStyle(color = CockpitColors.Muted.copy(alpha = 0.7f))) {
                                append("$ts ")
                            }
                            withStyle(SpanStyle(color = CockpitColors.Blue, fontWeight = FontWeight.SemiBold)) {
                                append("[${entry.kind}] ")
                            }
                            withStyle(SpanStyle(color = CockpitColors.Text)) {
                                append(entry.message)
                            }
                        },
                        fontFamily = FontFamily.Monospace,
                        fontSize = 11.sp,
                        lineHeight = 15.sp,
                    )
                }
            }
        }
    }
}
