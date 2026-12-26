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
import androidx.compose.ui.text.withStyle
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.esko997.vectorbrain.protocol.CapabilitiesResponse
import io.github.esko997.vectorbrain.protocol.LogEntry
import io.github.esko997.vectorbrain.ui.theme.CockpitColors
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

@OptIn(ExperimentalLayoutApi::class)
@Composable
fun AutonomyAndVoiceCard(
    currentMode: String,
    capabilities: CapabilitiesResponse,
    askingInFlight: Boolean,
    lastReply: String?,
    onSetMode: (String) -> Unit,
    onAsk: (String) -> Unit,
    onSay: (String) -> Unit,
    modifier: Modifier = Modifier,
) {
    var prompt by remember { mutableStateOf("") }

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
