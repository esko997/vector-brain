package io.github.esko997.vectorbrain.ui.components

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.OutlinedTextFieldDefaults
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.esko997.vectorbrain.protocol.StatusResponse
import io.github.esko997.vectorbrain.ui.theme.CockpitColors
import kotlinx.coroutines.launch

@OptIn(ExperimentalLayoutApi::class)
@Composable
fun ServerSettingsDialog(
    currentUrl: String,
    recentUrls: List<String>,
    onProbe: suspend (String) -> Result<StatusResponse>,
    onSave: (String) -> Unit,
    onDismiss: () -> Unit,
) {
    var draft by remember(currentUrl) { mutableStateOf(currentUrl) }
    var probeStatus by remember { mutableStateOf<String?>(null) }
    var probeOk by remember { mutableStateOf(false) }
    var probing by remember { mutableStateOf(false) }
    val scope = rememberCoroutineScope()

    AlertDialog(
        onDismissRequest = onDismiss,
        containerColor = CockpitColors.Panel,
        title = {
            Text(
                text = "Vector Brain Server",
                color = CockpitColors.Text,
                fontWeight = FontWeight.SemiBold,
            )
        },
        text = {
            Column(verticalArrangement = Arrangement.spacedBy(10.dp)) {
                Text(
                    text = "Point to your LAN or Tailscale vector-brain HTTP endpoint (same host as the web cockpit).",
                    color = CockpitColors.Muted,
                    fontSize = 12.sp,
                )
                OutlinedTextField(
                    value = draft,
                    onValueChange = {
                        draft = it
                        probeStatus = null
                    },
                    label = { Text("Server URL", fontSize = 12.sp) },
                    placeholder = { Text("http://192.168.1.100:8765", fontSize = 12.sp) },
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

                if (recentUrls.isNotEmpty()) {
                    Text("Recent endpoints:", fontSize = 11.sp, color = CockpitColors.Muted)
                    FlowRow(
                        horizontalArrangement = Arrangement.spacedBy(6.dp),
                        verticalArrangement = Arrangement.spacedBy(6.dp),
                    ) {
                        for (url in recentUrls) {
                            CockpitActionButton(
                                text = url.removePrefix("http://").removePrefix("https://"),
                                active = draft.trim().trimEnd('/') == url,
                                onClick = { draft = url },
                            )
                        }
                    }
                }

                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    CockpitActionButton(
                        text = if (probing) "Testing..." else "Test Connection",
                        enabled = !probing && draft.isNotBlank(),
                        onClick = {
                            probing = true
                            probeStatus = null
                            scope.launch {
                                val res = onProbe(draft)
                                probing = false
                                res.onSuccess { st ->
                                    probeOk = true
                                    probeStatus = if (st.robot.connected) {
                                        "Connected! Vector ESN ${st.robot.esn} (${st.mode})"
                                    } else {
                                        "Server reachable (robot offline, mode=${st.mode})"
                                    }
                                }.onFailure { err ->
                                    probeOk = false
                                    probeStatus = "Failed: ${err.message}"
                                }
                            }
                        },
                    )
                }

                probeStatus?.let { msg ->
                    Surface(
                        shape = RoundedCornerShape(7.dp),
                        color = if (probeOk) CockpitColors.AccentContainer else CockpitColors.DangerContainer,
                        border = BorderStroke(
                            1.dp,
                            if (probeOk) CockpitColors.AccentBorder else CockpitColors.DangerBorder,
                        ),
                        modifier = Modifier.fillMaxWidth(),
                    ) {
                        Text(
                            text = msg,
                            color = if (probeOk) CockpitColors.Accent else CockpitColors.Danger,
                            fontSize = 11.sp,
                            fontFamily = FontFamily.Monospace,
                            modifier = Modifier.padding(8.dp),
                        )
                    }
                }
            }
        },
        confirmButton = {
            CockpitActionButton(
                text = "Save & Connect",
                primary = true,
                enabled = draft.isNotBlank(),
                onClick = { onSave(draft) },
            )
        },
        dismissButton = {
            TextButton(onClick = onDismiss) {
                Text("Cancel", color = CockpitColors.Muted)
            }
        },
    )
}
