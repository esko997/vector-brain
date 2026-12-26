package io.github.esko997.vectorbrain

import android.os.Bundle
import android.view.WindowManager
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.activity.viewModels
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import io.github.esko997.vectorbrain.ui.CockpitScreen
import io.github.esko997.vectorbrain.ui.CockpitViewModel
import io.github.esko997.vectorbrain.ui.theme.VectorCockpitTheme

class MainActivity : ComponentActivity() {
    private val viewModel: CockpitViewModel by viewModels()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)

        lifecycle.addObserver(
            LifecycleEventObserver { _, event ->
                when (event) {
                    Lifecycle.Event.ON_START -> viewModel.onForeground()
                    Lifecycle.Event.ON_PAUSE -> viewModel.stopDriveImmediate(emergency = false)
                    Lifecycle.Event.ON_STOP -> viewModel.onBackground()
                    else -> Unit
                }
            },
        )

        setContent {
            VectorCockpitTheme {
                CockpitScreen(viewModel = viewModel)
            }
        }
    }
}
