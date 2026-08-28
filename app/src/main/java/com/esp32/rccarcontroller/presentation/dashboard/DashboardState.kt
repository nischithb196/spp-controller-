package com.esp32.rccarcontroller.presentation.dashboard

import com.esp32.rccarcontroller.domain.model.ConnectionState
import com.esp32.rccarcontroller.domain.model.SystemMode
import com.esp32.rccarcontroller.domain.model.TelemetryState
import androidx.compose.runtime.Immutable

@Immutable
data class DashboardUiState(
    val connectionState: ConnectionState = ConnectionState.Disconnected,
    val activeMode: SystemMode = SystemMode.MANUAL,
    val telemetry: TelemetryState = TelemetryState(),
    val lastSentCommand: String = "BRAKE",
    val isDrawerExpanded: Boolean = false,
    val isSettingsOpen: Boolean = false,
    val headlightLevel1: Boolean = false,
    val headlightLevel2: Boolean = false,
    val parkingLight: Boolean = false,
    val hazardLight: Boolean = false,
    val joystickDeadzone: Float = .1f,
    val joystickSensitivity: Float = 1f
)
