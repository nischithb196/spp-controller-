package com.esp32.rccarcontroller.presentation.dashboard

import androidx.lifecycle.ViewModel
import androidx.lifecycle.viewModelScope
import com.esp32.rccarcontroller.data.preferences.UserPreferencesSource
import com.esp32.rccarcontroller.domain.model.Command
import com.esp32.rccarcontroller.domain.model.SystemMode
import com.esp32.rccarcontroller.domain.repository.VehicleRepository
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.SharedFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.collect
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch
import kotlin.math.abs
import kotlin.math.roundToInt

class DashboardViewModel(
    private val vehicleRepository: VehicleRepository,
    private val preferencesRepository: UserPreferencesSource
) : ViewModel() {
    private val _uiState = MutableStateFlow(DashboardUiState())
    val uiState: StateFlow<DashboardUiState> = _uiState.asStateFlow()
    private val _eventFlow = MutableSharedFlow<String>(extraBufferCapacity = 4)
    val eventFlow: SharedFlow<String> = _eventFlow.asSharedFlow()
    private var lastReportedError: String? = null

    init {
        viewModelScope.launch { vehicleRepository.observeTelemetry().collect { telemetry ->
            _uiState.update { it.copy(telemetry = telemetry) }
            if (telemetry.errorMessage == null) lastReportedError = null
            else if (telemetry.errorMessage != lastReportedError) {
                lastReportedError = telemetry.errorMessage
                _eventFlow.emit(telemetry.errorMessage)
            }
        } }
        viewModelScope.launch { vehicleRepository.observeConnectionState().collect { status -> _uiState.update { it.copy(connectionState = status) } } }
        viewModelScope.launch { preferencesRepository.preferences.collect { preferences ->
            _uiState.update { it.copy(joystickDeadzone = preferences.joystickDeadzone, joystickSensitivity = preferences.joystickSensitivity) }
        } }
    }

    fun setSystemMode(mode: SystemMode) {
        _uiState.update { it.copy(activeMode = mode, lastSentCommand = mode.commandPayload) }
        vehicleRepository.sendCommand(Command.Mode(mode))
    }
    fun toggleDrawer() = _uiState.update { it.copy(isDrawerExpanded = !it.isDrawerExpanded) }
    fun openSettings() = _uiState.update { it.copy(isSettingsOpen = true) }
    fun closeSettings() = _uiState.update { it.copy(isSettingsOpen = false) }
    fun processJoystickInput(xNorm: Float, yNorm: Float) {
        val state = _uiState.value
        if (state.activeMode != SystemMode.MANUAL) return
        val command = calculateMovementCommand(xNorm, yNorm, state.joystickDeadzone, state.joystickSensitivity)
        if (command.payload != state.lastSentCommand) {
            _uiState.update { it.copy(lastSentCommand = command.payload) }
            vehicleRepository.sendThrottledCommand(command)
        }
    }
    private var throttleInput = 0f
    private var steeringInput = 0f
    fun processThrottleInput(value: Float) { throttleInput = value; processJoystickInput(steeringInput, throttleInput) }
    fun processSteeringInput(value: Float) { steeringInput = value; processJoystickInput(steeringInput, throttleInput) }
    fun stopDriving() { _uiState.update { it.copy(lastSentCommand = Command.Stop.payload) }; vehicleRepository.sendCommand(Command.Stop) }
    fun toggleHeadlight1() = toggleHardware({ it.headlightLevel1 }, { state, enabled -> state.copy(headlightLevel1 = enabled) }, 'U')
    fun toggleHeadlight2() = toggleHardware({ it.headlightLevel2 }, { state, enabled -> state.copy(headlightLevel2 = enabled) }, 'V')
    fun toggleParkingLight() = toggleHardware({ it.parkingLight }, { state, enabled -> state.copy(parkingLight = enabled) }, 'W')
    fun toggleHazardLight() = toggleHardware({ it.hazardLight }, { state, enabled -> state.copy(hazardLight = enabled) }, 'X')
    fun setHorn(active: Boolean) { sendHardware(if (active) "Y" else "y") }
    fun calibrate() { sendHardware("Z") }
    fun cancelRth() = setSystemMode(SystemMode.MANUAL)

    private fun toggleHardware(read: (DashboardUiState) -> Boolean, copy: (DashboardUiState, Boolean) -> DashboardUiState, code: Char) {
        val enabled = !read(_uiState.value)
        _uiState.update { copy(it, enabled).copy(lastSentCommand = if (enabled) code.toString() else code.lowercaseChar().toString()) }
        vehicleRepository.sendCommand(Command.Hardware(if (enabled) code.toString() else code.lowercaseChar().toString()))
    }
    private fun sendHardware(payload: String) { _uiState.update { it.copy(lastSentCommand = payload) }; vehicleRepository.sendCommand(Command.Hardware(payload)) }
    private fun calculateMovementCommand(x: Float, y: Float, deadzone: Float, sensitivity: Float): Command.Movement {
        val steering = normalize(x, deadzone, sensitivity, 100)
        val throttle = normalize(y, deadzone, sensitivity, 99)
        return Command.Movement(throttle, steering)
    }
    private fun normalize(value: Float, deadzone: Float, sensitivity: Float, max: Int): Int {
        val adjusted = (value * sensitivity).coerceIn(-1f, 1f)
        return if (abs(adjusted) < deadzone) 0 else (adjusted * max).roundToInt()
    }
}
