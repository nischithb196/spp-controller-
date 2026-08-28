package com.esp32.rccarcontroller.presentation.connection

import androidx.lifecycle.ViewModel
import androidx.lifecycle.viewModelScope
import androidx.compose.runtime.Immutable
import com.esp32.rccarcontroller.data.preferences.UserPreferencesRepository
import com.esp32.rccarcontroller.domain.model.BluetoothDeviceInfo
import com.esp32.rccarcontroller.domain.model.ConnectionState
import com.esp32.rccarcontroller.domain.repository.VehicleRepository
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.collect
import kotlinx.coroutines.flow.first
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch

@Immutable
data class ConnectionUiState(
    val connectionState: ConnectionState = ConnectionState.Disconnected,
    val pairedDevices: List<BluetoothDeviceInfo> = emptyList(),
    val discoveredDevices: List<BluetoothDeviceInfo> = emptyList(),
    val scanning: Boolean = false,
    val autoConnect: Boolean = false
)

@Immutable
sealed interface PermissionUiState {
    data object Idle : PermissionUiState
    data object Requesting : PermissionUiState
    data object Granted : PermissionUiState
    data object NeedsRationale : PermissionUiState
    data object PermanentlyDenied : PermissionUiState
}

class ConnectionViewModel(private val repository: VehicleRepository, private val preferences: UserPreferencesRepository) : ViewModel() {
    private val _uiState = MutableStateFlow(ConnectionUiState())
    val uiState: StateFlow<ConnectionUiState> = _uiState.asStateFlow()
    private val _permissionState = MutableStateFlow<PermissionUiState>(PermissionUiState.Idle)
    val permissionState: StateFlow<PermissionUiState> = _permissionState.asStateFlow()
    private var autoConnectAttempted = false
    init {
        viewModelScope.launch { repository.observeConnectionState().collect { _uiState.update { state -> state.copy(connectionState = it) } } }
        viewModelScope.launch { repository.observePairedDevices().collect { devices -> _uiState.update { state -> state.copy(pairedDevices = devices) }; autoConnectIfEligible() } }
        viewModelScope.launch { repository.observeDiscoveredDevices().collect { _uiState.update { state -> state.copy(discoveredDevices = it) } } }
        viewModelScope.launch { repository.observeScanning().collect { _uiState.update { state -> state.copy(scanning = it) } } }
        viewModelScope.launch { preferences.preferences.collect { preferences -> _uiState.update { state -> state.copy(autoConnect = preferences.autoConnect) }; autoConnectIfEligible() } }
    }
    fun connect(device: BluetoothDeviceInfo) = viewModelScope.launch { preferences.update { it.copy(savedMacAddress = device.macAddress) }; repository.connect(device) }
    fun toggleDiscovery() { if (_uiState.value.scanning) repository.stopDiscovery() else repository.startDiscovery() }
    fun setAutoConnect(enabled: Boolean) = viewModelScope.launch { preferences.update { it.copy(autoConnect = enabled) } }
    fun requestPermissions() { _permissionState.value = PermissionUiState.Requesting }
    fun onPermissionResult(allGranted: Boolean, showRationale: Boolean) {
        _permissionState.value = when {
            allGranted -> PermissionUiState.Granted
            showRationale -> PermissionUiState.NeedsRationale
            else -> PermissionUiState.PermanentlyDenied
        }
        if (allGranted) autoConnectIfEligible()
    }
    fun refreshPermissionState(allGranted: Boolean) {
        if (allGranted) {
            _permissionState.value = PermissionUiState.Granted
            autoConnectIfEligible()
        }
    }

    private fun autoConnectIfEligible() {
        if (autoConnectAttempted || !_uiState.value.autoConnect || _permissionState.value != PermissionUiState.Granted) return
        viewModelScope.launch {
            val savedMac = preferences.preferences.first().savedMacAddress ?: return@launch
            val device = _uiState.value.pairedDevices.firstOrNull { it.macAddress == savedMac } ?: return@launch
            autoConnectAttempted = true
            repository.connect(device)
        }
    }
}
