package com.esp32.rccarcontroller.data.repository

import com.esp32.rccarcontroller.data.bluetooth.BluetoothDeviceManager
import com.esp32.rccarcontroller.data.bluetooth.BluetoothService
import com.esp32.rccarcontroller.data.bluetooth.TelemetryParser
import com.esp32.rccarcontroller.domain.model.BluetoothDeviceInfo
import com.esp32.rccarcontroller.domain.model.Command
import com.esp32.rccarcontroller.domain.model.ConnectionState
import com.esp32.rccarcontroller.domain.model.TelemetryState
import com.esp32.rccarcontroller.domain.repository.VehicleRepository
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.collect
import kotlinx.coroutines.launch

class VehicleRepositoryImpl(
    private val bluetoothService: BluetoothService,
    private val deviceManager: BluetoothDeviceManager,
    private val telemetryParser: TelemetryParser
) : VehicleRepository {
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.Default)
    private val _telemetry = MutableStateFlow(TelemetryState())
    private val telemetry: StateFlow<TelemetryState> = _telemetry.asStateFlow()

    init {
        scope.launch {
            bluetoothService.incomingLines.collect { line ->
                _telemetry.value = telemetryParser.parse(line, _telemetry.value)
            }
        }
    }
    override fun observeTelemetry(): Flow<TelemetryState> = telemetry
    override fun observeConnectionState(): Flow<ConnectionState> = bluetoothService.connectionState
    override fun observePairedDevices(): Flow<List<BluetoothDeviceInfo>> = deviceManager.pairedDevices
    override fun observeDiscoveredDevices(): Flow<List<BluetoothDeviceInfo>> = deviceManager.discoveredDevices
    override fun observeScanning(): Flow<Boolean> = deviceManager.isScanning
    override suspend fun connect(device: BluetoothDeviceInfo) = bluetoothService.connect(device.name, device.macAddress)
    override suspend fun disconnect() = bluetoothService.disconnect()
    override fun startDiscovery() = deviceManager.startDiscovery()
    override fun stopDiscovery() = deviceManager.stopDiscovery()
    override fun sendCommand(command: Command) = bluetoothService.enqueueCommand(command.payload)
    override fun sendThrottledCommand(command: Command) = bluetoothService.enqueueMovement(command.payload)
}
