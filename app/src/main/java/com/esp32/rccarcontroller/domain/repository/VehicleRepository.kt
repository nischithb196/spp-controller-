package com.esp32.rccarcontroller.domain.repository

import com.esp32.rccarcontroller.domain.model.BluetoothDeviceInfo
import com.esp32.rccarcontroller.domain.model.Command
import com.esp32.rccarcontroller.domain.model.ConnectionState
import com.esp32.rccarcontroller.domain.model.TelemetryState
import kotlinx.coroutines.flow.Flow

interface VehicleRepository {
    fun observeTelemetry(): Flow<TelemetryState>
    fun observeConnectionState(): Flow<ConnectionState>
    fun observePairedDevices(): Flow<List<BluetoothDeviceInfo>>
    fun observeDiscoveredDevices(): Flow<List<BluetoothDeviceInfo>>
    fun observeScanning(): Flow<Boolean>
    suspend fun connect(device: BluetoothDeviceInfo)
    suspend fun disconnect()
    fun startDiscovery()
    fun stopDiscovery()
    fun sendCommand(command: Command)
    fun sendThrottledCommand(command: Command)
}
