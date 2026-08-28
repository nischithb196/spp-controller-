package com.esp32.rccarcontroller.data.bluetooth

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothManager
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import com.esp32.rccarcontroller.domain.model.BluetoothDeviceInfo
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update

class BluetoothDeviceManager(private val context: Context) {
    private val adapter: BluetoothAdapter? = context.getSystemService(BluetoothManager::class.java)?.adapter
    private val _pairedDevices = MutableStateFlow<List<BluetoothDeviceInfo>>(emptyList())
    val pairedDevices: StateFlow<List<BluetoothDeviceInfo>> = _pairedDevices.asStateFlow()
    private val _discoveredDevices = MutableStateFlow<List<BluetoothDeviceInfo>>(emptyList())
    val discoveredDevices: StateFlow<List<BluetoothDeviceInfo>> = _discoveredDevices.asStateFlow()
    private val _isScanning = MutableStateFlow(false)
    val isScanning: StateFlow<Boolean> = _isScanning.asStateFlow()
    private val receiver = object : BroadcastReceiver() {
        @SuppressLint("MissingPermission") override fun onReceive(receiverContext: Context, intent: Intent) {
            when (intent.action) {
                BluetoothDevice.ACTION_FOUND -> {
                    val device = intent.getParcelableExtra<BluetoothDevice>(BluetoothDevice.EXTRA_DEVICE) ?: return
                    val info = BluetoothDeviceInfo(device.name ?: "Unnamed device", device.address, intent.getShortExtra(BluetoothDevice.EXTRA_RSSI, Short.MIN_VALUE).takeUnless { it == Short.MIN_VALUE }?.toInt())
                    _discoveredDevices.update { current -> (current.filterNot { it.macAddress == info.macAddress } + info).sortedBy { it.name } }
                }
                BluetoothAdapter.ACTION_DISCOVERY_FINISHED -> _isScanning.value = false
            }
        }
    }

    init {
        context.registerReceiver(receiver, IntentFilter().apply { addAction(BluetoothDevice.ACTION_FOUND); addAction(BluetoothAdapter.ACTION_DISCOVERY_FINISHED) })
        refreshPairedDevices()
    }

    @SuppressLint("MissingPermission") fun refreshPairedDevices() {
        _pairedDevices.value = adapter?.bondedDevices.orEmpty().map { BluetoothDeviceInfo(it.name ?: "Unnamed device", it.address, isBonded = true) }.sortedBy { it.name }
    }
    @SuppressLint("MissingPermission") fun startDiscovery() { _discoveredDevices.value = emptyList(); adapter?.cancelDiscovery(); _isScanning.value = adapter?.startDiscovery() == true }
    @SuppressLint("MissingPermission") fun stopDiscovery() { adapter?.cancelDiscovery(); _isScanning.value = false }
    fun close() { stopDiscovery(); runCatching { context.unregisterReceiver(receiver) } }
}
