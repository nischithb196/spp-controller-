package com.esp32.rccarcontroller.domain.model

data class BluetoothDeviceInfo(
    val name: String,
    val macAddress: String,
    val rssi: Int? = null,
    val isBonded: Boolean = false
)
