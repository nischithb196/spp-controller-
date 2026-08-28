package com.esp32.rccarcontroller.domain.model

sealed class ConnectionState {
    data object Disconnected : ConnectionState()
    data object Connecting : ConnectionState()
    data class Connected(val deviceName: String, val macAddress: String) : ConnectionState()
    data class Error(val message: String) : ConnectionState()
}
