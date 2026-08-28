package com.esp32.rccarcontroller.domain.model

data class TelemetryState(
    val batteryPercent: Int = 100,
    val speedKmh: Int = 0,
    val obstacleDistanceCm: Float = -1f,
    val rthDistanceMeters: Float = 0f,
    val isTrackingTarget: Boolean = false,
    val rawLastReceived: String = "",
    val errorMessage: String? = null
)
