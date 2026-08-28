package com.esp32.rccarcontroller.data.bluetooth

import com.esp32.rccarcontroller.domain.model.TelemetryState

/** Converts one newline-delimited SPP frame into immutable telemetry state. */
class TelemetryParser {
    fun parseLine(rawLine: String, currentState: TelemetryState): TelemetryState {
        val line = rawLine.trim()
        if (line.isEmpty()) return currentState
        var state = currentState.copy(rawLastReceived = line)
        try {
            when {
                line.startsWith("BAT:", ignoreCase = true) -> state = decodeBatteryAndSpeed(line, state)
                line.startsWith("OBS:", ignoreCase = true) -> line.substringAfter(':').trim().toFloatOrNull()?.let { state = state.copy(obstacleDistanceCm = it.coerceAtLeast(0f)) }
                line.startsWith("TRK:", ignoreCase = true) -> state = decodeTracking(line, state)
                line.startsWith("RTH:", ignoreCase = true) -> line.substringAfter(':').trim().toFloatOrNull()?.let { state = state.copy(rthDistanceMeters = it.coerceAtLeast(0f)) }
                line.startsWith("ERR:", ignoreCase = true) -> state = state.copy(errorMessage = line.substringAfter(':').trim().ifBlank { "Unknown ESP32 error" })
            }
        } catch (_: Exception) {
            // Malformed frame fragments are ignored; subsequent valid frames recover state.
        }
        return state
    }

    fun parse(line: String, previous: TelemetryState): TelemetryState = parseLine(line, previous)

    private fun decodeBatteryAndSpeed(line: String, current: TelemetryState): TelemetryState {
        var battery = current.batteryPercent
        var speed = current.speedKmh
        line.split(',').forEach { token ->
            val pair = token.split(':', limit = 2)
            if (pair.size != 2) return@forEach
            when (pair[0].trim().uppercase()) {
                "BAT" -> pair[1].trim().toIntOrNull()?.let { battery = it.coerceIn(0, 100) }
                "SPD" -> pair[1].trim().toIntOrNull()?.let { speed = it.coerceIn(0, 99) }
            }
        }
        return current.copy(batteryPercent = battery, speedKmh = speed)
    }

    private fun decodeTracking(line: String, current: TelemetryState): TelemetryState {
        var tracking = current.isTrackingTarget
        var distance = current.obstacleDistanceCm
        line.split(',').forEach { token ->
            val pair = token.split(':', limit = 2)
            if (pair.size != 2) return@forEach
            when (pair[0].trim().uppercase()) {
                "TRK" -> tracking = pair[1].trim() == "1"
                "DIST" -> pair[1].trim().toFloatOrNull()?.let { distance = it.coerceAtLeast(0f) }
            }
        }
        return current.copy(isTrackingTarget = tracking, obstacleDistanceCm = distance)
    }
}
