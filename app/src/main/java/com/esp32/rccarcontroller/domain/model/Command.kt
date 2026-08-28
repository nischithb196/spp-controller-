package com.esp32.rccarcontroller.domain.model

sealed class Command(open val payload: String) {
    data class Mode(val mode: SystemMode) : Command(mode.commandPayload)
    data class Movement(val throttle: Int, val steering: Int) : Command(movementPayload(throttle, steering))
    data class Hardware(override val payload: String) : Command(payload)
    data object Stop : Command("BRAKE")

    companion object {
        fun movementPayload(throttle: Int, steering: Int): String {
            val drive = throttle.coerceIn(-99, 99)
            // Full-scale steering is needed for a reliable zero-throttle tank turn.
            val turn = steering.coerceIn(-100, 100)
            return "MOVE,$drive,$turn"
        }
    }
}
