package com.esp32.rccarcontroller.data.bluetooth

import com.esp32.rccarcontroller.domain.model.TelemetryState
import org.junit.Assert.assertEquals
import org.junit.Test

class TelemetryParserTest {
    private val parser = TelemetryParser()

    @Test fun `parses valid telemetry frames`() {
        var state = TelemetryState()
        state = parser.parse("BAT:85,SPD:20", state)
        assertEquals(85, state.batteryPercent)
        assertEquals(20, state.speedKmh)
        state = parser.parse("OBS:42.5", state)
        assertEquals(42.5f, state.obstacleDistanceCm)
        state = parser.parse("TRK:1,DIST:30.0", state)
        assertEquals(true, state.isTrackingTarget)
        assertEquals(30f, state.obstacleDistanceCm)
        state = parser.parse("RTH:12.4", state)
        assertEquals(12.4f, state.rthDistanceMeters)
    }

    @Test fun `handles truncated or corrupt byte fragments`() {
        val previous = TelemetryState(batteryPercent = 65, speedKmh = 17, obstacleDistanceCm = 9f)
        val truncatedBattery = parser.parse("BAT:80,SP", previous)
        assertEquals(80, truncatedBattery.batteryPercent)
        assertEquals(17, truncatedBattery.speedKmh)
        assertEquals(9f, parser.parse("OBS:", truncatedBattery).obstacleDistanceCm)
        assertEquals("Unknown ESP32 error", parser.parse("ERR:", previous).errorMessage)
    }
}
