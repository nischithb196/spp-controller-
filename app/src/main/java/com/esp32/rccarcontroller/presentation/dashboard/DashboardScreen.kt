package com.esp32.rccarcontroller.presentation.dashboard

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.shadow
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.esp32.rccarcontroller.domain.model.SystemMode
import com.esp32.rccarcontroller.presentation.dashboard.components.ControlButton
import com.esp32.rccarcontroller.presentation.dashboard.components.Crimson
import com.esp32.rccarcontroller.presentation.dashboard.components.CyberBg
import com.esp32.rccarcontroller.presentation.dashboard.components.Electric
import com.esp32.rccarcontroller.presentation.dashboard.components.Forest
import com.esp32.rccarcontroller.presentation.dashboard.components.HoldButton
import com.esp32.rccarcontroller.presentation.dashboard.components.ModeDrawer
import com.esp32.rccarcontroller.presentation.dashboard.components.MutedMint
import com.esp32.rccarcontroller.presentation.dashboard.components.Outline
import com.esp32.rccarcontroller.presentation.dashboard.components.SpringJoystick
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.SharedFlow

/** Landscape controller HUD. It keeps the two stick zones at 28% / 28% with a 44% telemetry core. */
@Composable
fun DashboardScreen(
    state: DashboardUiState,
    events: SharedFlow<String>,
    onThrottleInput: (Float) -> Unit,
    onSteeringInput: (Float) -> Unit,
    onHorn: (Boolean) -> Unit,
    onCalibrate: () -> Unit,
    onToggleHeadlight1: () -> Unit,
    onToggleHeadlight2: () -> Unit,
    onToggleParkingLight: () -> Unit,
    onToggleHazardLight: () -> Unit,
    onToggleDrawer: () -> Unit,
    onSelectMode: (SystemMode) -> Unit,
    onCancelRth: () -> Unit,
    onSettings: () -> Unit,
    onOpenConnection: () -> Unit = {}
) {
    var alert by remember { mutableStateOf<String?>(null) }
    LaunchedEffect(events) {
        events.collect { message ->
            alert = message
            delay(3_000)
            if (alert == message) alert = null
        }
    }
    Box(Modifier.fillMaxSize().background(CyberBg)) {
        DashboardTelemetryBar(state, onOpenConnection, onToggleHeadlight1, onToggleHeadlight2, onToggleParkingLight, onToggleHazardLight, onSettings)
        Row(
            Modifier.fillMaxSize().padding(top = 56.dp, bottom = 27.dp, start = 12.dp, end = 12.dp),
            verticalAlignment = Alignment.CenterVertically
        ) {
            StickZone(Modifier.weight(.28f), vertical = true, label = "THROTTLE", onInput = onThrottleInput, onRelease = { onThrottleInput(0f) }, onAction = { onHorn(true) }, onActionRelease = { onHorn(false) })
            CentralModePanel(state, onCancelRth, Modifier.weight(.44f).fillMaxHeight())
            StickZone(Modifier.weight(.28f), vertical = false, label = "STEERING", onInput = onSteeringInput, onRelease = { onSteeringInput(0f) }, onAction = onCalibrate, onActionRelease = {}, alignEnd = true)
        }
        ModeDrawer(state.isDrawerExpanded, state.activeMode.ordinal, onToggleDrawer, { index -> onSelectMode(SystemMode.entries[index]) }, Modifier.align(Alignment.BottomCenter))
        alert?.let { HudAlert(it, Modifier.align(Alignment.Center)) }
    }
}

@Composable
private fun StickZone(
    modifier: Modifier, vertical: Boolean, label: String, onInput: (Float) -> Unit, onRelease: () -> Unit,
    onAction: () -> Unit, onActionRelease: () -> Unit, alignEnd: Boolean = false
) {
    Column(
        modifier,
        horizontalAlignment = if (alignEnd) Alignment.End else Alignment.Start,
        verticalArrangement = Arrangement.Center
    ) {
        if (vertical) HoldButton("HORN") { pressed -> if (pressed) onAction() else onActionRelease() }
        else ControlButton("CAL", onClick = onAction)
        Spacer(Modifier.height(12.dp))
        Text(label, color = MutedMint, fontSize = 9.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black)
        Spacer(Modifier.height(8.dp))
        SpringJoystick(vertical = vertical, modifier = Modifier.testTag(if (vertical) "throttle_joystick" else "steering_joystick"), onInput = onInput, onRelease = onRelease)
    }
}

@Composable
private fun DashboardTelemetryBar(
    state: DashboardUiState,
    onOpenConnection: () -> Unit,
    onToggleHeadlight1: () -> Unit,
    onToggleHeadlight2: () -> Unit,
    onToggleParkingLight: () -> Unit,
    onToggleHazardLight: () -> Unit,
    onSettings: () -> Unit
) {
    Surface(Modifier.fillMaxWidth().height(56.dp), color = Forest) {
        Row(Modifier.fillMaxSize().padding(horizontal = 14.dp), horizontalArrangement = Arrangement.SpaceBetween, verticalAlignment = Alignment.CenterVertically) {
            Row(horizontalArrangement = Arrangement.spacedBy(7.dp), verticalAlignment = Alignment.CenterVertically) {
                ControlButton("BT", onClick = onOpenConnection)
                ControlButton("L1", state.headlightLevel1, onClick = onToggleHeadlight1)
                ControlButton("P", state.parkingLight, onClick = onToggleParkingLight)
                ControlButton("!", state.hazardLight, hazard = true, onClick = onToggleHazardLight)
                PayloadPill("⇄ ${state.lastSentCommand}")
            }
            Row(horizontalArrangement = Arrangement.spacedBy(7.dp), verticalAlignment = Alignment.CenterVertically) {
                TelemetryPill("▮ ${state.telemetry.batteryPercent}%   ⌁ ${state.telemetry.speedKmh} Km/h")
                ControlButton("L2", state.headlightLevel2, onClick = onToggleHeadlight2)
                ControlButton("☰", onClick = onSettings)
            }
        }
    }
}

@Composable
private fun PayloadPill(text: String) {
    Surface(shape = RoundedCornerShape(20.dp), color = Forest, border = androidx.compose.foundation.BorderStroke(.5.dp, Electric.copy(alpha = .55f))) {
        Text(text, Modifier.padding(horizontal = 12.dp, vertical = 7.dp), color = Crimson, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black, fontSize = 14.sp)
    }
}

@Composable
private fun TelemetryPill(text: String) {
    Surface(shape = RoundedCornerShape(20.dp), color = Forest, border = androidx.compose.foundation.BorderStroke(.5.dp, Outline)) {
        Text(text, Modifier.padding(horizontal = 12.dp, vertical = 7.dp), color = Color.White, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold, fontSize = 12.sp)
    }
}

@Composable
private fun CentralModePanel(state: DashboardUiState, onCancelRth: () -> Unit, modifier: Modifier = Modifier) {
    Box(modifier, contentAlignment = Alignment.Center) {
        when (state.activeMode) {
            SystemMode.MANUAL -> if (state.telemetry.speedKmh > 0) SpeedGauge(state.telemetry.speedKmh)
            SystemMode.AUTO_EXPLORE -> RadarPanel(state.telemetry.obstacleDistanceCm)
            SystemMode.HAND_FOLLOW -> TargetPanel(state.telemetry.isTrackingTarget)
            SystemMode.RTH -> RthPanel(state.telemetry.rthDistanceMeters, onCancelRth)
        }
    }
}

@Composable
private fun RadarPanel(distance: Float) {
    Box(Modifier.size(180.dp), contentAlignment = Alignment.Center) {
        Canvas(Modifier.fillMaxSize()) {
            val center = center
            listOf(.22f, .44f, .66f).forEach { ratio -> drawCircle(Electric.copy(alpha = .20f), size.minDimension * ratio, center, style = Stroke(1.dp.toPx())) }
            drawLine(Electric.copy(alpha = .7f), center, Offset(size.width * .82f, size.height * .2f), 2.dp.toPx())
            drawCircle(Electric, 4.dp.toPx(), Offset(size.width * .72f, size.height * .32f))
        }
        Column(horizontalAlignment = Alignment.CenterHorizontally) {
            Text("RADAR", color = Electric, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black, fontSize = 12.sp)
            Text(if (distance >= 0f) "${distance.toInt()} cm" else "CLEAR", color = Color.White, fontFamily = FontFamily.Monospace, fontSize = 11.sp)
        }
    }
}

@Composable
private fun TargetPanel(tracking: Boolean) {
    val tint = if (tracking) Electric else Crimson
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Canvas(Modifier.size(116.dp)) {
            val w = size.width; val h = size.height; val l = 26.dp.toPx()
            listOf(Offset.Zero to Offset(l, 0f), Offset.Zero to Offset(0f, l), Offset(w, 0f) to Offset(w - l, 0f), Offset(w, 0f) to Offset(w, l), Offset(0f, h) to Offset(l, h), Offset(0f, h) to Offset(0f, h - l), Offset(w, h) to Offset(w - l, h), Offset(w, h) to Offset(w, h - l)).forEach { drawLine(tint, it.first, it.second, 3.dp.toPx()) }
            drawCircle(tint.copy(.5f), 15.dp.toPx(), center, style = Stroke(1.dp.toPx()))
        }
        Text(if (tracking) "TRACKING ACTIVE" else "TARGET LOST", color = tint, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black, fontSize = 11.sp)
    }
}

@Composable
private fun RthPanel(distance: Float, onCancelRth: () -> Unit) {
    Surface(shape = RoundedCornerShape(14.dp), color = Forest.copy(.92f), border = androidx.compose.foundation.BorderStroke(1.dp, Color(0xFF9C27B0))) {
        Column(Modifier.padding(18.dp), horizontalAlignment = Alignment.CenterHorizontally) {
            Text("RETURN TO HOME", color = Color(0xFFCE93D8), fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black)
            Spacer(Modifier.height(6.dp))
            Text("${"%.1f".format(distance)} m REMAINING", color = Color.White, fontFamily = FontFamily.Monospace, fontSize = 11.sp)
            Spacer(Modifier.height(12.dp))
            Button(onClick = onCancelRth, colors = ButtonDefaults.buttonColors(containerColor = Crimson)) { Text("CANCEL RTH", color = Color.White, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black) }
        }
    }
}

@Composable
private fun SpeedGauge(speed: Int) {
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Canvas(Modifier.size(104.dp)) {
            drawArc(Electric.copy(alpha = .18f), 135f, 270f, false, style = Stroke(4.dp.toPx(), cap = StrokeCap.Round))
            drawArc(Electric, 135f, 270f * (speed / 99f).coerceIn(0f, 1f), false, style = Stroke(4.dp.toPx(), cap = StrokeCap.Round))
        }
        Text("$speed", color = Color.White, fontSize = 26.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black)
        Text("KM/H", color = MutedMint, fontSize = 9.sp, fontFamily = FontFamily.Monospace)
    }
}

@Composable
private fun HudAlert(message: String, modifier: Modifier) {
    Surface(modifier.width(340.dp).shadow(16.dp, RoundedCornerShape(18.dp)), shape = RoundedCornerShape(18.dp), color = Color(0xFFE50909)) {
        Row(Modifier.padding(horizontal = 20.dp, vertical = 16.dp), verticalAlignment = Alignment.CenterVertically) {
            Text("!", color = Color(0xFFE50909), modifier = Modifier.background(Color.White, RoundedCornerShape(50)).padding(horizontal = 12.dp, vertical = 5.dp), fontWeight = FontWeight.Black)
            Spacer(Modifier.width(16.dp))
            Column {
                Text("ERROR", color = Color.White, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black, letterSpacing = .1.sp)
                Text(message, color = Color.White, fontWeight = FontWeight.Bold, fontSize = 14.sp, maxLines = 2, textAlign = TextAlign.Start)
            }
        }
    }
}
