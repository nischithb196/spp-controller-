package com.esp32.rccarcontroller.presentation.dashboard.components

import androidx.compose.animation.AnimatedVisibility
import androidx.compose.animation.expandVertically
import androidx.compose.animation.fadeIn
import androidx.compose.animation.fadeOut
import androidx.compose.animation.shrinkVertically
import androidx.compose.animation.core.Animatable
import androidx.compose.animation.core.FastOutSlowInEasing
import androidx.compose.animation.core.VectorConverter
import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.KeyboardArrowDown
import androidx.compose.material.icons.filled.KeyboardArrowLeft
import androidx.compose.material.icons.filled.KeyboardArrowRight
import androidx.compose.material.icons.filled.KeyboardArrowUp
import androidx.compose.material3.Icon
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.draw.shadow
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.graphicsLayer
import androidx.compose.ui.input.pointer.PointerId
import androidx.compose.ui.input.pointer.changedToUpIgnoreConsumed
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalHapticFeedback
import androidx.compose.ui.hapticfeedback.HapticFeedbackType
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlinx.coroutines.launch

val CyberBg = Color(0xFF000000)
val Forest = Color(0xFF0B1E16)
val Well = Color(0xFF142E23)
val Electric = Color(0xFF00E676)
val Crimson = Color(0xFFFF3366)
val MutedMint = Color(0xFF80A896)
val Outline = Color(0x3300E676)

/** A compact tactical control used in the two top clusters. */
@Composable
fun ControlButton(label: String, active: Boolean = false, hazard: Boolean = false, onClick: () -> Unit) {
    val haptic = LocalHapticFeedback.current
    val fill = when {
        active && hazard -> Crimson
        active -> Electric
        else -> Forest
    }
    Surface(
        Modifier.size(40.dp).shadow(7.dp, CircleShape, ambientColor = Electric.copy(.25f), spotColor = Electric.copy(.25f)).clickable {
            haptic.performHapticFeedback(HapticFeedbackType.TextHandleMove)
            onClick()
        },
        shape = CircleShape,
        color = fill,
        border = BorderStroke(1.dp, Outline)
    ) {
        Box(contentAlignment = Alignment.Center) {
            Text(label, color = if (active) CyberBg else Color.White.copy(alpha = .86f), fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black, fontSize = 11.sp)
        }
    }
}

@Composable
fun HoldButton(label: String, onPressed: (Boolean) -> Unit) {
    Surface(Modifier.size(40.dp).pointerInput(Unit) {
        awaitEachGesture {
            val down = awaitFirstDown(requireUnconsumed = false)
            onPressed(true)
            while (true) {
                val change = awaitPointerEvent().changes.firstOrNull { it.id == down.id } ?: break
                if (change.changedToUpIgnoreConsumed()) break
            }
            onPressed(false)
        }
    }, shape = CircleShape, color = Forest, border = BorderStroke(1.dp, Outline)) {
        Box(contentAlignment = Alignment.Center) { Text(label, color = Color.White, fontSize = 9.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black) }
    }
}

/**
 * A one-axis stick with physical-looking radial illumination. Its pointer scope is intentionally
 * independent so throttle and steering can be dragged at the same time.
 */
@Composable
fun SpringJoystick(vertical: Boolean, modifier: Modifier = Modifier, onInput: (Float) -> Unit, onRelease: () -> Unit) {
    val scope = rememberCoroutineScope()
    val haptic = LocalHapticFeedback.current
    val knob = remember { Animatable(Offset.Zero, Offset.VectorConverter) }
    val sendInput by rememberUpdatedState(onInput)
    val sendRelease by rememberUpdatedState(onRelease)
    val arrows = if (vertical) "VERT" else "HORIZ"
    Box(
        modifier.size(140.dp)
            .shadow(15.dp, CircleShape, ambientColor = Electric.copy(.50f), spotColor = Electric.copy(.42f))
            .clip(CircleShape)
            .background(Brush.radialGradient(0.0f to Electric.copy(alpha = .35f), .52f to Color(0xFF07120D), 1f to Color(0xFF030A07)))
            .border(2.dp, Electric.copy(alpha = .78f), CircleShape)
            .pointerInput(vertical) {
                awaitEachGesture {
                    val pointer: PointerId = awaitFirstDown(requireUnconsumed = false).id
                    var outsideDeadzone = false
                    do {
                        val event = awaitPointerEvent()
                        val change = event.changes.firstOrNull { it.id == pointer } ?: break
                        val radius = minOf(size.width, size.height) / 2f
                        val raw = if (vertical) radius - change.position.y else change.position.x - radius
                        val normalized = (raw / radius).coerceIn(-1f, 1f)
                        val nowOutside = kotlin.math.abs(normalized) > .1f
                        if (nowOutside != outsideDeadzone) haptic.performHapticFeedback(HapticFeedbackType.TextHandleMove)
                        outsideDeadzone = nowOutside
                        val offset = if (vertical) Offset(0f, -normalized * radius * .6f) else Offset(normalized * radius * .6f, 0f)
                        scope.launch { knob.snapTo(offset) }
                        sendInput(normalized)
                        change.consume()
                        if (change.changedToUpIgnoreConsumed()) break
                    } while (true)
                    sendRelease()
                    scope.launch { knob.animateTo(Offset.Zero, animationSpec = androidx.compose.animation.core.tween(150, easing = FastOutSlowInEasing)) }
                }
            },
        contentAlignment = Alignment.Center
    ) {
        Canvas(Modifier.fillMaxSize()) {
            val mid = minOf(size.width, size.height) / 2f
            if (vertical) drawLine(Outline, Offset(size.width * .14f, mid), Offset(size.width * .86f, mid), 1.dp.toPx())
            else drawLine(Outline, Offset(mid, size.height * .14f), Offset(mid, size.height * .86f), 1.dp.toPx())
        }
        if (vertical) {
            Icon(Icons.Filled.KeyboardArrowUp, "Forward", Modifier.align(Alignment.TopCenter).padding(top = 16.dp).size(34.dp), tint = Color.White)
            Icon(Icons.Filled.KeyboardArrowDown, "Reverse", Modifier.align(Alignment.BottomCenter).padding(bottom = 16.dp).size(34.dp), tint = Color.White)
        } else {
            Icon(Icons.Filled.KeyboardArrowLeft, "Left", Modifier.align(Alignment.CenterStart).padding(start = 14.dp).size(34.dp), tint = Color.White)
            Icon(Icons.Filled.KeyboardArrowRight, "Right", Modifier.align(Alignment.CenterEnd).padding(end = 14.dp).size(34.dp), tint = Color.White)
        }
        Surface(
            Modifier.size(54.dp).graphicsLayer { translationX = knob.value.x; translationY = knob.value.y },
            shape = CircleShape,
            color = Color.White,
            border = BorderStroke(1.dp, Electric.copy(.5f))
        ) {
            Box(contentAlignment = Alignment.Center) {
                Text(arrows, color = Well, fontFamily = FontFamily.Monospace, fontSize = 8.sp, fontWeight = FontWeight.Black)
            }
        }
    }
}

@Composable
fun ModeDrawer(expanded: Boolean, activeIndex: Int, onToggle: () -> Unit, onSelect: (Int) -> Unit, modifier: Modifier = Modifier) {
    val haptic = LocalHapticFeedback.current
    val accents = listOf(Electric, Color(0xFFFF9800), Color(0xFF2196F3), Color(0xFF9C27B0))
    val names = listOf("MANUAL", "EXPLORE", "FOLLOW", "RTH")
    Column(modifier, horizontalAlignment = Alignment.CenterHorizontally) {
        AnimatedVisibility(expanded, enter = expandVertically() + fadeIn(), exit = shrinkVertically() + fadeOut()) {
            Surface(color = Forest, shape = RoundedCornerShape(topStart = 14.dp, topEnd = 14.dp), border = BorderStroke(1.dp, Outline)) {
                Row(Modifier.padding(horizontal = 8.dp, vertical = 6.dp), horizontalArrangement = Arrangement.spacedBy(7.dp)) {
                    names.forEachIndexed { index, name ->
                        val accent = accents[index]
                        val active = index == activeIndex
                        Column(
                            Modifier.width(90.dp).clip(RoundedCornerShape(8.dp))
                                .background(if (active) accent.copy(alpha = .25f) else Well)
                                .border(1.dp, if (active) accent else Outline, RoundedCornerShape(8.dp))
                                .clickable { haptic.performHapticFeedback(HapticFeedbackType.TextHandleMove); onSelect(index) }
                                .padding(vertical = 6.dp),
                            horizontalAlignment = Alignment.CenterHorizontally
                        ) {
                            Text("F${index + 1}", color = accent, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black, fontSize = 10.sp)
                            Text(name, color = Color.White, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold, fontSize = 9.sp)
                            Text(if (active) "ACTIVE" else "READY", color = if (active) accent else MutedMint, fontFamily = FontFamily.Monospace, fontSize = 7.sp)
                        }
                    }
                }
            }
        }
        Surface(
            Modifier.size(width = 64.dp, height = 24.dp).clickable { haptic.performHapticFeedback(HapticFeedbackType.TextHandleMove); onToggle() },
            shape = RoundedCornerShape(topStart = 12.dp, topEnd = 12.dp), color = Forest, border = BorderStroke(1.dp, Outline)
        ) {
            Icon(if (expanded) Icons.Filled.KeyboardArrowDown else Icons.Filled.KeyboardArrowUp, if (expanded) "Collapse modes" else "Expand modes", tint = MutedMint, modifier = Modifier.padding(2.dp))
        }
    }
}
