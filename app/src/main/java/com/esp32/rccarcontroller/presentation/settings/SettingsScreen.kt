package com.esp32.rccarcontroller.presentation.settings

import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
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
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Slider
import androidx.compose.material3.Surface
import androidx.compose.material3.Switch
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.esp32.rccarcontroller.data.preferences.UserPreferences
import com.esp32.rccarcontroller.presentation.dashboard.components.Electric
import com.esp32.rccarcontroller.presentation.dashboard.components.Forest
import com.esp32.rccarcontroller.presentation.dashboard.components.MutedMint
import com.esp32.rccarcontroller.presentation.dashboard.components.Outline
import com.esp32.rccarcontroller.presentation.dashboard.components.Well

/** Settings adopts the same left-console treatment as the Bluetooth device picker. */
@Composable
fun SettingsScreen(settings: UserPreferences, onUpdate: ((UserPreferences) -> UserPreferences) -> Unit, close: () -> Unit) {
    Box(Modifier.fillMaxSize().background(Color.Black.copy(alpha = .38f))) {
        Surface(Modifier.width(340.dp).fillMaxHeight(), color = Forest, shape = RoundedCornerShape(topEnd = 22.dp, bottomEnd = 22.dp)) {
            Column(Modifier.fillMaxSize().padding(20.dp)) {
                Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween, verticalAlignment = Alignment.CenterVertically) {
                    Column {
                        Text("GENERAL SETTINGS", color = Color.White, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black, fontSize = 17.sp)
                        Text("CONTROLLER RESPONSE", color = MutedMint, fontFamily = FontFamily.Monospace, fontSize = 10.sp)
                    }
                    Text("×", color = Electric, fontSize = 34.sp, modifier = Modifier.clickable(onClick = close))
                }
                Spacer(Modifier.height(16.dp))
                SettingCard("DEADZONE  ${(settings.joystickDeadzone * 100).toInt()}%") {
                    Slider(value = settings.joystickDeadzone, onValueChange = { value -> onUpdate { it.copy(joystickDeadzone = value) } }, valueRange = 0f..0.3f)
                }
                Spacer(Modifier.height(10.dp))
                SettingCard("SENSITIVITY  ${(settings.joystickSensitivity * 100).toInt()}%") {
                    Slider(value = settings.joystickSensitivity, onValueChange = { value -> onUpdate { it.copy(joystickSensitivity = value) } }, valueRange = .5f..1.5f)
                }
                Spacer(Modifier.height(10.dp))
                ToggleCard("HAPTIC FEEDBACK", settings.hapticsEnabled) { value -> onUpdate { it.copy(hapticsEnabled = value) } }
                Spacer(Modifier.height(10.dp))
                ToggleCard("APPEND NEWLINE", settings.appendNewline) { value -> onUpdate { it.copy(appendNewline = value) } }
            }
        }
    }
}

@Composable
private fun SettingCard(label: String, content: @Composable () -> Unit) {
    Surface(shape = RoundedCornerShape(10.dp), color = Well, border = androidx.compose.foundation.BorderStroke(1.dp, Outline)) {
        Column(Modifier.padding(horizontal = 14.dp, vertical = 8.dp)) {
            Text(label, color = Color.White, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold, fontSize = 11.sp)
            content()
        }
    }
}

@Composable
private fun ToggleCard(label: String, checked: Boolean, onChange: (Boolean) -> Unit) {
    Surface(shape = RoundedCornerShape(10.dp), color = Well, border = androidx.compose.foundation.BorderStroke(1.dp, Outline)) {
        Row(Modifier.fillMaxWidth().padding(horizontal = 14.dp, vertical = 8.dp), verticalAlignment = Alignment.CenterVertically) {
            Text(label, color = Color.White, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold, fontSize = 11.sp, modifier = Modifier.weight(1f))
            Switch(checked = checked, onCheckedChange = onChange)
        }
    }
}
