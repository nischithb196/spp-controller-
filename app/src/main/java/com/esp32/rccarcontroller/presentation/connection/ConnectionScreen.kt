package com.esp32.rccarcontroller.presentation.connection

import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Switch
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.esp32.rccarcontroller.domain.model.BluetoothDeviceInfo
import com.esp32.rccarcontroller.domain.model.ConnectionState
import com.esp32.rccarcontroller.presentation.dashboard.components.CyberBg
import com.esp32.rccarcontroller.presentation.dashboard.components.Electric
import com.esp32.rccarcontroller.presentation.dashboard.components.Forest
import com.esp32.rccarcontroller.presentation.dashboard.components.MutedMint

/** Stateless renderer: Android permission launch and all state ownership live above this layer. */
@Composable
fun ConnectionScreen(
    state: ConnectionUiState,
    permissionState: PermissionUiState,
    onConnect: (BluetoothDeviceInfo) -> Unit,
    onToggleDiscovery: () -> Unit,
    onAutoConnectChanged: (Boolean) -> Unit,
    onRequestPermissions: () -> Unit,
    onOpenApplicationSettings: () -> Unit,
    onClose: () -> Unit = {}
) {
    Box(Modifier.fillMaxSize().background(Color.Black.copy(alpha = .38f))) {
        Surface(Modifier.width(340.dp).fillMaxHeight(), color = Forest, shape = RoundedCornerShape(topEnd = 22.dp, bottomEnd = 22.dp)) {
            Column(Modifier.fillMaxSize().padding(20.dp)) {
                Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween, verticalAlignment = Alignment.CenterVertically) {
                    Column {
                        Text("LINK CONSOLE", color = Color.White, fontFamily = FontFamily.Monospace, fontSize = 18.sp, fontWeight = FontWeight.Black)
                        Text("BLUETOOTH CLASSIC", color = MutedMint, fontFamily = FontFamily.Monospace, fontSize = 10.sp)
                    }
                    Text("×", color = Electric, fontSize = 34.sp, modifier = Modifier.clickable(onClick = onClose))
                }
                Spacer(Modifier.height(14.dp))
                when (permissionState) {
                    PermissionUiState.Granted -> DeviceContent(state, onConnect, onToggleDiscovery, onAutoConnectChanged)
                    PermissionUiState.Idle, PermissionUiState.Requesting -> PermissionContent("BLUETOOTH ACCESS REQUIRED", "Checking permissions before device discovery.", "GRANT BLUETOOTH ACCESS", onRequestPermissions)
                    PermissionUiState.NeedsRationale -> PermissionContent("DISCOVERY NEEDS ACCESS", "Bluetooth access is required to find and control your ESP32 vehicle.", "GRANT PERMISSIONS", onRequestPermissions)
                    PermissionUiState.PermanentlyDenied -> PermissionContent("PERMISSIONS BLOCKED", "Enable Bluetooth permissions in Android settings, then return here.", "OPEN APP SETTINGS", onOpenApplicationSettings)
                }
            }
        }
    }
}

@Composable
private fun PermissionContent(title: String, detail: String, action: String, onAction: () -> Unit) {
    Column(Modifier.fillMaxSize(), verticalArrangement = Arrangement.Center) {
        Text(title, color = Electric, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black, fontSize = 15.sp)
        Spacer(Modifier.height(12.dp))
        Text(detail, color = MutedMint, fontSize = 14.sp)
        Spacer(Modifier.height(20.dp))
        Button(onClick = onAction, modifier = Modifier.fillMaxWidth(), colors = ButtonDefaults.buttonColors(containerColor = Electric, contentColor = CyberBg)) {
            Text(action, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black)
        }
    }
}

@Composable
private fun DeviceContent(
    state: ConnectionUiState,
    onConnect: (BluetoothDeviceInfo) -> Unit,
    onToggleDiscovery: () -> Unit,
    onAutoConnectChanged: (Boolean) -> Unit
) {
    Column(Modifier.fillMaxSize()) {
        Text(if (state.scanning) "DISCOVERY ACTIVE" else "PAIRED DEVICES", color = Electric, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black, fontSize = 12.sp)
        DeviceList(state.pairedDevices, state.discoveredDevices, onConnect, Modifier.weight(1f))
        Row(verticalAlignment = Alignment.CenterVertically) {
            Switch(checked = state.autoConnect, onCheckedChange = onAutoConnectChanged)
            Spacer(Modifier.width(8.dp))
            Text("AUTO-CONNECT ON LAUNCH", color = MutedMint, fontFamily = FontFamily.Monospace, fontSize = 11.sp)
        }
        Spacer(Modifier.height(10.dp))
        Button(onClick = onToggleDiscovery, modifier = Modifier.fillMaxWidth(), colors = ButtonDefaults.buttonColors(containerColor = Electric, contentColor = CyberBg)) {
            Text(if (state.scanning) "STOP DISCOVERY" else "DISCOVER DEVICES", fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black)
        }
        if (state.connectionState is ConnectionState.Connecting) {
            Text("CONNECTING...", color = Electric, fontFamily = FontFamily.Monospace, fontSize = 12.sp, modifier = Modifier.padding(top = 10.dp))
        }
        if (state.connectionState is ConnectionState.Error) {
            Text((state.connectionState as ConnectionState.Error).message, color = MaterialTheme.colorScheme.error, fontSize = 12.sp, modifier = Modifier.padding(top = 10.dp))
        }
    }
}

@Composable
private fun DeviceList(
    pairedDevices: List<BluetoothDeviceInfo>,
    discoveredDevices: List<BluetoothDeviceInfo>,
    onConnect: (BluetoothDeviceInfo) -> Unit,
    modifier: Modifier
) {
    LazyColumn(modifier.fillMaxWidth()) {
        items(pairedDevices, key = { "paired-${it.macAddress}" }) { DeviceRow(it, onConnect) }
        if (discoveredDevices.isNotEmpty()) {
            item { Text("DISCOVERED DEVICES", color = Electric, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black, fontSize = 12.sp, modifier = Modifier.padding(top = 12.dp, bottom = 4.dp)) }
            items(discoveredDevices, key = { "discovered-${it.macAddress}" }) { DeviceRow(it, onConnect) }
        }
    }
}

@Composable
private fun DeviceRow(device: BluetoothDeviceInfo, onConnect: (BluetoothDeviceInfo) -> Unit) {
    Row(Modifier.fillMaxWidth().clickable { onConnect(device) }.padding(vertical = 12.dp, horizontal = 6.dp), verticalAlignment = Alignment.CenterVertically) {
        Text("BT", color = Electric, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Black)
        Spacer(Modifier.width(12.dp))
        Column(Modifier.weight(1f)) {
            Text(device.name, color = Color.White, fontWeight = FontWeight.Bold)
            Text(device.macAddress, color = MutedMint, fontFamily = FontFamily.Monospace, fontSize = 12.sp)
        }
        Text("CONNECT", color = Electric, fontFamily = FontFamily.Monospace, fontSize = 10.sp, fontWeight = FontWeight.Black)
    }
}
