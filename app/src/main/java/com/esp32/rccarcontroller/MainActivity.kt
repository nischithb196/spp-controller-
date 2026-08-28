package com.esp32.rccarcontroller

import androidx.activity.compose.setContent
import android.Manifest
import android.content.Intent
import android.content.pm.ActivityInfo
import android.content.pm.PackageManager
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.provider.Settings
import androidx.activity.ComponentActivity
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.enableEdgeToEdge
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.ui.platform.LocalContext
import androidx.core.content.ContextCompat
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.compose.LifecycleEventEffect
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.lifecycle.viewmodel.compose.viewModel
import com.esp32.rccarcontroller.di.AppModule
import com.esp32.rccarcontroller.di.AppViewModelFactory
import com.esp32.rccarcontroller.domain.model.ConnectionState
import com.esp32.rccarcontroller.presentation.connection.ConnectionScreen
import com.esp32.rccarcontroller.presentation.connection.ConnectionViewModel
import com.esp32.rccarcontroller.presentation.connection.PermissionUiState
import com.esp32.rccarcontroller.presentation.dashboard.DashboardScreen
import com.esp32.rccarcontroller.presentation.dashboard.DashboardViewModel
import com.esp32.rccarcontroller.presentation.settings.SettingsScreen
import com.esp32.rccarcontroller.presentation.settings.SettingsViewModel

class MainActivity : ComponentActivity() {
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()
        setContent { ControllerApp() }
    }
}

@Composable
private fun ControllerApp() {
    val activity = LocalContext.current as ComponentActivity
    val module = remember { AppModule.from(activity.applicationContext) }
    val connectionViewModel: ConnectionViewModel = viewModel(factory = AppViewModelFactory { ConnectionViewModel(module.vehicleRepository, module.userPreferencesRepository) })
    val dashboardViewModel: DashboardViewModel = viewModel(factory = AppViewModelFactory { DashboardViewModel(module.vehicleRepository, module.userPreferencesRepository) })
    val settingsViewModel: SettingsViewModel = viewModel(factory = AppViewModelFactory { SettingsViewModel(module.userPreferencesRepository) })
    val connectionState by connectionViewModel.uiState.collectAsStateWithLifecycle()
    val permissionState by connectionViewModel.permissionState.collectAsStateWithLifecycle()
    val dashboardState by dashboardViewModel.uiState.collectAsStateWithLifecycle()
    val settings by settingsViewModel.settings.collectAsStateWithLifecycle()
    val requiredPermissions = remember { bluetoothPermissionsForCurrentSdk() }
    val permissionLauncher = rememberLauncherForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) { results ->
        val granted = requiredPermissions.all { results[it] == true || ContextCompat.checkSelfPermission(activity, it) == PackageManager.PERMISSION_GRANTED }
        val rationale = requiredPermissions.any { activity.shouldShowRequestPermissionRationale(it) }
        connectionViewModel.onPermissionResult(granted, rationale)
    }

    var connectionPanelOpen by rememberSaveable { mutableStateOf(false) }
    LaunchedEffect(connectionPanelOpen) {
        if (connectionPanelOpen) connectionViewModel.requestPermissions()
    }
    LaunchedEffect(permissionState, connectionPanelOpen) {
        if (connectionPanelOpen && permissionState == PermissionUiState.Requesting) permissionLauncher.launch(requiredPermissions)
    }
    LaunchedEffect(connectionState.connectionState) {
        if (connectionState.connectionState is ConnectionState.Connected) connectionPanelOpen = false
    }
    LifecycleEventEffect(Lifecycle.Event.ON_RESUME) {
        connectionViewModel.refreshPermissionState(requiredPermissions.all { ContextCompat.checkSelfPermission(activity, it) == PackageManager.PERMISSION_GRANTED })
    }

    MaterialTheme(colorScheme = darkColorScheme()) {
        activity.requestedOrientation = ActivityInfo.SCREEN_ORIENTATION_LANDSCAPE
        DashboardScreen(
            state = dashboardState,
            events = dashboardViewModel.eventFlow,
            onThrottleInput = dashboardViewModel::processThrottleInput,
            onSteeringInput = dashboardViewModel::processSteeringInput,
            onHorn = dashboardViewModel::setHorn,
            onCalibrate = dashboardViewModel::calibrate,
            onToggleHeadlight1 = dashboardViewModel::toggleHeadlight1,
            onToggleHeadlight2 = dashboardViewModel::toggleHeadlight2,
            onToggleParkingLight = dashboardViewModel::toggleParkingLight,
            onToggleHazardLight = dashboardViewModel::toggleHazardLight,
            onToggleDrawer = dashboardViewModel::toggleDrawer,
            onSelectMode = dashboardViewModel::setSystemMode,
            onCancelRth = dashboardViewModel::cancelRth,
            onSettings = dashboardViewModel::openSettings,
            onOpenConnection = { connectionPanelOpen = true }
        )
        if (connectionPanelOpen) {
            ConnectionScreen(
                state = connectionState,
                permissionState = permissionState,
                onConnect = connectionViewModel::connect,
                onToggleDiscovery = connectionViewModel::toggleDiscovery,
                onAutoConnectChanged = connectionViewModel::setAutoConnect,
                onRequestPermissions = connectionViewModel::requestPermissions,
                onOpenApplicationSettings = { openApplicationSettings(activity) },
                onClose = { connectionPanelOpen = false }
            )
        }
        if (dashboardState.isSettingsOpen) SettingsScreen(settings, settingsViewModel::update, dashboardViewModel::closeSettings)
    }
}

private fun bluetoothPermissionsForCurrentSdk(): Array<String> = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
    arrayOf(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT)
} else {
    arrayOf(Manifest.permission.ACCESS_FINE_LOCATION)
}

private fun openApplicationSettings(activity: ComponentActivity) {
    val intent = Intent(Settings.ACTION_APPLICATION_DETAILS_SETTINGS, Uri.fromParts("package", activity.packageName, null))
    activity.startActivity(intent)
}
