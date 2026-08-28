package com.esp32.rccarcontroller.presentation.dashboard

import com.esp32.rccarcontroller.data.preferences.UserPreferences
import com.esp32.rccarcontroller.data.preferences.UserPreferencesSource
import com.esp32.rccarcontroller.domain.model.BluetoothDeviceInfo
import com.esp32.rccarcontroller.domain.model.Command
import com.esp32.rccarcontroller.domain.model.ConnectionState
import com.esp32.rccarcontroller.domain.model.SystemMode
import com.esp32.rccarcontroller.domain.model.TelemetryState
import com.esp32.rccarcontroller.domain.repository.VehicleRepository
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.flowOf
import kotlinx.coroutines.test.UnconfinedTestDispatcher
import kotlinx.coroutines.test.resetMain
import kotlinx.coroutines.test.runTest
import kotlinx.coroutines.test.setMain
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class DashboardViewModelTest {
    @Test fun `mode transitions emit their single byte payloads`() = runTest {
        Dispatchers.setMain(UnconfinedTestDispatcher(testScheduler))
        try {
            val repository = FakeVehicleRepository()
            val viewModel = DashboardViewModel(repository, FakePreferences())
            SystemMode.entries.forEach(viewModel::setSystemMode)
            assertEquals(listOf("F1", "F2", "F3", "F4"), repository.commands.map(Command::payload))
            assertEquals(SystemMode.RTH, viewModel.uiState.value.activeMode)
        } finally {
            Dispatchers.resetMain()
        }
    }

    @Test fun `joystick commands are suppressed outside manual mode`() = runTest {
        Dispatchers.setMain(UnconfinedTestDispatcher(testScheduler))
        try {
            val repository = FakeVehicleRepository()
            val viewModel = DashboardViewModel(repository, FakePreferences())
            viewModel.setSystemMode(SystemMode.AUTO_EXPLORE)
            viewModel.processJoystickInput(.8f, .7f)
            assertTrue(repository.throttledCommands.isEmpty())
            viewModel.setSystemMode(SystemMode.MANUAL)
            viewModel.processJoystickInput(.8f, .7f)
            assertEquals(1, repository.throttledCommands.size)
        } finally {
            Dispatchers.resetMain()
        }
    }

    @Test fun `steering only command requests a full tank turn`() = runTest {
        Dispatchers.setMain(UnconfinedTestDispatcher(testScheduler))
        try {
            val repository = FakeVehicleRepository()
            val viewModel = DashboardViewModel(repository, FakePreferences())

            viewModel.processSteeringInput(1f)

            assertEquals("MOVE,0,100", repository.throttledCommands.single().payload)
        } finally {
            Dispatchers.resetMain()
        }
    }

    private class FakePreferences : UserPreferencesSource {
        override val preferences: Flow<UserPreferences> = flowOf(UserPreferences())
    }

    private class FakeVehicleRepository : VehicleRepository {
        val commands = mutableListOf<Command>()
        val throttledCommands = mutableListOf<Command>()
        override fun observeTelemetry() = MutableStateFlow(TelemetryState())
        override fun observeConnectionState() = MutableStateFlow<ConnectionState>(ConnectionState.Disconnected)
        override fun observePairedDevices() = flowOf(emptyList<BluetoothDeviceInfo>())
        override fun observeDiscoveredDevices() = flowOf(emptyList<BluetoothDeviceInfo>())
        override fun observeScanning() = flowOf(false)
        override suspend fun connect(device: BluetoothDeviceInfo) = Unit
        override suspend fun disconnect() = Unit
        override fun startDiscovery() = Unit
        override fun stopDiscovery() = Unit
        override fun sendCommand(command: Command) { commands += command }
        override fun sendThrottledCommand(command: Command) { throttledCommands += command }
    }
}
