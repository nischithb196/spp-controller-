package com.esp32.rccarcontroller.di

import android.content.Context
import androidx.lifecycle.ViewModel
import androidx.lifecycle.ViewModelProvider
import com.esp32.rccarcontroller.data.bluetooth.BluetoothDeviceManager
import com.esp32.rccarcontroller.data.bluetooth.BluetoothService
import com.esp32.rccarcontroller.data.bluetooth.TelemetryParser
import com.esp32.rccarcontroller.data.preferences.UserPreferencesRepository
import com.esp32.rccarcontroller.data.repository.VehicleRepositoryImpl
import com.esp32.rccarcontroller.domain.repository.VehicleRepository

class AppModule private constructor(context: Context) {
    private val appContext = context.applicationContext
    private val bluetoothService = BluetoothService(appContext)
    private val deviceManager = BluetoothDeviceManager(appContext)
    val vehicleRepository: VehicleRepository = VehicleRepositoryImpl(bluetoothService, deviceManager, TelemetryParser())
    val userPreferencesRepository = UserPreferencesRepository(appContext)

    companion object {
        @Volatile private var instance: AppModule? = null
        fun from(context: Context): AppModule = instance ?: synchronized(this) { instance ?: AppModule(context).also { instance = it } }
    }
}

class AppViewModelFactory<VM : ViewModel>(private val creator: () -> VM) : ViewModelProvider.Factory {
    @Suppress("UNCHECKED_CAST") override fun <T : ViewModel> create(modelClass: Class<T>): T = creator() as T
}
