# Bluetooth SPP connections are created reflectively by the Android framework on some devices.
-keep class android.bluetooth.BluetoothSocket { *; }
-keep class android.bluetooth.BluetoothDevice { *; }
-keep class android.bluetooth.BluetoothAdapter { *; }

# Flow state is part of the controller's observable transport contract.
-keep class kotlinx.coroutines.flow.** { *; }
-keepclassmembers class com.esp32.rccarcontroller.** {
    kotlinx.coroutines.flow.** *;
}