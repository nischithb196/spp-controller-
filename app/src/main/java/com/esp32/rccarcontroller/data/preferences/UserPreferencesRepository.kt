package com.esp32.rccarcontroller.data.preferences

import android.content.Context
import androidx.datastore.preferences.core.booleanPreferencesKey
import androidx.datastore.preferences.core.edit
import androidx.datastore.preferences.core.floatPreferencesKey
import androidx.datastore.preferences.core.stringPreferencesKey
import androidx.datastore.preferences.preferencesDataStore
import androidx.compose.runtime.Immutable
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.map

private val Context.controllerDataStore by preferencesDataStore(name = "controller_preferences")

@Immutable
data class UserPreferences(
    val joystickDeadzone: Float = .10f,
    val joystickSensitivity: Float = 1f,
    val appendNewline: Boolean = true,
    val hapticsEnabled: Boolean = true,
    val autoConnect: Boolean = false,
    val savedMacAddress: String? = null
)

interface UserPreferencesSource {
    val preferences: Flow<UserPreferences>
}

class UserPreferencesRepository(private val context: Context) : UserPreferencesSource {
    override val preferences: Flow<UserPreferences> = context.controllerDataStore.data.map { values ->
        UserPreferences(
            joystickDeadzone = values[DEADZONE] ?: .10f,
            joystickSensitivity = values[SENSITIVITY] ?: 1f,
            appendNewline = values[APPEND_NEWLINE] ?: true,
            hapticsEnabled = values[HAPTICS] ?: true,
            autoConnect = values[AUTO_CONNECT] ?: false,
            savedMacAddress = values[SAVED_MAC]
        )
    }
    suspend fun update(transform: (UserPreferences) -> UserPreferences) {
        context.controllerDataStore.edit { values ->
            val next = transform(UserPreferences(
                joystickDeadzone = values[DEADZONE] ?: .10f,
                joystickSensitivity = values[SENSITIVITY] ?: 1f,
                appendNewline = values[APPEND_NEWLINE] ?: true,
                hapticsEnabled = values[HAPTICS] ?: true,
                autoConnect = values[AUTO_CONNECT] ?: false,
                savedMacAddress = values[SAVED_MAC]
            ))
            values[DEADZONE] = next.joystickDeadzone.coerceIn(0f, .3f)
            values[SENSITIVITY] = next.joystickSensitivity.coerceIn(.5f, 1.5f)
            values[APPEND_NEWLINE] = next.appendNewline
            values[HAPTICS] = next.hapticsEnabled
            values[AUTO_CONNECT] = next.autoConnect
            if (next.savedMacAddress.isNullOrBlank()) values.remove(SAVED_MAC) else values[SAVED_MAC] = next.savedMacAddress
        }
    }
    private companion object {
        val DEADZONE = floatPreferencesKey("joystick_deadzone")
        val SENSITIVITY = floatPreferencesKey("joystick_sensitivity")
        val APPEND_NEWLINE = booleanPreferencesKey("append_newline")
        val HAPTICS = booleanPreferencesKey("haptics")
        val AUTO_CONNECT = booleanPreferencesKey("auto_connect")
        val SAVED_MAC = stringPreferencesKey("saved_mac")
    }
}
