package com.esp32.rccarcontroller.presentation.settings

import androidx.lifecycle.ViewModel
import androidx.lifecycle.viewModelScope
import com.esp32.rccarcontroller.data.preferences.UserPreferences
import com.esp32.rccarcontroller.data.preferences.UserPreferencesRepository
import kotlinx.coroutines.flow.SharingStarted
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.stateIn
import kotlinx.coroutines.launch

class SettingsViewModel(private val preferencesRepository: UserPreferencesRepository) : ViewModel() {
    val settings: StateFlow<UserPreferences> = preferencesRepository.preferences.stateIn(viewModelScope, SharingStarted.WhileSubscribed(5_000), UserPreferences())
    fun update(transform: (UserPreferences) -> UserPreferences) = viewModelScope.launch { preferencesRepository.update(transform) }
}
