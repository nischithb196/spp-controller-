package com.esp32.rccarcontroller.presentation.dashboard

import android.content.pm.ActivityInfo

import androidx.compose.material3.MaterialTheme
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithTag
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import kotlinx.coroutines.flow.MutableSharedFlow
import org.junit.Rule
import org.junit.Test

class DashboardScreenTest {
    @get:Rule val composeRule = createComposeRule()

    @Test fun `both joysticks render in the landscape dashboard`() {
        composeRule.activity.requestedOrientation = ActivityInfo.SCREEN_ORIENTATION_LANDSCAPE
        composeRule.waitForIdle()
        composeRule.setContent {
            MaterialTheme { DashboardUnderTest() }
        }
        composeRule.onNodeWithTag("throttle_joystick").assertIsDisplayed()
        composeRule.onNodeWithTag("steering_joystick").assertIsDisplayed()
    }

    @Test fun `drawer reveals all function buttons after expansion`() {
        composeRule.setContent {
            MaterialTheme { DashboardUnderTest() }
        }
        composeRule.onNodeWithText("UP").performClick()
        composeRule.waitForIdle()
        listOf("F1", "F2", "F3", "F4").forEach { label ->
            composeRule.onNodeWithText(label).assertIsDisplayed()
        }
    }

    @androidx.compose.runtime.Composable
    private fun DashboardUnderTest() = DashboardScreen(
        state = DashboardUiState(),
        events = MutableSharedFlow(),
        onThrottleInput = {}, onSteeringInput = {}, onHorn = {}, onCalibrate = {},
        onToggleHeadlight1 = {}, onToggleHeadlight2 = {}, onToggleParkingLight = {},
        onToggleHazardLight = {}, onToggleDrawer = {}, onSelectMode = {},
        onCancelRth = {}, onSettings = {}
    )
}
