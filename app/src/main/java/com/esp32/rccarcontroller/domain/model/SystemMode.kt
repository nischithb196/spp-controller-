package com.esp32.rccarcontroller.domain.model

enum class SystemMode(val commandPayload: String, val displayName: String) {
    MANUAL("F1", "Manual"),
    AUTO_EXPLORE("F2", "Auto Explore"),
    HAND_FOLLOW("F3", "Hand Follow"),
    RTH("F4", "Return to Home")
}
