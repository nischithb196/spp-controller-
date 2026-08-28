/*
  ESP32 DevKit V1 Servo Test
  Signal: GPIO19

  Wiring:
    Servo red    -> regulated 5 V supply
    Servo brown/black -> GND
    Servo orange/yellow -> ESP32 GPIO19
    Servo supply GND -> ESP32 GND
*/

#include <Arduino.h>

#define SERVO_PIN 16

constexpr uint32_t SERVO_FREQUENCY_HZ = 50;
constexpr uint8_t SERVO_PWM_RESOLUTION = 16;
constexpr uint16_t SERVO_MIN_PULSE_US = 500;
constexpr uint16_t SERVO_MAX_PULSE_US = 2400;

void setServoAngle(int angle) {
  angle = constrain(angle, 0, 180);

  uint32_t pulseUs = SERVO_MIN_PULSE_US +
    ((uint32_t)angle * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / 180UL;

  // At 50 Hz the complete PWM period is 20,000 microseconds.
  uint32_t duty = (pulseUs * 65535UL) / 20000UL;
  ledcWrite(SERVO_PIN, duty);

  Serial.printf("Servo target: %d degrees, pulse: %lu us\n", angle, pulseUs);
}

void setup() {
  Serial.begin(115200);

  // Arduino-ESP32 Core 3.x API: attach PWM directly to its GPIO pin.
  if (!ledcAttach(SERVO_PIN, SERVO_FREQUENCY_HZ, SERVO_PWM_RESOLUTION)) {
    Serial.println("ERROR: Could not attach PWM to GPIO19.");
    while (true) {
      delay(1000);
    }
  }

  Serial.println("Servo test started: 30 -> 90 -> 150 degrees.");
}

void loop() {
  setServoAngle(30);
  delay(2000);

  setServoAngle(90);
  delay(2000);

  setServoAngle(150);
  delay(2000);
}
