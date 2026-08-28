/*
  ESP32_Robot_Car.ino

  ESP32 DevKit V1 firmware for a four-wheel-drive robot using two L298N
  drivers (front and rear pairs wired in parallel), HC-SR04, MPU6050,
  four single-channel wheel encoders, three IR sensors, and Bluetooth SPP.

  Required libraries:
    - ESP32 board package by Espressif

  Hardware notes:
    - Remove the ENA/ENB jumpers on the L298N boards before using PWM.
    - The HC-SR04 ECHO signal must pass through the stated 5 V -> 3.3 V
      resistor divider before reaching GPIO18.
    - GPIO34/35/36/39 have no internal pull-ups; encoder outputs need proper
      external pull-ups/pull-downs as required by the encoder hardware.
    - Set ENCODER_PULSES_PER_WHEEL_REV and the geometry constants after a
      measured straight-line calibration run.  They are deliberately kept in
      one place below.
*/

#include <Arduino.h>
#include <BluetoothSerial.h>
#include <Wire.h>
#include <math.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth Classic is disabled. Select an original ESP32 board with Bluetooth enabled.
#endif

#if !defined(CONFIG_BT_SPP_ENABLED)
#error Bluetooth Classic SPP is unavailable. BluetoothSerial SPP requires the original ESP32 chip.
#endif

// --- Motor Drivers (L298N #1 Front & L298N #2 Rear in Parallel) ---
#define MOTOR_LEFT_ENA    25  // Speed Control Left Pair
#define MOTOR_LEFT_IN1    26  // Direction Pin 1 Left Pair
#define MOTOR_LEFT_IN2    12  // Direction Pin 2 Left Pair

#define MOTOR_RIGHT_IN3   32  // Direction Pin 1 Right Pair
#define MOTOR_RIGHT_IN4   33  // Direction Pin 2 Right Pair
#define MOTOR_RIGHT_ENB   14  // Speed Control Right Pair

// --- Servo Motor (Ultrasonic Sweeper) ---
#define SERVO_PIN         16  // Hardware PWM Pin

// --- HC-SR04 Ultrasonic Sensor ---
#define TRIG_PIN          4   // Trigger Pin
#define ECHO_PIN          18  // Echo Pin (Via resistor divider: 2kΩ & 1kΩ to GND)

// Autonomous ultrasonic safety zones (centimetres).
#define SAFE_DIST_CM      60
#define WARNING_DIST_CM   40
#define CRITICAL_DIST_CM  15

// --- MPU6050 IMU (I2C Communication) ---
#define MPU_SDA_PIN       21  // I2C Data Line
#define MPU_SCL_PIN       22  // I2C Clock Line

// --- Wheel Encoders (Pulse Counting Interrupt Inputs) ---
#define ENCODER_FL_PIN    34  // Front Left Encoder (Input Only)
#define ENCODER_FR_PIN    35  // Front Right Encoder (Input Only)
#define ENCODER_RL_PIN    36  // Rear Left Encoder - VP (Input Only)
#define ENCODER_RR_PIN    39  // Rear Right Encoder - VN (Input Only)

// --- IR Sensors (Obstacle / Line Detection) ---
#define IR_FRONT_LEFT_PIN 13  // Front Left IR Sensor
#define IR_FRONT_RIGHT_PIN 23 // Front Right IR Sensor
#define IR_REAR_PIN       17  // Rear IR Sensor (TX2)

// ---------------------------------------------------------------------------
// Calibration and timing constants
// ---------------------------------------------------------------------------
constexpr char BLUETOOTH_NAME[] = "ESP32_Robot_Car";

constexpr uint32_t MOTOR_PWM_FREQUENCY = 20000;  // Above the audible range.
constexpr uint8_t MOTOR_PWM_RESOLUTION = 8;
constexpr uint8_t MOTOR_PWM_MAX = 255;
constexpr uint8_t LEFT_PWM_CHANNEL = 0;          // Used only by Arduino-ESP32 2.x.
constexpr uint8_t RIGHT_PWM_CHANNEL = 1;
constexpr uint8_t SERVO_PWM_CHANNEL = 2;
constexpr uint32_t SERVO_PWM_FREQUENCY = 50;
constexpr uint8_t SERVO_PWM_RESOLUTION = 16;
constexpr uint16_t SERVO_MIN_PULSE_US = 500;
constexpr uint16_t SERVO_MAX_PULSE_US = 2400;
// Servo is enabled for Explore's left/right ultrasonic scan.
constexpr bool ENABLE_SERVO = true;

// Change these two flags only if a side moves backward for a logical forward command.
constexpr bool INVERT_LEFT_MOTOR = false;
constexpr bool INVERT_RIGHT_MOTOR = false;

// Mechanical calibration.  Measure these on the completed vehicle.
constexpr float WHEEL_DIAMETER_CM = 6.60f;                       // Restored missing variable
constexpr float WHEEL_CIRCUMFERENCE_CM = WHEEL_DIAMETER_CM * PI; // Restored missing variable
constexpr float WHEEL_BASE_CM = 15.0f;                           // Left-to-right wheel centre distance.
constexpr float EFFECTIVE_TRACK_WIDTH_CM = WHEEL_BASE_CM * 1.6f; // Tune this multiplier empirically.
constexpr float ENCODER_PULSES_PER_WHEEL_REV = 20.0f;            // Rising edges per wheel revolution.
// MPU6500/MPU6050 yaw is an uncorrected gyro integral (neither has a compass),
// so autonomous navigation remains encoder-led by default. The IMU is now
// detected and calibrated for diagnostics/optional heading use.
constexpr bool USE_IMU_HEADING_FOR_NAVIGATION = true;

// Grid centred at the start point.  21 x 21 cells at 20 cm covers 4.2 m square.
constexpr int GRID_SIZE = 51;
constexpr int GRID_ORIGIN = GRID_SIZE / 2;
constexpr int GRID_NODE_COUNT = GRID_SIZE * GRID_SIZE;
constexpr float GRID_CELL_CM = 30.0f;
constexpr uint8_t CELL_FREE = 0;
constexpr uint8_t CELL_OBSTACLE = 1;
constexpr uint8_t CELL_VISITED = 2;

constexpr uint32_t MANUAL_WATCHDOG_MS = 1500;
constexpr uint32_t IR_SAMPLE_MS = 5;
constexpr uint8_t IR_STABLE_SAMPLES = 2;
constexpr uint8_t IR_ACTIVE_LEVEL = LOW;         // Most LM393 IR modules are active-low.

constexpr uint32_t SONAR_PERIOD_US = 60000;      // HC-SR04 should not be triggered too quickly.
constexpr uint32_t SONAR_TRIGGER_US = 12;
constexpr uint32_t SONAR_TIMEOUT_US = 55000;     // Allows RMT to finish a full 400 cm echo.
constexpr float SONAR_CLEAR_DISTANCE_CM = 400.0f;
// ESP32 RMT receives the ECHO waveform in hardware at one tick per microsecond.
// The idle interval must be longer than a 400 cm echo (~23.3 ms), otherwise
// RMT would finish while ECHO is still high and truncate the measurement.
constexpr uint32_t SONAR_RMT_TICK_HZ = 1000000;
constexpr uint16_t SONAR_RMT_IDLE_US = 25000;
constexpr uint8_t SONAR_RMT_SYMBOL_CAPACITY = 4;

constexpr uint32_t ODOMETRY_PERIOD_MS = 50;
constexpr uint32_t IMU_SAMPLE_MS = 5;
constexpr uint16_t IMU_BIAS_SAMPLE_COUNT = 200;
constexpr uint32_t TELEMETRY_PERIOD_MS = 500;
constexpr uint32_t ACTIVE_BRAKE_MS = 250;

constexpr float MANUAL_FRONT_STOP_CM = 20.0f;
constexpr float MANUAL_SLOWDOWN_START_CM = 130.0f;
constexpr float MANUAL_DANGER_CLOSE_CM = 14.0f;
constexpr int SPEED_AWARE_SLOW_PERCENT = 35;
constexpr int MANUAL_CRAWL_PERCENT = 48;
constexpr int MANUAL_ESCAPE_PERCENT = 70;
constexpr float MANUAL_ESCAPE_DISTANCE_CM = 8.0f;
constexpr uint32_t MANUAL_ESCAPE_BRAKE_MS = 80;
constexpr uint32_t MANUAL_ESCAPE_TIMEOUT_MS = 900;
constexpr float EXPLORE_FRONT_STOP_CM = 25.0f;
constexpr float EXPLORE_SLOWDOWN_START_CM = 125.0f;
constexpr float RETURN_FRONT_STOP_CM = 20.0f;
constexpr float RETURN_SLOWDOWN_START_CM = 110.0f;
constexpr float BUG2_MLINE_TOLERANCE_CM = 10.0f;
constexpr float BUG2_LEAVE_PROGRESS_CM = 12.0f;
constexpr float BUG2_HIT_POINT_TOLERANCE_CM = 12.0f;
constexpr float BUG2_DEPARTURE_FROM_LINE_CM = 15.0f;
constexpr float BUG2_WALL_TARGET_CM = 24.0f;
constexpr float BUG2_WALL_BAND_CM = 7.0f;
constexpr int BUG2_WALL_FOLLOW_PERCENT = 62;
constexpr int BUG2_WALL_STEERING_PERCENT = 34;
constexpr int BUG2_WALL_TURN_PERCENT = 80;
constexpr float BUG2_WALL_TURN_RAD = PI * 0.50f;
constexpr uint32_t BUG2_HIT_BRAKE_MS = 100;
constexpr uint32_t BUG2_WALL_TURN_TIMEOUT_MS = 2200;
constexpr uint32_t BUG2_WALL_TIMEOUT_MS = 90000;
constexpr float BUG2_MIN_LOOP_TRAVEL_CM = 60.0f;
constexpr float MAP_MAX_SONAR_CM = 120.0f;
constexpr float EXPLORE_TURN_ANGLE_RAD = PI * 0.50f;
constexpr float EXPLORE_ESCAPE_TURN_ANGLE_RAD = PI;
constexpr float EXPLORE_MIN_ESCAPE_OPENING_CM = 30.0f;
constexpr float TURN_TOLERANCE_RAD = 8.0f * DEG_TO_RAD;
constexpr uint32_t MAX_TURN_TIME_MS = 1800;
constexpr uint32_t EXPLORE_ESCAPE_TURN_TIMEOUT_MS = 3200;
// Give the sensor time to stop vibrating after every sweep movement. HC-SR04
// readings taken while the servo is still moving are highly erratic.
constexpr uint32_t SERVO_SETTLE_MS = 450;
constexpr uint8_t EXPLORE_SCAN_SAMPLES = 3;
// Explore must not wait indefinitely for an ultrasonic update. These values
// keep even the worst recovery (brake, reverse, two scans and re-centre) below
// three seconds before the wheels begin turning again.
constexpr uint32_t EXPLORE_SERVO_SETTLE_MS = 300;
constexpr uint32_t EXPLORE_SCAN_TIMEOUT_MS = 600;
constexpr uint8_t ASTAR_EXPANSIONS_PER_UPDATE = 12;

constexpr int EXPLORE_FORWARD_PERCENT = 86; // Proven working drive power
constexpr int EXPLORE_REVERSE_PERCENT = 71;
constexpr int EXPLORE_TURN_PERCENT = 86;
// 50% is below the measured stiction point on this 4WD chassis. At a warning
// distance the car must still roll slowly, not appear stopped.
constexpr int EXPLORE_CRAWL_PERCENT = 75;
constexpr uint32_t EXPLORE_BRAKE_HOLD_MS = 40;
constexpr uint32_t EXPLORE_REVERSE_MS = 200;
// Return Home must use the same proven-above-stiction power as Explore.  The
// earlier 38% / 42% values could acknowledge F4 while neither the drive nor
// the in-place turn had enough torque to move this 4WD chassis.
constexpr int RETURN_FORWARD_PERCENT = 75;
constexpr int RETURN_TURN_PERCENT = 86;
constexpr float RETURN_HEADING_KP = 55.0f;       // Percent/radian.
constexpr int MANUAL_TANK_TURN_MIN_PERCENT = 85; // Must overcome 4WD stiction.
constexpr float HAND_FOLLOW_TARGET_CM = 15.0f;
constexpr float HAND_FOLLOW_REVERSE_LIMIT_CM = 10.0f;
constexpr float HAND_FOLLOW_FORWARD_LIMIT_CM = 20.0f;
constexpr float HAND_FOLLOW_LOST_TARGET_CM = 50.0f;
constexpr int HAND_FOLLOW_MIN_PERCENT = 75;      // Measured above 4WD stiction.
constexpr int HAND_FOLLOW_MAX_PERCENT = 70;
constexpr float HAND_SCAN_MIN_CM = 4.0f;
constexpr float HAND_SCAN_MAX_CM = HAND_FOLLOW_LOST_TARGET_CM;
constexpr int HAND_SCAN_LEFT_DEG = 145;
constexpr int HAND_SCAN_CENTER_DEG = 90;
constexpr int HAND_SCAN_RIGHT_DEG = 35;
constexpr uint32_t HAND_SCAN_SERVO_SETTLE_MS = 160;
constexpr float HAND_SEARCH_TURN_RAD = 28.0f * DEG_TO_RAD;
constexpr int HAND_SEARCH_TURN_PERCENT = 70;
constexpr uint32_t HAND_SEARCH_TURN_TIMEOUT_MS = 1200;
constexpr float HOME_ARRIVAL_CM = 8.0f;
constexpr float RETURN_CELL_ARRIVAL_CM = 7.0f;
constexpr uint32_t RETURN_TURN_TIMEOUT_MS = 2800;

// MPU6050 defaults to +/-250 dps when GYRO_CONFIG is zero (131 LSB/(deg/s)).
constexpr uint8_t MPU6050_ADDRESS = 0x68;
constexpr float MPU_GYRO_SCALE = 131.0f;
constexpr float GYRO_Z_SIGN = 1.0f;              // Set -1 only if yaw is reversed after mounting.

// ---------------------------------------------------------------------------
// Types and global state
// ---------------------------------------------------------------------------
enum RobotMode : uint8_t {
  MODE_MANUAL,
  MODE_EXPLORE,
  MODE_HAND_FOLLOW,
  MODE_RETURN_HOME
};

enum SonarState : uint8_t {
  SONAR_IDLE,
  SONAR_TRIGGER_HIGH,
  SONAR_WAIT_ECHO
};

enum ExploreState : uint8_t {
  EXPLORE_CRUISE,
  EXPLORE_HARD_STOP,
  EXPLORE_REVERSE,
  EXPLORE_SCAN_LEFT_SETTLE,
  EXPLORE_SCAN_LEFT_READ,
  EXPLORE_SCAN_RIGHT_SETTLE,
  EXPLORE_SCAN_RIGHT_READ,
  EXPLORE_CENTER_SETTLE,
  EXPLORE_TURN
};

enum PlannerState : uint8_t {
  PLANNER_IDLE,
  PLANNER_SEARCHING,
  PLANNER_FOUND,
  PLANNER_FAILED
};

enum ReturnState : uint8_t {
  RETURN_CENTER_SENSOR,
  RETURN_TURNING,
  RETURN_DRIVING,
  RETURN_HIT_BRAKING,
  RETURN_WALL_TURNING,
  RETURN_WALL_SENSOR_SETTLE,
  RETURN_WALL_FOLLOWING,
  RETURN_COMPLETE,
  RETURN_BLOCKED
};

enum ManualSafetyState : uint8_t {
  MANUAL_SAFETY_NORMAL,
  MANUAL_SAFETY_BRAKING,
  MANUAL_SAFETY_REVERSING,
  MANUAL_SAFETY_WAIT_FOR_RELEASE
};

enum HandFollowState : uint8_t {
  HAND_FOLLOW_TRACKING,
  HAND_SEARCH_LEFT_SETTLE,
  HAND_SEARCH_LEFT_READ,
  HAND_SEARCH_CENTER_SETTLE,
  HAND_SEARCH_CENTER_READ,
  HAND_SEARCH_RIGHT_SETTLE,
  HAND_SEARCH_RIGHT_READ,
  HAND_SEARCH_TURNING,
  HAND_SEARCH_RECENTERING
};

struct IrFilter {
  uint8_t consecutiveActive = 0;
  bool stableActive = false;
};

struct CommandParser {
  static constexpr size_t CAPACITY = 64;
  char buffer[CAPACITY];
  size_t length = 0;
  bool discardUntilNewline = false;
};

BluetoothSerial SerialBT;

// Encoder values are signed inside the ISRs using the direction that was
// active when each pulse arrived. This prevents a direction change or stop
// between odometry updates from assigning an earlier pulse the wrong sign.
volatile int32_t encoderFLCount = 0;
volatile int32_t encoderFRCount = 0;
volatile int32_t encoderRLCount = 0;
volatile int32_t encoderRRCount = 0;
volatile int8_t commandedLeftDirection = 0;       // Logical motion direction, not electrical polarity.
volatile int8_t commandedRightDirection = 0;
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

// RMT is a dedicated ESP32 hardware peripheral.  It records the ECHO low /
// high / low waveform independently of the CPU and its GPIO interrupts.
bool sonarRmtReady = false;
bool sonarRmtCaptureStarted = false;
rmt_data_t sonarRmtSymbols[SONAR_RMT_SYMBOL_CAPACITY] = {};
size_t sonarRmtSymbolCount = SONAR_RMT_SYMBOL_CAPACITY;

RobotMode currentMode = MODE_MANUAL;
SonarState sonarState = SONAR_IDLE;
ExploreState exploreState = EXPLORE_CRUISE;
PlannerState plannerState = PLANNER_IDLE;
ReturnState returnState = RETURN_CENTER_SENSOR;
ManualSafetyState manualSafetyState = MANUAL_SAFETY_NORMAL;
HandFollowState handFollowState = HAND_FOLLOW_TRACKING;

IrFilter frontLeftIr;
IrFilter frontRightIr;
IrFilter rearIr;
CommandParser usbParser;
CommandParser bluetoothParser;

uint8_t occupancy[GRID_SIZE][GRID_SIZE] = {};

// Position is in a world frame whose origin is the start cell. +X is the
// initial forward direction; +Y is initial left. Heading is counter-clockwise.
float worldXcm = 0.0f;
float worldYcm = 0.0f;
float headingRad = 0.0f;
float encoderHeadingRad = 0.0f;
float imuYawRad = 0.0f;

float ultrasonicDistanceCm = SONAR_CLEAR_DISTANCE_CM;
bool ultrasonicValid = false;
uint32_t ultrasonicSequence = 0;

bool imuPresent = false;
bool imuCalibrating = false;
bool imuYawReady = false;
uint16_t imuBiasSamples = 0;
double gyroZBiasAccumulator = 0.0;
float gyroZBiasDps = 0.0f;

int manualThrottle = 0;
int manualSteering = 0;
bool emergencyStopLatched = false;
bool bluetoothStarted = false;
bool bluetoothClientWasConnected = false;
uint32_t lastBluetoothCommandMs = 0;
uint32_t brakeUntilMs = 0;

uint32_t sonarStateSinceUs = 0;
uint32_t lastSonarCycleUs = 0;
uint32_t lastIrSampleMs = 0;
uint32_t lastOdometryMs = 0;
uint32_t lastImuSampleMs = 0;
uint32_t lastMapUpdateMs = 0;
uint32_t lastTelemetryMs = 0;

uint32_t exploreStateSinceMs = 0;
uint32_t scanSequenceAtStart = 0;
uint32_t exploreScanCaptureStartedMs = 0;
float scanDistanceLeft = 0.0f;
float scanDistanceCenter = 0.0f;
float scanDistanceRight = 0.0f;
float turnTargetHeadingRad = 0.0f;
float exploreTurnAngleRad = EXPLORE_TURN_ANGLE_RAD;
uint32_t turnStartedMs = 0;
uint32_t exploreTurnTimeoutMs = MAX_TURN_TIME_MS;
uint32_t returnTurnStartedMs = 0;
uint32_t returnStateSinceMs = 0;
uint32_t wallFollowStartedMs = 0;
uint32_t manualSafetyStateSinceMs = 0;
uint32_t handFollowStateSinceMs = 0;
uint32_t handFollowSampleSequence = 0;
// -1 forces the first setServoAngle(90) during setup to configure PWM.
int servoAngleDeg = -1;
bool exploreTurnRight = true;
float exploreScanSamples[EXPLORE_SCAN_SAMPLES] = {};
uint8_t exploreScanSampleCount = 0;
uint32_t exploreObstacleSequence = 0;
uint8_t exploreObstacleSamples = 0;

float returnMLineStartXcm = 0.0f;
float returnMLineStartYcm = 0.0f;
float returnHitXcm = 0.0f;
float returnHitYcm = 0.0f;
float returnHitDistanceToHomeCm = 0.0f;
float returnWallLastXcm = 0.0f;
float returnWallLastYcm = 0.0f;
float returnWallTravelCm = 0.0f;
float returnDirectTargetHeadingRad = 0.0f;
float returnTurnTargetEncoderHeadingRad = 0.0f;
float returnWallTurnTargetEncoderHeadingRad = 0.0f;
bool returnWallDepartedMLine = false;

float manualEscapeStartXcm = 0.0f;
float manualEscapeStartYcm = 0.0f;
float handScanLeftCm = SONAR_CLEAR_DISTANCE_CM;
float handScanCenterCm = SONAR_CLEAR_DISTANCE_CM;
float handScanRightCm = SONAR_CLEAR_DISTANCE_CM;
uint8_t handFollowLostSamples = 0;
bool handFollowWasMoving = false;
uint32_t handFollowBrakeStartMs = 0;
int handSearchTurnDirection = 0;
float handSearchTurnTargetRad = 0.0f;
uint32_t handSearchTurnStartedMs = 0;

// Fixed-memory A* workspace. No dynamic allocation is used on the ESP32 heap.
int16_t astarGScore[GRID_NODE_COUNT];
int16_t astarParent[GRID_NODE_COUNT];
bool astarOpen[GRID_NODE_COUNT];
bool astarClosed[GRID_NODE_COUNT];
int pathCells[GRID_NODE_COUNT];
int pathLength = 0;
int pathIndex = 0;
int plannerStartIndex = -1;
int plannerGoalIndex = -1;

// ---------------------------------------------------------------------------
// Small utilities
// ---------------------------------------------------------------------------
static float wrapAngle(float radians) {
  while (radians > PI) radians -= TWO_PI;
  while (radians < -PI) radians += TWO_PI;
  return radians;
}

static int clampPercent(int value) {
  return constrain(value, -100, 100);
}

static int signOf(int value) {
  return (value > 0) - (value < 0);
}

static bool elapsedMs(uint32_t now, uint32_t then, uint32_t interval) {
  return (uint32_t)(now - then) >= interval;
}

static bool elapsedUs(uint32_t now, uint32_t then, uint32_t interval) {
  return (uint32_t)(now - then) >= interval;
}

static int worldToGrid(float coordinateCm) {
  return (int)lroundf(coordinateCm / GRID_CELL_CM) + GRID_ORIGIN;
}

static float gridToWorld(int gridCoordinate) {
  return (gridCoordinate - GRID_ORIGIN) * GRID_CELL_CM;
}

static bool inGrid(int gx, int gy) {
  return gx >= 0 && gx < GRID_SIZE && gy >= 0 && gy < GRID_SIZE;
}

static int gridIndex(int gx, int gy) {
  return gy * GRID_SIZE + gx;
}

static void indexToGrid(int index, int &gx, int &gy) {
  gx = index % GRID_SIZE;
  gy = index / GRID_SIZE;
}

static int manhattanHeuristic(int fromIndex, int toIndex) {
  int ax, ay, bx, by;
  indexToGrid(fromIndex, ax, ay);
  indexToGrid(toIndex, bx, by);
  return abs(ax - bx) + abs(ay - by);
}

static float usableSonarDistance() {
  return ultrasonicValid ? ultrasonicDistanceCm : SONAR_CLEAR_DISTANCE_CM;
}

void writeServoPwm(uint16_t pulseUs);

void setServoAngle(int angleDeg) {
  int requestedAngleDeg = constrain(angleDeg, 0, 180);
  // F2 invokes this function every loop while cruising. PWM already continues
  // in hardware, so avoid repeatedly reconfiguring its duty cycle needlessly.
  if (requestedAngleDeg == servoAngleDeg) return;
  servoAngleDeg = requestedAngleDeg;
  if (!ENABLE_SERVO) return;
  uint16_t pulseUs = SERVO_MIN_PULSE_US +
                     ((uint32_t)servoAngleDeg * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / 180U;
  writeServoPwm(pulseUs);
}

// ---------------------------------------------------------------------------
// Encoder interrupts
// ---------------------------------------------------------------------------
void IRAM_ATTR encoderFLISR() {
  portENTER_CRITICAL_ISR(&encoderMux);
  encoderFLCount += commandedLeftDirection;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR encoderFRISR() {
  portENTER_CRITICAL_ISR(&encoderMux);
  encoderFRCount += commandedRightDirection;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR encoderRLISR() {
  portENTER_CRITICAL_ISR(&encoderMux);
  encoderRLCount += commandedLeftDirection;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR encoderRRISR() {
  portENTER_CRITICAL_ISR(&encoderMux);
  encoderRRCount += commandedRightDirection;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

// ---------------------------------------------------------------------------
// Motor control
// ---------------------------------------------------------------------------
void setupMotorPwm() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  // Arduino-ESP32 3.x attaches LEDC directly to a pin.
  ledcAttach(MOTOR_LEFT_ENA, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);
  ledcAttach(MOTOR_RIGHT_ENB, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);
#else
  // Arduino-ESP32 2.x uses explicit LEDC channels.
  ledcSetup(LEFT_PWM_CHANNEL, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);
  ledcSetup(RIGHT_PWM_CHANNEL, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);
  ledcAttachPin(MOTOR_LEFT_ENA, LEFT_PWM_CHANNEL);
  ledcAttachPin(MOTOR_RIGHT_ENB, RIGHT_PWM_CHANNEL);
#endif
}

// Servo PWM is generated with ESP32 LEDC directly, avoiding a dependency on
// the external ESP32Servo library. The pulse range suits common 180-degree
// hobby servos; adjust it only if the servo data sheet requires it.
void setupServoPwm() {
  if (!ENABLE_SERVO) return;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(SERVO_PIN, SERVO_PWM_FREQUENCY, SERVO_PWM_RESOLUTION);
#else
  ledcSetup(SERVO_PWM_CHANNEL, SERVO_PWM_FREQUENCY, SERVO_PWM_RESOLUTION);
  ledcAttachPin(SERVO_PIN, SERVO_PWM_CHANNEL);
#endif
}

void writeServoPwm(uint16_t pulseUs) {
  constexpr uint32_t PWM_PERIOD_US = 1000000UL / SERVO_PWM_FREQUENCY;
  constexpr uint32_t PWM_MAX_COUNT = (1UL << SERVO_PWM_RESOLUTION) - 1UL;
  uint32_t duty = ((uint32_t)pulseUs * PWM_MAX_COUNT) / PWM_PERIOD_US;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(SERVO_PWM_CHANNEL, duty);
#endif
}

void writeLeftPwm(uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(MOTOR_LEFT_ENA, duty);
#else
  ledcWrite(LEFT_PWM_CHANNEL, duty);
#endif
}

void writeRightPwm(uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(MOTOR_RIGHT_ENB, duty);
#else
  ledcWrite(RIGHT_PWM_CHANNEL, duty);
#endif
}

void setMotorDirections(int leftLogicalPercent, int rightLogicalPercent) {
  portENTER_CRITICAL(&encoderMux);
  commandedLeftDirection = (int8_t)signOf(leftLogicalPercent);
  commandedRightDirection = (int8_t)signOf(rightLogicalPercent);
  portEXIT_CRITICAL(&encoderMux);
}

void writeOneMotor(int logicalPercent, bool invert, int inForward, int inReverse,
                   void (*writePwm)(uint8_t)) {
  int electricalPercent = invert ? -logicalPercent : logicalPercent;
  electricalPercent = clampPercent(electricalPercent);

  if (electricalPercent > 0) {
    digitalWrite(inForward, HIGH);
    digitalWrite(inReverse, LOW);
  } else if (electricalPercent < 0) {
    digitalWrite(inForward, LOW);
    digitalWrite(inReverse, HIGH);
  } else {
    digitalWrite(inForward, LOW);
    digitalWrite(inReverse, LOW);
  }

  uint8_t duty = (uint8_t)((abs(electricalPercent) * MOTOR_PWM_MAX) / 100);
  writePwm(duty);
}

// Sends signed power to each side. Positive is the robot's calibrated forward direction.
void driveTank(int leftPercent, int rightPercent) {
  leftPercent = clampPercent(leftPercent);
  rightPercent = clampPercent(rightPercent);
  setMotorDirections(leftPercent, rightPercent);

  writeOneMotor(leftPercent, INVERT_LEFT_MOTOR, MOTOR_LEFT_IN1, MOTOR_LEFT_IN2, writeLeftPwm);
  writeOneMotor(rightPercent, INVERT_RIGHT_MOTOR, MOTOR_RIGHT_IN3, MOTOR_RIGHT_IN4, writeRightPwm);
}

// Coast stop: EN PWM is zero, allowing an immediate de-energized shutdown.
void stopMotors() {
  setMotorDirections(0, 0);
  digitalWrite(MOTOR_LEFT_IN1, LOW);
  digitalWrite(MOTOR_LEFT_IN2, LOW);
  digitalWrite(MOTOR_RIGHT_IN3, LOW);
  digitalWrite(MOTOR_RIGHT_IN4, LOW);
  writeLeftPwm(0);
  writeRightPwm(0);
}

// L298N active braking shorts each motor through its bridge. Keep it brief to
// avoid unnecessary heat and battery current.
void activeBrake() {
  setMotorDirections(0, 0);
  digitalWrite(MOTOR_LEFT_IN1, HIGH);
  digitalWrite(MOTOR_LEFT_IN2, HIGH);
  digitalWrite(MOTOR_RIGHT_IN3, HIGH);
  digitalWrite(MOTOR_RIGHT_IN4, HIGH);
  writeLeftPwm(MOTOR_PWM_MAX);
  writeRightPwm(MOTOR_PWM_MAX);
}

// Differential-drive mixing. Positive steering means turn right: the left
// pair is driven faster than the right pair. Scaling preserves the requested
// turn ratio without clipping either motor above 100%.
void driveDifferential(int throttlePercent, int steeringPercent) {
  throttlePercent = clampPercent(throttlePercent);
  steeringPercent = clampPercent(steeringPercent);

  // With no throttle, steering is an in-place tank turn—not a no-op.  Small
  // joystick values are raised above the motor's static-friction threshold.
  if (throttlePercent == 0 && steeringPercent != 0) {
    int turnPercent = max(abs(steeringPercent), MANUAL_TANK_TURN_MIN_PERCENT);
    turnPercent *= signOf(steeringPercent);
    driveTank(turnPercent, -turnPercent);
    return;
  }

  int left = throttlePercent + steeringPercent;
  int right = throttlePercent - steeringPercent;
  int largestMagnitude = max(abs(left), abs(right));
  if (largestMagnitude > 100) {
    left = (left * 100) / largestMagnitude;
    right = (right * 100) / largestMagnitude;
  }
  driveTank(left, right);
}

// ---------------------------------------------------------------------------
// Sensor acquisition and filtering
// ---------------------------------------------------------------------------
bool irRawActive(uint8_t pin) {
  return digitalRead(pin) == IR_ACTIVE_LEVEL;
}

void updateOneIrFilter(IrFilter &filter, uint8_t pin) {
  if (irRawActive(pin)) {
    if (filter.consecutiveActive < IR_STABLE_SAMPLES) ++filter.consecutiveActive;
  } else {
    filter.consecutiveActive = 0;
  }
  filter.stableActive = filter.consecutiveActive >= IR_STABLE_SAMPLES;
}

void updateIrSensors(uint32_t now) {
  if (!elapsedMs(now, lastIrSampleMs, IR_SAMPLE_MS)) return;
  lastIrSampleMs = now;
  updateOneIrFilter(frontLeftIr, IR_FRONT_LEFT_PIN);
  updateOneIrFilter(frontRightIr, IR_FRONT_RIGHT_PIN);
  updateOneIrFilter(rearIr, IR_REAR_PIN);
}

// Raw activity is OR'ed with the debounced state for fail-safe obstacle
// stopping. A brief noise pulse may stop the robot, but can never let it drive
// into an actual obstacle while a filter is settling.
bool frontIrBlocked() {
  return frontLeftIr.stableActive || frontRightIr.stableActive ||
         irRawActive(IR_FRONT_LEFT_PIN) || irRawActive(IR_FRONT_RIGHT_PIN);
}

bool rearIrBlocked() {
  return rearIr.stableActive || irRawActive(IR_REAR_PIN);
}

// The HC-SR04 is the primary front safety sensor. The IR sensors are retained
// only as a fallback if the ultrasonic sensor has no valid measurement.
bool frontBlocked(float sonarLimitCm) {
  // 1. Check if the ultrasonic sensor detects a valid obstacle
  if (ultrasonicValid && ultrasonicDistanceCm >= 2.0f && ultrasonicDistanceCm < sonarLimitCm) {
    return true;
  }
  
  // 2. Fall back to IR if:
  //    - Ultrasonic data is invalid
  //    - Distance is < 2.0cm (ultrasonic blind spot or timeout error)
  //    - Ultrasonic reads a clear path (IR acts as a redundant safety check)
  return frontIrBlocked();
}

// Starts the ESP32 RMT receiver before TRIG is released.  The peripheral then
// records the complete ECHO waveform while the CPU is free to run encoders,
// Bluetooth, IMU, and Explore code.
static bool startSonarRmtCapture() {
  if (!sonarRmtReady) return false;

  memset(sonarRmtSymbols, 0, sizeof(sonarRmtSymbols));
  sonarRmtSymbolCount = SONAR_RMT_SYMBOL_CAPACITY;
  return rmtReadAsync(ECHO_PIN, sonarRmtSymbols, &sonarRmtSymbolCount);
}

// An HC-SR04 response contains one HIGH section.  The RMT tick is one
// microsecond, so that HIGH duration is directly the echo time in microseconds.
static uint32_t sonarRmtEchoPulseUs() {
  for (size_t i = 0; i < sonarRmtSymbolCount; ++i) {
    const rmt_data_t &symbol = sonarRmtSymbols[i];
    if (symbol.level0 == HIGH && symbol.duration0 > 0) return symbol.duration0;
    if (symbol.level1 == HIGH && symbol.duration1 > 0) return symbol.duration1;
  }
  return 0;
}

// Publishes an RMT result only from loop context. A missing echo deliberately
// remains a clear-distance reading to preserve autonomous safety behaviour.
static void completeSonarMeasurement(uint32_t now, bool echoReceived,
                                     uint32_t echoPulseUs) {
  if (echoReceived) {
    ultrasonicDistanceCm = constrain(echoPulseUs * 0.01715f, 0.0f,
                                     SONAR_CLEAR_DISTANCE_CM);
  } else {
    ultrasonicDistanceCm = SONAR_CLEAR_DISTANCE_CM;
  }
  ultrasonicValid = true;
  ++ultrasonicSequence;
  lastSonarCycleUs = now;
  sonarState = SONAR_IDLE;
}

// Non-blocking HC-SR04 transaction. RMT captures ECHO in hardware, so encoder
// interrupts and Explore processing cannot make the CPU miss the sound pulse.
void updateUltrasonic() {
  uint32_t now = micros();
  switch (sonarState) {
    case SONAR_IDLE:
      if (elapsedUs(now, lastSonarCycleUs, SONAR_PERIOD_US)) {
        digitalWrite(TRIG_PIN, HIGH);
        sonarStateSinceUs = now;
        sonarState = SONAR_TRIGGER_HIGH;
      }
      break;

    case SONAR_TRIGGER_HIGH:
      if (elapsedUs(now, sonarStateSinceUs, SONAR_TRIGGER_US)) {
        // Arm hardware capture before releasing TRIG, so no echo edge can be
        // lost between the trigger pulse and the next loop iteration.
        sonarRmtCaptureStarted = startSonarRmtCapture();
        digitalWrite(TRIG_PIN, LOW);
        sonarStateSinceUs = now;
        sonarState = SONAR_WAIT_ECHO;
      }
      break;

    case SONAR_WAIT_ECHO: {
      // Check the hardware result before testing the timeout. Therefore a
      // valid pulse is retained even if another task delayed this loop turn.
      if (sonarRmtCaptureStarted && rmtReceiveCompleted(ECHO_PIN)) {
        sonarRmtCaptureStarted = false;
        uint32_t echoPulseUs = sonarRmtEchoPulseUs();
        completeSonarMeasurement(now, echoPulseUs > 0, echoPulseUs);
      } else if (elapsedUs(now, sonarStateSinceUs, SONAR_TIMEOUT_US)) {
        sonarRmtCaptureStarted = false;
        completeSonarMeasurement(now, false, 0);
      }
      break;
    }
  }
}

bool readMpuGyroZ(int16_t &rawGyroZ) {
  Wire.beginTransmission(MPU6050_ADDRESS);
  Wire.write(0x47);  // GYRO_ZOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU6050_ADDRESS, 2, (int)true) != 2) return false;
  rawGyroZ = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

void setupMpu6050() {
  Wire.begin(MPU_SDA_PIN, MPU_SCL_PIN);
  Wire.setClock(400000);

  Wire.beginTransmission(MPU6050_ADDRESS);
  Wire.write(0x75);  // WHO_AM_I
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)MPU6050_ADDRESS, 1, (int)true) != 1) {
    Serial.println("MPU6050 not found: using encoder-only heading.");
    return;
  }
  uint8_t whoAmI = Wire.read();
  // MPU6050 returns 0x68/0x69; the I2C-compatible MPU6500 returns 0x70.
  // The power, gyro configuration, low-pass filter, and GYRO_ZOUT registers
  // used by this sketch are compatible with both parts.
  if (whoAmI != 0x68 && whoAmI != 0x69 && whoAmI != 0x70) {
    Serial.printf("MPU WHO_AM_I 0x%02X unsupported: using encoder-only heading.\n", whoAmI);
    return;
  }

  // Wake the sensor, use +/-250 dps, and enable its digital low-pass filter.
  Wire.beginTransmission(MPU6050_ADDRESS);
  Wire.write(0x6B);  // PWR_MGMT_1
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) return;
  Wire.beginTransmission(MPU6050_ADDRESS);
  Wire.write(0x1B);  // GYRO_CONFIG
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) return;
  Wire.beginTransmission(MPU6050_ADDRESS);
  Wire.write(0x1A);  // CONFIG (DLPF)
  Wire.write(0x03);
  if (Wire.endTransmission() != 0) return;

  imuPresent = true;
  imuCalibrating = true;
  imuBiasSamples = 0;
  gyroZBiasAccumulator = 0.0;
  Serial.printf("MPU%s bias calibration started; keep robot still briefly.\n",
                whoAmI == 0x70 ? "6500" : "6050");
}

// The MPU6050 has no magnetometer, so yaw is gyro-integrated and will drift
// slowly over long runs. Encoder heading remains the automatic fallback.
void updateImu(uint32_t now) {
  if (!imuPresent || !elapsedMs(now, lastImuSampleMs, IMU_SAMPLE_MS)) return;
  uint32_t dtMs = now - lastImuSampleMs;
  lastImuSampleMs = now;

  int16_t rawGyroZ;
  if (!readMpuGyroZ(rawGyroZ)) {
    imuPresent = false;
    imuYawReady = false;
    Serial.println("MPU6050 read failed: falling back to encoder heading.");
    return;
  }

  float gyroZDps = (rawGyroZ / MPU_GYRO_SCALE) * GYRO_Z_SIGN;
  if (imuCalibrating) {
    gyroZBiasAccumulator += gyroZDps;
    if (++imuBiasSamples >= IMU_BIAS_SAMPLE_COUNT) {
      gyroZBiasDps = (float)(gyroZBiasAccumulator / IMU_BIAS_SAMPLE_COUNT);
      imuCalibrating = false;
      imuYawReady = true;
      // Preserve current odometry heading rather than creating a discontinuity.
      imuYawRad = encoderHeadingRad;
      Serial.println("MPU6050 yaw calibration complete.");
    }
    return;
  }

  if (imuYawReady) {
    imuYawRad = wrapAngle(imuYawRad + (gyroZDps - gyroZBiasDps) * DEG_TO_RAD * (dtMs / 1000.0f));
  }
}

// ---------------------------------------------------------------------------
// Odometry and occupancy mapping
// ---------------------------------------------------------------------------
void updateOdometry(uint32_t now) {
  if (!elapsedMs(now, lastOdometryMs, ODOMETRY_PERIOD_MS)) return;
  lastOdometryMs = now;

  int32_t fl, fr, rl, rr;
  portENTER_CRITICAL(&encoderMux);
  fl = encoderFLCount;
  fr = encoderFRCount;
  rl = encoderRLCount;
  rr = encoderRRCount;
  encoderFLCount = encoderFRCount = encoderRLCount = encoderRRCount = 0;
  portEXIT_CRITICAL(&encoderMux);

  float leftPulses = (fl + rl) * 0.5f;
  float rightPulses = (fr + rr) * 0.5f;
  float cmPerPulse = WHEEL_CIRCUMFERENCE_CM / ENCODER_PULSES_PER_WHEEL_REV;
  float leftDistance = leftPulses * cmPerPulse;
  float rightDistance = rightPulses * cmPerPulse;
  float centreDistance = (leftDistance + rightDistance) * 0.5f;

  // Keep autonomous position and turn control in the encoder coordinate frame.
  // MPU yaw is optional; without a magnetometer it will drift over long runs.
  encoderHeadingRad = wrapAngle(encoderHeadingRad + (rightDistance - leftDistance) / EFFECTIVE_TRACK_WIDTH_CM);
  headingRad = (USE_IMU_HEADING_FOR_NAVIGATION && imuYawReady)
                 ? imuYawRad : encoderHeadingRad;

  float motionHeading = headingRad;
  worldXcm += centreDistance * cosf(motionHeading);
  worldYcm += centreDistance * sinf(motionHeading);

  int gx = worldToGrid(worldXcm);
  int gy = worldToGrid(worldYcm);
  if (inGrid(gx, gy) && occupancy[gy][gx] != CELL_OBSTACLE) {
    occupancy[gy][gx] = CELL_VISITED;
  }
}
void markObstacleCell(int gx, int gy) {
  if (!inGrid(gx, gy)) return;
  // Never allow a stale sensor projection to make the start/goal unwalkable.
  if (gx == GRID_ORIGIN && gy == GRID_ORIGIN) return;
  occupancy[gy][gx] = CELL_OBSTACLE;
}

void markObstacleAt(float bearingRad, float rangeCm) {
  float x = worldXcm + rangeCm * cosf(bearingRad);
  float y = worldYcm + rangeCm * sinf(bearingRad);
  int gx = worldToGrid(x);
  int gy = worldToGrid(y);
  int currentX = worldToGrid(worldXcm);
  int currentY = worldToGrid(worldYcm);
  // IR sensors often see an object inside the current cell. Project it at
  // least one cell away so A* does not block the robot's own position.
  if (gx == currentX && gy == currentY) {
    gx += (cosf(bearingRad) >= 0.0f) ? 1 : -1;
    gy += (sinf(bearingRad) >= 0.0f) ? 1 : -1;
  }
  markObstacleCell(gx, gy);
}

void updateOccupancyMap(uint32_t now) {
  if (!elapsedMs(now, lastMapUpdateMs, ODOMETRY_PERIOD_MS)) return;
  lastMapUpdateMs = now;

  // Build a map only while exploring.  During F4 the robot must execute the
  // already planned route; continually projecting noisy sonar readings into
  // that same map can mark its next waypoint as blocked and cause pointless
  // replanning.  A confirmed close obstacle is added explicitly just before a
  // Return Home replan instead.
  if (currentMode != MODE_EXPLORE) return;

  float ultrasonicBearing = wrapAngle(headingRad + (servoAngleDeg - 90) * DEG_TO_RAD);
  if (ultrasonicValid && ultrasonicDistanceCm < MAP_MAX_SONAR_CM) {
    markObstacleAt(ultrasonicBearing, ultrasonicDistanceCm);
  }
  if (frontIrBlocked()) {
    markObstacleAt(headingRad, GRID_CELL_CM);
  }
  if (rearIrBlocked()) {
    markObstacleAt(wrapAngle(headingRad + PI), GRID_CELL_CM);
  }
}

// ---------------------------------------------------------------------------
// Fixed-memory, incremental A* path planner
// ---------------------------------------------------------------------------
void beginPathPlan() {
  int startX = worldToGrid(worldXcm);
  int startY = worldToGrid(worldYcm);
  if (!inGrid(startX, startY)) {
    plannerState = PLANNER_FAILED;
    return;
  }

  // Clear 3x3 radius around robot start position
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      if (inGrid(startX + dx, startY + dy)) {
        occupancy[startY + dy][startX + dx] = CELL_FREE;
      }
    }
  }

  // Clear 3x3 radius around Home origin (0,0)
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      if (inGrid(GRID_ORIGIN + dx, GRID_ORIGIN + dy)) {
        occupancy[GRID_ORIGIN + dy][GRID_ORIGIN + dx] = CELL_FREE;
      }
    }
  }

  plannerStartIndex = gridIndex(startX, startY);
  plannerGoalIndex = gridIndex(GRID_ORIGIN, GRID_ORIGIN);
  
  for (int i = 0; i < GRID_NODE_COUNT; ++i) {
    astarGScore[i] = 30000;
    astarParent[i] = -1;
    astarOpen[i] = false;
    astarClosed[i] = false;
  }
  astarGScore[plannerStartIndex] = 0;
  astarOpen[plannerStartIndex] = true;
  pathLength = 0;
  pathIndex = 0;
  plannerState = PLANNER_SEARCHING;
}

bool cellIsTraversable(int index) {
  int gx, gy;
  indexToGrid(index, gx, gy);
  return occupancy[gy][gx] != CELL_OBSTACLE;
}

void reconstructPath() {
  pathLength = 0;
  int current = plannerGoalIndex;
  while (current >= 0 && pathLength < GRID_NODE_COUNT) {
    pathCells[pathLength++] = current;
    if (current == plannerStartIndex) break;
    current = astarParent[current];
  }
  if (pathLength == 0 || pathCells[pathLength - 1] != plannerStartIndex) {
    plannerState = PLANNER_FAILED;
    return;
  }
  for (int left = 0, right = pathLength - 1; left < right; ++left, --right) {
    int temporary = pathCells[left];
    pathCells[left] = pathCells[right];
    pathCells[right] = temporary;
  }
  pathIndex = (pathLength > 1) ? 1 : pathLength;
  plannerState = PLANNER_FOUND;
}

// Expand only a few nodes per loop, preventing large maps from stalling SPP
// parsing, ultrasonic timing, or safety checks.
void updateAStarPlanner() {
  if (plannerState != PLANNER_SEARCHING) return;
  static const int dx[4] = {1, -1, 0, 0};
  static const int dy[4] = {0, 0, 1, -1};

  for (uint8_t expansion = 0; expansion < ASTAR_EXPANSIONS_PER_UPDATE; ++expansion) {
    int current = -1;
    int bestF = 32767;
    for (int i = 0; i < GRID_NODE_COUNT; ++i) {
      if (!astarOpen[i] || astarClosed[i]) continue;
      int f = astarGScore[i] + manhattanHeuristic(i, plannerGoalIndex);
      if (f < bestF) {
        bestF = f;
        current = i;
      }
    }

    if (current < 0) {
      plannerState = PLANNER_FAILED;
      return;
    }
    if (current == plannerGoalIndex) {
      reconstructPath();
      return;
    }

    astarOpen[current] = false;
    astarClosed[current] = true;
    int currentX, currentY;
    indexToGrid(current, currentX, currentY);
    for (uint8_t neighborNumber = 0; neighborNumber < 4; ++neighborNumber) {
      int nextX = currentX + dx[neighborNumber];
      int nextY = currentY + dy[neighborNumber];
      if (!inGrid(nextX, nextY)) continue;
      int next = gridIndex(nextX, nextY);
      if (astarClosed[next] || !cellIsTraversable(next)) continue;
      int candidateG = astarGScore[current] + 1;
      if (!astarOpen[next] || candidateG < astarGScore[next]) {
        astarParent[next] = current;
        astarGScore[next] = candidateG;
        astarOpen[next] = true;
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Bluetooth/USB command parser
// ---------------------------------------------------------------------------
void sendStatus(const char *message) {
  Serial.println(message);
  if (bluetoothStarted && SerialBT.hasClient()) SerialBT.println(message);
}

void updateBluetoothConnectionStatus() {
  if (!bluetoothStarted) return;
  bool connected = SerialBT.hasClient();
  if (connected == bluetoothClientWasConnected) return;
  bluetoothClientWasConnected = connected;
  Serial.println(connected ? "Bluetooth SPP client connected." : "Bluetooth SPP client disconnected.");
}

void trimInPlace(char *text) {
  char *first = text;
  while (*first && isspace((unsigned char)*first)) ++first;
  if (first != text) memmove(text, first, strlen(first) + 1);
  size_t length = strlen(text);
  while (length > 0 && isspace((unsigned char)text[length - 1])) {
    text[--length] = '\0';
  }
}

bool parseMoveCommand(char *command, int &throttle, int &steering) {
  char *save = nullptr;
  char *verb = strtok_r(command, ",", &save);
  char *throttleToken = strtok_r(nullptr, ",", &save);
  char *steeringToken = strtok_r(nullptr, ",", &save);
  char *extra = strtok_r(nullptr, ",", &save);
  if (!verb || !throttleToken || !steeringToken || extra || strcmp(verb, "MOVE") != 0) return false;

  char *endThrottle = nullptr;
  char *endSteering = nullptr;
  long parsedThrottle = strtol(throttleToken, &endThrottle, 10);
  long parsedSteering = strtol(steeringToken, &endSteering, 10);
  while (endThrottle && isspace((unsigned char)*endThrottle)) ++endThrottle;
  while (endSteering && isspace((unsigned char)*endSteering)) ++endSteering;
  if (!endThrottle || !endSteering || *endThrottle != '\0' || *endSteering != '\0') return false;

  throttle = constrain(parsedThrottle, -100L, 100L);
  steering = constrain(parsedSteering, -100L, 100L);
  return true;
}

void enterMode(RobotMode requestedMode) {
  stopMotors();
  manualThrottle = 0;
  manualSteering = 0;
  manualSafetyState = MANUAL_SAFETY_NORMAL;
  brakeUntilMs = 0;
  currentMode = requestedMode;

  if (requestedMode == MODE_MANUAL) {
    // F1 is the explicit safe re-arm action after an emergency stop.
    emergencyStopLatched = false;
    lastBluetoothCommandMs = millis();
    sendStatus("OK,F1,MANUAL");
  } else if (requestedMode == MODE_EXPLORE) {
    if (emergencyStopLatched) {
      sendStatus("ERR,EMERGENCY_LATCHED,SEND_F1_TO_REARM");
      return;
    }
    setServoAngle(90);
    exploreState = EXPLORE_CRUISE;
    exploreObstacleSequence = ultrasonicSequence;
    exploreObstacleSamples = 0;
    sendStatus("OK,F2,EXPLORE");
  } else if (requestedMode == MODE_HAND_FOLLOW) {
    if (emergencyStopLatched) {
      sendStatus("ERR,EMERGENCY_LATCHED,SEND_F1_TO_REARM");
      return;
    }
    handFollowLostSamples = 0;
    handFollowWasMoving = false;
    handFollowState = HAND_FOLLOW_TRACKING;
    handFollowStateSinceMs = millis();
    handFollowSampleSequence = ultrasonicSequence;
    setServoAngle(HAND_SCAN_CENTER_DEG);
    sendStatus("OK,F3,HAND_FOLLOW");
  } else {
    if (emergencyStopLatched) {
      sendStatus("ERR,EMERGENCY_LATCHED,SEND_F1_TO_REARM");
      return;
    }
    setServoAngle(90);
    returnMLineStartXcm = worldXcm;
    returnMLineStartYcm = worldYcm;
    returnHitXcm = worldXcm;
    returnHitYcm = worldYcm;
    returnHitDistanceToHomeCm = 0.0f;
    returnWallTravelCm = 0.0f;
    returnWallDepartedMLine = false;
    returnState = RETURN_CENTER_SENSOR;
    returnStateSinceMs = millis();
    sendStatus("OK,F4,RETURN_HOME");
  }
}

void handleCommand(char *command, bool receivedFromBluetooth) {
  trimInPlace(command);
  if (*command == '\0') return;
  if (receivedFromBluetooth) lastBluetoothCommandMs = millis();

  if (strcmp(command, "F1") == 0) {
    enterMode(MODE_MANUAL);
    return;
  }
  if (strcmp(command, "F2") == 0) {
    enterMode(MODE_EXPLORE);
    return;
  }
  if (strcmp(command, "F3") == 0) {
    enterMode(MODE_HAND_FOLLOW);
    return;
  }
  if (strcmp(command, "F4") == 0) {
    enterMode(MODE_RETURN_HOME);
    return;
  }
  if (strcmp(command, "BRAKE") == 0) {
    // Brake always returns the robot to a stopped manual state. Otherwise an
    // autonomous mode could resume immediately after the braking pulse.
    currentMode = MODE_MANUAL;
    manualThrottle = 0;
    manualSteering = 0;
    manualSafetyState = MANUAL_SAFETY_NORMAL;
    brakeUntilMs = millis() + ACTIVE_BRAKE_MS;
    activeBrake();
    sendStatus("OK,BRAKE");
    return;
  }
  if (strcmp(command, "EMERGENCY_STOP") == 0) {
    emergencyStopLatched = true;
    manualThrottle = 0;
    manualSteering = 0;
    manualSafetyState = MANUAL_SAFETY_NORMAL;
    brakeUntilMs = 0;
    stopMotors();
    sendStatus("OK,EMERGENCY_STOP,F1_TO_REARM");
    return;
  }

  // parseMoveCommand tokenizes the input, so work on a private copy.
  char moveCopy[CommandParser::CAPACITY];
  strncpy(moveCopy, command, sizeof(moveCopy) - 1);
  moveCopy[sizeof(moveCopy) - 1] = '\0';
  int requestedThrottle, requestedSteering;
  if (parseMoveCommand(moveCopy, requestedThrottle, requestedSteering)) {
    if (emergencyStopLatched) {
      sendStatus("ERR,EMERGENCY_LATCHED,SEND_F1_TO_REARM");
    } else if (currentMode != MODE_MANUAL) {
      sendStatus("ERR,MOVE_REQUIRES_F1");
    } else {
      manualThrottle = requestedThrottle;
      manualSteering = requestedSteering;
      brakeUntilMs = 0;
      // A valid MOVE is the command watchdog heartbeat.
      if (!receivedFromBluetooth) lastBluetoothCommandMs = millis();
      sendStatus("OK,MOVE");
    }
    return;
  }
  sendStatus("ERR,UNKNOWN_COMMAND");
}

// Processes bounded amounts of input per loop so a noisy serial source cannot
// starve the real-time state machine.
void pollCommandInput(Stream &port, CommandParser &parser, bool receivedFromBluetooth) {
  constexpr uint8_t MAX_BYTES_PER_LOOP = 48;
  uint8_t processed = 0;
  while (port.available() > 0 && processed++ < MAX_BYTES_PER_LOOP) {
    char incoming = (char)port.read();
    if (incoming == '\r' || incoming == '\n') {
      if (!parser.discardUntilNewline && parser.length > 0) {
        parser.buffer[parser.length] = '\0';
        handleCommand(parser.buffer, receivedFromBluetooth);
      }
      parser.length = 0;
      parser.discardUntilNewline = false;
      continue;
    }
    if (parser.discardUntilNewline) continue;
    if (parser.length >= CommandParser::CAPACITY - 1) {
      parser.length = 0;
      parser.discardUntilNewline = true;
      continue;
    }
    parser.buffer[parser.length++] = incoming;
  }
}

// ---------------------------------------------------------------------------
// Mode state machines
// ---------------------------------------------------------------------------
static bool manualFrontDangerouslyClose() {
  return frontIrBlocked() ||
         (ultrasonicValid && ultrasonicDistanceCm >= 2.0f &&
          ultrasonicDistanceCm < MANUAL_DANGER_CLOSE_CM);
}

// The sonar is already capable of reading hundreds of centimetres away.  This
// speed governor starts using that range long before the fixed stop distance,
// so a full-forward joystick command cannot carry the car into an obstacle at
// its maximum speed.
// The HC-SR04 beam angle is fixed by its hardware.  This maps the requested
// speed to a *protective distance*: at very low speed it is essentially the
// danger-close zone, and it expands continuously as speed rises.
static float speedResponseRatio(int requestedPercent) {
  int speed = constrain(abs(requestedPercent), 0, 100);
  if (speed <= SPEED_AWARE_SLOW_PERCENT) return 0.0f;
  return (float)(speed - SPEED_AWARE_SLOW_PERCENT) /
         (100 - SPEED_AWARE_SLOW_PERCENT);
}

static float manualForwardStopDistance(int requestedPercent) {
  return MANUAL_DANGER_CLOSE_CM + speedResponseRatio(requestedPercent) *
         (MANUAL_FRONT_STOP_CM - MANUAL_DANGER_CLOSE_CM);
}

static float speedAwareSlowdownDistance(int requestedPercent,
                                        float stopDistanceCm,
                                        float maxSlowdownDistanceCm) {
  float ratio = speedResponseRatio(requestedPercent);
  return stopDistanceCm + ratio * (maxSlowdownDistanceCm - stopDistanceCm);
}

static int manualForwardSpeed(int requestedPercent) {
  int requested = constrain(requestedPercent, 0, 100);
  float stopDistanceCm = manualForwardStopDistance(requested);
  float slowdownDistanceCm = speedAwareSlowdownDistance(
      requested, stopDistanceCm, MANUAL_SLOWDOWN_START_CM);
  if (!ultrasonicValid) return requested;
  if (ultrasonicDistanceCm <= stopDistanceCm) return 0;
  if (slowdownDistanceCm <= stopDistanceCm ||
      ultrasonicDistanceCm >= slowdownDistanceCm) return requested;

  float ratio = (ultrasonicDistanceCm - stopDistanceCm) /
                (slowdownDistanceCm - stopDistanceCm);
  int crawl = min(requested, MANUAL_CRAWL_PERCENT);
  return crawl + (int)lroundf(constrain(ratio, 0.0f, 1.0f) *
                              (requested - crawl));
}

static void beginManualEscape(uint32_t now) {
  activeBrake();
  manualSafetyState = MANUAL_SAFETY_BRAKING;
  manualSafetyStateSinceMs = now;
}

static bool manualEscapeDistanceReached() {
  float dx = worldXcm - manualEscapeStartXcm;
  float dy = worldYcm - manualEscapeStartYcm;
  return sqrtf(dx * dx + dy * dy) >= MANUAL_ESCAPE_DISTANCE_CM;
}

static bool runManualSafetyRecovery(uint32_t now) {
  switch (manualSafetyState) {
    case MANUAL_SAFETY_NORMAL:
      return false;

    case MANUAL_SAFETY_BRAKING:
      activeBrake();
      if (elapsedMs(now, manualSafetyStateSinceMs, MANUAL_ESCAPE_BRAKE_MS)) {
        stopMotors();
        manualEscapeStartXcm = worldXcm;
        manualEscapeStartYcm = worldYcm;
        manualSafetyStateSinceMs = now;
        manualSafetyState = MANUAL_SAFETY_REVERSING;
      }
      return true;

    case MANUAL_SAFETY_REVERSING:
      if (rearIrBlocked() || manualEscapeDistanceReached() ||
          elapsedMs(now, manualSafetyStateSinceMs, MANUAL_ESCAPE_TIMEOUT_MS)) {
        stopMotors();
        manualSafetyState = MANUAL_SAFETY_WAIT_FOR_RELEASE;
      } else {
        driveDifferential(-MANUAL_ESCAPE_PERCENT, 0);
      }
      return true;

    case MANUAL_SAFETY_WAIT_FOR_RELEASE:
      // Do not repeatedly drive into the same object while a joystick/app is
      // still holding forward. Releasing forward explicitly re-arms motion.
      stopMotors();
      if (manualThrottle <= 0) manualSafetyState = MANUAL_SAFETY_NORMAL;
      return true;
  }
  return true;
}

void runManualMode(uint32_t now) {
  if (emergencyStopLatched) {
    stopMotors();
    return;
  }
  if ((uint32_t)(now - lastBluetoothCommandMs) > MANUAL_WATCHDOG_MS) {
    // The watchdog is direction-neutral: it always de-energizes the drive.
    manualThrottle = 0;
    manualSteering = 0;
    manualSafetyState = MANUAL_SAFETY_NORMAL;
    stopMotors();
    return;
  }
  if ((int32_t)(brakeUntilMs - now) > 0) {
    activeBrake();
    return;
  }
  if (brakeUntilMs != 0) {
    brakeUntilMs = 0;
    stopMotors();
    return;
  }

  if (runManualSafetyRecovery(now)) return;

  if (manualThrottle > 0) {
    // IR is the immediate, dangerous-close guard. The sonar reaches farther
    // ahead and reduces speed first; it also initiates the short escape if the
    // obstacle still becomes critically close.
    if (manualFrontDangerouslyClose()) {
      beginManualEscape(now);
      return;
    }
    if (frontBlocked(manualForwardStopDistance(manualThrottle))) {
      stopMotors();
      return;
    }
    int safeThrottle = manualForwardSpeed(manualThrottle);
    if (safeThrottle == 0) {
      stopMotors();
    } else {
      driveDifferential(safeThrottle, manualSteering);
    }
    return;
  }
  if (manualThrottle < 0 && rearIrBlocked()) {
    stopMotors();
    return;
  }
  driveDifferential(manualThrottle, manualSteering);
}

void startExploreTurn(int direction, uint32_t now) {
  turnTargetHeadingRad = wrapAngle(headingRad + direction * exploreTurnAngleRad);
  turnStartedMs = now;
  exploreTurnTimeoutMs = (exploreTurnAngleRad > EXPLORE_TURN_ANGLE_RAD)
                          ? EXPLORE_ESCAPE_TURN_TIMEOUT_MS : MAX_TURN_TIME_MS;
  exploreState = EXPLORE_TURN;
}

// Capture three fresh measurements only after the servo has settled. The
// median rejects a one-off short echo from the servo bracket/chassis and a
// one-off long/no-echo result without reducing obstacle safety.
void beginExploreScanCapture(uint32_t now) {
  exploreScanSampleCount = 0;
  scanSequenceAtStart = ultrasonicSequence;
  exploreScanCaptureStartedMs = now;
}

bool captureExploreScanSample() {
  if (ultrasonicSequence == scanSequenceAtStart) return false;
  scanSequenceAtStart = ultrasonicSequence;
  if (exploreScanSampleCount < EXPLORE_SCAN_SAMPLES) {
    exploreScanSamples[exploreScanSampleCount++] = usableSonarDistance();
  }
  return exploreScanSampleCount >= EXPLORE_SCAN_SAMPLES;
}

float medianExploreScanDistance() {
  float ordered[EXPLORE_SCAN_SAMPLES];
  for (uint8_t i = 0; i < EXPLORE_SCAN_SAMPLES; ++i) ordered[i] = exploreScanSamples[i];
  for (uint8_t i = 0; i < EXPLORE_SCAN_SAMPLES - 1; ++i) {
    for (uint8_t j = i + 1; j < EXPLORE_SCAN_SAMPLES; ++j) {
      if (ordered[j] < ordered[i]) {
        float temporary = ordered[i];
        ordered[i] = ordered[j];
        ordered[j] = temporary;
      }
    }
  }
  return ordered[EXPLORE_SCAN_SAMPLES / 2];
}

// With an absent or stalled sonar update, regard that scan direction as
// blocked. That is conservative, and—unlike waiting forever—lets Explore
// complete its escape turn and continue searching.
float completedExploreScanDistance(uint32_t now) {
  if (exploreScanSampleCount >= EXPLORE_SCAN_SAMPLES) {
    return medianExploreScanDistance();
  }
  if (elapsedMs(now, exploreScanCaptureStartedMs, EXPLORE_SCAN_TIMEOUT_MS)) {
    return 0.0f;
  }
  return -1.0f;  // Still collecting fresh samples.
}

// A forward autonomous danger is either a critical ultrasonic reading or a
// front IR hit. IR stays an immediate close-range backup, while the ultrasonic
// sensor is the primary range sensor for cruise/braking decisions.
bool exploreHardStopDetected() {
  return frontIrBlocked() ||
         (ultrasonicValid && ultrasonicDistanceCm < CRITICAL_DIST_CM);
}

// Smoothly reduce forward power between the long-range warning distance and
// CRITICAL_DIST_CM. The crawl PWM is deliberately above the measured motor
// stiction threshold for this 4WD L298N platform.
int exploreForwardPercent() {
  if (!ultrasonicValid || ultrasonicDistanceCm < CRITICAL_DIST_CM) return 0;
  float slowdownDistanceCm = speedAwareSlowdownDistance(
      EXPLORE_FORWARD_PERCENT, CRITICAL_DIST_CM, EXPLORE_SLOWDOWN_START_CM);
  if (ultrasonicDistanceCm > slowdownDistanceCm) return EXPLORE_FORWARD_PERCENT;

  float ratio = (ultrasonicDistanceCm - CRITICAL_DIST_CM) /
                (slowdownDistanceCm - CRITICAL_DIST_CM);
  ratio = constrain(ratio, 0.0f, 1.0f);
  return EXPLORE_CRAWL_PERCENT +
         (int)lroundf(ratio * (EXPLORE_FORWARD_PERCENT - EXPLORE_CRAWL_PERCENT));
}

void beginExploreRecovery(uint32_t now) {
  // Active braking gives the car an immediate stop before it starts its escape.
  activeBrake();
  exploreStateSinceMs = now;
  exploreState = EXPLORE_HARD_STOP;
  Serial.println("EXPLORE: hard stop -> recovery");
}

void runExploreMode(uint32_t now) {
  if (emergencyStopLatched) {
    stopMotors();
    return;
  }

  switch (exploreState) {
    case EXPLORE_CRUISE: {
      setServoAngle(90);  // The forward range reading is always centre-facing.
      exploreTurnAngleRad = EXPLORE_TURN_ANGLE_RAD;
      if (!ultrasonicValid) {
        stopMotors();      // Fail safe until a usable primary-sensor reading exists.
      } else if (exploreHardStopDetected()) {
        beginExploreRecovery(now);
      } else {
        driveDifferential(exploreForwardPercent(), 0);
      }
      break;
    }

    case EXPLORE_HARD_STOP:
      activeBrake();
      if (elapsedMs(now, exploreStateSinceMs, EXPLORE_BRAKE_HOLD_MS)) {
        stopMotors();
        exploreStateSinceMs = now;
        exploreState = EXPLORE_REVERSE;
      }
      break;

    case EXPLORE_REVERSE:
      // A front obstacle remains expected here; rear IR is the reverse safety.
      if (rearIrBlocked() || elapsedMs(now, exploreStateSinceMs, EXPLORE_REVERSE_MS)) {
        stopMotors();
        setServoAngle(150);             // Scan left first.
        exploreStateSinceMs = now;
        exploreState = EXPLORE_SCAN_LEFT_SETTLE;
      } else {
        driveDifferential(-EXPLORE_REVERSE_PERCENT, 0);
      }
      break;

    case EXPLORE_SCAN_LEFT_SETTLE:
      stopMotors();
      if (elapsedMs(now, exploreStateSinceMs, EXPLORE_SERVO_SETTLE_MS)) {
        beginExploreScanCapture(now);
        exploreState = EXPLORE_SCAN_LEFT_READ;
      }
      break;

    case EXPLORE_SCAN_LEFT_READ:
      stopMotors();
      captureExploreScanSample();
      {
        float completedDistance = completedExploreScanDistance(now);
        if (completedDistance < 0.0f) break;
        scanDistanceLeft = completedDistance;
        setServoAngle(30);              // Then scan right.
        exploreStateSinceMs = now;
        exploreState = EXPLORE_SCAN_RIGHT_SETTLE;
      }
      break;

    case EXPLORE_SCAN_RIGHT_SETTLE:
      stopMotors();
      if (elapsedMs(now, exploreStateSinceMs, EXPLORE_SERVO_SETTLE_MS)) {
        beginExploreScanCapture(now);
        exploreState = EXPLORE_SCAN_RIGHT_READ;
      }
      break;

    case EXPLORE_SCAN_RIGHT_READ:
      stopMotors();
      captureExploreScanSample();
      {
        float completedDistance = completedExploreScanDistance(now);
        if (completedDistance < 0.0f) break;
        scanDistanceRight = completedDistance;
        bool bothSidesBlocked = scanDistanceLeft < EXPLORE_MIN_ESCAPE_OPENING_CM &&
                                scanDistanceRight < EXPLORE_MIN_ESCAPE_OPENING_CM;
        exploreTurnRight = scanDistanceRight >= scanDistanceLeft;
        exploreTurnAngleRad = bothSidesBlocked ? EXPLORE_ESCAPE_TURN_ANGLE_RAD
                                                : EXPLORE_TURN_ANGLE_RAD;
        setServoAngle(90);              // Centre before the tank turn.
        exploreStateSinceMs = now;
        exploreState = EXPLORE_CENTER_SETTLE;
        Serial.printf("EXPLORE: L %.1f cm, R %.1f cm -> %s %.0f deg\n",
                      scanDistanceLeft, scanDistanceRight,
                      exploreTurnRight ? "right" : "left",
                      exploreTurnAngleRad * RAD_TO_DEG);
      }
      break;

    case EXPLORE_CENTER_SETTLE:
      stopMotors();
      if (elapsedMs(now, exploreStateSinceMs, EXPLORE_SERVO_SETTLE_MS)) {
        // Heading is positive to the left (counter-clockwise), while a right
        // choice is negative. Turn to the intended angle instead of blindly
        // applying motor power for a fixed time.
        startExploreTurn(exploreTurnRight ? -1 : 1, now);
      }
      break;

    case EXPLORE_TURN: {
      float error = wrapAngle(turnTargetHeadingRad - headingRad);
      if (fabsf(error) <= TURN_TOLERANCE_RAD ||
          elapsedMs(now, turnStartedMs, exploreTurnTimeoutMs)) {
        stopMotors();
        exploreState = EXPLORE_CRUISE;
      } else {
        int direction = (error > 0.0f) ? 1 : -1;
        driveTank(-direction * EXPLORE_TURN_PERCENT,
                  direction * EXPLORE_TURN_PERCENT);
      }
      break;
    }
  }
}

static bool isHandDistance(float distanceCm) {
  return ultrasonicValid && distanceCm >= HAND_SCAN_MIN_CM &&
         distanceCm <= HAND_SCAN_MAX_CM;
}

static bool captureHandSearch(float &destinationCm) {
  if (ultrasonicSequence == handFollowSampleSequence) return false;
  handFollowSampleSequence = ultrasonicSequence;
  destinationCm = usableSonarDistance();
  return true;
}

static void beginHandSearchLeg(int angleDeg, HandFollowState settleState,
                               uint32_t now) {
  setServoAngle(angleDeg);
  handFollowState = settleState;
  handFollowStateSinceMs = now;
  handFollowSampleSequence = ultrasonicSequence;
}

static void finishHandSearch(uint32_t now) {
  const float distances[] = {handScanLeftCm, handScanCenterCm, handScanRightCm};
  const int angles[] = {HAND_SCAN_LEFT_DEG, HAND_SCAN_CENTER_DEG, HAND_SCAN_RIGHT_DEG};

  bool foundHand = false;
  float closestDistance = SONAR_CLEAR_DISTANCE_CM;
  int closestAngle = HAND_SCAN_CENTER_DEG;
  for (uint8_t i = 0; i < 3; ++i) {
    if (!isHandDistance(distances[i])) continue;
    if (!foundHand || distances[i] < closestDistance) {
      foundHand = true;
      closestDistance = distances[i];
      closestAngle = angles[i];
    }
  }

  if (!foundHand) {
    // Stay stopped, then repeat the sweep.  The servo is never swept while a
    // hand is being tracked normally.
    beginHandSearchLeg(HAND_SCAN_LEFT_DEG, HAND_SEARCH_LEFT_SETTLE, now);
    return;
  }

  // The scan has done its job. Centre the sensor again and use a brief
  // one-side pivot to face the detected bearing before resuming the original
  // straight forward/reverse hand-follow behaviour.
  handSearchTurnDirection = (closestAngle > HAND_SCAN_CENTER_DEG) ? 1 :
                            (closestAngle < HAND_SCAN_CENTER_DEG) ? -1 : 0;
  setServoAngle(HAND_SCAN_CENTER_DEG);
  handFollowStateSinceMs = now;

  if (handSearchTurnDirection == 0) {
    handFollowState = HAND_SEARCH_RECENTERING;
  } else {
    handSearchTurnTargetRad = wrapAngle(headingRad +
                                        handSearchTurnDirection * HAND_SEARCH_TURN_RAD);
    handSearchTurnStartedMs = now;
    handFollowState = HAND_SEARCH_TURNING;
  }
}

static void runHandSearch(uint32_t now) {
  switch (handFollowState) {
    case HAND_SEARCH_LEFT_SETTLE:
      stopMotors();
      if (elapsedMs(now, handFollowStateSinceMs, HAND_SCAN_SERVO_SETTLE_MS)) {
        handFollowSampleSequence = ultrasonicSequence;
        handFollowState = HAND_SEARCH_LEFT_READ;
      }
      break;

    case HAND_SEARCH_LEFT_READ:
      stopMotors();
      if (captureHandSearch(handScanLeftCm)) {
        beginHandSearchLeg(HAND_SCAN_CENTER_DEG, HAND_SEARCH_CENTER_SETTLE, now);
      }
      break;

    case HAND_SEARCH_CENTER_SETTLE:
      stopMotors();
      if (elapsedMs(now, handFollowStateSinceMs, HAND_SCAN_SERVO_SETTLE_MS)) {
        handFollowSampleSequence = ultrasonicSequence;
        handFollowState = HAND_SEARCH_CENTER_READ;
      }
      break;

    case HAND_SEARCH_CENTER_READ:
      stopMotors();
      if (captureHandSearch(handScanCenterCm)) {
        beginHandSearchLeg(HAND_SCAN_RIGHT_DEG, HAND_SEARCH_RIGHT_SETTLE, now);
      }
      break;

    case HAND_SEARCH_RIGHT_SETTLE:
      stopMotors();
      if (elapsedMs(now, handFollowStateSinceMs, HAND_SCAN_SERVO_SETTLE_MS)) {
        handFollowSampleSequence = ultrasonicSequence;
        handFollowState = HAND_SEARCH_RIGHT_READ;
      }
      break;

    case HAND_SEARCH_RIGHT_READ:
      stopMotors();
      if (captureHandSearch(handScanRightCm)) {
        finishHandSearch(now);
      }
      break;

    case HAND_SEARCH_TURNING: {
      float error = wrapAngle(handSearchTurnTargetRad - headingRad);
      if (fabsf(error) <= TURN_TOLERANCE_RAD ||
          elapsedMs(now, handSearchTurnStartedMs, HAND_SEARCH_TURN_TIMEOUT_MS)) {
        stopMotors();
        handFollowStateSinceMs = now;
        handFollowState = HAND_SEARCH_RECENTERING;
      } else if (handSearchTurnDirection > 0) {
        // Hand was to the left: right wheels move, left wheels remain idle.
        driveTank(0, HAND_SEARCH_TURN_PERCENT);
      } else {
        // Hand was to the right: left wheels move, right wheels remain idle.
        driveTank(HAND_SEARCH_TURN_PERCENT, 0);
      }
      break;
    }

    case HAND_SEARCH_RECENTERING:
      stopMotors();
      if (elapsedMs(now, handFollowStateSinceMs, HAND_SCAN_SERVO_SETTLE_MS)) {
        handFollowLostSamples = 0;
        handFollowSampleSequence = ultrasonicSequence;
        handFollowState = HAND_FOLLOW_TRACKING;
      }
      break;

    case HAND_FOLLOW_TRACKING:
      break;
  }
}

static void runOriginalHandFollow(uint32_t now) {
  setServoAngle(HAND_SCAN_CENTER_DEG);
  const float distanceCm = ultrasonicDistanceCm;
  if (!ultrasonicValid || distanceCm <= 0.0f ||
      distanceCm > HAND_FOLLOW_LOST_TARGET_CM) {
    // Count only fresh ultrasonic readings. A single missed echo merely
    // pauses the car; three misses start a scan to reacquire the hand.
    if (ultrasonicSequence != handFollowSampleSequence) {
      handFollowSampleSequence = ultrasonicSequence;
      if (handFollowLostSamples < 255) ++handFollowLostSamples;
    }
    stopMotors();
    if (handFollowLostSamples > 3) {
      beginHandSearchLeg(HAND_SCAN_LEFT_DEG, HAND_SEARCH_LEFT_SETTLE, now);
    }
    return;
  }

  handFollowLostSamples = 0;
  if (distanceCm > HAND_FOLLOW_FORWARD_LIMIT_CM) {
    handFollowWasMoving = true;
    float ratio = (distanceCm - HAND_FOLLOW_FORWARD_LIMIT_CM) /
                  (HAND_FOLLOW_LOST_TARGET_CM - HAND_FOLLOW_FORWARD_LIMIT_CM);
    int percent = HAND_FOLLOW_MIN_PERCENT +
                  (int)lroundf(constrain(ratio, 0.0f, 1.0f) *
                               (HAND_FOLLOW_MAX_PERCENT - HAND_FOLLOW_MIN_PERCENT));
    driveDifferential(percent, 0);
  } else if (distanceCm < HAND_FOLLOW_REVERSE_LIMIT_CM) {
    handFollowWasMoving = true;
    if (rearIrBlocked()) {
      stopMotors();
    } else {
      float ratio = (HAND_FOLLOW_REVERSE_LIMIT_CM - distanceCm) /
                    HAND_FOLLOW_REVERSE_LIMIT_CM;
      int percent = HAND_FOLLOW_MIN_PERCENT +
                    (int)lroundf(constrain(ratio, 0.0f, 1.0f) *
                                 (HAND_FOLLOW_MAX_PERCENT - HAND_FOLLOW_MIN_PERCENT));
      driveDifferential(-percent, 0);
    }
  } else {
    // Original 10..20 cm deadband: brief brake, then coast stop.
    if (handFollowWasMoving) {
      handFollowBrakeStartMs = now;
      handFollowWasMoving = false;
    }
    if ((uint32_t)(now - handFollowBrakeStartMs) < 150) {
      activeBrake();
    } else {
      stopMotors();
    }
  }
}

void runHandFollowMode(uint32_t now) {
  if (emergencyStopLatched) {
    stopMotors();
    return;
  }

  // Keep the original immediate close-range behaviour in every hand-follow
  // state, including while the servo is searching for a lost hand.
  if (frontIrBlocked()) {
    handFollowWasMoving = true;
    if (rearIrBlocked()) {
      stopMotors();
    } else {
      driveDifferential(-HAND_FOLLOW_MAX_PERCENT, 0);
    }
    return;
  }

  if (handFollowState == HAND_FOLLOW_TRACKING) {
    runOriginalHandFollow(now);
  } else {
    runHandSearch(now);
  }
}

static float distanceToHomeCm() {
  return sqrtf(worldXcm * worldXcm + worldYcm * worldYcm);
}

static bool returnHomeReached() {
  return distanceToHomeCm() <= HOME_ARRIVAL_CM;
}

static void completeReturnHome() {
  stopMotors();
  returnState = RETURN_COMPLETE;
  sendStatus("OK,HOME_REACHED");
}

static int returnForwardSpeed() {
  float slowdownDistanceCm = speedAwareSlowdownDistance(
      RETURN_FORWARD_PERCENT, RETURN_FRONT_STOP_CM, RETURN_SLOWDOWN_START_CM);
  if (!ultrasonicValid || ultrasonicDistanceCm >= slowdownDistanceCm) {
    return RETURN_FORWARD_PERCENT;
  }
  if (ultrasonicDistanceCm <= RETURN_FRONT_STOP_CM) return 0;

  float ratio = (ultrasonicDistanceCm - RETURN_FRONT_STOP_CM) /
                (slowdownDistanceCm - RETURN_FRONT_STOP_CM);
  constexpr int RETURN_CRAWL_PERCENT = 50;
  return RETURN_CRAWL_PERCENT +
         (int)lroundf(constrain(ratio, 0.0f, 1.0f) *
                      (RETURN_FORWARD_PERCENT - RETURN_CRAWL_PERCENT));
}

static float distanceToMLineCm() {
  float lineX = -returnMLineStartXcm;
  float lineY = -returnMLineStartYcm;
  float lineLength = sqrtf(lineX * lineX + lineY * lineY);
  if (lineLength < 1.0f) return 0.0f;
  float pointX = worldXcm - returnMLineStartXcm;
  float pointY = worldYcm - returnMLineStartYcm;
  return fabsf(lineX * pointY - lineY * pointX) / lineLength;
}

static float distanceToReturnHitCm() {
  float dx = worldXcm - returnHitXcm;
  float dy = worldYcm - returnHitYcm;
  return sqrtf(dx * dx + dy * dy);
}

static bool bug2LeavePointReached() {
  return returnWallDepartedMLine &&
         distanceToMLineCm() <= BUG2_MLINE_TOLERANCE_CM &&
         distanceToHomeCm() < returnHitDistanceToHomeCm - BUG2_LEAVE_PROGRESS_CM;
}

static void beginBug2Hit(uint32_t now) {
  returnHitXcm = worldXcm;
  returnHitYcm = worldYcm;
  returnHitDistanceToHomeCm = distanceToHomeCm();
  returnWallLastXcm = worldXcm;
  returnWallLastYcm = worldYcm;
  returnWallTravelCm = 0.0f;
  returnWallDepartedMLine = false;
  activeBrake();
  returnState = RETURN_HIT_BRAKING;
  returnStateSinceMs = now;
  sendStatus("RTH,BUG2,HIT_POINT");
}

static void beginBug2DirectHome(uint32_t now, const char *status) {
  stopMotors();
  setServoAngle(90);
  returnState = RETURN_CENTER_SENSOR;
  returnStateSinceMs = now;
  if (status) sendStatus(status);
}

static void updateBug2WallTravel() {
  float dx = worldXcm - returnWallLastXcm;
  float dy = worldYcm - returnWallLastYcm;
  returnWallTravelCm += sqrtf(dx * dx + dy * dy);
  returnWallLastXcm = worldXcm;
  returnWallLastYcm = worldYcm;
}

void runReturnHomeMode(uint32_t now) {
  if (emergencyStopLatched) {
    stopMotors();
    return;
  }

  switch (returnState) {
    case RETURN_CENTER_SENSOR:
      stopMotors();
      if (returnHomeReached()) {
        completeReturnHome();
      } else if (elapsedMs(now, returnStateSinceMs, SERVO_SETTLE_MS)) {
        returnDirectTargetHeadingRad = atan2f(-worldYcm, -worldXcm);
        float requiredTurnRad = wrapAngle(returnDirectTargetHeadingRad - headingRad);
        returnTurnTargetEncoderHeadingRad = wrapAngle(encoderHeadingRad + requiredTurnRad);
        returnState = RETURN_TURNING;
        returnTurnStartedMs = now;
      }
      break;

    case RETURN_TURNING: {
      if (returnHomeReached()) {
        completeReturnHome();
        break;
      }

      float error = wrapAngle(returnTurnTargetEncoderHeadingRad - encoderHeadingRad);
      if (fabsf(error) <= TURN_TOLERANCE_RAD) {
        stopMotors();
        returnState = RETURN_DRIVING;
      } else if (elapsedMs(now, returnTurnStartedMs, RETURN_TURN_TIMEOUT_MS)) {
        stopMotors();
        returnState = RETURN_BLOCKED;
        sendStatus("ERR,RETURN_TURN_TIMEOUT");
      } else {
        int direction = (error > 0.0f) ? 1 : -1;
        driveTank(-direction * RETURN_TURN_PERCENT,
                  direction * RETURN_TURN_PERCENT);
      }
      break;
    }

    case RETURN_DRIVING: {
      if (returnHomeReached()) {
        completeReturnHome();
        break;
      }
      if (frontBlocked(RETURN_FRONT_STOP_CM)) {
        beginBug2Hit(now);
        break;
      }
      driveDifferential(returnForwardSpeed(), 0);
      break;
    }

    case RETURN_HIT_BRAKING:
      activeBrake();
      if (elapsedMs(now, returnStateSinceMs, BUG2_HIT_BRAKE_MS)) {
        stopMotors();
        returnWallTurnTargetEncoderHeadingRad =
            wrapAngle(encoderHeadingRad - BUG2_WALL_TURN_RAD);
        returnTurnStartedMs = now;
        returnState = RETURN_WALL_TURNING;
      }
      break;

    case RETURN_WALL_TURNING: {
      float error = wrapAngle(returnWallTurnTargetEncoderHeadingRad - encoderHeadingRad);
      if (fabsf(error) <= TURN_TOLERANCE_RAD ||
          elapsedMs(now, returnTurnStartedMs, BUG2_WALL_TURN_TIMEOUT_MS)) {
        stopMotors();
        setServoAngle(150);
        returnState = RETURN_WALL_SENSOR_SETTLE;
        returnStateSinceMs = now;
      } else {
        int direction = (error > 0.0f) ? 1 : -1;
        driveTank(-direction * BUG2_WALL_TURN_PERCENT,
                  direction * BUG2_WALL_TURN_PERCENT);
      }
      break;
    }

    case RETURN_WALL_SENSOR_SETTLE:
      stopMotors();
      if (elapsedMs(now, returnStateSinceMs, SERVO_SETTLE_MS)) {
        wallFollowStartedMs = now;
        returnWallLastXcm = worldXcm;
        returnWallLastYcm = worldYcm;
        returnState = RETURN_WALL_FOLLOWING;
        sendStatus("RTH,BUG2,WALL_FOLLOW");
      }
      break;

    case RETURN_WALL_FOLLOWING: {
      updateBug2WallTravel();
      float lineDistance = distanceToMLineCm();
      if (lineDistance >= BUG2_DEPARTURE_FROM_LINE_CM) returnWallDepartedMLine = true;
      if (bug2LeavePointReached()) {
        beginBug2DirectHome(now, "RTH,BUG2,LEAVE_POINT");
        break;
      }
      if (returnWallTravelCm >= BUG2_MIN_LOOP_TRAVEL_CM &&
          distanceToReturnHitCm() <= BUG2_HIT_POINT_TOLERANCE_CM) {
        stopMotors();
        returnState = RETURN_BLOCKED;
        sendStatus("ERR,RTH_BUG2_HOME_UNREACHABLE");
        break;
      }
      if (elapsedMs(now, wallFollowStartedMs, BUG2_WALL_TIMEOUT_MS)) {
        stopMotors();
        returnState = RETURN_BLOCKED;
        sendStatus("ERR,RTH_BUG2_WALL_TIMEOUT");
        break;
      }
      if (frontIrBlocked()) {
        driveDifferential(0, BUG2_WALL_TURN_PERCENT);
        break;
      }
      float sideDistanceCm = usableSonarDistance();
      int steering = 0;
      if (!ultrasonicValid || sideDistanceCm > BUG2_WALL_TARGET_CM + BUG2_WALL_BAND_CM) {
        steering = -BUG2_WALL_STEERING_PERCENT;
      } else if (sideDistanceCm < BUG2_WALL_TARGET_CM - BUG2_WALL_BAND_CM) {
        steering = BUG2_WALL_STEERING_PERCENT;
      }
      driveDifferential(BUG2_WALL_FOLLOW_PERCENT, steering);
      break;
    }

    case RETURN_COMPLETE:
    case RETURN_BLOCKED:
      stopMotors();
      break;
  }
}

void runStateMachine(uint32_t now) {
  switch (currentMode) {
    case MODE_MANUAL:
      runManualMode(now);
      break;
    case MODE_EXPLORE:
      runExploreMode(now);
      break;
    case MODE_HAND_FOLLOW:
      runHandFollowMode(now); // Pass 'now' to enable the braking timer
      break;
    case MODE_RETURN_HOME:
      runReturnHomeMode(now);
      break;
  }
}

void sendTelemetry(uint32_t now) {
  if (!elapsedMs(now, lastTelemetryMs, TELEMETRY_PERIOD_MS)) return;
  lastTelemetryMs = now;
  Serial.printf("T,%u,D,%.1f,X,%.1f,Y,%.1f,H,%.1f,IR,%d%d%d,E,%u,R,%u,SCAN,%.1f,%.1f,%.1f\n",
                (unsigned)currentMode, ultrasonicDistanceCm, worldXcm, worldYcm,
                headingRad * RAD_TO_DEG, frontIrBlocked(), frontRightIr.stableActive, rearIrBlocked(),
                (unsigned)exploreState, (unsigned)returnState,
                scanDistanceLeft, scanDistanceCenter, scanDistanceRight);
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);

  pinMode(MOTOR_LEFT_IN1, OUTPUT);
  pinMode(MOTOR_LEFT_IN2, OUTPUT);
  pinMode(MOTOR_RIGHT_IN3, OUTPUT);
  pinMode(MOTOR_RIGHT_IN4, OUTPUT);
  setupMotorPwm();
  stopMotors();

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  sonarRmtReady = rmtInit(ECHO_PIN, RMT_RX_MODE, RMT_MEM_NUM_BLOCKS_1,
                          SONAR_RMT_TICK_HZ);
  if (sonarRmtReady) {
    // Reject sub-2 us glitches and finish only after a complete max-range echo.
    sonarRmtReady = rmtSetRxMinThreshold(ECHO_PIN, 2) &&
                    rmtSetRxMaxThreshold(ECHO_PIN, SONAR_RMT_IDLE_US);
  }
  if (!sonarRmtReady) {
    Serial.println("ERROR: HC-SR04 RMT capture setup failed.");
  }

  pinMode(IR_FRONT_LEFT_PIN, INPUT);
  pinMode(IR_FRONT_RIGHT_PIN, INPUT);
  pinMode(IR_REAR_PIN, INPUT);

  pinMode(ENCODER_FL_PIN, INPUT);
  pinMode(ENCODER_FR_PIN, INPUT);
  pinMode(ENCODER_RL_PIN, INPUT);
  pinMode(ENCODER_RR_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_FL_PIN), encoderFLISR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODER_FR_PIN), encoderFRISR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODER_RL_PIN), encoderRLISR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODER_RR_PIN), encoderRRISR, RISING);

  setupServoPwm();
  setServoAngle(90);

  bluetoothStarted = SerialBT.begin(BLUETOOTH_NAME);
  if (bluetoothStarted) {
    Serial.printf("Bluetooth Classic SPP ready as '%s'. Pair it from Android Bluetooth settings.\n", BLUETOOTH_NAME);
  } else {
    Serial.println("ERROR: Bluetooth Classic SPP failed to start. Check board type and power.");
  }
  setupMpu6050();

  uint32_t now = millis();
  lastBluetoothCommandMs = now;  // Manual mode defaults safely to stop.
  lastIrSampleMs = now;
  lastOdometryMs = now;
  lastImuSampleMs = now;
  lastMapUpdateMs = now;
  lastTelemetryMs = now;
  lastSonarCycleUs = micros() - SONAR_PERIOD_US; // Start the first ranging cycle immediately.

  occupancy[GRID_ORIGIN][GRID_ORIGIN] = CELL_VISITED;
  Serial.println("ESP32_Robot_Car ready. Commands: F1/F2/F3/F4, MOVE,t,s, BRAKE, EMERGENCY_STOP");
}

void loop() {
  uint32_t now = millis();

  // Both USB Serial and Bluetooth accept the same line-oriented protocol.
  // Bluetooth is the intended control link; USB is useful for bench testing.
  pollCommandInput(Serial, usbParser, false);
  if (bluetoothStarted) {
    pollCommandInput(SerialBT, bluetoothParser, true);
    updateBluetoothConnectionStatus();
  }

  updateIrSensors(now);
  updateUltrasonic();
  updateImu(now);
  updateOdometry(now);
  updateOccupancyMap(now);
  runStateMachine(now);
  sendTelemetry(now);
}
