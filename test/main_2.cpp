/*
  OMNI ROBOT CONTROLLER — ESP32-WROOM-32 / DOIT DEVKIT V1

  Features:
    - PS2 gamepad control (PS2X_lib)
    - 4 DC motors, 2 direction/PWM inputs per motor
    - 4 quadrature encoders (interrupt on channel A, direction from B)
    - Per-wheel speed PID
    - Non-blocking 90 / 180 / 360 degree rotation
    - HC-SR04-style ultrasonic obstacle stop with hysteresis

  Required Arduino library:
    - PS2X_lib (PS2X_lib.h)

  IMPORTANT HARDWARE NOTES:
    1) GPIO34/35 are input-only and have no internal pull-ups.
       Encoder outputs must provide valid logic levels / external pull-ups.
    2) If the ultrasonic sensor is powered from 5 V, its ECHO must be
       level-shifted to 3.3 V before GPIO13. Example divider:
       sensor ECHO -- 1k -- GPIO13 -- 2k -- GND. Grounds must be common.
    3) PS2 pins GPIO0, GPIO2 and GPIO15 are ESP32 strapping pins.
       Test cold boot with the receiver connected. If boot becomes unreliable,
       move PS2 signals to other free GPIOs and update the definitions.
    4) Tune MAX_TICKS_PER_SEC and PID gains on the real robot.
    5) ENC_COUNTS_PER_360_DEG is a calibration value, not a universal constant.
*/

#include <Arduino.h>
#include <PS2X_lib.h>

// ------------------------- PIN ASSIGNMENT -------------------------

// PS2 receiver
#define PS2_DAT 5
#define PS2_CMD 17
#define PS2_SEL 16
#define PS2_CLK 12

// Motor driver inputs
// Logical order throughout this sketch: FL, FR, BL, BR
#define FL_IN1 23
#define FL_IN2 22
#define BL_IN1 18
#define BL_IN2 21
#define FR_IN1 25
#define FR_IN2 26
#define BR_IN1 32
#define BR_IN2 33

// Encoder channels
#define FL_ENC_A 4
#define FL_ENC_B 15
#define BL_ENC_A 2
#define BL_ENC_B 0
#define FR_ENC_A 14
#define FR_ENC_B 27
#define BR_ENC_A 35
#define BR_ENC_B 34

// Ultrasonic sensor
#define TRIG_PIN 19
#define ECHO_PIN 13

// ------------------------- CONFIGURATION -------------------------

// Encoder polarity copied from the existing robot firmware.
// These signs should make positive counts correspond to the chosen
// positive wheel direction. If measured signs are reversed, change them.
const int8_t ENC_SIGN[4] = {
  -1,  // FL
   1,  // FR
  -1,  // BL
   1   // BR
};

// If a motor runs opposite to the intended direction, change its sign to -1.
const int8_t MOTOR_SIGN[4] = {
  1, 1, 1, 1
};

// Encoder calibration for a 360-degree robot rotation.
// Verify experimentally: rotate the robot exactly one full turn and
// compare the absolute encoder delta of each wheel.
const float ENC_COUNTS_PER_360_DEG = 5500.0f;

// Maximum requested wheel speed, encoder ticks per second.
// Start conservatively; increase only after checking motor response.
const float MAX_TICKS_PER_SEC = 700.0f;
const float ROTATE_TICKS_PER_SEC = 250.0f;

// PID output is PWM (0..255). These are initial tuning values.
const float PID_KP = 0.12f;
const float PID_KI = 0.35f;
const float PID_KD = 0.0005f;
const float PID_INTEGRAL_LIMIT = 300.0f;

const uint32_t PID_INTERVAL_MS = 50;
const uint32_t SERIAL_INTERVAL_MS = 250;

const int JOYSTICK_DEADZONE = 15;
const int PWM_MAX = 255;
const float TARGET_ZERO_EPSILON = 5.0f;

// Rotation timeout: base allowance + allowance proportional to angle.
const uint32_t ROTATE_TIMEOUT_BASE_MS = 2000;
const uint32_t ROTATE_TIMEOUT_PER_DEG_MS = 90;

// Ultrasonic settings
const float SOUND_CM_PER_US = 0.0343f;
const uint32_t ECHO_TIMEOUT_US = 25000;
const float STOP_DISTANCE_CM = 10.0f;
const float RESUME_DISTANCE_CM = 15.0f;
const uint32_t US_INTERVAL_MS = 80;

// ------------------------- GLOBAL OBJECTS / STATE -------------------------

PS2X ps2x;
bool ps2Ready = false;

volatile int32_t encoderFL = 0;
volatile int32_t encoderFR = 0;
volatile int32_t encoderBL = 0;
volatile int32_t encoderBR = 0;

const uint8_t motorIn1[4] = {FL_IN1, FR_IN1, BL_IN1, BR_IN1};
const uint8_t motorIn2[4] = {FL_IN2, FR_IN2, BL_IN2, BR_IN2};

int32_t encoderPrevious[4] = {0, 0, 0, 0};
float measuredSpeed[4] = {0, 0, 0, 0};
float targetSpeed[4] = {0, 0, 0, 0};
float pidIntegral[4] = {0, 0, 0, 0};
float previousError[4] = {0, 0, 0, 0};

uint32_t lastPidMs = 0;
uint32_t lastSerialMs = 0;
uint32_t lastUltrasonicMs = 0;

bool obstacleDetected = false;
float lastDistanceCm = -1.0f;

enum MotionMode {
  MODE_MANUAL,
  MODE_ROTATING
};

MotionMode motionMode = MODE_MANUAL;

int32_t rotateStartTicks[4] = {0, 0, 0, 0};
int32_t rotateTargetTicks[4] = {0, 0, 0, 0};
bool rotateWheelDone[4] = {false, false, false, false};
uint32_t rotateStartedMs = 0;
uint32_t rotateTimeoutMs = 0;

// Rotation wheel directions for positive yaw, based on the omni-wheel
// kinematic convention used below: FL+, FR-, BL+, BR-.
// If the robot translates instead of rotating, verify wheel roller
// orientation and motor/encoder signs.
const int8_t ROTATE_DIRECTION[4] = {1, -1, 1, -1};

// ------------------------- ENCODER INTERRUPTS -------------------------

void IRAM_ATTR isrEncoderFL() {
  const bool a = digitalRead(FL_ENC_A);
  const bool b = digitalRead(FL_ENC_B);
  encoderFL += ((a == b) ? 1 : -1) * ENC_SIGN[0];
}

void IRAM_ATTR isrEncoderFR() {
  const bool a = digitalRead(FR_ENC_A);
  const bool b = digitalRead(FR_ENC_B);
  encoderFR += ((a == b) ? 1 : -1) * ENC_SIGN[1];
}

void IRAM_ATTR isrEncoderBL() {
  const bool a = digitalRead(BL_ENC_A);
  const bool b = digitalRead(BL_ENC_B);
  encoderBL += ((a == b) ? 1 : -1) * ENC_SIGN[2];
}

void IRAM_ATTR isrEncoderBR() {
  const bool a = digitalRead(BR_ENC_A);
  const bool b = digitalRead(BR_ENC_B);
  encoderBR += ((a == b) ? 1 : -1) * ENC_SIGN[3];
}

void readEncoderCounts(int32_t out[4]) {
  noInterrupts();
  out[0] = encoderFL;
  out[1] = encoderFR;
  out[2] = encoderBL;
  out[3] = encoderBR;
  interrupts();
}

// ------------------------- MOTOR / PID -------------------------

void resetPid() {
  for (int i = 0; i < 4; i++) {
    pidIntegral[i] = 0.0f;
    previousError[i] = 0.0f;
  }
}

void printPS2Status() {
  static uint32_t lastPrint = 0;

  if (millis() - lastPrint < 200) return;
    lastPrint = millis();

    Serial.printf(
    "LX:%3d | LY:%3d | RX:%3d | RY:%3d | "
    "L2:%d R2:%d | UP:%d DOWN:%d LEFT:%d RIGHT:%d | "
    "CROSS:%d CIRCLE:%d TRIANGLE:%d SQUARE:%d\n",

    ps2x.Analog(PSS_LX),
    ps2x.Analog(PSS_LY),
    ps2x.Analog(PSS_RX),
    ps2x.Analog(PSS_RY),

    ps2x.Button(PSB_L2),
    ps2x.Button(PSB_R2),

    ps2x.Button(PSB_PAD_UP),
    ps2x.Button(PSB_PAD_DOWN),
    ps2x.Button(PSB_PAD_LEFT),
    ps2x.Button(PSB_PAD_RIGHT),

    ps2x.Button(PSB_CROSS),
    ps2x.Button(PSB_CIRCLE),
    ps2x.Button(PSB_TRIANGLE),
    ps2x.Button(PSB_SQUARE)
  );
}

void setMotorRaw(uint8_t index, int pwm) {
  pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
  pwm *= MOTOR_SIGN[index];

  if (pwm > 0) {
    analogWrite(motorIn1[index], pwm);
    analogWrite(motorIn2[index], 0);
  } else if (pwm < 0) {
    analogWrite(motorIn1[index], 0);
    analogWrite(motorIn2[index], -pwm);
  } else {
    analogWrite(motorIn1[index], 0);
    analogWrite(motorIn2[index], 0);
  }
}

void stopAllMotors() {
  for (int i = 0; i < 4; i++) {
    targetSpeed[i] = 0.0f;
    setMotorRaw(i, 0);
  }
  resetPid();
}

void setWheelTargets(float fl, float fr, float bl, float br) {
  targetSpeed[0] = fl;
  targetSpeed[1] = fr;
  targetSpeed[2] = bl;
  targetSpeed[3] = br;
}

void updateSpeedAndPid() {
  const uint32_t now = millis();
  if (now - lastPidMs < PID_INTERVAL_MS) return;

  const float dt = (now - lastPidMs) / 1000.0f;
  lastPidMs = now;
  if (dt <= 0.0f) return;

  int32_t counts[4];
  readEncoderCounts(counts);

  for (int i = 0; i < 4; i++) {
    const int32_t delta = counts[i] - encoderPrevious[i];
    encoderPrevious[i] = counts[i];
    measuredSpeed[i] = delta / dt;

    const float target = targetSpeed[i];

    // Do not actively drive a wheel when its target is zero.
    if (fabsf(target) < TARGET_ZERO_EPSILON) {
      setMotorRaw(i, 0);
      pidIntegral[i] = 0.0f;
      previousError[i] = 0.0f;
      continue;
    }

    const float error = target - measuredSpeed[i];
    pidIntegral[i] += error * dt;
    pidIntegral[i] = constrain(pidIntegral[i],
                               -PID_INTEGRAL_LIMIT,
                               PID_INTEGRAL_LIMIT);

    const float derivative = (error - previousError[i]) / dt;
    previousError[i] = error;

    const float output =
      PID_KP * error +
      PID_KI * pidIntegral[i] +
      PID_KD * derivative;

    setMotorRaw(i, (int)constrain(output, -PWM_MAX, PWM_MAX));
  }
}

// ------------------------- ULTRASONIC -------------------------

float measureDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  const uint32_t duration = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (duration == 0) return -1.0f;

  return (duration * SOUND_CM_PER_US) / 2.0f;
}

void updateUltrasonic() {
  const uint32_t now = millis();
  if (now - lastUltrasonicMs < US_INTERVAL_MS) return;
  lastUltrasonicMs = now;

  const float distance = measureDistanceCm();
  lastDistanceCm = distance;

  // A missing echo is treated as "no valid obstacle reading", not as zero cm.
  if (distance < 0.0f) return;

  if (!obstacleDetected && distance <= STOP_DISTANCE_CM) {
    obstacleDetected = true;
    Serial.println("OBSTACLE");
    stopAllMotors();
  } else if (obstacleDetected && distance >= RESUME_DISTANCE_CM) {
    obstacleDetected = false;
    Serial.println("CLEAR");
  }
}

// ------------------------- PS2 / MANUAL CONTROL -------------------------

float applyDeadzone(int value) {
  const int centered = value - 128;
  if (abs(centered) <= JOYSTICK_DEADZONE) return 0.0f;

  const float magnitude =
    (float)(abs(centered) - JOYSTICK_DEADZONE) /
    (127.0f - JOYSTICK_DEADZONE);

  return (centered > 0) ? magnitude : -magnitude;
}

void updateManualTargets() {
  if (!ps2Ready || motionMode != MODE_MANUAL) {
    setWheelTargets(0, 0, 0, 0);
    return;
  }

  // Left stick: translation. Right stick X: rotation.
  const float x = applyDeadzone(ps2x.Analog(PSS_LX));
  const float y = -applyDeadzone(ps2x.Analog(PSS_LY));
  const float w = applyDeadzone(ps2x.Analog(PSS_RX));

  // Four-wheel omni/mecanum mixing, matching the original project convention.
  float wheel[4] = {
    y + x + w,  // FL
    y - x - w,  // FR
    y - x + w,  // BL
    y + x - w   // BR
  };

  float maxMagnitude = 1.0f;
  for (int i = 0; i < 4; i++) {
    maxMagnitude = max(maxMagnitude, fabsf(wheel[i]));
  }

  for (int i = 0; i < 4; i++) {
    wheel[i] = (wheel[i] / maxMagnitude) * MAX_TICKS_PER_SEC;
  }

  setWheelTargets(wheel[0], wheel[1], wheel[2], wheel[3]);
}

// ------------------------- ROTATION CONTROL -------------------------

void startRotation(int angleDegrees) {
  if (angleDegrees == 0 || obstacleDetected) return;

  int32_t counts[4];
  readEncoderCounts(counts);

  const float targetCounts =
    ENC_COUNTS_PER_360_DEG * (abs(angleDegrees) / 360.0f);

  for (int i = 0; i < 4; i++) {
    rotateStartTicks[i] = counts[i];
    rotateTargetTicks[i] =
      (int32_t)(targetCounts * ROTATE_DIRECTION[i] *
                ((angleDegrees > 0) ? 1 : -1));
    rotateWheelDone[i] = false;
  }

  rotateStartedMs = millis();
  rotateTimeoutMs = ROTATE_TIMEOUT_BASE_MS +
                    (uint32_t)(abs(angleDegrees) *
                               ROTATE_TIMEOUT_PER_DEG_MS);

  motionMode = MODE_ROTATING;
  resetPid();

  const float direction = (angleDegrees > 0) ? 1.0f : -1.0f;
  for (int i = 0; i < 4; i++) {
    targetSpeed[i] = ROTATE_DIRECTION[i] * direction *
                     ROTATE_TICKS_PER_SEC;
  }

  Serial.print("ROTATE START ");
  Serial.println(angleDegrees);
}

void updateRotation() {
  if (motionMode != MODE_ROTATING) return;

  if (obstacleDetected) {
    stopAllMotors();
    motionMode = MODE_MANUAL;
    Serial.println("ROTATE ABORT: OBSTACLE");
    return;
  }

  const uint32_t now = millis();
  if (now - rotateStartedMs > rotateTimeoutMs) {
    stopAllMotors();
    motionMode = MODE_MANUAL;
    Serial.println("ROTATE TIMEOUT");
    return;
  }

  int32_t counts[4];
  readEncoderCounts(counts);

  bool allDone = true;

  for (int i = 0; i < 4; i++) {
    if (rotateWheelDone[i]) continue;

    const int32_t progress = counts[i] - rotateStartTicks[i];
    const int32_t required = rotateTargetTicks[i];

    const bool reached = (required >= 0)
      ? (progress >= required)
      : (progress <= required);

    if (reached) {
      rotateWheelDone[i] = true;
      targetSpeed[i] = 0.0f;
      setMotorRaw(i, 0);
      pidIntegral[i] = 0.0f;
      previousError[i] = 0.0f;
    } else {
      allDone = false;
    }
  }

  for (int i = 0; i < 4; i++) {
    if (!rotateWheelDone[i]) allDone = false;
  }

  if (allDone) {
    stopAllMotors();
    motionMode = MODE_MANUAL;
    Serial.println("ROTATE DONE");
  }
}

// ------------------------- SERIAL DEBUG -------------------------

void printDebug() {
  const uint32_t now = millis();
  if (now - lastSerialMs < SERIAL_INTERVAL_MS) return;
  lastSerialMs = now;

  int32_t counts[4];
  readEncoderCounts(counts);

  Serial.print("TICKS ");
  Serial.print(counts[0]); Serial.print(' ');
  Serial.print(counts[2]); Serial.print(' ');
  Serial.print(counts[1]); Serial.print(' ');
  Serial.println(counts[3]);

  Serial.print("SPEED ");
  Serial.print(measuredSpeed[0], 1); Serial.print(' ');
  Serial.print(measuredSpeed[2], 1); Serial.print(' ');
  Serial.print(measuredSpeed[1], 1); Serial.print(' ');
  Serial.println(measuredSpeed[3], 1);

  Serial.print("DIST_CM ");
  Serial.println(lastDistanceCm);
}

// ------------------------- SETUP / LOOP -------------------------

void setup() {
  Serial.begin(115200);
  delay(300);

  // Motor outputs
  for (int i = 0; i < 4; i++) {
    pinMode(motorIn1[i], OUTPUT);
    pinMode(motorIn2[i], OUTPUT);
    analogWrite(motorIn1[i], 0);
    analogWrite(motorIn2[i], 0);
  }

  // Encoder inputs. GPIO34/35 do not support internal pull-ups.
  pinMode(FL_ENC_A, INPUT);
  pinMode(FL_ENC_B, INPUT);
  pinMode(FR_ENC_A, INPUT);
  pinMode(FR_ENC_B, INPUT);
  pinMode(BL_ENC_A, INPUT);
  pinMode(BL_ENC_B, INPUT);
  pinMode(BR_ENC_A, INPUT);
  pinMode(BR_ENC_B, INPUT);

  attachInterrupt(digitalPinToInterrupt(FL_ENC_A), isrEncoderFL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(FR_ENC_A), isrEncoderFR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(BL_ENC_A), isrEncoderBL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(BR_ENC_A), isrEncoderBR, CHANGE);

  // Ultrasonic sensor
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // PS2 controller
  Serial.println("Initializing PS2 controller...");
  const int ps2Error = ps2x.config_gamepad(
    PS2_CLK, PS2_CMD, PS2_SEL, PS2_DAT,
    false,  // pressures
    false   // rumble
  );

  if (ps2Error == 0) {
    ps2Ready = true;
    Serial.println("PS2 controller connected.");
  } else {
    ps2Ready = false;
    Serial.print("PS2 init failed, error = ");
    Serial.println(ps2Error);
    Serial.println("Check receiver wiring and PS2 pin definitions.");
  }

  int32_t initialCounts[4];
  readEncoderCounts(initialCounts);
  for (int i = 0; i < 4; i++) {
    encoderPrevious[i] = initialCounts[i];
  }

  lastPidMs = millis();
  lastUltrasonicMs = millis();
  lastSerialMs = millis();

  stopAllMotors();
  Serial.println("Robot controller ready.");
}

void loop() {
  if (ps2Ready) {
    ps2x.read_gamepad(false, 0);

    // Cross = emergency stop / cancel current rotation.
    if (ps2x.ButtonPressed(PSB_CROSS)) {
      stopAllMotors();
      motionMode = MODE_MANUAL;
      Serial.println("STOP");
    }

    // Rotation buttons: Triangle 90°, Square 180°, Circle 360°.
    // Positive angle follows the configured positive-yaw convention.
    if (motionMode == MODE_MANUAL && !obstacleDetected) {
      if (ps2x.ButtonPressed(PSB_TRIANGLE)) {
        startRotation(90);
      } else if (ps2x.ButtonPressed(PSB_SQUARE)) {
        startRotation(180);
      } else if (ps2x.ButtonPressed(PSB_CIRCLE)) {
        startRotation(360);
      }
    }
  }

  updateUltrasonic();

  if (obstacleDetected) {
    stopAllMotors();
  } else if (motionMode == MODE_ROTATING) {
    updateRotation();
  } else {
    updateManualTargets();
  }

  ps2x.read_gamepad(false, 0);

  printPS2Status();

  updateSpeedAndPid();
  printDebug();
}