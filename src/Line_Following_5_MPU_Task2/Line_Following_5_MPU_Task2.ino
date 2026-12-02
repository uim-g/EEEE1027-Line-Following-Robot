/*
 * Aero Gamepad and three-sensor line follower for Arduino Uno and L298N.
 *
 * Wiring: A1 -> IN4, A2 -> IN3, A3 -> IN2, A4 -> IN1.
 * Tie ENA and ENB to the logic 5 V rail and share ground with the Uno.
 * The sketch commands full forward, full reverse or braking on each side.
 *
 * Cross (BTN_A) starts a new automatic run. Circle (BTN_B) brakes and
 * returns to manual control. Left stick (JOY) drives in eight directions.
 * SELECT on the LCD shield also switches modes. RIGHT shows run statistics.
 * Automatic mode can steer around an obstacle. In manual mode, a close
 * obstacle blocks straight and diagonal forward commands.
 */
#include <Arduino.h>
#include <LiquidCrystal.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <Wire.h>
#include <math.h>

// LCD keypad shield pins are RS, E, D4, D5, D6 and D7, in that order.
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// HC-05 TX -> Uno D0 (RX). Leave HC-05 RX disconnected and D1 unused.
// Disconnect the wire from D0 while uploading a sketch over USB.
#define bluetooth Serial

// The three IR signals are digital. The keypad is an analogue resistor ladder.
const byte LEFT_IR   = 2;
const byte CENTER_IR = 13;
const byte RIGHT_IR  = 12;
const byte KEY_PIN   = A0;

// HC-SR04: TRIG goes directly to D11 and ECHO joins D11 through 2.2 kOhm.
// VCC connects to 5 V and GND is shared.
const byte SONAR_SIGNAL = 11;
const unsigned long SONAR_PERIOD_MS = 65;
const unsigned long SONAR_TIMEOUT_US = 3000;
const unsigned long MIN_ECHO_US = 100;           // Reject pulses below the rated 2 cm range.
const unsigned long AVOID_TRIGGER_US = 30UL * 58;  // 30 cm
const unsigned long AVOID_ABORT_US = 15UL * 58;    // 15 cm
const unsigned long OBSTACLE_CLEAR_US = 33UL * 58; // 33 cm, to avoid toggling near 30 cm.
const byte OBSTACLE_CONFIRM_SAMPLES = 3;
const byte AVOID_ABORT_CONFIRM_SAMPLES = 2;  // Keep the close-range stop responsive.
const byte OBSTACLE_CLEAR_SAMPLES = 3;
// Initial trial values. Tune on the actual track before using a gyroscope.
const unsigned long TURN_OUT_MS = 500;
const unsigned long TURN_IN_MS = 250;
const unsigned long ARC_TIMEOUT_MS = 4000;
const unsigned long LINE_CONFIRM_MS = 15;

// Reuse the old left-wheel fit on both sides. Full drive is equivalent to
// PWM 255 for the estimate only. The motor pins still use digital switching.
const float OLD_LEFT_MM_PER_PWM_SEC = 2.58881f;
const float FULL_DRIVE_MM_PER_MS = OLD_LEFT_MM_PER_PWM_SEC * 255.0f / 1000.0f;

// Channel A drives OUT1/OUT2. Channel B drives OUT3/OUT4.
// Each pair is ordered so the first input was high in the tested forward setup.
const byte CHANNEL_A_INPUT1 = A3;
const byte CHANNEL_A_INPUT2 = 3;
const byte CHANNEL_B_INPUT1 = A1;
const byte CHANNEL_B_INPUT2 = A2;

// This build assigns OUT3/OUT4 to the left wheels. Confirm with wheels lifted.
const bool LEFT_IS_CHANNEL_B = true;

// Convert each probe's raw level separately. The centre probe has opposite polarity.
const byte LEFT_BLACK_LEVEL   = LOW;
const byte CENTER_BLACK_LEVEL = HIGH;
const byte RIGHT_BLACK_LEVEL  = LOW;

// Flip the relevant setting if a wheel group drives backwards when commanded forward.
const bool LEFT_FORWARD_HIGH  = true;
const bool RIGHT_FORWARD_HIGH = true;

// Motor states are direction commands, with zero applying dynamic braking.
const int FORWARD = 1;
const int BRAKE = 0;
const int REVERSE = -1;

// Poll sensors and update the motion separately from the slower LCD refresh.
const unsigned long CONTROL_MS = 5;
const unsigned long LCD_MS = 100;
const unsigned long BUTTON_DEBOUNCE_MS = 35;

// Use a recent side detection to select a search direction when all probes go white.
const unsigned long DIRECTION_MEMORY_MS = 350;
// End a run if the line has not been reacquired after 10 seconds.
const unsigned long SEARCH_TIMEOUT_MS = 10000;
// Brake a motor for at least 40 ms before driving it in the opposite direction.
const unsigned long REVERSE_PAUSE_MS = 40;
// Only accept all-black readings after the run has been armed for finish detection.
const unsigned long FINISH_CONFIRM_MS = 15;
const unsigned long FINISH_ARM_MS = 13000UL;

// With EN held high, equal input levels brake the motor. Setting both
// inputs low also provides the resting state used at startup.
struct Motor {
  byte firstInput;
  byte secondInput;
  bool forwardHigh;
  int lastDirection;
  int output;
  unsigned long stoppedAt;

  void begin() {
    digitalWrite(firstInput, LOW);
    digitalWrite(secondInput, LOW);
    pinMode(firstInput, OUTPUT);
    pinMode(secondInput, OUTPUT);
    stoppedAt = millis();
  }

  void brake(unsigned long now) {
    if (output == BRAKE) return;
    digitalWrite(firstInput, LOW);
    digitalWrite(secondInput, LOW);
    output = BRAKE;
    stoppedAt = now;
  }

  void drive(int direction, unsigned long now) {
    if (direction == BRAKE) {
      brake(now);
      return;
    }
    if (direction == output) return;

    // Keep the previous driven direction through a stop so quick reversals
    // still respect the braking interval.
    if (lastDirection != BRAKE && direction != lastDirection) {
      brake(now);
      if (now - stoppedAt < REVERSE_PAUSE_MS) return;
    }

    bool firstHigh = direction == FORWARD ? forwardHigh : !forwardHigh;
    digitalWrite(firstInput, firstHigh ? HIGH : LOW);
    digitalWrite(secondInput, firstHigh ? LOW : HIGH);
    lastDirection = direction;
    output = direction;
  }
};

Motor leftMotor = {
  LEFT_IS_CHANNEL_B ? CHANNEL_B_INPUT1 : CHANNEL_A_INPUT1,
  LEFT_IS_CHANNEL_B ? CHANNEL_B_INPUT2 : CHANNEL_A_INPUT2,
  LEFT_FORWARD_HIGH, BRAKE, BRAKE, 0
};
Motor rightMotor = {
  LEFT_IS_CHANNEL_B ? CHANNEL_A_INPUT1 : CHANNEL_B_INPUT1,
  LEFT_IS_CHANNEL_B ? CHANNEL_A_INPUT2 : CHANNEL_B_INPUT2,
  RIGHT_FORWARD_HIGH, BRAKE, BRAKE, 0
};

bool running = false;
bool finished = false;
bool lost = false;
bool blockedAhead = false;
byte nearSamples = 0;
byte clearSamples = 0;
byte abortSamples = 0;
enum AvoidPhase { TRACK_LINE, TURN_OUT, ARC_LEFT, TURN_IN };
enum AbortReason { NO_ABORT, OBSTACLE_AGAIN, LINE_NOT_FOUND, RAMP_ABORT };
AvoidPhase avoidPhase = TRACK_LINE;
AbortReason abortReason = NO_ABORT;
unsigned long phaseStartedAt = 0;
unsigned long pivotMotionAt = 0;
bool pivotTiming = false;
bool leftOriginalLine = false;
bool lineCandidate = false;
unsigned long lineCandidateAt = 0;
unsigned long lastSonarAt = 0;

bool leftBlack = false;
bool centerBlack = false;
bool rightBlack = false;

// Record where the line was last seen: -1 left, 1 right, 0 unknown.
int lastSide = 0;
unsigned long lastSideAt = 0;

// Latch the search direction and timeout once per line-loss episode.
bool searching = false;
int searchSide = 0;
unsigned long searchStartedAt = 0;

// A candidate lasts only while all three probes keep reading black.
bool finishCandidate = false;
unsigned long finishSince = 0;

const byte BUTTON_NONE   = 0;
const byte BUTTON_SELECT = 1;
const byte BUTTON_RIGHT  = 2;
const byte BUTTON_OTHER  = 3;

byte rawButton = BUTTON_NONE;
byte stableButton = BUTTON_NONE;
bool buttonsArmed = false;
unsigned long buttonChangedAt = 0;

bool statsPage = false;
unsigned long lastControlAt = 0;
unsigned long lastLcdAt = 0;

unsigned long elapsedMs = 0;
unsigned long lastMeasureAt = 0;
long leftDriveMs = 0;
long rightDriveMs = 0;

// Manual control uses Aero's signed linear and angular axes at 20 Hz.
const unsigned long MANUAL_CONTROL_MS = 50;
const unsigned long COMMAND_TIMEOUT_MS = 250;
const int JOYSTICK_DEAD_ZONE = 15;

enum Motion {
  STOPPED, DRIVE_FORWARD, BACKWARD, TURN_LEFT, TURN_RIGHT,
  FORWARD_LEFT, FORWARD_RIGHT, BACKWARD_LEFT, BACKWARD_RIGHT
};

const int8_t wheelDirections[][2] = {
  {BRAKE, BRAKE},       // STOPPED
  {FORWARD, FORWARD},   // DRIVE_FORWARD
  {REVERSE, REVERSE},   // BACKWARD
  {REVERSE, FORWARD},   // TURN_LEFT
  {FORWARD, REVERSE},   // TURN_RIGHT
  {BRAKE, FORWARD},     // FORWARD_LEFT
  {FORWARD, BRAKE},     // FORWARD_RIGHT
  {BRAKE, REVERSE},     // BACKWARD_LEFT
  {REVERSE, BRAKE},     // BACKWARD_RIGHT
};

bool automaticMode = false;
bool joystickHoldsMotion = false;
bool forwardCommandBlocked = false;
bool stickDeflected = false;
bool waitForNeutral = false;
bool stopLocked = false;
bool hasJoystickFrame = false;
Motion requestedMotion = STOPPED;
int joystickLinear = 0;
int joystickAngular = 0;
unsigned long lastDirectionAt = 0;

char inputLine[32];
byte inputLength = 0;
bool discardLine = false;
char previousLcdRows[2][17];

bool movesForward(Motion motion) {
  return motion == DRIVE_FORWARD || motion == FORWARD_LEFT || motion == FORWARD_RIGHT;
}

Motion actualMotion() {
  for (byte motion = 0; motion < sizeof(wheelDirections) / sizeof(wheelDirections[0]); ++motion) {
    if (wheelDirections[motion][0] == leftMotor.output &&
        wheelDirections[motion][1] == rightMotor.output) {
      return static_cast<Motion>(motion);
    }
  }
  return STOPPED;
}

void readSensors() {
  leftBlack   = digitalRead(LEFT_IR)   == LEFT_BLACK_LEVEL;
  centerBlack = digitalRead(CENTER_IR) == CENTER_BLACK_LEVEL;
  rightBlack  = digitalRead(RIGHT_IR)  == RIGHT_BLACK_LEVEL;
}

// MPU-6050 and ramp control
const byte MPU_ADDRESS = 0x68;
const unsigned long MPU_SAMPLE_MS = 10;
const unsigned long MPU_STALE_MS = 80;

const float RAMP_SLOPE_DEG = 7.0f;
const float RAMP_FLAT_DEG = 3.0f;
const unsigned long RAMP_SLOPE_CONFIRM_MS = 120;
const unsigned long RAMP_FLAT_CONFIRM_MS = 100;
const unsigned long RAMP_TOP_FORWARD_MS = 200;
const unsigned long RAMP_PRE_TURN_MS = 4000;   // Set to 200 for trials
const unsigned long RAMP_POST_TURN_MS = 1000;
const unsigned long RAMP_TURN_TIMEOUT_MS = 6000;
const float RAMP_TURN_DEG = 360.0f;

enum RampPhase {
  RAMP_APPROACH, RAMP_UP, RAMP_TOP_FORWARD, RAMP_PRE_TURN,
  RAMP_TURN, RAMP_POST_TURN, RAMP_WAIT_DOWN, RAMP_DOWN, RAMP_DONE
};

RampPhase rampPhase = RAMP_APPROACH;
unsigned long rampPhaseAt = 0;
unsigned long pitchCandidateAt = 0;
bool pitchCandidate = false;  

bool mpuReady = false;
unsigned long mpuLastAttempt = 0;
unsigned long mpuLastGood = 0;
float pitchDeg = 0.0f;
float flatPitchDeg = 0.0f;
float yawDeg = 0.0f;
float gyroYBias = 0.0f;
float gyroZBias = 0.0f;
float rampDisplayYawStart = 0.0f;
float rampTurnYawStart = 0.0f;

void abortRun(unsigned long now, AbortReason reason);
void setRampPhase(RampPhase next, unsigned long now);

bool writeMpu(byte reg, byte value) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

int16_t readMpuWord() {
  const uint16_t high = static_cast<byte>(Wire.read());
  const uint16_t low = static_cast<byte>(Wire.read());
  return static_cast<int16_t>((high << 8) | low);
}

bool readMpu(float &accelPitch, float &gyroY, float &gyroZ) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(byte(0x3B));  // Start at ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDRESS, byte(14)) != 14) return false;

  const float ax = readMpuWord();
  const float ay = readMpuWord();
  const float az = readMpuWord();
  readMpuWord();  // Temperature
  readMpuWord();  // X-axis gyro
  gyroY = readMpuWord() / 65.5f;
  gyroZ = readMpuWord() / 65.5f;

  accelPitch = atan2f(ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
  return true;
}

bool beginMpu() {
  Wire.begin();
  Wire.setClock(100000UL);
  Wire.setWireTimeout(2500UL, true);

  if (!writeMpu(0x6B, 0x01)) return false;  // Wake up
  delay(100);
  if (!writeMpu(0x1A, 0x03) ||             // Low-pass filter
      !writeMpu(0x19, 9) ||                // Internal sample rate: 100 Hz
      !writeMpu(0x1B, 0x08) ||             // Gyro range: +/-500 deg/s
      !writeMpu(0x1C, 0x00)) return false;   // Accel range: +/-2 g

  const byte samples = 60;
  float pitchSum = 0.0f;
  float gyroYSum = 0.0f;
  float gyroZSum = 0.0f;

  for (byte i = 0; i < samples; ++i) {
    float accelPitch, gyroY, gyroZ;
    if (!readMpu(accelPitch, gyroY, gyroZ)) return false;
    pitchSum += accelPitch;
    gyroYSum += gyroY;
    gyroZSum += gyroZ;
    delay(MPU_SAMPLE_MS);
  }

  flatPitchDeg = pitchSum / samples;
  pitchDeg = flatPitchDeg;
  gyroYBias = gyroYSum / samples;
  gyroZBias = gyroZSum / samples;
  mpuLastAttempt = mpuLastGood = millis();
  return true;
}

void updateMpu(unsigned long now) {
  if (!mpuReady || now - mpuLastAttempt < MPU_SAMPLE_MS) return;
  mpuLastAttempt = now;

  float accelPitch, gyroY, gyroZ;
  if (!readMpu(accelPitch, gyroY, gyroZ)) return;

  const unsigned long gap = now - mpuLastGood;
  mpuLastGood = now;
  if (gap > MPU_STALE_MS) {
    pitchDeg = accelPitch;
    return;
  }

  const float dt = gap * 0.001f;
  const float alpha = 0.25f / (0.25f + dt);
  const float gyroPitch = pitchDeg - (gyroY - gyroYBias) * dt;
  pitchDeg = alpha * gyroPitch + (1.0f - alpha) * accelPitch;
  yawDeg += (gyroZ - gyroZBias) * dt;
}

void setRampPhase(RampPhase next, unsigned long now) {
  rampPhase = next;
  rampPhaseAt = now;
  pitchCandidate = false;
}

bool pitchConfirmed(bool condition, unsigned long now,
                    unsigned long duration) {
  if (!condition) {
    pitchCandidate = false;
    return false;
  }
  if (!pitchCandidate) {
    pitchCandidate = true;
    pitchCandidateAt = now;
  }
  return now - pitchCandidateAt >= duration;
}

bool rampOwnsMotors() {
  return rampPhase == RAMP_PRE_TURN || rampPhase == RAMP_TURN ||
         rampPhase == RAMP_POST_TURN;
}

// True means this control update has been handled by the ramp routine.
bool updateRamp(unsigned long now) {
  if (!running) return false;
  if (!mpuReady || now - mpuLastGood > MPU_STALE_MS) {
    abortRun(now, RAMP_ABORT);
    return true;
  }

  if (avoidPhase != TRACK_LINE) {
    pitchCandidate = false;
    if (rampPhase == RAMP_TOP_FORWARD) rampPhaseAt = now;
    return false;
  }

  const float pitch = pitchDeg - flatPitchDeg;
  const bool onFlat = fabsf(pitch) <= RAMP_FLAT_DEG;

  switch (rampPhase) {
    case RAMP_APPROACH:
      if (pitchConfirmed(pitch >= RAMP_SLOPE_DEG, now,
                         RAMP_SLOPE_CONFIRM_MS)) {
        rampDisplayYawStart = yawDeg;
        setRampPhase(RAMP_UP, now);
      }
      return false;

    case RAMP_UP:
      if (pitchConfirmed(onFlat, now, RAMP_FLAT_CONFIRM_MS)) {
        setRampPhase(RAMP_TOP_FORWARD, now);
      }
      return false;

    case RAMP_TOP_FORWARD:
      if (now - rampPhaseAt < RAMP_TOP_FORWARD_MS) return false;
      leftMotor.brake(now);
      rightMotor.brake(now);
      searching = false;
      finishCandidate = false;
      lastSide = 0;
      nearSamples = 0;
      setRampPhase(RAMP_PRE_TURN, now);
      return true;

    case RAMP_PRE_TURN:
      if (now - rampPhaseAt >= RAMP_PRE_TURN_MS) {
        rampTurnYawStart = yawDeg;
        setRampPhase(RAMP_TURN, now);
      }
      return true;

    case RAMP_TURN:
      if (fabsf(yawDeg - rampTurnYawStart) >= RAMP_TURN_DEG) {
        leftMotor.brake(now);
        rightMotor.brake(now);
        setRampPhase(RAMP_POST_TURN, now);
      } else if (now - rampPhaseAt >= RAMP_TURN_TIMEOUT_MS) {
        abortRun(now, RAMP_ABORT);
      } else {
        leftMotor.drive(FORWARD, now);
        rightMotor.drive(REVERSE, now);
      }
      return true;

    case RAMP_POST_TURN:
      if (now - rampPhaseAt < RAMP_POST_TURN_MS) return true;
      setRampPhase(RAMP_WAIT_DOWN, now);
      return false;

    case RAMP_WAIT_DOWN:
      if (pitchConfirmed(pitch <= -RAMP_SLOPE_DEG, now,
                         RAMP_SLOPE_CONFIRM_MS)) {
        setRampPhase(RAMP_DOWN, now);
      }
      return false;

    case RAMP_DOWN:
      if (pitchConfirmed(onFlat, now, RAMP_FLAT_CONFIRM_MS)) {
        setRampPhase(RAMP_DONE, now);
      }
      return false;

    case RAMP_DONE:
      return false;
  }

  return false;
}

int displayedRampYaw() {
  float angle = fmodf(yawDeg - rampDisplayYawStart, 360.0f);
  if (angle > 180.0f) angle -= 360.0f;
  if (angle < -180.0f) angle += 360.0f;
  return static_cast<int>(roundf(angle));
}

// Account for the previous loop interval before handling a start or stop event.
void measureRun(unsigned long now) {
  unsigned long dtMs = now - lastMeasureAt;
  lastMeasureAt = now;
  if (!running) return;

  elapsedMs += dtMs;

  // Exclude search pivots as in the earlier estimate. The motor states are
  // +1 forward, -1 reverse and 0 while braked or waiting to reverse.
  if (!searching && !rampOwnsMotors() && avoidPhase != TURN_OUT && avoidPhase != TURN_IN) {
    leftDriveMs += static_cast<long>(dtMs) * leftMotor.output;
    rightDriveMs += static_cast<long>(dtMs) * rightMotor.output;
  }
}

void startRun(unsigned long now) {
  setRampPhase(RAMP_APPROACH, now);
  running = true;
  finished = false;
  lost = false;
  abortReason = NO_ABORT;
  avoidPhase = TRACK_LINE;

  searching = false;
  finishCandidate = false;
  lastSide = 0;
  searchSide = 0;

  elapsedMs = 0;
  lastMeasureAt = now;
  leftDriveMs = 0;
  rightDriveMs = 0;
}

void stopRun(unsigned long now) {
  running = false;
  searching = false;
  avoidPhase = TRACK_LINE;

  leftMotor.drive(BRAKE, now);
  rightMotor.drive(BRAKE, now);
}

// Only one controller owns the motor outputs at a time. A new run and
// a return to manual both discard previous motion and brake both sides.
void enterAutomatic(unsigned long now) {
  if (automaticMode && running) return;
  stopRun(now);
  requestedMotion = STOPPED;
  joystickHoldsMotion = false;
  forwardCommandBlocked = false;
  stopLocked = false;
  automaticMode = true;
  statsPage = false;
  lastControlAt = now - CONTROL_MS;
  nearSamples = 0;
  startRun(now);
}

void enterManual(unsigned long now) {
  measureRun(now);
  stopRun(now);
  requestedMotion = STOPPED;
  joystickHoldsMotion = false;
  forwardCommandBlocked = false;
  stopLocked = false;
  // A stick already held over from automatic mode must return to centre.
  waitForNeutral = stickDeflected;
  automaticMode = false;
  statsPage = false;
  lastControlAt = now - MANUAL_CONTROL_MS;
}

// The short timeout covers both obstacle thresholds while bounding the
// delay to the line follower when no close echo arrives.
unsigned long readFrontEcho() {
  digitalWrite(SONAR_SIGNAL, LOW);
  pinMode(SONAR_SIGNAL, OUTPUT);
  delayMicroseconds(2);
  digitalWrite(SONAR_SIGNAL, HIGH);
  delayMicroseconds(10);
  digitalWrite(SONAR_SIGNAL, LOW);
  pinMode(SONAR_SIGNAL, INPUT);  // Release D11 before the module sends its echo.
  return pulseIn(SONAR_SIGNAL, HIGH, SONAR_TIMEOUT_US);
}

void abortRun(unsigned long now, AbortReason reason);
void setAvoidPhase(AvoidPhase phase, unsigned long now);

void abortRun(unsigned long now, AbortReason reason) {
  stopRun(now);
  abortReason = reason;
  statsPage = false;  // Show the reason immediately on the live page.
}

void setAvoidPhase(AvoidPhase phase, unsigned long now) {
  avoidPhase = phase;
  phaseStartedAt = now;
  pivotTiming = false;
  lineCandidate = false;
  if (phase == TRACK_LINE) nearSamples = 0;
}

void filterObstacle(unsigned long echoUs) {
  // A pulse too short to be trusted breaks both streaks and preserves the latch.
  const bool validEcho = echoUs >= MIN_ECHO_US;
  if (!validEcho || echoUs > AVOID_TRIGGER_US) {
    nearSamples = 0;
  } else if (nearSamples < OBSTACLE_CONFIRM_SAMPLES) {
    ++nearSamples;
  }

  if (!blockedAhead) {
    if (nearSamples >= OBSTACLE_CONFIRM_SAMPLES) blockedAhead = true;
  } else {
    // Zero means no echo inside the bounded measurement window.
    clearSamples = echoUs == 0 || echoUs >= OBSTACLE_CLEAR_US ? clearSamples + 1 : 0;
    if (clearSamples >= OBSTACLE_CLEAR_SAMPLES) {
      blockedAhead = false;
      clearSamples = 0;
    }
  }
}

void updateObstacle(unsigned long now) {
  if (running && rampOwnsMotors()) return;
  // The first pivot is the only phase that skips sonar checks.
  if (running && avoidPhase == TURN_OUT) return;
  if (now - lastSonarAt < SONAR_PERIOD_MS) return;
  lastSonarAt = now;
  // A busy ECHO is neither a distance reading nor a completed no-echo ping.
  if (digitalRead(SONAR_SIGNAL) == HIGH) {
    nearSamples = clearSamples = abortSamples = 0;
    return;
  }

  const unsigned long echoUs = readFrontEcho();
  filterObstacle(echoUs);

  if (!automaticMode && blockedAhead) {
    if (movesForward(requestedMotion)) {
      forwardCommandBlocked = joystickHoldsMotion;
      requestedMotion = STOPPED;
      joystickHoldsMotion = false;
    }
    if (movesForward(actualMotion())) {
      const unsigned long detectedAt = millis();
      leftMotor.brake(detectedAt);
      rightMotor.brake(detectedAt);
    }
  }

  if (!running) return;

  if (avoidPhase == TRACK_LINE) {
    // Require a fresh near streak, even if the display still shows a blockage.
    if (nearSamples < OBSTACLE_CONFIRM_SAMPLES) return;
    const unsigned long detectedAt = millis();
    measureRun(detectedAt);
    searching = false;
    finishCandidate = false;
    lastSide = 0;
    leftOriginalLine = false;
    abortSamples = 0;
    setAvoidPhase(TURN_OUT, detectedAt);
  } else {
    const bool closeEcho = echoUs >= MIN_ECHO_US && echoUs <= AVOID_ABORT_US;
    abortSamples = closeEcho ? abortSamples + 1 : 0;
    if (abortSamples >= AVOID_ABORT_CONFIRM_SAMPLES) {
      const unsigned long detectedAt = millis();
      measureRun(detectedAt);
      abortRun(detectedAt, OBSTACLE_AGAIN);
    }
  }
}

// Start the timer only when both wheels are turning as requested, so the
// existing motor reversal delay does not shorten the actual pivot.
bool rightPivotDone(unsigned long now, unsigned long duration) {
  leftMotor.drive(FORWARD, now);
  rightMotor.drive(REVERSE, now);
  if (!pivotTiming && leftMotor.output == FORWARD && rightMotor.output == REVERSE) {
    pivotMotionAt = now;
    pivotTiming = true;
  }
  return pivotTiming && now - pivotMotionAt >= duration;
}

void updateAvoidance(unsigned long now) {
  if (avoidPhase == TURN_OUT) {
    if (rightPivotDone(now, TURN_OUT_MS)) {
      leftMotor.drive(BRAKE, now);
      rightMotor.drive(BRAKE, now);
      setAvoidPhase(ARC_LEFT, now);
    }
    return;
  }

  if (avoidPhase == ARC_LEFT) {
    if (now - phaseStartedAt >= ARC_TIMEOUT_MS) {
      abortRun(now, LINE_NOT_FOUND);
      return;
    }
    leftMotor.drive(BRAKE, now);
    rightMotor.drive(FORWARD, now);

    const bool anyBlack = leftBlack || centerBlack || rightBlack;
    // Require white first so the original stripe cannot immediately trigger
    // the final turn. Confirm both the departure and the reacquired stripe.
    const bool targetSeen = leftOriginalLine ? anyBlack : !anyBlack;
    if (!targetSeen) {
      lineCandidate = false;
    } else if (!lineCandidate) {
      lineCandidate = true;
      lineCandidateAt = now;
    } else if (now - lineCandidateAt >= LINE_CONFIRM_MS) {
      if (!leftOriginalLine) {
        leftOriginalLine = true;
        lineCandidate = false;
      } else {
        lastSide = leftBlack != rightBlack ? (leftBlack ? -1 : 1) : 0;
        setAvoidPhase(TURN_IN, now);
      }
    }
    return;
  }

  if (rightPivotDone(now, TURN_IN_MS)) {
    leftMotor.drive(BRAKE, now);
    rightMotor.drive(BRAKE, now);
    lastSideAt = now;  // Keep the reacquisition hint for normal line search.
    setAvoidPhase(TRACK_LINE, now);
  }
}

// Thresholds for the fitted LCD keypad shield. Ignore unused buttons.
byte readButton() {
  int value = analogRead(KEY_PIN);

  if (value < 50) return BUTTON_RIGHT;
  if (value >= 555 && value < 790) return BUTTON_SELECT;
  if (value >= 790) return BUTTON_NONE;
  return BUTTON_OTHER;
}

void updateButtons(unsigned long now) {
  byte button = readButton();

  if (button != rawButton) {
    rawButton = button;
    buttonChangedAt = now;
  }

  if (now - buttonChangedAt < BUTTON_DEBOUNCE_MS) return;

  // Require a stable release at startup so a held SELECT cannot start the car.
  if (!buttonsArmed) {
    if (button == BUTTON_NONE) buttonsArmed = true;
    return;
  }

  // Act only on a new stable press so holding a key does not keep toggling it.
  if (button == stableButton) return;
  stableButton = button;

  if (button == BUTTON_RIGHT) {
    statsPage = !statsPage;
  } else if (button == BUTTON_SELECT) {
    if (automaticMode && running) {
      enterManual(now);
    } else {
      enterAutomatic(now);
    }
  }
}

// Sample even when stopped so the live LCD can be used to check the probes.
void followLine(unsigned long now) {

  readSensors();
  if (!running) return;
  if (avoidPhase != TRACK_LINE) {
    updateAvoidance(now);
    return;
  }

  // 111: drive through all-black patches during the initial 13 seconds.
  if (leftBlack && centerBlack && rightBlack) {
    if (elapsedMs < FINISH_ARM_MS) {
      finishCandidate = false;
      searching = false;

      leftMotor.drive(FORWARD, now);
      rightMotor.drive(FORWARD, now);
      return;
    }

    // Start a fresh confirmation window after arming. Keep the previous
    // motor commands until the reading is confirmed or changes.
    if (!finishCandidate) {
      finishCandidate = true;
      finishSince = now;
    }

    if (now - finishSince >= FINISH_CONFIRM_MS) {
      stopRun(now);
      finished = true;
      statsPage = true;
    }

    return;
  }
  finishCandidate = false;

  int leftTarget = BRAKE;
  int rightTarget = BRAKE;

  // 010: centred on the line, drive both sides forward.
  if (!leftBlack && centerBlack && !rightBlack) {

    searching = false;
    leftTarget = FORWARD;
    rightTarget = FORWARD;

  // 100/110 steer left and 001/011 steer right. Brake the inner side
  // and drive the outer side forward.
  } else if (leftBlack != rightBlack) {

    searching = false;
    lastSide = leftBlack ? -1 : 1;
    lastSideAt = now;

    if (leftBlack) {
      leftTarget = BRAKE;
      rightTarget = FORWARD;
    } else {
      leftTarget = FORWARD;
      rightTarget = BRAKE;
    }

  } else {

    // 000 and 101 enter the same timeout. Only 000 can initiate a pivot,
    // and only when a recent direction was available on entry.
    if (!searching) {
      searching = true;
      searchStartedAt = now;
      searchSide = 0;

      if (lastSide != 0 && now - lastSideAt <= DIRECTION_MEMORY_MS) {
        searchSide = lastSide;
      }
    }

    if (now - searchStartedAt >= SEARCH_TIMEOUT_MS) {
      stopRun(now);
      lost = true;
      return;
    }

    bool allWhite = !leftBlack && !centerBlack && !rightBlack;

    // Pivot toward the remembered side. Leave both sides braked for 101
    // or when there is no recent side detection.
    if (allWhite && searchSide < 0) {
      leftTarget  = REVERSE;
      rightTarget = FORWARD;
    } else if (allWhite && searchSide > 0) {
      leftTarget  = FORWARD;
      rightTarget = REVERSE;
    }
  }

  leftMotor.drive(leftTarget, now);
  rightMotor.drive(rightTarget, now);
}

// Aero sends JOY:linear,angular. Positive linear is forward and positive
// angular is right. Split the stick into eight sectors. With fixed enables,
// each wheel can only run at full power or brake.
bool decodeJoystick(const char *axes, Motion &motion, int &linearOut, int &angularOut) {
  char *comma;
  const long linear = strtol(axes, &comma, 10);
  if (comma == axes || *comma != ',' || linear < -255 || linear > 255) return false;

  const char *second = comma + 1;
  char *end;
  const long angular = strtol(second, &end, 10);
  if (end == second || *end != '\0' || angular < -255 || angular > 255) return false;

  linearOut = static_cast<int>(linear);
  angularOut = static_cast<int>(angular);
  const long forwardAmount = labs(linear);
  const long turnAmount = labs(angular);
  // Approximate tan(22.5 degrees) as 41/100 to separate straight and diagonal.
  if (forwardAmount <= JOYSTICK_DEAD_ZONE && turnAmount <= JOYSTICK_DEAD_ZONE) {
    motion = STOPPED;
  } else if (turnAmount <= JOYSTICK_DEAD_ZONE || 100 * turnAmount < 41 * forwardAmount) {
    motion = linear > 0 ? DRIVE_FORWARD : BACKWARD;
  } else if (forwardAmount <= JOYSTICK_DEAD_ZONE || 100 * forwardAmount < 41 * turnAmount) {
    motion = angular > 0 ? TURN_RIGHT : TURN_LEFT;
  } else if (linear > 0) {
    motion = angular > 0 ? FORWARD_RIGHT : FORWARD_LEFT;
  } else {
    motion = angular > 0 ? BACKWARD_RIGHT : BACKWARD_LEFT;
  }
  return true;
}

void handleLine(const char *line, unsigned long now) {
  if (strncmp(line, "RS:", 3) == 0) return;  // Right stick packets never control the car.
  if (strcmp(line, "BTN_A") == 0) {
    measureRun(now);
    enterAutomatic(now);
    return;
  }
  if (strcmp(line, "BTN_B") == 0 || strcmp(line, "X") == 0 || strcmp(line, "x") == 0) {
    enterManual(now);
    stopLocked = line[0] == 'X' || line[0] == 'x';
    lastDirectionAt = now;
    return;
  }

  Motion motion = STOPPED;
  const bool fromJoystick = strncmp(line, "JOY:", 4) == 0;
  if (fromJoystick) {
    if (!decodeJoystick(line + 4, motion, joystickLinear, joystickAngular)) return;
    hasJoystickFrame = true;
    stickDeflected = motion != STOPPED;
  } else if (strcmp(line, "STP") == 0) {
    joystickLinear = joystickAngular = 0;
    stickDeflected = false;
  } else {
    // Keep the existing single-letter manual macros alongside the gamepad.
    if (line[0] == '\0' || line[1] != '\0') return;
    switch (line[0]) {
      case 'w': case 'W': case 'f': case 'F': motion = DRIVE_FORWARD; break;
      case 'a': case 'A': motion = TURN_LEFT; break;
      case 's': case 'S': motion = BACKWARD; break;
      case 'd': case 'D': motion = TURN_RIGHT; break;
      default: return;
    }
  }

  // A centred stick (including Aero's STP) releases the manual interlock.
  // In automatic mode, stick activity never acts on the motor outputs.
  if (motion == STOPPED) waitForNeutral = false;
  if (automaticMode || waitForNeutral) return;

  const bool blockedForward = blockedAhead && movesForward(motion);
  if (motion == STOPPED || blockedForward) {
    forwardCommandBlocked = blockedForward && fromJoystick;
    requestedMotion = STOPPED;
    joystickHoldsMotion = false;
    leftMotor.brake(now);
    rightMotor.brake(now);
    return;
  }

  if (stopLocked && now - lastDirectionAt >= COMMAND_TIMEOUT_MS) stopLocked = false;
  lastDirectionAt = now;
  if (stopLocked) return;

  requestedMotion = motion;
  forwardCommandBlocked = false;
  // JOY is held until the next command or STP. WASD macros require repeats.
  joystickHoldsMotion = fromJoystick;
  if (!fromJoystick) hasJoystickFrame = false;
}

void readCommands() {
  // Consume complete LF or CRLF lines without waiting for missing bytes.
  for (byte count = 0; count < 32; ++count) {
    const int ch = bluetooth.read();
    if (ch < 0) return;
    if (ch == '\n') {
      if (!discardLine && inputLength > 0) {
        if (inputLine[inputLength - 1] == '\r') --inputLength;
        inputLine[inputLength] = '\0';
        handleLine(inputLine, millis());
      }
      inputLength = 0;
      discardLine = false;
    } else if (ch < 32 && ch != '\r') {
      discardLine = true;
    } else if (!discardLine) {
      if (inputLength < sizeof(inputLine) - 1) {
        inputLine[inputLength++] = static_cast<char>(ch);
      } else {
        discardLine = true;
      }
    }
  }
}

void updateMotion(unsigned long now) {
  if (!joystickHoldsMotion && requestedMotion != STOPPED &&
      now - lastDirectionAt >= COMMAND_TIMEOUT_MS) {
    requestedMotion = STOPPED;
    leftMotor.brake(now);
    rightMotor.brake(now);
  }
  if (now - lastControlAt < MANUAL_CONTROL_MS) return;
  lastControlAt = now;

  const int8_t leftTarget = wheelDirections[requestedMotion][0];
  const int8_t rightTarget = wheelDirections[requestedMotion][1];

  // In a blocked pivot, wait for the reversing side before starting the
  // forward side. The reversal pause could otherwise create a forward arc.
  if (blockedAhead && requestedMotion == TURN_LEFT) {
    leftMotor.drive(leftTarget, now);
    rightMotor.drive(leftMotor.output < 0 ? rightTarget : 0, now);
  } else if (blockedAhead && requestedMotion == TURN_RIGHT) {
    rightMotor.drive(rightTarget, now);
    leftMotor.drive(rightMotor.output < 0 ? leftTarget : 0, now);
  } else {
    leftMotor.drive(leftTarget, now);
    rightMotor.drive(rightTarget, now);
  }
}

void printLcdRow(byte row, const char *message) {
  if (strcmp(previousLcdRows[row], message) == 0) return;
  strcpy(previousLcdRows[row], message);
  lcd.setCursor(0, row);
  lcd.print(message);

  // Pad the line to erase any characters left by a longer previous message.
  for (size_t col = strlen(message); col < 16; col++) {
    lcd.print(' ');
  }
}

const char *motorLabel(int direction) {
  if (direction == FORWARD) return "FWD";
  if (direction == REVERSE) return "REV";
  return "STOP";
}

const char *motionLabel(Motion motion) {
  switch (motion) {
    case DRIVE_FORWARD: return "FWD";
    case BACKWARD: return "REV";
    case TURN_LEFT: return "PIVOT L";
    case TURN_RIGHT: return "PIVOT R";
    case FORWARD_LEFT: return "FWD LEFT";
    case FORWARD_RIGHT: return "FWD RIGHT";
    case BACKWARD_LEFT: return "REV LEFT";
    case BACKWARD_RIGHT: return "REV RIGHT";
    default: return "STOP";
  }
}

void updateLcd() {
  char row[17];
  const Motion motion = actualMotion();
  const bool showFrontBlocked = blockedAhead && motion == STOPPED;
  if (!automaticMode && (!statsPage || showFrontBlocked || forwardCommandBlocked)) {
    if (hasJoystickFrame) {
      snprintf(row, sizeof(row), "JOY:%4d,%4d", joystickLinear, joystickAngular);
      printLcdRow(0, row);
    } else {
      printLcdRow(0, "JOY: --,--");
    }
    if (showFrontBlocked) {
      printLcdRow(1, "FRONT BLOCKED");
    } else if (waitForNeutral) {
      printLcdRow(1, "CENTRE STICK");
    } else if (forwardCommandBlocked) {
      printLcdRow(1, "RE-PUSH STICK");
    } else {
      // Even the longest label, "MANUAL FWD RIGHT", fits the 16-column LCD.
      snprintf(row, sizeof(row), "MANUAL %s", motionLabel(motion));
      printLcdRow(1, row);
    }
    return;
  }

  const char *status = "STOP";

  if (abortReason != NO_ABORT) {
    status = "ABORT";
  } else if (finished) {
    status = "FIN";
  } else if (lost) {
    status = "LOST";
  } else if (running) {
    status = avoidPhase != TRACK_LINE ? "AVD" : (searching ? "FIND" : "RUN");
  }

  // The summary shows elapsed time and estimated travel. The live page shows sensor readings
  // left to right, motor states and the countdown until finish detection is armed.
  if (statsPage) {
    snprintf(row, sizeof(row), "T:%lu.%lus %s",
             elapsedMs / 1000UL, (elapsedMs % 1000UL) / 100UL, status);
    printLcdRow(0, row);

    const float averageDriveMs = (leftDriveMs + rightDriveMs) * 0.5f;
    const float distanceMm = averageDriveMs * FULL_DRIVE_MM_PER_MS;
    const unsigned long mm = distanceMm > 0.0f
        ? static_cast<unsigned long>(distanceMm + 0.5f) : 0UL;
    snprintf(row, sizeof(row), "D:%lu.%03lu m EST", mm / 1000UL, mm % 1000UL);
    printLcdRow(1, row);
  } else {
    if (running && elapsedMs < FINISH_ARM_MS) {
      unsigned long secondsLeft =
          (FINISH_ARM_MS - elapsedMs + 999UL) / 1000UL;

      snprintf(row, sizeof(row), "IR:%d%d%d %s %lus",
              leftBlack ? 1 : 0,
              centerBlack ? 1 : 0,
              rightBlack ? 1 : 0,
              status, secondsLeft);
    } else {
      snprintf(row, sizeof(row), "IR:%d%d%d %s",
              leftBlack ? 1 : 0,
              centerBlack ? 1 : 0,
              rightBlack ? 1 : 0,
              status);
    }
    printLcdRow(0, row);

    if (abortReason == OBSTACLE_AGAIN) {
      printLcdRow(1, "ABORT: OBSTACLE");
    } else if (abortReason == LINE_NOT_FOUND) {
      printLcdRow(1, "ABORT: NO LINE");
    } else if (abortReason == RAMP_ABORT) {
      printLcdRow(1, "ABORT: MPU/TURN");
    } else if (running && rampPhase != RAMP_APPROACH &&
               rampPhase != RAMP_DONE) {
      const int shownPitch = static_cast<int>(roundf(pitchDeg - flatPitchDeg));
      snprintf(row, sizeof(row), "P:%+4d Y:%+4d",
               shownPitch, displayedRampYaw());
      printLcdRow(1, row); 
    } else {
      snprintf(row, sizeof(row), "L:%s R:%s",
               motorLabel(leftMotor.output), motorLabel(rightMotor.output));
      printLcdRow(1, row);
    }
  }
}

void setup() {
  leftMotor.begin();
  rightMotor.begin();

  pinMode(LEFT_IR, INPUT);
  pinMode(CENTER_IR, INPUT);
  pinMode(RIGHT_IR, INPUT);
  pinMode(KEY_PIN, INPUT);
  digitalWrite(SONAR_SIGNAL, LOW);  // Disable the internal pull-up.
  pinMode(SONAR_SIGNAL, INPUT);

  rawButton = readButton();
  buttonChangedAt = millis();
  lastMeasureAt = buttonChangedAt;
  lastSonarAt = buttonChangedAt - SONAR_PERIOD_MS;  // Check ahead on the first loop.

  bluetooth.begin(9600);
  lcd.begin(16, 2);
  mpuReady = beginMpu();
  readSensors();
  updateLcd();
}

void loop() {
  unsigned long now = millis();

  measureRun(now);
  // Apply a due sonar reading before deciding whether new drive commands
  // are allowed. Otherwise a JOY frame can be lost on the clearance loop.
  //updateObstacle(now);  ///////////no ultrasound for MPU test
  readCommands();
  now = millis();  // Refresh the timestamp after the bounded echo wait.
  updateMpu(now);
  updateButtons(now);

  if (!automaticMode) {
    updateMotion(now);
  } else if (now - lastControlAt >= CONTROL_MS) {
    lastControlAt = now;
    if (!updateRamp(now)) followLine(now);
  }

  if (now - lastLcdAt >= LCD_MS) {
    lastLcdAt = now;
    updateLcd();
  }
}
