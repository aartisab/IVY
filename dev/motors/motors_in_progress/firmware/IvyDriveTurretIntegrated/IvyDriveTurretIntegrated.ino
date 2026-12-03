#include <Arduino.h>
#include <Bluepad32.h>
#include <math.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>

// Forward speed gain near obstacles (0.0 to 1.0).
constexpr float DRIVE_KP = 1.0f; // Match the working drive sketch.
constexpr bool ENABLE_TURRET = true; // false keeps the turret motor off.
static_assert(DRIVE_KP >= 0.0f && DRIVE_KP <= 1.0f, "DRIVE_KP must be 0 to 1");

// Tune these for your chassis.
constexpr int THROTTLE_DEADZONE = 40;
constexpr int STEERING_DEADZONE = 55;
constexpr int MAX_DAC = 255;             // About 3.2 V at full stick (DAC max)
constexpr float STEERING_GAIN = 0.65f;   // Inside wheel reduction at full steer

// Match the mounted wheel directions on the current bench wiring.
constexpr bool LEFT_FORWARD_FR_HIGH = true;
constexpr bool RIGHT_FORWARD_FR_HIGH = true;

constexpr uint32_t REPORT_TIMEOUT_MS = 250;
constexpr uint32_t REVERSE_COAST_MS = 2000;
constexpr uint32_t DIRECTION_SETTLE_MS = 80;

constexpr int LEFT_SV = 25, LEFT_EN = 27, LEFT_FR = 32;
constexpr int RIGHT_SV = 26, RIGHT_EN = 33, RIGHT_FR = 23;

static_assert(MAX_DAC > 0 && MAX_DAC <= 255, "MAX_DAC must be 1 to 255");
static_assert(STEERING_GAIN >= 0.0f && STEERING_GAIN <= 1.0f,
              "STEERING_GAIN must be 0 to 1");

constexpr int kStopDistanceMm = 400;
constexpr int kResumeDistanceMm = 500;  // Prevent chatter near 400 mm.
constexpr int kSlowDistanceMm = 1000;  // Reference distance for full speed at DRIVE_KP = 1.
constexpr uint32_t kScanTimeoutMs = 500;
constexpr uint32_t kPrintIntervalMs = 1000;
constexpr int kExpectedLidarId = 0;
constexpr size_t kBinCount = 36;
constexpr size_t kFieldCount = 3 + kBinCount;
constexpr size_t kLineCapacity = 512;
constexpr int kPiRxPin = 16;
constexpr int kPiTxPin = 13;  // Leave disconnected; only receiving from Pi.

static_assert(kResumeDistanceMm > kStopDistanceMm, "Resume must exceed stop");
static_assert(kSlowDistanceMm > kResumeDistanceMm, "Slowdown must start before resume distance");

HardwareSerial PiSerial(2);

struct ScanFrame {
  uint32_t sequence = 0;
  int lidarId = -1;
  int distanceMm[kBinCount]{};
  uint32_t receivedAtMs = 0;
  bool valid = false;
};

// Explicit declaration also keeps Arduino's auto-prototypes type-safe.
bool parseFrame(char* line, ScanFrame& frame);

ScanFrame latestScan;
char lineBuffer[kLineCapacity];
size_t lineLength = 0;
bool discardUntilNewline = false;
bool frameError = false;
// Center of the front sector, in the LiDAR's reported coordinates.
// Calibrate with a box placed straight ahead of the mounted LiDAR.
constexpr int FRONT_CENTER_DEG = 0;
constexpr int kBinWidthDeg = 10;
constexpr size_t kFrontBinCount = 2;
constexpr size_t kFirstFrontBin =
    (FRONT_CENTER_DEG / kBinWidthDeg + kBinCount - kFrontBinCount / 2) % kBinCount;
static_assert(FRONT_CENTER_DEG >= 0 && FRONT_CENTER_DEG < 360 &&
              FRONT_CENTER_DEG % kBinWidthDeg == 0,
              "Choose a front bearing from 0 to 350 in 10 degree steps");

bool lidarBlocked = true;
bool lidarOverrideHeld = false;
bool forwardRearmRequired = false;
const char* lidarStatus = "waiting for LiDAR";
int nearestMm = -1;
int nearestBin = -1;
size_t unknownBins = kFrontBinCount;

ControllerPtr pad = nullptr;
bool armed = false;
bool driving = false;
float throttle = 0.0f;
float steer = 0.0f;
uint32_t lastReportMs = 0;
uint32_t stoppedAtMs = 0;
uint32_t directionSetAtMs = 0;
int direction = 0;  // 0 until the first direction is selected

// ---------------- Turret ----------------
// Heading hold: the turret turns against the robot's rotation (worked out from
// the wheel PG pulses) so it keeps facing the same way in the room.
// Hold L / R to aim it by hand; when you let go it holds the new direction.
// Plus toggles heading hold on/off. Minus clears a turret fault.
// Positive turret angle = L = counter-clockwise seen from above.
#include <esp_timer.h>

constexpr bool HEADING_HOLD_AT_START = true;

constexpr int TURRET_ENA = 17, TURRET_IN1 = 18, TURRET_IN2 = 19;
constexpr int TURRET_A = 34, TURRET_B = 35;  // encoder; GPIO34/35 have no pull-ups
constexpr int LEFT_PG = 21, RIGHT_PG = 22;   // internal pull-ups enabled below

constexpr bool TURRET_L_IS_IN1_HIGH = false; // bench test: R turned it anticlockwise, so flipped
constexpr int TURRET_ENCODER_SIGN = 1;       // flip if L makes "enc" count down
constexpr int TURRET_MANUAL_PWM = 200;       // speed while L / R is held
constexpr int TURRET_MIN_PWM = 150;          // hold: smallest PWM that moves the turret
constexpr int TURRET_MAX_PWM = 200;
constexpr float TURRET_FULL_PWM_DEG = 20.0f; // hold: error that gets max PWM
// Stop by braking (both L298N inputs LOW with ENA on shorts the motor) instead of
// coasting. Bench logs showed the turret coasting ~200 deg after release.
constexpr bool TURRET_BRAKE_ON_STOP = true;
constexpr uint32_t TURRET_SETTLE_MAX_MS = 1000; // max wait for it to stop before restarting
constexpr uint32_t TURRET_DIRECTION_CHECK_AFTER_MS = 300; // ignore leftover coasting

// Speed mode (default): the turret turns at the same rate as the robot, the
// opposite way, continuously. false = angle mode (holds a target angle, but
// moves in small start/stop steps).
constexpr bool TURRET_SPEED_MODE = true;
// Which way the turret turns in response to the wheels. Flip if the turret is
// mounted the other way round. Does not change manual L/R or the encoder.
constexpr float TURRET_FOLLOW_SIGN = 1.0f;  // was -1 before the turret was turned around
// Turret sensitivity (P gain), 0 to 1. 1.0 = turret turns exactly as fast as
// the robot (opposite way); 0.5 = half as fast; 0 = off. Change it live with
// D-pad up/down (+/-0.05) or by typing + or - in the Serial Monitor.
constexpr float TURRET_GAIN_START = 1.0f;
constexpr float TURRET_GAIN_STEP = 0.05f;
static_assert(TURRET_GAIN_START >= 0.0f && TURRET_GAIN_START <= 1.0f, "TURRET_GAIN_START must be 0 to 1");
constexpr float TURRET_SPEED_START_PWM = 140.0f;    // PWM where the turret just starts to move
constexpr float TURRET_SPEED_PWM_PER_DEG_S = 0.5f;  // extra PWM per deg/s of turn rate
constexpr int TURRET_SPEED_FLOOR_PWM = 120;         // never drive below this
constexpr float TURRET_SPEED_MIN_DEG_S = 4.0f;      // slower robot turns are ignored
constexpr float TURRET_SPEED_TRIM_GAIN = 1.5f;      // how fast measured speed corrects PWM
constexpr float TURRET_SPEED_TRIM_MAX = 80.0f;
constexpr float TURRET_RATE_FILTER = 0.3f;          // smoothing for rates (0-1, lower = smoother)
constexpr float TURRET_START_DEG = 1.5f;     // hold: start correcting above this error
constexpr float TURRET_STOP_DEG = 0.5f;      // hold: stop once inside this error
constexpr uint32_t TURRET_STALL_MS = 1000;
constexpr uint32_t TURRET_REVERSE_PAUSE_MS = 150;
constexpr uint32_t TURRET_PERIOD_MS = 20;
constexpr uint32_t TURRET_PRINT_MS = 500;
constexpr float TURRET_COUNTS_PER_REV = 2096.0f;  // per turret motor output revolution
constexpr float GEAR_RATIO = 5.0f;                // motor output revs per turret rev

constexpr float WHEEL_DIAMETER_IN = 3.95f;
constexpr float TRACK_IN = 20.0f;                 // distance between wheel centres
constexpr float LEFT_PG_PER_REV = 150.0f;         // check by driving slowly and counting
constexpr float RIGHT_PG_PER_REV = 150.0f;
constexpr int64_t PG_MIN_INTERVAL_US = 500;       // faster pulses are motor noise
static_assert(TURRET_START_DEG > TURRET_STOP_DEG, "Start threshold must exceed stop threshold");
static_assert(TURRET_MIN_PWM <= TURRET_MAX_PWM && TURRET_MAX_PWM <= 255, "Bad turret PWM range");

portMUX_TYPE feedbackMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t leftPulses = 0, rightPulses = 0;
volatile int64_t leftPulseAtUs = 0, rightPulseAtUs = 0;
volatile int32_t turretCount = 0;
volatile uint8_t turretAB = 0;
const int8_t DRAM_ATTR quadratureTable[16] = {0,1,-1,0,-1,0,0,1,1,0,0,-1,0,-1,1,0};

void IRAM_ATTR leftPGISR() {
  const int64_t t = esp_timer_get_time();
  if (t - leftPulseAtUs < PG_MIN_INTERVAL_US) return;
  leftPulseAtUs = t;
  portENTER_CRITICAL_ISR(&feedbackMux); ++leftPulses; portEXIT_CRITICAL_ISR(&feedbackMux);
}
void IRAM_ATTR rightPGISR() {
  const int64_t t = esp_timer_get_time();
  if (t - rightPulseAtUs < PG_MIN_INTERVAL_US) return;
  rightPulseAtUs = t;
  portENTER_CRITICAL_ISR(&feedbackMux); ++rightPulses; portEXIT_CRITICAL_ISR(&feedbackMux);
}
void IRAM_ATTR turretISR() {
  portENTER_CRITICAL_ISR(&feedbackMux);
  uint8_t ab = (digitalRead(TURRET_A) << 1) | digitalRead(TURRET_B);
  turretCount += quadratureTable[(turretAB << 2) | ab];
  turretAB = ab;
  portEXIT_CRITICAL_ISR(&feedbackMux);
}

bool headingHold = HEADING_HOLD_AT_START;
const char* turretFault = nullptr;  // nullptr = OK
int turretManual = 0;               // +1 = L held, -1 = R held
bool plusWasDown = false;
float turretGain = TURRET_GAIN_START;
uint8_t dpadWasDown = 0;

void changeTurretGain(float delta) {
  turretGain = constrain(roundf((turretGain + delta) * 100.0f) / 100.0f, 0.0f, 1.0f);
  Serial.printf("Turret gain = %.2f\n", turretGain);
}
int turretDirection = 0;            // what the motor is doing now
uint32_t turretStoppedAt = 0, turretMovedAt = 0, turretUpdatedAt = 0, turretStartedAt = 0;
int32_t lastEncoderDelta = 0;       // encoder change over the last control period
uint32_t prevLeft = 0, prevRight = 0;
int32_t prevTurret = 0;
float targetTurretDeg = 0.0f;
float robotRateDegS = 0.0f;         // smoothed robot turn rate, + = anticlockwise
float turretRateDegS = 0.0f;        // smoothed measured turret rate, + = anticlockwise
int turretPwm = 0;                  // last PWM sent to ENA, for the status line
uint16_t padButtons = 0;            // raw controller button bits, for the status line
// Serial-monitor bench test: type l or r + Enter to drive the turret for 1 s.
int turretTestDir = 0;
uint32_t turretTestUntil = 0;
int32_t turretTestStartCount = 0;

void stopTurret() {
  digitalWrite(TURRET_IN1, LOW); digitalWrite(TURRET_IN2, LOW);
  analogWrite(TURRET_ENA, TURRET_BRAKE_ON_STOP ? 255 : 0);  // 255 here = brake, not drive
  turretPwm = 0;
  if (turretDirection != 0) turretStoppedAt = millis();
  turretDirection = 0;
}

// Returns false while it is stopping or waiting out the reversal pause.
bool driveTurret(int dir, int pwm, uint32_t now) {
  if (turretDirection != 0 && dir != turretDirection) { stopTurret(); return false; }
  if (turretDirection == 0) {
    if (now - turretStoppedAt < TURRET_REVERSE_PAUSE_MS) return false;
    // Let it stop before starting again, so it never fights its own momentum.
    if (lastEncoderDelta != 0 && now - turretStoppedAt < TURRET_SETTLE_MAX_MS) return false;
    const bool in1High = (dir > 0) == TURRET_L_IS_IN1_HIGH;
    digitalWrite(TURRET_IN1, in1High ? HIGH : LOW);
    digitalWrite(TURRET_IN2, in1High ? LOW : HIGH);
    turretDirection = dir;
    turretMovedAt = now;
    turretStartedAt = now;
  }
  analogWrite(TURRET_ENA, pwm);
  turretPwm = pwm;
  return true;
}

void faultTurret(const char* reason) {
  turretFault = reason;
  stopTurret();
  Serial.printf("TURRET FAULT: %s. Heading hold paused; L/R still work; Minus clears.\n", reason);
}

void resetTurretFault() {
  if (turretFault == nullptr) return;
  turretFault = nullptr;
  Serial.println("Turret fault cleared");
}

void toggleHeadingHold() {
  headingHold = !headingHold;
  Serial.printf("Heading hold %s\n", headingHold ? "ON" : "OFF");
}

void setupTurret() {
  pinMode(TURRET_ENA, OUTPUT); pinMode(TURRET_IN1, OUTPUT); pinMode(TURRET_IN2, OUTPUT);
  stopTurret();
  // PG on the BLD-305S is open-collector, so it needs a pull-up to read high.
  pinMode(LEFT_PG, INPUT_PULLUP); pinMode(RIGHT_PG, INPUT_PULLUP);
  pinMode(TURRET_A, INPUT); pinMode(TURRET_B, INPUT);
  turretAB = (digitalRead(TURRET_A) << 1) | digitalRead(TURRET_B);
  attachInterrupt(digitalPinToInterrupt(LEFT_PG), leftPGISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_PG), rightPGISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(TURRET_A), turretISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(TURRET_B), turretISR, CHANGE);
  turretUpdatedAt = millis();
}

void updateTurret(uint32_t now) {
  const uint32_t elapsed = now - turretUpdatedAt;
  if (elapsed < TURRET_PERIOD_MS) return;
  turretUpdatedAt = now;

  uint32_t l, r; int32_t enc;
  portENTER_CRITICAL(&feedbackMux);
  l = leftPulses; r = rightPulses; enc = turretCount;
  portEXIT_CRITICAL(&feedbackMux);
  const uint32_t dl = l - prevLeft, dr = r - prevRight;
  const int32_t encoderDelta = enc - prevTurret;
  prevLeft = l; prevRight = r; prevTurret = enc;
  lastEncoderDelta = encoderDelta;
  if (encoderDelta != 0) turretMovedAt = now;

  // PG pulses carry no direction, so use the direction the wheels were told to go.
  // Right wheel further than left = robot turned left (counter-clockwise).
  const float lRev = direction * (float)dl / LEFT_PG_PER_REV;
  const float rRev = direction * (float)dr / RIGHT_PG_PER_REV;
  const float robotYawDeg = 180.0f * WHEEL_DIAMETER_IN / TRACK_IN * (rRev - lRev);
  const float actualDeg = TURRET_ENCODER_SIGN * (float)enc * 360.0f / (TURRET_COUNTS_PER_REV * GEAR_RATIO);
  const float dtS = elapsed / 1000.0f;
  const float turretStepDeg = TURRET_ENCODER_SIGN * (float)encoderDelta * 360.0f / (TURRET_COUNTS_PER_REV * GEAR_RATIO);
  robotRateDegS += TURRET_RATE_FILTER * (robotYawDeg / dtS - robotRateDegS);
  turretRateDegS += TURRET_RATE_FILTER * (turretStepDeg / dtS - turretRateDegS);

  static float yawSincePrint = 0.0f;
  static uint32_t lastPrint = 0;
  yawSincePrint += robotYawDeg;
  if (now - lastPrint >= TURRET_PRINT_MS) {
    Serial.printf("PG L=%lu R=%lu | robot turned %.1f deg | turret enc=%ld angle=%.1f target=%.1f | "
                  "rate robot=%.0f turret=%.0f deg/s gain=%.2f | "
                  "armed=%d buttons=0x%04X turret button=%s motor=%s pwm=%d A=%d B=%d | hold %s | fault: %s\n",
                  (unsigned long)l, (unsigned long)r, yawSincePrint, (long)enc,
                  actualDeg, targetTurretDeg, robotRateDegS, turretRateDegS, turretGain, armed ? 1 : 0, padButtons,
                  turretManual > 0 ? "L" : turretManual < 0 ? "R" : "-",
                  turretDirection > 0 ? "L" : turretDirection < 0 ? "R" : "off", turretPwm,
                  digitalRead(TURRET_A), digitalRead(TURRET_B),
                  headingHold ? "ON" : "OFF", turretFault ? turretFault : "none");
    yawSincePrint = 0.0f;
    lastPrint = now;
  }

  static int wrongDirectionSamples = 0;
  if (turretDirection == 0) wrongDirectionSamples = 0;

  // Bench test from the serial monitor. Runs without the controller.
  if (turretTestDir != 0) {
    if ((int32_t)(now - turretTestUntil) < 0) {
      driveTurret(turretTestDir, TURRET_MANUAL_PWM, now);
    } else {
      stopTurret();
      Serial.printf("TURRET TEST %s done: encoder moved %ld counts. Which way did the turret turn?\n",
                    turretTestDir > 0 ? "L" : "R", (long)(enc - turretTestStartCount));
      turretTestDir = 0;
      targetTurretDeg = actualDeg;
    }
    return;
  }

  if (!ENABLE_TURRET || !armed) {
    stopTurret();
    targetTurretDeg = actualDeg;
    return;
  }

  // Manual aiming always works, even with heading hold off or faulted.
  if (turretManual != 0) {
    driveTurret(turretManual, TURRET_MANUAL_PWM, now);
    targetTurretDeg = actualDeg;  // hold wherever it is let go
    return;
  }

  if (!headingHold || turretFault) {
    stopTurret();
    targetTurretDeg = actualDeg;
    return;
  }

  // Only judge direction once it has been driven for a while, so leftover
  // momentum from the previous move is not mistaken for a wiring problem.
  if (turretDirection != 0 && encoderDelta != 0 &&
      now - turretStartedAt >= TURRET_DIRECTION_CHECK_AFTER_MS) {
    if (TURRET_ENCODER_SIGN * encoderDelta * turretDirection < 0) {
      if (++wrongDirectionSamples >= 5) {
        faultTurret("turret moving against the command (check TURRET_L_IS_IN1_HIGH / TURRET_ENCODER_SIGN)"); return;
      }
    } else {
      wrongDirectionSamples = 0;
    }
  }

  if (TURRET_SPEED_MODE) {
    // Run the turret continuously at the robot's turn rate, in the opposite
    // direction. No target angle and no travel limit.
    static float speedTrim = 0.0f;
    const float wantedRate = turretGain * TURRET_FOLLOW_SIGN * robotRateDegS;  // turret deg/s, + = anticlockwise
    targetTurretDeg = actualDeg;              // unused in this mode; keeps the print readable
    if (fabsf(wantedRate) < TURRET_SPEED_MIN_DEG_S) {
      stopTurret(); speedTrim = 0.0f; return;
    }
    const int wanted = wantedRate > 0 ? 1 : -1;
    if (turretDirection != 0 && wanted != turretDirection) {
      stopTurret(); speedTrim = 0.0f; return;  // robot reversed its turn
    }
    // Feedforward from the robot's rate, plus a slow trim that corrects using
    // the turret's measured speed so the two rates actually match.
    if (turretDirection == wanted) {
      speedTrim += TURRET_SPEED_TRIM_GAIN * (fabsf(wantedRate) - wanted * turretRateDegS) * elapsed / 1000.0f;
      speedTrim = constrain(speedTrim, -TURRET_SPEED_TRIM_MAX, TURRET_SPEED_TRIM_MAX);
    }
    const int pwm = constrain((int)lroundf(TURRET_SPEED_START_PWM +
                                           TURRET_SPEED_PWM_PER_DEG_S * fabsf(wantedRate) + speedTrim),
                              TURRET_SPEED_FLOOR_PWM, 255);
    if (!driveTurret(wanted, pwm, now)) return;
    if (now - turretMovedAt >= TURRET_STALL_MS) {
      faultTurret("no encoder movement (raise TURRET_SPEED_START_PWM)");
    }
    return;
  }

  // ---- Angle mode: hold a target angle (moves in small steps) ----
  targetTurretDeg += turretGain * TURRET_FOLLOW_SIGN * robotYawDeg;

  const float error = targetTurretDeg - actualDeg;
  const float threshold = turretDirection == 0 ? TURRET_START_DEG : TURRET_STOP_DEG;
  if (fabsf(error) <= threshold) { stopTurret(); return; }
  const int wanted = error > 0 ? 1 : -1;
  if (turretDirection != 0 && wanted != turretDirection) { stopTurret(); return; }  // overshoot
  const int pwm = constrain((int)lroundf(TURRET_MAX_PWM * fabsf(error) / TURRET_FULL_PWM_DEG),
                            TURRET_MIN_PWM, TURRET_MAX_PWM);
  if (!driveTurret(wanted, pwm, now)) return;
  if (now - turretMovedAt >= TURRET_STALL_MS) {
    faultTurret("no encoder movement (check encoder on 34/35, or raise TURRET_MIN_PWM)");
  }
}

float shapeStick(int raw, int deadzone) {
  const int magnitude = abs(raw);
  if (magnitude <= deadzone) return 0.0f;
  const float scaled = fminf(1.0f,
                             (magnitude - deadzone) / (512.0f - deadzone));
  return raw < 0 ? -scaled : scaled;
}

void stopDrive(uint32_t now) {
  if (!driving) return;

  digitalWrite(LEFT_EN, LOW);
  digitalWrite(RIGHT_EN, LOW);
  dacWrite(LEFT_SV, 0);
  dacWrite(RIGHT_SV, 0);
  driving = false;
  stoppedAtMs = now;
}

void disarmDrive(uint32_t now) {
  stopDrive(now);
  stopTurret();
  armed = false;
  lidarOverrideHeld = false;
  throttle = 0.0f;
  steer = 0.0f;
  turretManual = 0;
}

void setWheel(int svPin, int enPin, int speed) {
  if (speed == 0) digitalWrite(enPin, LOW);
  dacWrite(svPin, speed);
  if (speed > 0) digitalWrite(enPin, HIGH);
}

void updateDrive(uint32_t now) {
  const bool useFrontLidar = throttle > 0.0f && !lidarOverrideHeld;
  const bool forwardInhibited = useFrontLidar &&
                                (lidarBlocked || forwardRearmRequired);
  // Scale the requested forward command in proportion to the remaining clearance.
  const float speedScale = useFrontLidar
      ? fminf(1.0f, fmaxf(0.0f, DRIVE_KP * (nearestMm - kStopDistanceMm) / (float)(kSlowDistanceMm - kStopDistanceMm)))
      : 1.0f;
  const int base = lroundf(fabsf(throttle) * speedScale * MAX_DAC);
  if (!armed || base == 0 || forwardInhibited) {
    stopDrive(now);
    return;
  }

  const int wantedDirection = throttle > 0.0f ? 1 : -1;
  if (wantedDirection != direction) {
    stopDrive(now);
    if (direction != 0 && now - stoppedAtMs < REVERSE_COAST_MS) return;

    const bool forward = wantedDirection > 0;
    digitalWrite(LEFT_FR,
                 (forward == LEFT_FORWARD_FR_HIGH) ? HIGH : LOW);
    digitalWrite(RIGHT_FR,
                 (forward == RIGHT_FORWARD_FR_HIGH) ? HIGH : LOW);
    direction = wantedDirection;
    directionSetAtMs = now;
    return;
  }

  if (now - directionSetAtMs < DIRECTION_SETTLE_MS) return;

  const int leftSpeed = lroundf(base * (1.0f - fmaxf(-steer, 0.0f) * STEERING_GAIN));
  const int rightSpeed = lroundf(base * (1.0f - fmaxf(steer, 0.0f) * STEERING_GAIN));
  setWheel(LEFT_SV, LEFT_EN, leftSpeed);
  setWheel(RIGHT_SV, RIGHT_EN, rightSpeed);
  driving = true;
}

void onConnectedController(ControllerPtr controller) {
  if (pad == nullptr) {
    pad = controller;
    disarmDrive(millis());
  }
}

void onDisconnectedController(ControllerPtr controller) {
  if (controller == pad) {
    disarmDrive(millis());
    pad = nullptr;
  }
}

bool parseUnsigned(const char* token, uint32_t limit, uint32_t& value) {
  if (*token == '\0') return false;
  for (const char* p = token; *p; ++p) {
    if (*p < '0' || *p > '9') return false;
  }
  errno = 0;
  char* end = nullptr;
  const unsigned long result = strtoul(token, &end, 10);
  if (errno == ERANGE || *end != '\0' || result > limit) return false;
  value = static_cast<uint32_t>(result);
  return true;
}

bool parseFrame(char* line, ScanFrame& frame) {
  // Unlike strtok, this preserves empty fields so corrupted lines are rejected.
  char* fields[kFieldCount];
  size_t count = 1;
  fields[0] = line;
  for (char* p = line; *p; ++p) {
    if (*p == ',') {
      if (count == kFieldCount) return false;
      *p = '\0';
      fields[count++] = p + 1;
    }
  }
  if (count != kFieldCount || strcmp(fields[0], "IVY") != 0) return false;
  uint32_t value = 0;
  if (!parseUnsigned(fields[1], UINT32_MAX, value)) return false;
  frame.sequence = value;
  if (!parseUnsigned(fields[2], 255, value)) return false;
  frame.lidarId = static_cast<int>(value);
  for (size_t i = 0; i < kBinCount; ++i) {
    if (strcmp(fields[i + 3], "-1") == 0) {
      frame.distanceMm[i] = -1;
    } else {
      if (!parseUnsigned(fields[i + 3], 20000, value)) return false;
      frame.distanceMm[i] = static_cast<int>(value);
    }
  }
  frame.valid = true;
  return true;
}

void summarizeScan() {
  nearestMm = -1;
  nearestBin = -1;
  unknownBins = 0;
  for (size_t offset = 0; offset < kFrontBinCount; ++offset) {
    const size_t i = (kFirstFrontBin + offset) % kBinCount;
    const int distance = latestScan.distanceMm[i];
    if (distance <= 0) {  // -1 (no return) or 0 is NOT evidence of clear space.
      ++unknownBins;
    } else if (nearestMm < 0 || distance < nearestMm) {
      nearestMm = distance;
      nearestBin = static_cast<int>(i);
    }
  }
}

// Diagnostics: what the Pi link is actually delivering.
char lastBadLine[121] = "";
uint32_t goodLines = 0, badLines = 0, badBytes = 0;
int lastBadByte = -1;

void handlePiByte(char c) {
  if (c == '\n') {
    if (!discardUntilNewline && lineLength > 0) {
      // Accept either LF or CRLF line endings.
      if (lineBuffer[lineLength - 1] == '\r') --lineLength;
      lineBuffer[lineLength] = '\0';
      ScanFrame parsed;
      char rawCopy[sizeof(lastBadLine)];
      strlcpy(rawCopy, lineBuffer, sizeof(rawCopy));  // parseFrame edits the buffer
      if (!parseFrame(lineBuffer, parsed)) {
        frameError = true;
        ++badLines;
        strlcpy(lastBadLine, rawCopy, sizeof(lastBadLine));
      } else {
        ++goodLines;
        if (parsed.lidarId == kExpectedLidarId &&
            (!latestScan.valid || parsed.sequence != latestScan.sequence)) {
          // Repeated copies of the same scan must not refresh the timeout.
          // A new sequence may be smaller if the Pi sender has restarted.
          parsed.receivedAtMs = millis();
          latestScan = parsed;
          frameError = false;
          summarizeScan();
        }
      }
    }
    lineLength = 0;
    discardUntilNewline = false;
    return;
  }
  if (discardUntilNewline) return;
  if ((c != '\r' && (static_cast<unsigned char>(c) < 32 ||
                      static_cast<unsigned char>(c) > 126)) ||
      lineLength + 1 >= kLineCapacity) {
    // Do not accidentally parse the tail of a corrupt/overlong line.
    ++badBytes;
    lastBadByte = static_cast<unsigned char>(c);
    discardUntilNewline = true;
    lineLength = 0;
    frameError = true;
    return;
  }
  lineBuffer[lineLength++] = c;
}

const char* lidarBlockReason(uint32_t now) {
  if (frameError) return "malformed frame";
  if (!latestScan.valid) return "waiting for LiDAR";
  if (now - latestScan.receivedAtMs >= kScanTimeoutMs) return "scan timeout";
  if (nearestMm > 0 && nearestMm <= kStopDistanceMm) return "front obstacle";
  if (unknownBins != 0) return "missing front bins";
  if (lidarBlocked && nearestMm < kResumeDistanceMm) return "waiting for clearance";
  return nullptr;
}

void updateLidarInterlock(uint32_t now) {
  const char* reason = lidarBlockReason(now);
  lidarBlocked = reason != nullptr;
  lidarStatus = lidarBlocked ? reason : "front clear";
  if (lidarBlocked && throttle > 0.0f && !lidarOverrideHeld) {
    forwardRearmRequired = true;
    stopDrive(now);
  }
}

void pollLidar() {
  // Check for expired data before accepting a new scan.
  updateLidarInterlock(millis());
  for (size_t n = 0; n < kLineCapacity && PiSerial.available() > 0; ++n) {
    const char c = static_cast<char>(PiSerial.read());
    const bool previousError = frameError;
    handlePiByte(c);
    // Apply the interlock to every frame, even if a clear frame follows an
    // obstructed one in the same UART read pass.
    if (c == '\n' || (!previousError && frameError)) updateLidarInterlock(millis());
  }
}

void printLidarStatus(uint32_t now) {
  static uint32_t lastPrintMs = 0;
  if (now - lastPrintMs < kPrintIntervalMs) return;
  lastPrintMs = now;

  const char* status = !lidarBlocked && forwardRearmRequired
      ? "front clear, center sticks for forward" : lidarStatus;
  Serial.printf("LiDAR: %s | X override=%s | sector starts at bin %u | nearest=%d mm (bin %d) | unknown=%u/%u\n",
                status, lidarOverrideHeld ? "ON" : "OFF",
                static_cast<unsigned>(kFirstFrontBin), nearestMm, nearestBin,
                static_cast<unsigned>(unknownBins),
                static_cast<unsigned>(kFrontBinCount));
  Serial.printf("Pi link: good lines=%lu bad lines=%lu bad bytes=%lu (last bad byte 0x%02X, or line too long)\n",
                (unsigned long)goodLines, (unsigned long)badLines, (unsigned long)badBytes,
                lastBadByte < 0 ? 0 : lastBadByte);
  if (badLines > 0) Serial.printf("Last rejected line: \"%s\"\n", lastBadLine);
  // Print the full scan for mounting calibration. Only front bins affect driving.
  if (latestScan.valid && !frameError && now - latestScan.receivedAtMs < kScanTimeoutMs) {
    Serial.print("bins 0..35:");
    for (size_t bin = 0; bin < kBinCount; ++bin) {
      Serial.printf(" %d", latestScan.distanceMm[bin]);
    }
    Serial.println();
  }
}

void setup() {
  pinMode(LEFT_EN, OUTPUT);
  pinMode(RIGHT_EN, OUTPUT);
  digitalWrite(LEFT_EN, LOW);
  digitalWrite(RIGHT_EN, LOW);

  pinMode(LEFT_FR, OUTPUT);
  pinMode(RIGHT_FR, OUTPUT);
  digitalWrite(LEFT_FR, LOW);
  digitalWrite(RIGHT_FR, LOW);
  dacWrite(LEFT_SV, 0);
  dacWrite(RIGHT_SV, 0);

  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  PiSerial.setRxBufferSize(1024);
  PiSerial.begin(115200, SERIAL_8N1, kPiRxPin, kPiTxPin);

  setupTurret();
  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.enableVirtualDevice(false);
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '+' || c == '=') { changeTurretGain(TURRET_GAIN_STEP); continue; }
    if (c == '-' || c == '_') { changeTurretGain(-TURRET_GAIN_STEP); continue; }
    if (c != 'l' && c != 'L' && c != 'r' && c != 'R') continue;
    if (!ENABLE_TURRET) { Serial.println("ENABLE_TURRET is false"); continue; }
    turretTestDir = (c == 'l' || c == 'L') ? 1 : -1;
    turretTestUntil = millis() + 1000;
    portENTER_CRITICAL(&feedbackMux);
    turretTestStartCount = turretCount;
    portEXIT_CRITICAL(&feedbackMux);
    const bool in1High = (turretTestDir > 0) == TURRET_L_IS_IN1_HIGH;
    Serial.printf("TURRET TEST %s: IN1(18)=%s IN2(19)=%s ENA(17) PWM=%d for 1 s\n",
                  turretTestDir > 0 ? "L" : "R", in1High ? "HIGH" : "LOW",
                  in1High ? "LOW" : "HIGH", TURRET_MANUAL_PWM);
  }
}

void loop() {
  readSerialCommands();
  pollLidar();
  const bool updated = BP32.update();
  const uint32_t now = millis();
  const bool connected = pad && pad->isConnected() && pad->isGamepad();

  if (!connected || now - lastReportMs >= REPORT_TIMEOUT_MS) {
    disarmDrive(now);
  }

  const bool receivedReport = updated && connected && pad->hasData();
  if (receivedReport) {
    lastReportMs = now;
    // Bluepad32's default positional mapping calls the top face button y().
    // That button is labeled X on the Nintendo Switch Pro Controller.
    lidarOverrideHeld = pad->y();
    throttle = -shapeStick(pad->axisY(), THROTTLE_DEADZONE);
    steer = shapeStick(pad->axisRX(), STEERING_DEADZONE);
    // L shoulder turns the turret left (CCW), R shoulder right (CW).
    padButtons = pad->buttons();
    // L or ZL turns the turret left, R or ZR right.
    turretManual = ((pad->l1() || pad->l2()) ? 1 : 0) - ((pad->r1() || pad->r2()) ? 1 : 0);
    const bool plusDown = pad->miscStart();         // Plus: heading hold on/off
    if (plusDown && !plusWasDown) toggleHeadingHold();
    plusWasDown = plusDown;
    const uint8_t dpad = pad->dpad();                // D-pad up/down: turret gain
    if ((dpad & DPAD_UP) && !(dpadWasDown & DPAD_UP)) changeTurretGain(TURRET_GAIN_STEP);
    if ((dpad & DPAD_DOWN) && !(dpadWasDown & DPAD_DOWN)) changeTurretGain(-TURRET_GAIN_STEP);
    dpadWasDown = dpad;
    if (pad->miscSelect()) resetTurretFault();      // Minus: clear turret fault
  }

  updateLidarInterlock(now);
  if (receivedReport && throttle == 0.0f && steer == 0.0f) {
    armed = true;
    if (!lidarBlocked) forwardRearmRequired = false;
  }
  updateTurret(now);
  updateDrive(now);
  printLidarStatus(now);
  delay(1);
}
