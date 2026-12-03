#include <Arduino.h>
#include <Bluepad32.h>
#include <math.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>

// Tune these two proportional gains independently (0.0 to 1.0).
constexpr float DRIVE_KP = 1.0f; // Match the working drive sketch.
constexpr bool ENABLE_TURRET = true; // false disables turret actuation only; feedback stays active.
constexpr float TURRET_KP = 0.25f;
static_assert(DRIVE_KP >= 0.0f && DRIVE_KP <= 1.0f, "DRIVE_KP must be 0 to 1");
static_assert(TURRET_KP >= 0.0f && TURRET_KP <= 1.0f, "TURRET_KP must be 0 to 1");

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

// Turret and wheel feedback. Verify PG voltage/interface before connecting.
constexpr int LEFT_PG = 21, RIGHT_PG = 22;
constexpr int TURRET_ENA = 17, TURRET_IN1 = 18, TURRET_IN2 = 19;
constexpr int TURRET_A = 34, TURRET_B = 35;
constexpr float WHEEL_DIAMETER_IN = 3.95f;
constexpr float TRACK_IN = 20.0f;
constexpr float GEAR_RATIO = 5.0f;
// Nominal rising PG edges per wheel revolution: 3 * 2 pole pairs * 25.
constexpr float LEFT_PG_PER_REV = 150.0f;
constexpr float RIGHT_PG_PER_REV = 150.0f;
// Nominal 2096 counts per geared output revolution; verify x4 decoding convention.
constexpr float TURRET_COUNTS_PER_REV = 2096.0f;
// Verify with unloaded turret: positive PWM must increase signed encoder count
// and positive signed count must correspond to CCW turret rotation from above.
constexpr int TURRET_ENCODER_SIGN = 1;
constexpr bool TURRET_POSITIVE_IN1_HIGH = true;
constexpr bool TURRET_CALIBRATED = true; // Nominal datasheet counts; bench-test signs and counts before floor operation.
constexpr float TURRET_LIMIT_DEG = 90.0f; // provisional relative to startup position
constexpr float TURRET_REFERENCE_DEG = 10.0f; // Full PWM at this error when gain = 1.
constexpr int TURRET_MIN_PWM = 100, TURRET_MAX_PWM = 180;
constexpr float TURRET_DEADBAND_DEG = 0.5f;
constexpr uint32_t TURRET_PERIOD_MS = 50;
constexpr uint32_t TURRET_STALL_MS = 500;
portMUX_TYPE feedbackMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t leftPulses = 0, rightPulses = 0;
volatile int32_t turretCount = 0;
volatile uint8_t turretAB = 0;
const int8_t DRAM_ATTR quadratureTable[16] = {0,1,-1,0,-1,0,0,1,1,0,0,-1,0,-1,1,0};
void IRAM_ATTR leftPGISR() { portENTER_CRITICAL_ISR(&feedbackMux); ++leftPulses; portEXIT_CRITICAL_ISR(&feedbackMux); }
void IRAM_ATTR rightPGISR() { portENTER_CRITICAL_ISR(&feedbackMux); ++rightPulses; portEXIT_CRITICAL_ISR(&feedbackMux); }
void IRAM_ATTR turretISR() {
  portENTER_CRITICAL_ISR(&feedbackMux);
  uint8_t ab = (digitalRead(TURRET_A) << 1) | digitalRead(TURRET_B);
  turretCount += quadratureTable[(turretAB << 2) | ab];
  turretAB = ab;
  portEXIT_CRITICAL_ISR(&feedbackMux);
}
uint32_t prevLeft = 0, prevRight = 0, feedbackAt = 0, turretMovedAt = 0;
int32_t prevTurret = 0;
float targetTurretDeg = 0;
float leftRPM = 0, rightRPM = 0;
int turretDirection = 0;
uint32_t turretStoppedAt = 0;
bool turretFault = false;
bool feedbackConfigured() {
  return LEFT_PG_PER_REV > 0 && RIGHT_PG_PER_REV > 0 && TURRET_CALIBRATED;
}
void stopTurret() {
  analogWrite(TURRET_ENA, 0);
  digitalWrite(TURRET_IN1, LOW); digitalWrite(TURRET_IN2, LOW);
  if (turretDirection != 0) turretStoppedAt = millis();
  turretDirection = 0;
}
void setupTurret() {
  pinMode(TURRET_ENA, OUTPUT); pinMode(TURRET_IN1, OUTPUT); pinMode(TURRET_IN2, OUTPUT);
  stopTurret();
  pinMode(LEFT_PG, INPUT); pinMode(RIGHT_PG, INPUT);
  pinMode(TURRET_A, INPUT); pinMode(TURRET_B, INPUT);
  turretAB = (digitalRead(TURRET_A) << 1) | digitalRead(TURRET_B);
  attachInterrupt(digitalPinToInterrupt(LEFT_PG), leftPGISR, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_PG), rightPGISR, RISING);
  attachInterrupt(digitalPinToInterrupt(TURRET_A), turretISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(TURRET_B), turretISR, CHANGE);
  feedbackAt = millis();
}
void updateTurret(uint32_t now) {
  if (!ENABLE_TURRET || !armed || turretFault || !feedbackConfigured()) stopTurret();
  uint32_t elapsed = now - feedbackAt;
  if (elapsed < TURRET_PERIOD_MS) return;
  feedbackAt = now;
  uint32_t l, r; int32_t enc;
  portENTER_CRITICAL(&feedbackMux);
  l = leftPulses; r = rightPulses; enc = turretCount;
  portEXIT_CRITICAL(&feedbackMux);
  uint32_t dl = l - prevLeft, dr = r - prevRight;
  prevLeft = l; prevRight = r;
  const int32_t encoderDelta = enc - prevTurret;
  if (encoderDelta != 0) turretMovedAt = now;
  prevTurret = enc;
  // Stop if sustained movement opposes the commanded direction.
  static int wrongDirectionSamples = 0;
  if (armed && turretDirection != 0 && encoderDelta != 0) {
    if (TURRET_ENCODER_SIGN * encoderDelta * turretDirection < 0) {
      if (++wrongDirectionSamples >= 3) {
        turretFault = true;
        stopTurret();
        Serial.println("TURRET FAULT: encoder direction mismatch");
      }
    } else {
      wrongDirectionSamples = 0;
    }
  } else if (turretDirection == 0 || !armed) {
    wrongDirectionSamples = 0;
  }
  if (!feedbackConfigured()) {
    static uint32_t last = 0;
    if (now - last >= 1000) { last = now; Serial.printf("CAL PG L=%lu R=%lu turret=%ld\n", (unsigned long)l, (unsigned long)r, (long)enc); }
    return;
  }
  // PG is unsigned; use the selected wheel direction, including coast.
  // This assumes no external back-driving and no reversal during coast.
  float lRev = direction * (float)dl / LEFT_PG_PER_REV;
  float rRev = direction * (float)dr / RIGHT_PG_PER_REV;
  leftRPM = lRev * 60000.0f / elapsed;
  rightRPM = rRev * 60000.0f / elapsed;
  float baseDeltaDeg = 180.0f * WHEEL_DIAMETER_IN / TRACK_IN * (rRev - lRev);
  float actualDeg = TURRET_ENCODER_SIGN * (float)enc * 360.0f / (TURRET_COUNTS_PER_REV * GEAR_RATIO);
  static float accumulatedYaw = 0.0f;
  static uint32_t accumulatedMs = 0;
  accumulatedYaw += baseDeltaDeg;
  accumulatedMs += elapsed;
  static uint32_t lastFeedbackPrint = 0;
  if (now - lastFeedbackPrint >= 250) {
    lastFeedbackPrint = now;
    Serial.printf("PG L=%lu R=%lu | RPM L=%.1f R=%.1f | robot omega=%.2f deg/s | turret encoder=%ld A=%d B=%d | turret actual=%.2f target=%.2f deg | turret=%s\n",
                  (unsigned long)l, (unsigned long)r, leftRPM, rightRPM,
                  accumulatedYaw * 1000.0f / accumulatedMs, (long)enc,
                  digitalRead(TURRET_A), digitalRead(TURRET_B), actualDeg, targetTurretDeg,
                  turretFault ? "FAULT" : (!ENABLE_TURRET ? "OFF" : "OK"));
    accumulatedYaw = 0.0f; accumulatedMs = 0;
  }
  if (!armed || !ENABLE_TURRET) { targetTurretDeg = actualDeg; return; }
  if (turretFault) return;
  targetTurretDeg -= baseDeltaDeg;
  if (fabsf(targetTurretDeg) >= TURRET_LIMIT_DEG || fabsf(actualDeg) >= TURRET_LIMIT_DEG) {
    turretFault = true; stopTurret(); Serial.println("TURRET FAULT: travel limit"); return;
  }
  float error = targetTurretDeg - actualDeg;
  if (TURRET_KP == 0.0f || fabsf(error) <= TURRET_DEADBAND_DEG) { stopTurret(); return; }
  int wanted = error > 0 ? 1 : -1;
  if (turretDirection != 0 && wanted != turretDirection) { stopTurret(); return; }
  if (turretDirection == 0) {
    if (now - turretStoppedAt < 150) return;
    bool high = (wanted > 0) == TURRET_POSITIVE_IN1_HIGH;
    digitalWrite(TURRET_IN1, high ? HIGH : LOW);
    digitalWrite(TURRET_IN2, high ? LOW : HIGH);
    turretDirection = wanted; turretMovedAt = now;
  }
  if (now - turretMovedAt >= TURRET_STALL_MS) {
    turretFault = true; stopTurret(); Serial.println("TURRET FAULT: no encoder movement"); return;
  }
  const float output = fminf(1.0f, TURRET_KP * fabsf(error) / TURRET_REFERENCE_DEG);
  int pwm = constrain((int)lroundf(output * TURRET_MAX_PWM), TURRET_MIN_PWM, TURRET_MAX_PWM);
  analogWrite(TURRET_ENA, pwm);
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

void handlePiByte(char c) {
  if (c == '\n') {
    if (!discardUntilNewline && lineLength > 0) {
      // Accept either LF or CRLF line endings.
      if (lineBuffer[lineLength - 1] == '\r') --lineLength;
      lineBuffer[lineLength] = '\0';
      ScanFrame parsed;
      if (!parseFrame(lineBuffer, parsed)) {
        frameError = true;
      } else if (parsed.lidarId == kExpectedLidarId &&
                 (!latestScan.valid || parsed.sequence != latestScan.sequence)) {
        // Repeated copies of the same scan must not refresh the timeout.
        // A new sequence may be smaller if the Pi sender has restarted.
        parsed.receivedAtMs = millis();
        latestScan = parsed;
        frameError = false;
        summarizeScan();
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

void loop() {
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
