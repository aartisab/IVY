#include <Arduino.h>
#include <Bluepad32.h>
#include <math.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>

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
constexpr int kSlowDistanceMm = 1000;  // Start reducing forward throttle here.
constexpr uint32_t kScanTimeoutMs = 500;
constexpr uint32_t kPrintIntervalMs = 1000;
constexpr int kExpectedLidarId = 0;
constexpr size_t kBinCount = 36;
constexpr size_t kFieldCount = 3 + kBinCount;
constexpr size_t kLineCapacity = 512;
constexpr int kPiRxPin = 16;
constexpr int kPiTxPin = 17;  // Leave disconnected; only receiving from Pi.

static_assert(kResumeDistanceMm > kStopDistanceMm, "Resume must exceed stop");
static_assert(kSlowDistanceMm > kResumeDistanceMm, "Slowdown must start before resume distance");
constexpr float kLidarKp = 1.0f / (kSlowDistanceMm - kStopDistanceMm);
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
      ? fminf(1.0f, fmaxf(0.0f, kLidarKp * (nearestMm - kStopDistanceMm)))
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
  updateDrive(now);
  printLidarStatus(now);
  delay(1);
}
