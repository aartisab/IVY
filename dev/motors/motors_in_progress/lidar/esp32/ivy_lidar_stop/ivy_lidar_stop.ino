// Ivy: LiDAR stop-only BENCH TEST. No motor outputs and no steering.
// Pi GPIO14 / physical pin 8 -> ESP GPIO16 / RX2; common GND.
// Pi sends: IVY,<sequence>,<lidar_id>,<36 distances in mm>\n
// USB Serial Monitor: 115200 baud. Send w to request forward, s to stop.
// w stays requested until s or reset: this simulates a held joystick.
// Replace that latched request with a live joystick + timeout before motor use.

#include <Arduino.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>

// BENCH distances measured from the LiDAR, not the edge of a future base.
// All 36 bins are checked, so an obstacle beside or behind it also stops it.
constexpr int kStopDistanceMm = 400;
constexpr int kResumeDistanceMm = 500;  // Prevent chatter near 400 mm.
constexpr uint32_t kScanTimeoutMs = 500;
constexpr uint32_t kPrintIntervalMs = 500;
constexpr int kExpectedLidarId = 0;
constexpr size_t kBinCount = 36;
constexpr size_t kFieldCount = 3 + kBinCount;
constexpr size_t kLineCapacity = 512;
constexpr int kPiRxPin = 16;
constexpr int kPiTxPin = 17;  // Leave disconnected; only receiving from Pi.

static_assert(kResumeDistanceMm > kStopDistanceMm, "Resume must exceed stop");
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
bool forwardRequested = false;
bool lidarBlocked = true;
bool forwardAllowed = false;  // Decision only: no motor driver is connected.
const char* stopReason = "no forward request";
int nearestMm = -1;
int nearestBin = -1;
size_t unknownBins = kBinCount;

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
  for (size_t i = 0; i < kBinCount; ++i) {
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

void updateDecision() {
  const char* sensorReason = "clear";
  if (frameError) {
    lidarBlocked = true;
    sensorReason = "malformed LiDAR frame";
  } else if (!latestScan.valid) {
    lidarBlocked = true;
    sensorReason = "waiting for LiDAR";
  } else if (static_cast<uint32_t>(millis() - latestScan.receivedAtMs) >=
             kScanTimeoutMs) {
    lidarBlocked = true;
    sensorReason = "LiDAR timeout";
  } else if (nearestMm > 0 && nearestMm <= kStopDistanceMm) {
    lidarBlocked = true;
    sensorReason = "obstacle within stop distance";
  } else if (unknownBins != 0) {
    lidarBlocked = true;
    sensorReason = "missing LiDAR bins";
  } else if (lidarBlocked && nearestMm < kResumeDistanceMm) {
    sensorReason = "waiting for resume clearance";
  } else {
    lidarBlocked = false;
  }
  forwardAllowed = forwardRequested && !lidarBlocked;
  stopReason = forwardRequested ? sensorReason : "no forward request";
}

void printDecision() {
  static bool havePrinted = false;
  static bool previousAllowed = false;
  static const char* previousReason = "";
  static uint32_t previousPrintMs = 0;
  const uint32_t now = millis();
  if (havePrinted && previousAllowed == forwardAllowed &&
      strcmp(previousReason, stopReason) == 0 &&
      static_cast<uint32_t>(now - previousPrintMs) < kPrintIntervalMs) return;

  Serial.printf("requested=%s allowed=%s | %s | nearest=%d mm (bin %d), unknown=%u/36\n",
                forwardRequested ? "FORWARD" : "STOP",
                forwardAllowed ? "FORWARD" : "STOP", stopReason,
                nearestMm, nearestBin, static_cast<unsigned int>(unknownBins));
  havePrinted = true;
  previousAllowed = forwardAllowed;
  previousReason = stopReason;
  previousPrintMs = now;
}

void setup() {
  Serial.begin(115200);
  PiSerial.setRxBufferSize(1024);  // Set before begin; a full frame is ~230 bytes.
  PiSerial.begin(115200, SERIAL_8N1, kPiRxPin, kPiTxPin);
  Serial.println("Ivy stop-only bench test: NO MOTOR OUTPUTS");
  Serial.println("Pi -> GPIO16 / RX2 at 115200. USB Serial Monitor: 115200.");
  Serial.println("Send w = held forward request; s = stop. Starts stopped.");
  Serial.printf("All 36 bins: stop <= %d mm, resume >= %d mm; timeout %lu ms.\n",
                kStopDistanceMm, kResumeDistanceMm,
                static_cast<unsigned long>(kScanTimeoutMs));
}

void loop() {
  // Bound each read pass so timeout and user-stop processing keep running.
  for (size_t n = 0; n < kLineCapacity && PiSerial.available() > 0; ++n) {
    handlePiByte(static_cast<char>(PiSerial.read()));
    updateDecision();
  }
  for (size_t n = 0; n < 64 && Serial.available() > 0; ++n) {
    const char c = static_cast<char>(Serial.read());
    if (c == 'w' || c == 'W') forwardRequested = true;
    if (c == 's' || c == 'S') forwardRequested = false;
  }
  updateDecision();  // Runs even when no new LiDAR bytes arrive.
  printDecision();
}
