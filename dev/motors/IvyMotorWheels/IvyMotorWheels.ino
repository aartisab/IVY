#include <Arduino.h>
#include <Bluepad32.h>
#include <math.h>

// Tune these for your chassis.
constexpr int THROTTLE_DEADZONE = 40;
constexpr int STEERING_DEADZONE = 55;
constexpr int MAX_DAC = 255;             // About 3.2 V at full stick (DAC max)
constexpr float STEERING_GAIN = 0.65f;   // Inside wheel reduction at full steer
constexpr bool LEFT_FORWARD_FR_HIGH = false;
constexpr bool RIGHT_FORWARD_FR_HIGH = true;  // Starting guess for mirrored wheels

constexpr uint32_t REPORT_TIMEOUT_MS = 250;
constexpr uint32_t REVERSE_COAST_MS = 2000;
constexpr uint32_t DIRECTION_SETTLE_MS = 80;

constexpr int LEFT_SV = 25, LEFT_EN = 27, LEFT_FR = 32;
constexpr int RIGHT_SV = 26, RIGHT_EN = 33, RIGHT_FR = 23;

static_assert(MAX_DAC > 0 && MAX_DAC <= 255, "MAX_DAC must be 1 to 255");
static_assert(STEERING_GAIN >= 0.0f && STEERING_GAIN <= 1.0f,
              "STEERING_GAIN must be 0 to 1");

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
  throttle = 0.0f;
  steer = 0.0f;
}

void setWheel(int svPin, int enPin, int speed) {
  if (speed == 0) digitalWrite(enPin, LOW);
  dacWrite(svPin, speed);
  if (speed > 0) digitalWrite(enPin, HIGH);
}

void updateDrive(uint32_t now) {
  const int base = lroundf(fabsf(throttle) * MAX_DAC);
  if (!armed || base == 0) {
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

  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.enableVirtualDevice(false);
}

void loop() {
  const bool updated = BP32.update();
  const uint32_t now = millis();
  const bool connected = pad && pad->isConnected() && pad->isGamepad();

  if (!connected || now - lastReportMs >= REPORT_TIMEOUT_MS) {
    disarmDrive(now);
  }

  if (updated && connected && pad->hasData()) {
    lastReportMs = now;
    throttle = -shapeStick(pad->axisY(), THROTTLE_DEADZONE);
    steer = shapeStick(pad->axisRX(), STEERING_DEADZONE);
    if (throttle == 0.0f && steer == 0.0f) armed = true;
  }

  updateDrive(now);
  delay(1);
}