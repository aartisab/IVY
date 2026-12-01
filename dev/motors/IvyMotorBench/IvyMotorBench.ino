#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_timer.h>

// Ivy single-motor bench test. Arduino-ESP32 3.x, classic ESP32 Dev Module.
// ESP32 USB supplies the board. A separate 24 V supply powers the BLD-305S.
// Join "Ivy-Motor-Bench" (password "ivy-motor-24") and open http://192.168.4.1.
//
// Signal wiring, with power off:
// GPIO25 (built-in DAC) -> driver SV directly.
// ESP32 GND -> driver signal GND.
// EN and F/R each have a separate 2N3904 switch:
//   GPIO26 (EN) or GPIO27 (F/R) -> 1 kΩ -> base.
//   10 kΩ from base to emitter. Emitter -> signal GND. Collector -> driver EN or F/R.
//   GPIO HIGH grounds the corresponding driver input. Check transistor pinout.
// Motor phase U/V/W -> MA/MB/MC. Match Hall HA/HB/HC, +5V and GND by label.
// Leave BK, PG, ALM and the control connector's +5V unwired.
// Keep the motor clamped, its shaft free of any wheel/load, and 24 V cutoff accessible.
// Release EN to coast. Verify the shaft has stopped before changing direction.

constexpr uint8_t kSpeedPin = 25;
constexpr uint8_t kEnablePin = 26;
constexpr uint8_t kDirectionPin = 27;
constexpr int kMaxSpeedPercent = 50;
constexpr int64_t kSettleUs = 80000;  // Set direction and speed before enabling.
constexpr int64_t kJogUs = 2000000;
constexpr int64_t kCoastUs = 2000000;

WebServer server(80);
SemaphoreHandle_t motorMutex;
esp_timer_handle_t motorTimer;
bool ready = false;

enum class MotorState { Idle, Preparing, Jogging, Coasting };
MotorState motorState = MotorState::Idle;
int64_t deadlineUs = 0;
uint32_t jogToken = 1;

const char *stateMessage(MotorState state);
void sendState(int code, MotorState state, const char *message, uint32_t token = 0);

const char kPage[] PROGMEM = R"HTML(
<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Ivy Motor Bench</title>
<style>
  * { box-sizing: border-box }
  body { margin: 0; padding: 2rem 1rem; background: #e8f0ec; color: #142e26;
         font: 1rem/1.5 system-ui, sans-serif }
  main { max-width: 31rem; margin: auto; padding: clamp(1rem, 5vw, 2rem);
         background: #fff; border: 1px solid #c4d8ce; border-radius: 1rem }
  h1 { margin: 0 0 1.5rem; line-height: 1.15 }
  label, output { font-weight: 650 }
  output { float: right }
  input { width: 100%; margin: .75rem 0 0; accent-color: #14664c }
  .hint { color: #455950; margin: 0 0 1.25rem }
  .jogs { display: grid; grid-template-columns: 1fr 1fr; gap: .65rem }
  button { padding: .85rem .5rem; border: 0; border-radius: .6rem; cursor: pointer;
           background: #14664c; color: white; font: inherit; font-weight: 700 }
  button:disabled { background: #dbe7e1; color: #455950; cursor: default }
  #stop { width: 100%; margin-top: .65rem; background: #a6222c }
  #status { min-height: 1.5em; margin-bottom: 0; font-weight: 650 }
</style>
<main>
  <h1>Ivy Motor Bench</h1>
  <label for="speed">Speed command</label>
  <output id="value" for="speed">10%</output>
  <input id="speed" type="range" min="1" max="50" value="10">
  <p class="hint">Percent of the ESP32’s 3.3 V speed signal range. Each jog lasts two seconds. Let the shaft stop fully before reversing.</p>
  <div class="jogs">
    <button type="button" data-dir="forward" disabled>Jog forward</button>
    <button type="button" data-dir="reverse" disabled>Jog reverse</button>
  </div>
  <button type="button" id="stop">Stop (coast)</button>
  <p id="status" role="status">Connecting…</p>
</main>
<script>
const speed = document.querySelector('#speed');
const value = document.querySelector('#value');
const jogs = document.querySelectorAll('[data-dir]');
const statusText = document.querySelector('#status');
let commandInFlight = false;
let pollInFlight = false;
let revision = 0;
let jogToken = 0;

function show(state) {
  jogToken = state.token;
  if (statusText.textContent !== state.message) statusText.textContent = state.message;
  jogs.forEach(button => { button.disabled = !state.canJog || commandInFlight; });
}

async function request(path, options) {
  const response = await fetch(path, { headers: { 'X-Ivy-Bench': '1' }, cache: 'no-store',
    signal: AbortSignal.timeout(1500), ...options });
  return response.json();
}

async function refresh() {
  if (pollInFlight || commandInFlight) return;
  pollInFlight = true;
  const current = revision;
  try {
    const state = await request('/status');
    if (current === revision) show(state);
  } catch {
    if (current === revision) show({ message: 'Connection lost', canJog: false });
  } finally {
    pollInFlight = false;
  }
}

async function command(path, body) {
  const current = ++revision;
  commandInFlight = true;
  jogs.forEach(button => { button.disabled = true; });
  try {
    const state = await request(path, { method: 'POST', body });
    if (current === revision) {
      commandInFlight = false;
      show(state);
    }
  } catch {
    if (current === revision) {
      commandInFlight = false;
      show({ message: 'No reply from ESP32', canJog: false });
    }
  }
}

speed.addEventListener('input', () => { value.textContent = speed.value + '%'; });
jogs.forEach(button => button.addEventListener('click', () => {
  command('/jog', new URLSearchParams({ direction: button.dataset.dir, speed: speed.value, token: jogToken }));
}));
document.querySelector('#stop').addEventListener('click', () => command('/stop'));
refresh();
setInterval(refresh, 350);
</script>
</html>
)HTML";

void disableMotor(int64_t now) {
  digitalWrite(kEnablePin, LOW);
  dacWrite(kSpeedPin, 0);
  motorState = MotorState::Coasting;
  deadlineUs = now + kCoastUs;
}

// Runs from the ESP timer task, even while the HTTP server waits for a client.
void updateMotor(void *) {
  xSemaphoreTake(motorMutex, portMAX_DELAY);
  const int64_t now = esp_timer_get_time();
  if (now >= deadlineUs) {
    switch (motorState) {
      case MotorState::Preparing:
        digitalWrite(kEnablePin, HIGH);
        motorState = MotorState::Jogging;
        deadlineUs = now + kJogUs;
        break;
      case MotorState::Jogging:
        disableMotor(now);
        break;
      case MotorState::Coasting:
        motorState = MotorState::Idle;
        break;
      case MotorState::Idle:
        break;
    }
  }
  xSemaphoreGive(motorMutex);
}

const char *stateMessage(MotorState state) {
  switch (state) {
    case MotorState::Preparing: return "Preparing to jog";
    case MotorState::Jogging: return "Jog command active";
    case MotorState::Coasting: return "Coast delay";
    case MotorState::Idle: return "Drive disabled";
  }
  return "Unknown state";
}

void sendState(int code, MotorState state, const char *message, uint32_t token) {
  char json[144];
  snprintf(json, sizeof(json), "{\"canJog\":%s,\"token\":%lu,\"message\":\"%s\"}",
           state == MotorState::Idle && token != 0 ? "true" : "false",
           static_cast<unsigned long>(token),
           message ? message : stateMessage(state));
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", json);
}

void handleStatus() {
  xSemaphoreTake(motorMutex, portMAX_DELAY);
  const MotorState state = motorState;
  const uint32_t token = jogToken;
  xSemaphoreGive(motorMutex);
  sendState(200, state, nullptr, token);
}

bool acceptCommand() {
  if (server.header("X-Ivy-Bench") == "1") return true;
  sendState(403, MotorState::Preparing, "Open the motor control page to send commands");
  return false;
}

void handleJog() {
  if (!acceptCommand()) return;
  const String direction = server.arg("direction");
  const String speed = server.arg("speed");
  const String token = server.arg("token");
  const int percent = speed.toInt();
  if ((direction != "forward" && direction != "reverse") ||
      speed != String(percent) || percent < 1 || percent > kMaxSpeedPercent) {
    sendState(400, MotorState::Preparing, "Invalid jog command");
    return;
  }

  xSemaphoreTake(motorMutex, portMAX_DELAY);
  if (motorState != MotorState::Idle) {
    const MotorState state = motorState;
    xSemaphoreGive(motorMutex);
    sendState(409, state, "Wait for the current jog and coast delay");
    return;
  }

  // A Stop invalidates an older jog POST even if that POST arrives later.
  if (token != String(jogToken)) {
    xSemaphoreGive(motorMutex);
    sendState(409, MotorState::Idle, "Refresh motor status and try again");
    return;
  }
  ++jogToken;

  digitalWrite(kDirectionPin, direction == "reverse" ? HIGH : LOW);
  const uint8_t speedCode = (percent * 255 + 50) / 100;
  dacWrite(kSpeedPin, speedCode);
  motorState = MotorState::Preparing;
  deadlineUs = esp_timer_get_time() + kSettleUs;
  xSemaphoreGive(motorMutex);
  sendState(202, MotorState::Preparing, nullptr);
}

void handleStop() {
  if (!acceptCommand()) return;
  xSemaphoreTake(motorMutex, portMAX_DELAY);
  ++jogToken;
  if (motorState == MotorState::Preparing || motorState == MotorState::Jogging) {
    disableMotor(esp_timer_get_time());
  }
  const MotorState state = motorState;
  xSemaphoreGive(motorMutex);
  sendState(200, state, nullptr);
}

void setup() {
  pinMode(kEnablePin, OUTPUT);
  digitalWrite(kEnablePin, LOW);
  pinMode(kDirectionPin, OUTPUT);
  digitalWrite(kDirectionPin, LOW);
  Serial.begin(115200);

  dacWrite(kSpeedPin, 0);

  motorMutex = xSemaphoreCreateMutex();
  esp_timer_create_args_t timerArgs = {};
  timerArgs.callback = updateMotor;
  timerArgs.name = "motor_jog";
  if (!motorMutex || esp_timer_create(&timerArgs, &motorTimer) != ESP_OK ||
      esp_timer_start_periodic(motorTimer, 10000) != ESP_OK) {
    Serial.println("Motor timer initialization failed. Drive disabled.");
    return;
  }

  if (!WiFi.softAP("Ivy-Motor-Bench", "ivy-motor-24", 1, false, 1)) {
    Serial.println("Unable to start Wi-Fi. Drive disabled.");
    return;
  }

  const char *headers[] = {"X-Ivy-Bench"};
  server.collectHeaders(headers, 1);
  server.on("/", HTTP_GET, [] { server.send_P(200, "text/html", kPage); });
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/jog", HTTP_POST, handleJog);
  server.on("/stop", HTTP_POST, handleStop);
  server.begin();
  ready = true;

  Serial.print("Open http://");
  Serial.println(WiFi.softAPIP());
}

void loop() {
  if (ready) server.handleClient();
  delay(2);
}
