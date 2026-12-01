#include <Arduino.h>

constexpr int SPEED = 25;
constexpr int ENABLE = 26;
constexpr int REVERSE = 27;
constexpr unsigned long RUN_MS = 6000;  // Time at speed after the ramp

void runMotor(bool reverse) {
  digitalWrite(REVERSE, reverse ? HIGH : LOW);
  delay(100);  // Let the direction relay settle.

  dacWrite(SPEED, 20);
  digitalWrite(ENABLE, HIGH);

  for (int speed = 20; speed <= 85; ++speed) {
    dacWrite(SPEED, speed);
    delay(40);
  }

  delay(RUN_MS);
  digitalWrite(ENABLE, LOW);
  dacWrite(SPEED, 0);
}

void setup() {
  pinMode(ENABLE, OUTPUT);
  pinMode(REVERSE, OUTPUT);
  digitalWrite(ENABLE, LOW);
  digitalWrite(REVERSE, LOW);
  dacWrite(SPEED, 0);

  delay(8000);  // Time to turn on the driver supply.
  runMotor(false);
  delay(5000);  // Coast before reversing.
  runMotor(true);
}

void loop() {}