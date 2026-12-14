#include <Arduino.h>

constexpr uint8_t testLed = A3;
constexpr uint8_t relay = A0;
constexpr uint8_t fanPwm = 5;
constexpr uint8_t driverStandby = 8;

void setup() {
  const uint8_t fanOutputs[] = {relay, fanPwm, driverStandby};
  for (uint8_t pin : fanOutputs) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  digitalWrite(testLed, HIGH);
  pinMode(testLed, OUTPUT);
}

void loop() {
  digitalWrite(testLed, LOW);
  delay(3000);
  digitalWrite(testLed, HIGH);
  delay(3000);
}
