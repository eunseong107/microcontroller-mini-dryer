#include <Arduino.h>
#include <Servo.h>

constexpr uint8_t servoPin = 3;
constexpr uint8_t powerLed = A3;
constexpr uint8_t fanOutputs[] = {A0, 5, 8};
Servo door;

void setup() {
  for (uint8_t pin : fanOutputs) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  digitalWrite(powerLed, LOW);
  pinMode(powerLed, OUTPUT);
  door.write(0);
  door.attach(servoPin);
}

void loop() {
  door.write(0);
  delay(3000);
  door.write(90);
  delay(3000);
}
