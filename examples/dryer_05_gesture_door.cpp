#include <Arduino.h>
#include <Servo.h>

constexpr byte ServoPin = 3, PowerButton = 4, Trigger = 9, Echo = 10, PowerLed = A3;
constexpr byte OpenAngle = 0, ClosedAngle = 90;
Servo door;
bool powered = false, open = false, rawButton = HIGH, stableButton = HIGH;
bool gestureReady = false;
byte nearCount = 0, farCount = 0;
unsigned long buttonChanged = 0, lastPing = 0, doorMoved = 0;

void setup() {
  const byte fanOutputs[] = {A0, 5, 8};
  for (byte pin : fanOutputs) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  pinMode(PowerButton, INPUT_PULLUP);
  rawButton = stableButton = digitalRead(PowerButton);
  digitalWrite(PowerLed, HIGH);
  pinMode(PowerLed, OUTPUT);
  pinMode(Trigger, OUTPUT);
  pinMode(Echo, INPUT);
}

void loop() {
  const unsigned long now = millis();
  const bool reading = digitalRead(PowerButton);
  if (reading != rawButton) {
    rawButton = reading;
    buttonChanged = now;
  }
  if (rawButton != stableButton && now - buttonChanged >= 30) {
    stableButton = rawButton;
    if (stableButton == LOW) {
      powered = !powered;
      digitalWrite(PowerLed, powered ? LOW : HIGH);
      open = !powered;
      door.write(open ? OpenAngle : ClosedAngle);
      if (!door.attached()) door.attach(ServoPin);
      doorMoved = now;
      gestureReady = powered;
      nearCount = farCount = 0;
    }
  }

  if (!powered || now - doorMoved < 1000 || now - lastPing < 80) return;
  lastPing = now;
  digitalWrite(Trigger, LOW);
  delayMicroseconds(2);
  digitalWrite(Trigger, HIGH);
  delayMicroseconds(10);
  digitalWrite(Trigger, LOW);
  const unsigned long echo = pulseIn(Echo, HIGH, 4000);
  const bool near = echo >= 115 && echo <= 870;
  if (!gestureReady) {
    farCount = near ? 0 : farCount + 1;
    if (farCount >= 3) gestureReady = true;
    return;
  }

  nearCount = near ? nearCount + 1 : 0;
  if (nearCount < 2) return;
  open = !open;
  door.write(open ? OpenAngle : ClosedAngle);
  doorMoved = now;
  gestureReady = false;
  nearCount = farCount = 0;
}
