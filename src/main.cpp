#include <Servo.h>
#include <DHT.h>
#include <Adafruit_NeoPixel.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

const byte POWER = 4, START = 12, RELAY = A0, POT = A2, LIGHT = A1, LED = A3;
const byte PWM = 5, IN1 = 6, DOOR_LED = 7, STBY = 8, TRIG = 9, ECHO = 10;
const byte SERVO = 3, BUZZER = 13, RING = 11, DHT_PIN = 2;
const byte PIXELS = 16;             // LEDs used for progress.
const byte RING_FRAME_PIXELS = 48;  // Clear extra LEDs beyond the progress display.
const byte OPEN_ANGLE = 0, CLOSED_ANGLE = 90;
const int LIGHT_CLOSED_MAX = 300;   // Calibrate A1 with the door open/closed.
const float TARGET_RH = 60.0, MAX_DONE_TEMP = 35.0;
const unsigned long MIN_FAN_MS = 10000UL, HOLD_MS = 6000UL;
const unsigned long MAX_DRY_MS = 30UL * 60 * 1000;
const unsigned long SAMPLE_MS = 2100, DOOR_MS = 1100, RELAY_MS = 100;
const int MIN_PWM = 90;             // Adjust after motor starting test.

enum State { OFF, READY, OPENING, OPEN, CLOSING, RELAY_WAIT, DRYING, DONE, FAULT, ABORT };
const char *const names[] = {
  "OFF", "READY", "OPENING", "OPEN", "CLOSING", "RELAY_WAIT", "DRYING", "DONE", "FAULT", "ABORT"
};
struct Button {
  byte pin;
  bool raw, stable;
  unsigned long changed;
  void begin() {
    pinMode(pin, INPUT_PULLUP);
    raw = stable = digitalRead(pin);
    changed = millis();
  }
  bool pressed(unsigned long now) {
    bool value = digitalRead(pin);
    if (value != raw) {
      raw = value;
      changed = now;
    }
    if (stable == raw || now - changed < 30) return false;
    stable = raw;
    return stable == LOW;
  }
};

Button powerButton{POWER, HIGH, HIGH, 0}, startButton{START, HIGH, HIGH, 0};
Servo door;
DHT dht(DHT_PIN, DHT22);
Adafruit_NeoPixel ring(RING_FRAME_PIXELS, RING, NEO_GRB + NEO_KHZ800);
LiquidCrystal_I2C lcd(0x27, 16, 2);

State state = OFF;
unsigned long entered, lastRead, lastGood, lastPing, lastOutput, dryStarted, belowSince;
unsigned long fanTime, lastTick, finishedTime;
float temp = NAN, humidity = NAN, initialHumidity = NAN;
int motorPwm = 0;
int progress = 0;
byte nearCount = 0, farCount = 0;
bool gestureReady = true, closedAfterGesture = false;
bool sampled = false, sampleValid = false, holding = false, lcdActive = false;
const char *fault = "-";

void enter(State next, unsigned long now) {
  state = next;
  entered = now;
  nearCount = 0;
}

void stopFan() {
  motorPwm = 0;
  analogWrite(PWM, 0);
  digitalWrite(STBY, LOW);
  digitalWrite(RELAY, LOW);          // SZH-EK093 jumper H.
}

void moveDoor(byte angle) {
  door.write(angle);
  digitalWrite(DOOR_LED, angle == OPEN_ANGLE ? LOW : HIGH);
}

void fail(const char *reason, unsigned long now) {
  stopFan();
  holding = false;
  fault = reason;
  moveDoor(OPEN_ANGLE);
  enter(FAULT, now);
}

bool fresh(unsigned long now) {
  return sampled && now - lastGood < 7000UL;
}

bool handNear() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long echo = pulseIn(ECHO, HIGH, 4000);
  return echo >= 115 && echo <= 870;  // About 2 to 15 cm.
}

bool handGesture(unsigned long now) {
  if (now - lastPing < 90) return false;
  lastPing = now;
  bool near = handNear();
  if (!gestureReady) {
    farCount = near ? 0 : farCount + 1;
    if (farCount >= 3) gestureReady = true;
    return false;
  }
  nearCount = near ? nearCount + 1 : 0;
  if (nearCount < 2) return false;
  gestureReady = false;
  farCount = 0;
  return true;
}

const unsigned long DONE_SOUND_MS = 960, ABORT_SOUND_MS = 480;

void updateCycle(unsigned long now, bool startPressed) {
  switch (state) {
    case READY:
      if (!closedAfterGesture && now - entered < DOOR_MS) break;
      if (handGesture(now)) {
        closedAfterGesture = false;
        moveDoor(OPEN_ANGLE);
        enter(OPENING, now);
      } else if (startPressed && closedAfterGesture) {
        if (analogRead(LIGHT) > LIGHT_CLOSED_MAX) {
          fail("DOOR", now);
        } else if (!fresh(now) || !sampleValid) {
          fail("DHT", now);
        } else {
          progress = 0;
          fault = "-";
          digitalWrite(RELAY, HIGH);
          enter(RELAY_WAIT, now);
        }
      }
      break;
    case OPENING:
      if (now - entered >= DOOR_MS) enter(OPEN, now);
      break;
    case OPEN:
      if (handGesture(now)) {
        // Confirm the open-door light signal before accepting a dark reading.
        if (analogRead(LIGHT) <= LIGHT_CLOSED_MAX) {
          fail("DOOR", now);
          break;
        }
        moveDoor(CLOSED_ANGLE);
        enter(CLOSING, now);
      }
      break;
    case CLOSING:
      if (now - entered >= DOOR_MS) {
        if (analogRead(LIGHT) > LIGHT_CLOSED_MAX) {
          fail("DOOR", now);
          break;
        }
        closedAfterGesture = true;
        enter(READY, now);
      }
      break;
    case RELAY_WAIT:
      if (analogRead(LIGHT) > LIGHT_CLOSED_MAX) {
        fail("DOOR", now);
        break;
      }
      if (now - entered >= RELAY_MS) {
        initialHumidity = humidity;
        dryStarted = lastTick = now;
        fanTime = finishedTime = 0;
        holding = false;
        digitalWrite(IN1, HIGH);
        // TB6612 AIN2 is tied to GND for one-way fan operation.
        digitalWrite(STBY, HIGH);
        enter(DRYING, now);
      }
      break;
    case DRYING: {
      if (motorPwm > 0) fanTime += now - lastTick;
      lastTick = now;
      if (!fresh(now)) { fail("DHT", now); break; }
      if (now - dryStarted >= MAX_DRY_MS) { fail("TIMEOUT", now); break; }
      if (analogRead(LIGHT) > LIGHT_CLOSED_MAX) {
        fail("DOOR", now);
        break;
      }

      int setting = analogRead(POT);
      motorPwm = setting < 30 ? 0 : map(setting, 30, 1023, MIN_PWM, 255);
      analogWrite(PWM, motorPwm);
      float span = initialHumidity - TARGET_RH;
      progress = span > 0.1f
          ? constrain((int)((initialHumidity - humidity) * 100.0f / span), 0, 99)
          : 0;

      bool atTarget = sampleValid && fanTime >= MIN_FAN_MS && motorPwm > 0 &&
                      humidity <= TARGET_RH && temp <= MAX_DONE_TEMP;
      if (!atTarget) holding = false;
      if (atTarget && !holding) {
        belowSince = now;
        holding = true;
      }
      if (holding && now - belowSince >= HOLD_MS) {
        stopFan();
        finishedTime = now - dryStarted;
        holding = false;
        progress = 100;
        enter(DONE, now);
        break;
      }
      if (holding && initialHumidity <= TARGET_RH) {
        progress = (now - belowSince) * 100 / HOLD_MS;
      }
      break;
    }
    case DONE:
      if (now - entered >= DONE_SOUND_MS) {
        moveDoor(OPEN_ANGLE);
        if (now - entered >= DONE_SOUND_MS + DOOR_MS && handGesture(now)) {
          if (analogRead(LIGHT) <= LIGHT_CLOSED_MAX) {
            fail("DOOR", now);
            break;
          }
          moveDoor(CLOSED_ANGLE);
          enter(CLOSING, now);
        }
      }
      break;
    case ABORT:
      if (now - entered >= ABORT_SOUND_MS) {
        noTone(BUZZER);
        moveDoor(OPEN_ANGLE);
        enter(OFF, now);
      }
      break;
    case FAULT:
      if (startPressed && now - entered >= DOOR_MS) enter(OPEN, now);
      break;
    case OFF:
      break;
  }
}

void lcdLine(byte row, const char *message) {
  lcd.setCursor(0, row);
  byte length = strlen(message);
  for (byte i = 0; i < 16; ++i) lcd.write(i < length ? message[i] : ' ');
}

void updateDisplay(unsigned long now) {
  bool valid = fresh(now);
  unsigned long elapsed = state == DRYING ? now - dryStarted : finishedTime;
  if (lcdActive) {
    char row[24];
    if (state == FAULT) snprintf(row, sizeof(row), "ERR %s", fault);
    else if (state == DRYING && holding) {
      unsigned long left = (HOLD_MS - min(HOLD_MS, now - belowSince) + 999) / 1000;
      snprintf(row, sizeof(row), "CHECK %lus %d%%", left, progress);
    } else if (state == DRYING) {
      snprintf(row, sizeof(row), "%lus %d%%", elapsed / 1000, progress);
    } else snprintf(row, sizeof(row), "%s", names[state]);
    lcdLine(0, row);
    if (state == READY && closedAfterGesture) lcdLine(0, "PRESS START");
    if (valid) snprintf(row, sizeof(row), "T:%dC RH:%d%%", (int)temp, (int)humidity);
    else snprintf(row, sizeof(row), "T:-- RH:--");
    if (state == OPEN || state == FAULT || (state == READY && closedAfterGesture)) {
      snprintf(row, sizeof(row), "Light %d / %d", analogRead(LIGHT), LIGHT_CLOSED_MAX);
    }
    lcdLine(1, state == OFF ? "" : row);
  }

  byte lit = state == DONE ? PIXELS : (state == DRYING ? (long)progress * PIXELS / 100 : 0);
  static byte lastLit = 255;
  if (lit != lastLit) {
    lastLit = lit;
    ring.clear();
    if (lit > 0) ring.fill(ring.Color(0, 2, 0), 0, lit);
    ring.show();
  }

  Serial.print(F("DRY,")); Serial.print(names[state]); Serial.print(',');
  if (valid) Serial.print(temp, 1);
  Serial.print(',');
  if (valid) Serial.print(humidity, 1);
  Serial.print(','); Serial.print(progress);
  Serial.print(','); Serial.print((int)((long)motorPwm * 100 / 255));
  Serial.print(','); Serial.print(elapsed / 1000);
  Serial.print(','); Serial.println(fault);
}

void updateBuzzer(unsigned long now) {
  static unsigned int previous = 0;
  unsigned long age = now - entered;
  unsigned int frequency = 0;
  if (state == ABORT && age < ABORT_SOUND_MS && age % 240 < 130) {
    frequency = 2100;
  } else if (state == DONE && age < DONE_SOUND_MS) {
    const unsigned int notes[] = {1500, 1900, 2500};
    unsigned long phase = age % 480;
    if (phase < 330) frequency = notes[phase / 110];
  }
  if (frequency == previous) return;
  previous = frequency;
  if (frequency) tone(BUZZER, frequency);
  else noTone(BUZZER);
}

void setup() {
  Serial.begin(115200);
  powerButton.begin();
  startButton.begin();
  const byte outputs[] = {RELAY, PWM, IN1, STBY, TRIG, BUZZER};
  for (byte pin : outputs) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  stopFan();
  digitalWrite(DOOR_LED, HIGH);
  pinMode(DOOR_LED, OUTPUT);
  digitalWrite(LED, HIGH);
  pinMode(LED, OUTPUT);
  pinMode(ECHO, INPUT);
  dht.begin();
  ring.begin();
  ring.clear();
  ring.show();
  Wire.begin();
  Wire.beginTransmission(0x27);
  lcdActive = Wire.endTransmission() == 0;
  if (lcdActive) {
    lcd.init();
    lcd.backlight();
  }
  enter(OFF, millis());
}

void loop() {
  unsigned long now = millis();
  bool powerPressed = powerButton.pressed(now);
  bool startPressed = startButton.pressed(now);
  if (powerPressed && state != ABORT) {
    if (!door.attached()) {
      moveDoor(state == OFF ? CLOSED_ANGLE : OPEN_ANGLE);
      door.attach(SERVO);
    }
    if (state == OFF) {
      digitalWrite(LED, LOW);
      moveDoor(CLOSED_ANGLE);
      gestureReady = true;
      farCount = 0;
      sampled = sampleValid = false;
      enter(READY, now);
    } else {
      bool drying = state == RELAY_WAIT || state == DRYING;
      stopFan();
      digitalWrite(LED, HIGH);
      if (drying) {
        enter(ABORT, now);
      } else {
        moveDoor(state == DONE ? CLOSED_ANGLE : OPEN_ANGLE);
        enter(OFF, now);
      }
    }
    closedAfterGesture = false;
    progress = 0;
    finishedTime = 0;
    fault = "-";
    holding = false;
    startPressed = false;
  }

  if (state != OFF && state != ABORT && now - lastRead >= SAMPLE_MS) {
    lastRead = now;
    float rh = dht.readHumidity();
    float t = dht.readTemperature();
    if (isnan(rh) || isnan(t) || rh < 0 || rh > 100) {
      sampleValid = false;
      holding = false;
    } else {
      sampleValid = true;
      humidity = rh;
      temp = t;
      lastGood = now;
      sampled = true;
    }
  }
  updateCycle(now, startPressed);
  updateBuzzer(now);
  if (now - lastOutput >= 250) {
    lastOutput = now;
    updateDisplay(now);
  }
}
