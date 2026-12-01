#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

// Arduino Uno R3 with two Cytron MD30C drivers in external PWM/DIR mode.
// Left driver: PWM D5, DIR D7. Right driver: PWM D6, DIR D8.
// Connect Uno GND to both driver signal GND pins. PWM LOW applies braking.
constexpr bool LEFT_INVERTED = false;
constexpr bool RIGHT_INVERTED = false;
constexpr uint32_t SERIAL_WATCHDOG_MS = 300;
constexpr uint32_t REVERSAL_PAUSE_MS = 350;
constexpr uint32_t RAMP_INTERVAL_MS = 10;
constexpr int PWM_STEP = 6;
// Each channel accepts -255 to 255 independently, including full PWM on both.
// Current remains unmeasured.

struct Motor {
  uint8_t pwmPin;
  uint8_t dirPin;
  bool inverted;
  int direction;
  int duty;
  int target;
  uint32_t zeroSince;
};

Motor left = {5, 7, LEFT_INVERTED, 1, 0, 0, 0};
Motor right = {6, 8, RIGHT_INVERTED, 1, 0, 0, 0};
bool armed = false;
uint32_t lastCommand = 0;
uint32_t lastRamp = 0;
char frame[40];
uint8_t used = 0;
bool discard = false;

void writeDirection(const Motor &motor) {
  digitalWrite(motor.dirPin, ((motor.direction > 0) != motor.inverted) ? HIGH : LOW);
}

void beginMotor(Motor &motor, uint32_t now) {
  digitalWrite(motor.pwmPin, LOW);
  pinMode(motor.pwmPin, OUTPUT);
  writeDirection(motor);
  pinMode(motor.dirPin, OUTPUT);
  motor.zeroSince = now;
}

void writeDuty(Motor &motor, int duty, uint32_t now) {
  if (duty == motor.duty) {
    return;
  }
  motor.duty = duty;
  if (duty == 0) {
    digitalWrite(motor.pwmPin, LOW);
    motor.zeroSince = now;
  } else {
    analogWrite(motor.pwmPin, duty);
  }
}

void disarm(uint32_t now) {
  armed = false;
  left.target = 0;
  right.target = 0;
  writeDuty(left, 0, now);
  writeDuty(right, 0, now);
}

void rampMotor(Motor &motor, uint32_t now) {
  if (motor.target == 0) {
    writeDuty(motor, 0, now);
    return;
  }
  int requestedDirection = motor.target > 0 ? 1 : -1;
  if (requestedDirection != motor.direction) {
    if (motor.duty > 0) {
      writeDuty(motor, max(0, motor.duty - PWM_STEP), now);
      return;
    }
    if (now - motor.zeroSince < REVERSAL_PAUSE_MS) {
      return;
    }
    motor.direction = requestedDirection;
    writeDirection(motor);
  }
  int requestedDuty = abs(motor.target);
  writeDuty(motor, constrain(requestedDuty, motor.duty - PWM_STEP, motor.duty + PWM_STEP), now);
}

bool readField(char *&cursor, long &value, char separator) {
  char first = *cursor;
  if (first != '-' && (first < '0' || first > '9')) {
    return false;
  }
  char *end;
  value = strtol(cursor, &end, 10);
  if (end == cursor || *end != separator) {
    return false;
  }
  cursor = end + (separator != '\0');
  return true;
}

void handleFrame(uint32_t now) {
  long id, mode, leftTarget, rightTarget;
  char *cursor = frame + 3;
  if (strncmp(frame, "B1 ", 3) != 0 ||
      !readField(cursor, id, ' ') || id < 1 || id > 999999 ||
      !readField(cursor, mode, ' ') || mode < 0 || mode > 2 ||
      !readField(cursor, leftTarget, ' ') || leftTarget < -255 || leftTarget > 255 ||
      !readField(cursor, rightTarget, '\0') || rightTarget < -255 || rightTarget > 255 ||
      (mode != 2 && (leftTarget != 0 || rightTarget != 0))) {
    disarm(now);
    return;
  }

  if (mode == 1 && !armed) {
    armed = true;
    lastCommand = now;
  } else if (mode == 2 && armed) {
    lastCommand = now;
    left.target = int(leftTarget);
    right.target = int(rightTarget);
    if (left.target == 0) {
      writeDuty(left, 0, now);
    }
    if (right.target == 0) {
      writeDuty(right, 0, now);
    }
  } else {
    disarm(now);
  }

  Serial.print(F("OK1 "));
  Serial.print(id);
  Serial.print(' ');
  Serial.print(armed ? 1 : 0);
  Serial.print(' ');
  Serial.print(left.direction * left.duty);
  Serial.print(' ');
  Serial.println(right.direction * right.duty);
}

void setup() {
  uint32_t now = millis();
  beginMotor(left, now);
  beginMotor(right, now);
  Serial.begin(115200);
}

void loop() {
  uint32_t now = millis();
  if (armed && now - lastCommand >= SERIAL_WATCHDOG_MS) {
    disarm(now);
  }
  for (uint8_t count = 0; count < 64 && Serial.available(); ++count) {
    int byteRead = Serial.read();
    if (byteRead == '\n') {
      if (!discard) {
        frame[used] = '\0';
        handleFrame(now);
      }
      used = 0;
      discard = false;
    } else if (!discard) {
      if (byteRead < 32 || byteRead > 126 || used >= sizeof(frame) - 1) {
        disarm(now);
        discard = true;
      } else {
        frame[used++] = char(byteRead);
      }
    }
  }
  if (armed && now - lastRamp >= RAMP_INTERVAL_MS) {
    lastRamp = now;
    rampMotor(left, now);
    rampMotor(right, now);
  }
}
