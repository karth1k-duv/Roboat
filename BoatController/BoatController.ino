#include <Arduino.h>
#include <Servo.h>
#include <stdlib.h>
#include <string.h>

// Arduino Uno R3 with two Cytron MD30C drivers in external PWM/DIR mode.
// Left driver: PWM D5, DIR D7. Right driver: PWM D6, DIR D8.
// Connect Uno GND to both driver signal GND pins. PWM LOW applies braking.
// Water test 2026-12-03: forward and reverse were swapped on both Minn Kotas.
constexpr bool LEFT_INVERTED = true;
constexpr bool RIGHT_INVERTED = true;
constexpr uint32_t SERIAL_WATCHDOG_MS = 300;
constexpr uint32_t REVERSAL_PAUSE_MS = 350;
constexpr uint32_t RAMP_INTERVAL_MS = 10;
constexpr int PWM_STEP = 6;
// Each channel accepts -255 to 255 independently, including full PWM on both.
// Current remains unmeasured.

constexpr uint8_t SERVO_SIGNAL_PIN = 9;
constexpr int SERVO_POSITION_A_US = 1400;
constexpr int SERVO_POSITION_B_US = 1700;
constexpr char SERVO_REST_POSITION = 'B';
static_assert(SERVO_POSITION_A_US >= MIN_PULSE_WIDTH && SERVO_POSITION_A_US <= MAX_PULSE_WIDTH &&
              SERVO_POSITION_B_US >= MIN_PULSE_WIDTH && SERVO_POSITION_B_US <= MAX_PULSE_WIDTH,
              "Servo position must be within the Arduino Servo library's default pulse range.");

// Two ApisQueen U92 bidirectional ESCs, commanded by U1 frames while armed.
// Signal: U92-1 on D10 (left), U92-2 on D11 (right), Servo-library pulses.
// 1500 us is neutral (ESC stopped and arming); forward and reverse are +/- span.
// Neutral is sent from power-up, whenever disarmed, and on the 300 ms B1 watchdog.
constexpr uint8_t U92_LEFT_PIN = 10;
constexpr uint8_t U92_RIGHT_PIN = 11;
constexpr int U92_NEUTRAL_US = 1500;
constexpr int U92_SPAN_US = 400;  // 1100-1900 us at full command.
constexpr bool U92_LEFT_INVERTED = false;
constexpr bool U92_RIGHT_INVERTED = false;
static_assert(U92_NEUTRAL_US - U92_SPAN_US >= MIN_PULSE_WIDTH && U92_NEUTRAL_US + U92_SPAN_US <= MAX_PULSE_WIDTH,
              "U92 pulses must be within the Arduino Servo library's default pulse range.");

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

Servo positionServo;
char servoPosition = SERVO_REST_POSITION;
bool servoArmed = false;
uint32_t lastServoCommand = 0;

Servo u92Left;
Servo u92Right;
int u92LeftTarget = 0;
int u92RightTarget = 0;
int u92LeftValue = 0;
int u92RightValue = 0;

void writeU92(Servo &esc, int signedDuty, bool inverted) {
  long offset = long(signedDuty) * U92_SPAN_US / 255;
  esc.writeMicroseconds(U92_NEUTRAL_US + int(inverted ? -offset : offset));
}

void updateU92() {
  writeU92(u92Left, u92LeftValue, U92_LEFT_INVERTED);
  writeU92(u92Right, u92RightValue, U92_RIGHT_INVERTED);
}

void stopU92() {
  u92LeftTarget = u92RightTarget = 0;
  u92LeftValue = u92RightValue = 0;
  updateU92();
}

// Slew toward the target; a zero target returns to neutral at once.
int rampU92Value(int value, int target) {
  return target == 0 ? 0 : constrain(target, value - PWM_STEP, value + PWM_STEP);
}

void setServoPosition(char position) {
  servoPosition = position;
  positionServo.writeMicroseconds(position == 'A' ? SERVO_POSITION_A_US : SERVO_POSITION_B_US);
}

void stopServo() {
  servoArmed = false;
  if (servoPosition != SERVO_REST_POSITION) {
    setServoPosition(SERVO_REST_POSITION);
  }
}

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
  stopU92();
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

bool handleServoFrame(uint32_t now) {
  long id;
  char *cursor = frame + 3;
  if (!readField(cursor, id, ' ') || id < 1 || id > 999999 || strlen(cursor) != 1) {
    return false;
  }
  char command = *cursor;
  switch (command) {
    case 'X':
      stopServo();
      break;
    case 'H':
      break;
    case 'R':
      if (servoArmed) {
        return false;
      }
      servoArmed = true;
      break;
    case 'A':
    case 'B':
      if (!servoArmed) {
        return false;
      }
      servoArmed = false;
      setServoPosition(command);
      break;
    default:
      return false;
  }
  lastServoCommand = now;
  Serial.print(F("OKS "));
  Serial.print(id);
  Serial.print(' ');
  Serial.print(servoPosition);
  Serial.print(' ');
  Serial.println(servoArmed ? 1 : 0);
  return true;
}

bool handleU92Frame() {
  long id, leftTarget, rightTarget;
  char *cursor = frame + 3;
  if (!readField(cursor, id, ' ') || id < 1 || id > 999999 ||
      !readField(cursor, leftTarget, ' ') || leftTarget < -255 || leftTarget > 255 ||
      !readField(cursor, rightTarget, '\0') || rightTarget < -255 || rightTarget > 255 ||
      (!armed && (leftTarget != 0 || rightTarget != 0))) {
    return false;
  }
  if (armed) {
    u92LeftTarget = int(leftTarget);
    u92RightTarget = int(rightTarget);
    if (u92LeftTarget == 0 || u92RightTarget == 0) {
      u92LeftValue = rampU92Value(u92LeftValue, u92LeftTarget);
      u92RightValue = rampU92Value(u92RightValue, u92RightTarget);
      updateU92();
    }
  }
  Serial.print(F("OKU "));
  Serial.print(id);
  Serial.print(' ');
  Serial.print(u92LeftValue);
  Serial.print(' ');
  Serial.println(u92RightValue);
  return true;
}

void handleFrame(uint32_t now) {
  if (strncmp(frame, "U1 ", 3) == 0) {
    if (!handleU92Frame()) {
      disarm(now);
      stopServo();
    }
    return;
  }
  if (strncmp(frame, "S1 ", 3) == 0) {
    if (!handleServoFrame(now)) {
      stopServo();
    }
    return;
  }
  long id, mode, leftTarget, rightTarget;
  char *cursor = frame + 3;
  if (strncmp(frame, "B1 ", 3) != 0 ||
      !readField(cursor, id, ' ') || id < 1 || id > 999999 ||
      !readField(cursor, mode, ' ') || mode < 0 || mode > 2 ||
      !readField(cursor, leftTarget, ' ') || leftTarget < -255 || leftTarget > 255 ||
      !readField(cursor, rightTarget, '\0') || rightTarget < -255 || rightTarget > 255 ||
      (mode != 2 && (leftTarget != 0 || rightTarget != 0))) {
    disarm(now);
    stopServo();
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
  Serial.print(right.direction * right.duty);
  Serial.println(F(" S1 U1"));
}

void setup() {
  uint32_t now = millis();
  beginMotor(left, now);
  beginMotor(right, now);
  setServoPosition(SERVO_REST_POSITION);
  positionServo.attach(SERVO_SIGNAL_PIN);
  // Write neutral before attach so the first pulse each ESC sees is neutral.
  u92Left.writeMicroseconds(U92_NEUTRAL_US);
  u92Right.writeMicroseconds(U92_NEUTRAL_US);
  u92Left.attach(U92_LEFT_PIN);
  u92Right.attach(U92_RIGHT_PIN);
  Serial.begin(115200);
}

void loop() {
  uint32_t now = millis();
  if (armed && now - lastCommand >= SERIAL_WATCHDOG_MS) {
    disarm(now);
  }
  if ((servoArmed || servoPosition != SERVO_REST_POSITION) && now - lastServoCommand >= SERIAL_WATCHDOG_MS) {
    stopServo();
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
        stopServo();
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
    u92LeftValue = rampU92Value(u92LeftValue, u92LeftTarget);
    u92RightValue = rampU92Value(u92RightValue, u92RightTarget);
    updateU92();
  }
}
