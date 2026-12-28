#include <Arduino.h>
#include <stdint.h>
#include <stdio.h>

/* ================= 1. Pin Definitions (Match Existing Hardware Wiring) ================= */
// Left wheel (L298N)
const int L_ENA = 11;  // PWM
const int L_IN1 = 12;  // Direction 1
const int L_IN2 = 13;  // Direction 2

// Right wheel (L298N)
const int R_ENB = 3;   // PWM
const int R_IN3 = A1;  // Direction 1
const int R_IN4 = A2;  // Direction 2

// Line-tracking sensors (LM393 digital output, connected to A3 / A4)
const int SENSOR_L = A3;
const int SENSOR_R = A4;

// Encoder pulse pin (external interrupt 0 -> Pin 2)
const int ENCODER_PIN = 2;

/* ================= 2. Task Parameters & Tuning Config (Sensor spacing ~4cm, black line width ~2cm) ================= */
// Base speed for straight running and arc half-circle (moderate & stable, enough reaction time)
const int SPEED_FWD_L   = 105;
const int SPEED_FWD_R   = 105;

// Turning speed when sensor detects black line (works for obtuse corners and arc tracking)
const int SPEED_TURN_L  = -65;  // Inner wheel adjustment for left turn
const int SPEED_TURN_R  = 180;  // Outer wheel for left turn
const int SPEED_TURN_L2 = 180;  // Outer wheel for right turn
const int SPEED_TURN_R2 = -65;  // Inner wheel adjustment for right turn

// Obtuse corner / short hold after leaving black line normally
const int OBTUSE_INNER           = -45;
const int OBTUSE_OUTER           = 175;
const unsigned long OBTUSE_HOLD_MS = 220;

// Right-angle turn parameters (all right-angle corners on this track are right turns)
// If right angle is insufficient: increase CORNER_90_HOLD_MS (e.g. 680~750) or make CORNER_90_INNER more negative (e.g. -130)
// If overshooting right angle: decrease CORNER_90_HOLD_MS (e.g. 500~560) or reduce inner reverse strength
const int CORNER_90_INNER            = -115; // Right wheel reverse for sharper right turn
const int CORNER_90_OUTER            = 215;  // Left wheel drive for right turn
const unsigned long CORNER_90_HOLD_MS = 620; // Hold duration for 90-degree right turn (ms)
const unsigned long CORNER_MAX_HOLD_MS = 950; // Maximum protection timeout (ms), prevent infinite overspin

// Motor direction inversion switch (default true based on your 4WD test result)
const bool INVERT_LEFT_MOTOR  = true;
const bool INVERT_RIGHT_MOTOR = true;

// Independent black-line logic for left & right sensor
const bool LEFT_BLACK_IS_LOW  = false;
const bool RIGHT_BLACK_IS_LOW = true;

// Debounce & finish confirmation time (ms)
const unsigned long FINISH_CONFIRM_MS = 60;   // Both sensors detect black continuously for 60ms to confirm finish / double line
const unsigned long LCD_REFRESH_MS    = 120;  // LCD refresh interval
const unsigned long START_DELAY_MS    = 600;  // Power-on stabilization delay

// Distance conversion factor (unit: 0.01 mm per pulse, original approx 9.4248 cm/pulse)
const unsigned long CENTI_MM_PER_PULSE = 94248;

/* ================= 3. State & Global Variables ================= */
enum CarState {
  STATE_FWD,
  STATE_LEFT,
  STATE_RIGHT,
  STATE_STOP
};

enum HoldMode {
  HOLD_NONE,
  HOLD_OBTUSE,
  HOLD_CORNER_90
};

CarState carState = STATE_FWD;
CarState pendingTurnDir = STATE_FWD;
HoldMode holdMode = HOLD_NONE;
unsigned long holdStartMs = 0;
unsigned long holdUntil = 0;

// Flag for detecting right-side W -> B -> W right-angle corner (all right angles are right turns)
bool rightSawBlackWhileLeftWhite = false;

bool finished = false;
unsigned long bothBlackStart = 0;
unsigned long lastLcdUpdate = 0;
unsigned long runStartMs = 0;            // Vehicle start timestamp (ms)
unsigned long finalDistanceTenthsCm = 0; // Final distance after stop, unit: 0.1 cm
unsigned long finalElapsedTenthsSec = 0; // Final time after stop, unit: 0.1 s

volatile unsigned long pulseCount = 0;

void onEncoderPulse() {
  pulseCount++;
}

/* ================= 4. Low-level Motor Driver (Support forward, reverse, stop) ================= */
// signedSpeed: >0 forward, <0 backward, 0 stop
static void setSignedMotor(int enPin, int in1Pin, int in2Pin, int signedSpeed, bool invert) {
  if (signedSpeed == 0) {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, LOW);
    analogWrite(enPin, 0);
    return;
  }

  int dir = (signedSpeed > 0) ? 1 : -1;
  int actualDir = invert ? -dir : dir;
  int pwm = constrain(abs(signedSpeed), 0, 255);

  if (actualDir > 0) {
    digitalWrite(in1Pin, HIGH);
    digitalWrite(in2Pin, LOW);
  } else {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, HIGH);
  }
  analogWrite(enPin, pwm);
}

void moveForward() {
  setSignedMotor(L_ENA, L_IN1, L_IN2, SPEED_FWD_L, INVERT_LEFT_MOTOR);
  setSignedMotor(R_ENB, R_IN3, R_IN4, SPEED_FWD_R, INVERT_RIGHT_MOTOR);
}

void steerLeft() {
  setSignedMotor(L_ENA, L_IN1, L_IN2, SPEED_TURN_L, INVERT_LEFT_MOTOR);
  setSignedMotor(R_ENB, R_IN3, R_IN4, SPEED_TURN_R, INVERT_RIGHT_MOTOR);
}

void steerRight() {
  setSignedMotor(L_ENA, L_IN1, L_IN2, SPEED_TURN_L2, INVERT_LEFT_MOTOR);
  setSignedMotor(R_ENB, R_IN3, R_IN4, SPEED_TURN_R2, INVERT_RIGHT_MOTOR);
}

void applyTurnHold(CarState dir, HoldMode mode) {
  int inner = (mode == HOLD_CORNER_90) ? CORNER_90_INNER : OBTUSE_INNER;
  int outer = (mode == HOLD_CORNER_90) ? CORNER_90_OUTER : OBTUSE_OUTER;

  // All right-angle turns are right turns: force STATE_RIGHT
  if (mode == HOLD_CORNER_90) {
    setSignedMotor(L_ENA, L_IN1, L_IN2, outer, INVERT_LEFT_MOTOR);
    setSignedMotor(R_ENB, R_IN3, R_IN4, inner, INVERT_RIGHT_MOTOR);
    return;
  }

  if (dir == STATE_LEFT) {
    setSignedMotor(L_ENA, L_IN1, L_IN2, inner, INVERT_LEFT_MOTOR);
    setSignedMotor(R_ENB, R_IN3, R_IN4, outer, INVERT_RIGHT_MOTOR);
  } else if (dir == STATE_RIGHT) {
    setSignedMotor(L_ENA, L_IN1, L_IN2, outer, INVERT_LEFT_MOTOR);
    setSignedMotor(R_ENB, R_IN3, R_IN4, inner, INVERT_RIGHT_MOTOR);
  }
}

void stopCar() {
  setSignedMotor(L_ENA, L_IN1, L_IN2, 0, INVERT_LEFT_MOTOR);
  setSignedMotor(R_ENB, R_IN3, R_IN4, 0, INVERT_RIGHT_MOTOR);
}

/* ================= 5. Sensor Read, Distance & Time Calculation ================= */
bool isBlackSensor(int pin) {
  int v = digitalRead(pin);
  if (pin == SENSOR_L) {
    return LEFT_BLACK_IS_LOW ? (v == LOW) : (v == HIGH);
  } else {
    return RIGHT_BLACK_IS_LOW ? (v == LOW) : (v == HIGH);
  }
}

unsigned long getCurrentDistanceTenthsCm() {
  unsigned long p;
  noInterrupts();
  p = pulseCount;
  interrupts();
  return (unsigned long)(((uint64_t)p * CENTI_MM_PER_PULSE + 5000) / 10000);
}

unsigned long getCurrentElapsedTenthsSec(unsigned long now) {
  if (now <= runStartMs) return 0;
  return (now - runStartMs + 50) / 100;
}

/* ================= 6. LCD Driver (4-bit mode, pins 4~9, pin 10 as input) ================= */
static void lcdOutLow(int pin) {
  digitalWrite(pin, LOW);
  pinMode(pin, OUTPUT);
}

static void lcdWriteNibble(uint8_t nibble) {
  for (int i = 0; i < 4; i++) {
    digitalWrite(4 + i, (nibble >> i) & 0x01);
  }
  digitalWrite(9, HIGH); // EN
  delayMicroseconds(1);
  digitalWrite(9, LOW);
}

static void lcdWriteByte(uint8_t val, int isData) {
  digitalWrite(8, isData); // RS: 0 = command, 1 = data
  lcdWriteNibble(val >> 4);
  lcdWriteNibble(val & 0x0F);
  delayMicroseconds(60);
}

void lcdInit() {
  for (int pin = 4; pin <= 9; pin++) {
    lcdOutLow(pin);
  }
  pinMode(10, INPUT);

  delay(50);
  lcdWriteNibble(0x03); delayMicroseconds(4500);
  lcdWriteNibble(0x03); delayMicroseconds(4500);
  lcdWriteNibble(0x03); delayMicroseconds(150);
  lcdWriteNibble(0x02); delayMicroseconds(60);

  lcdWriteByte(0x28, LOW); // 4-bit, 2 lines, 5x8 dot matrix
  lcdWriteByte(0x08, LOW); // Display off
  lcdWriteByte(0x01, LOW); // Clear screen
  delayMicroseconds(2000);
  lcdWriteByte(0x06, LOW); // Cursor shift right
  lcdWriteByte(0x0C, LOW); // Display on, no cursor
}

void lcdPrintRow(int row, const char *msg) {
  lcdWriteByte(row == 0 ? 0x80 : 0xC0, LOW);
  for (int i = 0; i < 16; i++) {
    if (*msg != '\0') {
      lcdWriteByte(*msg, HIGH);
      msg++;
    } else {
      lcdWriteByte(' ', HIGH);
    }
  }
}

void updateLCD(bool leftBlack, bool rightBlack, unsigned long now) {
  char row0[17];
  char row1[17];

  const char *stateLabel = "FWD";
  if (holdMode == HOLD_CORNER_90) stateLabel = "90R";
  else if (carState == STATE_LEFT)  stateLabel = "LEFT";
  else if (carState == STATE_RIGHT) stateLabel = "RIGHT";
  else if (carState == STATE_STOP)  stateLabel = "STOP";

  unsigned long distTenths = finished ? finalDistanceTenthsCm : getCurrentDistanceTenthsCm();
  unsigned long timeTenths = finished ? finalElapsedTenthsSec : getCurrentElapsedTenthsSec(now);

  if (finished) {
    snprintf(row0, sizeof(row0), "STOP  T:%lu.%lus",
             timeTenths / 10, timeTenths % 10);
    snprintf(row1, sizeof(row1), "D:%lu.%lucm",
             distTenths / 10, distTenths % 10);
  } else {
    snprintf(row0, sizeof(row0), "ST:%-5s L:%c R:%c",
             stateLabel,
             leftBlack ? 'B' : 'W',
             rightBlack ? 'B' : 'W');
    snprintf(row1, sizeof(row1), "%lu.%lucm %lu.%lus",
             distTenths / 10, distTenths % 10,
             timeTenths / 10, timeTenths % 10);
  }

  lcdPrintRow(0, row0);
  lcdPrintRow(1, row1);
}

/* ================= 7. Setup & Main Loop ================= */
void setup() {
  pinMode(L_ENA, OUTPUT); pinMode(L_IN1, OUTPUT); pinMode(L_IN2, OUTPUT);
  pinMode(R_ENB, OUTPUT); pinMode(R_IN3, OUTPUT); pinMode(R_IN4, OUTPUT);
  stopCar();

  pinMode(SENSOR_L, INPUT);
  pinMode(SENSOR_R, INPUT);
  pinMode(ENCODER_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN), onEncoderPulse, RISING);

  lcdInit();
  lcdPrintRow(0, "ST:READY");
  lcdPrintRow(1, "0.0cm 0.0s");

  delay(START_DELAY_MS);
  runStartMs = millis();
  carState = STATE_FWD;
  moveForward();
}

void loop() {
  unsigned long now = millis();
  bool leftBlack  = isBlackSensor(SENSOR_L);
  bool rightBlack = isBlackSensor(SENSOR_R);

  if (!finished) {
    if (leftBlack && rightBlack) {
      bothBlackStart = (bothBlackStart == 0) ? now : bothBlackStart;
      if (now - bothBlackStart >= FINISH_CONFIRM_MS) {
        finished = true;
        holdMode = HOLD_NONE;
        pendingTurnDir = STATE_FWD;
        rightSawBlackWhileLeftWhite = false;
        carState = STATE_STOP;
        finalDistanceTenthsCm = getCurrentDistanceTenthsCm();
        finalElapsedTenthsSec = getCurrentElapsedTenthsSec(now);
        stopCar();
      }
    } else {
      bothBlackStart = 0;

      // Exit strong hold early if black line is detected halfway through 90-degree turn
      if (holdMode == HOLD_CORNER_90 &&
          (now - holdStartMs) >= (CORNER_90_HOLD_MS / 2) &&
          (leftBlack || rightBlack)) {
        holdMode = HOLD_NONE;
      }

      // Left black, right white: left correction, clear right corner detection flag
      if (leftBlack && !rightBlack) {
        holdMode = HOLD_NONE;
        rightSawBlackWhileLeftWhite = false;
        pendingTurnDir = STATE_LEFT;
        carState = STATE_LEFT;
        steerLeft();
      }
      // Right black, left white: right correction, mark that right sensor saw black
      else if (rightBlack && !leftBlack) {
        holdMode = HOLD_NONE;
        rightSawBlackWhileLeftWhite = true;
        pendingTurnDir = STATE_RIGHT;
        carState = STATE_RIGHT;
        steerRight();
      }
      // Both white (!leftBlack && !rightBlack)
      else {
        // If we previously saw right W -> B -> W while left stayed white: trigger 90-degree right turn
        if (rightSawBlackWhileLeftWhite) {
          rightSawBlackWhileLeftWhite = false;
          pendingTurnDir = STATE_RIGHT;
          holdMode = HOLD_CORNER_90;
          holdStartMs = now;
          holdUntil = now + CORNER_90_HOLD_MS;
        }
        // If a turn was pending and no corner flag matched, start short hold for obtuse / arc transition
        else if (holdMode == HOLD_NONE && pendingTurnDir != STATE_FWD) {
          holdMode = HOLD_OBTUSE;
          holdStartMs = now;
          holdUntil = now + OBTUSE_HOLD_MS;
        }

        bool withinHold = false;
        if (holdMode == HOLD_CORNER_90) {
          withinHold = (now - holdStartMs) < CORNER_MAX_HOLD_MS &&
                       (now < holdUntil || (now - holdStartMs) < (CORNER_90_HOLD_MS + 120));
        } else if (holdMode == HOLD_OBTUSE) {
          withinHold = (now < holdUntil);
        }

        if (withinHold) {
          carState = (holdMode == HOLD_CORNER_90) ? STATE_RIGHT : pendingTurnDir;
          applyTurnHold(pendingTurnDir, holdMode);
        } else {
          holdMode = HOLD_NONE;
          pendingTurnDir = STATE_FWD;
          rightSawBlackWhileLeftWhite = false;
          carState = STATE_FWD;
          moveForward();
        }
      }
    }
  } else {
    carState = STATE_STOP;
    stopCar();
  }

  if (now - lastLcdUpdate >= LCD_REFRESH_MS || finished) {
    lastLcdUpdate = now;
    updateLCD(leftBlack, rightBlack, now);
  }
}
