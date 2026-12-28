#include <Arduino.h>
#include <stdint.h>
#include <stdio.h>

/* ================= 1. Pin Definitions ================= */
// Left wheel (L298N)
const int L_ENA = 3;  // PWM
const int L_IN1 = A1;  // Direction 1
const int L_IN2 = A2;  // Direction 2

// Right wheel (L298N)
const int R_ENB = 11;   // PWM
const int R_IN3 = 12;  // Direction 1
const int R_IN4 = 13;  // Direction 2

// Line tracking sensor (LM393 digital output)
const int SENSOR_L = A3;
const int SENSOR_R = 1;  // D1 is TX pin: do not use Serial; disconnect this wire before uploading

// Encoder pulse pin (External Interrupt 0 -> Pin 2)
const int ENCODER_PIN = 2;

/* ================= 2. Task Parameters and Tuning Configuration (Sensor spacing ~4 cm, black line width ~2 cm) ================= */
// 200 cm stop task
const unsigned long PAUSE_AT_TENTHS_CM = 2000;  // Unit: 0.1 cm, i.e. 200.0 cm
const unsigned long PAUSE_MS           = 3000;  // Pause for 3 seconds
// After travelling this distance, dual black lines count as the finish mark (Unit: 0.1 cm, 5000 = 500.0 cm)
// Set to a value smaller than the LCD reading at finish and larger than the reading at the last right-angle bend
const unsigned long FINISH_MIN_TENTHS_CM = 5000;  // 500.0 cm
const bool COUNT_PAUSE_IN_TIME         = true;  // false = displayed time excludes the 3-second pause

// Straight and curved half-loop base speed (moderate and stable, leaving enough reaction time)
const int SPEED_FWD_L   = 105;
const int SPEED_FWD_R   = 105;

// Turning speed when sensor detects black line (suitable for obtuse angles and curved half-loop tracking)
const int SPEED_TURN_L  = -65;  // Inner wheel adjustment for left turn
const int SPEED_TURN_R  = 180;  // Outer wheel for left turn
const int SPEED_TURN_L2 = 180;  // Outer wheel for right turn
const int SPEED_TURN_R2 = -65;  // Inner wheel adjustment for right turn

// Obtuse angle / short hold after losing line normally
const int OBTUSE_INNER           = -45;
const int OBTUSE_OUTER           = 175;
const unsigned long OBTUSE_HOLD_MS = 220;

// Right-angle turn parameters (all right-angle bends on this track are right turns)
const int CORNER_90_INNER            = -115; // Right wheel reverses during right turn to increase turning effect
const int CORNER_90_OUTER            = 215;  // Left wheel drives during right turn
const unsigned long CORNER_90_HOLD_MS = 620; // Hold duration for 90-degree right turn (ms)
const unsigned long CORNER_MAX_HOLD_MS = 950; // Maximum protection duration (ms), prevents overshoot due to free rotation

// Motor direction inversion switch (default true according to your 4WD test experience)
const bool INVERT_LEFT_MOTOR  = true;
const bool INVERT_RIGHT_MOTOR = true;

// Independent black line polarity setting for left and right sensors
const bool LEFT_BLACK_IS_LOW  = false;
const bool RIGHT_BLACK_IS_LOW = false;

// Debounce and finish confirmation time (ms)
const unsigned long FINISH_CONFIRM_MS = 60;   // Confirm finish / double black line when both sensors detect black continuously for 60 ms
const unsigned long LCD_REFRESH_MS    = 120;  // LCD refresh interval
const unsigned long START_DELAY_MS    = 600;  // Power-on stabilization delay

// Distance measurement calibration: distance per pulse, unit 0.01 mm (472 = 4.72 mm)
// Calibration formula: new value = actual distance(cm) × 1000 ÷ pulse count P shown on LCD
const unsigned long CENTI_MM_PER_PULSE = 472;

// Encoder debounce: pulses shorter than this interval are treated as noise and ignored
const unsigned long ENCODER_DEBOUNCE_US = 2000;

/* ================= 3. State and Global Variables ================= */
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

// Flag for detecting right-angle corner (white -> black -> white on right sensor, all corners are right turns)
bool rightSawBlackWhileLeftWhite = false;

bool pauseDone = false;                  // Whether the 200 cm pause has been executed
bool finished = false;
unsigned long bothBlackStart = 0;
unsigned long lastLcdUpdate = 0;
unsigned long runStartMs = 0;            // Time stamp when the car starts moving (ms)
unsigned long finalDistanceTenthsCm = 0; // Final stopping distance, unit: 0.1 cm
unsigned long finalElapsedTenthsSec = 0; // Final elapsed time, unit: 0.1 s

volatile unsigned long pulseCount = 0;

volatile unsigned long lastPulseUs = 0;

void onEncoderPulse() {
  unsigned long t = micros();
  // Count only if pin is high and enough time has passed since the last valid pulse
  if (digitalRead(ENCODER_PIN) == HIGH && t - lastPulseUs >= ENCODER_DEBOUNCE_US) {
    pulseCount++;
    lastPulseUs = t;
  }
}

/* ================= 4. Low-level Motor Driver (support forward, reverse, stop) ================= */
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

/* ================= 5. Sensor Reading, Distance and Timing Calculation ================= */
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
  // 1 × 0.01 mm = 0.001 cm, so 0.1 cm = 100 × (0.01 mm)
  return (unsigned long)(((uint64_t)p * CENTI_MM_PER_PULSE + 50ULL) / 100ULL);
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
  digitalWrite(8, isData); // RS: 0=command, 1=data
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
  lcdWriteByte(0x01, LOW); // Clear display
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

// Pause / finish screen: first line status + time, second line distance
void showResult(const char *label, unsigned long distTenths, unsigned long timeTenths) {
  char row0[17];
  char row1[17];
  snprintf(row0, sizeof(row0), "%-5s T:%lu.%lus",
           label, timeTenths / 10, timeTenths % 10);
  noInterrupts();
  unsigned long p = pulseCount;
  interrupts();
  snprintf(row1, sizeof(row1), "D:%lucm P:%lu", distTenths / 10, p);
  lcdPrintRow(0, row0);
  lcdPrintRow(1, row1);
}

void updateLCD(bool leftBlack, bool rightBlack, unsigned long now) {
  if (finished) {
    showResult("STOP", finalDistanceTenthsCm, finalElapsedTenthsSec);
    return;
  }

  char row0[17];
  char row1[17];

  const char *stateLabel = "FWD";
  if (holdMode == HOLD_CORNER_90) stateLabel = "90R";
  else if (carState == STATE_LEFT)  stateLabel = "LEFT";
  else if (carState == STATE_RIGHT) stateLabel = "RIGHT";

  unsigned long distTenths = getCurrentDistanceTenthsCm();
  unsigned long timeTenths = getCurrentElapsedTenthsSec(now);

  snprintf(row0, sizeof(row0), "ST:%-5s L:%c R:%c",
           stateLabel,
           leftBlack ? 'B' : 'W',
           rightBlack ? 'B' : 'W');
  snprintf(row1, sizeof(row1), "%lu.%lucm %lu.%lus",
           distTenths / 10, distTenths % 10,
           timeTenths / 10, timeTenths % 10);

  lcdPrintRow(0, row0);
  lcdPrintRow(1, row1);
}

/* ================= 7. Pause for 3 seconds at 200 cm ================= */
void pauseAtTarget() {
  unsigned long pauseStart = millis();
  stopCar();
  showResult("PAUSE", getCurrentDistanceTenthsCm(),
             getCurrentElapsedTenthsSec(pauseStart));

  delay(PAUSE_MS);

  // Compensate pause time so unfinished turns can continue after pause
  unsigned long paused = millis() - pauseStart;
  holdStartMs += paused;
  holdUntil += paused;
  if (!COUNT_PAUSE_IN_TIME) runStartMs += paused;
  bothBlackStart = 0;
}

/* ================= 8. Setup and Main Loop ================= */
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
  noInterrupts();
  pulseCount = 0;  // Clear pulse count before starting
  interrupts();
  runStartMs = millis();
  carState = STATE_FWD;
  moveForward();
}

void loop() {
  // Reach 200 cm: pause for 3 seconds (execute once only), then resume line tracking
  if (!finished && !pauseDone &&
      getCurrentDistanceTenthsCm() >= PAUSE_AT_TENTHS_CM) {
    pauseDone = true;
    pauseAtTarget();
  }

  unsigned long now = millis();
  bool leftBlack  = isBlackSensor(SENSOR_L);
  bool rightBlack = isBlackSensor(SENSOR_R);

  if (!finished) {
    if (leftBlack && rightBlack &&
        (!pauseDone || getCurrentDistanceTenthsCm() < FINISH_MIN_TENTHS_CM)) {
      // Not yet in finish zone: dual black treated as right-angle bend, turn right (all bends on this track are right turns)
      bothBlackStart = 0;
      holdMode = HOLD_NONE;
      rightSawBlackWhileLeftWhite = true;
      pendingTurnDir = STATE_RIGHT;
      carState = STATE_RIGHT;
      steerRight();
    }
    else if (leftBlack && rightBlack) {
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

      if (holdMode == HOLD_CORNER_90 &&
          (now - holdStartMs) >= (CORNER_90_HOLD_MS / 2) &&
          (leftBlack || rightBlack)) {
        holdMode = HOLD_NONE;
      }

      if (leftBlack && !rightBlack) {
        holdMode = HOLD_NONE;
        rightSawBlackWhileLeftWhite = false;
        pendingTurnDir = STATE_LEFT;
        carState = STATE_LEFT;
        steerLeft();
      }
      else if (rightBlack && !leftBlack) {
        holdMode = HOLD_NONE;
        rightSawBlackWhileLeftWhite = true;
        pendingTurnDir = STATE_RIGHT;
        carState = STATE_RIGHT;
        steerRight();
      }
      else {
        if (rightSawBlackWhileLeftWhite) {
          rightSawBlackWhileLeftWhite = false;
          pendingTurnDir = STATE_RIGHT;
          holdMode = HOLD_CORNER_90;
          holdStartMs = now;
          holdUntil = now + CORNER_90_HOLD_MS;
        }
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
