#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

/* ================= 1. Task and angle parameter configuration (for 25°~30° slope) ================= */
// Flat ground error dead zone: adjust according to static noise, default 2.5°
const float FLAT_DEADBAND_DEG              = 2.5f;        // Angles less than or equal to 2.5° are treated as 0.0°

// Angle smoothing and single-step limiting: suppress motor start/stop vibration spikes without reducing wheel power
const float PITCH_STEP_LIMIT_DEG           = 2.5f;        // Maximum relative angle change per sample (°)
const float PITCH_SMOOTH_ALPHA             = 0.15f;       // Weight for new sample (0.15 keeps 85% old value, 15% new value)

// Slope climbing and peak detection parameters
const float RAMP_CLIMB_MIN_DEG             = 10.0f;       // Enter climbing state after angle reaches and confirms 10.0°
const float RAMP_PEAK_MIN_DEG              = 18.0f;       // For 25~30° slope, must reach at least 18.0° to confirm true climbing
const unsigned long CLIMB_ENTER_CONFIRM_MS = 80;          // Hold time to confirm entering climbing state (80 ms)

// Slope peak detection: combine upper transition angle and drop from peak to avoid early stop and downhill overshoot
const float TOP_TRIGGER_MAX_DEG            = 12.0f;       // Peak transition upper limit (below 12° means leaving the steep slope)
const float TOP_DROP_FROM_PEAK_DEG         = 8.0f;        // Must drop at least 8.0° from the highest climbing angle to prevent false trigger from vibration
const unsigned long TOP_CONFIRM_MS         = 30;          // Hold time to confirm peak condition (30 ms)
const unsigned long TOP_BRAKE_DELAY_MS     = 200;         // Wait 0.2 seconds (200 ms) after peak confirmation before stopping

const unsigned long TOP_STOP_WAIT_MS       = 4000;        // Stay stationary for 4 seconds (4000 ms) after reaching slope peak

// 360° rotation parameters: stop immediately once target yaw angle is reached
const int ROTATE_PWM                       = 220;         // PWM value for in-place rotation (maintain torque)
const float TARGET_YAW_DEG                 = 355.0f;      // Stop rotation when reaching this angle (reserve ~5° for braking inertia)
const unsigned long ROTATE_TIMEOUT_MS      = 6000;        // Safety timeout protection (6000 ms)

// Driving PWM (both wheels set to 210 to maintain driving power)
const int DRIVE_PWM = 210;

// Serial debug print interval (ms)
const unsigned long SERIAL_DEBUG_MS = 200;

/* ================= 2. Pin definitions ================= */
static const int L_ENA = 11;
static const int L_IN1 = 12;
static const int L_IN2 = 13;

static const int R_ENB = 3;
static const int R_IN3 = A1;
static const int R_IN4 = A2;

const uint8_t MPU_ADDR = 0x68;

/* ================= 3. State machine and global variables ================= */
enum CarStage {
  STAGE_FLAT_CRUISE,     // 1. Drive straight on flat ground, wait to detect slope
  STAGE_CLIMBING,        // 2. Climb slope, delay 0.2s then stop after peak is detected
  STAGE_TOP_STOPPING,    // 3. Stop at slope peak and wait for 4 seconds
  STAGE_SPIN_360,        // 4. After 4 seconds, rotate in place, stop at target angle
  STAGE_FINISHED         // 5. Fully stopped, continuously display maximum recorded angle
};

enum CarStage stage = STAGE_FLAT_CRUISE;

float pitchZeroSignedDeg = 0.0f;
float gyroZOffsetDps = 0.0f;
float currentPitchDeg = 0.0f;
float maxAllAnglesDeg = 0.0f;
float climbPeakDeg = 0.0f;

bool showMaxAngleActive = false;
bool reachedClimbPeak = false;

unsigned long stopStartMs = 0;
unsigned long lastLcdMs = 0;
unsigned long lastSerialMs = 0;
unsigned long climbEnterSinceMs = 0;
unsigned long topConfirmSinceMs = 0;
unsigned long topBrakeDueMs = 0;

unsigned long i2cOkCount = 0;
unsigned long i2cErrCount = 0;

/* ================= 4. Motor control functions ================= */
void setLeftMotor(int spd) {
  if (spd == 0) {
    digitalWrite(L_IN1, LOW);
    digitalWrite(L_IN2, LOW);
    analogWrite(L_ENA, 0);
    return;
  }
  int pwm = constrain(abs(spd), 0, 255);
  if (spd > 0) {
    digitalWrite(L_IN1, LOW);
    digitalWrite(L_IN2, HIGH);
  } else {
    digitalWrite(L_IN1, HIGH);
    digitalWrite(L_IN2, LOW);
  }
  analogWrite(L_ENA, pwm);
}

void setRightMotor(int spd) {
  if (spd == 0) {
    digitalWrite(R_IN3, LOW);
    digitalWrite(R_IN4, LOW);
    analogWrite(R_ENB, 0);
    return;
  }
  int pwm = constrain(abs(spd), 0, 255);
  if (spd > 0) {
    digitalWrite(R_IN3, LOW);
    digitalWrite(R_IN4, HIGH);
  } else {
    digitalWrite(R_IN3, HIGH);
    digitalWrite(R_IN4, LOW);
  }
  analogWrite(R_ENB, pwm);
}

void driveStraight(void) {
  setLeftMotor(DRIVE_PWM);
  setRightMotor(DRIVE_PWM);
}

void brakeCar(void) {
  setLeftMotor(0);
  setRightMotor(0);
}

/* ================= 5. 4-bit LCD driver ================= */
static void lcdPulseE(void) {
  digitalWrite(9, HIGH);
  delayMicroseconds(1);
  digitalWrite(9, LOW);
}

static void lcdSendNibble(uint8_t nib) {
  for (int i = 0; i < 4; i++) {
    digitalWrite(4 + i, (nib >> i) & 0x01);
  }
  lcdPulseE();
}

static void lcdSendByte(uint8_t b, uint8_t isData) {
  digitalWrite(8, isData);
  lcdSendNibble(b >> 4);
  lcdSendNibble(b & 0x0F);
  delayMicroseconds(50);
}

void lcdInit(void) {
  for (int p = 4; p <= 9; p++) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }
  pinMode(10, INPUT);
  delay(50);
  lcdSendNibble(0x03); delayMicroseconds(4500);
  lcdSendNibble(0x03); delayMicroseconds(4500);
  lcdSendNibble(0x03); delayMicroseconds(150);
  lcdSendNibble(0x02); delayMicroseconds(50);
  lcdSendByte(0x28, 0);
  lcdSendByte(0x08, 0);
  lcdSendByte(0x01, 0);
  delayMicroseconds(2000);
  lcdSendByte(0x06, 0);
  lcdSendByte(0x0C, 0);
}

void lcdWriteLine(uint8_t row, const char *txt) {
  lcdSendByte(row == 0 ? 0x80 : 0xC0, 0);
  for (int i = 0; i < 16; i++) {
    if (*txt) {
      lcdSendByte((uint8_t)(*txt), 1);
      txt++;
    } else {
      lcdSendByte(' ', 1);
    }
  }
}

/* ================= 6. MPU-6050 pitch angle calculation and gyro integration ================= */
void i2cSoftReinit(void) {
  Wire.setClock(100000);
}

bool mpuReadBurst(uint8_t startReg, uint8_t len, uint8_t *buf) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(startReg);
  if (Wire.endTransmission(false) != 0) {
    i2cErrCount++;
    i2cSoftReinit();
    return false;
  }
  uint8_t got = Wire.requestFrom(MPU_ADDR, len, (uint8_t)true);
  if (got != len) {
    i2cErrCount++;
    i2cSoftReinit();
    return false;
  }
  for (uint8_t i = 0; i < len; i++) {
    buf[i] = Wire.read();
  }
  i2cOkCount++;
  return true;
}

float calcRawPitchSigned(int16_t ax, int16_t ay, int16_t az) {
  return atan2((float)ax, sqrt((float)ay * ay + (float)az * az)) * 180.0f / PI;
}

void mpuSetupCalibrate(void) {
  Wire.begin();
  Wire.setClock(100000);
#if defined(WIRE_HAS_TIMEOUT) || defined(ARDUINO_ARCH_AVR)
  Wire.setWireTimeout(2000, true);
#endif
  delay(80);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);
  delay(80);

  // Enable MPU-6050 internal low-pass filter (DLPF_CFG = 3 -> ~44Hz) to suppress high-frequency motor and chassis vibration
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission(true);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission(true);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission(true);
  delay(50);

  float sumPitchSigned = 0.0f;
  float sumGz = 0.0f;
  int okCount = 0;
  uint8_t raw[14];

  for (int i = 0; i < 60; i++) {
    if (mpuReadBurst(0x3B, 14, raw)) {
      int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
      int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
      int16_t az = (int16_t)((raw[4] << 8) | raw[5]);
      int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);

      sumPitchSigned += calcRawPitchSigned(ax, ay, az);
      sumGz += (float)gz / 131.0f;
      okCount++;
    }
    delay(5);
  }

  if (okCount > 0) {
    pitchZeroSignedDeg = sumPitchSigned / (float)okCount;
    gyroZOffsetDps = sumGz / (float)okCount;
  }

  currentPitchDeg = 0.0f;
}

float samplePitchAngle(void) {
  uint8_t raw[6];
  if (mpuReadBurst(0x3B, 6, raw)) {
    int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t az = (int16_t)((raw[4] << 8) | raw[5]);

    float rawSigned = calcRawPitchSigned(ax, ay, az);
    float absDeg = fabs(rawSigned - pitchZeroSignedDeg);
    if (absDeg <= FLAT_DEADBAND_DEG) {
      absDeg = 0.0f;
    }

    // Single-step limit to suppress instantaneous jumps caused by motor start/stop and bumps
    if (absDeg > currentPitchDeg + PITCH_STEP_LIMIT_DEG) {
      absDeg = currentPitchDeg + PITCH_STEP_LIMIT_DEG;
    } else if (absDeg < currentPitchDeg - PITCH_STEP_LIMIT_DEG) {
      absDeg = currentPitchDeg - PITCH_STEP_LIMIT_DEG;
    }

    // Exponential smoothing filter: preserve climbing trend while suppressing short vibration and linear acceleration spikes
    currentPitchDeg = (1.0f - PITCH_SMOOTH_ALPHA) * currentPitchDeg +
                      PITCH_SMOOTH_ALPHA * absDeg;
  }

  // Update maximum angle only during flat cruise and climbing; stop refreshing after rotation or completion
  if ((stage == STAGE_FLAT_CRUISE || stage == STAGE_CLIMBING) &&
      currentPitchDeg > maxAllAnglesDeg) {
    maxAllAnglesDeg = currentPitchDeg;
  }
  return currentPitchDeg;
}

/* ================= 7. Serial port and LCD refresh ================= */
void printSerialDebug(unsigned long nowMs) {
  if (nowMs - lastSerialMs < SERIAL_DEBUG_MS) return;
  lastSerialMs = nowMs;

  Serial.print("stage=");
  Serial.print((int)stage);
  Serial.print(" peak=");
  Serial.print(reachedClimbPeak ? 1 : 0);
  Serial.print(" pMax=");
  Serial.print(climbPeakDeg, 1);
  Serial.print(" pitch=");
  Serial.print(currentPitchDeg, 1);
  Serial.print(" max=");
  Serial.print(maxAllAnglesDeg, 1);
  Serial.print(" ok=");
  Serial.print(i2cOkCount);
  Serial.print(" err=");
  Serial.println(i2cErrCount);
}

void renderLcd(unsigned long nowMs) {
  unsigned long lcdInterval = (stage == STAGE_CLIMBING) ? 250 : 120;
  if (nowMs - lastLcdMs < lcdInterval) return;
  lastLcdMs = nowMs;

  char line0[17];
  char line1[17];

  if (showMaxAngleActive) {
    unsigned long maxTenths = (unsigned long)(maxAllAnglesDeg * 10.0f + 0.5f);
    snprintf(line0, sizeof(line0), "MAX ANG:%lu.%lu deg", maxTenths / 10, maxTenths % 10);
    if (stage == STAGE_SPIN_360) {
      snprintf(line1, sizeof(line1), "SPIN TO 360...");
    } else {
      snprintf(line1, sizeof(line1), "STOPPED AT 360");
    }
  } else {
    unsigned long curTenths = (unsigned long)(currentPitchDeg * 10.0f + 0.5f);
    snprintf(line0, sizeof(line0), "ANG:%lu.%lu deg", curTenths / 10, curTenths % 10);

    if (stage == STAGE_FLAT_CRUISE) {
      snprintf(line1, sizeof(line1), "FLAT GO 210");
    } else if (stage == STAGE_CLIMBING) {
      if (topBrakeDueMs != 0) {
        snprintf(line1, sizeof(line1), "TOP DELAY 0.2S");
      } else {
        snprintf(line1, sizeof(line1), reachedClimbPeak ? "TOP->STOP" : "CLIMBING...");
      }
    } else {
      unsigned long elapsed = nowMs - stopStartMs;
      unsigned long rem = (elapsed < TOP_STOP_WAIT_MS) ? (TOP_STOP_WAIT_MS - elapsed) : 0;
      snprintf(line1, sizeof(line1), "STOP 4S:%lu.%lus", (rem + 50) / 1000, ((rem + 50) % 1000) / 100);
    }
  }

  lcdWriteLine(0, line0);
  lcdWriteLine(1, line1);
}

/* ================= 8. Peak 360° rotation (stop immediately once target angle is reached) ================= */
void runSpin360(void) {
  float turnedDeg = 0.0f;
  unsigned long startMs = millis();
  unsigned long prevUs = micros();

  setLeftMotor(ROTATE_PWM);
  setRightMotor(-ROTATE_PWM);

  while (millis() - startMs < ROTATE_TIMEOUT_MS) {
    unsigned long nowMs = millis();
    samplePitchAngle();

    uint8_t gzBuf[2];
    unsigned long uNow = micros();
    float dt = (prevUs != 0 && uNow > prevUs) ? ((uNow - prevUs) / 1000000.0f) : 0.01f;
    prevUs = uNow;
    if (dt > 0.1f) dt = 0.02f;

    if (mpuReadBurst(0x47, 2, gzBuf)) {
      int16_t gzRaw = (int16_t)((gzBuf[0] << 8) | gzBuf[1]);
      float gzDps = fabs(((float)gzRaw / 131.0f) - gyroZOffsetDps);
      turnedDeg += gzDps * dt;
    }

    printSerialDebug(nowMs);
    renderLcd(nowMs);

    if (turnedDeg >= TARGET_YAW_DEG) {
      break;
    }
  }

  brakeCar();
}

/* ================= 9. Setup and main loop ================= */
void setup(void) {
  Serial.begin(115200);
  pinMode(L_ENA, OUTPUT); pinMode(L_IN1, OUTPUT); pinMode(L_IN2, OUTPUT);
  pinMode(R_ENB, OUTPUT); pinMode(R_IN3, OUTPUT); pinMode(R_IN4, OUTPUT);
  brakeCar();

  lcdInit();
  lcdWriteLine(0, "GYRO CAL FLAT");
  lcdWriteLine(1, "KEEP STILL...");

  mpuSetupCalibrate();

  maxAllAnglesDeg = 0.0f;
  climbPeakDeg = 0.0f;
  reachedClimbPeak = false;
  showMaxAngleActive = false;
  topBrakeDueMs = 0;

  lcdWriteLine(0, "ANG:0.0 deg");
  lcdWriteLine(1, "READY CLIMB");
  delay(350);
}

void loop(void) {
  unsigned long nowMs = millis();
  float ang = samplePitchAngle();

  switch (stage) {
    case STAGE_FLAT_CRUISE: {
      driveStraight();
      if (ang >= RAMP_CLIMB_MIN_DEG) {
        if (climbEnterSinceMs == 0) climbEnterSinceMs = nowMs;
        if (nowMs - climbEnterSinceMs >= CLIMB_ENTER_CONFIRM_MS) {
          climbEnterSinceMs = 0;
          topConfirmSinceMs = 0;
          topBrakeDueMs = 0;
          climbPeakDeg = ang;
          reachedClimbPeak = (ang >= RAMP_PEAK_MIN_DEG);
          stage = STAGE_CLIMBING;
        }
      } else {
        climbEnterSinceMs = 0;
      }
      break;
    }

    case STAGE_CLIMBING: {
      driveStraight();

      if (ang > climbPeakDeg) {
        climbPeakDeg = ang;
      }
      if (climbPeakDeg >= RAMP_PEAK_MIN_DEG) {
        reachedClimbPeak = true;
      }

      // Peak conditions:
      // 1. Successfully climbed the 25~30° slope (reachedClimbPeak == true, peak >= 18°)
      // 2. Current angle falls below peak transition upper limit (<= TOP_TRIGGER_MAX_DEG)
      // 3. Dropped enough from the maximum climbing angle (climbPeakDeg - ang >= TOP_DROP_FROM_PEAK_DEG)
      bool inTopZone = reachedClimbPeak &&
                       (ang <= TOP_TRIGGER_MAX_DEG) &&
                       ((climbPeakDeg - ang) >= TOP_DROP_FROM_PEAK_DEG);

      if (topBrakeDueMs != 0) {
        if (nowMs >= topBrakeDueMs) {
          topBrakeDueMs = 0;
          topConfirmSinceMs = 0;
          brakeCar();
          stopStartMs = nowMs;
          stage = STAGE_TOP_STOPPING;
        }
      } else if (inTopZone) {
        if (topConfirmSinceMs == 0) topConfirmSinceMs = nowMs;
        if (nowMs - topConfirmSinceMs >= TOP_CONFIRM_MS) {
          topConfirmSinceMs = 0;
          topBrakeDueMs = nowMs + TOP_BRAKE_DELAY_MS;
        }
      } else {
        topConfirmSinceMs = 0;
      }
      break;
    }

    case STAGE_TOP_STOPPING: {
      brakeCar();
      if (nowMs - stopStartMs >= TOP_STOP_WAIT_MS) {
        showMaxAngleActive = true;
        stage = STAGE_SPIN_360;
      }
      break;
    }

    case STAGE_SPIN_360: {
      runSpin360();
      brakeCar();
      stage = STAGE_FINISHED;
      break;
    }

    case STAGE_FINISHED: {
      brakeCar();
      showMaxAngleActive = true;
      break;
    }
  }

  printSerialDebug(nowMs);
  renderLcd(nowMs);
}
