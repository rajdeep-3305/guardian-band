#include <Wire.h>
#include <math.h>

// ==========================================
// HARDWARE PIN CONFIGURATION
// ==========================================

const int SDA_PIN       = 6;   // XIAO D4
const int SCL_PIN       = 7;   // XIAO D5
const int TOUCH_PIN     = 4;   // XIAO D2 (TTP223 output, HIGH when touched)
const int RED_LED_PIN   = 8;   // XIAO D8
const int GREEN_LED_PIN = 9;   // XIAO D9
const int BLUE_LED_PIN  = 10;  // XIAO D10 (kept OFF)

// False for Common-Cathode RGB LED (HIGH = ON, LOW = OFF)
const bool LED_ACTIVE_LOW = false;

// ==========================================
// IMU (MPU6050 / MPU6500) CONFIGURATION
// ==========================================

uint8_t mpuAddr = 0x68;

const float ACCEL_SCALE = 4096.0f;  // +/- 8g
const float GYRO_SCALE  = 32.8f;    // +/- 1000 dps

// ==========================================
// SAMPLING & TOUCH CONFIGURATION
// ==========================================

const unsigned long SAMPLE_INTERVAL_MS   = 10;    // 100 Hz loop
const unsigned long TOUCH_DEBOUNCE_MS    = 150;   // Quick tap to reset alert
const unsigned long RESET_COOLDOWN_MS    = 500;   // Ignore bumps right after touch reset
const unsigned long SERIAL_PRINT_MS      = 500;   // Serial monitor print interval

// ==========================================
// FALL DETECTION THRESHOLDS (Wristband-Tuned)
// ==========================================

// Sustained freefall: avoids false triggers from quick 20-30 ms wrist flicks
const float FREEFALL_THRESHOLD            = 0.50f;  // g (must stay below this...)
const unsigned long FREEFALL_MIN_MS       = 80;     // ...for at least 80 ms continuously

const float IMPACT_THRESHOLD              = 3.0f;   // g (post-freefall or collapse impact)
const float STRONG_IMPACT_THRESHOLD       = 5.0f;   // g (hard fall -> immediate alert)

const float GYRO_THRESHOLD                = 300.0f; // deg/s (rapid tumble/rotation)
const float MOTION_ACCEL_MIN              = 2.2f;   // g paired with rapid rotation
const float POSTURE_THRESHOLD             = 65.0f;  // deg tilt from upright baseline

const float STILL_GYRO_THRESHOLD          = 35.0f;  // deg/s
const float STILL_ACCEL_TOLERANCE         = 0.18f;  // g around 1.0g

const unsigned long FREEFALL_WINDOW_MS    = 1500;
const unsigned long IMPACT_WINDOW_MS      = 4000;   // Window for 1.5s post-fall stillness
const unsigned long STILLNESS_TIME_MS     = 1500;

// ==========================================
// STATE VARIABLES
// ==========================================

float baseline[3] = {0.0f, 0.0f, 1.0f};

bool fallDetected       = false;
bool freefallActive     = false;
bool hasFreefall        = false;
bool hasImpact          = false;
bool hasMotion          = false;
bool stillnessActive    = false;
bool touchActive        = false;

unsigned long freefallStart     = 0;
unsigned long freefallTime      = 0;
unsigned long impactTime        = 0;
unsigned long motionEventTime   = 0;
unsigned long stillnessStart    = 0;
unsigned long touchStart        = 0;
unsigned long resetCooldownEnd  = 0;
unsigned long lastPrintTime     = 0;

// Track peak g-force between serial prints (helps tune & show professors real spikes)
float windowPeakAccG            = 0.0f;

// ==========================================
// LED HELPERS
// ==========================================

void setLedPin(int pin, bool on) {
  if (LED_ACTIVE_LOW) {
    digitalWrite(pin, on ? LOW : HIGH);
  } else {
    digitalWrite(pin, on ? HIGH : LOW);
  }
}

void normalLed() {
  setLedPin(RED_LED_PIN, false);
  setLedPin(BLUE_LED_PIN, false);
  setLedPin(GREEN_LED_PIN, true);
}

void alertLed() {
  setLedPin(GREEN_LED_PIN, false);
  setLedPin(BLUE_LED_PIN, false);
  setLedPin(RED_LED_PIN, true);
}

// ==========================================
// IMU I2C HELPERS
// ==========================================

bool i2cProbe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

bool readSensor(float accel[3], float gyro[3]) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);  // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t count = Wire.requestFrom(mpuAddr, (uint8_t)14, (uint8_t)true);
  if (count != 14) {
    return false;
  }

  uint8_t data[14];
  for (int i = 0; i < 14; i++) {
    data[i] = Wire.read();
  }

  int16_t rawAx = (int16_t)((data[0] << 8) | data[1]);
  int16_t rawAy = (int16_t)((data[2] << 8) | data[3]);
  int16_t rawAz = (int16_t)((data[4] << 8) | data[5]);
  // data[6], data[7] = temperature (unused)
  int16_t rawGx = (int16_t)((data[8] << 8) | data[9]);
  int16_t rawGy = (int16_t)((data[10] << 8) | data[11]);
  int16_t rawGz = (int16_t)((data[12] << 8) | data[13]);

  accel[0] = rawAx / ACCEL_SCALE;
  accel[1] = rawAy / ACCEL_SCALE;
  accel[2] = rawAz / ACCEL_SCALE;

  gyro[0] = rawGx / GYRO_SCALE;
  gyro[1] = rawGy / GYRO_SCALE;
  gyro[2] = rawGz / GYRO_SCALE;

  return true;
}

float vecMagnitude(const float v[3]) {
  return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

float calculateAngle(const float a[3], const float b[3]) {
  float ma = vecMagnitude(a);
  float mb = vecMagnitude(b);
  if (ma == 0.0f || mb == 0.0f) {
    return 0.0f;
  }
  float dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  float cosVal = dot / (ma * mb);
  if (cosVal > 1.0f) cosVal = 1.0f;
  if (cosVal < -1.0f) cosVal = -1.0f;
  return acosf(cosVal) * (180.0f / PI);
}

// ==========================================
// CALIBRATION & RESET HELPERS
// ==========================================

void clearEventTimers() {
  freefallActive  = false;
  hasFreefall     = false;
  hasImpact       = false;
  hasMotion       = false;
  stillnessActive = false;
  touchActive     = false;
}

void resetAlert(const char* source) {
  fallDetected = false;
  clearEventTimers();
  resetCooldownEnd = millis() + RESET_COOLDOWN_MS;
  normalLed();
  Serial.print(">>> ALERT RESET (");
  Serial.print(source);
  Serial.println(") -> LED: GREEN <<<");
}

void triggerAlert(const char* reason) {
  if (!fallDetected) {
    fallDetected = true;
    alertLed();
    Serial.print("!!! FALL DETECTED [");
    Serial.print(reason);
    Serial.println("] -> LED: RED !!!");
  }
}

void calibrateBaseline() {
  Serial.println("Calibrating baseline posture... Keep the wearable still.");
  normalLed();

  float sum[3] = {0.0f, 0.0f, 0.0f};
  const int CALIBRATION_SAMPLES = 100;
  int validSamples = 0;

  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
    float a[3], g[3];
    if (readSensor(a, g)) {
      sum[0] += a[0];
      sum[1] += a[1];
      sum[2] += a[2];
      validSamples++;
    }
    delay(10);
  }

  if (validSamples > 0) {
    baseline[0] = sum[0] / validSamples;
    baseline[1] = sum[1] / validSamples;
    baseline[2] = sum[2] / validSamples;
  }

  fallDetected = false;
  clearEventTimers();
  normalLed();

  Serial.print("Calibration complete. Baseline = (");
  Serial.print(baseline[0], 2); Serial.print(", ");
  Serial.print(baseline[1], 2); Serial.print(", ");
  Serial.print(baseline[2], 2); Serial.println(") g");
  Serial.println("Monitoring started -> LED: GREEN");
}

// ==========================================
// SETUP
// ==========================================

void setup() {
  // Set normal LED state before enabling output to avoid startup flicker
  normalLed();
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(BLUE_LED_PIN, OUTPUT);
  normalLed();

  pinMode(TOUCH_PIN, INPUT);

  Serial.begin(115200);
  unsigned long serialWaitStart = millis();
  while (!Serial && (millis() - serialWaitStart < 1500)) {
    delay(10);
  }

  Serial.println("\n========================================");
  Serial.println("  Wearable Fall Detector (XIAO ESP32-C3)");
  Serial.println("========================================");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  delay(50);

  // Locate MPU6050 / MPU6500
  if (i2cProbe(0x68)) {
    mpuAddr = 0x68;
  } else if (i2cProbe(0x69)) {
    mpuAddr = 0x69;
  } else {
    alertLed();
    Serial.println("ERROR: MPU6050/MPU6500 NOT FOUND! Check D4(SDA)/D5(SCL) wiring.");
    while (true) {
      delay(500);
    }
  }

  // Wake sensor & configure ranges / filter / sample rate
  mpuWriteReg(0x6B, 0x00); // Wake up
  delay(100);
  mpuWriteReg(0x1C, 0x10); // Accelerometer: +/- 8g
  mpuWriteReg(0x1B, 0x10); // Gyroscope:     +/- 1000 dps
  mpuWriteReg(0x1A, 0x03); // DLPF: ~42 Hz
  mpuWriteReg(0x19, 0x09); // Sample rate: ~100 Hz

  Serial.print("IMU initialized at I2C address 0x");
  Serial.println(mpuAddr, HEX);

  calibrateBaseline();
  lastPrintTime = millis();
}

// ==========================================
// MAIN LOOP (100 Hz)
// ==========================================

void loop() {
  unsigned long loopStart = millis();

  // Optional Serial Monitor commands for live demo
  while (Serial.available() > 0) {
    char cmd = (char)Serial.read();
    if (cmd == 'c' || cmd == 'C') {
      calibrateBaseline();
    } else if (cmd == 't' || cmd == 'T') {
      triggerAlert("MANUAL TEST");
    } else if (cmd == 'r' || cmd == 'R') {
      resetAlert("SERIAL");
    }
  }

  float accel[3], gyro[3];
  if (!readSensor(accel, gyro)) {
    Serial.println("SENSOR ERROR: I2C read failed");
    alertLed();
    delay(200);
    return;
  }

  float accG         = vecMagnitude(accel);
  float gyroDps      = vecMagnitude(gyro);
  float postureAngle = calculateAngle(baseline, accel);
  int   touchVal     = digitalRead(TOUCH_PIN);

  if (accG > windowPeakAccG) {
    windowPeakAccG = accG;
  }

  // Skip detection briefly right after a touch reset to avoid tap vibration
  bool inCooldown = (long)(loopStart - resetCooldownEnd) < 0;

  if (!fallDetected && !inCooldown) {
    // 1. Sustained freefall detection (ignores brief wrist flicks < 80 ms)
    if (accG < FREEFALL_THRESHOLD) {
      if (!freefallActive) {
        freefallActive = true;
        freefallStart = loopStart;
      } else if ((loopStart - freefallStart) >= FREEFALL_MIN_MS) {
        hasFreefall = true;
        freefallTime = loopStart;
      }
    } else {
      freefallActive = false;
    }

    // 2. Impact detection
    if (accG >= IMPACT_THRESHOLD) {
      hasImpact = true;
      impactTime = loopStart;
    }

    // Path A: Hard impact -> immediate fall alert
    if (accG >= STRONG_IMPACT_THRESHOLD) {
      triggerAlert("HARD IMPACT");
    }

    // Path B: Sustained freefall followed by impact within window
    if (!fallDetected && hasFreefall && hasImpact) {
      long diff = (long)(impactTime - freefallTime);
      if (diff >= 0 && (unsigned long)diff <= FREEFALL_WINDOW_MS && accG >= IMPACT_THRESHOLD) {
        triggerAlert("FREEFALL + IMPACT");
      }
    }

    // 3. Rotational tumble event
    if (gyroDps >= GYRO_THRESHOLD && accG >= MOTION_ACCEL_MIN) {
      hasMotion = true;
      motionEventTime = loopStart;
    }

    // Path C: Unconscious collapse (impact/tumble -> tilted posture -> stillness)
    bool recentImpact = hasImpact && ((loopStart - impactTime) <= IMPACT_WINDOW_MS);
    bool recentMotion = hasMotion && ((loopStart - motionEventTime) <= IMPACT_WINDOW_MS);
    bool changedPosture = (postureAngle >= POSTURE_THRESHOLD);
    bool isStill = (gyroDps < STILL_GYRO_THRESHOLD) && (fabsf(accG - 1.0f) < STILL_ACCEL_TOLERANCE);

    if (!fallDetected && changedPosture && isStill && (recentImpact || recentMotion)) {
      if (!stillnessActive) {
        stillnessActive = true;
        stillnessStart = loopStart;
      } else if ((loopStart - stillnessStart) >= STILLNESS_TIME_MS) {
        triggerAlert("POSTURE + STILLNESS");
      }
    } else {
      stillnessActive = false;
    }
  }

  // Drive LED according to state
  if (fallDetected) {
    alertLed();
  } else {
    normalLed();
  }

  // Touch reset (quick tap with debounce) when fallDetected == true
  if (fallDetected) {
    if (touchVal == HIGH) {
      if (!touchActive) {
        touchActive = true;
        touchStart = loopStart;
      } else if ((loopStart - touchStart) >= TOUCH_DEBOUNCE_MS) {
        resetAlert("TOUCH");
      }
    } else {
      touchActive = false;
    }
  }

  // Serial monitor telemetry every 500 ms
  if ((loopStart - lastPrintTime) >= SERIAL_PRINT_MS) {
    Serial.print("ACC: ");        Serial.print(accG, 2);
    Serial.print(" g (PEAK: ");   Serial.print(windowPeakAccG, 2);
    Serial.print(") | GYRO: ");   Serial.print(gyroDps, 1);
    Serial.print(" dps | ANGLE: "); Serial.print(postureAngle, 1);
    Serial.print(" deg | TOUCH: "); Serial.print(touchVal);
    Serial.print(" | FALL: ");    Serial.print(fallDetected ? "TRUE" : "FALSE");
    Serial.print(" | LED: ");     Serial.println(fallDetected ? "RED" : "GREEN");
    windowPeakAccG = 0.0f;
    lastPrintTime = loopStart;
  }

  // Maintain 100 Hz loop timing
  unsigned long elapsed = millis() - loopStart;
  if (elapsed < SAMPLE_INTERVAL_MS) {
    delay(SAMPLE_INTERVAL_MS - elapsed);
  }
}
