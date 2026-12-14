/*
 * Stepper + AS5600 encoders + MPU6050 balance loop (ESP32-S3, FreeRTOS)
 * Core 0: controlTask (IMU + PID, 200 Hz), telemetryTask (serial plot)
 * Core 1: stepTask (dedicated step pulse generation)
 */

#include <Arduino.h>
#include <Wire.h>

// ----------------------------
// Motor 1
// ----------------------------
const bool motor1_enabled = true;
const int driver_dir_pin = 3;
const int driver_step_pin = 8;
const int driver_enable_pin = 46;
const int encoder_out_pin = 4;
const int encoder_dir_pin = 13;
const int driver_ms1_pin = 7;
const int driver_ms2_pin = 6;
const int driver_ms3_pin = 5;

// ----------------------------
// Motor 2
// ----------------------------
const bool motor2_enabled = true;
const bool motor2_reverse = true;    // motors are mounted mirrored, so motor 2 spins opposite to match
const int driver2_dir_pin = 2;
const int driver2_step_pin = 42;
const int driver2_enable_pin = 41;
const int encoder2_out_pin = 1;
const int encoder2_dir_pin = 40;
const int driver2_ms1_pin = 39;
const int driver2_ms2_pin = 38;
const int driver2_ms3_pin = 21;

// ----------------------------
// IMU
// ----------------------------
#define PIN_SCL    15
#define PIN_SDA    16
#define MPU_ADDRESS 0x68
#define GYRO_ALPHA 0.7
#define COMP_ALPHA 0.995 // complementary filter gyro weight (high = less fooled by acceleration)
float filteredGyroX = 0, filteredGyroY = 0, filteredGyroZ = 0;
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
bool mpuFound = false;

// ----------------------------
// Settings
// ----------------------------
const int stepsPerRevolution = 3200;
const int ADCRESOLUTION = 4095;
const int ENC_SAMPLES = 16;      // ADC reads averaged per update
const float ENC_SMOOTH = 0.25;   // weight of new reading, lower = smoother but more lag
const int CONTROL_HZ = 200;
const int PLOT_PERIOD_MS = 10;

// Both wheels get identical steps, so one encoder can stand in for both.
// 0 = read both encoders, 1 = use encoder 1 for both, 2 = use encoder 2 for both
const int SINGLE_ENCODER = 2;

// ----------------------------
// Balance controller
// ----------------------------
// false: test mode, wheels do 1 rev at 1000 steps/s then pause 1 s (IMU still read and graphed)
// true:  balance mode, cascaded loop below keeps it upright and stops it running away
const bool BALANCE_MODE = true;

// Inner loop: tilt -> wheel acceleration (speed is the running sum of acceleration)
float Kp = 5000.0;                // steps/s^2 per degree
float Kp2 = 0.0;                  // steps/s^2 per degree^2 (extra push at large lean)
float Kd = 300.0;                 // steps/s^2 per deg/s

// Outer loop: wheel speed -> target tilt, so the robot leans back to brake instead of running away
float Kv = 0.001;                 // degrees of lean per step/s of speed
const float MAX_TILT = 6.0;       // deg; most the outer loop may lean the target
const float SPEED_SMOOTH = 0.05;  // speed filter weight for outer loop

float angleSetpoint = 0.0;        // trim to the robot's true balance point
const float FALL_ANGLE = 40.0;
const float MAX_SPS = 8000.0;
const float MAX_ACCEL = 50000.0;  // steps/s^2
const float ANGLE_DEADBAND = 0.2;  // deg; soft deadband for IMU noise
const float GYRO_DEADBAND = 1.0;   // deg/s; soft deadband for gyro noise

// ----------------------------
// Shared state
// ----------------------------
volatile int32_t stepRate = 0;    // signed steps/s
volatile float imuAngleY = 0;
volatile float plotSpeed = 0, plotTarget = 0;
float filtered1 = 0, filtered2 = 0;

// ----------------------------
// Encoder
// ----------------------------
float wrap360(float a) {
  while (a >= 360.0) a -= 360.0;
  while (a < 0.0) a += 360.0;
  return a;
}

float readEncoderDeg(int pin, float &filteredAngle) {
  // Oversample, dropping the highest and lowest reads to reject spikes
  int32_t sum = 0;
  int lo = ADCRESOLUTION, hi = 0;
  for (int k = 0; k < ENC_SAMPLES; k++) {
    int v = analogRead(pin);
    sum += v;
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  float adc = (sum - lo - hi) / (float)(ENC_SAMPLES - 2);
  float angleDegrees = adc / ADCRESOLUTION * 360.0;

  // Wrap-aware low-pass: filter the shortest-path difference so 359 -> 0 doesn't sweep backwards
  float diff = angleDegrees - filteredAngle;
  if (diff > 180.0) diff -= 360.0;
  if (diff < -180.0) diff += 360.0;
  filteredAngle = wrap360(filteredAngle + ENC_SMOOTH * diff);
  return filteredAngle;
}

// ----------------------------
// MPU6050
// ----------------------------
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool readMPU(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDRESS, (size_t)14, true) != 14) return false;

  int16_t raw[7];
  for (int k = 0; k < 7; k++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    raw[k] = (int16_t)((hi << 8) | lo);
  }
  ax = raw[0] / 16384.0;   // ±2 g
  ay = raw[1] / 16384.0;
  az = raw[2] / 16384.0;
  gx = raw[4] / 65.5;      // ±500 dps
  gy = raw[5] / 65.5;
  gz = raw[6] / 65.5;
  return true;
}

void setupMPU() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(10);   // ms; stops a missing IMU from stalling startup

  Wire.beginTransmission(MPU_ADDRESS);
  if (Wire.endTransmission() != 0) {
    Serial.println("MPU6050 not found - check SDA/SCL wiring and address");
    return;
  }
  mpuFound = true;
  Serial.println("MPU6050 found, calibrating gyro - keep still");

  mpuWrite(0x6B, 0x00);  // wake
  mpuWrite(0x19, 0x04);  // 200 Hz sample rate
  mpuWrite(0x1A, 0x03);  // DLPF ~44 Hz
  mpuWrite(0x1B, 0x08);  // gyro ±500 dps
  mpuWrite(0x1C, 0x00);  // accel ±2 g
  delay(100);

  const int N = 500;
  float ax, ay, az, gx, gy, gz;
  int good = 0;
  for (int k = 0; k < N; k++) {
    if (readMPU(ax, ay, az, gx, gy, gz)) {
      gyroBiasX += gx; gyroBiasY += gy; gyroBiasZ += gz;
      good++;
    }
    delay(2);
  }
  if (good) { gyroBiasX /= good; gyroBiasY /= good; gyroBiasZ /= good; }
}

// ----------------------------
// Plot
// ----------------------------
void plotValues(float angle, float angle2, float imuY) {
  Serial.print("Min:-90,Max:360");
  if (motor1_enabled) { Serial.print(",Enc1:"); Serial.print(angle); }
  if (motor2_enabled) { Serial.print(",Enc2:"); Serial.print(angle2); }
  Serial.print(",IMU_Y:"); Serial.print(imuY);
  Serial.print(",TargetTilt:"); Serial.print(plotTarget);
  Serial.print(",Speed/100:"); Serial.print(plotSpeed / 100.0);
  Serial.println();
}

// ----------------------------
// Tasks
// ----------------------------
void setDirection(bool forward) {
  if (motor1_enabled) digitalWrite(driver_dir_pin, forward ? HIGH : LOW);
  if (motor2_enabled) digitalWrite(driver2_dir_pin, (forward != motor2_reverse) ? HIGH : LOW);
}

void stepTask(void *parameter) {
  uint32_t lastStep = micros();
  bool forward = true;
  setDirection(forward);

  for (;;) {
    int32_t rate = stepRate;
    if (rate == 0) {
      vTaskDelay(1);
      lastStep = micros();
      continue;
    }

    bool fwd = rate > 0;
    if (fwd != forward) { forward = fwd; setDirection(forward); }

    uint32_t period = 1000000UL / (uint32_t)abs(rate);
    uint32_t now = micros();
    if (now - lastStep >= period) {
      lastStep = now;
      if (motor1_enabled) digitalWrite(driver_step_pin, HIGH);
      if (motor2_enabled) digitalWrite(driver2_step_pin, HIGH);
      delayMicroseconds(2);
      if (motor1_enabled) digitalWrite(driver_step_pin, LOW);
      if (motor2_enabled) digitalWrite(driver2_step_pin, LOW);
    }
  }
}

// Shrinks values toward 0 by db without a jump at the edge (a hard cutoff causes chatter)
float softDeadband(float x, float db) {
  if (x > db) return x - db;
  if (x < -db) return x + db;
  return 0;
}

void controlTask(void *parameter) {
  const float dt = 1.0f / CONTROL_HZ;
  float ax, ay, az, gx, gy, gz;
  float angle = 0, cmd = 0, speedFilt = 0;

  if (mpuFound && readMPU(ax, ay, az, gx, gy, gz))
    angle = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;

  uint32_t testStart = millis();
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(1000 / CONTROL_HZ));

    bool imuOk = mpuFound && readMPU(ax, ay, az, gx, gy, gz);
    if (imuOk) {
      filteredGyroX = GYRO_ALPHA * filteredGyroX + (1 - GYRO_ALPHA) * (gx - gyroBiasX);
      filteredGyroY = GYRO_ALPHA * filteredGyroY + (1 - GYRO_ALPHA) * (gy - gyroBiasY);
      filteredGyroZ = GYRO_ALPHA * filteredGyroZ + (1 - GYRO_ALPHA) * (gz - gyroBiasZ);

      float accAngle = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
      angle = COMP_ALPHA * (angle + filteredGyroY * dt) + (1 - COMP_ALPHA) * accAngle;
      imuAngleY = angle;
    }

    if (BALANCE_MODE) {
      if (!imuOk || fabsf(angle) > FALL_ANGLE) {
        cmd = 0;
        speedFilt = 0;
      } else {
        // Outer loop: moving forward -> target a backward lean, which brakes the robot
        speedFilt += SPEED_SMOOTH * (cmd - speedFilt);
        float targetTilt = angleSetpoint - constrain(Kv * speedFilt, -MAX_TILT, MAX_TILT);

        // Inner loop: PD on tilt gives wheel acceleration
        float err = softDeadband(angle - targetTilt, ANGLE_DEADBAND);
        float rateY = softDeadband(filteredGyroY, GYRO_DEADBAND);
        float accel = Kp * err + Kp2 * err * fabsf(err) + Kd * rateY;
        accel = constrain(accel, -MAX_ACCEL, MAX_ACCEL);

        cmd = constrain(cmd + accel * dt, -MAX_SPS, MAX_SPS);
        plotTarget = targetTilt;
      }
    } else {
      uint32_t phase = (millis() - testStart) % 4200;  // 3.2 s at 1000 sps, 1 s pause
      cmd = phase < 3200 ? 1000 : 0;
    }

    stepRate = (int32_t)cmd;
    plotSpeed = cmd;
  }
}

void telemetryTask(void *parameter) {
  for (;;) {
    float angle, angle2;
    if (SINGLE_ENCODER == 1) {
      angle = angle2 = readEncoderDeg(encoder_out_pin, filtered1);
    } else if (SINGLE_ENCODER == 2) {
      angle = angle2 = readEncoderDeg(encoder2_out_pin, filtered2);
    } else {
      angle = motor1_enabled ? readEncoderDeg(encoder_out_pin, filtered1) : 0;
      angle2 = motor2_enabled ? readEncoderDeg(encoder2_out_pin, filtered2) : 0;
    }
    plotValues(angle, angle2, imuAngleY);
    vTaskDelay(pdMS_TO_TICKS(PLOT_PERIOD_MS));
  }
}

// ----------------------------
// Setup
// ----------------------------
void setupDriver(bool enabled, int en, int step, int dir, int encDir, int ms1, int ms2, int ms3) {
  pinMode(en, OUTPUT);
  if (!enabled) {
    digitalWrite(en, HIGH);  // driver off, motor free
    return;
  }
  pinMode(step, OUTPUT);
  pinMode(dir, OUTPUT);
  pinMode(encDir, OUTPUT);
  pinMode(ms1, OUTPUT);
  pinMode(ms2, OUTPUT);
  pinMode(ms3, OUTPUT);
  digitalWrite(ms1, HIGH);   // 1/16 step
  digitalWrite(ms2, HIGH);
  digitalWrite(ms3, HIGH);
  digitalWrite(encDir, HIGH);
  digitalWrite(en, LOW);     // enable
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Booting...");

  setupDriver(motor1_enabled, driver_enable_pin, driver_step_pin, driver_dir_pin,
              encoder_dir_pin, driver_ms1_pin, driver_ms2_pin, driver_ms3_pin);
  setupDriver(motor2_enabled, driver2_enable_pin, driver2_step_pin, driver2_dir_pin,
              encoder2_dir_pin, driver2_ms1_pin, driver2_ms2_pin, driver2_ms3_pin);

  analogReadResolution(12);
  setupMPU();

  xTaskCreatePinnedToCore(controlTask,   "Control",   4096, NULL, 3, NULL, 0);
  xTaskCreatePinnedToCore(telemetryTask, "Telemetry", 4096, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(stepTask,      "Step",      2048, NULL, 2, NULL, 1);
}

void loop() {
  vTaskDelete(NULL);  // free core 1 for stepTask
}
