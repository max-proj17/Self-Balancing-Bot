/*
 * Simple Stepper + AS5600 Encoder Test with FreeRTOS Tasks
 * - motorTask: drives the stepper(s)
 * - encoderTask: continuously reads & plots encoder angle
 * - Barebones encoder math, no filtering, no zeroing
 */

#include <Arduino.h>

// ----------------------------
// Pins
// ----------------------------
const bool motor1_enabled = true;    // false = motor 1 off / not controlled
const int driver_dir_pin = 3;
const int driver_step_pin = 8;
const int driver_enable_pin = 46;
const int encoder_out_pin = 12;
const int encoder_dir_pin = 13;
const int driver_ms1_pin = 7;   // Pin connected to MS1
const int driver_ms2_pin = 6;   // Pin connected to MS2
const int driver_ms3_pin = 5;   // Pin connected to MS3
int i = 3200;

// Motor 2
const bool motor2_enabled = true;    // false = motor 2 off / not controlled
const int driver2_dir_pin = 2;
const int driver2_step_pin = 42;
const int driver2_enable_pin = 41;
const int encoder2_out_pin = 1;      // must be an ADC pin
const int encoder2_dir_pin = 40;
const int driver2_ms1_pin = 39;
const int driver2_ms2_pin = 38;
const int driver2_ms3_pin = 21;

// ----------------------------
// Settings
// ----------------------------
const int stepsPerRevolution = 3200;
const int ADCRESOLUTION = 4095;
#define VREF 3.3  // ESP32 default voltage reference
#define ALPHA 0.3 // Digital LPF strength (higher = smoother, but slower)

// ----------------------------
// Encoder: barebones read
// ----------------------------
float filtered1 = 0, filtered2 = 0;

float readEncoderDeg(int pin, float &filteredAngle) {
  int adc = analogRead(pin);

  // Map raw ADC 0–4095 -> 0–360 degrees
  float voltage = (adc / (float)ADCRESOLUTION) * VREF;
  float angleDegrees = (voltage / VREF) * 360.0;

  // Digital LPF to further remove ADC read noise
  filteredAngle = ALPHA * filteredAngle + (1 - ALPHA) * angleDegrees;

  return filteredAngle;  // no zero offset, no wrap logic, just direct mapping
}

// ----------------------------
// Serial plot helper (fixed 0–360 range)
// ----------------------------
void plotAngle(float angle, float angle2) {
  Serial.print(0.0);     Serial.print(",");  // lower bound
  Serial.print(360.0);                       // upper bound
  if (motor1_enabled) { Serial.print(","); Serial.print(angle); }  // encoder 1 trace
  if (motor2_enabled) { Serial.print(","); Serial.print(angle2); } // encoder 2 trace
  Serial.println();
}

// ----------------------------
// FreeRTOS Tasks
// ----------------------------

void motorTask(void *parameter) {

  for (;;) {
    // Rotate one full revolution (3200 steps at 1/16 microstepping)
    for (int j = 0; j < i; j++) {
      if (motor1_enabled) digitalWrite(driver_step_pin, HIGH);
      if (motor2_enabled) digitalWrite(driver2_step_pin, HIGH);
      delayMicroseconds(500);
      if (motor1_enabled) digitalWrite(driver_step_pin, LOW);
      if (motor2_enabled) digitalWrite(driver2_step_pin, LOW);
      delayMicroseconds(500);
    }
    delay(1000); // Wait 1 second before next rotation

    vTaskDelay(pdMS_TO_TICKS(1)); // small yield
  }
}

void encoderTask(void *parameter) {
  for (;;) {
    float angle = motor1_enabled ? readEncoderDeg(encoder_out_pin, filtered1) : 0;
    float angle2 = motor2_enabled ? readEncoderDeg(encoder2_out_pin, filtered2) : 0;
    plotAngle(angle, angle2);

    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ----------------------------
// Setup
// ----------------------------
void setup() {
  Serial.begin(115200);
  delay(1000);

  // Motor 1
  pinMode(driver_enable_pin, OUTPUT);
  if (motor1_enabled) {
    pinMode(driver_step_pin, OUTPUT);
    pinMode(driver_dir_pin, OUTPUT);
    pinMode(encoder_dir_pin, OUTPUT);
    pinMode(driver_ms1_pin, OUTPUT);
    pinMode(driver_ms2_pin, OUTPUT);
    pinMode(driver_ms3_pin, OUTPUT);

    digitalWrite(driver_ms1_pin, HIGH);     // MS1-3 HIGH = 1/16 step
    digitalWrite(driver_ms2_pin, HIGH);
    digitalWrite(driver_ms3_pin, HIGH);

    digitalWrite(driver_dir_pin, HIGH);
    digitalWrite(encoder_dir_pin, HIGH);
    digitalWrite(driver_enable_pin, LOW);   // LOW to enable
  } else {
    digitalWrite(driver_enable_pin, HIGH);  // HIGH = driver off, motor free
  }

  // Motor 2
  pinMode(driver2_enable_pin, OUTPUT);
  if (motor2_enabled) {
    pinMode(driver2_step_pin, OUTPUT);
    pinMode(driver2_dir_pin, OUTPUT);
    pinMode(encoder2_dir_pin, OUTPUT);
    pinMode(driver2_ms1_pin, OUTPUT);
    pinMode(driver2_ms2_pin, OUTPUT);
    pinMode(driver2_ms3_pin, OUTPUT);

    digitalWrite(driver2_ms1_pin, HIGH);    // MS1-3 HIGH = 1/16 step
    digitalWrite(driver2_ms2_pin, HIGH);
    digitalWrite(driver2_ms3_pin, HIGH);

    digitalWrite(driver2_dir_pin, HIGH);    // same direction as motor 1
    digitalWrite(encoder2_dir_pin, HIGH);
    digitalWrite(driver2_enable_pin, LOW);  // LOW to enable
  } else {
    digitalWrite(driver2_enable_pin, HIGH); // HIGH = driver off, motor free
  }

  analogReadResolution(12);


  xTaskCreatePinnedToCore(
    motorTask,
    "MotorTask",
    2048,
    NULL,
    1,
    NULL,
    1      // core 1
  );

  xTaskCreatePinnedToCore(
    encoderTask,
    "EncoderTask",
    2048,
    NULL,
    1,
    NULL,
    0      // core 0
  );
}


void loop() {
  // nothing here; tasks are doing the work
}
