/*
  Project: Ramp Climb, Stop, 360-Degree Rotation and Angle Display
  Controller: Arduino Uno R3
  Sensor: MPU-6050
  Display: I2C 16x2 LCD

  Report-based settings:
  - MPU-6050 SDA=A4, SCL=A5
  - MPU-6050 measurement uses accelerometer pitch and gyro integration
  - Reported ramp angle: 37.6 degrees (reference measurement)

  Assumptions requiring hardware confirmation:
  - Motor pins use ENA=D3, ENB=D11, IN1=D2, IN2=A1, IN3=A2, IN4=A3.
    ENB is assigned to D11 here to keep A5 available for I2C SCL.
  - LCD I2C address is 0x27; change to 0x3F if that is your module's address.
  - The report does not specify the ramp travel time. Adjust CLIMB_TIME_MS.

  Required library: LiquidCrystal_I2C
  Upload and run this task separately from the other programs.
*/

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>

// LCD configuration
LiquidCrystal_I2C lcd(0x27, 16, 2);

// Motor driver pins
const uint8_t PIN_ENA = 3;
const uint8_t PIN_ENB = 11;
const uint8_t IN1 = 2;
const uint8_t IN2 = A1;
const uint8_t IN3 = A2;
const uint8_t IN4 = A3;

// Adjustable motor and task parameters
const int CLIMB_LEFT_SPEED = 150;
const int CLIMB_RIGHT_SPEED = 180;
const int TURN_SPEED = 150;

const unsigned long CLIMB_TIME_MS = 2500UL;
const float TARGET_TURN_DEG = 360.0f;
const unsigned long TURN_TIMEOUT_MS = 12000UL;

const float FILTER_ALPHA = 0.98f;
const uint8_t MPU_ADDR = 0x68;

// MPU-6050 readings
int16_t axRaw, ayRaw, azRaw;
int16_t gxRaw, gyRaw, gzRaw;

float pitchDeg = 0.0f;
float gyroZOffset = 0.0f;
float yawTurnDeg = 0.0f;

unsigned long lastImuUs = 0;
unsigned long lastLcdMs = 0;

// Motor control
void setMotors(int left, int right) {
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  digitalWrite(IN1, left >= 0 ? HIGH : LOW);
  digitalWrite(IN2, left >= 0 ? LOW : HIGH);
  digitalWrite(IN3, right >= 0 ? HIGH : LOW);
  digitalWrite(IN4, right >= 0 ? LOW : HIGH);

  analogWrite(PIN_ENA, abs(left));
  analogWrite(PIN_ENB, abs(right));
}

void stopCar() {
  analogWrite(PIN_ENA, 0);
  analogWrite(PIN_ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void driveForward() {
  setMotors(CLIMB_LEFT_SPEED, CLIMB_RIGHT_SPEED);
}

void rotateRight() {
  setMotors(TURN_SPEED, -TURN_SPEED);
}

// MPU-6050 register access
void writeMpuRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool readMpuRaw() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) {
    return false;
  }

  axRaw = (Wire.read() << 8) | Wire.read();
  ayRaw = (Wire.read() << 8) | Wire.read();
  azRaw = (Wire.read() << 8) | Wire.read();

  Wire.read();
  Wire.read();  // Temperature, unused

  gxRaw = (Wire.read() << 8) | Wire.read();
  gyRaw = (Wire.read() << 8) | Wire.read();
  gzRaw = (Wire.read() << 8) | Wire.read();

  return true;
}

// Accelerometer pitch calculation from the report
float calculateAccelerometerPitch() {
  float ax = (float)axRaw;
  float ay = (float)ayRaw;
  float az = (float)azRaw;

  return atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / PI;
}

// Calibrate Z-axis gyro offset while the car is stationary
void calibrateGyroZ() {
  const int samples = 500;
  long total = 0;

  stopCar();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Keep car still");

  for (int i = 0; i < samples; i++) {
    if (readMpuRaw()) {
      total += gzRaw;
    }
    delay(3);
  }

  gyroZOffset = (float)total / samples;
}

// Update pitch with complementary filter and integrate yaw rotation
bool updateImu() {
  if (!readMpuRaw()) {
    return false;
  }

  unsigned long nowUs = micros();
  float dt = (nowUs - lastImuUs) / 1000000.0f;
  lastImuUs = nowUs;

  if (dt <= 0.0f || dt > 0.1f) {
    return true;
  }

  // MPU-6050 default sensitivity at +/-250 degrees/second
  float gyroXRate = gxRaw / 131.0f;
  float gyroZRate = (gzRaw - gyroZOffset) / 131.0f;

  float accelPitch = calculateAccelerometerPitch();

  pitchDeg = FILTER_ALPHA * (pitchDeg + gyroXRate * dt)
           + (1.0f - FILTER_ALPHA) * accelPitch;

  yawTurnDeg += gyroZRate * dt;

  return true;
}

void showRampAngle() {
  lcd.setCursor(0, 0);
  lcd.print("Ramp angle:     ");

  lcd.setCursor(0, 1);
  lcd.print(pitchDeg, 1);
  lcd.print((char)223);
  lcd.print("                ");
}

void setup() {
  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_ENB, OUTPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopCar();

  // Initialise I2C and LCD
  Wire.begin();
  lcd.init();
  lcd.backlight();

  // Wake MPU-6050 and select +/-250 dps, +/-2g ranges
  writeMpuRegister(0x6B, 0x00);
  writeMpuRegister(0x1B, 0x00);
  writeMpuRegister(0x1C, 0x00);

  delay(300);
  calibrateGyroZ();

  if (readMpuRaw()) {
    pitchDeg = calculateAccelerometerPitch();
  }

  lastImuUs = micros();

  // Stage 1: climb the ramp
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Ramp climbing");

  driveForward();
  delay(CLIMB_TIME_MS);

  // Stage 2: stop on the ramp plane
  stopCar();
  delay(300);

  // Allow the IMU reading to settle
  for (int i = 0; i < 100; i++) {
    updateImu();
    delay(5);
  }

  lcd.clear();
  showRampAngle();
  delay(1000);

  // Stage 3: rotate approximately 360 degrees
  yawTurnDeg = 0.0f;
  lastImuUs = micros();

  unsigned long turnStart = millis();

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Rotating 360");

  while (fabs(yawTurnDeg) < TARGET_TURN_DEG &&
         millis() - turnStart < TURN_TIMEOUT_MS) {

    if (!updateImu()) {
      stopCar();
      lcd.setCursor(0, 1);
      lcd.print("MPU read error");

      while (true) {
        delay(100);
      }
    }

    rotateRight();

    if (millis() - lastLcdMs >= 150) {
      lastLcdMs = millis();

      lcd.setCursor(0, 1);
      lcd.print("Turn:");
      lcd.print(fabs(yawTurnDeg), 0);
      lcd.print((char)223);
      lcd.print("     ");
    }
  }

  // Stage 4: stop and display the measured ramp angle
  stopCar();
  delay(250);

  for (int i = 0; i < 50; i++) {
    updateImu();
    delay(5);
  }

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Ramp angle:");

  lcd.setCursor(0, 1);
  lcd.print(pitchDeg, 1);
  lcd.print((char)223);
  lcd.print("  360 done");
}

void loop() {
  stopCar();
}
