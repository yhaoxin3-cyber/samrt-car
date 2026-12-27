/*
  Project: Autonomous Robot Car - Obstacle Avoidance
  Controller: Arduino Uno R3
  Sensor: HC-SR04 ultrasonic sensor
  Motor driver: H-bridge

  Report-based settings:
  - Obstacle trigger distance: 15 cm
  - Motor pins: ENA=D3, ENB=A5, IN1=D2, IN2=A1, IN3=A2, IN4=A3

  The report does not record the HC-SR04 TRIG/ECHO pin numbers.
  D8 and D9 are provisional assignments. Change them to match the
  actual wiring before uploading.

  Upload and run this task separately from the line-following program.
*/

#include <Arduino.h>

// Motor driver pins
const uint8_t PIN_ENA = 3;
const uint8_t PIN_ENB = A5;   // Software PWM
const uint8_t IN1 = 2;
const uint8_t IN2 = A1;
const uint8_t IN3 = A2;
const uint8_t IN4 = A3;

// HC-SR04 pins (confirm against actual wiring)
const uint8_t TRIG_PIN = 8;
const uint8_t ECHO_PIN = 9;

// Adjustable parameters
const int LEFT_SPEED = 90;
const int RIGHT_SPEED = 190;
const int TURN_SPEED = 150;
const int REVERSE_SPEED = 130;

const float OBSTACLE_DISTANCE_CM = 15.0;
const unsigned long ECHO_TIMEOUT_US = 25000UL;

const unsigned long REVERSE_TIME_MS = 300;
const unsigned long TURN_TIME_MS = 500;
const unsigned long CLEAR_FORWARD_MS = 350;
const unsigned long SENSOR_INTERVAL_MS = 60;

int speedB = 0;

// Software PWM for ENB (A5)
void servicePwmB() {
  if (speedB <= 0) {
    digitalWrite(PIN_ENB, LOW);
  } else if (speedB >= 255) {
    digitalWrite(PIN_ENB, HIGH);
  } else {
    uint8_t phase = (uint8_t)((micros() >> 3) & 0xFF);
    digitalWrite(PIN_ENB, phase < speedB ? HIGH : LOW);
  }
}

// Motor control: positive = forward, negative = reverse
void setMotors(int left, int right) {
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  digitalWrite(IN1, left >= 0 ? HIGH : LOW);
  digitalWrite(IN2, left >= 0 ? LOW : HIGH);
  digitalWrite(IN3, right >= 0 ? HIGH : LOW);
  digitalWrite(IN4, right >= 0 ? LOW : HIGH);

  analogWrite(PIN_ENA, abs(left));
  speedB = abs(right);
  servicePwmB();
}

void stopCar() {
  analogWrite(PIN_ENA, 0);
  speedB = 0;
  digitalWrite(PIN_ENB, LOW);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void forward() {
  setMotors(LEFT_SPEED, RIGHT_SPEED);
}

void reverseCar() {
  setMotors(-REVERSE_SPEED, -REVERSE_SPEED);
}

void turnRight() {
  setMotors(TURN_SPEED, -TURN_SPEED);
}

// Read distance from HC-SR04
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long echoTime = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);

  if (echoTime == 0) {
    return 999.0;
  }

  return echoTime * 0.017f;
}

// Avoidance sequence
void avoidObstacle() {
  stopCar();
  delay(120);

  reverseCar();
  delay(REVERSE_TIME_MS);

  stopCar();
  delay(100);

  turnRight();
  delay(TURN_TIME_MS);

  stopCar();
  delay(100);

  forward();
  delay(CLEAR_FORWARD_MS);

  stopCar();
  delay(100);
}

void setup() {
  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_ENB, OUTPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  Serial.begin(9600);
  stopCar();
}

void loop() {
  servicePwmB();

  float distanceCm = readDistanceCm();

  Serial.print("Distance: ");
  Serial.print(distanceCm);
  Serial.println(" cm");

  if (distanceCm <= OBSTACLE_DISTANCE_CM) {
    avoidObstacle();
  } else {
    forward();
  }

  delay(SENSOR_INTERVAL_MS);
}
