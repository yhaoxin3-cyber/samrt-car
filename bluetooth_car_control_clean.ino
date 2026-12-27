#include <SoftwareSerial.h>

SoftwareSerial BT(10, A0);

#define LEFT_PWM 3
#define LEFT_IN1 A3
#define LEFT_IN2 13
#define RIGHT_PWM 11
#define RIGHT_IN1 A1
#define RIGHT_IN2 A2

const bool LEFT_FORWARD_HIGH = false;
const bool RIGHT_FORWARD_HIGH = true;

const int STRAIGHT_LEFT = 60;
const int STRAIGHT_RIGHT = 55;
int turnSpeed = 150;
unsigned long lastCmdMs = 0;
const unsigned long TIMEOUT_MS = 500;

void stopAll();
void driveLeft(int cmd);
void driveRight(int cmd);

void setup() {
  pinMode(LEFT_PWM, OUTPUT);
  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);
  stopAll();

  BT.begin(9600);
}

void loop() {
  if (BT.available()) {
    char cmd = BT.read();
    lastCmdMs = millis();

    if (cmd == 'F') {
      driveLeft(STRAIGHT_LEFT);
      driveRight(STRAIGHT_RIGHT);
    } else if (cmd == 'B') {
      driveLeft(-turnSpeed);
      driveRight(-turnSpeed);
    } else if (cmd == 'L') {
      driveLeft(-turnSpeed);
      driveRight(turnSpeed);
    } else if (cmd == 'R') {
      driveLeft(turnSpeed);
      driveRight(-turnSpeed);
    } else if (cmd == 'S' || cmd == '0') {
      stopAll();
    } else if (cmd == '+') {
      turnSpeed = min(turnSpeed + 20, 255);
    } else if (cmd == '-') {
      turnSpeed = max(turnSpeed - 20, 60);
    }
  }

  if (millis() - lastCmdMs > TIMEOUT_MS) {
    stopAll();
  }
}

void stopAll() {
  analogWrite(LEFT_PWM, 0);
  analogWrite(RIGHT_PWM, 0);
  digitalWrite(LEFT_IN1, LOW);
  digitalWrite(LEFT_IN2, LOW);
  digitalWrite(RIGHT_IN1, LOW);
  digitalWrite(RIGHT_IN2, LOW);
}

void driveLeft(int cmd) {
  cmd = constrain(cmd, -255, 255);
  if (cmd == 0) {
    analogWrite(LEFT_PWM, 0);
    digitalWrite(LEFT_IN1, LOW);
    digitalWrite(LEFT_IN2, LOW);
    return;
  }

  int dir = cmd > 0 ? 1 : -1;
  bool firstHigh = (dir > 0) ? LEFT_FORWARD_HIGH : !LEFT_FORWARD_HIGH;
  digitalWrite(LEFT_IN1, firstHigh ? HIGH : LOW);
  digitalWrite(LEFT_IN2, firstHigh ? LOW : HIGH);
  analogWrite(LEFT_PWM, abs(cmd));
}

void driveRight(int cmd) {
  cmd = constrain(cmd, -255, 255);
  if (cmd == 0) {
    analogWrite(RIGHT_PWM, 0);
    digitalWrite(RIGHT_IN1, LOW);
    digitalWrite(RIGHT_IN2, LOW);
    return;
  }

  int dir = cmd > 0 ? 1 : -1;
  bool firstHigh = (dir > 0) ? RIGHT_FORWARD_HIGH : !RIGHT_FORWARD_HIGH;
  digitalWrite(RIGHT_IN1, firstHigh ? HIGH : LOW);
  digitalWrite(RIGHT_IN2, firstHigh ? LOW : HIGH);
  analogWrite(RIGHT_PWM, abs(cmd));
}
