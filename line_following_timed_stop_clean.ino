#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

#define SENSOR_LEFT   12
#define SENSOR_RIGHT  2

#define LEFT_PWM   3
#define LEFT_IN1   A3
#define LEFT_IN2   13
#define RIGHT_PWM  11
#define RIGHT_IN1  A1
#define RIGHT_IN2  A2

const bool LEFT_FORWARD_HIGH  = false;
const bool RIGHT_FORWARD_HIGH = true;

const int STRAIGHT_LEFT  = 60;
const int STRAIGHT_RIGHT = 55;

const int OUTER_SPEED    = 160;
const int INNER_SPEED    = 150;
const int SEARCH_SPEED   = 140;

const unsigned long TURN_HOLD_MS = 100;
const unsigned long LOST_MS = 60000;
const unsigned long SEARCH_MAX_MS = 1500;
const unsigned long IGNORE_START_MS = 1000;
const unsigned long STOP_CONFIRM_MS = 60;
const unsigned long CORNER_GUARD_MS = 300;
const unsigned long FINISH_LONG_MS  = 60000;

const float V_CM_PER_S = 19.0;

const float STOP_AT_CM = 270.0;
const unsigned long STOP_HOLD_MS = 3000;
bool stopDone = false;
bool holding = false;
unsigned long holdStart = 0;
unsigned long pausedTotal = 0;
const unsigned long LCD_MS = 200;

unsigned long startTime;
unsigned long bothBlackSince = 0;
unsigned long bothWhiteSince = 0;
unsigned long bbMax = 0;
bool finished = false;
int lastTurn = 0;
unsigned long lastTurnTime = 0;
unsigned long lastLcd = 0;

void stopAll();
void showFinal(unsigned long ms);
void driveLeft(int cmd);
void driveRight(int cmd);

void setup() {
  pinMode(LEFT_PWM, OUTPUT);
  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);
  pinMode(SENSOR_LEFT, INPUT);
  pinMode(SENSOR_RIGHT, INPUT);
  stopAll();

  lcd.begin(16, 2);
  lcd.print("Line Following");
  delay(2000);
  lcd.clear();
  startTime = millis();
}

void loop() {
  if (finished) {
    stopAll();
    return;
  }

  unsigned long now = millis();
  unsigned long driveMs = now - startTime - pausedTotal;

  if (holding) {
    stopAll();
    if (now - holdStart >= STOP_HOLD_MS) {
      holding = false;
      stopDone = true;
      pausedTotal += now - holdStart;
      bothBlackSince = 0;
      bothWhiteSince = 0;
      lcd.clear();
    }
    return;
  }
  if (!stopDone && V_CM_PER_S * driveMs / 1000.0 >= STOP_AT_CM) {
    holding = true;
    holdStart = now;
    stopAll();
    lcd.clear();
    lcd.print("STOP 3s T:");
    lcd.print(driveMs / 1000.0, 1);
    lcd.print("s");
    lcd.setCursor(0, 1);
    lcd.print("D:");
    lcd.print(V_CM_PER_S * driveMs / 1000.0, 1);
    lcd.print("cm");
    return;
  }

  int leftSig  = digitalRead(SENSOR_LEFT);
  int rightSig = digitalRead(SENSOR_RIGHT);

  if (leftSig == HIGH && rightSig == HIGH) {
    if (bothWhiteSince == 0) bothWhiteSince = now;
  } else {
    bothWhiteSince = 0;
  }

  int leftCmd;
  int rightCmd;
  char mode;

  if (leftSig == LOW && rightSig == LOW) {
    if (bothBlackSince == 0) bothBlackSince = now;
    unsigned long bbDur = now - bothBlackSince;
    bool recentTurn = (lastTurn != 0 && now - lastTurnTime < CORNER_GUARD_MS);
    bool finishOK = (now - startTime > IGNORE_START_MS) &&
                    ((!recentTurn && bbDur >= STOP_CONFIRM_MS) ||
                     bbDur >= FINISH_LONG_MS);

    if (finishOK) {
      stopAll();
      finished = true;
      showFinal(driveMs);
      return;
    } else if (recentTurn) {

      if (lastTurn == 1) { leftCmd = -INNER_SPEED; rightCmd = OUTER_SPEED; }
      else               { leftCmd = OUTER_SPEED;  rightCmd = -INNER_SPEED; }
      mode = 'C';
    } else {

      leftCmd = STRAIGHT_LEFT;
      rightCmd = STRAIGHT_RIGHT;
      mode = 'S';
    }
  }
  else {

    if (bothBlackSince != 0) {
      unsigned long d = now - bothBlackSince;
      if (d > bbMax) bbMax = d;
      bothBlackSince = 0;
    }

    if (leftSig == LOW) {

      leftCmd = -INNER_SPEED;
      rightCmd = OUTER_SPEED;
      lastTurn = 1;
      lastTurnTime = now;
      mode = 'L';
    }
    else if (rightSig == LOW) {

      leftCmd = OUTER_SPEED;
      rightCmd = -INNER_SPEED;
      lastTurn = 2;
      lastTurnTime = now;
      mode = 'R';
    }
    else {

      unsigned long whiteDur = now - bothWhiteSince;
      if (lastTurn != 0 && now - lastTurnTime < TURN_HOLD_MS) {
        if (lastTurn == 1) { leftCmd = -INNER_SPEED; rightCmd = OUTER_SPEED; }
        else               { leftCmd = OUTER_SPEED;  rightCmd = -INNER_SPEED; }
        mode = 'H';
      } else if (lastTurn != 0 && whiteDur >= LOST_MS) {
        if (whiteDur - LOST_MS < SEARCH_MAX_MS) {
          if (lastTurn == 1) { leftCmd = -SEARCH_SPEED; rightCmd = SEARCH_SPEED; }
          else               { leftCmd = SEARCH_SPEED;  rightCmd = -SEARCH_SPEED; }
          mode = 'F';
        } else {
          leftCmd = 0;
          rightCmd = 0;
          mode = 'X';
        }
      } else {

        leftCmd = STRAIGHT_LEFT;
        rightCmd = STRAIGHT_RIGHT;
        mode = 'S';
      }
    }
  }

  driveLeft(leftCmd);
  driveRight(rightCmd);

  if (now - lastLcd >= LCD_MS) {
    lastLcd = now;
    float t = driveMs / 1000.0;
    lcd.setCursor(0, 0);
    lcd.print("T:");
    lcd.print(t, 1);
    lcd.print("s  M:");
    lcd.print(mode);
    lcd.print("   ");

    lcd.setCursor(0, 1);
    lcd.print("D:");
    lcd.print(V_CM_PER_S * t, 1);
    lcd.print("cm B");
    lcd.print(bbMax);
    lcd.print("    ");
  }
}

void showFinal(unsigned long ms) {
  float t = ms / 1000.0;
  lcd.clear();
  lcd.print("END T:");
  lcd.print(t, 1);
  lcd.print("s");
  lcd.setCursor(0, 1);
  lcd.print("D:");
  lcd.print(V_CM_PER_S * t, 1);
  lcd.print("cm B");
  lcd.print(bbMax);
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

void stopAll() {
  analogWrite(LEFT_PWM, 0);
  analogWrite(RIGHT_PWM, 0);
  digitalWrite(LEFT_IN1, LOW);
  digitalWrite(LEFT_IN2, LOW);
  digitalWrite(RIGHT_IN1, LOW);
  digitalWrite(RIGHT_IN2, LOW);
}
