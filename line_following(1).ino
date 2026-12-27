#include <Arduino.h>
#define PIN_ENA 3
#define PIN_ENB A5
#define IN1 2
#define IN2 A1
#define IN3 A2
#define IN4 A3

#define L_SEN 4
#define MID A4
#define R_SEN 7

#define BASE_A 90
#define BASE_B 190
#define SOFT 35
#define HARD -60
#define LOST_MS 3000
#define ON_LINE HIGH
#define USE_LEFT 1

int speedB = 0;
int lastSide = 0;
unsigned long lostSince = 0;

void servicePwmB(void)
{
  if (speedB <= 0)
  {
    digitalWrite(PIN_ENB, LOW);
  }
  else if (speedB >= 255)
  {
    digitalWrite(PIN_ENB, HIGH);
  }
  else
  {
    int phase = (int)((micros() >> 3) & 255);
    digitalWrite(PIN_ENB, phase < speedB ? HIGH : LOW);
  }
}

void drive(int a, int b)
{
  int pa = constrain(a * BASE_A / 100, -255, 255);
  int pb = constrain(b * BASE_B / 100, -255, 255);

  digitalWrite(IN1, pa >= 0 ? HIGH : LOW);
  digitalWrite(IN2, pa >= 0 ? LOW : HIGH);
  digitalWrite(IN3, pb >= 0 ? HIGH : LOW);
  digitalWrite(IN4, pb >= 0 ? LOW : HIGH);

  analogWrite(PIN_ENA, abs(pa));
  speedB = abs(pb);
  servicePwmB();
}

void stopCar(void)
{
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(PIN_ENA, 0);
  speedB = 0;
  digitalWrite(PIN_ENB, LOW);
}

void goStraight(void)     { drive(100, 100); }
void turnLeftSoft(void)   { drive(SOFT, 100); }
void turnRightSoft(void)  { drive(100, SOFT); }
void turnLeftHard(void)   { drive(HARD, 100); }
void turnRightHard(void)  { drive(100, HARD); }

void setup(void)
{
  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(L_SEN, INPUT);
  pinMode(MID, INPUT);
  pinMode(R_SEN, INPUT);
  Serial.begin(9600);
  stopCar();
}

void loop(void)
{
  servicePwmB();

  int L = digitalRead(L_SEN);
  int M = digitalRead(MID);
  int R = digitalRead(R_SEN);

  bool onL = USE_LEFT && (L == ON_LINE);
  bool onM = (M == ON_LINE);
  bool onR = (R == ON_LINE);

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 200)
  {
    lastPrint = millis();
    Serial.print("L:");
    Serial.print(L);
    Serial.print(" M:");
    Serial.print(M);
    Serial.print(" R:");
    Serial.println(R);
  }

  if (onL || onM || onR)
  {
    lostSince = 0;
    if (onR && !onL)             { lastSide = 1; }
    else if (onL && !onR)        { lastSide = -1; }
    else if (onM && !onL && !onR){ lastSide = 0; }

    if (onM && !onL && !onR)      { goStraight(); }
    else if (onM && onR && !onL)  { turnRightSoft(); }
    else if (onM && onL && !onR)  { turnLeftSoft(); }
    else if (onR && !onM && !onL) { turnRightHard(); }
    else if (onL && !onM && !onR) { turnLeftHard(); }
    else                          { goStraight(); }
  }
  else
  {
    if (lostSince == 0) { lostSince = millis(); }

    if (millis() - lostSince > LOST_MS) { stopCar(); }
    else if (lastSide > 0)              { turnRightHard(); }
    else if (lastSide < 0 || !USE_LEFT) { turnLeftHard(); }
    else                                { goStraight(); }
  }
}
