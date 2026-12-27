// Project Week 3 - Ultrasonic and Bluetooth

#include <Arduino.h>
#include <LiquidCrystal.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);
const uint8_t PIN_BTN = A0;
const uint8_t IN1 = 13;
const uint8_t IN2 = 11;
const uint8_t IN3 = A4;
const uint8_t IN4 = 3;
const uint8_t PIN_ENC_L = 2;
const uint8_t PIN_ENC_R = 12;
const uint8_t PIN_US_TRIG = A5;
const uint8_t PIN_US_ECHO = A3;

const bool FULL_SPEED_NO_PWM = true;
const int FULL_PWM = 255;
const int KS = 3;
const float WHEEL_D_CM = 6.5;
const int PPR = 20;
const float DIST_CAL = 1.00;
const float CM_PER_PULSE = 3.14159265 * WHEEL_D_CM / PPR * DIST_CAL;
const float TRACK_W_CM = 13.0;
const float SLIP_K = 1.5;
const unsigned int SPIN360_PULSES =
  (unsigned int)(TRACK_W_CM * SLIP_K / WHEEL_D_CM * PPR + 0.5);
const unsigned int SPIN_EARLY_PULSES = 1;

const float OBST_STOP_CM = 15.0;
const float OBST_CLEAR_CM = 19.0;
#define DETOUR_ENABLE 0

const unsigned long BT_TIMEOUT_MS = 0;
const float BT_STOP_CM = 12.0;

volatile unsigned long leftP = 0, rightP = 0;
volatile bool prevR = false;
unsigned long segL = 0, segR = 0;
char lcdCache[2][17] = {"", ""};
enum Btn { BTN_NONE, BTN_RIGHT, BTN_UP, BTN_DOWN, BTN_LEFT, BTN_SELECT };
enum AppState { S_MENU, S_READY, S_RUN };
AppState appState = S_MENU;
uint8_t mode = 1;

void lcdLine(uint8_t row, const char* s) {
  char buf[17];
  uint8_t i = 0;
  while (i < 16 && s[i]) { buf[i] = s[i]; i++; }
  while (i < 16) buf[i++] = ' ';
  buf[16] = 0;
  if (strcmp(buf, lcdCache[row]) != 0) {
    lcd.setCursor(0, row);
    lcd.print(buf);
    strcpy(lcdCache[row], buf);
  }
}
void lcdClearAll() { lcd.clear(); lcdCache[0][0] = 0; lcdCache[1][0] = 0; }

uint8_t readBtn() {
  int v = analogRead(PIN_BTN);
  if (v < 60) return BTN_RIGHT;
  if (v < 200) return BTN_UP;
  if (v < 400) return BTN_DOWN;
  if (v < 600) return BTN_LEFT;
  if (v < 800) return BTN_SELECT;
  return BTN_NONE;
}
uint8_t btnEdge() {
  static uint8_t last = BTN_NONE;
  static unsigned long t = 0;
  uint8_t b = readBtn();
  if (b != last && millis() - t > 40) {
    last = b;
    t = millis();
    if (b != BTN_NONE) return b;
  }
  return BTN_NONE;
}

void isrLeft() { leftP++; }
ISR(PCINT0_vect) {
  bool cur = (PINB & _BV(PB4)) != 0;
  if (cur && !prevR) rightP++;
  prevR = cur;
}
void getPulses(unsigned long &l, unsigned long &r) {
  noInterrupts(); l = leftP; r = rightP; interrupts();
}
unsigned long avgPulses() {
  unsigned long l, r; getPulses(l, r); return (l + r) / 2;
}
void segReset() { getPulses(segL, segR); }

void applyFullSingle(uint8_t fwdPin, uint8_t revPin, int cmd) {
  if (cmd > 0) {
    digitalWrite(revPin, LOW);
    digitalWrite(fwdPin, HIGH);
  } else if (cmd < 0) {
    digitalWrite(fwdPin, LOW);
    digitalWrite(revPin, HIGH);
  } else {
    digitalWrite(fwdPin, LOW);
    digitalWrite(revPin, LOW);
  }
}

void driveLeft(int v) {
  if (FULL_SPEED_NO_PWM) {
    int dir = (v > 0) ? 1 : ((v < 0) ? -1 : 0);
    applyFullSingle(IN1, IN2, dir);
    return;
  }
  v = constrain(v, -255, 255);
  if (v >= 0) { digitalWrite(IN2, LOW); analogWrite(IN1, v); }
  else { digitalWrite(IN2, HIGH); analogWrite(IN1, 255 + v); }
}

void driveRight(int v) {
  if (FULL_SPEED_NO_PWM) {
    int dir = (v > 0) ? 1 : ((v < 0) ? -1 : 0);
    applyFullSingle(IN3, IN4, dir);
    return;
  }
  v = constrain(v, -255, 255);
  if (v >= 0) { digitalWrite(IN4, LOW); analogWrite(IN3, v); }
  else { digitalWrite(IN4, HIGH); analogWrite(IN3, 255 + v); }
}

void setMotor(int l, int r) { driveLeft(l); driveRight(r); }

void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void driveStraightFull() {
  unsigned long l, r; getPulses(l, r);
  long diff = (long)(l - segL) - (long)(r - segR);
  long threshold = (KS > 0) ? max(2L, 12L / KS) : 4L;
  if (diff > threshold) {
    setMotor(0, FULL_PWM);
  } else if (diff < -threshold) {
    setMotor(FULL_PWM, 0);
  } else {
    setMotor(FULL_PWM, FULL_PWM);
  }
}

float readUsCm() {
  digitalWrite(PIN_US_TRIG, LOW);
  delayMicroseconds(4);
  digitalWrite(PIN_US_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_US_TRIG, LOW);
  unsigned long t = pulseIn(PIN_US_ECHO, HIGH, 8000UL);
  if (t == 0) return 999.0;
  return t * 0.0343 / 2.0;
}

void spinDegrees(float deg) {
  unsigned long need = (unsigned long)(SPIN360_PULSES * fabs(deg) / 360.0 + 0.5);
  if (need > SPIN_EARLY_PULSES) need -= SPIN_EARLY_PULSES;
  int dir = (deg >= 0) ? 1 : -1;
  unsigned long p0 = avgPulses(), t0 = millis();
  setMotor(-dir * FULL_PWM, dir * FULL_PWM);
  while (avgPulses() - p0 < need && millis() - t0 < 3000) {}
  stopMotors();
  delay(150);
}

float obstDist = 999;
uint8_t obstHit = 0;
bool obstStopped = false;
unsigned long obstLastUs = 0, obstLastUi = 0;

void obstacleStart() {
  obstDist = 999;
  obstHit = 0;
  obstStopped = false;
  segReset();
  lcdClearAll();
}

void obstacleStep() {
  unsigned long now = millis();
  if (now - obstLastUs >= 80) {
    obstLastUs = now;
    obstDist = readUsCm();
    if (obstDist < OBST_STOP_CM) {
      if (obstHit < 3) obstHit++;
    } else if (obstDist > OBST_CLEAR_CM) {
      obstHit = 0;
    }
  }

  if (obstHit >= 2) {
    if (!obstStopped) {
      segReset();
      obstStopped = true;
    }
    stopMotors();
  } else {
    if (obstStopped) {
      segReset();
      obstStopped = false;
    }
    driveStraightFull();
  }

  if (now - obstLastUi >= 150) {
    obstLastUi = now;
    char l0[20], l1[20];
    if (obstDist >= 999) snprintf(l0, sizeof l0, "Obstacle: none");
    else snprintf(l0, sizeof l0, "Obstacle:%dcm", (int)obstDist);
    snprintf(l1, sizeof l1, "%s (no turn)", obstStopped ? "STOP" : "GO");
    lcdLine(0, l0);
    lcdLine(1, l1);
  }
}

char btCmd = 'S';
unsigned long btLastCmd = 0, btLastUs = 0, btLastUi = 0;
float btDist = 999;
bool btBlocked = false;
bool lastBtBlocked = false;

void btStart() {
  while (Serial.available()) Serial.read();
  btCmd = 'S'; btDist = 999; btBlocked = false; lastBtBlocked = false;
  btLastCmd = millis();
  stopMotors();
  segReset();
  lcdClearAll();
  Serial.println("BT READY: S");
}

void btStep() {
  unsigned long now = millis();
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch >= 'a' && ch <= 'z') ch -= 32;
    switch (ch) {
      case 'F': case 'B': case 'L': case 'R':
      case 'G': case 'I': case 'H': case 'J': case 'S':
        btCmd = ch;
        btLastCmd = now;
        Serial.print("CMD:");
        Serial.println(btCmd);
        break;
      case 'Q':
      case '0': case '1': case '2': case '3': case '4':
      case '5': case '6': case '7': case '8': case '9':
        btLastCmd = now;
        Serial.print("ACK:");
        Serial.println(ch);
        break;
      default: break;
    }
  }
  if (BT_TIMEOUT_MS > 0 && now - btLastCmd > BT_TIMEOUT_MS && btCmd != 'S') {
    btCmd = 'S';
    Serial.println("TIMEOUT -> S");
  }
  bool fwd = (btCmd == 'F' || btCmd == 'G' || btCmd == 'I');
  if (fwd && now - btLastUs >= 120) { btLastUs = now; btDist = readUsCm(); }
  btBlocked = fwd && btDist < BT_STOP_CM;
  if (btBlocked && !lastBtBlocked) {
    Serial.print("BLOCKED:");
    Serial.print((int)btDist);
    Serial.println("cm");
  }
  lastBtBlocked = btBlocked;

  int s = FULL_PWM;
  if (btBlocked) stopMotors();
  else switch (btCmd) {
    case 'F': setMotor(s, s); break;
    case 'B': setMotor(-s, -s); break;
    case 'L': setMotor(-s, s); break;
    case 'R': setMotor(s, -s); break;
    case 'G': setMotor(0, s); break;
    case 'I': setMotor(s, 0); break;
    case 'H': setMotor(0, -s); break;
    case 'J': setMotor(-s, 0); break;
    default: stopMotors(); break;
  }
  if (!fwd) btDist = 999;
  if (now - btLastUi >= 150) {
    btLastUi = now;
    char l0[20], l1[20];
    snprintf(l0, sizeof l0, "BT cmd:%c FULL", btCmd);
    if (btBlocked) snprintf(l1, sizeof l1, "BLOCKED %dcm", (int)btDist);
    else snprintf(l1, sizeof l1, "Ready");
    lcdLine(0, l0);
    lcdLine(1, l1);
  }
}

unsigned long testLastUi = 0;
void testStep(uint8_t b) {
  if (b == BTN_UP) { setMotor(FULL_PWM, FULL_PWM); delay(400); stopMotors(); }
  if (b == BTN_DOWN) { setMotor(-FULL_PWM, -FULL_PWM); delay(400); stopMotors(); }
  if (b == BTN_RIGHT) { spinDegrees(90); }
  if (b == BTN_SELECT) { spinDegrees(-90); }
  unsigned long now = millis();
  if (now - testLastUi >= 150) {
    testLastUi = now;
    char l0[20], l1[20];
    float d = readUsCm();
    if (d >= 999) snprintf(l0, sizeof l0, "U:---");
    else snprintf(l0, sizeof l0, "U:%d cm", (int)d);
    unsigned long l, r; getPulses(l, r);
    snprintf(l1, sizeof l1, "L:%lu R:%lu", l, r);
    lcdLine(0, l0);
    lcdLine(1, l1);
  }
}

const char* const MODE_NAME[3] = { "1 Obstacle  III", "2 Bluetooth IV ", "3 Test         " };

void showMenu() {
  stopMotors();
  lcdClearAll();
  lcdLine(0, "Select mode:");
  lcdLine(1, MODE_NAME[mode - 1]);
  appState = S_MENU;
}

void setup() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(PIN_US_TRIG, OUTPUT);
  pinMode(PIN_US_ECHO, INPUT);
  pinMode(PIN_ENC_L, INPUT);
  pinMode(PIN_ENC_R, INPUT);
  lcd.begin(16, 2);
  Serial.begin(9600);
  stopMotors();
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L), isrLeft, RISING);
  prevR = digitalRead(PIN_ENC_R);
  PCICR |= _BV(PCIE0);
  PCMSK0 |= _BV(PCINT4);
  lcdLine(0, "Week 3: III + IV");
  delay(1000);
  showMenu();
}

void loop() {
  uint8_t b = btnEdge();
  switch (appState) {
    case S_MENU:
      if (b == BTN_UP && mode > 1) { mode--; showMenu(); }
      if (b == BTN_DOWN && mode < 3) { mode++; showMenu(); }
      if (b == BTN_SELECT) {
        if (mode == 1) {
          lcdClearAll();
          lcdLine(0, "Ready. SELECT=GO");
          lcdLine(1, "LEFT = menu");
          appState = S_READY;
        } else {
          if (mode == 2) btStart(); else { stopMotors(); lcdClearAll(); }
          appState = S_RUN;
        }
      }
      break;
    case S_READY:
      if (b == BTN_LEFT) showMenu();
      if (b == BTN_SELECT) { obstacleStart(); appState = S_RUN; }
      break;
    case S_RUN:
      if (b == BTN_LEFT) { showMenu(); break; }
      if (mode == 1) obstacleStep();
      else if (mode == 2) btStep();
      else testStep(b);
      break;
  }
}
