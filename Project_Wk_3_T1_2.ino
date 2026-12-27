// Project Week 3 - Ramp and 360

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

const float TARGET_CM = 60.0;
const unsigned long PAUSE_MS = 3000;
const unsigned long TOP_STOP_MS = 4000;
const unsigned long FLAT_RUN_MS = 1500;
const unsigned long AFTER_CLIMB_FLAT_MS = 200;
const float STOP_EARLY_CM = 0.0;

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);
const uint8_t PIN_BTN = A0;
const uint8_t PIN_IR_R = A1;
const uint8_t PIN_IR_L = A2;
const uint8_t PIN_IR_C = A3;
const uint8_t IN1 = 11;
const uint8_t IN2 = 13;
const uint8_t IN3 = 3;
const uint8_t IN4 = 1;
const uint8_t PIN_ENC = 2;

#define USE_IR 1

const int BASE_SPEED = 130;
const int CLIMB_SPEED_INIT = 245;
const int CLIMB_SPEED = 255;
const unsigned long CLIMB_BOOST_MS = 2000;
const unsigned long CLIMB_RAMP_MS = 500;
const int DOWN_SPEED = 120;
const int STEER1 = 35;
const int STEER2 = 80;
const int LOST_SPIN = 120;
const int MAX_REV = 150;
const unsigned long LOST_DEBOUNCE_MS = 40;
const unsigned long SWEEP_BASE_MS = 125;
const unsigned long SWEEP_MAX_MS = 750;

const float WHEEL_D_CM = 6.5;
const int PPR = 20;
const float DIST_CAL = 1.1;
const float CM_PER_PULSE = 3.14159265 * WHEEL_D_CM / PPR * DIST_CAL;

#define SPIN_METHOD 1
const int SPIN_PWM = 180;
const float SPIN_EARLY_DEG = 8.0;
const float TRACK_W_CM = 13.0;
const float SLIP_K = 1.0;
const unsigned int SPIN360_PULSES =
  (unsigned int)(TRACK_W_CM * SLIP_K / WHEEL_D_CM * PPR + 0.5);
const unsigned int SPIN_EARLY_PULSES = 2;
const unsigned long SPIN_TIMEOUT_MS = 4000;

const uint8_t MPU_ADDR = 0x68;
#define FWD_AXIS 0
#define UP_AXIS 2
const int PITCH_SIGN = 1;

const float RAMP_ENTER_DEG = 18.0;
const float RAMP_FLAT_DEG = 4.0;
const unsigned long MIN_CLIMB_MS = 500;
const unsigned long CLIMB_TIMEOUT_MS = 5500;
const unsigned long DESC_TIMEOUT_MS = 5000;

const int DIST_SHOW_SINCE_RAMP = 0;

volatile unsigned long encTotal = 0;
volatile unsigned long distPulses = 0;
volatile bool encFwd = true;
volatile bool distEnable = true;
unsigned long segStart = 0;

bool mpuOK = false;
float acc[3] = { 0, 0, 0 };
float gyr[3] = { 0, 0, 0 };
float gyroBias[3] = { 0, 0, 0 };
int16_t rawG[3] = { 0, 0, 0 };
float pitchZero = 0, pitchF = 0;

char lcdCache[2][17] = { "", "" };

enum Btn { BTN_NONE,
           BTN_RIGHT,
           BTN_UP,
           BTN_DOWN,
           BTN_LEFT,
           BTN_SELECT };
enum AppState { S_MENU,
                S_READY,
                S_RUN };
AppState appState = S_MENU;
uint8_t mode = 1;

void lcdLine(uint8_t row, const char *s);
void lcdClearAll();
uint8_t readBtn();
uint8_t btnEdge();
void isrEnc();
unsigned long getDistPulses();
unsigned long getEncTotal();
float distTotalCm();
float distSegCm();
void resetCounters();
void driveLeft(int v);
void driveRight(int v);
void setMotor(int l, int r);
void stopMotors();
void resetLineFollow();
void readIR(bool &l, bool &c, bool &r);
void lineDrive(int l, int r);
bool followLine(int base);
bool mpuWrite(uint8_t reg, uint8_t val);
bool mpuInit();
bool mpuRead();
float pitchRawDeg();
void updateIMU();
void calibrateIMU();
void spinGyro(float deg);
void spinEncoder(float deg);
void spinDegrees(float deg);
void driveCm(float cm, int speed);

void lcdLine(uint8_t row, const char *s) {
  char buf[17];
  uint8_t i = 0;
  while (i < 16 && s[i]) {
    buf[i] = s[i];
    i++;
  }
  while (i < 16) buf[i++] = ' ';
  buf[16] = 0;
  if (strcmp(buf, lcdCache[row]) != 0) {
    lcd.setCursor(0, row);
    lcd.print(buf);
    strcpy(lcdCache[row], buf);
  }
}

void lcdClearAll() {
  lcd.clear();
  lcdCache[0][0] = 0;
  lcdCache[1][0] = 0;
}

void fmt1(char *out, float v) {
  dtostrf(v, 1, 1, out);
}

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

void isrEnc() {
  encTotal++;
  if (distEnable && encFwd) distPulses++;
}

unsigned long getDistPulses() {
  noInterrupts();
  unsigned long p = distPulses;
  interrupts();
  return p;
}

unsigned long getEncTotal() {
  noInterrupts();
  unsigned long p = encTotal;
  interrupts();
  return p;
}

float distTotalCm() {
  return getDistPulses() * CM_PER_PULSE;
}
float distSegCm() {
  return (getDistPulses() - segStart) * CM_PER_PULSE;
}

void resetCounters() {
  noInterrupts();
  distPulses = 0;
  encTotal = 0;
  interrupts();
  segStart = 0;
}

void driveLeft(int v) {
  v = constrain(v, -255, 255);
  if (v >= 0) {
    digitalWrite(IN2, LOW);
    analogWrite(IN1, v);
    encFwd = true;
  } else {
    digitalWrite(IN2, HIGH);
    analogWrite(IN1, 255 + v);
    encFwd = false;
  }
}

void driveRight(int v) {
  v = constrain(v, -255, 255);
  if (v >= 0) {
    digitalWrite(IN4, LOW);
    analogWrite(IN3, v);
  } else {
    digitalWrite(IN4, HIGH);
    analogWrite(IN3, 255 + v);
  }
}

void setMotor(int l, int r) {
  driveLeft(l);
  driveRight(r);
}

void stopMotors() {
  analogWrite(IN1, 0);
  analogWrite(IN3, 0);
  digitalWrite(IN2, LOW);
  digitalWrite(IN4, LOW);
  encFwd = true;
}

int8_t lastDir = 0;
bool lineSeen = false;
bool lostActive = false;
bool sweepActive = false;
unsigned long lostSince = 0, sweepStart = 0, sweepLen = 0;
int8_t sweepDir = -1;
int lastL = 0, lastR = 0;

void resetLineFollow() {
  lastDir = 0;
  lineSeen = lostActive = sweepActive = false;
  lastL = lastR = 0;
  distEnable = true;
}

void readIR(bool &l, bool &c, bool &r) {
  l = (digitalRead(PIN_IR_L) == HIGH);
  c = (digitalRead(PIN_IR_C) == HIGH);
  r = (digitalRead(PIN_IR_R) == HIGH);
}

void lineDrive(int l, int r) {
  lastL = l;
  lastR = r;
  setMotor(l, r);
}

bool followLine(int base) {
#if !USE_IR
  setMotor(base, base);
  return false;
#endif
  bool l, c, r;
  readIR(l, c, r);

  if (!l && c && !r) {
    stopMotors();
    distEnable = true;
    return true;
  }

  if (l && !c && r) {
    unsigned long now = millis();
    if (!lineSeen) {
      lineDrive(base, base);
      return false;
    }
    if (!lostActive) {
      lostActive = true;
      lostSince = now;
    }
    if (now - lostSince < LOST_DEBOUNCE_MS) {
      setMotor(lastL, lastR);
      return false;
    }
    if (!sweepActive) {
      sweepActive = true;
      sweepDir = (lastDir > 0) ? 1 : -1;
      sweepStart = now;
      sweepLen = (sweepDir > 0) ? (unsigned long)(SWEEP_BASE_MS * 1.5) : SWEEP_BASE_MS;
      distEnable = false;
    } else if (now - sweepStart >= sweepLen) {
      sweepDir = -sweepDir;
      sweepStart = now;
      unsigned long nextLen = min(sweepLen + SWEEP_BASE_MS, SWEEP_MAX_MS);
      sweepLen = (sweepDir > 0) ? min((unsigned long)(nextLen * 1.5), SWEEP_MAX_MS + 300UL) : nextLen;
    }
    if (sweepDir < 0) setMotor(-LOST_SPIN, LOST_SPIN);
    else setMotor(LOST_SPIN, -LOST_SPIN);
    return false;
  }

  lineSeen = true;
  lostActive = false;
  if (sweepActive) {
    sweepActive = false;
    distEnable = true;
  }

  if (l && c && r) {
    lineDrive(base, base);
    return false;
  }

  int steer = 0;
  if (!l && !c && r) {
    steer = STEER2;
    lastDir = 1;
  } else if (l && !c && !r) {
    steer = -STEER2;
    lastDir = -1;
  } else if (!l && c && r) {
    steer = -STEER1;
    lastDir = -1;
  } else if (l && c && !r) {
    steer = STEER1;
    lastDir = 1;
  } else {
    setMotor(lastL, lastR);
    return false;
  }

  int left = constrain(base + steer, -MAX_REV, 255);
  int right = constrain(base - steer, -MAX_REV, 255);
  lineDrive(left, right);
  return false;
}

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuInit() {
  Wire.begin();
  Wire.setClock(400000UL);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif
  if (!mpuWrite(0x6B, 0x00)) return false;
  mpuWrite(0x1C, 0x00);
  mpuWrite(0x1B, 0x08);
  mpuWrite(0x1A, 0x03);
  return true;
}

bool mpuRead() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14, (uint8_t) true) != 14)
    return false;
  int16_t v[7];
  for (uint8_t i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    v[i] = (int16_t)((hi << 8) | lo);
  }
  for (uint8_t k = 0; k < 3; k++) {
    acc[k] = v[k] / 16384.0;
    rawG[k] = v[4 + k];
    gyr[k] = (rawG[k] - gyroBias[k]) / 65.5;
  }
  return true;
}

float pitchRawDeg() {
  float f = acc[FWD_AXIS];
  float u = acc[UP_AXIS];
  float s = acc[3 - FWD_AXIS - UP_AXIS];
  return PITCH_SIGN * atan2(f, sqrt(s * s + u * u)) * 57.29578;
}

void updateIMU() {
  static unsigned long t = 0;
  if (millis() - t < 5) return;
  t = millis();
  if (mpuOK && mpuRead())
    pitchF += 0.6 * ((pitchRawDeg() - pitchZero) - pitchF);
}

void calibrateIMU() {
  if (!mpuOK) return;
  float sg[3] = { 0, 0, 0 };
  float sp = 0;
  int n = 0;
  int tries = 0;
  gyroBias[0] = gyroBias[1] = gyroBias[2] = 0;
  while (n < 200 && tries < 600) {
    tries++;
    if (mpuRead()) {
      for (uint8_t k = 0; k < 3; k++) sg[k] += rawG[k];
      sp += pitchRawDeg();
      n++;
    }
    delay(3);
  }
  if (n == 0) return;
  for (uint8_t k = 0; k < 3; k++) gyroBias[k] = sg[k] / n;
  pitchZero = sp / n;
  pitchF = 0;
}

void spinGyro(float deg) {
  float target = fabs(deg) - SPIN_EARLY_DEG;
  if (target < 5) target = 5;
  int dir = (deg >= 0) ? 1 : -1;
  distEnable = false;
  float yaw = 0;
  unsigned long t0 = millis();
  unsigned long tPrev = micros();
  setMotor(-dir * SPIN_PWM, dir * SPIN_PWM);
  while (fabs(yaw) < target && millis() - t0 < SPIN_TIMEOUT_MS) {
    unsigned long tn = micros();
    float dt = (tn - tPrev) * 1e-6;
    tPrev = tn;
    if (mpuRead()) yaw += gyr[UP_AXIS] * dt;
  }
  stopMotors();
  distEnable = true;
}

void spinEncoder(float deg) {
  unsigned long need = (unsigned long)(SPIN360_PULSES * fabs(deg) / 360.0 + 0.5);
  if (need > SPIN_EARLY_PULSES) need -= SPIN_EARLY_PULSES;
  int dir = (deg >= 0) ? 1 : -1;
  distEnable = false;
  unsigned long p0 = getEncTotal();
  unsigned long t0 = millis();
  setMotor(-dir * SPIN_PWM, dir * SPIN_PWM);
  while (getEncTotal() - p0 < need && millis() - t0 < SPIN_TIMEOUT_MS) {}
  stopMotors();
  distEnable = true;
}

void spinDegrees(float deg) {
#if SPIN_METHOD == 1
  if (mpuOK) {
    spinGyro(deg);
    return;
  }
#endif
  spinEncoder(deg);
}

void driveCm(float cm, int speed) {
  unsigned long p0 = getDistPulses();
  unsigned long need = (unsigned long)(cm / CM_PER_PULSE);
  unsigned long t0 = millis();
  setMotor(speed, speed);
  while (getDistPulses() - p0 < need && millis() - t0 < 5000) {}
  stopMotors();
}

enum Stage { ST_PRE,
             ST_CLIMB,
             ST_FLAT_GO,
             ST_TOP,
             ST_DOWN,
             ST_POST,
             ST_PAUSE,
             ST_FINAL,
             ST_DONE };
Stage stage = ST_PRE;
bool useRamp = true;
unsigned long tStart = 0, stageT = 0, cond1 = 0, cond2 = 0;
float rampSum = 0, rampAngle = 0, finalTime = 0, finalDist = 0;
unsigned int rampN = 0;
bool descended = false;

float elapsedS() {
  return (millis() - tStart) / 1000.0;
}

bool held(bool cond, unsigned long &since, unsigned long ms) {
  if (!cond) {
    since = 0;
    return false;
  }
  if (since == 0) since = millis() | 1UL;
  return millis() - since >= ms;
}

void lineModeUI(bool force) {
  static unsigned long last = 0;
  if (!force && millis() - last < 200) return;
  last = millis();
  char a[10], b[10], c[10], l0[20], l1[20];
  float t = (stage == ST_DONE) ? finalTime : elapsedS();
  float d = (stage == ST_DONE) ? finalDist
                               : (DIST_SHOW_SINCE_RAMP ? distSegCm() : distTotalCm());

  fmt1(a, t);
  fmt1(b, d);

  if (useRamp) {
    fmt1(c, rampAngle);
    snprintf(l0, sizeof l0, "T:%ss A:%s", a, c);
    snprintf(l1, sizeof l1, "Dist:%s cm", b);
  } else {
    snprintf(l0, sizeof l0, "Time:%s s", a);
    snprintf(l1, sizeof l1, "Dist:%s cm", b);
  }

  lcdLine(0, l0);
  lcdLine(1, l1);
}

void lineModeStart(bool ramp) {
  useRamp = ramp;
  resetCounters();
  resetLineFollow();
  cond1 = cond2 = 0;
  rampAngle = 0;
  descended = false;
  tStart = millis();
  stageT = tStart;
  stage = ramp ? ST_PRE : ST_POST;
  lcdClearAll();
  lineModeUI(true);
}

void lineModeStep() {
  unsigned long now = millis();
  bool endLine = false;

  if (useRamp) {
    updateIMU();
    switch (stage) {
      case ST_PRE:
        setMotor(BASE_SPEED, BASE_SPEED);
        if (held(pitchF > RAMP_ENTER_DEG, cond1, 150)) {
          stage = ST_CLIMB;
          stageT = now;
          rampSum = 0;
          rampN = 0;
          rampAngle = pitchF;
          cond1 = cond2 = 0;
        }
        break;
      case ST_CLIMB: {
        unsigned long dt = now - stageT;
        unsigned long runMs = now - tStart;
        int spd;
        if (runMs < CLIMB_BOOST_MS) {
          spd = CLIMB_SPEED_INIT;
        } else if (CLIMB_RAMP_MS > 0 && runMs < CLIMB_BOOST_MS + CLIMB_RAMP_MS) {
          spd = map(runMs - CLIMB_BOOST_MS, 0, CLIMB_RAMP_MS, CLIMB_SPEED_INIT, CLIMB_SPEED);
        } else {
          spd = CLIMB_SPEED;
        }
        setMotor(spd, spd);

        if (dt > 300 && pitchF > RAMP_ENTER_DEG * 0.8) {
          rampSum += pitchF;
          rampN++;
          rampAngle = rampSum / rampN;
        }
        if ((dt > MIN_CLIMB_MS && held(pitchF < RAMP_FLAT_DEG, cond2, 0))
            || dt > CLIMB_TIMEOUT_MS) {
          stage = ST_FLAT_GO; stageT = now; cond1 = cond2 = 0;
        }
        break;
      }
      case ST_FLAT_GO:
        setMotor(BASE_SPEED, BASE_SPEED);
        if (now - stageT >= AFTER_CLIMB_FLAT_MS) {
          stopMotors();
          stage = ST_TOP;
          stageT = now;
        }
        break;
      case ST_TOP:
        stopMotors();
        if (now - stageT >= TOP_STOP_MS) {
          lineModeUI(true);
          spinDegrees(360);
          stopMotors();
          finalTime = elapsedS();
          finalDist = distTotalCm();
          stage = ST_DONE;
          lineModeUI(true);
        }
        break;
      case ST_DONE:
        stopMotors();
        break;
      default:
        stopMotors();
        break;
    }
  } else {

    switch (stage) {
      case ST_POST:
        endLine = followLine(BASE_SPEED);
        if (distSegCm() >= TARGET_CM - STOP_EARLY_CM) {
          stopMotors();
          stage = ST_PAUSE;
          stageT = now;
          lineModeUI(true);
        }
        break;
      case ST_PAUSE:
        stopMotors();
        if (now - stageT >= PAUSE_MS) {
          stage = ST_FINAL;
        }
        break;
      case ST_FINAL:
        endLine = followLine(BASE_SPEED);
        break;
      case ST_DONE:
        stopMotors();
        break;
      default:
        stage = ST_POST;
        break;
    }
  }

  if (endLine && stage != ST_DONE) {
    stopMotors();
    finalTime = elapsedS();
    finalDist = distTotalCm();
    stage = ST_DONE;
    lineModeUI(true);
    return;
  }
  lineModeUI(false);
}

unsigned long testLastUi = 0;

void testStart() {
  stopMotors();
  lcdClearAll();
}

void testStep(uint8_t b) {
  unsigned long now = millis();
  if (b == BTN_UP) {
    setMotor(150, 150);
    delay(600);
    stopMotors();
  }
  if (b == BTN_DOWN) {
    setMotor(-150, -150);
    delay(600);
    stopMotors();
  }
  if (b == BTN_RIGHT) {
    setMotor(-SPIN_PWM, SPIN_PWM);
    delay(500);
    stopMotors();
  }
  if (b == BTN_SELECT) {
    lcdLine(0, "Calibrating...");
    calibrateIMU();
  }
  if (mpuOK) updateIMU();
  if (now - testLastUi >= 150) {
    testLastUi = now;
    bool l, c, r;
    readIR(l, c, r);
    char a[10], l0[20], l1[20];
    fmt1(a, pitchF);
    snprintf(l0, sizeof l0, "IR:%d%d%d P:%s", l, c, r, a);
    snprintf(l1, sizeof l1, "Enc:%lu", getEncTotal());
    lcdLine(0, l0);
    lcdLine(1, l1);
  }
}

const char *const MODE_NAME[3] = {
  "1 Ramp No-IR   ", "2 Line+Stop  I ", "3 Sensor test  "
};

void showMenu() {
  stopMotors();
  lcdClearAll();
  lcdLine(0, "Select mode:");
  lcdLine(1, MODE_NAME[mode - 1]);
  appState = S_MENU;
}

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(PIN_IR_L, INPUT);
  pinMode(PIN_IR_C, INPUT);
  pinMode(PIN_IR_R, INPUT);
  pinMode(PIN_ENC, INPUT);
  lcd.begin(16, 2);
  stopMotors();
  attachInterrupt(digitalPinToInterrupt(PIN_ENC), isrEnc, RISING);
  mpuOK = mpuInit();
  lcdLine(0, "EEEE1031 Week 3");
  lcdLine(1, mpuOK ? "MPU OK" : "MPU NOT FOUND");
  delay(1200);
  showMenu();
}

void loop() {
  uint8_t b = btnEdge();
  switch (appState) {
    case S_MENU:
      if (b == BTN_UP && mode > 1) {
        mode--;
        showMenu();
      }
      if (b == BTN_DOWN && mode < 3) {
        mode++;
        showMenu();
      }
      if (b == BTN_SELECT) {
        if (mode == 1 || mode == 2) {
          lcdClearAll();
          lcdLine(0, "Calibrating...");
          lcdLine(1, "keep car still");
          calibrateIMU();
          lcdClearAll();
          lcdLine(0, "Ready. SELECT=GO");
          lcdLine(1, "LEFT = menu");
          appState = S_READY;
        } else {
          testStart();
          appState = S_RUN;
        }
      }
      break;
    case S_READY:
      if (b == BTN_LEFT) showMenu();
      if (b == BTN_SELECT) {
        if (mode == 1) lineModeStart(true);
        else if (mode == 2) lineModeStart(false);
        appState = S_RUN;
      }
      break;
    case S_RUN:
      if (b == BTN_LEFT) {
        showMenu();
        break;
      }
      if (mode == 1 || mode == 2) lineModeStep();
      else testStep(b);
      break;
  }
}
