// Project Week 1 Challenge
#include <LiquidCrystal.h>

// LCD keypad shield
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

const int ENA = 3;
const int IN1 = 2;
const int IN2 = A2;
const int IN3 = A3;
const int IN4 = A4;
const int ENB = A5;

const int SPEED_LEFT = 200;
const int SPEED_RIGHT = 200;
const unsigned long RUN_TIME_MS = 10000UL;

enum State {WAITING, RUNNING, FINISHED};
State state = WAITING;
unsigned long startTime = 0;
unsigned long lastLcdUpdate = 0;

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);
  stopMotors();
  lcd.begin(16, 2);
  showReady ();
}

void loop() {
  if(state == WAITING){
    if (selectPressed()){
      startTime = millis();
      state = RUNNING;
      lcd.clear();
      lcd.print("Running...");
      driveForward ();
    }
  }
  else if (state == RUNNING){
    unsigned long elapsed = millis() - startTime;
    if(elapsed >= RUN_TIME_MS){
      stopMotors ();
      lcd.setCursor(0, 0);
      lcd.print("Finished! ");
      showTime (RUN_TIME_MS);
      state = FINISHED;

    }
    else if(millis() - lastLcdUpdate >= 100){
      lastLcdUpdate = millis();
      showTime(elapsed);
    }
  }
}
void driveForward(){
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, SPEED_LEFT);
  analogWrite(ENB, SPEED_RIGHT);
}

void stopMotors(){
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void showReady(){
  lcd.clear();
  lcd.print("Press SELECT");
  lcd.setCursor(0, 1);
  lcd.print("to start(10s)");
}

void showTime(unsigned long ms) {
  int remainingSeconds = (RUN_TIME_MS - ms + 999) / 1000;

  lcd.setCursor(0, 1);
  lcd.print("Time: ");
  lcd.print(remainingSeconds);
  lcd.print(" seconds  ");
}

bool selectPressed(){
  int v = analogRead(A0);
  return(v>=600 && v<850);
}
