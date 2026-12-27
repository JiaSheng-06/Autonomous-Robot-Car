#include <LiquidCrystal.h>
#include <avr/interrupt.h>

// LCD KEYPAD SHIELD
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

const int SELECT_BUTTON = A0;

// IR SENSORS
const int RIGHT_IR = A1;
const int LEFT_IR = A2;
const int CENTRE_IR = A3;

// L298N MOTOR DRIVER
const int IN1 = 11;
const int IN2 = 13;
const int IN3 = 3;
const int IN4 = A4;

// MOTOR SPEED
const int LEFT_SPEED = 255;
const int RIGHT_SPEED = 255;

// ENCODERS
const int LEFT_ENCODER = 2;
const int RIGHT_ENCODER = 12;

const float WHEEL_DIAMETER = 6.5;
const int PULSES_PER_REV = 20;

const float WHEEL_CIRCUMFERENCE =
  3.14159 * WHEEL_DIAMETER;

// Encoder pulse counters
volatile unsigned long leftPulses = 0;
volatile unsigned long rightPulses = 0;

volatile bool previousRightState = LOW;

// TIME AND DISTANCE
unsigned long startTime = 0;
unsigned long previousDisplayTime = 0;

bool started = false;

// FUNCTION DECLARATIONS
void moveForward();
void turnLeft();
void turnRight();
void cornerLeft();
void cornerRight();
void stopMotors();

void updateDisplay();
void countLeftEncoder();

int lastTurn = 0;

// SETUP
void setup() {

  lcd.begin(16, 2);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(LEFT_IR, INPUT);
  pinMode(RIGHT_IR, INPUT);
  pinMode(CENTRE_IR, INPUT);

  pinMode(LEFT_ENCODER, INPUT);
  pinMode(RIGHT_ENCODER, INPUT);

  Serial.begin(9600);

  attachInterrupt(
    digitalPinToInterrupt(LEFT_ENCODER),
    countLeftEncoder,
    RISING
  );

  previousRightState = digitalRead(RIGHT_ENCODER);

  PCICR |= (1 << PCIE0);
  PCMSK0 |= (1 << PCINT4);

  stopMotors();

  lcd.setCursor(0, 0);
  lcd.print("Robot Car Ready");

  lcd.setCursor(0, 1);
  lcd.print("Press SELECT");
}

// RIGHT ENCODER INTERRUPT
ISR(PCINT0_vect) {

  bool currentState = digitalRead(RIGHT_ENCODER);

  if (currentState == HIGH &&
      previousRightState == LOW) {

    rightPulses++;
  }

  previousRightState = currentState;
}

// LEFT ENCODER INTERRUPT
void countLeftEncoder() {

  leftPulses++;
}

// MAIN LOOP
void loop() {

// WAIT FOR SELECT BUTTON
  if (!started) {

    stopMotors();

    int buttonValue = analogRead(SELECT_BUTTON);

    if (buttonValue > 600 && buttonValue < 800) {

      delay(50);

      buttonValue = analogRead(SELECT_BUTTON);

      if (buttonValue > 600 && buttonValue < 800) {

        started = true;
        startTime = millis();

        lcd.clear();
      }
    }

    return;
  }

// READ IR SENSORS
  int leftValue = digitalRead(LEFT_IR);
  int rightValue = digitalRead(RIGHT_IR);
  int centreValue = digitalRead(CENTRE_IR);

  bool leftBlack = (leftValue == LOW);
  bool rightBlack = (rightValue == LOW);
  bool centreBlack = (centreValue == HIGH);

  Serial.print("Left: ");
  Serial.print(leftValue);

  Serial.print(" | Centre: ");
  Serial.print(centreValue);

  Serial.print(" | Right: ");
  Serial.println(rightValue);

// LINE FOLLOWING

  if (!leftBlack && centreBlack && !rightBlack) {

    moveForward();

  }

  else if (leftBlack && !centreBlack && !rightBlack) {

    turnLeft();
    lastTurn = 1;

  }

  else if (!leftBlack && !centreBlack && rightBlack) {

    turnRight();
    lastTurn = 2;

  }

  else if (leftBlack && centreBlack && !rightBlack) {

    cornerLeft();

  }

  else if (!leftBlack && centreBlack && rightBlack) {

    cornerRight();

  }

  else if (leftBlack && centreBlack && rightBlack) {

    stopMotors();

  }

  else if (leftBlack && centreBlack && rightBlack){

    stopMotors();

  }

// UPDATE TIME AND DISTANCE DISPLAY
  if (millis() - previousDisplayTime >= 200) {

    previousDisplayTime = millis();

    updateDisplay();
  }
}

// UPDATE LCD DISPLAY
void updateDisplay() {

  unsigned long currentTime = millis();

  unsigned long elapsedSeconds =
    (currentTime - startTime) / 1000;

  unsigned long leftCount;
  unsigned long rightCount;

  noInterrupts();

  leftCount = leftPulses;
  rightCount = rightPulses;

  interrupts();

  float averagePulses =
    (leftCount + rightCount) / 2.0;

  float distance =
    (averagePulses / PULSES_PER_REV) *
    WHEEL_CIRCUMFERENCE;

  lcd.setCursor(0, 0);
  lcd.print("Time: ");
  lcd.print(elapsedSeconds);
  lcd.print(" s       ");

  lcd.setCursor(0, 1);
  lcd.print("Dist: ");
  lcd.print(distance, 1);
  lcd.print(" cm      ");
}

// MOVE FORWARD
void moveForward() {

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

// TURN LEFT
void turnLeft() {

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  delay(1);
}

// TURN RIGHT
void turnRight() {

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  delay(1);
}

// CORNER RIGHT
void cornerRight() {

  delay(50);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  delay(200);
}

// CORNER LEFT
void cornerLeft() {

  delay(50);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  delay(200);
}

// STOP MOTORS
void stopMotors() {

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}
