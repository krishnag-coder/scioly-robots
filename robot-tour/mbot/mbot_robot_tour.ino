#include <MeMCore.h>
#include "track.h"

// ----------------- MOTORS -----------------
// Adjust these to match how your motors are *actually* plugged:
// If LEFT motor cable is in M1 and RIGHT in M2:
MeDCMotor leftMotor(M1);
MeDCMotor rightMotor(M2);
// If in hardware right is M1 and left is M2, swap the above two lines.

// ----------------- CONSTANTS -----------------
const int MOTOR_BASE_SPEED = 150;  // 0–255, tune for your robot

// Use timings from track.h for turns
const int LEFT_TURN_TIME_MS  = LTZ_ShortestTime;
const int RIGHT_TURN_TIME_MS = RTZ_ShortestTime;

// Optional LED object because you call led.setpin(13)
MeRGBLed led(0, 30);

// ----------------- BASIC MOVES -----------------
void stopMotors() {
  leftMotor.run(0);
  rightMotor.run(0);
}

// FORWARD on mBot: one +, one −
void driveForward(int speed, int durationMs) {
  // If this goes backward, flip the signs or swap motors above.
  leftMotor.run(-speed+25);
  rightMotor.run(speed-25);
  delay(durationMs);
  stopMotors();
}

// BACKWARD: opposite signs
void driveReverse(int speed, int durationMs) {
  leftMotor.run(speed);
  rightMotor.run(-speed);
  delay(durationMs);
  stopMotors();
}

// Pivot LEFT in place
void turnLeft(int speed, int durationMs) {
  leftMotor.run(speed);
  rightMotor.run(speed);
  delay(durationMs);
  stopMotors();
}

// Pivot RIGHT in place
void turnRight(int speed, int durationMs) {
  leftMotor.run(-speed);
  rightMotor.run(-speed);
  delay(durationMs);
  stopMotors();
}

// ----------------- EXECUTE ONE STEP -----------------
void executeStep(int8_t stepCode) {
  switch (stepCode) {
    case DELAY1000:
      delay(1000);
      break;

    case DELAY500:
      delay(500);
      break;

    case FORWARD_HALF_SQUARE:
      driveForward(MOTOR_BASE_SPEED, FHS_ShortestTime);
      break;

    case FORWARD_1SQUARE:
      driveForward(MOTOR_BASE_SPEED, F1S_ShortestTime);
      break;

    case REVERSE_1SQUARE:
      driveReverse(MOTOR_BASE_SPEED, R1S_ShortestTime);
      break;

    case LEFT_TURN:
      turnLeft(MOTOR_BASE_SPEED, LEFT_TURN_TIME_MS);
      break;

    case RIGHT_TURN:
      turnRight(MOTOR_BASE_SPEED, RIGHT_TURN_TIME_MS);
      break;

    default:
      // Unknown code: do nothing
      break;
  }
}

// ----------------- START BUTTON & MAIN -----------------
void setup() {
  led.setpin(13);

  // A7 button as start
  pinMode(A7, INPUT);

  // Wait while NOT pressed.
  // Many mBot boards read high (~>100) when not pressed and low when pressed.
  while (analogRead(A7) > 100) {
    delay(10);  // small debounce
  }

  Serial.begin(9600);

  // Start 1000 ms after button press
  delay(1000);
}

void loop() {
  int pathLen = sizeof(Path) / sizeof(Path[0]);

  // Run the whole track once
  for (int i = 0; i < pathLen; i++) {
    executeStep(Path[i]);
  }

  // Stop forever after completing the course
  while (true) {
    stopMotors();
  }
}
