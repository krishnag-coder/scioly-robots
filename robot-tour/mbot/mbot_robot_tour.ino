#include <MeMCore.h>
#include "track.h"

MeEncoderMotor leftMotor(PORT_1);
MeEncoderMotor rightMotor(PORT_2);

#define BASE_SPEED 120
#define TURN_SPEED 90

int SquareMM;

void stopRobot()
{
  leftMotor.runSpeed(0);
  rightMotor.runSpeed(0);
}

void driveDistanceMM(int speed, int distanceMM)
{
  long pulses = distanceMM * 1.45;

  leftMotor.reset();
  rightMotor.reset();

  leftMotor.runSpeed(speed);
  rightMotor.runSpeed(speed);

  while (abs(leftMotor.getCurrentPosition()) < pulses &&
         abs(rightMotor.getCurrentPosition()) < pulses)
  {
    delay(2);
  }

  stopRobot();
}

void turnZero(bool left)
{
  leftMotor.reset();
  rightMotor.reset();

  int turnPulses = 320;

  if (left)
  {
    leftMotor.runSpeed(-TURN_SPEED);
    rightMotor.runSpeed(TURN_SPEED);
  }
  else
  {
    leftMotor.runSpeed(TURN_SPEED);
    rightMotor.runSpeed(-TURN_SPEED);
  }

  while (abs(leftMotor.getCurrentPosition()) < turnPulses)
  {
    delay(2);
  }

  stopRobot();
}

void setup()
{
  leftMotor.begin();
  rightMotor.begin();

  SquareMM = Square * 10;

  delay(1000);
}

void loop()
{
  for (int i = 0; i < sizeof(Path) / sizeof(Path[0]); i++)
  {
    int cmd = Path[i];

    switch (cmd)
    {
      case FORWARD_1SQUARE:
        driveDistanceMM(BASE_SPEED, SquareMM);
        break;

      case FORWARD_HALF_SQUARE:
        driveDistanceMM(BASE_SPEED, SquareMM / 2);
        break;

      case REVERSE_1SQUARE:
        driveDistanceMM(-BASE_SPEED, SquareMM);
        break;

      case LEFT_TURN:
        turnZero(true);
        break;

      case RIGHT_TURN:
        turnZero(false);
        break;

      case DELAY100: delay(100); break;
      case DELAY500: delay(500); break;
      case DELAY1000: delay(1000); break;
      case DELAY1500: delay(1500); break;
    }

    delay(50);
  }

  stopRobot();
  while (true);
}
