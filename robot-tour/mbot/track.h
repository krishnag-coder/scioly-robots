#ifndef TRACK_H
#define TRACK_H

// Size of one square in cm
const int32_t Square = 50;

// Commands
#define FORWARD_1SQUARE       1
#define FORWARD_HALF_SQUARE  2
#define REVERSE_1SQUARE      3
#define LEFT_TURN            4
#define RIGHT_TURN           5
#define DELAY100             6
#define DELAY500             7
#define DELAY1000            8
#define DELAY1500            9

// Path definition
const int Path[] =
{
  FORWARD_1SQUARE,
  RIGHT_TURN,
  FORWARD_1SQUARE,
  LEFT_TURN,
  FORWARD_HALF_SQUARE,
  LEFT_TURN,
  FORWARD_1SQUARE
};

#endif
