// track.h
// Track Definition file for Robot Tour

// ----- STEP CODES -----
#define DELAY1000            1
#define DELAY500             2
#define FORWARD_HALF_SQUARE  3
#define FORWARD_1SQUARE      4
#define REVERSE_1SQUARE      5
#define LEFT_TURN            6
#define RIGHT_TURN           7
// Add more codes here if you need more types later

// ----- COURSE AND PATH -----
const int32_t Square = 50;     // size of one square in centimeters
const int32_t TargetTime = 70; // target time in seconds

// Define the discrete steps for the path to be followed
// Make sure there is a comma after each step except the last
const int8_t Path[] = {

  DELAY1000,

  FORWARD_1SQUARE,
  
  FORWARD_1SQUARE,
  
  FORWARD_1SQUARE,
  
  FORWARD_1SQUARE,
  
  FORWARD_1SQUARE,
  
  FORWARD_1SQUARE,
  
  FORWARD_1SQUARE,
  
  FORWARD_1SQUARE,

  DELAY500,

};

// ----- TIMING CONSTANTS (MS AT BASE SPEED) -----
const int F1S_ShortestTime  = 2438;  // forward 1 square
const int F2S_ShortestTime  = 5030;  // forward 2 squares
const int F3S_ShortestTime  = 7250;  // forward 3 squares
const int F4S_ShortestTime  = 11662; // forward 4 squares
const int FHS_ShortestTime  = 2100;  // forward half square

const int R1S_ShortestTime  = 2230;  // reverse 1 square
const int R2S_ShortestTime  = 5050;  // reverse 2 squares
const int RHS_ShortestTime  = 2114;  // reverse half square

const int LTZ_ShortestTime  = 583;   // left turn
const int RTZ_ShortestTime  = 495;   // right turn
