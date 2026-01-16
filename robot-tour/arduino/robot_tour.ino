// American Heritage Science Olympiad Demonstration Prototype of Robot Tour
// Point A to Point B through maze, without hitting obstructions, in defined time window and closest to Point B counts.
// Coach Satish Movva December 28, 2024
//


//Include any library files we need
#include <stdint.h>
#include <Wire.h>                 //Arduino i2c communications standard library
#include <Adafruit_MotorShield.h> //Adafruit Motor shield Library v1.1 and above

//Track Definitions - the track with path to follow must be defined in track.h
//That is the only file to change for each SciOly event
#define FORWARD_HALF_SQUARE 0   //Travel forward 1/2 square distance from current point
#define REVERSE_HALF_SQUARE 1   //Travel reverse 1/2 square distance from current point
#define FORWARD_1SQUARE     2   //Travel one square worth of distance Forward
#define FORWARD_2SQUARE     3   //Travel two square worth of distance Forward
#define FORWARD_3SQUARE     4   //Travel three square worth of distance Forward
#define FORWARD_4SQUARE     5   //Travel four square worth of distance Forward
#define REVERSE_1SQUARE     6   //Travel one square worth of distance Reverse  
#define REVERSE_2SQUARE     7   //Travel two square worth of distance Reverse  
#define LEFT_TURN           8   //Make a left (90 degrees) zero radius turn
#define RIGHT_TURN          9   //Make a right (90 degrees) zero radius turn
#define DELAY100           10   //Pause vehicle movement for 100ms
#define DELAY500           11   //Pause vehicle movement for 500ms
#define DELAY1000          12   //Pause vehicle movement for 1.0sec
#define DELAY1500          13   //Pause vehicle movement for 1.5 sec
#include "track.h"              //Robot Tour track definition file.  In track.h define the size of a square in centimeters and path to follow and target time


//Track time tracking
//SciOly RT also specifies a time betwen 55 and 75 secods to compelet the track.
//Completing too quickly has a penalty, too slowly does not.  However, you cannot pause or perform meaningless 
//vehcie movements if you are completing too quickly and want to bleed off time.  You also cannot pause more than once
//when vehicle is moving in a straight line.  For example trave one square distance, pause, then travel another 
//square distance etc. So if you have three squares to go, just travel continuously for three squares without a pause.
//This means if you are completing too fast, you will need to travel slower.  best place to modulate speed is on 
//forward or reverse movements.  A good strategy would be to characterize the track movements and compute average time 
//to complete it.  To do this, you will need to know time to travel 1 square, 2 square and 3 square at lets say maxspeed 
//(assume reverse same as forward) so when you characterize the track you can estimate time to complete at max speed and then 
//decide how much to reduce speed on forward/reverse to take atleast as much time as the TargetTime.
int32_t TrackTimeEstimate = 0;            //Estimated tiem to complete the track using previous runs averages from track.h 
float   SpeedModulationPercent = 1.0;     //1.0 causes no effect as default. Percent of speed we need to reduce to make sure we dont complete track too quickly 
int32_t TargetTimeMS = (int32_t) TargetTime * 1000;


//AdaFruit Motor shield
#define I2C_ADDR                    0x60    //i2c Address of Adafruit motor shield by default
#define MOTOR_MAX_SPEED             255     //Absolute max speed val is 255.  
#define MOTOR_BASE_SPEED            75      //Choose lower number than Max here if you want speed adjustment up and down.  Chhose max 255 if you only want to adjust speed down later
#define MOTOR_MIN_SPEED             25      //Absolute min val where motor doesnt turn.  Zero is actual stopping value.
#define M1                          1       //Motor port M1 on controller
#define M2                          2       //Motor port M2 on controller
#define MOTOR_TT_PULSES_PER_CIRCLE  120.0f  //# of endoder pulses for one full wheel rotation 150.0 is actual figure but 120 seems more accurate at base speed 100
#define M1_ENCODERPIN               3       //On Uno Digital PIN 2 is hardware interrupt capable - interrupt 0
#define M2_ENCODERPIN               2       //On Uno Digital PIN 3 is hardware interrupt capable - interrupt 1
Adafruit_MotorShield AFMS  = Adafruit_MotorShield();     //Global Adafruit Motorshield object
Adafruit_DCMotor *M1_Motor = AFMS.getMotor(M1);  //Pointer to a Motor object for M1 Port
Adafruit_DCMotor *M2_Motor = AFMS.getMotor(M2);  //Pointer to a Motor object for M2 Port

volatile int32_t  EncoderPulses[3] = {0,0,0};      // used size 3 so M1 = 1 and M2 = 2. #of encoder pulses - accumulator - need to call reset encoder to set to zero, but make sure motor is stopped first

//Miscellanious constants
//#define PI        3.14159f         
#define GOBUTTON  7                //Digital Pin where Go button is connected and pulls to ground on press

//Global Flags
#define VERBOSEOUTPUT false         //Change to false to reduce output
bool ManualDrive  =   false;       //true means motors wont power on so you can manually move the wheels or RT on track and see data on connected laptop serial mmonitor.  Useful for verifying # of encoder pulses and distance travelled on full wheel rotation

//Wheel and Motor Configuration
#define WHEELDIAMETER         60   //diameter of tyre in mm
#define WHEELBASE            100   //distance between center point of left and right tyres in mm.  Will matter for RobotTour for zero radius turns
#define RIGHT_MOTOR           M1   //Right motor is connected to port M2 on comtroller
#define LEFT_MOTOR            M2   //Left  motor is connected to port M1 on controller 
#define LEFT                   1   //Left Turn definition
#define RIGHT                  2   //Right Turn definition
const int WheelCircumference = (PI * WHEELDIAMETER);  //Circumference of wheel, just calc it once as  Pi * D so you dont have to do it every loop


//Open the serial port for printf output.  used only for printf, not printf_s does not work on Uno R4, only on Uno r3
// int serial_putc(char c, struct __file *) {
//   Serial.write(c);
//   return c;
// }

// void printf_begin(void) {
//   fdevopen(&serial_putc, 0);
// }

//Use printf_s because "printf" is not available on all Arduino boards and it doesnt print floats.
int printf_s(const char* fmt, ...) {
  int len = 0;
  char buf[256]; //max size of printable string. vsnprintf will crop anything longer

  va_list arg_ptr;
  va_start(arg_ptr, fmt);
  len = vsnprintf(buf, (size_t) sizeof(buf), fmt, arg_ptr);
  va_end(arg_ptr);
  len = Serial.write((uint8_t*) buf, (size_t) len);
  return len;
}

//Read all about ISRs at this link: https://www.arduino.cc/reference/cs/language/functions/external-interrupts/attachinterrupt/

//Gets called by Arduino for every interrupt/pulse from Encoder line
//since this happens asynchronously regardless of what the main program is
//doing, we just update the global variable here.  Thats why EncoderPuleses is marked  
//"volatile" as it can change at any time.  ISRs have to be very lean/fast or we will miss interrupts
void M1_ISR() {
  EncoderPulses[M1]++;
}

void M2_ISR() {
  EncoderPulses[M2]++;
}


//Drive RT forward or backwards at specified speed for a specified distance.
int Drive(int direction, uint8_t leftspeed, uint8_t rightspeed, int distance){
  int TotalDistTravelled  = 0;
  int LWheelDistTravelled = 0;
  int RWheelDistTravelled = 0;

  ResetEncoder();

  if (VERBOSEOUTPUT) {
    if (direction == FORWARD)
      printf_s(PSTR("DRIVE: FORWARD  LMS: %d RMS: %d Dist: %d\n"), leftspeed, rightspeed, distance);
    else 
      printf_s(PSTR("DRIVE: BACKWARD LMS: %d RMS: %d Dist: %d\n"), leftspeed, rightspeed, distance);
  }
 
  //Safe guard against incorrect motor speeds causing havoc.  We wont repeat FAU anymore!
  if (leftspeed > MOTOR_MAX_SPEED)
    leftspeed = MOTOR_MAX_SPEED;
  else if (leftspeed < MOTOR_MIN_SPEED)
    leftspeed = MOTOR_MIN_SPEED;

  if (rightspeed > MOTOR_MAX_SPEED)
    rightspeed = MOTOR_MAX_SPEED;
  else if (rightspeed < MOTOR_MIN_SPEED)
    rightspeed = MOTOR_MIN_SPEED;

  M1_Motor->setSpeed(rightspeed);  //set the speed we want M1 motor to go
  M2_Motor->setSpeed(leftspeed); //set the speed we want M2 motor to go
  
  if (!ManualDrive) {
    M1_Motor->run(direction); //power up M1 motor
    M2_Motor->run(direction); //power up M2 motor
  }

  while (true) {                                                                                            
    LWheelDistTravelled = WheelCircumference * (EncoderPulses[LEFT_MOTOR]  / MOTOR_TT_PULSES_PER_CIRCLE);  //calculates distance travelled in mm
    RWheelDistTravelled = WheelCircumference * (EncoderPulses[RIGHT_MOTOR] / MOTOR_TT_PULSES_PER_CIRCLE);  //calculates distance travelled in mm
    TotalDistTravelled = max(LWheelDistTravelled, RWheelDistTravelled);
    if (VERBOSEOUTPUT) {
      if (direction == FORWARD)
        printf_s(PSTR("DRIVE: FORWARD  LP:%ld RP:%ld LD:%dmm RD:%dmm DT:%dmm DL:%dmm \n"), EncoderPulses[LEFT_MOTOR], EncoderPulses[RIGHT_MOTOR], LWheelDistTravelled, RWheelDistTravelled, TotalDistTravelled, distance-TotalDistTravelled);
      else
        printf_s(PSTR("DRIVE: BACKWARD LP:%ld RP:%ld LD:%dmm RD:%dmm DT:%dmm DL:%dmm \n"), EncoderPulses[LEFT_MOTOR], EncoderPulses[RIGHT_MOTOR], LWheelDistTravelled, RWheelDistTravelled, TotalDistTravelled, distance-TotalDistTravelled);
    }

    //Below is code for a PID controler.  You cant use this in addition to tuning the car motor speeds manually.  Choose one or the other
    // int diff = RWheelDistTravelled - LWheelDistTravelled;
    // float p = 0.75;
    // M1_Motor->setSpeed(leftspeed + diff * p); //power up M1 motor
    // M2_Motor->setSpeed(rightspeed - diff * p); //power up M2 motor
    //if (direction == FORWARD) {
    //  M1_Motor->run(FORWARD); //power up M1 motor
    //  M2_Motor->run(FORWARD); //power up M2 motor
    //}
    //else {
    //  M1_Motor->run(BACKWARD); //power up M1 motor
    //  M2_Motor->run(BACKWARD); //power up M2 motor
    //}

    if (TotalDistTravelled >= (distance)) { //if you are overshooting all the time, see if you can stop earlier
      StopRT();
      break;
    }
  }
  return TotalDistTravelled;
}

//Make a zero radius  turn.  
//For Left Turn, Left motor in reverse, right motor forward
//For Left Turn, Left motor in forward, right motor backward
//both have to turn 1/2 wheel circumference distance to turn or
//1/4 of the pivot circumference - evaluate which is more accurate
int TurnZero(int turndirection, uint8_t leftspeed, uint8_t rightspeed) {
  int PivotCircumference  = 2 * PI * (WHEELBASE / 2);  //314mm
  int DistanceToTravelmm  = 78;    //78.5mm or is 1/2 the wheel circumference better?  experiment and figure out 56mm
  int TotalDistTravelled  = 0;
  int LWheelDistTravelled = 0;
  int RWheelDistTravelled = 0;
//imu intergration

  ResetEncoder();

  //Safe guard against incorrect motor speeds causing havoc. Clamp to min or max.
  if (leftspeed > MOTOR_MAX_SPEED)
    leftspeed = MOTOR_MAX_SPEED;
  else if (leftspeed < MOTOR_MIN_SPEED)
    leftspeed = MOTOR_MIN_SPEED;

  if (rightspeed > MOTOR_MAX_SPEED)
    rightspeed = MOTOR_MAX_SPEED;
  else if (rightspeed < MOTOR_MIN_SPEED)
    rightspeed = MOTOR_MIN_SPEED;

  M1_Motor->setSpeed(leftspeed); 
  M2_Motor->setSpeed(rightspeed); 

  if (!ManualDrive) {
    if (turndirection == LEFT) {
      DistanceToTravelmm  = 90;  
      M1_Motor->run(FORWARD);
      M2_Motor->run(BACKWARD);
    }
    else if (turndirection == RIGHT) {
      DistanceToTravelmm  = 90;  
      M1_Motor->run(BACKWARD);
      M2_Motor->run(FORWARD);
    }
  }

  while (true) {                                                                                               
    LWheelDistTravelled = WheelCircumference * (EncoderPulses[LEFT_MOTOR]  / MOTOR_TT_PULSES_PER_CIRCLE);  //calculates distance travelled in mm
    RWheelDistTravelled = WheelCircumference * (EncoderPulses[RIGHT_MOTOR] / MOTOR_TT_PULSES_PER_CIRCLE);  //calculates distance travelled in mm
    TotalDistTravelled = max(LWheelDistTravelled, RWheelDistTravelled);                                         //both wheels average
    
    if (VERBOSEOUTPUT) {
      if (turndirection == LEFT)
        printf_s(PSTR("TURN: LEFT  LP:%ld RP:%ld LD: %dmm RD: %dmm TD: %dmm DistToTravel: %dmm DistLeft: %dmm \n"), EncoderPulses[LEFT_MOTOR], EncoderPulses[RIGHT_MOTOR], LWheelDistTravelled, RWheelDistTravelled, TotalDistTravelled, DistanceToTravelmm, TotalDistTravelled - DistanceToTravelmm);
      else
        printf_s(PSTR("TURN: RIGHT LP:%ld RP:%ld LD: %dmm RD: %dmm TD: %dmm DistToTravel: %dmm DistLeft: %dmm \n"), EncoderPulses[LEFT_MOTOR], EncoderPulses[RIGHT_MOTOR], LWheelDistTravelled, RWheelDistTravelled, TotalDistTravelled, DistanceToTravelmm, TotalDistTravelled - DistanceToTravelmm);
    }
    
    if (RWheelDistTravelled >= (DistanceToTravelmm)) { //if you are overshooting all the time, see if you can stop earlier
      StopRT();
      break;
    }
  }
  return (TotalDistTravelled);
}


//stops the RT by setting motor to Release.  This does take the motor off "lock" so it rolls until momentum reaches zero
//You can aso try setting speed to 0 which causes motor to "lock" to maintain position on a grade for example
//but "braking" like that can cause wheel skid, so experiment to see which is better
void StopRT() {
  if (VERBOSEOUTPUT)
    printf_s(PSTR("STOP:\n"));
  M1_Motor->run(RELEASE); // turn off motor M1
  M2_Motor->run(RELEASE); // turn off motor M2
}


//Resets EncoderPulses accumulator to zero
//always make sure motor is stopped before reset or you can
//end up with remnant non-zero values in this accumalator as
//it gets updated in each ISR asynchronously
void ResetEncoder() {
  EncoderPulses[LEFT_MOTOR]  = 0;
  EncoderPulses[RIGHT_MOTOR] = 0;
  if (VERBOSEOUTPUT) 
    printf_s(PSTR("RE:  LM:%ld RM:%ld\n"),  EncoderPulses[LEFT_MOTOR], EncoderPulses[RIGHT_MOTOR]);
}


//Standard arduino setup
void setup() {
  pinMode(M1_ENCODERPIN, INPUT_PULLUP); //M1 Motor interrupt pin for encoder 
  pinMode(M2_ENCODERPIN, INPUT_PULLUP); //M2 Motor interrupt pin for encoder 
  pinMode(GOBUTTON,      INPUT_PULLUP); //set the GPIO where go button is connected as pullup.  when button pushed it goes to low as button between GPIO and Ground
  
  Wire.begin();                         //initialize I2C
  Serial.begin(115200);                 //initialize the serial port baud rate to 9600bps

  attachInterrupt(digitalPinToInterrupt(M1_ENCODERPIN), M1_ISR, RISING); //Attach interrupt service routine for encoder A from Motor M1 options: CHANGE, RISING, FALLING, LOW
  delay(100);

  attachInterrupt(digitalPinToInterrupt(M2_ENCODERPIN), M2_ISR, RISING); //Attach interrupt service routine for encoder A from Motor M2 options: CHANGE, RISING, FALLING, LOW
  delay(100);

  if (!AFMS.begin()) {         //Start motor shield object with the default frequency 1.6KHz
    printf_s(PSTR("AdaFruit MotorShield not found.\n"));
    while (true);              //we are done
  }
  
  M1_Motor->setSpeed(0); // turn on motor M1.  They are on but "locked" and not rotating
  M2_Motor->setSpeed(0); // turn on motor M2.  They are on but "locked" and not rotating

  //Characterize the current Track for estimated time to completion by virtually "walking the track" and using previously
  //measured track movement times to see how this run will compare.  This will tell you if you need to reduce speed in case you are 
  //completing track too quickly
  TrackTimeEstimate = 0;
  for (int8_t i = 0; i < (sizeof(Path) / sizeof(Path[0])); i++) {
        switch (Path[i]) {
          case FORWARD_1SQUARE:  
            TrackTimeEstimate += F1S_ShortestTime;
            break;
          case FORWARD_2SQUARE:  
            TrackTimeEstimate += F2S_ShortestTime;
            break;
          case FORWARD_3SQUARE:  
            TrackTimeEstimate += F3S_ShortestTime;
            break;
          case FORWARD_4SQUARE:  
            TrackTimeEstimate += F4S_ShortestTime;
            break;
          case FORWARD_HALF_SQUARE:  
            TrackTimeEstimate += FHS_ShortestTime;
            break;
          case REVERSE_1SQUARE:  
            TrackTimeEstimate += R1S_ShortestTime;
            break;
          case REVERSE_2SQUARE:  
            TrackTimeEstimate += R2S_ShortestTime;
            break;
          case REVERSE_HALF_SQUARE:  
            TrackTimeEstimate += RHS_ShortestTime;
            break;
          case LEFT_TURN:  
            TrackTimeEstimate += LTZ_ShortestTime;
            break;
          case RIGHT_TURN:  
            TrackTimeEstimate += RTZ_ShortestTime;
            break;
          case DELAY100:
            TrackTimeEstimate += 100;
            break;
          case DELAY500:
            TrackTimeEstimate += 500;
            break;
          case DELAY1000:
            TrackTimeEstimate += 1000;
            break;
          case DELAY1500:
            TrackTimeEstimate += 1500;
            break;
          default:
            break;
        }
  }  
  printf_s(PSTR("\n\nEstimated time to complete track: %ldsecs  Specified Target Time:%ldsecs  Delta:%ldsecs\n"), (int32_t) (TrackTimeEstimate/1000), (int32_t) TargetTime, (int32_t) TargetTime - (TrackTimeEstimate/1000));
  //so based on estimated time to target time, you can compute speed reduction percentage and apply this to the speed 
  //value in each of the forward/reverse track movement calls
  //this is a percentage reduction from max base speed so 0.90 would be 10% reduction.  
  //Come up with a formula here to apply based on magnitude of delta between estimated and targettime
  //if you choose a MAX Speed less than 255 at top of this file, you can also use this to increase speed
  //for example say 1.10 would get you 110% of motor max speed. 1.0 means no change.
  if (TrackTimeEstimate < TargetTimeMS) //Max, This is where the FAU bug occurred. TargetTime was an int so had max value 65535ms but FAU was 70 secs which is 70000ms and so it overflows, so SpeedModulationPercent got left at default of 0.0 so motor speed went to zero
    SpeedModulationPercent = 0.5;       //0.3 this is just a simple place holder.  Create some logic here to reduce/increase speed proprotionally to converge to target time
  
  //Print the Speed modulation % so we can catch multiply by zero in the future.  We also put min/max in the Drive and Turn fucntions so speed will neever again go to zero
  printf_s(PSTR("Speed Modulation: %d.%02d Percent\n"), (int) SpeedModulationPercent, (int) (SpeedModulationPercent * 100) % 100); //only way to print a float easily without using strings in arduino
}


void loop() {
  int SquareMM = Square * 10;  //Convert SQUARE defined in centimeters in course.h to mm
  int disttravelled  = 0;
  int distancetotravel = 0;
  uint8_t leftmotorspeed = 0;
  uint8_t rightmotorspeed = 0;
  int32_t StartTime = 0;
  int32_t TimeSoFar = 0;

  
  printf_s(PSTR("\nPress Go Button to start\n"));
  while(digitalRead(GOBUTTON)) {     //wait here until Go Button is pressed
    delay(100);
  }

  ResetEncoder();      //make sure encoder pulses start at 0
  //Drive the track
  //>>>>>PAY ATTENTION consider 0.75 multiplier to distances below.  After running a few trials I noticed the RT seems to always overshoot by between 24% to 28%<<<<
  //>>>>We can arbitraily reduce the distance by that much % or we can play with motor pulses constant (increase by 25%) to see if that works better
  //changing distance is good for straightline travel.  changing pulses will work but will mess up turns potentially - verify for yourself
  for (int8_t i = 0; i < (sizeof(Path) / sizeof(Path[0])); i++) {
    switch (Path[i]) {
      case FORWARD_1SQUARE:  
        StartTime = millis();
        leftmotorspeed  = MOTOR_BASE_SPEED * SpeedModulationPercent;
        rightmotorspeed = MOTOR_BASE_SPEED * SpeedModulationPercent;
        distancetotravel = (int) SquareMM  * 1.2 + 10;  //1.2 * 5000mm + 1cms
        if (VERBOSEOUTPUT)
          printf_s(PSTR("Calling FORWARD_1SQUARE: LMS: %d RMS: %d Dist: %d\n"), leftmotorspeed, rightmotorspeed, distancetotravel);
        disttravelled = Drive(FORWARD, leftmotorspeed, rightmotorspeed-2.5, distancetotravel);
        printf_s(PSTR("FORWARD_1SQUARE: DistanceTravelled->%dmm of %dmm\n"), disttravelled, distancetotravel );
        break;

      case FORWARD_2SQUARE:  
        StartTime = millis();
        leftmotorspeed  = MOTOR_BASE_SPEED * SpeedModulationPercent;
        rightmotorspeed = MOTOR_BASE_SPEED * SpeedModulationPercent;
        distancetotravel = (int) SquareMM  * 2.4 + 10;
        if (VERBOSEOUTPUT)
          printf_s(PSTR("Calling FORWARD_2SQUARE: LMS: %d RMS: %d Dist: %d\n"), leftmotorspeed, rightmotorspeed, distancetotravel);
        disttravelled = Drive(FORWARD, leftmotorspeed-1, rightmotorspeed, distancetotravel);
        printf_s(PSTR("FORWARD_2SQUARE: DistanceTravelled->%dmm of %dmm\n"), disttravelled, distancetotravel );
        break;

      case FORWARD_3SQUARE:  
        StartTime = millis();
        leftmotorspeed  = MOTOR_BASE_SPEED * SpeedModulationPercent;
        rightmotorspeed = MOTOR_BASE_SPEED * SpeedModulationPercent;
        distancetotravel = (int) SquareMM  * 3.6 + 30;
        if (VERBOSEOUTPUT)
          printf_s(PSTR("Calling FORWARD_3SQUARE: LMS: %d RMS: %d Dist: %d\n"), leftmotorspeed, rightmotorspeed, distancetotravel);
        disttravelled = Drive(FORWARD, leftmotorspeed-1, rightmotorspeed, distancetotravel);
        printf_s(PSTR("FORWARD_3SQUARE: DistanceTravelled->%dmm of %dmm\n"), disttravelled, distancetotravel );
       break;

      case FORWARD_4SQUARE:  
        StartTime = millis();   
        leftmotorspeed  = MOTOR_BASE_SPEED * SpeedModulationPercent;
        rightmotorspeed = MOTOR_BASE_SPEED * SpeedModulationPercent;
        distancetotravel = (int) SquareMM  * 4.8 + 45;
        if (VERBOSEOUTPUT)
          printf_s(PSTR("Calling FORWARD_4SQUARE: LMS: %d RMS: %d Dist: %d\n"), leftmotorspeed, rightmotorspeed, distancetotravel);
        disttravelled = Drive(FORWARD, leftmotorspeed-1, rightmotorspeed, distancetotravel);
        printf_s(PSTR("FORWARD_4SQUARE: DistanceTravelled->%dmm of %dmm\n"), disttravelled, distancetotravel );
        break;

      case LEFT_TURN:
        StartTime = millis();
        leftmotorspeed  = MOTOR_BASE_SPEED * SpeedModulationPercent;
        rightmotorspeed = MOTOR_BASE_SPEED * SpeedModulationPercent;
        if (VERBOSEOUTPUT)
          printf_s(PSTR("Calling LEFT_TURN: LMS: %d RMS: %d Dist: %d\n"), leftmotorspeed, rightmotorspeed, distancetotravel);
        disttravelled = TurnZero(LEFT, leftmotorspeed, rightmotorspeed);
        printf_s(PSTR("LEFT_TURN: DistanceTravelled->%dmm\n"), disttravelled);
        break;

      case RIGHT_TURN:
        StartTime = millis();
        leftmotorspeed  = MOTOR_BASE_SPEED * SpeedModulationPercent;
        rightmotorspeed = MOTOR_BASE_SPEED * SpeedModulationPercent;
        if (VERBOSEOUTPUT)
          printf_s(PSTR("Calling RIGHT_TURN: LMS: %d RMS: %d Dist: %d\n"), leftmotorspeed, rightmotorspeed, distancetotravel);
        disttravelled = TurnZero(RIGHT, leftmotorspeed+5, rightmotorspeed);
        printf_s(PSTR("RIGHT_TURN: DistanceTravelled->%dmm\n"), disttravelled);
        break;

      case REVERSE_1SQUARE:
        StartTime = millis();
        leftmotorspeed  = MOTOR_BASE_SPEED * SpeedModulationPercent;
        rightmotorspeed = MOTOR_BASE_SPEED * SpeedModulationPercent;
        distancetotravel = (int) SquareMM  * 1.2 + 10;
        if (VERBOSEOUTPUT)
          printf_s(PSTR("Calling REVERSE_1SQUARE: LMS: %d RMS: %d Dist: %d\n"), leftmotorspeed, rightmotorspeed, distancetotravel);
        disttravelled = Drive(BACKWARD, leftmotorspeed, rightmotorspeed, distancetotravel);
        printf_s(PSTR("REVERSE_1SQUARE: DistanceTravelled->%dmm of %dmm\n"), disttravelled, distancetotravel );
        break;

      case REVERSE_2SQUARE:
        StartTime = millis();
        leftmotorspeed  = MOTOR_BASE_SPEED * SpeedModulationPercent;
        rightmotorspeed = MOTOR_BASE_SPEED * SpeedModulationPercent;
        distancetotravel = (int) SquareMM  * 2.4 + 10;
        if (VERBOSEOUTPUT)
          printf_s(PSTR("Calling REVERSE_2SQUARE: LMS: %d RMS: %d Dist: %d\n"), leftmotorspeed, rightmotorspeed, distancetotravel);
        disttravelled = Drive(BACKWARD, leftmotorspeed, rightmotorspeed, distancetotravel);
        printf_s(PSTR("REVERSE_2SQUARE: DistanceTravelled->%dmm of %dmm\n"), disttravelled, distancetotravel );
        break;

      case FORWARD_HALF_SQUARE: //Travel one half square distance forward, dont go full speed
        StartTime = millis();
        leftmotorspeed  = MOTOR_BASE_SPEED * SpeedModulationPercent;
        rightmotorspeed = MOTOR_BASE_SPEED * SpeedModulationPercent;
        distancetotravel = (int) SquareMM  * 0.50 + 170;  //half square + 17 cms
        if (VERBOSEOUTPUT)
          printf_s(PSTR("Calling FORWARD_HALF_SQUARE: LMS: %d RMS: %d Dist: %d\n"), leftmotorspeed, rightmotorspeed, distancetotravel);
        disttravelled = Drive(FORWARD, leftmotorspeed, rightmotorspeed-3, distancetotravel -120);
        printf_s(PSTR("FORWARD_HALF_SQUARE: DistanceTravelled->%dmm of %dmm\n"), disttravelled, distancetotravel );
        break;

      case REVERSE_HALF_SQUARE: //Travel one half square distance reverse, dont go full speed
        StartTime = millis();
        leftmotorspeed  = MOTOR_BASE_SPEED * SpeedModulationPercent;
        rightmotorspeed = MOTOR_BASE_SPEED * SpeedModulationPercent;
        distancetotravel = (int) SquareMM  * 0.50 + 170;
        if (VERBOSEOUTPUT)
          printf_s(PSTR("Calling REVERSE_HALF_SQUARE: LMS: %d RMS: %d Dist: %d\n"), leftmotorspeed, rightmotorspeed, distancetotravel);
        disttravelled = Drive(BACKWARD, leftmotorspeed, rightmotorspeed, distancetotravel);
        printf_s(PSTR("REVERSE_HALF_SQUARE: DistanceTravelled->%dmm of %dmm\n"), disttravelled, distancetotravel );
        break;

      case DELAY100:
        StartTime = millis();
        delay(100);
        printf_s(PSTR("DELAY: 100ms\n"));
        break;

      case DELAY500:
        StartTime = millis();
        delay(500);
        printf_s(PSTR("DELAY: 500ms\n"));
        break;

      case DELAY1000:
        StartTime = millis();
        delay(1000);
        printf_s(PSTR("DELAY: 1000ms\n"));
        break;

      case DELAY1500:
        StartTime = millis();
        delay(1500);
        printf_s(PSTR("DELAY: 1500ms\n"));
        break;

      default:
        printf_s(PSTR("Unknown path command->check track.h\n"));
        break;
    }
    TimeSoFar += (millis() - StartTime);
    printf_s(PSTR("TrackTime: Estimated Time:%ldms Target Time:%ldms Time Used:%ldms Time Left:%ldms\n\n"),  TrackTimeEstimate, (int32_t) TargetTime * 1000, TimeSoFar, (int32_t) TargetTime * 1000 - TimeSoFar);  
  }
  StopRT();
  //spin here forever as we are done driving the path
  //comment this while loop if you want the Go Button to initiate another traversal of the path
  //otherwise have to hit the arduino reset and then Go Button to travese the path again
  //while (true);
}
