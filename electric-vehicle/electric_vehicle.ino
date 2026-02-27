// American Heritage Science Olympiad Demonstration Prototype of EV

// Point A to Point B in fastest time window and closest to Point B counts.

// Coach Satish Movva March 14, 2024

//



//This parameter is the only one you want to change at the event.  Use our laser measure,ent to target to get this 

//value and do not rely on teh event supervisor provided distance.

//Specify distance to travel here.  SciOly riles say anything between 7 to 10 meters and specified in increements.

//for example 7.12meters = 7120mm

#define DISTANCE  0.305f       //Make SURE that the f for float is specified.  for example 7.12f for 7.12 meters





//Include any library files we need

#include <Wire.h>                 //Arduino i2c communications standard library

#include <stdio.h>

#include <stdarg.h>

#include <Adafruit_MotorShield.h> //Adafruit Motor shield Library v1.1 and above





//AdaFruit Motor shield and Motor declaration and configurations

#define AFMS_I2C_ADDR               0x60    //i2c Address of Adafruit motor shield by default

#define MOTOR_MAX_SPEED             255     //Absolute max speed val is 255  

#define MOTOR_BASE_SPEED            127     //Some speed you determined was the optimal between min and max  

#define MOTOR_MIN_SPEED             15      //min val where wheel does not rotate

#define M1                          1       //Motor port M1 on controller

#define M2                          2       //Motor port M2 on controller

#define M3                          3       //Motor port M3 on controller

#define M4                          4       //Motor port M4 on controller

#define MOTOR_PULSES_PER_CIRCLE     260.0f  //# of encoder pulses for one full wheel rotation is 260.0f actual but reduce it if overshooting consistently

#define ENCODERPIN2                 2       //hardware interrupt capable digital pin 2 

#define ENCODERPIN3                 3       //hardware interrupt capable digital pin 3 

Adafruit_MotorShield AFMS;                  //Global Adafruit Motorshield object

Adafruit_DCMotor *Motors[5];                //Wont use zero element so declared size 5 to map M1..M4 easily

volatile long EncoderPulses[5] = {0,0,0,0,0};     //Wont use zero element so declared size 5 to map M1..M4.  M1=1, M2=2, M3=3, M4=4 

int equilibriumspeed = MOTOR_BASE_SPEED;

int lmspeed          = MOTOR_BASE_SPEED;

int rmspeed          = MOTOR_BASE_SPEED;

float DistanceOffset = 0.0;



#define IMU_I2C_ADDR                0x68     //MPU6050 Default i2c Address

struct imu_6050 {

  float  gyro_x;              //real time gyro X value

  float  gyro_y;              //real time gyro Y value

  float  gyro_z;              //real time gyro Z value

  float  gyro_x_cal;          //Calibrated Gyro X value We calibrate by colecting 1K readings, after go button pushed

  float  gyro_y_cal;          //Calibrated Gyro Y value We calibrate by colecting 1K readings, after go button pushed

  float  gyro_z_cal;          //Calibrated Gyro Z value We calibrate by colecting 1K readings, after go button pushed

  float  acc_x;               //real time accel X value

  float  acc_y;               //real time accel Y value

  float  acc_z;               //real time accel Z value

  float  acc_x_cal;           //Calibrated Accel X value We calibrate by colecting 1K readings, after go button pushed

  float  acc_y_cal;           //Calibrated Accel Y value We calibrate by colecting 1K readings, after go button pushed

  float  acc_total_vector;    //Combined direction vector

  int    temperature;         //temparature on MPU6050 chip die.  We dont care.

};

imu_6050 imu;                 //MPU 6050 IMU Object - Accel & Gyro with gyro calibrated values



struct imu_angles {

  float acc_angle_x;

  float acc_angle_y;

  float gyro_angle_x;

  float gyro_angle_y;

  float gyro_angle_z;

  float roll;

  float pitch;

  float yaw;

  float angle;

};

imu_angles angles;            //angles and vectors calculated from IMU values



struct  motor_pid {

  float targetangle = 0;

  float error = 0;

  float integral = 0;

  float derivative = 0;

  float last_error = 0;

  float Kp = 11;

  float Ki = 0.09;

  float Kd = 10;

  int   target_gyro_x;

};

motor_pid pid;                //PID control of motors





//Kalman Filter to see if we can get a more stable angle

float KalmanAngleRoll=0, KalmanUncertaintyAngleRoll=2*2;

float Kalman1DOutput[]={0,0};

void kalman_1d(float KalmanState, float KalmanUncertainty, float KalmanInput, float KalmanMeasurement) {

  KalmanState=KalmanState+0.004*KalmanInput;

  KalmanUncertainty=KalmanUncertainty + 0.004 * 0.004 * 4 * 4;

  float KalmanGain=KalmanUncertainty * 1/(1*KalmanUncertainty + 3 * 3);

  KalmanState=KalmanState+KalmanGain * (KalmanMeasurement-KalmanState);

  KalmanUncertainty=(1-KalmanGain) * KalmanUncertainty;

  Kalman1DOutput[0]=KalmanState; 

  Kalman1DOutput[1]=KalmanUncertainty;

}



// --- KALMAN FILTER PARAMETERS --- https://how2electronics.com/measure-pitch-roll-yaw-with-mpu6050-hmc5883l-esp32/

double Q_angle = 0.001;  // Process noise variance for the accelerometer

double Q_bias = 0.003;   // Process noise variance for the gyroscope bias

double R_measure = 0.03; // Measurement noise variance

double Kangle=0, Kbias = 0, Krate = 0; // Kalman filter state variables

double P[2][2] = {{0, 0}, {0, 0}};    // Error covariance matrix

double elapsedTime = 0.02;

double currentTime;

double previousTime;

double Kalman_dt(double angle, double gyroRate, double accelAngle ) {

// Predict

  Krate = gyroRate - Kbias;

  angle += elapsedTime * Krate;

 

  P[0][0] += elapsedTime * (elapsedTime * P[1][1] - P[0][1] - P[1][0] + Q_angle);

  P[0][1] -= elapsedTime * P[1][1];

  P[1][0] -= elapsedTime * P[1][1];

  P[1][1] += Q_bias * elapsedTime;

 

  // Update

  double S = P[0][0] + R_measure; // Estimate error

  double K[2];                    // Kalman gain

  K[0] = P[0][0] / S;

  K[1] = P[1][0] / S;

 

  double y = accelAngle - angle; // Angle difference

  angle += K[0] * y;

  Kbias += K[1] * y;

 

  double P00_temp = P[0][0];

  double P01_temp = P[0][1];

 

  P[0][0] -= K[0] * P00_temp;

  P[0][1] -= K[0] * P01_temp;

  P[1][0] -= K[1] * P00_temp;

  P[1][1] -= K[1] * P01_temp;

 

  return angle;

}







//Miscellanious constants

#define PI        3.14159f         

#define GOBUTTON  7                //Digital Pin where Go button is connected and pulls to ground on press



//Global Flags

#define VERBOSEOUTPUT true         //Change to false to speed up loops as printing takes up time

bool ManualDrive  =   false;       //true means motors wont power on so you can manually move the wheels or EV on track and see data on connected laptop serial mmonitor.  Useful for verifying # of encoder pulses and distance travelled on full wheel rotation



//Wheel and Motor assignment

#define WHEELDIAMETER         48   //diameter of tyre in mm

#define REAR_RIGHT_MOTOR      M1   //Rear Right motor connection port

#define FRONT_LEFT_MOTOR      M3   //Front Left motor connection port

#define FRONT_RIGHT_MOTOR     M2   //Front Right motor connection port

#define REAR_LEFT_MOTOR       M4   //Rear Left motor connection port

const int WheelCircumference = (PI * WHEELDIAMETER);  //Circumference of wheel, just calc it once as  Pi * D so you dont have to do it every loop



//Use printf_s because "printf" is not available on all Arduino boards and it doesnt print floats.

#define PRINT_FLOAT(x, y)   Serial.print(x); Serial.print(y); 

#define PRINTLN_FLOAT(x, y) Serial.print(x); Serial.print(y); Serial.println(""); 

int printf_s(const char* fmt, ...) {

  int len = 0;

  char buf[256]; //max size of printable string. vsnprintf will crop anything longer



  va_list arg_ptr;

  va_start(arg_ptr, fmt);

  len = vsnprintf(buf, 256, fmt, arg_ptr);

  va_end(arg_ptr);

  len = Serial.write((uint8_t*)buf, (size_t)(len + 1));

  return len;

}







//Read all about ISRs at this link: https://www.arduino.cc/reference/cs/language/functions/external-interrupts/attachinterrupt/

//Gets called by Arduino for every interrupt/pulse from Encoder line

//since this happens asynchronously regardless of what the main program is

//doing, we just update the global variable here.  Thats why EncoderPuleses is marked  

//"volatile" as it can change at any time.  ISRs have to be very lean/fast or we will miss interrupts

void FRONT_LEFT_MOTOR_ISR() {

  EncoderPulses[FRONT_LEFT_MOTOR]++;

}



void FRONT_RIGHT_MOTOR_ISR() {

  EncoderPulses[FRONT_RIGHT_MOTOR]++;

}





//stops the EV by setting motor to Release.  This does take the motor off "lock" so it rolls until momentum reaches zero

//You can aso try setting speed to 0 which causes motor to "lock" to maintain position on a grade for example

//but "braking" like that can cause wheel skid, so experiment to see which is better

void StopEV() {

  //Turn off motors  

  Motors[FRONT_RIGHT_MOTOR]->setSpeed(0);

  Motors[REAR_RIGHT_MOTOR]->setSpeed(0);

  Motors[FRONT_LEFT_MOTOR]->setSpeed(0);

  Motors[REAR_LEFT_MOTOR]->setSpeed(0);

  Motors[FRONT_RIGHT_MOTOR]->run(RELEASE); 

  Motors[FRONT_LEFT_MOTOR]->run(RELEASE); 

  Motors[REAR_RIGHT_MOTOR]->run(RELEASE); 

  Motors[REAR_LEFT_MOTOR]->run(RELEASE); 

  if (VERBOSEOUTPUT)

    printf_s("STOP:\r\n");

}





//Resets EncoderPulses accumulator to zero

//always make sure motor is stopped before reset or you can

//end up with remnant non-zero values in this accumalator as

//it gets updated in each ISR asynchronously

void ResetEncoder() {

  EncoderPulses[M1] = 0;

  EncoderPulses[M2] = 0;

  EncoderPulses[M3] = 0;

  EncoderPulses[M4] = 0;

  if (VERBOSEOUTPUT)

    printf_s("RE:  FRM:%ld FL:%ld RR:%ld RL:%ld\ r\n",  EncoderPulses[FRONT_RIGHT_MOTOR], EncoderPulses[FRONT_LEFT_MOTOR], EncoderPulses[REAR_RIGHT_MOTOR], EncoderPulses[REAR_LEFT_MOTOR]);

}



const long DistanceMM = DISTANCE * 1000;  //Convert distance given in meters to mm



//Standard arduino setup

void setup() {

  pinMode(ENCODERPIN2, INPUT_PULLUP); //Motor interrupt pin for encoder 

  pinMode(ENCODERPIN3, INPUT_PULLUP); //Motor interrupt pin for encoder 

  pinMode(GOBUTTON,    INPUT_PULLUP); //set the GPIO where go button is connected as pullup.  when button pushed it goes to low as button between GPIO and Ground

  

  Wire.begin();                     //initialize I2C

  Serial.begin(115200);               //initialize the serial port baud rate to 9600bps



  //DISTANCE OFFSET***************************

  if (DistanceMM >= 7000 && DistanceMM < 7250)

    DistanceOffset = 0;

  else if (DistanceMM >= 7250 && DistanceMM < 7500)

     DistanceOffset = 0;

  else if (DistanceMM >= 7500 && DistanceMM < 7750)

     DistanceOffset = -20;

  else if (DistanceMM >= 7750 && DistanceMM < 8000)

     DistanceOffset = -20;

  else if (DistanceMM >= 8000 && DistanceMM < 8250)

     DistanceOffset = -20;

  else if (DistanceMM >= 8250 && DistanceMM < 8500)

     DistanceOffset = -20;

  else if (DistanceMM >= 8500 && DistanceMM < 8750)

     DistanceOffset = -40;

  else if (DistanceMM >= 8750 && DistanceMM < 9000)

     DistanceOffset = -65;

  else if (DistanceMM >= 9000 && DistanceMM < 9250)

     DistanceOffset = -70;

  else if (DistanceMM >= 9250 && DistanceMM < 9500)

     DistanceOffset = -105;

  else if (DistanceMM >= 9500 && DistanceMM < 9750)

     DistanceOffset = -105;

  else if (DistanceMM >= 9750 && DistanceMM < 10000)

     DistanceOffset = -105;

  else if (DistanceMM >= 10000)

     DistanceOffset = -115;











  printf_s("\nAim Vehicle, press Go Button and do NOT touch vehicle again as IMU is calibrating just before vehicle starts moving.\n");

  while(digitalRead(GOBUTTON)) {     //wait here until Go Button is pressed

    delay(100);

  }

  

  delay(1000); //wait for any vehicle vibrations from button push to dampen



  if (!init_imu()){                 //Initialize the IMU

    printf_s("ADAFruit MPU6050 IMU not found.\n");

    while(true);                    //We cant go on, IMU not found

  }

  calibrate_imu();                        //Calibrate the GYRO in the IMU



  attachInterrupt(digitalPinToInterrupt(ENCODERPIN3), FRONT_RIGHT_MOTOR_ISR, RISING); //Attach interrupt service routine for encoder A from Motor options: CHANGE, RISING, FALLING, LOW

  delay(100);



  attachInterrupt(digitalPinToInterrupt(ENCODERPIN2), FRONT_LEFT_MOTOR_ISR, RISING); //Attach interrupt service routine for encoder A from Motor options: CHANGE, RISING, FALLING, LOW

  delay(100);



  //Instantiate Motor Shield and Motor objects

  AFMS       = Adafruit_MotorShield();

  Motors[M1] = AFMS.getMotor(M1);  //Pointer to a Motor object for M1 Port

  Motors[M2] = AFMS.getMotor(M2);  //Pointer to a Motor object for M2 Port

  Motors[M3] = AFMS.getMotor(M3);  //Pointer to a Motor object for M3 Port

  Motors[M4] = AFMS.getMotor(M4);  //Pointer to a Motor object for M4 Port



  if (!AFMS.begin()) {             //Start motor shield with the default frequency 1.6KHz

    printf_s("AdaFruit MotorShield not found. \r\n");

    while (true);                  //we cant go on. No motor shield found

  }



  if (VERBOSEOUTPUT) 

    printf_s("AdaFruit Motor Shield found. \r\n");  

  

  Motors[FRONT_RIGHT_MOTOR]->setSpeed(rmspeed);

  Motors[REAR_RIGHT_MOTOR]->setSpeed(rmspeed);

  Motors[FRONT_LEFT_MOTOR]->setSpeed(lmspeed);

  Motors[REAR_LEFT_MOTOR]->setSpeed(lmspeed);

  if (!ManualDrive) {

    Motors[FRONT_RIGHT_MOTOR]->run(BACKWARD);

    Motors[REAR_RIGHT_MOTOR]->run(BACKWARD);

    Motors[FRONT_LEFT_MOTOR]->run(BACKWARD);

    Motors[REAR_LEFT_MOTOR]->run(BACKWARD);  

  }

}





void loop() {

  static int loopcount = 0;

  static int straight  = 0;

  

  long FrontLeftWheel_DistTravelled  = 0;

  long FrontRightWheel_DistTravelled = 0;

  long Drift = 0;

  long TotalDistTravelled = 0;



  read_imu();

  calc_angles();



  if (loopcount < 6){

    loopcount++;

  }

  else {

    loopcount = 0;

    if (abs(pid.targetangle - angles.angle) < 2){ // was 3

      if (straight < 20){ //was 20

        straight++;

      }

      else {

        straight = 0;

        equilibriumspeed = lmspeed;

      }

    }

    else {

      straight = 0;

    }

  }



  //driving

  int deltaangle = round(pid.targetangle - angles.angle); 



  if (deltaangle != 0 ){

    if (deltaangle > 30){ //was 30

      pid.target_gyro_x = 60;

    }

    else if (deltaangle < -30) { //was -30

      pid.target_gyro_x = -60;

    }

  }



  if (round(pid.target_gyro_x - imu.gyro_x) == 0){

    ;

  }

  else if (pid.target_gyro_x > imu.gyro_x){

    lmspeed += +1;

    if (lmspeed > MOTOR_MAX_SPEED)

      lmspeed = MOTOR_MAX_SPEED;

    else if (lmspeed < MOTOR_MIN_SPEED)

      lmspeed = MOTOR_MIN_SPEED;

  }

  else {

    lmspeed += -1;

    if (lmspeed > MOTOR_MAX_SPEED)

      lmspeed = MOTOR_MAX_SPEED;

    else if (lmspeed < MOTOR_MIN_SPEED)

      lmspeed = MOTOR_MIN_SPEED;

  }

  Motors[FRONT_RIGHT_MOTOR]->setSpeed(rmspeed);

  Motors[REAR_RIGHT_MOTOR]->setSpeed(rmspeed);

  Motors[FRONT_LEFT_MOTOR]->setSpeed(lmspeed);

  Motors[REAR_LEFT_MOTOR]->setSpeed(lmspeed);

  if (!ManualDrive) {

    Motors[FRONT_RIGHT_MOTOR]->run(BACKWARD);

    Motors[REAR_RIGHT_MOTOR]->run(BACKWARD);

    Motors[FRONT_LEFT_MOTOR]->run(BACKWARD);

    Motors[REAR_LEFT_MOTOR]->run(BACKWARD);  

  }





  if (VERBOSEOUTPUT){

    printf_s("LMSPPEED:%d RMSPEED:%d ", lmspeed, rmspeed);

    PRINT_FLOAT("Angle:", angles.angle);

    PRINT_FLOAT(" KalmanAngle1D:", KalmanAngleRoll);

    PRINT_FLOAT(" KalmanAngle_dt:", Kangle);

    printf_s("\nFL Encoder:%ld FR Encoder:%ld \n", EncoderPulses[FRONT_LEFT_MOTOR], EncoderPulses[FRONT_RIGHT_MOTOR]);

  }



  FrontLeftWheel_DistTravelled  = WheelCircumference * (EncoderPulses[FRONT_LEFT_MOTOR]  / MOTOR_PULSES_PER_CIRCLE);  //calculates distance travelled in mm

  FrontRightWheel_DistTravelled = WheelCircumference * (EncoderPulses[FRONT_RIGHT_MOTOR]  / MOTOR_PULSES_PER_CIRCLE);  //calculates distance travelled in mm



  Drift = (FrontLeftWheel_DistTravelled - FrontRightWheel_DistTravelled); //If drift is not zero, then vehicle not travelling in a straight line



  TotalDistTravelled =  max(FrontLeftWheel_DistTravelled, FrontRightWheel_DistTravelled);

  if (VERBOSEOUTPUT) {

    printf_s("FrontLeftWheel Distance Travelled: %ld mm FrontRightWheel Distance Travelled: %ld mm DRIFT: %ld TotalDistTravelled: %ld  DistanceLeft: %ld\n",  FrontLeftWheel_DistTravelled, FrontRightWheel_DistTravelled, Drift, TotalDistTravelled, (long) DistanceMM-TotalDistTravelled);

  }





  if (TotalDistTravelled >= (DistanceMM - DistanceOffset)) { //if you are overshooting all the time, see if you can stop earlier by subtracting some amount from distance

    StopEV();

    printf_s("FrontLeftWheel Distance Travelled: %ld mm FrontRightWheel Distance Travelled: %ld mm DRIFT: %ld TotalDistTravelled: %ld  DistanceLeft: %ld\n",  FrontLeftWheel_DistTravelled, FrontRightWheel_DistTravelled, Drift, TotalDistTravelled, (long) DistanceMM-TotalDistTravelled);

    printf_s("Exiting...\n");

    delay(2000); //for serial print to finish

    exit(0);

  }

}





bool init_imu(){

  Wire.beginTransmission(IMU_I2C_ADDR); 

  Wire.write(0x6B);  

  Wire.write(0x00);

  Wire.endTransmission();

                                              

  // //Configure the accelerometer to 8g

  // Wire.beginTransmission(IMU_I2C_ADDR); 

  // Wire.write(0x1C);   

  // Wire.write(0x10); 

  // Wire.endTransmission();

                                              

  // //Configure the gyro to 500dps

  // Wire.beginTransmission(IMU_I2C_ADDR);

  // Wire.write(0x1B);

  // Wire.write(0x08); 

  // Wire.endTransmission();



  return(true);                        

}



bool read_imu(){ 

  Wire.beginTransmission(0x68);  

  Wire.write(0x3B);

  Wire.endTransmission();

  Wire.requestFrom(0x68,14);    

  while(Wire.available() < 14);

                              

  imu.acc_x  = (Wire.read()<<8 | Wire.read()) / 16384.0;                                  

  imu.acc_y  = (Wire.read()<<8 | Wire.read()) / 16384.0;                                  

  imu.acc_z  = (Wire.read()<<8 | Wire.read()) / 16384.0;                                  

  imu.temperature   = Wire.read()<<8 | Wire.read();   



  previousTime = currentTime;

  currentTime = micros();

  elapsedTime = (currentTime - previousTime) / 1000000; // Divide to get seconds                                

  imu.gyro_x  = (Wire.read()<<8 | Wire.read()) / 131.0;                                 

  imu.gyro_y  = (Wire.read()<<8 | Wire.read()) / 131.0;                                 

  imu.gyro_z  = (Wire.read()<<8 | Wire.read()) / 131.0;   

  return(true);                            

}



void calc_angles(){

  // Calculating Roll and Pitch from the accelerometer data

  angles.acc_angle_x = (atan(imu.acc_y / sqrt(pow(imu.acc_x, 2) + pow(imu.acc_z, 2))) * 180 / PI) - imu.acc_x_cal; 

  angles.acc_angle_y = (atan(-1 * imu.acc_x / sqrt(pow(imu.acc_y, 2) + pow(imu.acc_z, 2))) * 180 / PI) - imu.acc_y_cal;

  

  // Correct the outputs with the calculated error values

  imu.gyro_x -= imu.gyro_x_cal; 

  imu.gyro_y -= imu.gyro_y_cal;

  imu.gyro_z -= imu.gyro_z_cal;

  // Currently the raw values are in degrees per seconds, deg/s, so we need to multiply by seconds (s) to get the angle in degrees

  angles.gyro_angle_x += imu.gyro_x * elapsedTime; // deg/s * s = deg

  angles.gyro_angle_y += imu.gyro_y * elapsedTime;

  angles.yaw += imu.gyro_z * elapsedTime;

  //combine accelerometer- and gyro-estimated angle values. 0.96 and 0.04 values are determined through trial and error 

  angles.roll  = 0.96 * angles.gyro_angle_x + 0.04 * angles.acc_angle_x;

  angles.pitch = 0.96 * angles.gyro_angle_y + 0.04 * angles.acc_angle_y;

  angles.angle = angles.roll; 



  kalman_1d(KalmanAngleRoll, KalmanUncertaintyAngleRoll, imu.gyro_x, angles.roll);

  KalmanAngleRoll=Kalman1DOutput[0]; 

  KalmanUncertaintyAngleRoll=Kalman1DOutput[1];



  //Kangle = Kalman_dt(Kangle, imu.gyro_x, atan2(imu.acc_y, imu.acc_z) * 180.0 / PI);

  //angles.angle = Kangle; //this or the 1d angle above.



  // if (VERBOSEOUTPUT){   

  //   //printf_s("angle: %d.%02d yaw: %d.%02d roll: %d.%02d  pitch: %d.%02d \n", FMT_FLOAT(angles.angle), FMT_FLOAT(angles.yaw), FMT_FLOAT(angles.roll), FMT_FLOAT(angles.pitch));

  //   Serial.print("Angle:");Serial.print(angles.angle);

  //   Serial.print(" Yaw:"); Serial.print(angles.yaw);

  //   Serial.print(" Pitch:"); Serial.print(angles.pitch);

  //   Serial.print(" Roll:"); Serial.print(angles.roll);

  //   Serial.println("");

  // }

}



bool calibrate_imu(){

  int cal_runs = 1000;

  for (int cal_int = 0; cal_int < cal_runs ; cal_int ++){                  

    read_imu(); 

    imu.acc_x_cal  += (atan((imu.acc_y) / sqrt(pow((imu.acc_x), 2) + pow((imu.acc_z), 2))) * 180 / PI);

    imu.acc_y_cal  += (atan(-1 * (imu.acc_x) / sqrt(pow((imu.acc_y), 2) + pow((imu.acc_z), 2))) * 180 / PI);                                 

    imu.gyro_x_cal += imu.gyro_x;

    imu.gyro_y_cal += imu.gyro_y; 

    imu.gyro_z_cal += imu.gyro_z;                                             

  }

  imu.acc_x_cal   = imu.acc_x_cal / cal_runs;

  imu.acc_y_cal   = imu.acc_y_cal / cal_runs;

  imu.gyro_x_cal /= cal_runs;                                                 

  imu.gyro_y_cal /= cal_runs;                                                 

  imu.gyro_z_cal /= cal_runs;

}
