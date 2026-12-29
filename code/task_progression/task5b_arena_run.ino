/*
* Team Id: 2183
* Author List: Krishna Gorai, Rahul Mahato
* Filename: KB_2183_Task5B.ino
* Theme: KrishiBalancer
* Functions: rotateMotor(int, int), handleBluetooth(), handleArmSequence(), setup(), loop()
* Global Variables: mpu, encLeft, encRight, servo1, servo2, gripOpen, gripClose, armUp, armDown, currentArmPos,
* pitchAngle, pitchSetpoint, pitchOutput, PITCH_KP, PITCH_KI, PITCH_KD, pitchPID,
* speedInput, speedSetpoint, speedOutput, SPEED_KP, SPEED_KI, SPEED_KD, speedPID,
* lastEncL, lastEncR, lastSpeedTime, turnPWM, targetSpeed, sequenceState, sequenceTimer, sequenceType
*/

#include <Wire.h>           // I2C bus for sensors (MPU6050 uses this)
#include <MPU6050_light.h>  // MPU6050 IMU library (gives angle & gyro data)
#include <PID_v1.h>         // PID control library (used for balance + speed)
#include <Encoder.h>        // Encoder library for wheel position/speed
#include <Servo.h>          // Servo control for arm and gripper

/* ----------MPU ----------*/
// Variable Name: mpu - MPU6050 IMU object, used to read gyro/acc and give tilt angles
MPU6050 mpu(Wire);  

/* ---------- ENCODERS --------- */
// Variable Name: encLeft - Left wheel encoder object connected to pins 7 and 8
Encoder encLeft(7, 8);   
// Variable Name: encRight - Right wheel encoder object connected to pins 2 and 3
Encoder encRight(2, 3);  

/* ========== SERVOS & BUZZER ========== */
// Variable Name: servo1 - Arm servo object, moves arm up/down
Servo servo1;  
// Variable Name: servo2 - Gripper servo object, opens and closes the gripper
Servo servo2; 

// SERVO1_PIN : pin connected to arm  servo
// SERVO2_PIN : pin connected to gripper servo 
#define SERVO1_PIN 11
#define SERVO2_PIN 10
#define BUZZER_PIN A1  // BUZZER_PIN : pin connected to buzzer for sound indication

// Servo Positions
int gripOpen = 0;
int gripClose = 50;
int armUp = 65;
int armDown = 5;

// currentArmPos: to track current positions (Arm)
int currentArmPos = armDown;

/* ========== MOTOR PINS ========== */
// ENA : PWM pin for left motor speed control 
// IN1, IN2 : Direction control pins for left motror 
#define ENA 6   
#define IN1 A2  
#define IN2 A3

// ENB : PWM pin for right motor speed control
// IN3 ,IN4 : Direction control pins for right motor
#define ENB 5  
#define IN3 9  
#define IN4 4

/* ========== CONSTANTS ========== */
#define MOTOR_DEADBAND 8
#define PID_MIN_LIMIT -255
#define PID_MAX_LIMIT 255

// ----------- FIXED TILT LIMIT FOR OBSTACLES ------------
#define MAX_TILT_FROM_SPEED 12
#define FALL_ANGLE 35

#define MOVE_SPEED_TARGET 95  // default forward/back speed
#define TURN_SPEED 20         // turning contribution

// Smooth acceleration number Lower = smoother start/stop
double acceleration = 2.3;

/* ========== PIDs ========== */
// Variable Name: pitchAngle - Current tilt angle from MPU
double pitchAngle = 0;
// Variable Name: pitchSetpoint - Natural balance point of the robot
double pitchSetpoint = -0.729;  
double pitchOutput = 0;

// Inner PID (Balance)
double PITCH_KP = 45.30;
double PITCH_KI = 0.040;
double PITCH_KD = 1.34500;
PID pitchPID(&pitchAngle, &pitchOutput, &pitchSetpoint, PITCH_KP, PITCH_KI, PITCH_KD, DIRECT);

// Outer PID (Speed)
double speedInput = 0;
double speedSetpoint = 0;
double speedOutput = 0;

// Speed PID tuned to be gentler and push small obstacles
double SPEED_KP = 0.045;
double SPEED_KI = 0.008;
double SPEED_KD = 0.001;
PID speedPID(&speedInput, &speedOutput, &speedSetpoint, SPEED_KP, SPEED_KI, SPEED_KD, DIRECT);

/* ========== VARIABLES ========== */
long lastEncL = 0;
long lastEncR = 0;
unsigned long lastSpeedTime = 0;
float turnPWM = 0;
// Variable Name: targetSpeed - Commanded speed received from bluetooth
float targetSpeed = 0;  

/* ========== ARM SEQUENCE VARIABLES ========== */
int sequenceState = 0;
unsigned long sequenceTimer = 0;
int sequenceType = 0;
const int SEQUENCE_DELAY = 300;

/* -------------------------- MOTOR CONTROL ------------------------------- */

/*
* Function Name: rotateMotor
* Input: left -> integer value for left motor PWM (-255 to 255)
* right -> integer value for right motor PWM (-255 to 255)
* Output: None
* Logic: 1. Checks if input is within deadband; if so, sets to 0.
* 2. Constrains input values between -255 and 255.
* 3. Sets the direction pins (IN1/IN2/IN3/IN4) based on the sign of the input.
* 4. Writes the absolute value of the input to the PWM pins (ENA/ENB).
* Example Call: rotateMotor(100, -100);
*/
void rotateMotor(int left, int right) {
  if (abs(left) < MOTOR_DEADBAND) left = 0;
  if (abs(right) < MOTOR_DEADBAND) right = 0;

  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  // set directions: HIGH/LOW on direction pins
  digitalWrite(IN1, left >= 0);
  digitalWrite(IN2, left < 0);
  digitalWrite(IN3, right < 0);
  digitalWrite(IN4, right >= 0);

  // write PWM speed (absolute value)
  analogWrite(ENA, abs(left));
  analogWrite(ENB, abs(right));
}

/* --------------------------------------------      BLUETOOTH     ---------------------------------------------- */

/*
* Function Name: handleBluetooth
* Input: None (Reads data from Serial buffer)
* Output: None
* Logic: 1. Checks if data is available on Serial.
* 2. Reads the character command.
* 3. Executes actions based on the character:
* - Movement (F, B, L, R, O) updates targetSpeed and turnPWM.
* - Arm Sequences (K, G) sets sequenceType and sequenceState.
* - Manual Arm (U, D) adjusts currentArmPos.
* - Gripper (H, E) writes to servo2.
* - Buzzer (V, v) controls buzzer tone.
* Example Call: handleBluetooth();
*/
void handleBluetooth() {
  if (Serial.available() > 0) {
    char data = Serial.read();

    if (data != 'v') tone(BUZZER_PIN, 3000, 10);

    switch (data) {
      case 'F':
        targetSpeed = MOVE_SPEED_TARGET;
        Serial.println("Fwd");
        break;
      case 'B':
        targetSpeed = -MOVE_SPEED_TARGET;
        Serial.println("Back");
        break;
      case 'L':
        turnPWM = TURN_SPEED;   // positive turn => left motor boosted
        Serial.println("Left");
        break;
      case 'R':
        turnPWM = -TURN_SPEED;     // negative turn => right motor boosted
        Serial.println("Right");
        break;
      case 'O':
        targetSpeed = 0;
        turnPWM = 0;
        Serial.println("Stop");
        break;

      // -----------------------    ARM CONTROLS     -----------------------------------

      case 'K':  // Keep the object (Down open Up)
        sequenceType = 1;
        sequenceState = 1;
        currentArmPos = armDown;
        servo1.write(currentArmPos);
        sequenceTimer = millis();
        Serial.println("Seq: Keep");
        break;

      case 'G':  // Grab the object (Down close Up)
        sequenceType = 2;
        sequenceState = 1;
        currentArmPos = armDown;
        servo1.write(currentArmPos);
        sequenceTimer = millis();
        Serial.println("Seq: Grab");
        break;

      case 'U':  // manual arm Up by 5 degree
        currentArmPos += 5;
        if (currentArmPos > 180) currentArmPos = 180;
        servo1.write(currentArmPos);
        Serial.println("Arm +5");
        break;

      case 'D':  // manual arm Down by 5 degree
        currentArmPos -= 5;
        if (currentArmPos < 0) currentArmPos = 0;
        servo1.write(currentArmPos);
        Serial.println("Arm -5");
        break;

      case 'H':
        servo2.write(gripClose);
        Serial.println("Close");
        break;
      case 'E':
        servo2.write(gripOpen);
        Serial.println("Open");
        break;

      case 'V': tone(BUZZER_PIN, 2000); break;  // Buzzer on
      case 'v': noTone(BUZZER_PIN); break;      // Buzzer off
    }
  }
}

/* ========== SEQUENCE MANAGER ========== */

/*
* Function Name: handleArmSequence
* Input: None
* Output: None
* Logic: Handles non-blocking timed sequences for the arm using millis().
* 1. Checks if sequenceState is active (non-zero).
* 2. If SEQUENCE_DELAY has passed:
* - State 1: Operates gripper (open/close) based on sequenceType, then moves to State 2.
* - State 2: Raises arm to armUp position, then resets sequenceState to 0 (done).
* Example Call: handleArmSequence();
*/
void handleArmSequence() {
  if (sequenceState == 0) return;  // nothing to do

  if (millis() - sequenceTimer > SEQUENCE_DELAY) {
    if (sequenceState == 1) {
      // step 1: open or close grip depending on type
      if (sequenceType == 1) servo2.write(gripOpen);
      else if (sequenceType == 2) servo2.write(gripClose);
      sequenceState = 2;
      sequenceTimer = millis();
    } else if (sequenceState == 2) {
      // step 2: raise the arm
      currentArmPos = armUp;
      servo1.write(currentArmPos);
      sequenceState = 0;  // done
    }
  }
}

/* ================= SETUP =================== */

/*
* Function Name: setup
* Input: None
* Output: None
* Logic: 1. Initializes Serial communication.
* 2. Configures pin modes for motors and buzzer.
* 3. Attaches servos and sets initial positions.
* 4. Initializes Wire and MPU6050, sets offsets.
* 5. Configures PID controllers for Pitch and Speed (limits, sample time, mode).
* Example Call: Called automatically by the Operating System (Arduino)
*/
void setup() {
  Serial.begin(9600);
  // pin modes for motor driver and buzzer
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  noTone(BUZZER_PIN);


  // attach servos and move to starting positions
  servo1.attach(SERVO1_PIN);
  servo2.attach(SERVO2_PIN);
  servo1.write(currentArmPos);
  servo2.write(gripOpen);
  rotateMotor(0, 0);

  Wire.begin();
  mpu.begin();
  delay(100);

  // fine offsets for MPU to reduce drift (tuned values)
  mpu.setGyroOffsets(-1.06, -1.99, -1.14);
  mpu.setAccOffsets(0.025, 0.025, -0.02);


  // PID setup for balance
  pitchPID.SetOutputLimits(PID_MIN_LIMIT, PID_MAX_LIMIT);
  pitchPID.SetSampleTime(4);
  pitchPID.SetMode(AUTOMATIC);


  // speed PID affects tilt setpoint (outer loop)
  speedPID.SetOutputLimits(-MAX_TILT_FROM_SPEED, MAX_TILT_FROM_SPEED);
  speedPID.SetSampleTime(40);
  speedPID.SetMode(AUTOMATIC);

  lastSpeedTime = millis();
}

/* ====================  LOOP =============== */

/*
* Function Name: loop
* Input: None
* Output: None
* Logic: 1. Calls handleBluetooth() to process commands.
* 2. Calls handleArmSequence() to manage servo animations.
* 3. Updates MPU to get current pitchAngle.
* 4. Checks for fall condition (abs(pitchAngle) > FALL_ANGLE); if fallen, stops motors and resets PIDs.
* 5. Runs Speed PID loop every 40ms:
* - Reads encoders, calculates speedInput.
* - Adjusts speedSetpoint with acceleration logic.
* - Computes speedOutput to adjust tilt.
* 6. Updates pitchSetpoint based on speedOutput.
* 7. Runs Pitch PID to maintain balance.
* 8. Calculates motor speeds mixing Pitch PID output and Turning PWM.
* 9. Calls rotateMotor() to drive the wheels.
* Example Call: Called automatically by the Operating System (Arduino)
*/
void loop() {
  handleBluetooth();    // read commands
  handleArmSequence();  // run any servo sequences


  // update the IMU and read pitch (tilt forward/back)
  mpu.update();
  pitchAngle = mpu.getAngleY();
  // emergency stop if robot falls
  if (abs(pitchAngle) > FALL_ANGLE) {
    rotateMotor(0, 0);  // cut motors
    targetSpeed = 0;
    speedSetpoint = 0;
    turnPWM = 0;
    noTone(BUZZER_PIN);
    // briefly reset PIDs to avoid windup
    pitchPID.SetMode(MANUAL);
    speedPID.SetMode(MANUAL);
    pitchPID.SetMode(AUTOMATIC);
    speedPID.SetMode(AUTOMATIC);
    return;  // skip rest of loop this cycle
  }

  unsigned long now = millis();
  // speed loop runs every ~40 ms
  if (now - lastSpeedTime >= 40) {
    long encL = encLeft.read();
    long encR = encRight.read();
    long dL = encL - lastEncL;
    long dR = encR - lastEncR;
    lastEncL = encL;
    lastEncR = encR;

    speedInput = (dL + dR) * 0.5;

    // Smoother Acceleration Logic:
    if (speedSetpoint < targetSpeed) {
      speedSetpoint += acceleration;
      if (speedSetpoint > targetSpeed) speedSetpoint = targetSpeed;
    } else if (speedSetpoint > targetSpeed) {
      speedSetpoint -= acceleration;
      if (speedSetpoint < targetSpeed) speedSetpoint = targetSpeed;
    }

    speedPID.Compute();  // outer loop: compute how much tilt to add for speed
    lastSpeedTime = now;
  }


  // combine speed output to change pitch setpoint (tilt target)
  pitchSetpoint = -0.729 + speedOutput;

  // inner loop: keep robot balanced
  pitchPID.Compute();

  // motor outputs: balance + turning offset
  double motorLeft = pitchOutput + turnPWM;
  double motorRight = pitchOutput - turnPWM;
  rotateMotor((int)motorLeft, (int)motorRight);
}