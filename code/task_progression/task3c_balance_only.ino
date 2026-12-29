#include <Wire.h>
#include <MPU6050_light.h>
#include <PID_v1.h>
#include <Encoder.h>

/* MPU  */
MPU6050 mpu(Wire);

/*  ENCODERS (LEFT & RIGHT MOTOR) */
// Left motor encoder connected to pins 7 and 8
Encoder encLeft(7, 8);
// Right motor encoder connected to pins 2 and 3
Encoder encRight(2, 3);

/*  MOTOR  DRIVER PINS  */
#define ENA 6
#define IN1 A2
#define IN2 A3

#define ENB 5
#define IN3 9
#define IN4 4

/*   GENERAL CONSTANTS  */
#define MOTOR_DEADBAND 8
#define PID_MIN_LIMIT -255
#define PID_MAX_LIMIT 255

#define MAX_TILT_FROM_SPEED 1.8   // Max tilt adjustment from speed PID (degrees)
#define FALL_ANGLE 35            // Safety angle: stop motors if bot falls


/*  INNER PID (BALANCE CONTROL) */
double pitchAngle = 0;
double pitchSetpoint = -0.729;
double pitchOutput = 0;

// Balance PID tuning values
double PITCH_KP = 38.5;
double PITCH_KI = 0.03;
double PITCH_KD = 0.80;
// balance PID controller
PID pitchPID(&pitchAngle, &pitchOutput, &pitchSetpoint,
             PITCH_KP, PITCH_KI, PITCH_KD, DIRECT);

/* OUTER PID (SPEED CONTROL)  
*/

double speedInput = 0;
double speedSetpoint = 0;     
double speedOutput = 0;
// Speed PID tuning values
double SPEED_KP = 0.1;
double SPEED_KI = 0.00;
double SPEED_KD = 0.0001;

//speed PID controller
PID speedPID(&speedInput, &speedOutput, &speedSetpoint,
             SPEED_KP, SPEED_KI, SPEED_KD, DIRECT);

/*   VARIABLES FOR SPEED CALCULATION */
long lastEncL = 0;   // Previous left encoder count
long lastEncR = 0;    // Previous right encoder count

unsigned long lastSpeedTime = 0;    // Last speed update time

/*  MOTOR CONTROL */
void rotateMotor(int left, int right) {

  if (abs(left) < MOTOR_DEADBAND) left = 0;
  if (abs(right) < MOTOR_DEADBAND) right = 0;
 
  // Set motor directions
  digitalWrite(IN1, left >= 0);
  digitalWrite(IN2, left < 0);

  digitalWrite(IN3, right < 0);
  digitalWrite(IN4, right >= 0);
 
  // Apply PWM speed
  analogWrite(ENA, constrain(abs(left), 0, 255));
  analogWrite(ENB, constrain(abs(right), 0, 255));
}

/*  SETUP FUNCTION 
*/
void setup() {
  Serial.begin(115200);

  // Motor pin modes
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  rotateMotor(0, 0);

// Initialize I2C and MPU6050
  Wire.begin();
  mpu.begin();
  delay(1000);
  // Calibrate MPU offsets 
  mpu.calcOffsets(true, true);
 
  // Balance PID settings
  pitchPID.SetOutputLimits(PID_MIN_LIMIT, PID_MAX_LIMIT);
  pitchPID.SetSampleTime(4);
  pitchPID.SetMode(AUTOMATIC);

// Speed PID settings
  speedPID.SetOutputLimits(-MAX_TILT_FROM_SPEED, MAX_TILT_FROM_SPEED);
  speedPID.SetSampleTime(40);
  speedPID.SetMode(AUTOMATIC);

  lastSpeedTime = millis();
}

/* MAIN LOOP
 */
void loop() {

  mpu.update();
   // Read pitch angle (Y-axis)
  pitchAngle = mpu.getAngleY();

  if (abs(pitchAngle) > FALL_ANGLE) {
    rotateMotor(0, 0);
    return;
  }

  //SPEED ESTIMATION USING ENCODERS 
  unsigned long now = millis();
  if (now - lastSpeedTime >= 40) {
 // Read current encoder values
    long encL = encLeft.read();
    long encR = encRight.read();
// Calculate change in encoder counts
    long dL = encL - lastEncL;
    long dR = encR - lastEncR;
// Save current values for next cycle
    lastEncL = encL;
    lastEncR = encR;
// Average speed of both wheels
    speedInput = (dL + dR) * 0.5; 

    lastSpeedTime = now;
  // Run speed PID
    speedPID.Compute();
  }

    // CASCADE CONTROL 
  pitchSetpoint = -0.725 + speedOutput;

     // BALANCE CONTROL
  pitchPID.Compute();

  rotateMotor(pitchOutput, pitchOutput);
}
