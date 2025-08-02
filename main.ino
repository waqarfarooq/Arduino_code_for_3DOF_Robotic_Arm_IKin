#include <math.h>

// Motor Pins
#define DIR1 8
#define PWM1 9
#define DIR2 7
#define PWM2 6
#define DIR3 5
#define PWM3 4

// Encoder Pins 
#define EN1_A 2
#define EN1_B 3
#define EN2_A 18
#define EN2_B 19
#define EN3_A 20
#define EN3_B 21

// CPRs
const int CPR1 = 7560;
const int CPR2 = 7560;
const int CPR3 = 1680;

const float stepsPerDegree1 = CPR1 / 360.0;
const float stepsPerDegree2 = CPR2 / 360.0;
const float stepsPerDegree3 = CPR3 / 360.0;

// Link Dimensions 
const float BaseHeight = 180;
const float ForeArm = 160;
const float Wrist = 100;

// Encoder variables
volatile long encoderCount1 = 0;
volatile long encoderCount2 = 0;
volatile long encoderCount3 = 0;

volatile int lastEncoded1 = 0;
volatile int lastEncoded2 = 0;
volatile int lastEncoded3 = 0;

// Target and PID state
long target1 = 0, target2 = 0, target3 = 0;
bool targetReached1 = true, targetReached2 = true, targetReached3 = true;

float previousTime1 = 0, previousTime2 = 0, previousTime3 = 0;
float ePrevious1 = 0, ePrevious2 = 0, ePrevious3 = 0;
float eIntegral1 = 0, eIntegral2 = 0, eIntegral3 = 0;

// PID Constants 
float kp1 = 1.0, ki1 = 0.0, kd1 = 0.0;
float kp2 = 1.5, ki2 = 0.0, kd2 = 0.0;
float kp3 = 1.2, ki3 = 0.0, kd3 = 0.0;

// Home IK Angles
bool homeSet = false;
float homeTheta1 = 0, homeTheta2 = 0, homeTheta3 = 0;

void setup() {
  Serial.begin(9600);

  pinMode(DIR1, OUTPUT); pinMode(PWM1, OUTPUT);
  pinMode(DIR2, OUTPUT); pinMode(PWM2, OUTPUT);
  pinMode(DIR3, OUTPUT); pinMode(PWM3, OUTPUT);

  pinMode(EN1_A, INPUT_PULLUP); pinMode(EN1_B, INPUT_PULLUP);
  pinMode(EN2_A, INPUT_PULLUP); pinMode(EN2_B, INPUT_PULLUP);
  pinMode(EN3_A, INPUT_PULLUP); pinMode(EN3_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(EN1_A), handleEncoder1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(EN1_B), handleEncoder1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(EN2_A), handleEncoder2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(EN2_B), handleEncoder2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(EN3_A), handleEncoder3, CHANGE);
  attachInterrupt(digitalPinToInterrupt(EN3_B), handleEncoder3, CHANGE);

  Serial.println("Enter X Y Z coordinates:");
  
}

void loop() {

  if (targetReached1 && targetReached2 && targetReached3) {
    if (Serial.available()) {
      float x = Serial.parseFloat();
      float y = Serial.parseFloat();
      float z = Serial.parseFloat();
      while (Serial.available()) Serial.read();

      float A = sqrt(x * x + y * y);
      float B = z - BaseHeight;
      float D = ForeArm * ForeArm - A * A - B * B - Wrist * Wrist;

      float a = D + 2 * A * Wrist;
      float b = -4 * B * Wrist;
      float c = D - 2 * A * Wrist;

      float discriminant = b * b - 4 * a * c;
      if (discriminant < 0) {
        Serial.println("Unreachable position");
        return;
      }

      float t = (-b + sqrt(discriminant)) / (2 * a);
      float theta3 = 2 * atan2(t, 1);
      float theta1 = atan2(y, x);
      float j = B + Wrist * sin(theta3);
      float k = A + Wrist * cos(theta3);
      float theta2 = atan2(j, k);

      // rad2deg
      theta1 = degrees(theta1);
      theta2 = degrees(theta2);
      theta3 = degrees(theta3);

      if (!homeSet) {
        homeTheta1 = theta1;
        homeTheta2 = theta2;
        homeTheta3 = theta3;
        homeSet = true;
        Serial.println("Home position set.");
      }

      float delta1 = theta1 - homeTheta1;
      float delta2 = theta2 - homeTheta2;
      float delta3 = theta3 - homeTheta3;

      target1 =  delta1 * stepsPerDegree1;
      target2 =  delta2 * stepsPerDegree2;
      target3 =  delta3 * stepsPerDegree3;

      targetReached1 = false;
      targetReached2 = false;
      targetReached3 = false;

      Serial.print("Moving to Theta1: "); Serial.print(theta1);
      Serial.println(", Theta2: "); Serial.print(theta2);
      Serial.println(", Theta3: "); Serial.println(theta3);
    }
  } else {
    if (!targetReached1) {
      float u1 = pidController(target1, encoderCount1, &previousTime1, &ePrevious1, &eIntegral1, kp1, ki1, kd1);
      moveMotor(DIR1, PWM1, u1);
      if (abs(encoderCount1 - target1) < 10) {
        analogWrite(PWM1, 0);
        targetReached1 = true;
        Serial.println("Motor 1 reached target");
      }
    }

    if (!targetReached2) {
      float u2 = pidController(target2, encoderCount2, &previousTime2, &ePrevious2, &eIntegral2, kp2, ki2, kd2);
      moveMotor(DIR2, PWM2, u2);
      if (abs(encoderCount2 - target2) < 10) {
        analogWrite(PWM2, 0);
        targetReached2 = true;
        Serial.println("Motor 2 reached target");
      }
    }

    if (!targetReached3) {
      float u3 = pidController(target3, encoderCount3, &previousTime3, &ePrevious3, &eIntegral3, kp3, ki3, kd3);
      moveMotor(DIR3, PWM3, u3);
      if (abs(encoderCount3 - target3) < 10) {
        analogWrite(PWM3, 0);
        targetReached3 = true;
        Serial.println("Motor 3 reached target");
        

      }
    }
  }

  delay(30);
}

// PID Controller 
float pidController(long target, long count, float* prevTime, float* ePrev, float* eInt, float kp, float ki, float kd) {
  long currentTime = micros();
  float deltaT = (currentTime - *prevTime) / 1e6;
  if (deltaT <= 0) deltaT = 1e-3;

  long error = target - count;
  float derivative = (error - *ePrev) / deltaT;
  *eInt += error * deltaT;

  float u = kp * error; //+ kd * derivative + ki * (*eInt);

  *prevTime = currentTime;
  *ePrev = error;

  return u;
}

//  Motor Control 
void moveMotor(int dirPin, int pwmPin, float u) {
  float speed = fabs(u);
  if (speed > 255) 
  {speed = 255;}
  else if (speed < 70 && speed > 0) 
  {speed = 70;}

if (u>=0)
{
  digitalWrite(dirPin, LOW);
}
else 
{digitalWrite(dirPin, HIGH);
}
  analogWrite(pwmPin, speed);
}

// Encoder Interrupts
void handleEncoder1() {
  int MSB = digitalRead(EN1_A);
  int LSB = digitalRead(EN1_B);
  int encoded = (MSB << 1) | LSB;
  int sum = (lastEncoded1 << 2) | encoded;

  if (sum == 0b1101 || sum == 0b0100 || sum == 0b0010 || sum == 0b1011) encoderCount1++;
  if (sum == 0b1110 || sum == 0b0111 || sum == 0b0001 || sum == 0b1000) encoderCount1--;

  lastEncoded1 = encoded;
}

void handleEncoder2() {
  int MSB = digitalRead(EN2_A);
  int LSB = digitalRead(EN2_B);
  int encoded = (MSB << 1) | LSB;
  int sum = (lastEncoded2 << 2) | encoded;

  if (sum == 0b1101 || sum == 0b0100 || sum == 0b0010 || sum == 0b1011) encoderCount2--;
  if (sum == 0b1110 || sum == 0b0111 || sum == 0b0001 || sum == 0b1000) encoderCount2++;

  lastEncoded2 = encoded;
}

void handleEncoder3() {
  int MSB = digitalRead(EN3_A);
  int LSB = digitalRead(EN3_B);
  int encoded = (MSB << 1) | LSB;
  int sum = (lastEncoded3 << 2) | encoded;

  if (sum == 0b1101 || sum == 0b0100 || sum == 0b0010 || sum == 0b1011) encoderCount3--;
  if (sum == 0b1110 || sum == 0b0111 || sum == 0b0001 || sum == 0b1000) encoderCount3++;

  lastEncoded3 = encoded;
}