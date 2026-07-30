#include <ECE3.h>

// #define DEBUG
#define D_SAMPLE_SIZE 10
#define BLIND_DELAY 250 // ms to drive forward blindly to escape blackbar

/* Sensor Values */
uint16_t sensorValues[8]; // right -> left, 0 -> 7
uint16_t sum; // sum of normalized to 1000 sensor readings

/* Sensor Fusion Data */
const uint16_t minimums[8] = {567,	476,	453,	476,	453,	453,	499,	636};
const uint16_t maximums[8] = {1933,	1694,	1857,	1486,	1043,	1300,	1857,	1864};
const int8_t weights[8] = {-8,-4,-2,-1,1,2,4,8};

/* PD Constants */
float kP = 10.0f;
float kD = 50.0f;

/* Left Motor Pins */
const int left_nslp_pin=31; // nslp ==> awake & ready for PWM
const int left_dir_pin=29;
const int left_pwm_pin=40;

/* Right Motor Pins */
const int right_nslp_pin = 11;
const int right_dir_pin = 30;
const int right_pwm_pin = 39;

/* LED Pins */
const int LED_RF = 41; // yellow front right LED

/* Motor Speed */
uint8_t baseSpd; // Base Speed (0-255)
int16_t leftSpd; // Left Motor Speed
int16_t rightSpd; // Right Motor Speed
int16_t correction; // Correction Applied to Left/Right Motor Speed
const int16_t MAX_SPEED = 255;
const int16_t MIN_SPEED = 30;
const float QUADRATIC_DROP_FACTOR = 1.8f;

/* Misc. */
float output; // Sensor Fusion Output
float outputHistory[D_SAMPLE_SIZE] = {0}; // Sensor Fusion Output history (for derivative term)
int historyIndex = 0;
const uint16_t LINE_LOST = 450; // threshold for sum -> black line to be considered lost
const uint16_t BAR_THRESHOLD = 7900; // threshold for sum -> detect black horizontal bar 

/* States */
enum state {START_RUN, RETURN_RUN, FINISH};
state currentState = START_RUN;
uint8_t barDetectCount = 0; // Counter for consecutive black horizontal bar 
const uint8_t REQUIRED_BAR_DETECTIONS = 2; // threshold for barDetectCount to change states

/* Encoder Constants */
const int32_t DONUT_ENCODER_TARGET = 360; // encoder counts to a donut (180 degrees)



///////////////////////////////////
void setup() {
  pinMode(left_nslp_pin,OUTPUT);
  pinMode(left_dir_pin,OUTPUT);
  pinMode(left_pwm_pin,OUTPUT);

  pinMode(right_nslp_pin,OUTPUT);
  pinMode(right_dir_pin,OUTPUT);
  pinMode(right_pwm_pin,OUTPUT);
  
  digitalWrite(left_dir_pin,LOW);
  digitalWrite(right_dir_pin,LOW);
  
  #ifdef DEBUG
  digitalWrite(left_nslp_pin,LOW);
  digitalWrite(right_nslp_pin,LOW);
  #else
  digitalWrite(left_nslp_pin,HIGH);
  digitalWrite(right_nslp_pin,HIGH);
  #endif


  pinMode(LED_RF, OUTPUT);
  
  ECE3_Init();

// set the data rate in bits/second for serial data transmission
  Serial.begin(115200); 
  delay(2000); //Wait 2 seconds before starting 
  
}

void loop() {
  ECE3_read_IR(sensorValues);
  output = sensorFusion(sensorValues);

  switch (currentState) {
    case START_RUN:
      followLine();
      if (blackBarDetection()) {
        doDonut();
        currentState = RETURN_RUN;

        analogWrite(left_pwm_pin, MAX_SPEED);
        analogWrite(right_pwm_pin, MAX_SPEED);
        delay(BLIND_DELAY); // Drive forward blindly for BLIND_DELAY  ms to escape horizontal black bar
      }
      break;
    case RETURN_RUN:
      followLine();
      if (blackBarDetection()) {
        currentState = FINISH;
      }
      break;
    case FINISH:
      analogWrite(left_pwm_pin, 0);
      analogWrite(right_pwm_pin, 0);
      digitalWrite(left_nslp_pin, LOW); 
      digitalWrite(right_nslp_pin, LOW);
      while(1); // Freeze code execution here forever until reset is hit
      break;
  }
  
  #ifdef DEBUG
  Serial.print("Sensor Fusion Output: ");
  Serial.print(output);
  Serial.print("\tCorrection: ");
  Serial.print(correction);
  Serial.print("\tRightSpd: ");
  Serial.print(rightSpd);
  Serial.print("\tLeftSpd: ");
  Serial.println(leftSpd);
  #endif
  
  
    
}


void followLine() {
  // Calculate smooth, continuous dynamic speed (faster on straightaways when less error, slower when error is higher)
  int16_t dynamicSpeed = (int16_t)(MAX_SPEED - (output * output * QUADRATIC_DROP_FACTOR));
  baseSpd = (uint8_t)constrain(dynamicSpeed, MIN_SPEED, MAX_SPEED);

  float errorDerivative = output - outputHistory[historyIndex];
  float pTerm = kP * output;
  float dTerm = kD * errorDerivative;
  correction = (int16_t)(pTerm + dTerm);

  outputHistory[historyIndex] = output;
  historyIndex = (historyIndex + 1) % D_SAMPLE_SIZE; // loop index from 0 -> D_SAMPLE_SIZE - 1
  
  leftSpd = baseSpd - correction;
  rightSpd = baseSpd + correction;

  leftSpd = constrain(leftSpd, -60, 255);
  rightSpd = constrain(rightSpd, -60, 255);

  if (leftSpd < 0) {
    digitalWrite(left_dir_pin, HIGH); // Reverse direction
    analogWrite(left_pwm_pin, abs(leftSpd));
  } else {
    digitalWrite(left_dir_pin, LOW);  // Forward direction
    analogWrite(left_pwm_pin, leftSpd);
  }

  if (rightSpd < 0) {
    digitalWrite(right_dir_pin, HIGH); // Reverse direction
    analogWrite(right_pwm_pin, abs(rightSpd));
  } else {
    digitalWrite(right_dir_pin, LOW);  // Forward direction
    analogWrite(right_pwm_pin, rightSpd);
  } 

}

float sensorFusion(uint16_t sensorValues[]) {
  float output = 0.0f;
  sum = 0;
  size_t i;

  static float lastValidOutput = 0.0f;

  for (i = 0; i < 8; ++i) {
    if (sensorValues[i] < minimums[i]) {
      sensorValues[i] = 0;
    }
    else {
      sensorValues[i] -= minimums[i];
    }
    sensorValues[i] = ((uint32_t)sensorValues[i] * 1000) / maximums[i];

    if (sensorValues[i] > 1000) {
      sensorValues[i] = 1000;
    }
    
    if (sensorValues[i] < 250) {
      sensorValues[i] = 0;
    }

    sum += sensorValues[i];
    output += (float)sensorValues[i] * weights[i];


  }
  if (sum < LINE_LOST) {
    if (lastValidOutput < 0) {
      return -8.0f;
    }
    else {
      return 8.0f;
    }
  }

  output /= (float)sum;
  lastValidOutput = output;
  return output;

}

bool blackBarDetection() {
  if (sum > BAR_THRESHOLD) {
    barDetectCount++;
    if (barDetectCount >= REQUIRED_BAR_DETECTIONS) {
      barDetectCount = 0;
      return true;
    }
  }
  else {
    barDetectCount = 0;
  }
  return false;
}

void doDonut() {
  analogWrite(left_pwm_pin, 0);
  analogWrite(right_pwm_pin, 0);
  delay(100);

  resetEncoderCount_left();
  resetEncoderCount_right();

  digitalWrite(left_dir_pin, LOW);   // Forward
  digitalWrite(right_dir_pin, HIGH); // Reverse
  analogWrite(left_pwm_pin, 150);
  analogWrite(right_pwm_pin, 150);


  while (abs(getEncoderCount_left()) < DONUT_ENCODER_TARGET) {
    // Stall untill DONUT_ENCODER_TARGET reached
  }

  analogWrite(left_pwm_pin, 0);
  analogWrite(right_pwm_pin, 0);
  digitalWrite(right_dir_pin, LOW); // reset right wheel to forward
  delay(100);
  
  // Reset the derivative history to prevent a massive error spike upon returning
  for(int i = 0; i < D_SAMPLE_SIZE; i++) {
    outputHistory[i] = 0;
  }

}

