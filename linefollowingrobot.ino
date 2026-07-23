#include <ECE3.h>

// #define DEBUG
#define D_SAMPLE_SIZE 10

/* Sensor Values */
uint16_t sensorValues[8]; // right -> left, 0 -> 7

/* Sensor Fusion Data */
const uint16_t minimums[8] = {567,	476,	453,	476,	453,	453,	499,	636};
const uint16_t maximums[8] = {1933,	1694,	1857,	1486,	1043,	1300,	1857,	1864};
const int8_t weights[8] = {-8,-4,-2,-1,1,2,4,8};

/* PD Constants */
float kP = 10.0f;
float kD = 30.0f;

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
uint8_t baseSpd = 40; // Base Speed (0-255)
int16_t leftSpd; // Left Motor Speed
int16_t rightSpd; // Right Motor Speed
int16_t correction; // Correction Applied to Left/Right Motor Speed

/* Misc. */
float output; // Sensor Fusion Output
float outputHistory[D_SAMPLE_SIZE] = {0}; // Sensor Fusion Output history (for derivative term)
int historyIndex = 0;
const uint16_t lineLostThreshold = 450; // threshold sensor sum reading for black line to be considered lost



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

  const int16_t MAX_SPEED = 110;
  const int16_t MIN_SPEED = 30;
  const float QUADRATIC_DROP_FACTOR = 1.3f;

  // Calculate smooth, continuous dynamic speed
  int16_t dynamicSpeed = (int16_t)(MAX_SPEED - (output * output * QUADRATIC_DROP_FACTOR));
  baseSpd = (uint8_t)constrain(dynamicSpeed, MIN_SPEED, MAX_SPEED);

  float errorDerivative = output - outputHistory[historyIndex];
  float pTerm = kP * output;
  float dTerm = kD * errorDerivative;
  correction = (int16_t)(pTerm + dTerm);

/*
  // ANTI-WHIPLASH CLAMP:
  // If the line is on the right (pTerm < 0), correction must NEVER become positive!
  if (pTerm < 0 && correction > 0) {
    correction = (int16_t)(pTerm * 0.5f); // Step down to a gentle return
  }
  // If the line is on the left (pTerm > 0), correction must NEVER become negative!
  if (pTerm > 0 && correction < 0) {
    correction = (int16_t)(pTerm * 0.5f);
  }
*/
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

// Right Motor Direction & Drive
  if (rightSpd < 0) {
    digitalWrite(right_dir_pin, HIGH); // Reverse direction
    analogWrite(right_pwm_pin, abs(rightSpd));
  } else {
    digitalWrite(right_dir_pin, LOW);  // Forward direction
    analogWrite(right_pwm_pin, rightSpd);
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


float sensorFusion(uint16_t sensorValues[]) {
  float output = 0.0f;
  uint16_t sum = 0;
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
  if (sum < lineLostThreshold) {
    if (lastValidOutput < 0) {
      return -8.0f;
    }
    else {
      return 8.0f;
    }
  }
  /*
  if (sum > 7900) { 
    analogWrite(left_pwm_pin, 0);
    analogWrite(right_pwm_pin, 0);
    digitalWrite(left_nslp_pin, LOW); 
    digitalWrite(right_nslp_pin, LOW);
  while(1); // Freeze code execution here forever until reset button is hit
  }
  */

  output /= (float)sum;
  lastValidOutput = output;
  return output;

}
