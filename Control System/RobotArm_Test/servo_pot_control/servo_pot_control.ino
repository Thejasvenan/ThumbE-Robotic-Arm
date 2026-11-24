#include <Servo.h>

// Pins
const uint8_t WRIST_SERVO_PIN   = 7;
const uint8_t GRIPPER_SERVO_PIN = 4;
const uint8_t WRIST_POT_PIN     = A3;
const uint8_t GRIPPER_POT_PIN   = A2;

// Safe angle limits
const int WRIST_MIN_DEG   = 0;
const int WRIST_MAX_DEG   = 180;
const int GRIPPER_MIN_DEG = 0;
const int GRIPPER_MAX_DEG = 180;

// Filter & deadband settings
const float SMOOTHING  = 0.2f; // Low-pass filter (0..1)
const int DEADBAND_DEG = 1;    // Prevents servo buzz when static

Servo myservo1;
Servo myservo2;

float angle1Filtered = 0;
float angle2Filtered = 0;
int lastAngle1       = -1;
int lastAngle2       = -1;

// Reads ADC with multiplexer settling delay and 4-sample averaging
int readPotClean(uint8_t pin, int minDeg, int maxDeg) {
  analogRead(pin);            // Dummy read to switch ADC multiplexer
  delayMicroseconds(100);     // Allow sample-and-hold capacitor to settle
  
  int sum = 0;
  for (int i = 0; i < 4; i++) {
    sum += analogRead(pin);   // Average 4 consecutive readings
  }
  int raw = sum / 4;
  
  int deg = map(raw, 0, 1023, minDeg, maxDeg);
  return constrain(deg, minDeg, maxDeg);
}

void setup() {
  Serial.begin(115200);

  // Seed filters before attaching servos to prevent violent power-up sweeps
  angle1Filtered = readPotClean(WRIST_POT_PIN, WRIST_MIN_DEG, WRIST_MAX_DEG);
  angle2Filtered = readPotClean(GRIPPER_POT_PIN, GRIPPER_MIN_DEG, GRIPPER_MAX_DEG);

  lastAngle1 = (int)angle1Filtered;
  lastAngle2 = (int)angle2Filtered;

  myservo1.attach(WRIST_SERVO_PIN, 544, 2400);
  myservo2.attach(GRIPPER_SERVO_PIN, 544, 2400);

  myservo1.write(lastAngle1);
  myservo2.write(lastAngle2);
}

void loop() {
  int target1 = readPotClean(WRIST_POT_PIN, WRIST_MIN_DEG, WRIST_MAX_DEG);
  int target2 = readPotClean(GRIPPER_POT_PIN, GRIPPER_MIN_DEG, GRIPPER_MAX_DEG);

  // Apply exponential smoothing filter
  angle1Filtered += SMOOTHING * (target1 - angle1Filtered);
  angle2Filtered += SMOOTHING * (target2 - angle2Filtered);

  int deg1 = (int)(angle1Filtered + 0.5f);
  int deg2 = (int)(angle2Filtered + 0.5f);

  // Update servo position only if change exceeds deadband threshold
  if (abs(deg1 - lastAngle1) >= DEADBAND_DEG) {
    myservo1.write(deg1);
    lastAngle1 = deg1;
  }
  if (abs(deg2 - lastAngle2) >= DEADBAND_DEG) {
    myservo2.write(deg2);
    lastAngle2 = deg2;
  }

  // Debug monitor output
  Serial.print("Pot1 Deg: ");
  Serial.print(lastAngle1);
  Serial.print(" | Pot2 Deg: ");
  Serial.println(lastAngle2);

  delay(15); // ~60Hz update rate matching standard servo PWM frame
}