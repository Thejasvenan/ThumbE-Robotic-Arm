// Preprogrammed motion test (Arduino Mega 2560) - NO pots.
//   J2 shoulder (TB6600 stepper), J3 elbow (TB6600 stepper),
//   J4 wrist (MG90 servo, D7), J5 gripper (SG90 servo, D4).
//   J1 (TMC2209) is NOT used; its enable pin is held HIGH so it stays disabled.
//
// All angles are relative to the START pose (power-up pose = 0 deg).
// Limits: J2 shoulder 0..180, J3 elbow 0..120, J4 wrist 0..90, J5 gripper 0..120.
// J2 and J3 both INCREASE their angle with the same DIR level (same INVERT_DIR value).
// The sequence runs ONCE after power-up/reset. Press the Mega reset button to run it again.
// ASSUMPTION: the arm is parked in its start pose (all joints at 0) when you power it.

#include <Servo.h>

// ---------- Pins ----------
const uint8_t EN_PIN[3]   = {8,  32, 26};   // index 0 = J1 (unused), 1 = J2, 2 = J3
const uint8_t STEP_PIN[3] = {9,  28, 24};
const uint8_t DIR_PIN[3]  = {10, 30, 22};
const uint8_t WRIST_SERVO_PIN   = 7;
const uint8_t GRIPPER_SERVO_PIN = 4;

// ---------- Stepper mechanics (index 0 = J2, 1 = J3) ----------
const long  MOTOR_STEPS_PER_REV = 200;
const int   MICROSTEPS[2]  = {16, 16};      // PLACEHOLDER: set to your TB6600 DIP switch setting
const float GEAR_RATIO[2]  = {3.0, 3.0};    // PLACEHOLDER: motor turns per joint turn (J3 is two-stage?)
const bool  INVERT_DIR[2]  = {true, false};  // steppers J2, J3: true = reversed direction

// Servo direction: true = mirrored (command = 180 - angle). The servo then starts at 180 deg
// and moves toward 90 deg, so the start pose is at the OTHER end of its travel.
const bool  INVERT_SERVO[2] = {true, true}; // index 0 = wrist (J4), 1 = gripper (J5)
const bool  ENABLE_ACTIVE_LOW = true;       // LOW = enabled (ENA can also be left unconnected)

// ---------- Motion tuning ----------
// Max angle per joint: {J2 shoulder, J3 elbow, J4 wrist, J5 gripper}
const float LIMIT_DEG[4] = {180.0, 120.0, 90.0, 120.0};
const unsigned long START_INTERVAL_US = 1500;  // slowest step interval
const unsigned long MIN_INTERVAL_US   = 900;   // fastest (raise this to slow the joints down)
const unsigned long RAMP_STEP_US      = 5;     // acceleration per step
const unsigned long SERVO_STEP_MS     = 15;    // servo moves 1 deg every 15 ms (about 66 deg/s)
const unsigned long PAUSE_MS          = 800;   // pause at each waypoint

// ---------- Waypoints: {J2, J3, J4 wrist, J5 gripper} in degrees ----------
// Limits: J2 0..180, J3 0..120, J4 0..90, J5 0..120 (values above are clamped).
// Start with small angles while testing. Increase once everything moves correctly.
const float WAYPOINTS[][4] = {
  {  0,   0,   0,   120},   // start / home
  { 0,   100,   0,   120},   // shoulder up a little
  { 0,  100,  30,   120},   // elbow and wrist
  { 0,  100,  30, 0},   // gripper to full 120
  //{ 30,  100,  30, 0},   // shoulder to 90
  { 30,  80,  60, 0},   // elbow and wrist more
  //{ 30,  80,  60,   0},   // gripper back
  {  0,   0,   0,   0},    // return
  {  0,   0,   0,   120}    // return home
};
const int NUM_WAYPOINTS = sizeof(WAYPOINTS) / sizeof(WAYPOINTS[0]);

// ---------- State ----------
Servo wristServo, gripperServo;
long  currentSteps[2] = {0, 0};
unsigned long stepInterval[2] = {START_INTERVAL_US, START_INTERVAL_US};
unsigned long lastStepUs[2]   = {0, 0};
int wristDeg = 0, gripperDeg = 0;

long degToSteps(uint8_t j, float deg) {
  float stepsPerJointRev = (float)MOTOR_STEPS_PER_REV * MICROSTEPS[j] * GEAR_RATIO[j];
  return (long)(deg / 360.0f * stepsPerJointRev + 0.5f);
}

void doStep(uint8_t j, bool forward) {
  uint8_t idx = j + 1;                      // pin array index (0 is J1)
  digitalWrite(DIR_PIN[idx], (forward != INVERT_DIR[j]) ? HIGH : LOW);
  delayMicroseconds(5);                     // DIR setup time
  digitalWrite(STEP_PIN[idx], HIGH);
  delayMicroseconds(5);                     // pulse width (TB6600 needs >= 2.5 us)
  digitalWrite(STEP_PIN[idx], LOW);
  currentSteps[j] += forward ? 1 : -1;
}

int servoCmd(bool invert, int deg) {
  return invert ? (180 - deg) : deg;
}

// Moves all four joints at the same time to the target angles, then returns.
void moveTo(const float *a) {
  float j2 = constrain(a[0], 0.0f, LIMIT_DEG[0]);
  float j3 = constrain(a[1], 0.0f, LIMIT_DEG[1]);
  int   wTarget = (int)(constrain(a[2], 0.0f, LIMIT_DEG[2]) + 0.5f);
  int   gTarget = (int)(constrain(a[3], 0.0f, LIMIT_DEG[3]) + 0.5f);
  long  target[2] = { degToSteps(0, j2), degToSteps(1, j3) };

  unsigned long lastServoMs = millis();
  bool done = false;

  while (!done) {
    done = true;
    unsigned long nowUs = micros();

    for (uint8_t j = 0; j < 2; j++) {
      if (currentSteps[j] != target[j]) {
        done = false;
        if (nowUs - lastStepUs[j] >= stepInterval[j]) {
          lastStepUs[j] = nowUs;
          doStep(j, target[j] > currentSteps[j]);
          if (stepInterval[j] > MIN_INTERVAL_US + RAMP_STEP_US) stepInterval[j] -= RAMP_STEP_US;
          else stepInterval[j] = MIN_INTERVAL_US;
        }
      } else {
        stepInterval[j] = START_INTERVAL_US;   // next move restarts with a slow ramp
      }
    }

    if (wristDeg != wTarget || gripperDeg != gTarget) {
      done = false;
      if (millis() - lastServoMs >= SERVO_STEP_MS) {
        lastServoMs = millis();
        if (wristDeg != wTarget)   { wristDeg   += (wTarget > wristDeg)   ? 1 : -1; wristServo.write(servoCmd(INVERT_SERVO[0], wristDeg)); }
        if (gripperDeg != gTarget) { gripperDeg += (gTarget > gripperDeg) ? 1 : -1; gripperServo.write(servoCmd(INVERT_SERVO[1], gripperDeg)); }
      }
    }
  }
}

void setup() {
  Serial.begin(115200);

  // J1 (TMC2209): keep disabled (EN is active-low, so HIGH = disabled)
  pinMode(EN_PIN[0], OUTPUT);
  digitalWrite(EN_PIN[0], HIGH);

  // J2 and J3 drivers
  for (uint8_t idx = 1; idx <= 2; idx++) {
    pinMode(EN_PIN[idx], OUTPUT);
    pinMode(STEP_PIN[idx], OUTPUT);
    pinMode(DIR_PIN[idx], OUTPUT);
    digitalWrite(STEP_PIN[idx], LOW);
    digitalWrite(EN_PIN[idx], ENABLE_ACTIVE_LOW ? LOW : HIGH);
  }

  // Servos start at 0 deg (they will move to 0 when attached)
  wristServo.attach(WRIST_SERVO_PIN);
  gripperServo.attach(GRIPPER_SERVO_PIN);
  wristServo.write(servoCmd(INVERT_SERVO[0], wristDeg));
  gripperServo.write(servoCmd(INVERT_SERVO[1], gripperDeg));

  Serial.println("Starting in 3 s. Keep clear of the arm.");
  delay(3000);

  for (int i = 0; i < NUM_WAYPOINTS; i++) {
    Serial.print("Waypoint ");
    Serial.println(i);
    moveTo(WAYPOINTS[i]);
    delay(PAUSE_MS);
  }
  Serial.println("Sequence finished. Press reset to run again.");
}

void loop() {
  // nothing: the sequence runs once from setup()
}
