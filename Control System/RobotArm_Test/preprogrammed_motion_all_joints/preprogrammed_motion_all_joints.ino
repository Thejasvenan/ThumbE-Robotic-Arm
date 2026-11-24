// Preprogrammed motion test, all joints (Arduino Mega 2560) - NO pots, NO enable pins.
//   J1 base      (TB6600)  PUL D25, DIR D23   range 0..180, home 90
//   J2 shoulder  (TB6600)  PUL D28, DIR D30   range 0..180
//   J3 elbow     (TB6600)  PUL D24, DIR D22   range 0..120
//   J4 wrist     (MG90 servo)  D7             range 0..90
//   J5 gripper   (SG90 servo)  D4             range 0..120  (120 = open, 0 = closed)
//
// The steppers have no feedback, so the pose at power-up is ASSUMED to be the home pose
// in WAYPOINTS[0]. Park the arm at that pose before powering on.
// The sequence runs ONCE after power-up/reset. Press the Mega reset button to repeat it.
// ENA on all three TB6600 drivers is left unconnected (drivers always enabled).

#include <Servo.h>

// ---------- Pins (index 0 = J1, 1 = J2, 2 = J3) ----------
const uint8_t STEP_PIN[3] = {25, 28, 24};   // PUL+
const uint8_t DIR_PIN[3]  = {23, 30, 22};   // DIR+
const uint8_t WRIST_SERVO_PIN   = 7;
const uint8_t GRIPPER_SERVO_PIN = 6;

// ---------- Stepper mechanics (index 0 = J1, 1 = J2, 2 = J3) ----------
const long  MOTOR_STEPS_PER_REV = 200;
const int   MICROSTEPS[3] = {16, 16, 16};      // PLACEHOLDER: set each to its TB6600 DIP setting
const float GEAR_RATIO[3] = {1.0, 3.0, 3.0};   // motor turns per joint turn. J1 = 1.0.
                                               // J2, J3 are PLACEHOLDERS: set your real ratios
const bool  INVERT_DIR[3] = {false, true, true};  // true = reversed direction

// Servo direction: true = mirrored (command = 180 - angle)
const bool  INVERT_SERVO[2] = {true, true};    // index 0 = wrist (J4), 1 = gripper (J5)

// ---------- Limits (minimum is 0 for every joint) ----------
// {J1, J2, J3, J4 wrist, J5 gripper}
const float LIMIT_DEG[5] = {180.0, 180.0, 120.0, 90.0, 120.0};

// ---------- Motion tuning ----------
const unsigned long START_INTERVAL_US = 1500;  // slowest step interval
const unsigned long MIN_INTERVAL_US   = 900;   // fastest (raise to slow the steppers down)
const unsigned long RAMP_STEP_US      = 5;     // acceleration per step
const unsigned long SERVO_STEP_MS     = 15;    // servo moves 1 deg every 15 ms
const unsigned long PAUSE_MS          = 800;   // pause at each waypoint
const bool STEP_BY_STEP = false;               // true: wait for a Serial keypress before each waypoint

// ---------- Waypoints: {J1, J2, J3, J4 wrist, J5 gripper} in degrees ----------
// Row 0 is the HOME pose and is also the assumed pose at power-up.
// Sample task: pick an object on one side, carry it across, release it, return home.
// ALL ANGLES ARE PLACEHOLDERS: tune them to your arm's geometry, one row at a time.
const float WAYPOINTS[][5] = {
  { 90,   0,   0,   0, 120},   // 0 home (rest), gripper open
  { 60,   0,   0,   0, 120},   // 1 swing base toward the pick side
  { 60,  40,  60,  30, 120},   // 2 reach down to the object
  { 60,  40,  60,  30,   0},   // 3 close gripper (grab)
  { 60,  20,  30,   0,   0},   // 4 lift the object
  {120,  20,  30,   0,   0},   // 5 swing base across to the place side
  {120,  40,  60,  30,   0},   // 6 lower to the place position
  {120,  40,  60,  30, 120},   // 7 open gripper (release)
  {120,   0,   0,   0, 120},   // 8 retract
  { 90,   0,   0,   0, 120}    // 9 return to home
};
const int NUM_WAYPOINTS = sizeof(WAYPOINTS) / sizeof(WAYPOINTS[0]);

// ---------- State ----------
Servo wristServo, gripperServo;
long  currentSteps[3];
unsigned long stepInterval[3] = {START_INTERVAL_US, START_INTERVAL_US, START_INTERVAL_US};
unsigned long lastStepUs[3]   = {0, 0, 0};
int wristDeg = 0, gripperDeg = 0;

long degToSteps(uint8_t j, float deg) {
  float stepsPerJointRev = (float)MOTOR_STEPS_PER_REV * MICROSTEPS[j] * GEAR_RATIO[j];
  return (long)(deg / 360.0f * stepsPerJointRev + 0.5f);
}

void doStep(uint8_t j, bool forward) {
  digitalWrite(DIR_PIN[j], (forward != INVERT_DIR[j]) ? HIGH : LOW);
  delayMicroseconds(5);                     // DIR setup time
  digitalWrite(STEP_PIN[j], HIGH);
  delayMicroseconds(5);                     // pulse width (TB6600 needs >= 2.5 us)
  digitalWrite(STEP_PIN[j], LOW);
  currentSteps[j] += forward ? 1 : -1;
}

int servoCmd(bool invert, int deg) {
  return invert ? (180 - deg) : deg;
}

// Moves all five joints at the same time to the target angles, then returns.
void moveTo(const float *a) {
  long target[3];
  for (uint8_t j = 0; j < 3; j++) {
    target[j] = degToSteps(j, constrain(a[j], 0.0f, LIMIT_DEG[j]));
  }
  int wTarget = (int)(constrain(a[3], 0.0f, LIMIT_DEG[3]) + 0.5f);
  int gTarget = (int)(constrain(a[4], 0.0f, LIMIT_DEG[4]) + 0.5f);

  unsigned long lastServoMs = millis();
  bool done = false;

  while (!done) {
    done = true;
    unsigned long nowUs = micros();

    for (uint8_t j = 0; j < 3; j++) {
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

void waitForKey() {
  Serial.println("Send any character to continue...");
  while (Serial.available()) Serial.read();
  while (!Serial.available()) { }
  while (Serial.available()) Serial.read();
}

void setup() {
  Serial.begin(115200);

  for (uint8_t j = 0; j < 3; j++) {
    pinMode(STEP_PIN[j], OUTPUT);
    pinMode(DIR_PIN[j], OUTPUT);
    digitalWrite(STEP_PIN[j], LOW);
  }

  // Assume the arm is at the home pose (WAYPOINTS[0]) at power-up
  for (uint8_t j = 0; j < 3; j++) {
    currentSteps[j] = degToSteps(j, constrain(WAYPOINTS[0][j], 0.0f, LIMIT_DEG[j]));
  }
  wristDeg   = (int)(constrain(WAYPOINTS[0][3], 0.0f, LIMIT_DEG[3]) + 0.5f);
  gripperDeg = (int)(constrain(WAYPOINTS[0][4], 0.0f, LIMIT_DEG[4]) + 0.5f);

  // Servos go straight to the home angles (no jump if the arm is really parked there)
  wristServo.attach(WRIST_SERVO_PIN);
  gripperServo.attach(GRIPPER_SERVO_PIN);
  wristServo.write(servoCmd(INVERT_SERVO[0], wristDeg));
  gripperServo.write(servoCmd(INVERT_SERVO[1], gripperDeg));

  Serial.println("Starting in 3 s. Keep clear of the arm.");
  delay(3000);

  for (int i = 1; i < NUM_WAYPOINTS; i++) {     // row 0 is home (already assumed)
    if (STEP_BY_STEP) waitForKey();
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
