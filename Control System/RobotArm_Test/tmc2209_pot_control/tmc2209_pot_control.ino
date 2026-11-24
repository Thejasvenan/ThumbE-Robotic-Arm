// TMC2209 stepper position control with a potentiometer (Arduino Mega 2560)
// Pot on A1 sets the target position; the motor follows it.
// Non-blocking: the pot is read between steps, so the target updates while moving.

// ---------- Pins ----------
#define EN_PIN   8    // LOW: driver enabled, HIGH: disabled
#define STEP_PIN 9    // step on rising edge
#define DIR_PIN  10   // direction
#define POT_PIN  A0

// ---------- Mechanics (SET THESE TO MATCH YOUR SETUP) ----------
const long  MOTOR_STEPS_PER_REV = 200;    // NEMA17 1.8 deg motor
const int   MICROSTEPS          = 8;      // must match MS1/MS2 on your TMC2209
                                          // (MS1=LOW, MS2=LOW = 1/8 in standalone mode)
const float GEAR_RATIO          = 1.0;    // motor turns per joint turn (1.0 = direct coupling)
const float JOINT_RANGE_DEG     = 200.0;  // joint travel for full pot rotation (set to your limit)
const bool  INVERT_DIRECTION    = false;  // set true if the joint moves the wrong way

// ---------- Motion tuning ----------
const unsigned long START_INTERVAL_US = 1500;  // slowest step interval (start of a move)
const unsigned long MIN_INTERVAL_US   = 500;   // fastest step interval (max speed)
const unsigned long RAMP_STEP_US      = 10;    // interval reduction per step (acceleration)
const int   DEADBAND_STEPS = 3;                // ignore errors smaller than this (stops jitter)
const float POT_SMOOTHING  = 0.15f;            // 0..1, lower = smoother but slower response
const unsigned long POT_PERIOD_US = 5000;      // read pot every 5 ms

// ---------- State ----------
long  rangeSteps;            // motor steps over the full pot range
long  currentSteps = 0;      // where the motor is now
long  targetSteps  = 0;      // where the pot says it should be
float potFiltered  = 0;
bool  moving       = false;
unsigned long stepInterval = START_INTERVAL_US;
unsigned long lastStepUs   = 0;
unsigned long lastPotUs    = 0;
unsigned long lastPrintMs  = 0;

int readPot() {
  analogRead(POT_PIN);              // dummy read: lets the ADC mux settle
  delayMicroseconds(100);
  return analogRead(POT_PIN);       // 0..1023
}

long potToSteps(float pot) {
  return (long)(pot / 1023.0f * rangeSteps + 0.5f);
}

void setup() {
  Serial.begin(115200);

  pinMode(EN_PIN, OUTPUT);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);

  rangeSteps = (long)(MOTOR_STEPS_PER_REV * MICROSTEPS * GEAR_RATIO * (JOINT_RANGE_DEG / 360.0f));

  // Assume the joint is at the pot's position at power-up (no homing yet).
  potFiltered  = readPot();
  targetSteps  = potToSteps(potFiltered);
  currentSteps = targetSteps;

  digitalWrite(EN_PIN, LOW);        // enable driver
}

void loop() {
  unsigned long nowUs = micros();

  // 1) Update the target from the pot
  if (nowUs - lastPotUs >= POT_PERIOD_US) {
    lastPotUs = nowUs;
    potFiltered += POT_SMOOTHING * (readPot() - potFiltered);
    targetSteps = potToSteps(potFiltered);
  }

  // 2) Decide whether to move (deadband to start, run until exact)
  long error = targetSteps - currentSteps;
  if (!moving && abs(error) > DEADBAND_STEPS) moving = true;
  if (moving && error == 0) {
    moving = false;
    stepInterval = START_INTERVAL_US;   // next move restarts with a slow ramp
  }

  // 3) Take one step if it is time
  if (moving && (nowUs - lastStepUs >= stepInterval)) {
    lastStepUs = nowUs;
    bool forward = (error > 0);
    digitalWrite(DIR_PIN, (forward != INVERT_DIRECTION) ? HIGH : LOW);
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(3);               // TMC2209 needs only a very short pulse
    digitalWrite(STEP_PIN, LOW);
    currentSteps += forward ? 1 : -1;

    if (stepInterval > MIN_INTERVAL_US + RAMP_STEP_US) stepInterval -= RAMP_STEP_US;
    else stepInterval = MIN_INTERVAL_US;
  }

  // 4) Debug output (10 Hz)
  unsigned long nowMs = millis();
  if (nowMs - lastPrintMs >= 100) {
    lastPrintMs = nowMs;
    Serial.print("Pot: ");
    Serial.print((int)potFiltered);
    Serial.print("  Target: ");
    Serial.print(targetSteps);
    Serial.print("  Current: ");
    Serial.println(currentSteps);
  }
}
