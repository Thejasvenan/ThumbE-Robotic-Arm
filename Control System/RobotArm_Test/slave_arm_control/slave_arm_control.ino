// Slave arm control with 5 pots (Arduino Mega 2560)
//   Pot A0 -> J1 base      (TB6600)  PUL D25, DIR D23   0..180 deg
//   Pot A1 -> J2 shoulder  (TB6600)  PUL D28, DIR D30   0..180 deg
//   Pot A2 -> J3 elbow     (TB6600)  PUL D24, DIR D22   0..120 deg
//   Pot A3 -> J4 wrist     (MG90 servo)  D7             0..90 deg
//   Pot A4 -> J5 gripper   (SG90 servo)  D4             0..120 deg
//
// No enable pins (ENA on the TB6600 drivers is left unconnected).
// ASSUMPTION: at power-up the slave is physically at the pose the master pots show
// (no homing). Park the arm and set the master to the matching pose before powering on.
//
// ADC reading is NON-BLOCKING and built to resist channel-to-channel crosstalk:
//   - one pot at a time, the first conversions after switching channel are discarded
//   - several samples averaged per pot
//   - a lone spike is ignored unless it repeats, then smoothing and a deadband are applied

#include <Servo.h>

// =====================================================================
//                         CONFIGURATION
// =====================================================================

// ---------- Pins ----------
const uint8_t STEP_PIN[3] = {25, 28, 24};   // PUL+  (index 0 = J1, 1 = J2, 2 = J3)
const uint8_t DIR_PIN[3]  = {23, 30, 22};   // DIR+
const uint8_t WRIST_SERVO_PIN   = 7;
const uint8_t GRIPPER_SERVO_PIN = 6;

// ---------- Pots ----------
const uint8_t NUM_POTS = 5;
const uint8_t POT_CH[NUM_POTS]     = {0, 1, 2, 3, 4};              // A0..A4 (channel numbers)
const bool    INVERT_POT[NUM_POTS] = {false, false, false, false, false};  // flip a pot's direction

// ---------- Stepper mechanics (index 0 = J1, 1 = J2, 2 = J3) ----------
const long  MOTOR_STEPS_PER_REV = 200;
const int   MICROSTEPS[3] = {16, 16, 16};      // PLACEHOLDER: set to each TB6600 DIP setting
const float GEAR_RATIO[3] = {1.0, 3.0, 3.0};   // motor turns per joint turn (J2, J3 are placeholders)
const bool  INVERT_DIR[3] = {false, false, false};   // true = reversed direction

// ---------- Limits: pot end = joint limit (minimum is 0 for every joint) ----------
// {J1, J2, J3, J4 wrist, J5 gripper}
const float LIMIT_DEG[5] = {180.0, 180.0, 120.0, 120.0, 270.0};

// Servo direction: true = mirrored (command = 180 - angle)
const bool  INVERT_SERVO[2] = {true, true};    // index 0 = wrist, 1 = gripper

// ---------- Stepper motion tuning ----------
const unsigned long START_INTERVAL_US[3] = {1500, 1500, 1500};  // slowest (start of move)
const unsigned long MIN_INTERVAL_US[3]   = {700,  900,  900};   // fastest (raise to slow down)
const unsigned long RAMP_STEP_US[3]      = {10,   10,   10};    // acceleration per step

// ---------- Pot filtering ----------
const uint8_t DISCARD_READS   = 2;    // conversions thrown away after switching channel
const uint8_t SAMPLES_PER_POT = 4;    // conversions averaged per pot
const float   POT_SMOOTHING   = 0.2f; // 0..1, lower = smoother but slower
const int     DEADBAND_COUNTS = 2;    // ADC counts ignored by the steppers (stops jitter)
const int     SPIKE_COUNTS    = 150;  // a jump bigger than this is treated as suspect...
const uint8_t SPIKE_CONFIRM   = 3;    // ...and accepted only after this many readings in a row
const int     SERVO_DEADBAND_DEG = 1;

// ---------- Debug ----------
const bool MOTION_ENABLED = true;     // false: read and print the pots only, nothing moves
const bool DEBUG_PRINT    = true;     // 5 Hz line: R = raw ADC of A0..A4, C = current steps J1..J3

// =====================================================================
//                              STATE
// =====================================================================
Servo servo[2];                        // 0 = wrist, 1 = gripper

long  rangeSteps[3];
long  deadbandSteps[3];
long  currentSteps[3];
long  targetSteps[3];
bool  moving[3];
unsigned long stepInterval[3];
unsigned long lastStepUs[3];

float    potFiltered[NUM_POTS];
uint16_t potRaw[NUM_POTS];
bool     potNew[NUM_POTS];
uint8_t  spikeCount[NUM_POTS];
uint8_t  seededMask = 0;
int      servoLastDeg[2];

// non-blocking ADC state
uint8_t  adcIdx   = 0;
uint8_t  adcPhase = 0;
uint16_t adcSum   = 0;

unsigned long lastPrintMs = 0;

// =====================================================================
//                       NON-BLOCKING ADC (A0..A7 only)
// =====================================================================
void adcStart(uint8_t ch) {
  ADCSRB &= ~(1 << MUX5);                       // channels 0..7
  ADMUX = (1 << REFS0) | (ch & 0x07);           // AVCC reference
  ADCSRA |= (1 << ADSC);                        // start a conversion
}

void adcService() {
  if (ADCSRA & (1 << ADSC)) return;             // still converting

  uint16_t v = ADC;
  if (adcPhase >= DISCARD_READS) adcSum += v;   // first reads after a channel change are dropped
  adcPhase++;

  if (adcPhase >= DISCARD_READS + SAMPLES_PER_POT) {
    potRaw[adcIdx] = adcSum / SAMPLES_PER_POT;
    potNew[adcIdx] = true;
    seededMask |= (1 << adcIdx);
    adcIdx = (adcIdx + 1) % NUM_POTS;           // next pot
    adcPhase = 0;
    adcSum = 0;
  }
  adcStart(POT_CH[adcIdx]);
}

// =====================================================================
//                            HELPERS
// =====================================================================
long degToSteps(uint8_t j, float deg) {
  float stepsPerJointRev = (float)MOTOR_STEPS_PER_REV * MICROSTEPS[j] * GEAR_RATIO[j];
  return (long)(deg / 360.0f * stepsPerJointRev + 0.5f);
}

long potToSteps(uint8_t j, float pot) {
  return (long)(pot / 1023.0f * rangeSteps[j] + 0.5f);
}

int servoCmd(bool invert, int deg) {
  return invert ? (180 - deg) : deg;
}

float correctedRaw(uint8_t c) {
  float raw = potRaw[c];
  return INVERT_POT[c] ? (1023.0f - raw) : raw;
}

void applyPot(uint8_t c) {
  if (c < 3) {
    targetSteps[c] = potToSteps(c, potFiltered[c]);
  } else {
    uint8_t s = c - 3;
    int deg = (int)(potFiltered[c] / 1023.0f * LIMIT_DEG[c] + 0.5f);
    if (abs(deg - servoLastDeg[s]) >= SERVO_DEADBAND_DEG) {
      servoLastDeg[s] = deg;
      if (MOTION_ENABLED) servo[s].write(servoCmd(INVERT_SERVO[s], deg));
    }
  }
}

void processPot(uint8_t c) {
  float raw = correctedRaw(c);
  float diff = raw - potFiltered[c];
  if (diff < 0) diff = -diff;

  if (diff > SPIKE_COUNTS) {
    // Suspect jump (possible crosstalk glitch): accept only if it repeats
    if (++spikeCount[c] < SPIKE_CONFIRM) return;
    potFiltered[c] = raw;
  } else {
    potFiltered[c] += POT_SMOOTHING * (raw - potFiltered[c]);
  }
  spikeCount[c] = 0;
  applyPot(c);
}

void serviceStepper(uint8_t j, unsigned long nowUs) {
  long error = targetSteps[j] - currentSteps[j];

  if (!moving[j] && labs(error) > deadbandSteps[j]) moving[j] = true;
  if (moving[j] && error == 0) {
    moving[j] = false;
    stepInterval[j] = START_INTERVAL_US[j];   // next move restarts with a slow ramp
  }

  if (moving[j] && (nowUs - lastStepUs[j] >= stepInterval[j])) {
    lastStepUs[j] = nowUs;
    bool forward = (error > 0);
    digitalWrite(DIR_PIN[j], (forward != INVERT_DIR[j]) ? HIGH : LOW);
    delayMicroseconds(5);                      // DIR setup time
    digitalWrite(STEP_PIN[j], HIGH);
    delayMicroseconds(5);                      // pulse width (TB6600 needs >= 2.5 us)
    digitalWrite(STEP_PIN[j], LOW);
    currentSteps[j] += forward ? 1 : -1;

    if (stepInterval[j] > MIN_INTERVAL_US[j] + RAMP_STEP_US[j]) stepInterval[j] -= RAMP_STEP_US[j];
    else stepInterval[j] = MIN_INTERVAL_US[j];
  }
}

// =====================================================================
//                              SETUP
// =====================================================================
void setup() {
  Serial.begin(115200);

  for (uint8_t j = 0; j < 3; j++) {
    pinMode(STEP_PIN[j], OUTPUT);
    pinMode(DIR_PIN[j], OUTPUT);
    digitalWrite(STEP_PIN[j], LOW);

    float stepsPerJointRev = (float)MOTOR_STEPS_PER_REV * MICROSTEPS[j] * GEAR_RATIO[j];
    rangeSteps[j] = (long)(stepsPerJointRev * (LIMIT_DEG[j] / 360.0f));
    deadbandSteps[j] = max(2L, (DEADBAND_COUNTS * rangeSteps[j]) / 1023L + 1);

    stepInterval[j] = START_INTERVAL_US[j];
    moving[j] = false;
    lastStepUs[j] = 0;
  }

  // Seed every pot with a clean reading before anything moves
  adcIdx = 0; adcPhase = 0; adcSum = 0;
  adcStart(POT_CH[0]);
  while (seededMask != (uint8_t)((1 << NUM_POTS) - 1)) adcService();
  for (uint8_t c = 0; c < NUM_POTS; c++) {
    potFiltered[c] = correctedRaw(c);
    potNew[c] = false;
    spikeCount[c] = 0;
  }

  // Assume the slave is already at the master's pose (no homing)
  for (uint8_t j = 0; j < 3; j++) {
    targetSteps[j]  = potToSteps(j, potFiltered[j]);
    currentSteps[j] = targetSteps[j];
  }
  for (uint8_t s = 0; s < 2; s++) {
    servoLastDeg[s] = (int)(potFiltered[3 + s] / 1023.0f * LIMIT_DEG[3 + s] + 0.5f);
  }

  if (MOTION_ENABLED) {
    servo[0].attach(WRIST_SERVO_PIN);
    servo[1].attach(GRIPPER_SERVO_PIN);
    servo[0].write(servoCmd(INVERT_SERVO[0], servoLastDeg[0]));
    servo[1].write(servoCmd(INVERT_SERVO[1], servoLastDeg[1]));
  }
}

// =====================================================================
//                               LOOP
// =====================================================================
void loop() {
  // 1) keep the ADC state machine running and process any finished pot
  adcService();
  for (uint8_t c = 0; c < NUM_POTS; c++) {
    if (potNew[c]) {
      potNew[c] = false;
      processPot(c);
    }
  }

  // 2) step each joint if it is time
  if (MOTION_ENABLED) {
    for (uint8_t j = 0; j < 3; j++) serviceStepper(j, micros());
  }

  // 3) short debug line at 5 Hz (kept under the 64-byte serial buffer so it never blocks)
  if (DEBUG_PRINT) {
    unsigned long nowMs = millis();
    if (nowMs - lastPrintMs >= 200) {
      lastPrintMs = nowMs;
      Serial.print("R:");
      for (uint8_t c = 0; c < NUM_POTS; c++) {
        Serial.print(potRaw[c]);
        Serial.print(c < NUM_POTS - 1 ? ' ' : ' ');
      }
      Serial.print("C:");
      Serial.print(currentSteps[0]); Serial.print(' ');
      Serial.print(currentSteps[1]); Serial.print(' ');
      Serial.println(currentSteps[2]);
    }
  }
}