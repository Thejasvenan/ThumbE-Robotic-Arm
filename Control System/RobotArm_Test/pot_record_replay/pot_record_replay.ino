// Record / replay for the 5-joint slave arm (Arduino Mega 2560)
//   Pot A0 -> J1 base     (TB6600)  PUL D25, DIR D23   0..180 deg
//   Pot A1 -> J2 shoulder (TB6600)  PUL D28, DIR D30   0..180 deg
//   Pot A2 -> J3 elbow    (TB6600)  PUL D24, DIR D22   0..120 deg
//   Pot A3 -> J4 wrist    (MG90)    D7                 0..90 deg
//   Pot A4 -> J5 gripper  (SG90)    D4                 0..120 deg
//
// Serial commands (115200 baud, send one character):
//   r = start recording / stop recording (toggle)
//   p = play the recording
//   x = stop playback
//
// While IDLE or RECORDING the slave follows the pots (teach by hand).
// A recording stores all 5 pot values every SAMPLE_MS; playback replays them at the same timing.
// After playback the slave holds its last pose. Move the master pots to match it
// (within SYNC_TOL counts) and live control resumes, so the arm never jumps.
//
// ASSUMPTION: at power-up the slave is physically at the pose the master pots show (no homing).
// ENA on the TB6600 drivers is left unconnected (no enable pins).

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
const uint8_t POT_CH[NUM_POTS]     = {0, 1, 2, 3, 4};              // A0..A4
const bool    INVERT_POT[NUM_POTS] = {false, false, false, false, false};

// ---------- Stepper mechanics (index 0 = J1, 1 = J2, 2 = J3) ----------
const long  MOTOR_STEPS_PER_REV = 200;
const int   MICROSTEPS[3] = {16, 16, 16};      // PLACEHOLDER: set to each TB6600 DIP setting
const float GEAR_RATIO[3] = {1.0, 3.0, 3.0};   // motor turns per joint turn (J2, J3 are placeholders)
const bool  INVERT_DIR[3] = {false, false, false};

// ---------- Limits (pot end = joint limit, minimum is 0) ----------
const float LIMIT_DEG[5] = {180.0, 180.0, 120.0, 120.0, 270.0};   // J1, J2, J3, wrist, gripper
const bool  INVERT_SERVO[2] = {true, true};                      // wrist, gripper

// ---------- Stepper motion tuning ----------
const unsigned long START_INTERVAL_US[3] = {1500, 1500, 1500};
const unsigned long MIN_INTERVAL_US[3]   = {700,  900,  900};    // raise to slow down
const unsigned long RAMP_STEP_US[3]      = {10,   10,   10};

// ---------- Pot filtering ----------
const uint8_t DISCARD_READS   = 2;
const uint8_t SAMPLES_PER_POT = 4;
const float   POT_SMOOTHING   = 0.2f;
const int     DEADBAND_COUNTS = 2;
const int     SPIKE_COUNTS    = 150;
const uint8_t SPIKE_CONFIRM   = 3;
const int     SERVO_DEADBAND_DEG = 1;

// ---------- Recording ----------
const int      MAX_SAMPLES = 400;    // 400 x 50 ms = 20 s (uses 4000 bytes of the Mega's 8 KB RAM)
const unsigned long SAMPLE_MS = 50;
const int      SYNC_TOL = 40;        // ADC counts: how close the master must be to resume live control

const bool MOTION_ENABLED = true;    // false: read pots only, nothing moves
const bool DEBUG_PRINT    = false;   // 5 Hz raw ADC + step counts (keep off to keep Serial clean)

// =====================================================================
//                              STATE
// =====================================================================
Servo servo[2];                      // 0 = wrist, 1 = gripper

long  rangeSteps[3], deadbandSteps[3], currentSteps[3], targetSteps[3];
bool  moving[3];
unsigned long stepInterval[3], lastStepUs[3];

float    potFiltered[NUM_POTS];
uint16_t potRaw[NUM_POTS];
bool     potNew[NUM_POTS];
uint8_t  spikeCount[NUM_POTS];
uint8_t  seededMask = 0;
int      servoLastDeg[2];

uint8_t  adcIdx = 0, adcPhase = 0;
uint16_t adcSum = 0;

enum State { IDLE, RECORDING, PREPLAY, PLAYING };
State state = IDLE;

uint16_t rec[MAX_SAMPLES][NUM_POTS];
int      sampleCount = 0;
unsigned long lastSampleMs = 0;
unsigned long playStartMs  = 0;
long     lastPlayIdx = -1;
uint8_t  needSyncMask = 0;           // bit set = that pot must match the slave before live control resumes
unsigned long lastPrintMs = 0;

// =====================================================================
//                       NON-BLOCKING ADC (A0..A7 only)
// =====================================================================
void adcStart(uint8_t ch) {
  ADCSRB &= ~(1 << MUX5);
  ADMUX = (1 << REFS0) | (ch & 0x07);
  ADCSRA |= (1 << ADSC);
}

void adcService() {
  if (ADCSRA & (1 << ADSC)) return;
  uint16_t v = ADC;
  if (adcPhase >= DISCARD_READS) adcSum += v;
  adcPhase++;
  if (adcPhase >= DISCARD_READS + SAMPLES_PER_POT) {
    potRaw[adcIdx] = adcSum / SAMPLES_PER_POT;
    potNew[adcIdx] = true;
    seededMask |= (1 << adcIdx);
    adcIdx = (adcIdx + 1) % NUM_POTS;
    adcPhase = 0;
    adcSum = 0;
  }
  adcStart(POT_CH[adcIdx]);
}

// =====================================================================
//                            HELPERS
// =====================================================================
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

// Turn potFiltered[c] into a motor target or servo angle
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

// Live pot -> slave (with crosstalk spike rejection and post-playback sync)
void processPot(uint8_t c) {
  float raw = correctedRaw(c);
  float diff = raw - potFiltered[c];
  if (diff < 0) diff = -diff;

  if (needSyncMask & (1 << c)) {               // waiting for the master to match the slave
    if (diff > SYNC_TOL) return;
    needSyncMask &= ~(1 << c);
    spikeCount[c] = 0;
    if (needSyncMask == 0) Serial.println(F("Synced. Live control resumed."));
  }

  if (diff > SPIKE_COUNTS) {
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
    stepInterval[j] = START_INTERVAL_US[j];
  }

  if (moving[j] && (nowUs - lastStepUs[j] >= stepInterval[j])) {
    lastStepUs[j] = nowUs;
    bool forward = (error > 0);
    digitalWrite(DIR_PIN[j], (forward != INVERT_DIR[j]) ? HIGH : LOW);
    delayMicroseconds(5);
    digitalWrite(STEP_PIN[j], HIGH);
    delayMicroseconds(5);
    digitalWrite(STEP_PIN[j], LOW);
    currentSteps[j] += forward ? 1 : -1;

    if (stepInterval[j] > MIN_INTERVAL_US[j] + RAMP_STEP_US[j]) stepInterval[j] -= RAMP_STEP_US[j];
    else stepInterval[j] = MIN_INTERVAL_US[j];
  }
}

// Apply one recorded sample to the slave
void applySample(int idx) {
  for (uint8_t c = 0; c < NUM_POTS; c++) {
    potFiltered[c] = rec[idx][c];
    applyPot(c);
  }
}

bool steppersArrived() {
  for (uint8_t j = 0; j < 3; j++) if (currentSteps[j] != targetSteps[j]) return false;
  return true;
}

void finishPlayback(const __FlashStringHelper *msg) {
  state = IDLE;
  needSyncMask = (1 << NUM_POTS) - 1;          // every pot must match the slave again
  for (uint8_t c = 0; c < NUM_POTS; c++) spikeCount[c] = 0;
  Serial.println(msg);
  Serial.println(F("Move the master pots to match the slave to resume live control."));
}

void handleCommand(char ch) {
  if (ch == 'r' || ch == 'R') {
    if (state == IDLE) {
      if (needSyncMask) { Serial.println(F("Match the master pots to the slave first.")); return; }
      sampleCount = 0;
      lastSampleMs = millis();
      state = RECORDING;
      Serial.println(F("Recording started"));
    } else if (state == RECORDING) {
      state = IDLE;
      Serial.print(F("Recording stopped, samples: "));
      Serial.println(sampleCount);
    }
  } else if (ch == 'p' || ch == 'P') {
    if (state == IDLE) {
      if (sampleCount == 0) { Serial.println(F("Nothing recorded yet.")); return; }
      applySample(0);                           // move to the recorded starting pose first
      state = PREPLAY;
      Serial.println(F("Moving to start pose..."));
    }
  } else if (ch == 'x' || ch == 'X') {
    if (state == PREPLAY || state == PLAYING) finishPlayback(F("Playback stopped."));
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

  Serial.println(F("Ready. r = start/stop record, p = play, x = stop playback"));
}

// =====================================================================
//                               LOOP
// =====================================================================
void loop() {
  // 1) commands
  if (Serial.available()) handleCommand(Serial.read());

  // 2) ADC state machine; live pots drive the slave only while IDLE or RECORDING
  adcService();
  bool liveFollow = (state == IDLE || state == RECORDING);
  for (uint8_t c = 0; c < NUM_POTS; c++) {
    if (potNew[c]) {
      potNew[c] = false;
      if (liveFollow) processPot(c);
    }
  }

  // 3) state actions
  if (state == RECORDING) {
    if (millis() - lastSampleMs >= SAMPLE_MS) {
      lastSampleMs = millis();
      for (uint8_t c = 0; c < NUM_POTS; c++) rec[sampleCount][c] = (uint16_t)(potFiltered[c] + 0.5f);
      sampleCount++;
      if (sampleCount >= MAX_SAMPLES) {
        state = IDLE;
        Serial.println(F("Buffer full, recording stopped"));
      }
    }
  } else if (state == PREPLAY) {
    if (steppersArrived()) {                    // slave reached the recorded start pose
      playStartMs = millis();
      lastPlayIdx = -1;
      state = PLAYING;
      Serial.println(F("Playing"));
    }
  } else if (state == PLAYING) {
    long idx = (long)((millis() - playStartMs) / SAMPLE_MS);
    if (idx != lastPlayIdx) {
      lastPlayIdx = idx;
      if (idx >= sampleCount) finishPlayback(F("Playback done."));
      else applySample((int)idx);
    }
  }

  // 4) step each joint if it is time
  if (MOTION_ENABLED) {
    for (uint8_t j = 0; j < 3; j++) serviceStepper(j, micros());
  }

  // 5) optional debug line (under the 64-byte serial buffer)
  if (DEBUG_PRINT) {
    unsigned long nowMs = millis();
    if (nowMs - lastPrintMs >= 200) {
      lastPrintMs = nowMs;
      Serial.print("R:");
      for (uint8_t c = 0; c < NUM_POTS; c++) { Serial.print(potRaw[c]); Serial.print(' '); }
      Serial.print("C:");
      Serial.print(currentSteps[0]); Serial.print(' ');
      Serial.print(currentSteps[1]); Serial.print(' ');
      Serial.println(currentSteps[2]);
    }
  }
}