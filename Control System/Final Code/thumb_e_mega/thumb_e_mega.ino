// Thumb-E Standalone Controller (Arduino Mega 2560 - Internal SRAM Storage)
//   Pot A0 -> J1 base     (TB6600)  PUL D25, DIR D23   0..180 deg (Earlier smooth/accurate J1 profile)
//   Pot A1 -> J2 shoulder (TB6600)  PUL D28, DIR D30   1:1 angle (270 deg pot span + anti-wobble)
//   Pot A2 -> J3 elbow    (TB6600)  PUL D24, DIR D22   1:1 angle (270 deg pot span + anti-wobble)
//   Pot A3 -> J4 wrist    (MG90)    D7                 1:1 angle (0..180 deg servo range)
//   Gripper Tactile Button -> D32   (Wired to GND; Direct Open/Close Servo Control on D4)
//   Record Button          -> D33   (Wired to GND)
//   Replay Button          -> D34   (Wired to GND)
//   Red LED                -> D35   (220 ohm resistor to GND)
//   Green LED              -> D36   (220 ohm resistor to GND)

#include <Servo.h>
#include <stdlib.h>
#include <string.h>

// =====================================================================
//                         CONFIGURATION
// =====================================================================
const uint8_t STEP_PIN[3] = {25, 28, 24};   // PUL+ (J1, J2, J3)
const uint8_t DIR_PIN[3]  = {23, 30, 22};   // DIR+ (J1, J2, J3)
const uint8_t WRIST_SERVO_PIN   = 7;
const uint8_t GRIPPER_SERVO_PIN = 4;

const uint8_t GRIP_BTN_PIN = 32;
const uint8_t REC_BTN_PIN  = 33;
const uint8_t REP_BTN_PIN  = 34;
const uint8_t RED_LED_PIN  = 35;
const uint8_t GRN_LED_PIN  = 36;

// ---------- 4 Master Potentiometers (A0..A3 only) ----------
const uint8_t NUM_POTS = 4;
const uint8_t POT_CH[NUM_POTS]     = {0, 1, 2, 3};                 // A0..A3
const bool    INVERT_POT[NUM_POTS] = {false, false, false, false}; // Flip if any master pot moves backward

// ---------- Stepper Mechanics (J1, J2, J3) ----------
const long  MOTOR_STEPS_PER_REV = 200;
const int   MICROSTEPS[3] = {16, 16, 16};      // Match TB6600 DIP switch settings
const float GEAR_RATIO[3] = {1.0, 3.0, 3.0};   // 1:1 direct on J1, 3:1 GT2 belt on J2 & J3
const bool  INVERT_DIR[3] = {true, true, false};

// ---------- Per-Joint Angle Mapping & Gripper Angles ----------
// J1 = 180.0 deg (earlier accurate range); J2, J3, J4 = 270.0 deg (1:1 rotary pot span)
const float JOINT_SPAN_DEG[4] = {180.0f, 270.0f, 270.0f, 270.0f};
const bool  INVERT_WRIST      = false;
const bool  INVERT_GRIPPER    = false;  // Flip to true if gripper opens when pressed
const int   GRIPPER_OPEN_DEG  = 50;     // Open gripper angle
const int   GRIPPER_CLOSE_DEG = 150;    // Closed box-gripping angle

// ---------- Stepper Motion Tuning (J1 = Earlier Profile; J2 & J3 = Anti-Wobble) ----------
const unsigned long START_INTERVAL_US[3] = {1500, 3000, 3000};
const unsigned long MIN_INTERVAL_US[3]   = {700,  1300, 1300};
const unsigned long RAMP_STEP_US[3]      = {10,   12,   12};
const long          DECEL_STEPS[3]       = {0,    140,  140}; // J1 stops crisply; J2/J3 decelerate smoothly

// ---------- Wrist Servo Slew Rate (ms per degree) ----------
const unsigned long WRIST_STEP_MS = 12; // Smooth wrist motion to prevent tip wobble

// ---------- ADC Anti-Crosstalk & Per-Joint Filtering ----------
const unsigned long ADC_SETTLE_US        = 150;   // Settling time after MUX channel switch
const uint8_t       DISCARD_READS        = 3;     // Initial conversions discarded per channel
const uint8_t       SAMPLES_PER_POT      = 6;     // Conversions averaged per reading
const float         POT_SMOOTHING_J[4]   = {0.20f, 0.18f, 0.18f, 0.18f}; // J1 = 0.20; J2..J4 = 0.18
const int           DEADBAND_COUNTS_J[4] = {2,     3,     3,     3};     // J1 = 2 counts; J2..J4 = 3 counts
const int           SPIKE_COUNTS         = 150;   // Glitch rejection threshold
const uint8_t       SPIKE_CONFIRM        = 3;
const int           WRIST_DEADBAND_DEG   = 1;

// ---------- Internal Memory Recording & Button Timing ----------
const uint16_t      MAX_FRAMES    = 500; // 500 frames @ 100 ms = 50.0s per slot (5000 bytes SRAM total)
const unsigned long SAMPLE_MS     = 100; // 10 Hz recording/playback rate
const int           SYNC_TOL      = 40;  // Master pot tolerance (ADC counts) to resume live control
const unsigned long DEBOUNCE_MS   = 35;
const unsigned long LONG_PRESS_MS = 700;

// =====================================================================
//                              STATE
// =====================================================================
Servo wristServo;
Servo gripperServo;

long  rangeSteps[3], deadbandSteps[3], currentSteps[3], targetSteps[3];
bool  moving[3], dirForward[3];
unsigned long stepInterval[3], lastStepUs[3];

float    potFiltered[NUM_POTS];
uint16_t potRaw[NUM_POTS];
bool     potNew[NUM_POTS];
uint8_t  spikeCount[NUM_POTS];
uint8_t  seededMask = 0;

int           wristCurrentDeg, wristTargetDeg;
bool          gripperClosed = false;
unsigned long lastWristMs = 0;

uint8_t       adcIdx = 0, adcPhase = 0;
uint16_t      adcSum = 0;
bool          adcSettling = false;
unsigned long adcSettleUs = 0;

enum Mode { MODE_IDLE, MODE_RECORDING, MODE_AUTO_VISION, MODE_PREPLAY, MODE_PLAYING };
Mode mode = MODE_IDLE;

enum ColorSlot { SLOT_RED = 0, SLOT_BLUE = 1 };
ColorSlot selectedSlot   = SLOT_RED;
ColorSlot activePlaySlot = SLOT_RED;
bool      playFromVision = false;

// Internal SRAM storage for RED [0] and BLUE [1] trajectories
// Columns: [0]=J1 (0..255), [1]=J2 (0..255), [2]=J3 (0..255), [3]=J4 (0..255), [4]=Gripper (0/1)
uint8_t  recData[2][MAX_FRAMES][5];
uint16_t recCount[2] = {0, 0};

unsigned long lastSampleMs = 0;
unsigned long playStartMs  = 0;
uint16_t      lastPlayIdx  = 0;
uint8_t       needSyncMask = 0;

struct Button {
  uint8_t pin;
  bool stableState;
  bool lastReading;
  unsigned long lastChangeMs;
  unsigned long pressedAtMs;
  bool holdTriggered;
};

Button btnGrip = {GRIP_BTN_PIN, HIGH, HIGH, 0, 0, false};
Button btnRec  = {REC_BTN_PIN,  HIGH, HIGH, 0, 0, false};
Button btnRep  = {REP_BTN_PIN,  HIGH, HIGH, 0, 0, false};
bool   comboHandled = false;

char    cmdBuf[32];
uint8_t cmdLen = 0;

// =====================================================================
//                       NON-BLOCKING ADC (A0..A3)
// =====================================================================
void adcSelectChannel(uint8_t ch) {
  ADCSRB &= ~(1 << MUX5);
  ADMUX = (1 << REFS0) | (ch & 0x07);
  adcSettleUs = micros();
  adcSettling = true;
}

void adcService() {
  if (adcSettling) {
    if (micros() - adcSettleUs < ADC_SETTLE_US) return;
    adcSettling = false;
    ADCSRA |= (1 << ADSC);
    return;
  }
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
    adcSelectChannel(POT_CH[adcIdx]);
  } else {
    ADCSRA |= (1 << ADSC);
  }
}

// =====================================================================
//                            HELPERS
// =====================================================================
const char* slotName(ColorSlot s) {
  return (s == SLOT_RED) ? "RED" : "BLUE";
}

long potToSteps(uint8_t j, float pot) {
  return (long)(pot / 1023.0f * rangeSteps[j] + 0.5f);
}

int wristCmd(int deg) {
  return INVERT_WRIST ? (180 - deg) : deg;
}

int gripperCmd(int deg) {
  return INVERT_GRIPPER ? (180 - deg) : deg;
}

float correctedRaw(uint8_t c) {
  float raw = potRaw[c];
  return INVERT_POT[c] ? (1023.0f - raw) : raw;
}

void setGripperState(bool closed, bool forceWrite = false) {
  if (!forceWrite && gripperClosed == closed) return;
  gripperClosed = closed;
  int deg = closed ? GRIPPER_CLOSE_DEG : GRIPPER_OPEN_DEG;
  gripperServo.write(gripperCmd(deg));
  Serial.println(closed ? F("GRIP:CLOSE") : F("GRIP:OPEN"));
}

void applyPot(uint8_t c) {
  if (c < 3) {
    targetSteps[c] = potToSteps(c, potFiltered[c]);
  } else {
    int deg = constrain((int)(potFiltered[3] / 1023.0f * JOINT_SPAN_DEG[3] + 0.5f), 0, 180);
    if (abs(deg - wristTargetDeg) >= WRIST_DEADBAND_DEG) {
      wristTargetDeg = deg;
    }
  }
}

void processPot(uint8_t c) {
  float raw = correctedRaw(c);
  float diff = raw - potFiltered[c];
  if (diff < 0) diff = -diff;

  if (needSyncMask & (1 << c)) {
    if (diff > SYNC_TOL) return;
    needSyncMask &= ~(1 << c);
    spikeCount[c] = 0;
    if (needSyncMask == 0) Serial.println(F("SYNCED"));
  }

  if (diff > SPIKE_COUNTS) {
    if (++spikeCount[c] < SPIKE_CONFIRM) return;
    potFiltered[c] = raw;
  } else {
    potFiltered[c] += POT_SMOOTHING_J[c] * (raw - potFiltered[c]);
  }
  spikeCount[c] = 0;
  applyPot(c);
}

void serviceStepper(uint8_t j, unsigned long nowUs, bool useDeadband) {
  long error = targetSteps[j] - currentSteps[j];
  long db = useDeadband ? deadbandSteps[j] : 0;

  if (!moving[j]) {
    if (labs(error) > db) {
      moving[j] = true;
      dirForward[j] = (error > 0);
      stepInterval[j] = START_INTERVAL_US[j];
    } else {
      return;
    }
  }

  if (error == 0) {
    moving[j] = false;
    stepInterval[j] = START_INTERVAL_US[j];
    return;
  }

  if (nowUs - lastStepUs[j] >= stepInterval[j]) {
    lastStepUs[j] = nowUs;
    bool desiredForward = (error > 0);

    if (desiredForward != dirForward[j]) {
      if (stepInterval[j] < START_INTERVAL_US[j]) {
        stepInterval[j] += RAMP_STEP_US[j] * 2;
        if (stepInterval[j] > START_INTERVAL_US[j]) stepInterval[j] = START_INTERVAL_US[j];
      } else {
        dirForward[j] = desiredForward;
      }
    } else {
      long dist = labs(error);
      bool nearEndOfPlay = (mode == MODE_PLAYING && lastPlayIdx + 8 >= recCount[activePlaySlot]);
      if ((mode != MODE_PLAYING || nearEndOfPlay) && DECEL_STEPS[j] > 0 && dist <= DECEL_STEPS[j]) {
        unsigned long span = START_INTERVAL_US[j] - MIN_INTERVAL_US[j];
        unsigned long decelInterval = START_INTERVAL_US[j] - (span * (unsigned long)dist) / (unsigned long)DECEL_STEPS[j];
        if (stepInterval[j] < decelInterval) stepInterval[j] = decelInterval;
      } else {
        if (stepInterval[j] > MIN_INTERVAL_US[j] + RAMP_STEP_US[j]) stepInterval[j] -= RAMP_STEP_US[j];
        else stepInterval[j] = MIN_INTERVAL_US[j];
      }
    }

    digitalWrite(DIR_PIN[j], (dirForward[j] != INVERT_DIR[j]) ? HIGH : LOW);
    delayMicroseconds(5);
    digitalWrite(STEP_PIN[j], HIGH);
    delayMicroseconds(5);
    digitalWrite(STEP_PIN[j], LOW);
    currentSteps[j] += dirForward[j] ? 1 : -1;
  }
}

void serviceWristServo(unsigned long nowMs) {
  if (wristCurrentDeg != wristTargetDeg && (nowMs - lastWristMs >= WRIST_STEP_MS)) {
    lastWristMs = nowMs;
    wristCurrentDeg += (wristTargetDeg > wristCurrentDeg) ? 1 : -1;
    wristServo.write(wristCmd(wristCurrentDeg));
  }
}

bool steppersArrived() {
  for (uint8_t j = 0; j < 3; j++) {
    if (currentSteps[j] != targetSteps[j]) return false;
  }
  return true;
}

// =====================================================================
//                 INTERNAL SRAM RECORD & PLAYBACK
// =====================================================================
void recordFrameToSlot(ColorSlot slot) {
  uint16_t idx = recCount[slot];
  if (idx >= MAX_FRAMES) return;

  for (uint8_t c = 0; c < NUM_POTS; c++) {
    uint16_t val = (uint16_t)(potFiltered[c] + 0.5f);
    recData[slot][idx][c] = (uint8_t)(val >> 2); // Compress 0..1023 -> 0..255
  }
  recData[slot][idx][4] = gripperClosed ? 1 : 0;
  recCount[slot] = idx + 1;
}

void applyStoredFrame(ColorSlot slot, uint16_t idx) {
  for (uint8_t c = 0; c < NUM_POTS; c++) {
    potFiltered[c] = (float)((recData[slot][idx][c] * 1023L) / 255L);
    applyPot(c);
  }
  setGripperState(recData[slot][idx][4] != 0);
}

void startPlayback(ColorSlot slot, bool fromVision) {
  if (recCount[slot] == 0) {
    Serial.print(F("ERR:EMPTY_"));
    Serial.println(slotName(slot));
    return;
  }
  activePlaySlot = slot;
  playFromVision = fromVision;
  applyStoredFrame(slot, 0);
  mode = MODE_PREPLAY;
  Serial.print(F("PREPLAY:"));
  Serial.println(slotName(slot));
}

void finishPlayback() {
  mode = playFromVision ? MODE_AUTO_VISION : MODE_IDLE;
  needSyncMask = playFromVision ? 0 : ((1 << NUM_POTS) - 1);
  for (uint8_t c = 0; c < NUM_POTS; c++) spikeCount[c] = 0;
  Serial.println(F("DONE"));
}

void abortMotion() {
  for (uint8_t j = 0; j < 3; j++) targetSteps[j] = currentSteps[j];
  mode = MODE_IDLE;
  needSyncMask = (1 << NUM_POTS) - 1;
  for (uint8_t c = 0; c < NUM_POTS; c++) spikeCount[c] = 0;
  Serial.println(F("ABORTED"));
}

// =====================================================================
//                    BUTTONS & STATUS LED CONTROLLER
// =====================================================================
bool updateButton(Button &b, unsigned long nowMs) {
  bool reading = digitalRead(b.pin);
  if (reading != b.lastReading) {
    b.lastChangeMs = nowMs;
    b.lastReading = reading;
  }
  if ((nowMs - b.lastChangeMs) >= DEBOUNCE_MS && reading != b.stableState) {
    b.stableState = reading;
    if (b.stableState == LOW) {
      b.pressedAtMs = nowMs;
      b.holdTriggered = false;
    }
    return true;
  }
  return false;
}

void serviceButtons(unsigned long nowMs) {
  bool gripChanged = updateButton(btnGrip, nowMs);
  bool recChanged  = updateButton(btnRec, nowMs);
  bool repChanged  = updateButton(btnRep, nowMs);

  // 1. Tactile Gripper Button (D32): Direct immediate open/close control
  if (gripChanged && (mode == MODE_IDLE || mode == MODE_RECORDING)) {
    setGripperState(btnGrip.stableState == LOW);
  }

  // 2. Abort playback immediately if either panel button is pressed during playback
  if ((mode == MODE_PREPLAY || mode == MODE_PLAYING) &&
      ((recChanged && btnRec.stableState == LOW) || (repChanged && btnRep.stableState == LOW))) {
    comboHandled = true;
    abortMotion();
    return;
  }

  // 3. Simultaneous Press (Record + Replay together) -> Toggle Auto Vision Mode
  if (btnRec.stableState == LOW && btnRep.stableState == LOW) {
    if (!comboHandled && (mode == MODE_IDLE || mode == MODE_AUTO_VISION)) {
      comboHandled = true;
      if (mode == MODE_IDLE) {
        mode = MODE_AUTO_VISION;
        Serial.println(F("VISION_ON"));
      } else {
        mode = MODE_IDLE;
        Serial.println(F("VISION_OFF"));
      }
    }
    return;
  }

  if (btnRec.stableState == HIGH && btnRep.stableState == HIGH) {
    comboHandled = false;
  }
  if (comboHandled) return;

  // 4. Cancel active recording if Replay is pressed mid-recording
  if (mode == MODE_RECORDING && repChanged && btnRep.stableState == LOW) {
    recCount[selectedSlot] = 0;
    mode = MODE_IDLE;
    Serial.println(F("REC_CANCELLED"));
    return;
  }

  // 5. Record Button (Press to Start / Press again to Save & Stop)
  if (recChanged && btnRec.stableState == LOW) {
    if (mode == MODE_IDLE) {
      if (needSyncMask != 0) {
        Serial.println(F("ERR:UNSYNCED"));
      } else {
        recCount[selectedSlot] = 0;
        recordFrameToSlot(selectedSlot); // Frame 0
        lastSampleMs = nowMs;
        mode = MODE_RECORDING;
        Serial.print(F("REC_START:"));
        Serial.println(slotName(selectedSlot));
      }
    } else if (mode == MODE_RECORDING) {
      mode = MODE_IDLE;
      Serial.print(F("REC_SAVED:"));
      Serial.print(slotName(selectedSlot));
      Serial.print(F(",FRAMES="));
      Serial.println(recCount[selectedSlot]);
    }
  }

  // 6. Replay Button (Short press = Toggle RED/BLUE slot | Long hold = Replay from SRAM)
  if (mode == MODE_IDLE) {
    if (btnRep.stableState == LOW && !btnRep.holdTriggered && (nowMs - btnRep.pressedAtMs >= LONG_PRESS_MS)) {
      btnRep.holdTriggered = true;
      startPlayback(selectedSlot, false);
    }
    if (repChanged && btnRep.stableState == HIGH && !btnRep.holdTriggered) {
      selectedSlot = (selectedSlot == SLOT_RED) ? SLOT_BLUE : SLOT_RED;
      Serial.print(F("SLOT:"));
      Serial.println(slotName(selectedSlot));
    }
  }
}

void serviceLEDs(unsigned long nowMs) {
  bool redOn = false;
  bool grnOn = false;

  if (mode == MODE_RECORDING) {
    bool fastBlink = ((nowMs / 120) % 2) == 0;
    if (selectedSlot == SLOT_RED) redOn = fastBlink;
    else grnOn = fastBlink;
  } else if (mode == MODE_AUTO_VISION) {
    bool phase = ((nowMs / 400) % 2) == 0;
    redOn = phase;
    grnOn = !phase;
  } else if (mode == MODE_PREPLAY || mode == MODE_PLAYING) {
    if (activePlaySlot == SLOT_RED) redOn = true;
    else grnOn = true;
  } else {
    bool indicatorState = (needSyncMask == 0) ? true : (((nowMs / 500) % 2) == 0);
    if (selectedSlot == SLOT_RED) redOn = indicatorState;
    else grnOn = indicatorState;
  }

  digitalWrite(RED_LED_PIN, redOn ? HIGH : LOW);
  digitalWrite(GRN_LED_PIN, grnOn ? HIGH : LOW);
}

// =====================================================================
//          OPTIONAL SERIAL TRIGGER (FOR PI 5 / LAPTOP CAMERA)
// =====================================================================
void parseCommand(char *line) {
  if (line[0] == '\0') return;

  if (line[0] == 'P') {
    if (mode == MODE_IDLE || mode == MODE_AUTO_VISION) {
      ColorSlot target = (strstr(line, "BLUE") != NULL) ? SLOT_BLUE : SLOT_RED;
      startPlayback(target, mode == MODE_AUTO_VISION);
    }
  } else if (line[0] == 'X') {
    if (mode == MODE_PREPLAY || mode == MODE_PLAYING) abortMotion();
  }
}

void serviceSerial() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      cmdBuf[cmdLen] = '\0';
      parseCommand(cmdBuf);
      cmdLen = 0;
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = ch;
    }
  }
}

// =====================================================================
//                              SETUP & LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);

  pinMode(GRIP_BTN_PIN, INPUT_PULLUP);
  pinMode(REC_BTN_PIN,  INPUT_PULLUP);
  pinMode(REP_BTN_PIN,  INPUT_PULLUP);
  pinMode(RED_LED_PIN,  OUTPUT);
  pinMode(GRN_LED_PIN,  OUTPUT);

  for (uint8_t j = 0; j < 3; j++) {
    pinMode(STEP_PIN[j], OUTPUT);
    pinMode(DIR_PIN[j], OUTPUT);
    digitalWrite(STEP_PIN[j], LOW);
    float stepsPerJointRev = (float)MOTOR_STEPS_PER_REV * MICROSTEPS[j] * GEAR_RATIO[j];
    rangeSteps[j] = (long)(stepsPerJointRev * (JOINT_SPAN_DEG[j] / 360.0f));
    deadbandSteps[j] = max(2L, ((long)DEADBAND_COUNTS_J[j] * rangeSteps[j]) / 1023L + 1);
    stepInterval[j] = START_INTERVAL_US[j];
    moving[j] = false;
    dirForward[j] = true;
    lastStepUs[j] = 0;
  }

  // Seed all 4 pots before enabling motor motion
  adcIdx = 0; adcPhase = 0; adcSum = 0;
  adcSelectChannel(POT_CH[0]);
  while (seededMask != (uint8_t)((1 << NUM_POTS) - 1)) adcService();
  for (uint8_t c = 0; c < NUM_POTS; c++) {
    potFiltered[c] = correctedRaw(c);
    potNew[c] = false;
    spikeCount[c] = 0;
  }

  // Assume Slave starts aligned with Master Rest Pose
  for (uint8_t j = 0; j < 3; j++) {
    targetSteps[j]  = potToSteps(j, potFiltered[j]);
    currentSteps[j] = targetSteps[j];
  }

  wristCurrentDeg = constrain((int)(potFiltered[3] / 1023.0f * JOINT_SPAN_DEG[3] + 0.5f), 0, 180);
  wristTargetDeg  = wristCurrentDeg;

  wristServo.attach(WRIST_SERVO_PIN);
  gripperServo.attach(GRIPPER_SERVO_PIN);
  wristServo.write(wristCmd(wristCurrentDeg));

  // Set initial gripper state directly from tactile button
  bool initClosed = (digitalRead(GRIP_BTN_PIN) == LOW);
  btnGrip.stableState = initClosed ? LOW : HIGH;
  btnGrip.lastReading = btnGrip.stableState;
  setGripperState(initClosed, true);

  Serial.println(F("READY_STANDALONE"));
}

void loop() {
  unsigned long nowMs = millis();

  serviceSerial();
  serviceButtons(nowMs);
  serviceLEDs(nowMs);

  adcService();
  bool liveFollow = (mode == MODE_IDLE || mode == MODE_RECORDING);
  for (uint8_t c = 0; c < NUM_POTS; c++) {
    if (potNew[c]) {
      potNew[c] = false;
      if (liveFollow) processPot(c);
    }
  }

  if (mode == MODE_RECORDING) {
    if (nowMs - lastSampleMs >= SAMPLE_MS) {
      lastSampleMs = nowMs;
      recordFrameToSlot(selectedSlot);
      if (recCount[selectedSlot] >= MAX_FRAMES) {
        mode = MODE_IDLE;
        Serial.println(F("REC_FULL_SAVED"));
      }
    }
  } else if (mode == MODE_PREPLAY) {
    if (steppersArrived()) {
      playStartMs = nowMs;
      lastPlayIdx = 0;
      mode = MODE_PLAYING;
      Serial.println(F("PLAYING"));
    }
  } else if (mode == MODE_PLAYING) {
    unsigned long elapsed = nowMs - playStartMs;
    uint16_t idx = (uint16_t)(elapsed / SAMPLE_MS);
    if (idx < recCount[activePlaySlot]) {
      if (idx != lastPlayIdx) {
        lastPlayIdx = idx;
        applyStoredFrame(activePlaySlot, idx);
      }
    } else {
      unsigned long endTime = (unsigned long)recCount[activePlaySlot] * SAMPLE_MS;
      if (steppersArrived() || (elapsed - endTime >= 1500)) {
        finishPlayback();
      }
    }
  }

  unsigned long nowUs = micros();
  bool useDeadband = (mode == MODE_IDLE || mode == MODE_RECORDING);
  for (uint8_t j = 0; j < 3; j++) serviceStepper(j, nowUs, useDeadband);
  serviceWristServo(nowMs);
}