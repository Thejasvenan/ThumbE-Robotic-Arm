#include <AccelStepper.h>
#include <Servo.h>

AccelStepper stepper(AccelStepper::DRIVER, 8, 9);
const int enPin = 10;
Servo wristServo;
int playIndex = 0;

float stepFilt, servoFilt;

const int MAX_SAMPLES = 400;
long recStepper[MAX_SAMPLES];
int recServo[MAX_SAMPLES];
int sampleCount = 0;
unsigned long lastSample = 0;
const int SAMPLE_MS = 50;

enum State { IDLE, RECORDING, PLAYING };
State state = IDLE;

void setup() {
  Serial.begin(115200);
  pinMode(enPin, OUTPUT);
  digitalWrite(enPin, LOW);
  stepper.setMaxSpeed(1000);
  stepper.setAcceleration(500);
  wristServo.attach(6);
  stepFilt = analogRead(A0);
  servoFilt = analogRead(A1);
  Serial.println("Ready. 'r' = start/stop record, 'p' = play");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r') {
      if (state != RECORDING) {
        state = RECORDING;
        sampleCount = 0;
        Serial.println("Recording started");
      } else {
        state = IDLE;
        Serial.print("Recording stopped, samples: ");
        Serial.println(sampleCount);
      }
    } else if (c == 'p' && state == IDLE && sampleCount > 0) {
      state = PLAYING;
      playIndex = 0;
      lastSample = millis();      // ← set ONCE, here
      Serial.println("Playing back");
    }
  }
  stepFilt += 0.1 * (analogRead(A0) - stepFilt);
  servoFilt += 0.1 * (analogRead(A1) - servoFilt);
  long liveStepTarget = map((long)stepFilt, 0, 1023, 0, 3200);
  int liveServoAngle = map((long)servoFilt, 0, 1023, 0, 180);

  if (state == IDLE) {
    if (abs(liveStepTarget - stepper.currentPosition()) > 4) stepper.moveTo(liveStepTarget);
    wristServo.write(liveServoAngle);
  }

  else if (state == RECORDING) {
    if (abs(liveStepTarget - stepper.currentPosition()) > 4) stepper.moveTo(liveStepTarget);
    wristServo.write(liveServoAngle);

    if (millis() - lastSample >= SAMPLE_MS && sampleCount < MAX_SAMPLES) {
      lastSample = millis();
      recStepper[sampleCount] = liveStepTarget;
      recServo[sampleCount] = liveServoAngle;
      sampleCount++;
    }
    if (sampleCount >= MAX_SAMPLES) {
      state = IDLE;
      Serial.println("Buffer full, recording stopped");
    }
  }

  else if (state == PLAYING) {
    if (millis() - lastSample >= SAMPLE_MS) {
      lastSample = millis();
      stepper.moveTo(recStepper[playIndex]);
      wristServo.write(recServo[playIndex]);
      playIndex++;
      if (playIndex >= sampleCount) {
        playIndex = 0;
        state = IDLE;
        Serial.println("Playback done");
      }
    }
  }

  stepper.run();
}