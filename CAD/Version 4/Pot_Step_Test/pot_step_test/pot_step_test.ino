#include <AccelStepper.h>
AccelStepper stepper(AccelStepper::DRIVER, 8, 9);
const int enPin = 10;
float filt;

void setup() {
  pinMode(enPin, OUTPUT);
  digitalWrite(enPin, LOW);
  stepper.setMaxSpeed(1000);
  stepper.setAcceleration(500);
  filt = analogRead(A0);
}

void loop() {
  filt += 0.1 * (analogRead(A0) - filt);          // noise filter
  long target = map((long)filt, 0, 1023, 0, 3200); // full pot travel to motor steps
  if (abs(target - stepper.currentPosition()) > 4) stepper.moveTo(target);
  stepper.run();
}