#include <AccelStepper.h>

const int STEP_PIN = 9;
const int DIR_PIN  = 1;

// Define stepper in DRIVER mode (1 = external step/dir driver)
AccelStepper stepperJ1(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

void setup() {
  // 3200 steps/rev at 1/16 microstepping -> 1600 steps/s = 180 deg/sec
  stepperJ1.setMaxSpeed(1600.0);
  stepperJ1.setAcceleration(1200.0); // Smooth ramp-up and ramp-down
  stepperJ1.moveTo(1600);            // Target +180 degrees
}

void loop() {
  // Reverse direction smoothly at each end of the 180-degree sweep
  if (stepperJ1.distanceToGo() == 0) {
    delay(400);
    stepperJ1.moveTo(-stepperJ1.currentPosition());
  }

  // Must be called continuously without blocking delays
  stepperJ1.run();
}