/*
 * TME 441 Milestone 4: search for AprilTag blocks, flip them, and return home.
 */

#include <Arduino.h>
#include <Encoder.h>
#include <HUSKYLENS.h>
#include <Servo.h>
#include <Wire.h>

#include "motor_control.h"
#include "sensors.h"

bool initManipulator();
bool flipAndReleaseBlock();
bool driveTo(float xCm, float yCm, TagObservation *observation,
             uint16_t ignoredTagMask);
bool turnToHeading(float targetHeadingRad);
void stopRobot();
void runBlockSortingMission();

/* Run the complete search-and-sort mission once after hardware initialization. */
void setup() {
  Serial.begin(115200);
  initMotors();
  resetPID();

  if (!isDriveConfigurationValid()) {
    motorHalt(LMOTOR);
    motorHalt(RMOTOR);
    Serial.println("Drive configuration invalid; set calibrated PID and encoder values.");
    while (true) {
      delay(1000);
    }
  }

  if (!initSensors()) {
    motorHalt(LMOTOR);
    motorHalt(RMOTOR);
    Serial.println("HuskyLens initialization failed.");
    while (true) {
      delay(1000);
    }
  }

  if (!initManipulator()) {
    motorHalt(LMOTOR);
    motorHalt(RMOTOR);
    Serial.println("Manipulator initialization failed.");
    while (true) {
      delay(1000);
    }
  }

  runBlockSortingMission();
}

/* Keep the robot stopped after the one-time mission completes. */
void loop() {
  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
}
