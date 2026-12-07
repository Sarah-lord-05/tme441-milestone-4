namespace {
const uint8_t GRIPPER_SERVO_PIN = 11;
const uint8_t WRIST_SERVO_PIN = 12;
const int GRIPPER_OPEN_ANGLE = 25;
const int GRIPPER_CLOSED_ANGLE = 80;
const int WRIST_HOME_ANGLE = 0;
const int WRIST_FLIP_ANGLE = 180;
const unsigned long MANIPULATOR_SETTLE_MS = 500;

Servo gripperServo;
Servo wristServo;
}

/* Attach the gripper and wrist servos and move them to their starting positions.
 * @return True when both servo attachments succeed.
 */
bool initManipulator() {
  if (gripperServo.attach(GRIPPER_SERVO_PIN) == INVALID_SERVO ||
      wristServo.attach(WRIST_SERVO_PIN) == INVALID_SERVO) {
    return false;
  }

  gripperServo.write(GRIPPER_OPEN_ANGLE);
  wristServo.write(WRIST_HOME_ANGLE);
  delay(MANIPULATOR_SETTLE_MS);
  return true;
}

/* Grip a block, rotate it 180 degrees in the air, and release it.
 * @return True after the complete flip-and-release sequence.
 */
bool flipAndReleaseBlock() {
  gripperServo.write(GRIPPER_CLOSED_ANGLE);
  delay(MANIPULATOR_SETTLE_MS);

  wristServo.write(WRIST_FLIP_ANGLE);
  delay(MANIPULATOR_SETTLE_MS);

  gripperServo.write(GRIPPER_OPEN_ANGLE);
  delay(MANIPULATOR_SETTLE_MS);

  wristServo.write(WRIST_HOME_ANGLE);
  delay(MANIPULATOR_SETTLE_MS);
  return true;
}
