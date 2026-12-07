#include "sensors.h"

namespace {
const float HEADING_TOLERANCE_RAD = 0.04;
const float POSITION_TOLERANCE_CM = 2.0;
const float HEADING_CORRECTION_GAIN = 80.0;
const float TURN_CORRECTION_GAIN = 100.0;
const long CRUISE_SPEED_TICKS_PER_SECOND = 100;
const long MAX_TURN_SPEED_TICKS_PER_SECOND = 100;
const long MIN_TURN_SPEED_TICKS_PER_SECOND = 35;
const unsigned long MOTION_TIMEOUT_MS = 180000;
}

/* Normalize an angle to the interval [-pi, pi].
 * @param angleRad Angle in radians.
 * @return Equivalent normalized angle in radians.
 */
float normalizeAngle(float angleRad) {
  while (angleRad > PI) {
    angleRad -= 2.0 * PI;
  }
  while (angleRad < -PI) {
    angleRad += 2.0 * PI;
  }
  return angleRad;
}

/* Stop both motors and clear PID history to prevent stale control output. */
void stopRobot() {
  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
  resetPID();
}

/* Rotate in place until the requested heading is reached or time expires.
 * @param targetHeadingRad Desired absolute heading in radians.
 * @return True when the heading is within tolerance.
 */
bool turnToHeading(float targetHeadingRad) {
  resetPID();
  const unsigned long startTime = millis();

  while (millis() - startTime < MOTION_TIMEOUT_MS) {
    const float error = normalizeAngle(targetHeadingRad - robot_pose.theta);
    if (fabs(error) <= HEADING_TOLERANCE_RAD) {
      stopRobot();
      return true;
    }

    long turnSpeed = static_cast<long>(fabs(error) * TURN_CORRECTION_GAIN);
    turnSpeed = constrain(turnSpeed, MIN_TURN_SPEED_TICKS_PER_SECOND,
                          MAX_TURN_SPEED_TICKS_PER_SECOND);
    if (error < 0) {
      turnSpeed = -turnSpeed;
    }

    updatePID(-turnSpeed, turnSpeed, false);
    delay(2);
  }

  stopRobot();
  return false;
}

/* Drive a signed distance while correcting heading and watching for new tags.
 * @param distanceCm Forward distance in centimeters; negative drives backward.
 * @param headingRad Heading to maintain in radians.
 * @param observation Receives a newly detected tag when non-null.
 * @param ignoredTagMask Tag IDs that must not interrupt this motion.
 * @return True when the requested distance is reached; false on tag or timeout.
 */
bool driveDistance(float distanceCm, float headingRad,
                   TagObservation *observation, uint16_t ignoredTagMask) {
  if (fabs(distanceCm) <= POSITION_TOLERANCE_CM) {
    return true;
  }

  resetPID();
  const float startX = robot_pose.x;
  const float startY = robot_pose.y;
  const float direction = distanceCm >= 0 ? 1.0 : -1.0;
  const long baseSpeed =
      static_cast<long>(direction * CRUISE_SPEED_TICKS_PER_SECOND);
  const unsigned long startTime = millis();

  while (millis() - startTime < MOTION_TIMEOUT_MS) {
    const float traveled =
        ((robot_pose.x - startX) * cos(headingRad) +
         (robot_pose.y - startY) * sin(headingRad)) *
        direction;
    if (traveled >= fabs(distanceCm) - POSITION_TOLERANCE_CM) {
      stopRobot();
      return true;
    }

    if (observation != nullptr &&
        readBlockTag(*observation, ignoredTagMask)) {
      stopRobot();
      return false;
    }

    const float headingError = normalizeAngle(headingRad - robot_pose.theta);
    const long correction = static_cast<long>(
        constrain(headingError * HEADING_CORRECTION_GAIN, -40.0, 40.0));
    updatePID(baseSpeed - correction, baseSpeed + correction, false);
    delay(2);
  }

  stopRobot();
  return false;
}

/* Drive to a field coordinate, optionally stopping when a tag is detected.
 * @param xCm Destination X coordinate in centimeters.
 * @param yCm Destination Y coordinate in centimeters.
 * @param observation Receives a detected tag when non-null.
 * @param ignoredTagMask Tag IDs that must not interrupt this motion.
 * @return True when the destination is reached; false on tag or motion failure.
 */
bool driveTo(float xCm, float yCm, TagObservation *observation,
             uint16_t ignoredTagMask) {
  const float deltaX = xCm - robot_pose.x;
  const float deltaY = yCm - robot_pose.y;
  const float distance = sqrt(deltaX * deltaX + deltaY * deltaY);
  if (distance <= POSITION_TOLERANCE_CM) {
    return true;
  }

  const float heading = atan2(deltaY, deltaX);
  if (!turnToHeading(heading)) {
    return false;
  }
  return driveDistance(distance, heading, observation, ignoredTagMask);
}
