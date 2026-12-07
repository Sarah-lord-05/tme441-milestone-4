#include "sensors.h"

namespace {
const int CAMERA_CENTER_X = 160;
const float CAMERA_HORIZONTAL_FOV_RAD = 1.0472;
const float TAG_WIDTH_CM = 5.0;
const float CAMERA_FOCAL_LENGTH_PX = 250.0;
const unsigned long SENSOR_POLL_INTERVAL_MS = 100;

HUSKYLENS huskylens;
unsigned long lastSensorPollTime = 0;
unsigned long lastRequestErrorTime = 0;
}

/* Connect to the HuskyLens over I2C and select AprilTag recognition mode.
 * @return True when the sensor connection succeeds.
 */
bool initSensors() {
  Wire.begin();
  if (!huskylens.begin(Wire)) {
    return false;
  }

  huskylens.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);
  return true;
}

/* Read one configured AprilTag and estimate its range and horizontal bearing.
 * @param observation Receives the tag ID and camera-relative measurements.
 * @param ignoredTagMask IDs to skip because their blocks were already handled.
 * @return True when a valid tag was read; otherwise false.
 */
bool readBlockTag(TagObservation &observation, uint16_t ignoredTagMask) {
  const unsigned long now = millis();
  if (now - lastSensorPollTime < SENSOR_POLL_INTERVAL_MS) {
    return false;
  }
  lastSensorPollTime = now;

  if (!huskylens.request()) {
    if (now - lastRequestErrorTime >= 1000) {
      Serial.println("HuskyLens request failed during search.");
      lastRequestErrorTime = now;
    }
    return false;
  }

  if (!huskylens.available()) {
    return false;
  }

  while (huskylens.available()) {
    const HUSKYLENSResult result = huskylens.read();
    if (result.ID < 1 || result.ID > 12 || result.width <= 0 ||
        (ignoredTagMask & (static_cast<uint16_t>(1) << result.ID)) != 0) {
      continue;
    }

    observation.id = static_cast<uint8_t>(result.ID);
    observation.xCenter = result.xCenter;
    observation.width = result.width;
    observation.distanceCm =
        CAMERA_FOCAL_LENGTH_PX * TAG_WIDTH_CM / result.width;
    observation.bearingRad =
        (CAMERA_CENTER_X - result.xCenter) * CAMERA_HORIZONTAL_FOV_RAD / 320.0;
    return true;
  }

  return false;
}
