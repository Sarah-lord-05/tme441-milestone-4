#include "sensors.h"

namespace {
const float PLAY_PEN_SIZE_CM = 150.0;
const float SEARCH_MARGIN_CM = 18.0;
const float SCAN_LANE_SPACING_CM = 25.0;
const float GRIPPER_APPROACH_OFFSET_CM = 10.0;
const uint8_t MAX_BLOCKS = 4;

uint16_t processedTagMask = 0;
uint8_t blocksFlipped = 0;
}

/* Return true when this valid tag ID has already been processed.
 * @param tagId HuskyLens AprilTag ID in the configured range 1 through 12.
 * @return True when the ID's block has already been flipped.
 */
bool isTagProcessed(uint8_t tagId) {
  return tagId < 1 || tagId > 12 ||
         (processedTagMask & (static_cast<uint16_t>(1) << tagId)) != 0;
}

/* Select the nearest straight-line point on the play-pen boundary.
 * @param xCm Current robot X coordinate in centimeters.
 * @param yCm Current robot Y coordinate in centimeters.
 * @param boundaryX Receives the selected boundary X coordinate.
 * @param boundaryY Receives the selected boundary Y coordinate.
 */
void findNearestBoundary(float xCm, float yCm, float &boundaryX,
                         float &boundaryY) {
  const float distances[4] = {xCm, yCm, PLAY_PEN_SIZE_CM - xCm,
                              PLAY_PEN_SIZE_CM - yCm};
  uint8_t nearest = 0;
  for (uint8_t side = 1; side < 4; ++side) {
    if (distances[side] < distances[nearest]) {
      nearest = side;
    }
  }

  boundaryX = xCm;
  boundaryY = yCm;
  if (nearest == 0) {
    boundaryX = 0.0;
  } else if (nearest == 1) {
    boundaryY = 0.0;
  } else if (nearest == 2) {
    boundaryX = PLAY_PEN_SIZE_CM;
  } else {
    boundaryY = PLAY_PEN_SIZE_CM;
  }
}

/* Flip a newly found block and set it down at the nearest boundary.
 * @param observation Camera measurement of the block's visible AprilTag.
 * @return True when the block has been handled; false on navigation failure.
 */
bool handleBlock(const TagObservation &observation) {
  if (isTagProcessed(observation.id)) {
    return true;
  }
  if (blocksFlipped >= MAX_BLOCKS) {
    Serial.println("More than four blocks detected; stopping for safety.");
    return false;
  }

  processedTagMask |= static_cast<uint16_t>(1) << observation.id;
  const float targetRange =
      max(0.0f, observation.distanceCm - GRIPPER_APPROACH_OFFSET_CM);
  const float blockX =
      robot_pose.x + targetRange * cos(robot_pose.theta + observation.bearingRad);
  const float blockY =
      robot_pose.y + targetRange * sin(robot_pose.theta + observation.bearingRad);

  if (!driveTo(blockX, blockY, nullptr, processedTagMask) ||
      !flipAndReleaseBlock()) {
    return false;
  }

  float boundaryX;
  float boundaryY;
  findNearestBoundary(robot_pose.x, robot_pose.y, boundaryX, boundaryY);
  if (!driveTo(boundaryX, boundaryY, nullptr, processedTagMask)) {
    return false;
  }

  ++blocksFlipped;
  Serial.print("Flipped block with tag ");
  Serial.println(observation.id);
  return true;
}

/* Navigate to a scan waypoint, pausing to remove newly detected blocks.
 * @param xCm Waypoint X coordinate in centimeters.
 * @param yCm Waypoint Y coordinate in centimeters.
 * @return True when the waypoint is reached; false on detection or motion failure.
 */
bool travelToScanWaypoint(float xCm, float yCm) {
  while (true) {
    TagObservation observation = {0, 0, 0, 0.0, 0.0};
    if (driveTo(xCm, yCm, &observation, processedTagMask)) {
      return true;
    }
    if (observation.id == 0 || !handleBlock(observation)) {
      return false;
    }
  }
}

/* Sweep parallel lanes inside the 150 cm square and handle tags as found.
 * @return True when every scan lane has been traversed successfully.
 */
bool scanPlayPen() {
  const float first = SEARCH_MARGIN_CM;
  const float last = PLAY_PEN_SIZE_CM - SEARCH_MARGIN_CM;
  bool leftToRight = true;

  for (float y = first; y <= last + 0.01; y += SCAN_LANE_SPACING_CM) {
    const float startX = leftToRight ? first : last;
    const float endX = leftToRight ? last : first;

    if (!travelToScanWaypoint(startX, y) ||
        !travelToScanWaypoint(endX, y)) {
      return false;
    }

    leftToRight = !leftToRight;
  }

  return true;
}

/* Search, flip detected blocks, and return to the start pose and heading. */
void runBlockSortingMission() {
  if (!scanPlayPen()) {
    stopRobot();
    Serial.println("Mission stopped because navigation or manipulation failed.");
    return;
  }

  if (!driveTo(0.0, 0.0, nullptr, processedTagMask) ||
      !turnToHeading(0.0)) {
    stopRobot();
    Serial.println("Mission stopped before returning to the start pose.");
    return;
  }

  stopRobot();
  Serial.print("Search complete. Blocks flipped: ");
  Serial.println(blocksFlipped);
}
