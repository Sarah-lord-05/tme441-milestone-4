#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>

struct TagObservation {
  uint8_t id;
  int xCenter;
  int width;
  float distanceCm;
  float bearingRad;
};

bool initSensors();
bool readBlockTag(TagObservation &observation, uint16_t ignoredTagMask);

#endif
