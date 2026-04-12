#pragma once

#include <Arduino.h>

typedef struct LightControlPacket {
  uint32_t sequence;
  uint8_t ledOn;
  float wave;
  uint16_t ramp;
  uint32_t uptimeMs;
} LightControlPacket;