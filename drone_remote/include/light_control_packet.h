#pragma once

#include <Arduino.h>

typedef struct LightControlPacket {
  uint32_t sequence;
  uint32_t uptimeMs;
  uint8_t armed;
  uint8_t trimModeActive;
  uint8_t escCalibrationActive;
  uint8_t throttle;         // 0-100 overall throttle request
  int8_t yaw;               // -100..100
  int8_t pitch;             // -100..100
  int8_t roll;              // -100..100
  int8_t motorTrim[4];      // per-motor fine tune, -20..20 by default
} LightControlPacket;