#pragma once

#include <Arduino.h>

#ifndef DEVICE_ROLE_SENDER
#define DEVICE_ROLE_SENDER 1
#endif

namespace app {
inline const char *deviceLabel() {
  return DEVICE_ROLE_SENDER ? "ESP-NOW sender" : "ESP-NOW receiver";
}
}