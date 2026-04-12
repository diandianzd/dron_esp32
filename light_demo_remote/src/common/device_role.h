#pragma once

#include <Arduino.h>

#ifndef DEVICE_ROLE_REMOTE
#define DEVICE_ROLE_REMOTE 1
#endif

namespace app {
inline const char *deviceLabel() {
  return DEVICE_ROLE_REMOTE ? "ESP-NOW remote" : "ESP-NOW receiver";
}
}