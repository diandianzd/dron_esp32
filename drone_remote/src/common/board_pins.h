#pragma once

#include <Arduino.h>

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

namespace app {
static constexpr int kLedPin = LED_BUILTIN;
}