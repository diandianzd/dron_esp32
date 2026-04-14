#pragma once

#include <Arduino.h>

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

namespace app {
static constexpr int kLedPin = LED_BUILTIN;

// ESC output pins for four motors
static constexpr int kEscPin1 = 25;  // Motor 1 (front-left)
static constexpr int kEscPin2 = 26;  // Motor 2 (front-right)
static constexpr int kEscPin3 = 27;  // Motor 3 (rear-left)
static constexpr int kEscPin4 = 14;  // Motor 4 (rear-right)
static constexpr int kEscPins[] = {kEscPin1, kEscPin2, kEscPin3, kEscPin4};
static constexpr int kEscCount = 4;

// ESC PWM parameters
static constexpr int kEscFreqHz = 50;         // 50Hz for standard ESC
static constexpr int kEscResolution = 16;     // 16-bit resolution
static constexpr uint32_t kEscPulseMinUs = 1000;  // 1000μs = idle
static constexpr uint32_t kEscPulseMaxUs = 2000;  // 2000μs = full throttle

// Sender-side throttle cap, 0-100
static constexpr uint8_t kRemoteThrottleLimit = 70;

// Fixed per-motor throttle test values, 0-100
static constexpr uint8_t kRemoteMotorThrottleTest[kEscCount] = {35, 40, 45, 50};
}