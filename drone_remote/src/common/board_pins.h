#pragma once

#include <Arduino.h>

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

namespace app {
static constexpr int kLedPin = LED_BUILTIN;

// -------- Remote control input pins --------
// Use ADC1 pins so analog reads remain stable while Wi-Fi/ESP-NOW is active.
static constexpr int kRemoteLeftStickXPin = 32;    // yaw
static constexpr int kRemoteLeftStickYPin = 33;    // throttle
static constexpr int kRemoteRightStickXPin = 34;   // roll / trim lateral
static constexpr int kRemoteRightStickYPin = 35;   // pitch / trim longitudinal
static constexpr int kRemoteArmButtonPin = 25;     // toggle arm/disarm, active LOW
static constexpr int kRemoteTrimButtonPin = 26;    // hold for trim mode, active LOW

static constexpr bool kRemoteButtonsActiveLow = true;
static constexpr bool kRemoteInvertThrottle = false;
static constexpr bool kRemoteInvertYaw = true;
static constexpr bool kRemoteInvertPitch = false;
static constexpr bool kRemoteInvertRoll = true;

static constexpr int kRemoteAdcMin = 0;
static constexpr int kRemoteAdcMax = 4095;
static constexpr int kRemoteAdcCenter = 2048;
static constexpr int kRemoteCenteredSamples = 32;
static constexpr int kRemoteAxisDeadzonePercent = 8;
static constexpr int kRemoteThrottleDeadzonePercent = 3;
static constexpr uint8_t kRemoteThrottleCenterValue = 27;

static constexpr unsigned long kRemoteButtonDebounceMs = 35;
static constexpr unsigned long kRemoteTrimActivationMs = 800;
static constexpr unsigned long kRemoteTrimRepeatMs = 120;
static constexpr int8_t kRemoteTrimInputThresholdPercent = 35;
static constexpr int8_t kRemoteTrimStep = 1;
static constexpr int8_t kRemoteTrimLimit = 20;

// Full-stick authority translated to motor throttle delta on receiver side.
static constexpr int8_t kPitchMixLimit = 18;
static constexpr int8_t kRollMixLimit = 18;
static constexpr int8_t kYawMixLimit = 12;
static constexpr uint8_t kAttitudeControlMinThrottle = 8;
static constexpr float kPitchTargetAngleMaxDeg = 18.0f;
static constexpr float kRollTargetAngleMaxDeg = 18.0f;
static constexpr float kPitchAngleKp = 0.85f;
static constexpr float kPitchAngleKi = 0.15f;
static constexpr float kPitchAngleKd = 0.10f;
static constexpr float kRollAngleKp = 0.85f;
static constexpr float kRollAngleKi = 0.15f;
static constexpr float kRollAngleKd = 0.10f;
static constexpr float kPitchIntegralLimitDeg = 25.0f;
static constexpr float kRollIntegralLimitDeg = 25.0f;

// Receiver-side MPU6050 I2C pins and attitude settings.
static constexpr int kImuSdaPin = 21;
static constexpr int kImuSclPin = 22;
static constexpr uint8_t kImuAddress = 0x68;
static constexpr uint16_t kImuStartupCalibrationSamples = 400;
static constexpr float kImuComplementaryAlpha = 0.98f;
static constexpr unsigned long kImuPrintIntervalMs = 200;
static constexpr unsigned long kReceiverPacketPrintIntervalMs = 500;
static constexpr bool kImuSwapPitchRoll = false;
static constexpr bool kImuInvertPitch = false;
static constexpr bool kImuInvertRoll = false;

// ESC output pins for four motors
static constexpr int kEscPin1 = 25;  // Motor 1 (front-left)
static constexpr int kEscPin2 = 26;  // Motor 2 (front-right)
static constexpr int kEscPin3 = 27;  // Motor 3 (rear-left)
static constexpr int kEscPin4 = 14;  // Motor 4 (rear-right)
static constexpr int kEscPins[] = {kEscPin1, kEscPin2, kEscPin3, kEscPin4};
static constexpr int kEscChannels[] = {0, 1, 2, 3};
static constexpr int kEscCount = 4;

// ESC PWM parameters
static constexpr int kEscFreqHz = 50;         // 50Hz for standard ESC
static constexpr int kEscResolution = 16;     // 16-bit resolution
static constexpr uint32_t kEscPulseMinUs = 1000;  // 1000μs = idle
static constexpr uint32_t kEscPulseMaxUs = 2000;  // 2000μs = full throttle
static constexpr uint8_t kEscArmedIdleThrottle = 24;

// Sender-side throttle cap, 0-100
static constexpr uint8_t kRemoteThrottleLimit = 70;
}