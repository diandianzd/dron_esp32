#pragma once

#include <Arduino.h>

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

namespace app {
static constexpr int kLedPin = LED_BUILTIN;

namespace sender {
// Use ADC1 pins so analog reads remain stable while Wi-Fi/ESP-NOW is active.
// Both joystick modules are mounted rotated 90 degrees counter-clockwise,
// so the logical left/right axis comes from the module Y pin and the
// logical up/down axis comes from the module X pin.
static constexpr int kLeftStickXPin = 35;    // yaw, left stick Y wire -> GPIO35
static constexpr int kLeftStickYPin = 34;    // throttle, left stick X wire -> GPIO34
static constexpr int kRightStickXPin = 33;   // roll / trim lateral, right stick Y wire -> GPIO33
static constexpr int kRightStickYPin = 32;   // pitch / trim longitudinal, right stick X wire -> GPIO32
static constexpr int kArmButtonPin = 25;     // toggle arm/disarm, active LOW
static constexpr int kTrimButtonPin = 26;    // hold for trim mode, active LOW

static constexpr bool kButtonsActiveLow = true;
static constexpr bool kInvertThrottle = false;
static constexpr bool kInvertYaw = false;
static constexpr bool kInvertPitch = false;
static constexpr bool kInvertRoll = false;

static constexpr int kAdcMin = 0;
static constexpr int kAdcMax = 4095;
static constexpr int kAdcCenter = 2048;
static constexpr int kCenteredSamples = 32;
static constexpr int kAxisDeadzonePercent = 8;
static constexpr int kThrottleDeadzonePercent = 3;
static constexpr int8_t kTiltDebounceThresholdPercent = 3;
static constexpr float kTiltCurveExpo = 0.35f;
static constexpr float kTiltSmoothingTimeConstantSec = 0.08f;
static constexpr uint8_t kThrottleCenterValue = 17;
static constexpr uint8_t kThrottleLimit = 70;

static constexpr unsigned long kButtonDebounceMs = 35;
static constexpr unsigned long kTrimActivationMs = 800;
static constexpr unsigned long kTrimRepeatMs = 120;
static constexpr unsigned long kConfigResetWindowMs = 900;
static constexpr uint8_t kConfigResetPressCount = 3;
static constexpr uint8_t kEscCalibrationPressCount = 4;
static constexpr int8_t kTrimInputThresholdPercent = 35;
static constexpr int8_t kTrimStep = 1;
static constexpr int8_t kTrimLimit = 20;
}

namespace attitude {
static constexpr int8_t kPitchMixLimit = 14;
static constexpr int8_t kRollMixLimit = 12;
static constexpr int8_t kYawMixLimit = 12;
// Keep attitude closed-loop disabled while the craft is still on the ground,
// otherwise the frame can shake because the controller is fighting friction.
static constexpr uint8_t kControlMinThrottle = 12;
static constexpr uint8_t kControlFullThrottle = 22;
static constexpr uint8_t kArmAcceptMaxThrottle = 5;
static constexpr bool kEnableMixerDesaturation = true;
static constexpr float kPitchTargetAngleMaxDeg = 10.0f;
static constexpr float kRollTargetAngleMaxDeg = 9.0f;
static constexpr float kPitchRollStickExpo = 0.45f;
static constexpr float kYawStickExpo = 0.30f;
static constexpr float kPitchRollSetpointTimeConstantSec = 0.14f;
static constexpr float kYawSetpointTimeConstantSec = 0.08f;
static constexpr float kPitchAngleToRateKp = 3.2f;
static constexpr float kRollAngleToRateKp = 2.8f;
static constexpr float kPitchTargetRateLimitDegPerSec = 55.0f;
static constexpr float kRollTargetRateLimitDegPerSec = 50.0f;
static constexpr float kYawTargetRateLimitDegPerSec = 120.0f;
static constexpr float kPitchRateKp = 0.11f;
static constexpr float kPitchRateKi = 0.045f;
static constexpr float kPitchRateKd = 0.0020f;
static constexpr float kRollRateKp = 0.10f;
static constexpr float kRollRateKi = 0.040f;
static constexpr float kRollRateKd = 0.0022f;
static constexpr float kYawRateKp = 0.09f;
static constexpr float kYawRateKi = 0.06f;
static constexpr float kYawRateKd = 0.0010f;
static constexpr float kPitchRateIntegralLimit = 80.0f;
static constexpr float kRollRateIntegralLimit = 80.0f;
static constexpr float kYawRateIntegralLimit = 90.0f;
static constexpr float kRateDerivativeFilterAlpha = 0.82f;
static constexpr float kGyroRateFilterTimeConstantSec = 0.06f;
static constexpr float kAngleResponseSoftZoneDeg = 3.0f;
static constexpr float kAngleResponseHardZoneDeg = 12.0f;
static constexpr float kAngleResponseMinScale = 0.50f;
static constexpr float kAngleResponseMaxScale = 1.10f;
static constexpr float kPitchAngleShiftDeg = 0.0f;
static constexpr float kRollAngleShiftDeg = 0.0f;
static constexpr float kPitchLevelOffsetDeg = -1.8f;
static constexpr float kRollLevelOffsetDeg = -0.5f;
static constexpr float kTiltPowerLimitAngleDeg = 30.0f;
static constexpr float kEmergencyStopAngleDeg = 40.0f;
static constexpr float kEmergencyStopTiltFilterTimeConstantSec = 0.12f;
static constexpr unsigned long kEmergencyStopDebounceMs = 180;

static constexpr int kImuSdaPin = 21;
static constexpr int kImuSclPin = 22;
static constexpr uint8_t kImuAddress = 0x68;
static constexpr uint16_t kImuStartupCalibrationSamples = 400;
static constexpr float kImuComplementaryAlpha = 0.98f;
static constexpr unsigned long kImuPrintIntervalMs = 1000;
static constexpr unsigned long kReceiverPacketPrintIntervalMs = 1000;
static constexpr bool kSwapPitchRoll = false;
static constexpr bool kInvertPitch = false;
static constexpr bool kInvertRoll = false;
static constexpr bool kInvertYawRate = false;
}

namespace motor {
static constexpr int kPinFrontLeft = 25;
static constexpr int kPinFrontRight = 26;
static constexpr int kPinRearLeft = 27;
static constexpr int kPinRearRight = 14;
static constexpr int kPins[] = {kPinFrontLeft, kPinFrontRight, kPinRearLeft, kPinRearRight};
static constexpr int kChannels[] = {0, 1, 2, 3};
static constexpr int kCount = 4;

static constexpr int kPwmFreqHz = 50;
static constexpr int kPwmResolution = 16;
static constexpr uint32_t kPulseMinUs = 1000;
static constexpr uint32_t kPulseMaxUs = 2000;
static constexpr uint8_t kArmedIdleThrottle = 1;
static constexpr uint8_t kControlAuthorityIdleThrottle = 3;
static constexpr float kOutputRiseRatePerSec = 140.0f;
static constexpr float kOutputFallRatePerSec = 220.0f;
// dont allow change
static constexpr int8_t kMotorOutputBias[] = {
    0,  // front left
    0,  // front right
    -3,  // rear left
    0,  // rear right
  };
}
}