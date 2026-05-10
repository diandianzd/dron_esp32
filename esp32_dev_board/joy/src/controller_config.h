#pragma once

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

namespace joy {

constexpr uint8_t kPinLcdDc = 9;
constexpr uint8_t kPinLcdCs = 10;
constexpr uint8_t kPinLcdMosi = 11;
constexpr uint8_t kPinLcdSck = 12;
constexpr uint8_t kPinLcdMiso = 7;
constexpr uint8_t kPinLcdRst = 18;
constexpr uint8_t kPinLcdBacklight = 21;
constexpr uint8_t kPinSdCs = 8;
constexpr bool kBacklightActiveHigh = true;
constexpr uint32_t kLcdSpiFreqHz = 10000000;
constexpr uint16_t kSmokeTestDelayMs = 320;
constexpr uint16_t kRotationTestDelayMs = 420;
constexpr uint8_t kDefaultRotation = 3;
constexpr uint32_t kUiRefreshMs = 60;
constexpr uint32_t kInputScanMs = 12;
constexpr uint32_t kSerialSummaryMs = 600;
constexpr int kJoystickLogThreshold = 24;
constexpr int kDashboardAxisRedrawThreshold = 8;
constexpr uint32_t kDirectButtonDebounceMs = 24;
constexpr uint32_t kSnakeStepMs = 180;
constexpr uint32_t kMarioStepMs = 70;
constexpr int kStickDirectionThresholdPercent = 45;

constexpr uint8_t kPinLeftStickX = 2;
constexpr uint8_t kPinLeftStickY = 1;
constexpr uint8_t kPinRightStickX = 5;
constexpr uint8_t kPinRightStickY = 4;

constexpr uint8_t kPin165Pl = 13;
constexpr uint8_t kPin165Cp = 14;
constexpr uint8_t kPin165Q7 = 15;

constexpr uint8_t kPinL1 = 16;
constexpr uint8_t kPinR1 = 17;
constexpr uint8_t kPinL2 = 35;
constexpr uint8_t kPinR2 = 0;

constexpr uint16_t kBarWidth = 136;
constexpr uint16_t kBarHeight = 12;
constexpr uint16_t kButtonBoxWidth = 56;
constexpr uint16_t kButtonBoxHeight = 18;
constexpr int kSnakeCols = 20;
constexpr int kSnakeRows = 15;
constexpr int kSnakeCellSize = 16;

constexpr size_t kJoystickCount = 4;
constexpr size_t kShiftButtonCount = 8;
constexpr size_t kDirectButtonCount = 4;

}  // namespace joy
