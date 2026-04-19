#include "remote/control_sender.h"

#include <Arduino.h>
#include <Preferences.h>
#include <esp_now.h>

#include <cmath>
#include <cstring>

#include "common/app_timing.h"
#include "common/board_pins.h"
#include "common/espnow_network.h"
#include "common/math_utils.h"
#include "common/serial_print_utils.h"
#include "light_control_packet.h"

namespace {
unsigned long lastSendMs = 0;
unsigned long lastPrintMs = 0;
uint32_t packetSequence = 0;
bool sendOk = false;
Preferences preferences;

constexpr const char *kPreferencesNamespace = "remote_ctl";
constexpr const char *kPreferencesTrimKey = "motor_trim";

struct DebouncedButtonState {
  int pin;
  bool stablePressed;
  bool rawPressed;
  bool changedThisUpdate;
  unsigned long lastRawChangeMs;
};

struct AxisCenters {
  int throttle;
  int yaw;
  int pitch;
  int roll;
};

AxisCenters axisCenters = {
    app::remote::kAdcCenter,
    app::remote::kAdcCenter,
    app::remote::kAdcCenter,
    app::remote::kAdcCenter,
};

DebouncedButtonState armButton = {app::remote::kArmButtonPin, false, false, false, 0};
DebouncedButtonState trimButton = {app::remote::kTrimButtonPin, false, false, false, 0};

bool armed = false;
bool trimModeActive = false;
unsigned long trimPressStartedMs = 0;
unsigned long lastTrimAdjustMs = 0;
unsigned long trimResetWindowStartedMs = 0;
uint8_t trimShortPressCount = 0;
int8_t motorTrim[app::motor::kCount] = {0, 0, 0, 0};

int8_t clampTrim(int value) {
  return static_cast<int8_t>(app::clampValue(value,
                                             -static_cast<int>(app::remote::kTrimLimit),
                                             static_cast<int>(app::remote::kTrimLimit)));
}

void sanitizeMotorTrimValues() {
  for (int i = 0; i < app::motor::kCount; ++i) {
    motorTrim[i] = clampTrim(motorTrim[i]);
  }
}

bool loadStoredTrim() {
  size_t loadedBytes = preferences.getBytes(kPreferencesTrimKey, motorTrim, sizeof(motorTrim));
  if (loadedBytes != sizeof(motorTrim)) {
    for (int i = 0; i < app::motor::kCount; ++i) {
      motorTrim[i] = 0;
    }
    return false;
  }

  sanitizeMotorTrimValues();
  return true;
}

void saveStoredTrim() {
  sanitizeMotorTrimValues();
  preferences.putBytes(kPreferencesTrimKey, motorTrim, sizeof(motorTrim));
}

void printTrimValues(const int8_t *trimValues);

void clearTrimShortPressTracking() {
  trimResetWindowStartedMs = 0;
  trimShortPressCount = 0;
}

void resetStoredConfig() {
  for (int i = 0; i < app::motor::kCount; ++i) {
    motorTrim[i] = 0;
  }
  saveStoredTrim();
  trimModeActive = false;
  trimPressStartedMs = 0;
  lastTrimAdjustMs = 0;
  clearTrimShortPressTracking();

  Serial.print("trim config reset ");
  printTrimValues(motorTrim);
  Serial.println();
}

void registerTrimShortPress(unsigned long nowMs) {
  if (trimResetWindowStartedMs == 0 || nowMs - trimResetWindowStartedMs > app::remote::kConfigResetWindowMs) {
    trimResetWindowStartedMs = nowMs;
    trimShortPressCount = 1;
  } else {
    ++trimShortPressCount;
  }

  if (trimShortPressCount >= app::remote::kConfigResetPressCount) {
    resetStoredConfig();
  }
}

void printTrimValues(const int8_t *trimValues) {
  app::printNumericArray(Serial, trimValues, app::motor::kCount);
}

int readAverageAnalog(int pin, int samples) {
  long total = 0;
  for (int i = 0; i < samples; ++i) {
    total += analogRead(pin);
    delay(2);
  }
  return static_cast<int>(total / samples);
}

int8_t normalizeCenteredAxis(int rawValue, int centerValue, bool invert) {
  int delta = rawValue - centerValue;
  int maxMagnitude = delta >= 0 ? (app::remote::kAdcMax - centerValue) : (centerValue - app::remote::kAdcMin);
  if (maxMagnitude <= 0) {
    return 0;
  }

  int deadzone = maxMagnitude * app::remote::kAxisDeadzonePercent / 100;
  int magnitude = abs(delta);
  if (magnitude <= deadzone) {
    return 0;
  }

  int usableMagnitude = maxMagnitude - deadzone;
  if (usableMagnitude <= 0) {
    return 0;
  }

  int normalized = (magnitude - deadzone) * 100 / usableMagnitude;
  normalized = app::clampValue(normalized, 0, 100);
  int signedValue = delta >= 0 ? normalized : -normalized;
  if (invert) {
    signedValue = -signedValue;
  }
  return static_cast<int8_t>(signedValue);
}

uint8_t normalizeThrottleAxis(int rawValue, bool invert) {
  int adjusted = invert ? (app::remote::kAdcMax - rawValue) : rawValue;
  adjusted = app::clampValue(adjusted, app::remote::kAdcMin, app::remote::kAdcMax);

  int threshold = (app::remote::kAdcMax - app::remote::kAdcMin) * app::remote::kThrottleDeadzonePercent / 100;
  int calibratedCenter = app::clampValue(axisCenters.throttle, app::remote::kAdcMin + threshold, app::remote::kAdcMax);

  if (adjusted <= threshold) {
    return 0;
  }

  if (adjusted <= calibratedCenter) {
    int lowerSpan = calibratedCenter - threshold;
    if (lowerSpan <= 0) {
      return app::remote::kThrottleCenterValue;
    }

    int normalized = (adjusted - threshold) * app::remote::kThrottleCenterValue / lowerSpan;
    return static_cast<uint8_t>(app::clampValue(normalized, 0, static_cast<int>(app::remote::kThrottleCenterValue)));
  }

  int upperSpan = app::remote::kAdcMax - calibratedCenter;
  if (upperSpan <= 0) {
    return app::remote::kThrottleLimit;
  }

  int normalized = app::remote::kThrottleCenterValue +
      (adjusted - calibratedCenter) * (app::remote::kThrottleLimit - app::remote::kThrottleCenterValue) / upperSpan;
  return static_cast<uint8_t>(app::clampValue(normalized,
                                              static_cast<int>(app::remote::kThrottleCenterValue),
                                              static_cast<int>(app::remote::kThrottleLimit)));
}

bool readButtonPressed(int pin) {
  bool levelHigh = digitalRead(pin) == HIGH;
  return app::remote::kButtonsActiveLow ? !levelHigh : levelHigh;
}

void updateButton(DebouncedButtonState &button, unsigned long nowMs) {
  button.changedThisUpdate = false;
  bool pressed = readButtonPressed(button.pin);
  if (pressed != button.rawPressed) {
    button.rawPressed = pressed;
    button.lastRawChangeMs = nowMs;
  }

  if (button.stablePressed != button.rawPressed && nowMs - button.lastRawChangeMs >= app::remote::kButtonDebounceMs) {
    button.stablePressed = button.rawPressed;
    button.changedThisUpdate = true;
  }
}

void calibrateCenteredAxes() {
  axisCenters.throttle = readAverageAnalog(app::remote::kLeftStickYPin, app::remote::kCenteredSamples);
  axisCenters.yaw = readAverageAnalog(app::remote::kLeftStickXPin, app::remote::kCenteredSamples);
  axisCenters.roll = readAverageAnalog(app::remote::kRightStickXPin, app::remote::kCenteredSamples);
  axisCenters.pitch = readAverageAnalog(app::remote::kRightStickYPin, app::remote::kCenteredSamples);

  Serial.print("axis center throttle=");
  Serial.print(axisCenters.throttle);
  Serial.print(", yaw=");
  Serial.print(axisCenters.yaw);
  Serial.print(", pitch=");
  Serial.print(axisCenters.pitch);
  Serial.print(", roll=");
  Serial.println(axisCenters.roll);
}

void applyTrimStep(int pitchStep, int rollStep) {
  if (pitchStep != 0) {
    motorTrim[0] = clampTrim(motorTrim[0] - pitchStep);
    motorTrim[1] = clampTrim(motorTrim[1] - pitchStep);
    motorTrim[2] = clampTrim(motorTrim[2] + pitchStep);
    motorTrim[3] = clampTrim(motorTrim[3] + pitchStep);
  }

  if (rollStep != 0) {
    motorTrim[0] = clampTrim(motorTrim[0] + rollStep);
    motorTrim[1] = clampTrim(motorTrim[1] - rollStep);
    motorTrim[2] = clampTrim(motorTrim[2] + rollStep);
    motorTrim[3] = clampTrim(motorTrim[3] - rollStep);
  }

  saveStoredTrim();
}

void updateArmState() {
  if (armButton.changedThisUpdate && armButton.stablePressed) {
    armed = !armed;
    if (!armed) {
      trimModeActive = false;
    }
    Serial.print("arm state -> ");
    Serial.println(armed ? "ARMED" : "DISARMED");
  }
}

void updateTrimState(unsigned long nowMs, int8_t trimPitchInput, int8_t trimRollInput) {
  if (trimButton.changedThisUpdate) {
    if (trimButton.stablePressed) {
      trimPressStartedMs = nowMs;
    } else {
      unsigned long pressDurationMs = trimPressStartedMs == 0 ? 0 : (nowMs - trimPressStartedMs);
      bool wasTrimModeActive = trimModeActive;
      trimModeActive = false;
      trimPressStartedMs = 0;

      if (!wasTrimModeActive && pressDurationMs > 0 && pressDurationMs < app::remote::kTrimActivationMs) {
        registerTrimShortPress(nowMs);
      } else if (wasTrimModeActive) {
        clearTrimShortPressTracking();
      }
    }
  }

  if (trimButton.stablePressed && !trimModeActive && trimPressStartedMs != 0 &&
      nowMs - trimPressStartedMs >= app::remote::kTrimActivationMs) {
    trimModeActive = true;
    lastTrimAdjustMs = 0;
    clearTrimShortPressTracking();
    Serial.println("trim mode active");
  }

  if (!trimModeActive) {
    return;
  }

  if (nowMs - lastTrimAdjustMs < app::remote::kTrimRepeatMs) {
    return;
  }

  int pitchStep = 0;
  int rollStep = 0;
  if (trimPitchInput >= app::remote::kTrimInputThresholdPercent) {
    pitchStep = app::remote::kTrimStep;
  } else if (trimPitchInput <= -app::remote::kTrimInputThresholdPercent) {
    pitchStep = -app::remote::kTrimStep;
  }

  if (trimRollInput >= app::remote::kTrimInputThresholdPercent) {
    rollStep = app::remote::kTrimStep;
  } else if (trimRollInput <= -app::remote::kTrimInputThresholdPercent) {
    rollStep = -app::remote::kTrimStep;
  }

  if (pitchStep == 0 && rollStep == 0) {
    return;
  }

  applyTrimStep(pitchStep, rollStep);
  lastTrimAdjustMs = nowMs;

  Serial.print("trim updated ");
  printTrimValues(motorTrim);
  Serial.println();
}

void onDataSent(const uint8_t *macAddr, esp_now_send_status_t status) {
  (void)macAddr;
  sendOk = (status == ESP_NOW_SEND_SUCCESS);
}

LightControlPacket buildPacket(unsigned long nowMs) {
  updateButton(armButton, nowMs);
  updateButton(trimButton, nowMs);
  updateArmState();

  uint8_t throttle = normalizeThrottleAxis(analogRead(app::remote::kLeftStickYPin), app::remote::kInvertThrottle);
  int8_t yaw = normalizeCenteredAxis(analogRead(app::remote::kLeftStickXPin), axisCenters.yaw, app::remote::kInvertYaw);
  int8_t pitchInput = normalizeCenteredAxis(analogRead(app::remote::kRightStickYPin), axisCenters.pitch, app::remote::kInvertPitch);
  int8_t rollInput = normalizeCenteredAxis(analogRead(app::remote::kRightStickXPin), axisCenters.roll, app::remote::kInvertRoll);

  updateTrimState(nowMs, pitchInput, rollInput);

  LightControlPacket packet = {};

  packet.sequence = ++packetSequence;
  packet.uptimeMs = nowMs;
  packet.armed = armed ? 1 : 0;
  packet.trimModeActive = trimModeActive ? 1 : 0;
  packet.throttle = armed ? throttle : 0;
  packet.yaw = armed ? yaw : 0;
  packet.pitch = (armed && !trimModeActive) ? pitchInput : 0;
  packet.roll = (armed && !trimModeActive) ? rollInput : 0;

  for (int i = 0; i < app::motor::kCount; ++i) {
    packet.motorTrim[i] = motorTrim[i];
  }

  return packet;
}

void logPacket(const LightControlPacket &packet, esp_err_t result, unsigned long nowMs) {
  if (nowMs - lastPrintMs < app::kRemotePrintIntervalMs) {
    return;
  }

  lastPrintMs = nowMs;
  Serial.print("send seq=");
  Serial.print(packet.sequence);
  Serial.print(", result=");
  Serial.print(result == ESP_OK ? "queued" : "error");
  Serial.print(", ack=");
  Serial.print(sendOk ? "ok" : "pending/fail");
  Serial.print(", armed=");
  Serial.print(packet.armed);
  Serial.print(", trimMode=");
  Serial.print(packet.trimModeActive);
  Serial.print(", throttle=");
  Serial.print(packet.throttle);
  Serial.print(", yaw=");
  Serial.print(packet.yaw);
  Serial.print(", pitch=");
  Serial.print(packet.pitch);
  Serial.print(", roll=");
  Serial.print(packet.roll);
  Serial.print(", trim=");
  printTrimValues(packet.motorTrim);
  Serial.println();
}
}

bool setupControlSender() {
  analogReadResolution(12);

  pinMode(app::remote::kArmButtonPin, INPUT_PULLUP);
  pinMode(app::remote::kTrimButtonPin, INPUT_PULLUP);
  pinMode(app::remote::kLeftStickXPin, INPUT);
  pinMode(app::remote::kLeftStickYPin, INPUT);
  pinMode(app::remote::kRightStickXPin, INPUT);
  pinMode(app::remote::kRightStickYPin, INPUT);

  preferences.begin(kPreferencesNamespace, false);
  bool restoredTrim = loadStoredTrim();

  Serial.print("stored trim ");
  Serial.println(restoredTrim ? "loaded" : "initialized");
  Serial.print("trim=");
  printTrimValues(motorTrim);
  Serial.println();

  calibrateCenteredAxes();

  if (esp_now_init() != ESP_OK) {
    return false;
  }

  esp_now_register_send_cb(onDataSent);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, app::kBroadcastAddress, sizeof(app::kBroadcastAddress));
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  return esp_now_add_peer(&peerInfo) == ESP_OK;
}

void loopControlSender() {
  unsigned long nowMs = millis();
  if (nowMs - lastSendMs < app::kSendIntervalMs) {
    return;
  }

  lastSendMs = nowMs;

  LightControlPacket packet = buildPacket(nowMs);
  esp_err_t result = esp_now_send(app::kBroadcastAddress, reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));

  digitalWrite(app::kLedPin, packet.armed ? HIGH : LOW);
  logPacket(packet, result, nowMs);
}