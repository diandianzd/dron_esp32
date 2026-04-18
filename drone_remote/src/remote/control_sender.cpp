#include "remote/control_sender.h"

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_now.h>

#include <cmath>
#include <cstring>

#include "common/app_timing.h"
#include "common/board_pins.h"
#include "common/device_role.h"
#include "common/espnow_network.h"
#include "light_control_packet.h"

namespace {
unsigned long lastSendMs = 0;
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
    app::kRemoteAdcCenter,
    app::kRemoteAdcCenter,
    app::kRemoteAdcCenter,
    app::kRemoteAdcCenter,
};

DebouncedButtonState armButton = {app::kRemoteArmButtonPin, false, false, false, 0};
DebouncedButtonState trimButton = {app::kRemoteTrimButtonPin, false, false, false, 0};

bool armed = false;
bool trimModeActive = false;
unsigned long trimPressStartedMs = 0;
unsigned long lastTrimAdjustMs = 0;
int8_t motorTrim[app::kEscCount] = {0, 0, 0, 0};

int clampInt(int value, int minValue, int maxValue) {
  if (value < minValue) {
    return minValue;
  }
  if (value > maxValue) {
    return maxValue;
  }
  return value;
}

int8_t clampTrim(int value) {
  return static_cast<int8_t>(clampInt(value, -app::kRemoteTrimLimit, app::kRemoteTrimLimit));
}

void sanitizeMotorTrimValues() {
  for (int i = 0; i < app::kEscCount; ++i) {
    motorTrim[i] = clampTrim(motorTrim[i]);
  }
}

bool loadStoredTrim() {
  size_t loadedBytes = preferences.getBytes(kPreferencesTrimKey, motorTrim, sizeof(motorTrim));
  if (loadedBytes != sizeof(motorTrim)) {
    for (int i = 0; i < app::kEscCount; ++i) {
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
  int maxMagnitude = delta >= 0 ? (app::kRemoteAdcMax - centerValue) : (centerValue - app::kRemoteAdcMin);
  if (maxMagnitude <= 0) {
    return 0;
  }

  int deadzone = maxMagnitude * app::kRemoteAxisDeadzonePercent / 100;
  int magnitude = abs(delta);
  if (magnitude <= deadzone) {
    return 0;
  }

  int usableMagnitude = maxMagnitude - deadzone;
  if (usableMagnitude <= 0) {
    return 0;
  }

  int normalized = (magnitude - deadzone) * 100 / usableMagnitude;
  normalized = clampInt(normalized, 0, 100);
  int signedValue = delta >= 0 ? normalized : -normalized;
  if (invert) {
    signedValue = -signedValue;
  }
  return static_cast<int8_t>(signedValue);
}

uint8_t normalizeThrottleAxis(int rawValue, bool invert) {
  int adjusted = invert ? (app::kRemoteAdcMax - rawValue) : rawValue;
  adjusted = clampInt(adjusted, app::kRemoteAdcMin, app::kRemoteAdcMax);

  int threshold = (app::kRemoteAdcMax - app::kRemoteAdcMin) * app::kRemoteThrottleDeadzonePercent / 100;
  int calibratedCenter = clampInt(axisCenters.throttle, app::kRemoteAdcMin + threshold, app::kRemoteAdcMax);

  if (adjusted <= threshold) {
    return 0;
  }

  if (adjusted <= calibratedCenter) {
    int lowerSpan = calibratedCenter - threshold;
    if (lowerSpan <= 0) {
      return app::kRemoteThrottleCenterValue;
    }

    int normalized = (adjusted - threshold) * app::kRemoteThrottleCenterValue / lowerSpan;
    return static_cast<uint8_t>(clampInt(normalized, 0, app::kRemoteThrottleCenterValue));
  }

  int upperSpan = app::kRemoteAdcMax - calibratedCenter;
  if (upperSpan <= 0) {
    return app::kRemoteThrottleLimit;
  }

  int normalized = app::kRemoteThrottleCenterValue +
      (adjusted - calibratedCenter) * (app::kRemoteThrottleLimit - app::kRemoteThrottleCenterValue) / upperSpan;
  return static_cast<uint8_t>(clampInt(normalized, app::kRemoteThrottleCenterValue, app::kRemoteThrottleLimit));
}

bool readButtonPressed(int pin) {
  bool levelHigh = digitalRead(pin) == HIGH;
  return app::kRemoteButtonsActiveLow ? !levelHigh : levelHigh;
}

void updateButton(DebouncedButtonState &button, unsigned long nowMs) {
  button.changedThisUpdate = false;
  bool pressed = readButtonPressed(button.pin);
  if (pressed != button.rawPressed) {
    button.rawPressed = pressed;
    button.lastRawChangeMs = nowMs;
  }

  if (button.stablePressed != button.rawPressed && nowMs - button.lastRawChangeMs >= app::kRemoteButtonDebounceMs) {
    button.stablePressed = button.rawPressed;
    button.changedThisUpdate = true;
  }
}

void calibrateCenteredAxes() {
  axisCenters.throttle = readAverageAnalog(app::kRemoteLeftStickYPin, app::kRemoteCenteredSamples);
  axisCenters.yaw = readAverageAnalog(app::kRemoteLeftStickXPin, app::kRemoteCenteredSamples);
  axisCenters.roll = readAverageAnalog(app::kRemoteRightStickXPin, app::kRemoteCenteredSamples);
  axisCenters.pitch = readAverageAnalog(app::kRemoteRightStickYPin, app::kRemoteCenteredSamples);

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
      trimModeActive = false;
      trimPressStartedMs = 0;
    }
  }

  if (trimButton.stablePressed && !trimModeActive && trimPressStartedMs != 0 &&
      nowMs - trimPressStartedMs >= app::kRemoteTrimActivationMs) {
    trimModeActive = true;
    lastTrimAdjustMs = 0;
    Serial.println("trim mode active");
  }

  if (!trimModeActive) {
    return;
  }

  if (nowMs - lastTrimAdjustMs < app::kRemoteTrimRepeatMs) {
    return;
  }

  int pitchStep = 0;
  int rollStep = 0;
  if (trimPitchInput >= app::kRemoteTrimInputThresholdPercent) {
    pitchStep = app::kRemoteTrimStep;
  } else if (trimPitchInput <= -app::kRemoteTrimInputThresholdPercent) {
    pitchStep = -app::kRemoteTrimStep;
  }

  if (trimRollInput >= app::kRemoteTrimInputThresholdPercent) {
    rollStep = app::kRemoteTrimStep;
  } else if (trimRollInput <= -app::kRemoteTrimInputThresholdPercent) {
    rollStep = -app::kRemoteTrimStep;
  }

  if (pitchStep == 0 && rollStep == 0) {
    return;
  }

  applyTrimStep(pitchStep, rollStep);
  lastTrimAdjustMs = nowMs;

  Serial.print("trim updated m1=");
  Serial.print(motorTrim[0]);
  Serial.print(", m2=");
  Serial.print(motorTrim[1]);
  Serial.print(", m3=");
  Serial.print(motorTrim[2]);
  Serial.print(", m4=");
  Serial.println(motorTrim[3]);
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
void onDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  (void)info;
#else
void onDataSent(const uint8_t *macAddr, esp_now_send_status_t status) {
  (void)macAddr;
#endif
  sendOk = (status == ESP_NOW_SEND_SUCCESS);
}

LightControlPacket buildPacket(unsigned long nowMs) {
  updateButton(armButton, nowMs);
  updateButton(trimButton, nowMs);
  updateArmState();

  uint8_t throttle = normalizeThrottleAxis(analogRead(app::kRemoteLeftStickYPin), app::kRemoteInvertThrottle);
  int8_t yaw = normalizeCenteredAxis(analogRead(app::kRemoteLeftStickXPin), axisCenters.yaw, app::kRemoteInvertYaw);
  int8_t pitchInput = normalizeCenteredAxis(analogRead(app::kRemoteRightStickYPin), axisCenters.pitch, app::kRemoteInvertPitch);
  int8_t rollInput = normalizeCenteredAxis(analogRead(app::kRemoteRightStickXPin), axisCenters.roll, app::kRemoteInvertRoll);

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

  for (int i = 0; i < app::kEscCount; ++i) {
    packet.motorTrim[i] = motorTrim[i];
  }

  return packet;
}
}

bool setupControlSender() {
  analogReadResolution(12);

  pinMode(app::kRemoteArmButtonPin, INPUT_PULLUP);
  pinMode(app::kRemoteTrimButtonPin, INPUT_PULLUP);
  pinMode(app::kRemoteLeftStickXPin, INPUT);
  pinMode(app::kRemoteLeftStickYPin, INPUT);
  pinMode(app::kRemoteRightStickXPin, INPUT);
  pinMode(app::kRemoteRightStickYPin, INPUT);

  preferences.begin(kPreferencesNamespace, false);
  bool restoredTrim = loadStoredTrim();

  Serial.print("stored trim ");
  Serial.println(restoredTrim ? "loaded" : "initialized");
  Serial.print("trim=[");
  Serial.print(motorTrim[0]);
  Serial.print(",");
  Serial.print(motorTrim[1]);
  Serial.print(",");
  Serial.print(motorTrim[2]);
  Serial.print(",");
  Serial.print(motorTrim[3]);
  Serial.println("]");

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
  Serial.print(", trim=[");
  Serial.print(packet.motorTrim[0]);
  Serial.print(",");
  Serial.print(packet.motorTrim[1]);
  Serial.print(",");
  Serial.print(packet.motorTrim[2]);
  Serial.print(",");
  Serial.print(packet.motorTrim[3]);
  Serial.println("]");
}