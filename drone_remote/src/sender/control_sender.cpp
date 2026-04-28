#include "sender/control_sender.h"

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
unsigned long lastReceiverHelloMs = 0;
uint32_t packetSequence = 0;
bool sendOk = false;
bool hasBoundReceiver = false;
uint8_t consecutiveSendErrors = 0;
Preferences preferences;
uint8_t receiverMac[6] = {0, 0, 0, 0, 0, 0};

constexpr unsigned long kStatusLedBlinkIntervalMs = 250;

constexpr const char *kPreferencesNamespace = "sender_ctl";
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

struct SmoothedAxisState {
  bool initialized;
  int8_t debouncedValue;
  float filteredValue;
  unsigned long lastUpdateMs;
};

AxisCenters axisCenters = {
    app::sender::kAdcCenter,
    app::sender::kAdcCenter,
    app::sender::kAdcCenter,
    app::sender::kAdcCenter,
};

DebouncedButtonState armButton = {app::sender::kArmButtonPin, false, false, false, 0};
DebouncedButtonState trimButton = {app::sender::kTrimButtonPin, false, false, false, 0};
SmoothedAxisState pitchAxisState = {false, 0, 0.0f, 0};
SmoothedAxisState rollAxisState = {false, 0, 0.0f, 0};

bool armed = false;
bool trimModeActive = false;
bool escCalibrationActive = false;
unsigned long trimPressStartedMs = 0;
unsigned long lastTrimAdjustMs = 0;
unsigned long trimResetWindowStartedMs = 0;
uint8_t trimShortPressCount = 0;
int8_t motorTrim[app::motor::kCount] = {0, 0, 0, 0};

int8_t clampTrim(int value) {
  return static_cast<int8_t>(app::clampValue(value,
                                             -static_cast<int>(app::sender::kTrimLimit),
                                             static_cast<int>(app::sender::kTrimLimit)));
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

void updateStatusLed(bool communicationActive, bool outputArmed, unsigned long nowMs) {
  if (outputArmed) {
    digitalWrite(app::kLedPin, HIGH);
    return;
  }

  if (!communicationActive) {
    digitalWrite(app::kLedPin, LOW);
    return;
  }

  bool ledOn = ((nowMs / kStatusLedBlinkIntervalMs) % 2) == 0;
  digitalWrite(app::kLedPin, ledOn ? HIGH : LOW);
}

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

void setEscCalibrationActive(bool active) {
  if (escCalibrationActive == active) {
    return;
  }

  escCalibrationActive = active;
  trimModeActive = false;
  trimPressStartedMs = 0;
  lastTrimAdjustMs = 0;
  armed = false;

  Serial.print("ESC calibration mode -> ");
  Serial.println(escCalibrationActive ? "ACTIVE" : "OFF");
}

void registerTrimShortPress(unsigned long nowMs) {
  if (trimResetWindowStartedMs == 0 || nowMs - trimResetWindowStartedMs > app::sender::kConfigResetWindowMs) {
    trimResetWindowStartedMs = nowMs;
    trimShortPressCount = 1;
  } else {
    ++trimShortPressCount;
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

float computeFilterAlpha(float dtSec, float timeConstantSec) {
  if (dtSec <= 0.0f || timeConstantSec <= 0.0f) {
    return 1.0f;
  }

  return app::clampValue(dtSec / (timeConstantSec + dtSec), 0.0f, 1.0f);
}

float applyExpoCurve(float normalizedInput, float expo) {
  float clampedExpo = app::clampValue(expo, 0.0f, 1.0f);
  return normalizedInput * (1.0f - clampedExpo) +
      normalizedInput * normalizedInput * normalizedInput * clampedExpo;
}

int8_t debounceTiltInput(int8_t rawValue, SmoothedAxisState &state) {
  if (!state.initialized) {
    state.debouncedValue = rawValue;
    return state.debouncedValue;
  }

  int delta = static_cast<int>(rawValue) - static_cast<int>(state.debouncedValue);
  if (abs(delta) >= app::sender::kTiltDebounceThresholdPercent || rawValue == 0) {
    state.debouncedValue = rawValue;
  }

  return state.debouncedValue;
}

int8_t smoothTiltInput(int8_t rawValue, SmoothedAxisState &state, unsigned long nowMs) {
  int8_t debouncedValue = debounceTiltInput(rawValue, state);
  float normalizedInput = static_cast<float>(debouncedValue) / 100.0f;
  float curvedTarget = applyExpoCurve(normalizedInput, app::sender::kTiltCurveExpo) * 100.0f;

  if (!state.initialized) {
    state.initialized = true;
    state.filteredValue = curvedTarget;
    state.lastUpdateMs = nowMs;
    return static_cast<int8_t>(app::clampValue(static_cast<int>(lroundf(state.filteredValue)), -100, 100));
  }

  float dtSec = nowMs > state.lastUpdateMs ? static_cast<float>(nowMs - state.lastUpdateMs) / 1000.0f : 0.0f;
  float alpha = computeFilterAlpha(dtSec, app::sender::kTiltSmoothingTimeConstantSec);
  state.filteredValue += (curvedTarget - state.filteredValue) * alpha;
  state.lastUpdateMs = nowMs;
  return static_cast<int8_t>(app::clampValue(static_cast<int>(lroundf(state.filteredValue)), -100, 100));
}

int8_t normalizeCenteredAxis(int rawValue, int centerValue, bool invert) {
  int delta = rawValue - centerValue;
  int maxMagnitude = delta >= 0 ? (app::sender::kAdcMax - centerValue) : (centerValue - app::sender::kAdcMin);
  if (maxMagnitude <= 0) {
    return 0;
  }

  int deadzone = maxMagnitude * app::sender::kAxisDeadzonePercent / 100;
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
  int adjusted = invert ? (app::sender::kAdcMax - rawValue) : rawValue;
  adjusted = app::clampValue(adjusted, app::sender::kAdcMin, app::sender::kAdcMax);

  int threshold = (app::sender::kAdcMax - app::sender::kAdcMin) * app::sender::kThrottleDeadzonePercent / 100;
  int calibratedCenter = app::clampValue(axisCenters.throttle, app::sender::kAdcMin + threshold, app::sender::kAdcMax);

  if (adjusted <= threshold) {
    return 0;
  }

  if (adjusted <= calibratedCenter) {
    int lowerSpan = calibratedCenter - threshold;
    if (lowerSpan <= 0) {
      return app::sender::kThrottleCenterValue;
    }

    int normalized = (adjusted - threshold) * app::sender::kThrottleCenterValue / lowerSpan;
    return static_cast<uint8_t>(app::clampValue(normalized, 0, static_cast<int>(app::sender::kThrottleCenterValue)));
  }

  int upperSpan = app::sender::kAdcMax - calibratedCenter;
  if (upperSpan <= 0) {
    return app::sender::kThrottleLimit;
  }

  int normalized = app::sender::kThrottleCenterValue +
      (adjusted - calibratedCenter) * (app::sender::kThrottleLimit - app::sender::kThrottleCenterValue) / upperSpan;
  return static_cast<uint8_t>(app::clampValue(normalized,
                                              static_cast<int>(app::sender::kThrottleCenterValue),
                                              static_cast<int>(app::sender::kThrottleLimit)));
}

uint8_t expandThrottleForEscCalibration(uint8_t throttle) {
  if (app::sender::kThrottleLimit == 0) {
    return 0;
  }

  float calibrationThrottle = static_cast<float>(throttle) * 100.0f /
      static_cast<float>(app::sender::kThrottleLimit);
  return static_cast<uint8_t>(app::clampValue(static_cast<int>(lroundf(calibrationThrottle)), 0, 100));
}

bool readButtonPressed(int pin) {
  bool levelHigh = digitalRead(pin) == HIGH;
  return app::sender::kButtonsActiveLow ? !levelHigh : levelHigh;
}

void updateButton(DebouncedButtonState &button, unsigned long nowMs) {
  button.changedThisUpdate = false;
  bool pressed = readButtonPressed(button.pin);
  if (pressed != button.rawPressed) {
    button.rawPressed = pressed;
    button.lastRawChangeMs = nowMs;
  }

  if (button.stablePressed != button.rawPressed && nowMs - button.lastRawChangeMs >= app::sender::kButtonDebounceMs) {
    button.stablePressed = button.rawPressed;
    button.changedThisUpdate = true;
  }
}

void calibrateCenteredAxes() {
  axisCenters.throttle = readAverageAnalog(app::sender::kLeftStickYPin, app::sender::kCenteredSamples);
  axisCenters.yaw = readAverageAnalog(app::sender::kLeftStickXPin, app::sender::kCenteredSamples);
  axisCenters.roll = readAverageAnalog(app::sender::kRightStickXPin, app::sender::kCenteredSamples);
  axisCenters.pitch = readAverageAnalog(app::sender::kRightStickYPin, app::sender::kCenteredSamples);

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
    if (!armed && escCalibrationActive) {
      setEscCalibrationActive(false);
    }

    armed = !armed;
    if (!armed) {
      trimModeActive = false;
    }
    Serial.print("arm state -> ");
    Serial.println(armed ? "ARMED" : "DISARMED");
  }
}

void updateTrimState(unsigned long nowMs, int8_t trimPitchInput, int8_t trimRollInput) {
  if (!trimButton.stablePressed && trimResetWindowStartedMs != 0 &&
      nowMs - trimResetWindowStartedMs > app::sender::kConfigResetWindowMs) {
    if (trimShortPressCount == app::sender::kConfigResetPressCount) {
      resetStoredConfig();
    }
    clearTrimShortPressTracking();
  }

  if (trimButton.changedThisUpdate) {
    if (trimButton.stablePressed) {
      trimPressStartedMs = nowMs;
    } else {
      unsigned long pressDurationMs = trimPressStartedMs == 0 ? 0 : (nowMs - trimPressStartedMs);
      bool wasTrimModeActive = trimModeActive;
      trimModeActive = false;
      trimPressStartedMs = 0;

      if (!wasTrimModeActive && pressDurationMs > 0 && pressDurationMs < app::sender::kTrimActivationMs) {
        registerTrimShortPress(nowMs);
        if (trimShortPressCount == app::sender::kEscCalibrationPressCount) {
          setEscCalibrationActive(!escCalibrationActive);
          clearTrimShortPressTracking();
        }
      } else if (wasTrimModeActive) {
        clearTrimShortPressTracking();
      }
    }
  }

  if (escCalibrationActive) {
    return;
  }

  if (trimButton.stablePressed && !trimModeActive && trimPressStartedMs != 0 &&
      nowMs - trimPressStartedMs >= app::sender::kTrimActivationMs) {
    trimModeActive = true;
    lastTrimAdjustMs = 0;
    clearTrimShortPressTracking();
    Serial.println("trim mode active");
  }

  if (!trimModeActive) {
    return;
  }

  if (nowMs - lastTrimAdjustMs < app::sender::kTrimRepeatMs) {
    return;
  }

  int pitchStep = 0;
  int rollStep = 0;
  if (trimPitchInput >= app::sender::kTrimInputThresholdPercent) {
    pitchStep = app::sender::kTrimStep;
  } else if (trimPitchInput <= -app::sender::kTrimInputThresholdPercent) {
    pitchStep = -app::sender::kTrimStep;
  }

  if (trimRollInput >= app::sender::kTrimInputThresholdPercent) {
    rollStep = app::sender::kTrimStep;
  } else if (trimRollInput <= -app::sender::kTrimInputThresholdPercent) {
    rollStep = -app::sender::kTrimStep;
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

bool isSameMac(const uint8_t *left, const uint8_t *right) {
  return memcmp(left, right, 6) == 0;
}

bool ensurePeer(const uint8_t *mac) {
  if (esp_now_is_peer_exist(mac)) {
    return true;
  }

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, mac, 6);
  peerInfo.channel = app::kEspNowChannel;
  peerInfo.encrypt = false;
  return esp_now_add_peer(&peerInfo) == ESP_OK;
}

void bindReceiverMac(const uint8_t *mac) {
  if (!ensurePeer(mac)) {
    return;
  }

  memcpy(receiverMac, mac, 6);
  hasBoundReceiver = true;
  lastReceiverHelloMs = millis();
  consecutiveSendErrors = 0;
}

void onDataRecv(const uint8_t *macAddr, const uint8_t *incomingData, int len) {
  if (macAddr == nullptr || incomingData == nullptr || len != static_cast<int>(sizeof(app::ReceiverHelloPacket))) {
    return;
  }

  app::ReceiverHelloPacket packet = {};
  memcpy(&packet, incomingData, sizeof(packet));
  if (packet.type != static_cast<uint8_t>(app::LinkPeerPacketType::ReceiverHello)) {
    return;
  }

  if (!hasBoundReceiver || !isSameMac(receiverMac, packet.receiverMac)) {
    bindReceiverMac(packet.receiverMac);
  } else {
    lastReceiverHelloMs = millis();
  }
}

LightControlPacket buildPacket(unsigned long nowMs) {
  updateButton(armButton, nowMs);
  updateButton(trimButton, nowMs);
  updateArmState();

  uint8_t throttle = normalizeThrottleAxis(analogRead(app::sender::kLeftStickYPin), app::sender::kInvertThrottle);
  uint8_t escCalibrationThrottle = expandThrottleForEscCalibration(throttle);
  int8_t yaw = normalizeCenteredAxis(analogRead(app::sender::kLeftStickXPin), axisCenters.yaw, app::sender::kInvertYaw);
  int8_t pitchInput = normalizeCenteredAxis(analogRead(app::sender::kRightStickYPin), axisCenters.pitch, app::sender::kInvertPitch);
  int8_t rollInput = normalizeCenteredAxis(analogRead(app::sender::kRightStickXPin), axisCenters.roll, app::sender::kInvertRoll);
  int8_t filteredPitchInput = smoothTiltInput(pitchInput, pitchAxisState, nowMs);
  int8_t filteredRollInput = smoothTiltInput(rollInput, rollAxisState, nowMs);

  updateTrimState(nowMs, pitchInput, rollInput);

  LightControlPacket packet = {};

  packet.sequence = ++packetSequence;
  packet.uptimeMs = nowMs;
  packet.armed = armed ? 1 : 0;
  packet.trimModeActive = trimModeActive ? 1 : 0;
  packet.escCalibrationActive = escCalibrationActive ? 1 : 0;
  packet.throttle = escCalibrationActive ? escCalibrationThrottle : (armed ? throttle : 0);
  packet.yaw = armed ? yaw : 0;
  packet.pitch = (armed && !trimModeActive) ? filteredPitchInput : 0;
  packet.roll = (armed && !trimModeActive) ? filteredRollInput : 0;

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
  Serial.print(", link=");
  Serial.print(hasBoundReceiver ? "unicast" : "broadcast");
  Serial.print(", armed=");
  Serial.print(packet.armed);
  Serial.print(", trimMode=");
  Serial.print(packet.trimModeActive);
  Serial.print(", escCal=");
  Serial.print(packet.escCalibrationActive);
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

  pinMode(app::sender::kArmButtonPin, INPUT_PULLUP);
  pinMode(app::sender::kTrimButtonPin, INPUT_PULLUP);
  pinMode(app::sender::kLeftStickXPin, INPUT);
  pinMode(app::sender::kLeftStickYPin, INPUT);
  pinMode(app::sender::kRightStickXPin, INPUT);
  pinMode(app::sender::kRightStickYPin, INPUT);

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
  esp_now_register_recv_cb(onDataRecv);

  return ensurePeer(app::kBroadcastAddress);
}

void loopControlSender() {
  unsigned long nowMs = millis();
  unsigned long elapsedMs = nowMs - lastSendMs;
  if (elapsedMs < app::kSendIntervalMs) {
    return;
  }

  if (lastSendMs == 0 || elapsedMs > app::kSendIntervalMs * 3) {
    lastSendMs = nowMs;
  } else {
    lastSendMs += app::kSendIntervalMs;
  }

  if (hasBoundReceiver && nowMs - lastReceiverHelloMs > app::kReceiverHelloTimeoutMs) {
    hasBoundReceiver = false;
  }

  LightControlPacket packet = buildPacket(nowMs);
  const uint8_t *targetMac = hasBoundReceiver ? receiverMac : app::kBroadcastAddress;
  esp_err_t result = esp_now_send(targetMac, reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
  if (result != ESP_OK) {
    ++consecutiveSendErrors;
  } else {
    consecutiveSendErrors = 0;
  }

  if (hasBoundReceiver && result == ESP_OK) {
    esp_now_send(targetMac, reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
  }

  if (hasBoundReceiver && consecutiveSendErrors >= 3) {
    hasBoundReceiver = false;
    consecutiveSendErrors = 0;
  }

  updateStatusLed(hasBoundReceiver, packet.armed != 0, nowMs);
  logPacket(packet, result, nowMs);
}