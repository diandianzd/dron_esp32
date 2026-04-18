#include "receiver/control_receiver.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>

#include <cstring>

#include "common/app_timing.h"
#include "common/board_pins.h"
#include "light_control_packet.h"

namespace {
LightControlPacket lastPacket = {};
volatile bool packetReceived = false;
unsigned long lastPacketMs = 0;
bool linkLostPrinted = false;

// Convert throttle percentage (0-100) to LEDC duty for ESC pulse width
uint32_t throttleToDuty(uint8_t throttle) {
  uint32_t pulseUs = app::kEscPulseMinUs +
      static_cast<uint32_t>(throttle) * (app::kEscPulseMaxUs - app::kEscPulseMinUs) / 100;
  // duty = pulseUs / periodUs * maxDuty
  uint32_t maxDuty = (1 << app::kEscResolution) - 1;
  uint32_t periodUs = 1000000 / app::kEscFreqHz;  // 20000μs at 50Hz
  return pulseUs * maxDuty / periodUs;
}

int clampPercent(int value) {
  if (value < 0) {
    return 0;
  }
  if (value > 100) {
    return 100;
  }
  return value;
}

int axisToThrottleDelta(int8_t input, int8_t limit) {
  return static_cast<int>(input) * limit / 100;
}

void setMotor(int index, uint8_t throttle) {
  uint32_t duty = throttleToDuty(throttle);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(app::kEscPins[index], duty);
#else
  ledcWrite(index, duty);
#endif
  }

void setAllMotors(uint8_t throttle) {
  for (int i = 0; i < app::kEscCount; i++) {
    setMotor(i, throttle);
  }
}

void setMotorThrottles(const uint8_t *throttles) {
  for (int i = 0; i < app::kEscCount; i++) {
    setMotor(i, throttles[i]);
  }
}

void mixPacketToMotors(const LightControlPacket &packet, uint8_t *output) {
  if (!packet.armed) {
    for (int i = 0; i < app::kEscCount; ++i) {
      output[i] = 0;
    }
    return;
  }

  int throttle = packet.throttle;
  int pitch = axisToThrottleDelta(packet.pitch, app::kPitchMixLimit);
  int roll = axisToThrottleDelta(packet.roll, app::kRollMixLimit);
  int yaw = axisToThrottleDelta(packet.yaw, app::kYawMixLimit);

  // X quad mix, motor order:
  // 0 front-left, 1 front-right, 2 rear-left, 3 rear-right.
  int mixed[app::kEscCount] = {
      throttle - pitch + roll - yaw,
      throttle - pitch - roll + yaw,
      throttle + pitch + roll + yaw,
      throttle + pitch - roll - yaw,
  };

  for (int i = 0; i < app::kEscCount; ++i) {
    mixed[i] += packet.motorTrim[i];
    output[i] = static_cast<uint8_t>(clampPercent(mixed[i]));
  }
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  (void)info;
#else
void onDataRecv(const uint8_t *macAddr, const uint8_t *incomingData, int len) {
  (void)macAddr;
#endif
  if (len != static_cast<int>(sizeof(LightControlPacket))) {
    return;
  }

  memcpy(&lastPacket, incomingData, sizeof(lastPacket));
  lastPacketMs = millis();
  packetReceived = true;

  uint8_t motorThrottle[app::kEscCount] = {0, 0, 0, 0};
  mixPacketToMotors(lastPacket, motorThrottle);
  digitalWrite(app::kLedPin, lastPacket.armed ? HIGH : LOW);
  setMotorThrottles(motorThrottle);
}
}

bool setupControlReceiver() {
  // Initialize ESC PWM channels
  for (int i = 0; i < app::kEscCount; i++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(app::kEscPins[i], app::kEscFreqHz, app::kEscResolution);
#else
    ledcSetup(i, app::kEscFreqHz, app::kEscResolution);
    ledcAttachPin(app::kEscPins[i], i);
#endif
  }
  // Set all motors to idle on startup
  setAllMotors(0);
  Serial.println("ESC PWM initialized on 4 channels");

  if (esp_now_init() != ESP_OK) {
    return false;
  }

  esp_now_register_recv_cb(onDataRecv);
  return true;
}

void loopControlReceiver() {
  unsigned long nowMs = millis();

  if (packetReceived) {
    packetReceived = false;
    linkLostPrinted = false;

    uint8_t motorThrottle[app::kEscCount] = {0, 0, 0, 0};
    mixPacketToMotors(lastPacket, motorThrottle);

    Serial.print("recv seq=");
    Serial.print(lastPacket.sequence);
    Serial.print(", armed=");
    Serial.print(lastPacket.armed);
    Serial.print(", trimMode=");
    Serial.print(lastPacket.trimModeActive);
    Serial.print(", throttle=");
    Serial.print(lastPacket.throttle);
    Serial.print(", yaw=");
    Serial.print(lastPacket.yaw);
    Serial.print(", pitch=");
    Serial.print(lastPacket.pitch);
    Serial.print(", roll=");
    Serial.print(lastPacket.roll);
    Serial.print(", m1=");
    Serial.print(motorThrottle[0]);
    Serial.print(", m2=");
    Serial.print(motorThrottle[1]);
    Serial.print(", m3=");
    Serial.print(motorThrottle[2]);
    Serial.print(", m4=");
    Serial.print(motorThrottle[3]);
    Serial.print(", trim=[");
    Serial.print(lastPacket.motorTrim[0]);
    Serial.print(",");
    Serial.print(lastPacket.motorTrim[1]);
    Serial.print(",");
    Serial.print(lastPacket.motorTrim[2]);
    Serial.print(",");
    Serial.print(lastPacket.motorTrim[3]);
    Serial.print("]");
    Serial.print(", ageMs=");
    Serial.println(nowMs - lastPacketMs);
  }

  if (lastPacketMs != 0 && nowMs - lastPacketMs > app::kLinkTimeoutMs) {
    digitalWrite(app::kLedPin, LOW);
    setAllMotors(0);  // Safety: stop all motors on link timeout
    if (!linkLostPrinted) {
      Serial.println("link timeout, LED off, motors stopped");
      linkLostPrinted = true;
    }
  }
}