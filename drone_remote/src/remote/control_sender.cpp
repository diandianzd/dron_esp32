#include "remote/control_sender.h"

#include <Arduino.h>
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
  LightControlPacket packet = {};

  packet.sequence = ++packetSequence;
  packet.ledOn = 1;
  packet.wave = 0.0f;
  packet.ramp = 0;
  packet.uptimeMs = nowMs;

  for (int i = 0; i < app::kEscCount; ++i) {
    uint8_t throttle = app::kRemoteMotorThrottleTest[i];
    if (throttle > app::kRemoteThrottleLimit) {
      throttle = app::kRemoteThrottleLimit;
    }
    packet.motorThrottle[i] = throttle;
  }

  return packet;
}
}

bool setupControlSender() {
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

  digitalWrite(app::kLedPin, packet.ledOn ? HIGH : LOW);

  Serial.print("send seq=");
  Serial.print(packet.sequence);
  Serial.print(", result=");
  Serial.print(result == ESP_OK ? "queued" : "error");
  Serial.print(", ack=");
  Serial.print(sendOk ? "ok" : "pending/fail");
  Serial.print(", wave=");
  Serial.print(packet.wave, 2);
  Serial.print(", m1=");
  Serial.print(packet.motorThrottle[0]);
  Serial.print(", m2=");
  Serial.print(packet.motorThrottle[1]);
  Serial.print(", m3=");
  Serial.print(packet.motorThrottle[2]);
  Serial.print(", m4=");
  Serial.println(packet.motorThrottle[3]);
}