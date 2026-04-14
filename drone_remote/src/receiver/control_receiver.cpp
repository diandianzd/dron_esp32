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
  digitalWrite(app::kLedPin, lastPacket.ledOn ? HIGH : LOW);
}
}

bool setupControlReceiver() {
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

    Serial.print("recv seq=");
    Serial.print(lastPacket.sequence);
    Serial.print(", led=");
    Serial.print(lastPacket.ledOn);
    Serial.print(", wave=");
    Serial.print(lastPacket.wave, 2);
    Serial.print(", ramp=");
    Serial.print(lastPacket.ramp);
    Serial.print(", ageMs=");
    Serial.println(nowMs - lastPacketMs);
  }

  if (lastPacketMs != 0 && nowMs - lastPacketMs > app::kLinkTimeoutMs) {
    digitalWrite(app::kLedPin, LOW);
    if (!linkLostPrinted) {
      Serial.println("link timeout, LED forced low");
      linkLostPrinted = true;
    }
  }
}