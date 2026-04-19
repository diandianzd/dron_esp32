#include "app/application.h"

#include <Arduino.h>
#include <WiFi.h>

#include "common/board_pins.h"
#include "common/device_role.h"
#include "receiver/control_receiver.h"
#include "sender/control_sender.h"

namespace {
bool appReady = false;
}

void setupApplication() {
  Serial.begin(115200);
  delay(500);

  pinMode(app::kLedPin, OUTPUT);
  digitalWrite(app::kLedPin, LOW);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);

  Serial.print(app::deviceLabel());
  Serial.println(" starting...");
  Serial.print("Local MAC: ");
  Serial.println(WiFi.macAddress());

#if DEVICE_ROLE_SENDER
  appReady = setupControlSender();
#else
  appReady = setupControlReceiver();
#endif

  if (!appReady) {
    Serial.println("ESP-NOW init failed");
    return;
  }

  Serial.print(app::deviceLabel());
  Serial.println(" ready");
}

void loopApplication() {
  if (!appReady) {
    delay(100);
    return;
  }

#if DEVICE_ROLE_SENDER
  loopControlSender();
#else
  loopControlReceiver();
#endif
}