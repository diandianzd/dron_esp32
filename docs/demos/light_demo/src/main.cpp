#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>


#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

const int LED_PIN = LED_BUILTIN;
const unsigned long BLINK_INTERVAL_MS = 1000;
const unsigned long SAMPLE_INTERVAL_MS = 100;

bool ledState = false;
unsigned long lastBlinkMs = 0;
unsigned long lastSampleMs = 0;

void updateLed(unsigned long nowMs) {
  if (nowMs - lastBlinkMs < BLINK_INTERVAL_MS) {
    return;
  }

  lastBlinkMs = nowMs;
  ledState = !ledState;
  digitalWrite(LED_PIN, ledState ? HIGH : LOW);
}

void printPlotData(unsigned long nowMs) {
  if (nowMs - lastSampleMs < SAMPLE_INTERVAL_MS) {
    return;
  }

  lastSampleMs = nowMs;

  float seconds = nowMs / 1000.0f;
  float wave = 50.0f + 30.0f * sin(seconds * 2.0f);
  int ramp = (nowMs / 50) % 100;

  Serial.print("led=");
  Serial.print(ledState ? 1 : 0);
  Serial.print(",wave=");
  Serial.print(wave, 2);
  Serial.print(",ramp=");
  Serial.println(ramp);
}

void setup() {
  Serial.begin(115200);
  delay(500);


  WiFi.mode(WIFI_STA);

  if (esp_now_init() == ESP_OK) {
    Serial.println("ESP-NOW supported");
  } else {
    Serial.println("ESP-NOW init failed");
  }

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
}

void loop() {
  unsigned long nowMs = millis();

  updateLed(nowMs);
  printPlotData(nowMs);
}
