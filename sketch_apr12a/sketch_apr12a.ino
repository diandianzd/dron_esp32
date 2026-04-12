#include <Arduino.h>

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

const int LED_PIN = LED_BUILTIN;
const unsigned long BLINK_INTERVAL_MS = 1000;

void blinkLed(bool isOn, unsigned long durationMs) {
  digitalWrite(LED_PIN, isOn ? HIGH : LOW);
  Serial.println(isOn ? "LED ON" : "LED OFF");
  delay(durationMs);
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.println();
  Serial.println("ESP32 started.");
  Serial.print("LED pin: ");
  Serial.println(LED_PIN);
  Serial.println("Blink demo is running...");
}

void loop() {
  blinkLed(true, BLINK_INTERVAL_MS);
  blinkLed(false, BLINK_INTERVAL_MS);
}
