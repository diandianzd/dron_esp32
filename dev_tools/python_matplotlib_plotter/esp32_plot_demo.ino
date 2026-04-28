#include <Arduino.h>

const unsigned long SAMPLE_INTERVAL_MS = 100;

void setup() {
  Serial.begin(115200);
  delay(500);
}

void loop() {
  float seconds = millis() / 1000.0f;
  float wave = 50.0f + 30.0f * sin(seconds * 2.0f);
  float ramp = (millis() / 50) % 100;

  Serial.print("wave=");
  Serial.print(wave, 2);
  Serial.print(",ramp=");
  Serial.println(ramp, 2);

  delay(SAMPLE_INTERVAL_MS);
}
