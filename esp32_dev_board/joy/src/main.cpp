#include <Arduino.h>

#include "controller_config.h"
#include "display.h"
#include "game.h"
#include "input.h"
#include "state.h"

using namespace joy;

void setup() {
  Serial.begin(115200);
  delay(400);
  randomSeed(analogRead(kPinLeftStickX));
  Serial.println();
  Serial.println("joy display demo booting...");
  logPinMap();

  setupInputs();
  initializeDisplay();
  readInputs();
  setScreenMode(ScreenMode::InputTest);
  Serial.println("[lcd] display ready -> input dashboard");
}

void loop() {
  static uint32_t lastInputScanMs = 0;
  static uint32_t lastUiRefreshMs = 0;
  static uint32_t lastSerialSummaryMs = 0;
  static uint32_t lastSnakeStepMs = 0;
  static uint32_t lastMarioStepMs = 0;

  const uint32_t now = millis();

  if (now - lastInputScanMs >= kInputScanMs) {
    lastInputScanMs = now;
    readInputs();
    handleModeToggle();
    if (gScreenMode == ScreenMode::Snake) {
      updateSnakeDirectionFromInputs();
    }
  }

  if (gScreenMode == ScreenMode::InputTest && now - lastUiRefreshMs >= kUiRefreshMs) {
    lastUiRefreshMs = now;
    updateInputDashboard();
  }

  if (gScreenMode == ScreenMode::Snake && now - lastSnakeStepMs >= kSnakeStepMs) {
    lastSnakeStepMs = now;
    stepSnakeGame();
  }

  if (gScreenMode == ScreenMode::Mario && now - lastMarioStepMs >= kMarioStepMs) {
    lastMarioStepMs = now;
    stepMarioGame();
  }

  if (now - lastSerialSummaryMs >= kSerialSummaryMs) {
    lastSerialSummaryMs = now;
    printPeriodicSummary();
  }
}
