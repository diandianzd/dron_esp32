#include "input.h"

#include <math.h>

#include "state.h"

namespace joy {
namespace {

uint8_t readShiftRegisterRaw() {
  uint8_t value = 0;

  digitalWrite(kPin165Pl, LOW);
  delayMicroseconds(5);
  digitalWrite(kPin165Pl, HIGH);
  delayMicroseconds(5);

  for (uint8_t i = 0; i < 8; ++i) {
    value <<= 1;
    value |= digitalRead(kPin165Q7) ? 1 : 0;

    if (i < 7) {
      digitalWrite(kPin165Cp, HIGH);
      delayMicroseconds(2);
      digitalWrite(kPin165Cp, LOW);
      delayMicroseconds(2);
    }
  }

  return value;
}

void logInputChanges() {
  for (auto &axis : gJoysticks) {
    if (abs(axis.value - axis.previousLoggedValue) >= kJoystickLogThreshold) {
      Serial.printf("[joy] %s=%4d (%+4d%%)\n", axis.label, axis.value, valueToPercent(axis.value));
      axis.previousLoggedValue = axis.value;
    }
  }

  for (auto &button : gShiftButtons) {
    if (button.pressed != button.previousPressed) {
      Serial.printf("[btn] %s(Q%u)=%s\n", button.label, button.bitIndex, button.pressed ? "DOWN" : "UP");
      button.previousPressed = button.pressed;
    }
  }

  for (auto &button : gDirectButtons) {
    if (button.pressed != button.previousPressed) {
      Serial.printf("[btn] %s=%s\n", button.label, button.pressed ? "DOWN" : "UP");
      button.previousPressed = button.pressed;
    }
  }
}

}  // namespace

void formatShiftBits(char *buffer, size_t bufferSize, uint8_t value) {
  if (bufferSize < 9) {
    return;
  }

  for (uint8_t i = 0; i < 8; ++i) {
    buffer[i] = (value & (1 << (7 - i))) ? '1' : '0';
  }
  buffer[8] = '\0';
}

int valueToPercent(int value) {
  return static_cast<int>(lroundf(((static_cast<float>(value) - 2048.0f) / 2047.0f) * 100.0f));
}

bool anyButtonPressed() {
  for (const auto &button : gShiftButtons) {
    if (button.pressed) {
      return true;
    }
  }

  for (const auto &button : gDirectButtons) {
    if (button.pressed) {
      return true;
    }
  }

  return false;
}

void logPinMap() {
  Serial.println("[lcd] pin map");
  Serial.printf("  CS=%u DC=%u RST=%u BL=%u\n", kPinLcdCs, kPinLcdDc, kPinLcdRst, kPinLcdBacklight);
  Serial.printf("  SCK=%u MOSI=%u MISO=%u\n", kPinLcdSck, kPinLcdMosi, kPinLcdMiso);
  Serial.printf("  T_CS=%s SD_CS=%u\n", "unused", kPinSdCs);
  Serial.println("  SPI_MODE=hardware");
  Serial.printf("  JOY: LX=%u LY=%u RX=%u RY=%u\n", kPinLeftStickX, kPinLeftStickY, kPinRightStickX, kPinRightStickY);
  Serial.printf("  74HC165: PL=%u CP=%u Q7=%u\n", kPin165Pl, kPin165Cp, kPin165Q7);
  Serial.printf("  DIRECT BTN: L1=%u R1=%u L2=%u R2=%u\n", kPinL1, kPinR1, kPinL2, kPinR2);
  Serial.println("  74HC165 MAP: Q7=TRIANGLE Q6=SQUARE Q5=CIRCLE Q4=CROSS Q3=RIGHT Q2=LEFT Q1=DOWN Q0=UP");
}

void setupInputs() {
  analogReadResolution(12);

  pinMode(kPin165Pl, OUTPUT);
  pinMode(kPin165Cp, OUTPUT);
  pinMode(kPin165Q7, INPUT);
  digitalWrite(kPin165Pl, HIGH);
  digitalWrite(kPin165Cp, LOW);

  pinMode(kPinL1, INPUT_PULLUP);
  pinMode(kPinR1, INPUT_PULLUP);
  pinMode(kPinL2, INPUT_PULLUP);
  pinMode(kPinR2, INPUT_PULLUP);

  const uint8_t directPins[] = {kPinL1, kPinR1, kPinL2, kPinR2};
  for (size_t i = 0; i < kDirectButtonCount; ++i) {
    const bool pressed = digitalRead(directPins[i]) == LOW;
    gDirectButtons[i].pressed = pressed;
    gDirectButtons[i].previousPressed = pressed;
    gDirectButtonRawStates[i] = pressed;
    gDirectButtonLastChangeMs[i] = millis();
  }

  Serial.println("[input] input pins configured");
}

void readInputs() {
  for (auto &axis : gJoysticks) {
    axis.value = analogRead(axis.pin);
  }

  gShiftRegisterRaw = readShiftRegisterRaw();
  for (size_t i = 0; i < kShiftButtonCount; ++i) {
    const bool rawHigh = (gShiftRegisterRaw & (1 << gShiftButtons[i].bitIndex)) != 0;
    gShiftButtons[i].pressed = !rawHigh;
  }

  const uint8_t directPins[] = {kPinL1, kPinR1, kPinL2, kPinR2};
  const uint32_t now = millis();
  for (size_t i = 0; i < kDirectButtonCount; ++i) {
    const bool rawPressed = digitalRead(directPins[i]) == LOW;
    if (rawPressed != gDirectButtonRawStates[i]) {
      gDirectButtonRawStates[i] = rawPressed;
      gDirectButtonLastChangeMs[i] = now;
    }

    if ((now - gDirectButtonLastChangeMs[i]) >= kDirectButtonDebounceMs) {
      gDirectButtons[i].pressed = gDirectButtonRawStates[i];
    }
  }

  logInputChanges();
}

void printPeriodicSummary() {
  char bitBuffer[9] = {};
  formatShiftBits(bitBuffer, sizeof(bitBuffer), gShiftRegisterRaw);

  Serial.printf("[summary] LX=%4d LY=%4d RX=%4d RY=%4d | 165=0x%02X (%s) | L1=%d R1=%d L2=%d R2=%d | RAW L1=%d R1=%d L2=%d R2=%d\n",
                gJoysticks[0].value,
                gJoysticks[1].value,
                gJoysticks[2].value,
                gJoysticks[3].value,
                gShiftRegisterRaw,
                bitBuffer,
                gDirectButtons[0].pressed,
                gDirectButtons[1].pressed,
                gDirectButtons[2].pressed,
                gDirectButtons[3].pressed,
                gDirectButtonRawStates[0],
                gDirectButtonRawStates[1],
                gDirectButtonRawStates[2],
                gDirectButtonRawStates[3]);
}

}  // namespace joy
