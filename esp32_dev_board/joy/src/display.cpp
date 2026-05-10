#include "display.h"

#include <string.h>

#include "input.h"
#include "state.h"

namespace joy {
namespace {

void setBacklight(bool enabled) {
  digitalWrite(kPinLcdBacklight, enabled == kBacklightActiveHigh ? HIGH : LOW);
}

void pulseBacklightTest() {
  Serial.println("[lcd] backlight pulse test");
  setBacklight(false);
  delay(120);
  setBacklight(true);
  delay(120);
  setBacklight(false);
  delay(120);
  setBacklight(true);
}

void hardResetDisplay() {
  pinMode(kPinLcdRst, OUTPUT);
  digitalWrite(kPinLcdRst, HIGH);
  delay(5);
  digitalWrite(kPinLcdRst, LOW);
  delay(20);
  digitalWrite(kPinLcdRst, HIGH);
  delay(150);
}

void logDisplayRegisters() {
  Serial.println("[lcd] register snapshot");
  Serial.printf("  RDMODE=0x%02X\n", tft.readcommand8(ILI9341_RDMODE));
  Serial.printf("  RDMADCTL=0x%02X\n", tft.readcommand8(ILI9341_RDMADCTL));
  Serial.printf("  RDPIXFMT=0x%02X\n", tft.readcommand8(ILI9341_RDPIXFMT));
  Serial.printf("  RDIMGFMT=0x%02X\n", tft.readcommand8(ILI9341_RDIMGFMT));
  Serial.printf("  RDSELFDIAG=0x%02X\n", tft.readcommand8(ILI9341_RDSELFDIAG));
}

void setupSharedSpiChipSelects() {
  pinMode(kPinLcdCs, OUTPUT);
  pinMode(kPinSdCs, OUTPUT);
  digitalWrite(kPinLcdCs, HIGH);
  digitalWrite(kPinSdCs, HIGH);
}

void setupBacklight() {
  pinMode(kPinLcdBacklight, OUTPUT);
  setBacklight(true);
}

void drawBar(int x, int y, const char *label, int value) {
  const int percent = valueToPercent(value);
  const int centerX = x + (kBarWidth / 2);
  const int fillHalfWidth = map(abs(percent), 0, 100, 0, kBarWidth / 2);

  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setCursor(x, y);
  tft.print(label);
  tft.setCursor(x + 42, y);
  tft.printf("%4d", value);
  tft.setCursor(x + 94, y);
  tft.printf("%+4d%%", percent);

  const int barY = y + 18;
  tft.drawRect(x, barY, kBarWidth, kBarHeight, ILI9341_DARKGREY);
  tft.drawFastVLine(centerX, barY, kBarHeight, ILI9341_WHITE);
  tft.fillRect(x + 1, barY + 1, kBarWidth - 2, kBarHeight - 2, ILI9341_BLACK);

  const uint16_t color = percent >= 0 ? ILI9341_GREEN : ILI9341_ORANGE;
  if (fillHalfWidth > 0) {
    if (percent >= 0) {
      tft.fillRect(centerX, barY + 2, fillHalfWidth, kBarHeight - 4, color);
    } else {
      tft.fillRect(centerX - fillHalfWidth, barY + 2, fillHalfWidth, kBarHeight - 4, color);
    }
  }
}

void drawButtonBox(int x, int y, const ButtonState &button, uint16_t activeColor) {
  const uint16_t bg = button.pressed ? activeColor : ILI9341_NAVY;
  const uint16_t fg = button.pressed ? ILI9341_BLACK : ILI9341_WHITE;
  tft.fillRoundRect(x, y, kButtonBoxWidth, kButtonBoxHeight, 5, bg);
  tft.drawRoundRect(x, y, kButtonBoxWidth, kButtonBoxHeight, 5, ILI9341_WHITE);
  tft.setTextColor(fg, bg);
  tft.setTextSize(1);
  const int textWidth = static_cast<int>(strlen(button.screenLabel)) * 6;
  const int textX = x + ((static_cast<int>(kButtonBoxWidth) - textWidth) / 2);
  tft.setCursor(textX < (x + 3) ? (x + 3) : textX, y + 5);
  tft.print(button.screenLabel);
}

void runDisplaySmokeTest() {
  const ColorScene smokeScenes[] = {
      {ILI9341_BLACK, ILI9341_WHITE, "BLACK"},
      {ILI9341_WHITE, ILI9341_BLACK, "WHITE"},
      {ILI9341_RED, ILI9341_WHITE, "RED"},
      {ILI9341_GREEN, ILI9341_BLACK, "GREEN"},
      {ILI9341_BLUE, ILI9341_WHITE, "BLUE"},
  };

  for (const auto &scene : smokeScenes) {
    Serial.printf("[lcd] smoke test -> %s\n", scene.label);
    tft.fillScreen(scene.background);
    tft.setTextColor(scene.accent);
    tft.setTextSize(3);
    tft.setCursor(20, 100);
    tft.print(scene.label);
    delay(kSmokeTestDelayMs);
  }
}

void runRotationTest() {
  for (uint8_t rotation = 0; rotation < 4; ++rotation) {
    tft.setRotation(rotation);
    tft.fillScreen(ILI9341_NAVY);
    tft.drawRect(0, 0, tft.width(), tft.height(), ILI9341_WHITE);
    tft.drawLine(0, 0, tft.width() - 1, tft.height() - 1, ILI9341_YELLOW);
    tft.drawLine(tft.width() - 1, 0, 0, tft.height() - 1, ILI9341_RED);

    tft.setTextColor(ILI9341_WHITE);
    tft.setTextSize(2);
    tft.setCursor(16, 16);
    tft.print("ROTATION ");
    tft.print(rotation);

    tft.setCursor(16, 42);
    tft.print(tft.width());
    tft.print("x");
    tft.print(tft.height());

    Serial.printf("[lcd] rotation test -> %u (%dx%d)\n", rotation, tft.width(), tft.height());
    delay(kRotationTestDelayMs);
  }

  tft.setRotation(kDefaultRotation);
}

void runGridTest() {
  tft.fillScreen(ILI9341_BLACK);

  for (int x = 0; x < tft.width(); x += 20) {
    tft.drawFastVLine(x, 0, tft.height(), ILI9341_DARKCYAN);
  }
  for (int y = 0; y < tft.height(); y += 20) {
    tft.drawFastHLine(0, y, tft.width(), ILI9341_DARKCYAN);
  }

  tft.fillCircle(tft.width() / 2, tft.height() / 2, 30, ILI9341_ORANGE);
  tft.drawCircle(tft.width() / 2, tft.height() / 2, 50, ILI9341_WHITE);
  tft.setTextColor(ILI9341_GREEN);
  tft.setTextSize(2);
  tft.setCursor(20, tft.height() - 28);
  tft.print("GRID TEST");

  Serial.println("[lcd] grid test");
  delay(600);
}

}  // namespace

void initializeDisplay() {
  setupSharedSpiChipSelects();
  setupBacklight();
  pulseBacklightTest();
  hardResetDisplay();

  Serial.printf("[lcd] hardware spi begin, freq=%luHz\n", static_cast<unsigned long>(kLcdSpiFreqHz));
  lcdSpi.begin(kPinLcdSck, kPinLcdMiso, kPinLcdMosi, kPinLcdCs);
  tft.begin(kLcdSpiFreqHz);
  tft.setRotation(kDefaultRotation);
  tft.invertDisplay(false);
  Serial.printf("[lcd] size=%dx%d rotation=%d\n", tft.width(), tft.height(), kDefaultRotation);
  logDisplayRegisters();

  runDisplaySmokeTest();
  runRotationTest();
  runGridTest();
}

void drawDashboardFrame() {
  tft.fillScreen(ILI9341_BLACK);
  gDashboardForceRedraw = true;

  tft.fillRoundRect(8, 8, tft.width() - 16, 34, 8, ILI9341_DARKCYAN);
  tft.setTextColor(ILI9341_WHITE, ILI9341_DARKCYAN);
  tft.setTextSize(2);
  tft.setCursor(18, 18);
  tft.print("JOY INPUT TEST");

  tft.setTextColor(ILI9341_CYAN, ILI9341_BLACK);
  tft.setTextSize(1);
  tft.setCursor(16, 156);
  tft.print("D-PAD");
  tft.setCursor(138, 156);
  tft.print("74HC165");
  tft.setCursor(262, 156);
  tft.print("PS4");
}

void updateInputDashboard() {
  const bool fullRedraw = gDashboardForceRedraw;
  gDashboardForceRedraw = false;

  char bitBuffer[9] = {};
  formatShiftBits(bitBuffer, sizeof(bitBuffer), gShiftRegisterRaw);

  const bool anyPressed = anyButtonPressed();
  if (fullRedraw || anyPressed != gDisplayedAnyButtonPressed) {
    gDisplayedAnyButtonPressed = anyPressed;
    tft.fillRect(224, 18, 88, 10, ILI9341_DARKCYAN);
    tft.setTextSize(1);
    tft.setCursor(228, 20);
    tft.print(anyPressed ? "BTN ACTIVE" : "BTN IDLE");
  }

  if (fullRedraw || gDisplayedDirectRawStates[3] != gDirectButtonRawStates[3] ||
      gDisplayedButtonStates[kShiftButtonCount + 3] != gDirectButtons[3].pressed) {
    gDisplayedDirectRawStates[3] = gDirectButtonRawStates[3];
    tft.fillRect(196, 232, 118, 8, ILI9341_BLACK);
    tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
    tft.setTextSize(1);
    tft.setCursor(198, 232);
    tft.printf("R2 raw:%c st:%c",
               gDirectButtonRawStates[3] ? 'L' : 'H',
               gDirectButtons[3].pressed ? 'D' : 'U');
  }

  const int axisX[] = {12, 172, 12, 172};
  const int axisY[] = {54, 54, 108, 108};
  for (size_t i = 0; i < kJoystickCount; ++i) {
    if (fullRedraw || abs(gJoysticks[i].value - gDisplayedJoystickValues[i]) >= kDashboardAxisRedrawThreshold) {
      gDisplayedJoystickValues[i] = gJoysticks[i].value;
      drawBar(axisX[i], axisY[i], gJoysticks[i].label, gJoysticks[i].value);
    }
  }

  if (fullRedraw || gShiftRegisterRaw != gDisplayedShiftRegisterRaw) {
    gDisplayedShiftRegisterRaw = gShiftRegisterRaw;
    tft.fillRect(106, 232, 88, 8, ILI9341_BLACK);
    tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
    tft.setTextSize(1);
    tft.setCursor(108, 232);
    tft.printf("165:%02X %s", gShiftRegisterRaw, bitBuffer);
  }

  const int dpadX[] = {42, 42, 10, 74};
  const int dpadY[] = {168, 212, 190, 190};
  const uint16_t dpadColor[] = {ILI9341_YELLOW, ILI9341_YELLOW, ILI9341_YELLOW, ILI9341_YELLOW};
  for (size_t i = 0; i < 4; ++i) {
    if (fullRedraw || gShiftButtons[i].pressed != gDisplayedButtonStates[i]) {
      gDisplayedButtonStates[i] = gShiftButtons[i].pressed;
      drawButtonBox(dpadX[i], dpadY[i], gShiftButtons[i], dpadColor[i]);
    }
  }

  const int actionX[] = {218, 250, 186, 218};
  const int actionY[] = {212, 190, 190, 168};
  const uint16_t actionColor[] = {ILI9341_PINK, ILI9341_PINK, ILI9341_PINK, ILI9341_PINK};
  for (size_t i = 4; i < kShiftButtonCount; ++i) {
    if (fullRedraw || gShiftButtons[i].pressed != gDisplayedButtonStates[i]) {
      gDisplayedButtonStates[i] = gShiftButtons[i].pressed;
      drawButtonBox(actionX[i - 4], actionY[i - 4], gShiftButtons[i], actionColor[i - 4]);
    }
  }

  const int directX[] = {10, 74, 190, 254};
  const int directY[] = {32, 32, 32, 32};
  const uint16_t directColor[] = {ILI9341_GREENYELLOW, ILI9341_GREENYELLOW, ILI9341_ORANGE, ILI9341_ORANGE};
  for (size_t i = 0; i < kDirectButtonCount; ++i) {
    if (fullRedraw || gDirectButtons[i].pressed != gDisplayedButtonStates[kShiftButtonCount + i]) {
      gDisplayedButtonStates[kShiftButtonCount + i] = gDirectButtons[i].pressed;
      drawButtonBox(directX[i], directY[i], gDirectButtons[i], directColor[i]);
    }
  }
}

}  // namespace joy
