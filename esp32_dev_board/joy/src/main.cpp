#include <Arduino.h>
#include <math.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

namespace {
constexpr uint8_t kPinLcdDc = 9;
constexpr uint8_t kPinLcdCs = 10;
constexpr uint8_t kPinLcdMosi = 11;
constexpr uint8_t kPinLcdSck = 12;
constexpr uint8_t kPinLcdMiso = 7;
constexpr uint8_t kPinLcdRst = 18;
constexpr uint8_t kPinLcdBacklight = 21;
constexpr uint8_t kPinSdCs = 8;
constexpr bool kBacklightActiveHigh = true;
constexpr uint32_t kLcdSpiFreqHz = 10000000;
constexpr uint16_t kSmokeTestDelayMs = 320;
constexpr uint16_t kRotationTestDelayMs = 420;
constexpr uint8_t kDefaultRotation = 3;
constexpr uint32_t kUiRefreshMs = 60;
constexpr uint32_t kInputScanMs = 12;
constexpr uint32_t kSerialSummaryMs = 600;
constexpr int kJoystickLogThreshold = 24;
constexpr int kDashboardAxisRedrawThreshold = 8;
constexpr uint32_t kDirectButtonDebounceMs = 24;
constexpr uint32_t kSnakeStepMs = 180;
constexpr int kStickDirectionThresholdPercent = 45;

constexpr uint8_t kPinLeftStickX = 2;
constexpr uint8_t kPinLeftStickY = 1;
constexpr uint8_t kPinRightStickX = 5;
constexpr uint8_t kPinRightStickY = 4;

constexpr uint8_t kPin165Pl = 13;
constexpr uint8_t kPin165Cp = 14;
constexpr uint8_t kPin165Q7 = 15;

constexpr uint8_t kPinL1 = 16;
constexpr uint8_t kPinR1 = 17;
constexpr uint8_t kPinL2 = 35;
constexpr uint8_t kPinR2 = 0;

constexpr uint16_t kBannerHeight = 48;
constexpr uint16_t kBarWidth = 136;
constexpr uint16_t kBarHeight = 12;
constexpr int kSnakeCols = 20;
constexpr int kSnakeRows = 15;
constexpr int kSnakeCellSize = 16;

SPIClass lcdSpi(FSPI);
Adafruit_ILI9341 tft(&lcdSpi, kPinLcdDc, kPinLcdCs, kPinLcdRst);

struct JoystickChannel {
  const char *label;
  uint8_t pin;
  int value;
  int previousLoggedValue;
};

struct ButtonState {
  const char *label;
  uint8_t bitIndex;
  bool pressed;
  bool previousPressed;
};

struct ColorScene {
  uint16_t background;
  uint16_t accent;
  const char *label;
};

struct GridPoint {
  int x;
  int y;
};

enum class ScreenMode {
  InputTest,
  Snake,
};

enum class SnakeDirection {
  Up,
  Down,
  Left,
  Right,
};

void drawDashboardFrame();
void updateInputDashboard();

JoystickChannel gJoysticks[] = {
    {"LX", kPinLeftStickX, 0, -10000},
    {"LY", kPinLeftStickY, 0, -10000},
    {"RX", kPinRightStickX, 0, -10000},
    {"RY", kPinRightStickY, 0, -10000},
};

ButtonState gShiftButtons[] = {
  {"UP", 7, false, false},
  {"DOWN", 6, false, false},
  {"LEFT", 5, false, false},
  {"RIGHT", 4, false, false},
  {"A", 3, false, false},
  {"B", 2, false, false},
  {"X", 1, false, false},
  {"Y", 0, false, false},
};

ButtonState gDirectButtons[] = {
  {"L1", 0, false, false},
  {"R1", 0, false, false},
  {"L2", 0, false, false},
  {"R2", 0, false, false},
};

uint8_t gShiftRegisterRaw = 0xFF;
ScreenMode gScreenMode = ScreenMode::InputTest;
bool gScreenModeInitialized = false;
bool gPrevR1PressedForMode = false;
SnakeDirection gSnakeDirection = SnakeDirection::Right;
SnakeDirection gSnakePendingDirection = SnakeDirection::Right;
GridPoint gSnakeBody[kSnakeCols * kSnakeRows] = {};
size_t gSnakeLength = 0;
GridPoint gSnakeFood = {0, 0};
bool gSnakeGameOver = false;
int gSnakeScore = 0;
bool gDashboardForceRedraw = true;
bool gDisplayedAnyButtonPressed = false;
uint8_t gDisplayedShiftRegisterRaw = 0x00;
int gDisplayedJoystickValues[sizeof(gJoysticks) / sizeof(gJoysticks[0])] = {-10000, -10000, -10000, -10000};
bool gDisplayedButtonStates[(sizeof(gShiftButtons) / sizeof(gShiftButtons[0])) +
                            (sizeof(gDirectButtons) / sizeof(gDirectButtons[0]))] = {};
bool gDisplayedDirectRawStates[sizeof(gDirectButtons) / sizeof(gDirectButtons[0])] = {};
bool gDirectButtonRawStates[sizeof(gDirectButtons) / sizeof(gDirectButtons[0])] = {};
uint32_t gDirectButtonLastChangeMs[sizeof(gDirectButtons) / sizeof(gDirectButtons[0])] = {};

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

bool isSnakeCellOccupied(int x, int y) {
  for (size_t i = 0; i < gSnakeLength; ++i) {
    if (gSnakeBody[i].x == x && gSnakeBody[i].y == y) {
      return true;
    }
  }
  return false;
}

bool isOppositeDirection(SnakeDirection a, SnakeDirection b) {
  return (a == SnakeDirection::Up && b == SnakeDirection::Down) ||
         (a == SnakeDirection::Down && b == SnakeDirection::Up) ||
         (a == SnakeDirection::Left && b == SnakeDirection::Right) ||
         (a == SnakeDirection::Right && b == SnakeDirection::Left);
}

void drawSnakeCell(int x, int y, uint16_t color) {
  tft.fillRect(x * kSnakeCellSize, y * kSnakeCellSize, kSnakeCellSize - 1, kSnakeCellSize - 1, color);
}

void spawnSnakeFood() {
  for (int attempt = 0; attempt < 512; ++attempt) {
    const int x = random(kSnakeCols);
    const int y = random(kSnakeRows);
    if (!isSnakeCellOccupied(x, y)) {
      gSnakeFood = {x, y};
      drawSnakeCell(gSnakeFood.x, gSnakeFood.y, ILI9341_RED);
      return;
    }
  }
}

void drawSnakeOverlay() {
  tft.fillRect(56, 88, 208, 64, ILI9341_NAVY);
  tft.drawRect(56, 88, 208, 64, ILI9341_WHITE);
  tft.setTextColor(ILI9341_WHITE, ILI9341_NAVY);
  tft.setTextSize(2);
  tft.setCursor(92, 100);
  tft.print(gSnakeGameOver ? "GAME OVER" : "SNAKE");
  tft.setTextSize(1);
  tft.setCursor(88, 126);
  tft.print("Score: ");
  tft.print(gSnakeScore);
  tft.setCursor(88, 138);
  tft.print("R1 back | A restart");
}

void drawSnakeScore() {
  tft.fillRect(0, 0, 112, 10, ILI9341_BLACK);
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.setTextSize(1);
  tft.setCursor(4, 2);
  tft.print("Score:");
  tft.print(gSnakeScore);
}

void initSnakeGame() {
  gSnakeLength = 4;
  gSnakeBody[0] = {6, 7};
  gSnakeBody[1] = {5, 7};
  gSnakeBody[2] = {4, 7};
  gSnakeBody[3] = {3, 7};
  gSnakeDirection = SnakeDirection::Right;
  gSnakePendingDirection = SnakeDirection::Right;
  gSnakeGameOver = false;
  gSnakeScore = 0;

  tft.fillScreen(ILI9341_BLACK);
  for (size_t i = 0; i < gSnakeLength; ++i) {
    drawSnakeCell(gSnakeBody[i].x, gSnakeBody[i].y, i == 0 ? ILI9341_YELLOW : ILI9341_GREEN);
  }
  spawnSnakeFood();
  drawSnakeScore();
  drawSnakeOverlay();
  Serial.println("[snake] started");
}

void setScreenMode(ScreenMode mode) {
  if (gScreenModeInitialized && gScreenMode == mode) {
    return;
  }

  gScreenModeInitialized = true;
  gScreenMode = mode;
  if (gScreenMode == ScreenMode::InputTest) {
    drawDashboardFrame();
    updateInputDashboard();
    Serial.println("[mode] input test");
  } else {
    initSnakeGame();
    Serial.println("[mode] snake");
  }
}

void handleModeToggle() {
  const bool r1Pressed = gDirectButtons[1].pressed;
  if (r1Pressed && !gPrevR1PressedForMode) {
    setScreenMode(gScreenMode == ScreenMode::InputTest ? ScreenMode::Snake : ScreenMode::InputTest);
  }
  gPrevR1PressedForMode = r1Pressed;
}

void updateSnakeDirectionFromInputs() {
  SnakeDirection requested = gSnakePendingDirection;
  if (gShiftButtons[0].pressed) {
    requested = SnakeDirection::Up;
  } else if (gShiftButtons[1].pressed) {
    requested = SnakeDirection::Down;
  } else if (gShiftButtons[2].pressed) {
    requested = SnakeDirection::Left;
  } else if (gShiftButtons[3].pressed) {
    requested = SnakeDirection::Right;
  } else {
    const int xPercent = valueToPercent(gJoysticks[0].value);
    const int yPercent = valueToPercent(gJoysticks[1].value);
    if (abs(xPercent) > abs(yPercent)) {
      if (xPercent >= kStickDirectionThresholdPercent) {
        requested = SnakeDirection::Right;
      } else if (xPercent <= -kStickDirectionThresholdPercent) {
        requested = SnakeDirection::Left;
      }
    } else {
      if (yPercent >= kStickDirectionThresholdPercent) {
        requested = SnakeDirection::Down;
      } else if (yPercent <= -kStickDirectionThresholdPercent) {
        requested = SnakeDirection::Up;
      }
    }
  }

  if (!isOppositeDirection(requested, gSnakeDirection)) {
    gSnakePendingDirection = requested;
  }
}

void stepSnakeGame() {
  if (gSnakeGameOver) {
    if (gShiftButtons[4].pressed) {
      initSnakeGame();
    }
    return;
  }

  gSnakeDirection = gSnakePendingDirection;
  GridPoint nextHead = gSnakeBody[0];
  switch (gSnakeDirection) {
    case SnakeDirection::Up:    nextHead.y -= 1; break;
    case SnakeDirection::Down:  nextHead.y += 1; break;
    case SnakeDirection::Left:  nextHead.x -= 1; break;
    case SnakeDirection::Right: nextHead.x += 1; break;
  }

  if (nextHead.x < 0 || nextHead.x >= kSnakeCols || nextHead.y < 0 || nextHead.y >= kSnakeRows ||
      isSnakeCellOccupied(nextHead.x, nextHead.y)) {
    gSnakeGameOver = true;
    drawSnakeOverlay();
    Serial.println("[snake] game over");
    return;
  }

  const GridPoint oldTail = gSnakeBody[gSnakeLength - 1];
  for (size_t i = gSnakeLength - 1; i > 0; --i) {
    gSnakeBody[i] = gSnakeBody[i - 1];
  }
  gSnakeBody[0] = nextHead;

  const bool ateFood = (nextHead.x == gSnakeFood.x && nextHead.y == gSnakeFood.y);
  if (ateFood) {
    if (gSnakeLength < (kSnakeCols * kSnakeRows)) {
      gSnakeBody[gSnakeLength] = oldTail;
      ++gSnakeLength;
    }
    ++gSnakeScore;
    drawSnakeScore();
    spawnSnakeFood();
    Serial.printf("[snake] score=%d\n", gSnakeScore);
  } else {
    drawSnakeCell(oldTail.x, oldTail.y, ILI9341_BLACK);
  }

  if (gSnakeLength > 1) {
    drawSnakeCell(gSnakeBody[1].x, gSnakeBody[1].y, ILI9341_GREEN);
  }
  drawSnakeCell(gSnakeBody[0].x, gSnakeBody[0].y, ILI9341_YELLOW);
}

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

void logPinMap() {
  Serial.println("[lcd] pin map");
  Serial.printf("  CS=%u DC=%u RST=%u BL=%u\n", kPinLcdCs, kPinLcdDc, kPinLcdRst, kPinLcdBacklight);
  Serial.printf("  SCK=%u MOSI=%u MISO=%u\n", kPinLcdSck, kPinLcdMosi, kPinLcdMiso);
  Serial.printf("  T_CS=%s SD_CS=%u\n", "unused", kPinSdCs);
  Serial.println("  SPI_MODE=hardware");
  Serial.printf("  JOY: LX=%u LY=%u RX=%u RY=%u\n", kPinLeftStickX, kPinLeftStickY, kPinRightStickX, kPinRightStickY);
  Serial.printf("  74HC165: PL=%u CP=%u Q7=%u\n", kPin165Pl, kPin165Cp, kPin165Q7);
  Serial.printf("  DIRECT BTN: L1=%u R1=%u L2=%u R2=%u\n", kPinL1, kPinR1, kPinL2, kPinR2);
  Serial.println("  74HC165 MAP: Q7=UP Q6=DOWN Q5=LEFT Q4=RIGHT Q3=A Q2=B Q1=X Q0=Y");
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
  for (size_t i = 0; i < (sizeof(directPins) / sizeof(directPins[0])); ++i) {
    const bool pressed = digitalRead(directPins[i]) == LOW;
    gDirectButtons[i].pressed = pressed;
    gDirectButtons[i].previousPressed = pressed;
    gDirectButtonRawStates[i] = pressed;
    gDirectButtonLastChangeMs[i] = millis();
  }

  Serial.println("[input] input pins configured");
}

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

void readInputs() {
  for (auto &axis : gJoysticks) {
    axis.value = analogRead(axis.pin);
  }

  gShiftRegisterRaw = readShiftRegisterRaw();
  for (size_t i = 0; i < (sizeof(gShiftButtons) / sizeof(gShiftButtons[0])); ++i) {
    const bool rawHigh = (gShiftRegisterRaw & (1 << gShiftButtons[i].bitIndex)) != 0;
    gShiftButtons[i].pressed = !rawHigh;
  }

  const uint8_t directPins[] = {kPinL1, kPinR1, kPinL2, kPinR2};
  const uint32_t now = millis();
  for (size_t i = 0; i < (sizeof(directPins) / sizeof(directPins[0])); ++i) {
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
  tft.fillRoundRect(x, y, 72, 20, 5, bg);
  tft.drawRoundRect(x, y, 72, 20, 5, ILI9341_WHITE);
  tft.setTextColor(fg, bg);
  tft.setTextSize(1);
  tft.setCursor(x + 8, y + 6);
  tft.print(button.label);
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
  tft.setTextSize(2);
  tft.setCursor(12, 152);
  tft.print("74HC165");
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
      gDisplayedButtonStates[(sizeof(gShiftButtons) / sizeof(gShiftButtons[0])) + 3] != gDirectButtons[3].pressed) {
    gDisplayedDirectRawStates[3] = gDirectButtonRawStates[3];
    tft.fillRect(206, 31, 102, 8, ILI9341_DARKCYAN);
    tft.setTextColor(ILI9341_WHITE, ILI9341_DARKCYAN);
    tft.setTextSize(1);
    tft.setCursor(208, 31);
    tft.printf("R2 raw:%c st:%c",
               gDirectButtonRawStates[3] ? 'L' : 'H',
               gDirectButtons[3].pressed ? 'D' : 'U');
  }

  const int axisX[] = {12, 172, 12, 172};
  const int axisY[] = {54, 54, 108, 108};
  for (size_t i = 0; i < (sizeof(gJoysticks) / sizeof(gJoysticks[0])); ++i) {
    if (fullRedraw || abs(gJoysticks[i].value - gDisplayedJoystickValues[i]) >= kDashboardAxisRedrawThreshold) {
      gDisplayedJoystickValues[i] = gJoysticks[i].value;
      drawBar(axisX[i], axisY[i], gJoysticks[i].label, gJoysticks[i].value);
    }
  }

  if (fullRedraw || gShiftRegisterRaw != gDisplayedShiftRegisterRaw) {
    gDisplayedShiftRegisterRaw = gShiftRegisterRaw;
    tft.fillRect(202, 152, 92, 28, ILI9341_BLACK);
    tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
    tft.setTextSize(1);
    tft.setCursor(202, 152);
    tft.printf("0x%02X", gShiftRegisterRaw);
    tft.setCursor(202, 170);
    tft.print(bitBuffer);
  }

  const int shiftX[] = {10, 88, 166, 244, 10, 88, 166, 244};
  const int shiftY[] = {178, 178, 178, 178, 200, 200, 200, 200};
  const uint16_t shiftColor[] = {ILI9341_YELLOW, ILI9341_YELLOW, ILI9341_YELLOW, ILI9341_YELLOW,
                                 ILI9341_PINK, ILI9341_PINK, ILI9341_PINK, ILI9341_PINK};
  for (size_t i = 0; i < (sizeof(gShiftButtons) / sizeof(gShiftButtons[0])); ++i) {
    if (fullRedraw || gShiftButtons[i].pressed != gDisplayedButtonStates[i]) {
      gDisplayedButtonStates[i] = gShiftButtons[i].pressed;
      drawButtonBox(shiftX[i], shiftY[i], gShiftButtons[i], shiftColor[i]);
    }
  }

  const int directX[] = {10, 88, 166, 244};
  const int directY[] = {222, 222, 222, 222};
  const uint16_t directColor[] = {ILI9341_GREENYELLOW, ILI9341_GREENYELLOW, ILI9341_ORANGE, ILI9341_ORANGE};
  const size_t directOffset = sizeof(gShiftButtons) / sizeof(gShiftButtons[0]);
  for (size_t i = 0; i < (sizeof(gDirectButtons) / sizeof(gDirectButtons[0])); ++i) {
    if (fullRedraw || gDirectButtons[i].pressed != gDisplayedButtonStates[directOffset + i]) {
      gDisplayedButtonStates[directOffset + i] = gDirectButtons[i].pressed;
      drawButtonBox(directX[i], directY[i], gDirectButtons[i], directColor[i]);
    }
  }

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

void setup() {
  Serial.begin(115200);
  delay(400);
  randomSeed(analogRead(kPinLeftStickX));
  Serial.println();
  Serial.println("joy display demo booting...");
  logPinMap();

  setupSharedSpiChipSelects();
  setupBacklight();
  setupInputs();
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
  readInputs();
  setScreenMode(ScreenMode::InputTest);
  Serial.println("[lcd] display ready -> input dashboard");
}

void loop() {
  static uint32_t lastInputScanMs = 0;
  static uint32_t lastUiRefreshMs = 0;
  static uint32_t lastSerialSummaryMs = 0;
  static uint32_t lastSnakeStepMs = 0;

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

  if (now - lastSerialSummaryMs >= kSerialSummaryMs) {
    lastSerialSummaryMs = now;
    printPeriodicSummary();
  }
}
