#include <Arduino.h>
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
constexpr uint8_t kPinTouchCs = 38;
constexpr uint8_t kPinSdCs = 8;

constexpr uint16_t kBannerHeight = 48;
constexpr uint32_t kFrameIntervalMs = 1400;
constexpr size_t kColorCount = 6;

SPIClass lcdSpi(FSPI);
Adafruit_ILI9341 tft(&lcdSpi, kPinLcdCs, kPinLcdDc, kPinLcdRst);

struct ColorScene {
  uint16_t background;
  uint16_t accent;
  const char *label;
};

const ColorScene kScenes[kColorCount] = {
    {ILI9341_RED, ILI9341_WHITE, "RED"},
    {ILI9341_GREEN, ILI9341_BLACK, "GREEN"},
    {ILI9341_BLUE, ILI9341_WHITE, "BLUE"},
    {ILI9341_YELLOW, ILI9341_BLACK, "YELLOW"},
    {ILI9341_CYAN, ILI9341_BLACK, "CYAN"},
    {ILI9341_MAGENTA, ILI9341_WHITE, "MAGENTA"},
};

void setupSharedSpiChipSelects() {
  pinMode(kPinTouchCs, OUTPUT);
  pinMode(kPinSdCs, OUTPUT);
  digitalWrite(kPinTouchCs, HIGH);
  digitalWrite(kPinSdCs, HIGH);
}

void setupBacklight() {
  pinMode(kPinLcdBacklight, OUTPUT);
  digitalWrite(kPinLcdBacklight, HIGH);
}

void drawScene(const ColorScene &scene, uint8_t sceneIndex) {
  tft.fillScreen(scene.background);

  tft.fillRoundRect(12, 12, tft.width() - 24, kBannerHeight, 12, ILI9341_BLACK);
  tft.drawRoundRect(12, 12, tft.width() - 24, kBannerHeight, 12, scene.accent);

  tft.setTextColor(scene.accent);
  tft.setTextSize(2);
  tft.setCursor(24, 28);
  tft.print("JOY SCREEN DEMO");

  const int stripeTop = 80;
  const int stripeHeight = 120;
  const int stripeWidth = tft.width() / 4;
  const uint16_t stripes[4] = {
      scene.accent,
      static_cast<uint16_t>(scene.background ^ 0xFFFF),
      ILI9341_WHITE,
      ILI9341_BLACK,
  };

  for (int i = 0; i < 4; ++i) {
    tft.fillRect(i * stripeWidth, stripeTop, stripeWidth, stripeHeight, stripes[i]);
  }

  tft.drawRect(0, stripeTop, tft.width(), stripeHeight, scene.accent);

  tft.fillRoundRect(28, 214, tft.width() - 56, 22, 10, scene.accent);
  tft.setTextColor(scene.background);
  tft.setTextSize(2);
  tft.setCursor(36, 218);
  tft.print("COLOR: ");
  tft.print(scene.label);

  tft.setTextColor(scene.accent);
  tft.setTextSize(1);
  tft.setCursor(18, tft.height() - 14);
  tft.print("scene ");
  tft.print(sceneIndex + 1);
  tft.print(" / ");
  tft.print(kColorCount);
}
}  // namespace

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("joy display demo booting...");

  setupSharedSpiChipSelects();
  setupBacklight();

  lcdSpi.begin(kPinLcdSck, kPinLcdMiso, kPinLcdMosi, kPinLcdCs);
  tft.begin();
  tft.setRotation(1);

  drawScene(kScenes[0], 0);
  Serial.println("display ready");
}

void loop() {
  static uint32_t lastSwitchMs = 0;
  static uint8_t sceneIndex = 0;

  const uint32_t now = millis();
  if (now - lastSwitchMs < kFrameIntervalMs) {
    return;
  }

  lastSwitchMs = now;
  sceneIndex = (sceneIndex + 1) % kColorCount;
  drawScene(kScenes[sceneIndex], sceneIndex);
}
