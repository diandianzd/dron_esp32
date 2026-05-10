#include "state.h"

namespace joy {

SPIClass lcdSpi(FSPI);
Adafruit_ILI9341 tft(&lcdSpi, kPinLcdDc, kPinLcdCs, kPinLcdRst);

JoystickChannel gJoysticks[kJoystickCount] = {
    {"LX", kPinLeftStickX, 0, -10000},
    {"LY", kPinLeftStickY, 0, -10000},
    {"RX", kPinRightStickX, 0, -10000},
    {"RY", kPinRightStickY, 0, -10000},
};

ButtonState gShiftButtons[kShiftButtonCount] = {
    {"UP", "UP", 0, false, false},
    {"DOWN", "DN", 1, false, false},
    {"LEFT", "LT", 2, false, false},
    {"RIGHT", "RT", 3, false, false},
    {"CROSS", "X", 4, false, false},
    {"CIRCLE", "O", 5, false, false},
    {"SQUARE", "SQ", 6, false, false},
    {"TRIANGLE", "TRI", 7, false, false},
};

ButtonState gDirectButtons[kDirectButtonCount] = {
    {"L1", "L1", 0, false, false},
    {"R1", "R1", 0, false, false},
    {"L2", "L2", 0, false, false},
    {"R2", "R2", 0, false, false},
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
int gDisplayedJoystickValues[kJoystickCount] = {-10000, -10000, -10000, -10000};
bool gDisplayedButtonStates[kShiftButtonCount + kDirectButtonCount] = {};
bool gDisplayedDirectRawStates[kDirectButtonCount] = {};
bool gDirectButtonRawStates[kDirectButtonCount] = {};
uint32_t gDirectButtonLastChangeMs[kDirectButtonCount] = {};

}  // namespace joy
