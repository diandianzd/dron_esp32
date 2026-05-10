#pragma once

#include "controller_config.h"
#include "controller_types.h"

namespace joy {

extern SPIClass lcdSpi;
extern Adafruit_ILI9341 tft;

extern JoystickChannel gJoysticks[kJoystickCount];
extern ButtonState gShiftButtons[kShiftButtonCount];
extern ButtonState gDirectButtons[kDirectButtonCount];

extern uint8_t gShiftRegisterRaw;
extern ScreenMode gScreenMode;
extern bool gScreenModeInitialized;
extern bool gPrevR1PressedForMode;
extern SnakeDirection gSnakeDirection;
extern SnakeDirection gSnakePendingDirection;
extern GridPoint gSnakeBody[kSnakeCols * kSnakeRows];
extern size_t gSnakeLength;
extern GridPoint gSnakeFood;
extern bool gSnakeGameOver;
extern int gSnakeScore;
extern bool gDashboardForceRedraw;
extern bool gDisplayedAnyButtonPressed;
extern uint8_t gDisplayedShiftRegisterRaw;
extern int gDisplayedJoystickValues[kJoystickCount];
extern bool gDisplayedButtonStates[kShiftButtonCount + kDirectButtonCount];
extern bool gDisplayedDirectRawStates[kDirectButtonCount];
extern bool gDirectButtonRawStates[kDirectButtonCount];
extern uint32_t gDirectButtonLastChangeMs[kDirectButtonCount];

}  // namespace joy
