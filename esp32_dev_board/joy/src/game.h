#pragma once

#include "controller_types.h"

namespace joy {

void setScreenMode(ScreenMode mode);
void handleModeToggle();
void updateSnakeDirectionFromInputs();
void stepSnakeGame();
void stepMarioGame();

}  // namespace joy
