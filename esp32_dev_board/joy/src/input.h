#pragma once

#include "controller_config.h"

namespace joy {

bool anyButtonPressed();
void formatShiftBits(char *buffer, size_t bufferSize, uint8_t value);
int valueToPercent(int value);
void logPinMap();
void setupInputs();
void readInputs();
void printPeriodicSummary();

}  // namespace joy
