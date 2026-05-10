#include "game.h"

#include "display.h"
#include "input.h"
#include "state.h"

namespace joy {
namespace {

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
  tft.print("R1 back | CROSS restart");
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

}  // namespace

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

}  // namespace joy
