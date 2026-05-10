#include "game.h"

#include "display.h"
#include "input.h"
#include "state.h"

namespace joy {
namespace {

constexpr int kMarioHudHeight = 16;
constexpr int kMarioVisibleCols = 20;
constexpr int kMarioVisibleRows = 14;
constexpr int kMarioWorldCols = 72;
constexpr int kMarioCellSize = 16;
constexpr int kMarioPlayerWidth = 12;
constexpr int kMarioPlayerHeight = 14;
constexpr int kMarioMoveSpeedPx = 4;
constexpr int kMarioJumpVelocity = -11;
constexpr int kMarioGravity = 1;
constexpr int kMarioMaxFallSpeed = 8;
constexpr int kMarioGoalCol = 66;

struct MarioCoin {
  int x;
  int y;
};

struct MarioEnemy {
  int leftPx;
  int rightPx;
  int y;
};

struct MarioState {
  int playerX;
  int playerY;
  int velocityY;
  int cameraX;
  int score;
  int frame;
  bool onGround;
  bool gameOver;
  bool won;
  bool prevJumpPressed;
};

MarioState gMario = {};
int gMarioRenderedScore = -1;
GFXcanvas16 *gMarioCanvas = nullptr;

constexpr MarioCoin kMarioCoins[] = {
    {8, 8}, {12, 8}, {18, 9}, {26, 7}, {30, 7}, {37, 8}, {44, 9}, {52, 8}, {60, 7},
};

constexpr MarioEnemy kMarioEnemies[] = {
    {14 * kMarioCellSize, 18 * kMarioCellSize, 12},
    {32 * kMarioCellSize, 36 * kMarioCellSize, 12},
    {47 * kMarioCellSize, 52 * kMarioCellSize, 12},
};

bool gMarioCoinsCollected[sizeof(kMarioCoins) / sizeof(kMarioCoins[0])] = {};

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
  tft.print("R1 next | CROSS restart");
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

bool isMarioGapColumn(int worldCol) {
  return (worldCol >= 16 && worldCol <= 18) ||
         (worldCol >= 39 && worldCol <= 41) ||
         (worldCol >= 57 && worldCol <= 58);
}

bool isMarioPipeCell(int worldCol, int worldRow) {
  return ((worldCol == 10 || worldCol == 11) && worldRow >= 11) ||
         ((worldCol == 22 || worldCol == 23) && worldRow >= 10) ||
         ((worldCol == 43 || worldCol == 44) && worldRow >= 11) ||
         ((worldCol == 54 || worldCol == 55) && worldRow >= 9);
}

bool isMarioBrickCell(int worldCol, int worldRow) {
  return ((worldCol >= 7 && worldCol <= 9) && worldRow == 9) ||
         ((worldCol >= 26 && worldCol <= 30) && worldRow == 8) ||
         ((worldCol >= 35 && worldCol <= 37) && worldRow == 9) ||
         ((worldCol >= 50 && worldCol <= 53) && worldRow == 8);
}

bool isMarioCastleCell(int worldCol, int worldRow) {
  if (worldCol < 68 || worldCol > 71) {
    return false;
  }
  return worldRow >= 9 || (worldCol == 69 && worldRow == 8);
}

bool isMarioSolidCell(int worldCol, int worldRow) {
  if (worldCol < 0 || worldCol >= kMarioWorldCols || worldRow < 0 || worldRow >= kMarioVisibleRows) {
    return false;
  }

  const bool ground = (worldRow == (kMarioVisibleRows - 1)) && !isMarioGapColumn(worldCol);
  return ground || isMarioPipeCell(worldCol, worldRow) || isMarioBrickCell(worldCol, worldRow) ||
         isMarioCastleCell(worldCol, worldRow);
}

bool rectHitsMarioSolid(int x, int y) {
  const int left = x / kMarioCellSize;
  const int right = (x + kMarioPlayerWidth - 1) / kMarioCellSize;
  const int top = y / kMarioCellSize;
  const int bottom = (y + kMarioPlayerHeight - 1) / kMarioCellSize;

  for (int row = top; row <= bottom; ++row) {
    for (int col = left; col <= right; ++col) {
      if (isMarioSolidCell(col, row)) {
        return true;
      }
    }
  }
  return false;
}

int marioEnemyX(size_t index) {
  const MarioEnemy &enemy = kMarioEnemies[index];
  const int span = enemy.rightPx - enemy.leftPx;
  const int cycle = span == 0 ? 1 : (span * 2);
  const int offset = cycle == 0 ? 0 : (gMario.frame * 3) % cycle;
  return enemy.leftPx + (offset <= span ? offset : (cycle - offset));
}

bool rectHitsMarioEnemy(int x, int y) {
  for (size_t i = 0; i < (sizeof(kMarioEnemies) / sizeof(kMarioEnemies[0])); ++i) {
    const int enemyX = marioEnemyX(i);
    const int enemyY = (kMarioEnemies[i].y * kMarioCellSize) - 12;
    const bool overlapX = (x < (enemyX + 14)) && ((x + kMarioPlayerWidth) > enemyX);
    const bool overlapY = (y < (enemyY + 12)) && ((y + kMarioPlayerHeight) > enemyY);
    if (overlapX && overlapY) {
      return true;
    }
  }
  return false;
}

void collectMarioCoins() {
  const int centerX = gMario.playerX + (kMarioPlayerWidth / 2);
  const int centerY = gMario.playerY + (kMarioPlayerHeight / 2);
  const int cellX = centerX / kMarioCellSize;
  const int cellY = centerY / kMarioCellSize;

  for (size_t i = 0; i < (sizeof(kMarioCoins) / sizeof(kMarioCoins[0])); ++i) {
    if (!gMarioCoinsCollected[i] && kMarioCoins[i].x == cellX && kMarioCoins[i].y == cellY) {
      gMarioCoinsCollected[i] = true;
      gMario.score += 100;
      Serial.printf("[mario] coin score=%d\n", gMario.score);
    }
  }
}

void drawMarioOverlay() {
  GFXcanvas16 &gfx = *gMarioCanvas;
  gfx.fillRect(50, 72, 220, 84, ILI9341_NAVY);
  gfx.drawRect(50, 72, 220, 84, ILI9341_WHITE);
  gfx.setTextColor(ILI9341_WHITE, ILI9341_NAVY);
  gfx.setTextSize(2);
  gfx.setCursor(82, 86);
  gfx.print(gMario.won ? "COURSE CLEAR" : "MARIO RUN");
  if (gMario.gameOver) {
    gfx.setCursor(94, 108);
    gfx.print("GAME OVER");
  }
  gfx.setTextSize(1);
  gfx.setCursor(84, 128);
  gfx.print("Score: ");
  gfx.print(gMario.score);
  gfx.setCursor(74, 142);
  gfx.print("LEFT/RIGHT move  X jump  R1 next");
}

void drawMarioHud() {
  GFXcanvas16 &gfx = *gMarioCanvas;
  gfx.fillRect(0, 0, gfx.width(), kMarioHudHeight, ILI9341_NAVY);
  gfx.setTextColor(ILI9341_WHITE, ILI9341_NAVY);
  gfx.setTextSize(1);
  gfx.setCursor(4, 4);
  gfx.print("MARIO ");
  gfx.print(gMario.score);
  gfx.setCursor(92, 4);
  gfx.print("X jump  R1 next");
  gMarioRenderedScore = gMario.score;
}

void drawMarioWorldCell(int worldCol, int worldRow, int cameraX) {
  GFXcanvas16 &gfx = *gMarioCanvas;
  const int screenX = (worldCol * kMarioCellSize) - cameraX;
  const int screenY = kMarioHudHeight + (worldRow * kMarioCellSize);
  if (screenX <= -kMarioCellSize || screenX >= gfx.width()) {
    return;
  }

  gfx.fillRect(screenX, screenY, kMarioCellSize, kMarioCellSize, ILI9341_CYAN);

  if (worldRow == (kMarioVisibleRows - 1) && !isMarioGapColumn(worldCol)) {
    gfx.fillRect(screenX, screenY, kMarioCellSize, kMarioCellSize, ILI9341_GREEN);
  }
  if (isMarioPipeCell(worldCol, worldRow)) {
    gfx.fillRect(screenX + 1, screenY + 1, kMarioCellSize - 2, kMarioCellSize - 2, ILI9341_DARKGREEN);
  }
  if (isMarioBrickCell(worldCol, worldRow)) {
    gfx.fillRect(screenX + 1, screenY + 1, kMarioCellSize - 2, kMarioCellSize - 2, ILI9341_ORANGE);
    gfx.drawRect(screenX + 1, screenY + 1, kMarioCellSize - 2, kMarioCellSize - 2, ILI9341_MAROON);
  }
  if (isMarioCastleCell(worldCol, worldRow)) {
    gfx.fillRect(screenX, screenY, kMarioCellSize, kMarioCellSize, ILI9341_LIGHTGREY);
  }
  if (worldCol == kMarioGoalCol && worldRow >= 4 && worldRow <= 12) {
    gfx.drawFastVLine(screenX + 3, screenY, kMarioCellSize, ILI9341_WHITE);
  }
  if (worldCol == kMarioGoalCol && worldRow == 4) {
    gfx.fillTriangle(screenX + 4, screenY + 2, screenX + 12, screenY + 6, screenX + 4, screenY + 10,
                     ILI9341_RED);
  }
}

void drawMarioCoins(int cameraX) {
  GFXcanvas16 &gfx = *gMarioCanvas;
  for (size_t i = 0; i < (sizeof(kMarioCoins) / sizeof(kMarioCoins[0])); ++i) {
    if (gMarioCoinsCollected[i]) {
      continue;
    }
    const int screenX = (kMarioCoins[i].x * kMarioCellSize) - cameraX + 4;
    const int screenY = kMarioHudHeight + (kMarioCoins[i].y * kMarioCellSize) + 4;
    if (screenX >= -8 && screenX < gfx.width() && screenY >= kMarioHudHeight && screenY < gfx.height()) {
      gfx.fillCircle(screenX, screenY, 4, ILI9341_YELLOW);
    }
  }
}

void drawMarioEnemies(int cameraX) {
  GFXcanvas16 &gfx = *gMarioCanvas;
  for (size_t i = 0; i < (sizeof(kMarioEnemies) / sizeof(kMarioEnemies[0])); ++i) {
    const int enemyScreenX = marioEnemyX(i) - cameraX;
    const int enemyScreenY = kMarioHudHeight + (kMarioEnemies[i].y * kMarioCellSize) - 12;
    if (enemyScreenX > -16 && enemyScreenX < gfx.width()) {
      gfx.fillRoundRect(enemyScreenX, enemyScreenY, 14, 12, 3, ILI9341_MAROON);
      gfx.drawFastHLine(enemyScreenX + 3, enemyScreenY + 10, 8, ILI9341_BLACK);
    }
  }
}

void drawMarioPlayer(int cameraX) {
  GFXcanvas16 &gfx = *gMarioCanvas;
  const int playerScreenX = gMario.playerX - cameraX;
  const int playerScreenY = kMarioHudHeight + gMario.playerY;
  gfx.fillRect(playerScreenX + 2, playerScreenY + 4, 8, 10, ILI9341_RED);
  gfx.fillRect(playerScreenX + 1, playerScreenY, 10, 5, ILI9341_BLUE);
  gfx.drawFastHLine(playerScreenX + 2, playerScreenY + 4, 8, ILI9341_WHITE);
}

void presentMarioFrame() {
  if (gMarioCanvas == nullptr) {
    return;
  }
  tft.drawRGBBitmap(0, 0, gMarioCanvas->getBuffer(), gMarioCanvas->width(), gMarioCanvas->height());
}

void drawMarioScene() {
  if (gMarioCanvas == nullptr) {
    return;
  }

  gMarioCanvas->fillScreen(ILI9341_CYAN);
  drawMarioHud();

  const int cameraCol = gMario.cameraX / kMarioCellSize;
  const int maxVisibleCol = cameraCol + kMarioVisibleCols + 1;

  for (int col = cameraCol; col <= maxVisibleCol; ++col) {
    for (int row = 0; row < kMarioVisibleRows; ++row) {
      drawMarioWorldCell(col, row, gMario.cameraX);
    }
  }

  drawMarioCoins(gMario.cameraX);
  drawMarioEnemies(gMario.cameraX);
  drawMarioPlayer(gMario.cameraX);

  if (gMario.gameOver || gMario.won) {
    drawMarioOverlay();
  }

  presentMarioFrame();
}

void initMarioGame() {
  if (gMarioCanvas == nullptr) {
    gMarioCanvas = new GFXcanvas16(tft.width(), tft.height());
  }

  gMario = {
      16,
      ((kMarioVisibleRows - 1) * kMarioCellSize) - kMarioPlayerHeight,
      0,
      0,
      0,
      0,
      true,
      false,
      false,
      false,
  };

  for (size_t i = 0; i < (sizeof(gMarioCoinsCollected) / sizeof(gMarioCoinsCollected[0])); ++i) {
    gMarioCoinsCollected[i] = false;
  }

  drawMarioScene();
  Serial.println("[mario] started");
}

ScreenMode nextScreenMode(ScreenMode current) {
  switch (current) {
    case ScreenMode::InputTest: return ScreenMode::Snake;
    case ScreenMode::Snake:     return ScreenMode::Mario;
    case ScreenMode::Mario:     return ScreenMode::InputTest;
  }
  return ScreenMode::InputTest;
}

}  // namespace

void setScreenMode(ScreenMode mode) {
  if (gScreenModeInitialized && gScreenMode == mode) {
    return;
  }

  gScreenModeInitialized = true;
  gScreenMode = mode;
  switch (gScreenMode) {
    case ScreenMode::InputTest:
      drawDashboardFrame();
      updateInputDashboard();
      Serial.println("[mode] input test");
      break;
    case ScreenMode::Snake:
      initSnakeGame();
      Serial.println("[mode] snake");
      break;
    case ScreenMode::Mario:
      initMarioGame();
      Serial.println("[mode] mario");
      break;
  }
}

void handleModeToggle() {
  const bool r1Pressed = gDirectButtons[1].pressed;
  if (r1Pressed && !gPrevR1PressedForMode) {
    setScreenMode(nextScreenMode(gScreenMode));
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

void stepMarioGame() {
  const bool jumpPressed = gShiftButtons[4].pressed;
  if (gMario.gameOver || gMario.won) {
    if (jumpPressed && !gMario.prevJumpPressed) {
      initMarioGame();
    }
    gMario.prevJumpPressed = jumpPressed;
    return;
  }

  int moveX = 0;
  if (gShiftButtons[2].pressed) {
    moveX -= kMarioMoveSpeedPx;
  }
  if (gShiftButtons[3].pressed) {
    moveX += kMarioMoveSpeedPx;
  }

  if (jumpPressed && !gMario.prevJumpPressed && gMario.onGround) {
    gMario.velocityY = kMarioJumpVelocity;
    gMario.onGround = false;
  }
  gMario.prevJumpPressed = jumpPressed;

  while (moveX != 0) {
    const int step = moveX > 0 ? 1 : -1;
    if (!rectHitsMarioSolid(gMario.playerX + step, gMario.playerY)) {
      gMario.playerX += step;
    }
    moveX -= step;
  }

  gMario.velocityY = constrain(gMario.velocityY + kMarioGravity, kMarioJumpVelocity, kMarioMaxFallSpeed);
  gMario.onGround = false;
  int verticalMove = gMario.velocityY;
  while (verticalMove != 0) {
    const int step = verticalMove > 0 ? 1 : -1;
    if (!rectHitsMarioSolid(gMario.playerX, gMario.playerY + step)) {
      gMario.playerY += step;
    } else {
      if (step > 0) {
        gMario.onGround = true;
      }
      gMario.velocityY = 0;
      break;
    }
    verticalMove -= step;
  }

  if (gMario.playerY > (kMarioVisibleRows * kMarioCellSize)) {
    gMario.gameOver = true;
    Serial.println("[mario] fell");
  }

  if (rectHitsMarioEnemy(gMario.playerX, gMario.playerY)) {
    gMario.gameOver = true;
    Serial.println("[mario] hit enemy");
  }

  collectMarioCoins();

  if ((gMario.playerX / kMarioCellSize) >= kMarioGoalCol) {
    gMario.won = true;
    gMario.score += 500;
    Serial.printf("[mario] clear score=%d\n", gMario.score);
  }

  const int maxCamera = (kMarioWorldCols * kMarioCellSize) - (kMarioVisibleCols * kMarioCellSize);
  gMario.cameraX = constrain(gMario.playerX - 96, 0, maxCamera);
  ++gMario.frame;
  drawMarioScene();
}

}  // namespace joy
