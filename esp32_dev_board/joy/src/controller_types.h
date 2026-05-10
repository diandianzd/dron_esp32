#pragma once

namespace joy {

struct JoystickChannel {
  const char *label;
  unsigned char pin;
  int value;
  int previousLoggedValue;
};

struct ButtonState {
  const char *label;
  const char *screenLabel;
  unsigned char bitIndex;
  bool pressed;
  bool previousPressed;
};

struct ColorScene {
  unsigned short background;
  unsigned short accent;
  const char *label;
};

struct GridPoint {
  int x;
  int y;
};

enum class ScreenMode {
  InputTest,
  Snake,
  Mario,
};

enum class SnakeDirection {
  Up,
  Down,
  Left,
  Right,
};

}  // namespace joy
