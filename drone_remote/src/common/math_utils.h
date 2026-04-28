#pragma once

namespace app {
template <typename T>
constexpr T clampValue(T value, T minValue, T maxValue) {
  return value < minValue ? minValue : (value > maxValue ? maxValue : value);
}
}
