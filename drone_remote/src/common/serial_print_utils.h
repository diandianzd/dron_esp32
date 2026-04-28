#pragma once

#include <Arduino.h>

namespace app {
template <typename T>
inline void printNumericArray(Stream &stream, const T *values, size_t count) {
  stream.print("[");
  for (size_t i = 0; i < count; ++i) {
    if (i != 0) {
      stream.print(",");
    }
    stream.print(static_cast<long>(values[i]));
  }
  stream.print("]");
}
}
