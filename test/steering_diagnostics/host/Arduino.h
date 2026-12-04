#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

using std::max;
using std::min;
using TickType_t = uint32_t;
using portMUX_TYPE = int;
#define portMUX_INITIALIZER_UNLOCKED 0
inline void portENTER_CRITICAL(portMUX_TYPE*) {}
inline void portEXIT_CRITICAL(portMUX_TYPE*) {}
template <class T> T constrain(T value, T low, T high) {
  return std::max(low, std::min(value, high));
}
