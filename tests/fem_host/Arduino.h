// The few Arduino calls heltec_v4_fem.h needs, on a simulated Heltec V4.
#pragma once
#include <cstdint>

constexpr int LOW = 0;
constexpr int HIGH = 1;
constexpr int INPUT = 1;
constexpr int OUTPUT = 3;

struct Board {
  bool enablePullUp = false;    // KCT8103L pulls its enable pin up, GC1109 pulls it down
  uint32_t now = 0;
  uint32_t poweredAt = 0;
  uint32_t releasedAt = 0;      // since when GPIO2 is an input
  int mode[49] = {};
  int level[49] = {};
};
extern Board board;

inline void delay(uint32_t ms) { board.now += ms; }
inline void pinMode(int pin, int mode) {
  board.mode[pin] = mode;
  if (pin == 2 && mode == INPUT) board.releasedAt = board.now;
}
inline void digitalWrite(int pin, int level) {
  if (pin == 7 && level == HIGH && board.level[7] == LOW) board.poweredAt = board.now;
  board.level[pin] = level;
}
inline bool driven(int pin, int level) { return board.mode[pin] == OUTPUT && board.level[pin] == level; }
inline int digitalRead(int pin) {
  // Without supply, or before the level has settled, the enable pin reads low.
  const bool settled = driven(7, HIGH) && board.now > board.poweredAt && board.now > board.releasedAt;
  return pin == 2 && settled && board.enablePullUp ? HIGH : LOW;
}
