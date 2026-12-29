// HeltecV4Fem (src/heltec_v4_fem.h): which amplifier is found, how its pins are
// left, and what the radio chip has to send. Run by tests/test_v4_amplifier.py;
// exit code 1 on a failed check.
#include <Arduino.h>
#include <heltec_v4_fem.h>

#include <cstdio>
#include <initializer_list>

Board board;

namespace {

int g_failures = 0;

void check(bool ok, const char* what) {
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    ++g_failures;
  }
}

HeltecV4Fem::Chip start(bool enablePullUp, bool afterRestart = false) {
  board = Board();
  board.enablePullUp = enablePullUp;
  if (afterRestart) board.level[2] = HIGH;  // left over from the run before
  return HeltecV4Fem::begin();
}

}  // namespace

int main() {
  using HeltecV4Fem::Chip;

  for (bool again : {false, true}) {
    check(start(true, again) == Chip::Kct8103l, "V4.3 is recognised");
    check(driven(7, HIGH) && driven(2, HIGH), "V4.3: supplied and enabled");
    check(driven(5, HIGH), "V4.3: CTX high, or it stays in receive while sending");
    check(board.mode[46] != OUTPUT, "V4.3: GPIO46 is not connected and left alone");

    check(start(false, again) == Chip::Gc1109, "V4.2 is recognised");
    check(driven(7, HIGH) && driven(2, HIGH), "V4.2: supplied and enabled");
    check(driven(46, HIGH), "V4.2: CPS high, or it sends past the amplifier");
    check(board.mode[5] != OUTPUT, "V4.2: GPIO5 is not connected and left alone");
  }

  // The setting is the power at the antenna.
  check(HeltecV4Fem::radioPowerDbm(Chip::Kct8103l, 14) == 0, "V4.3: 14 dBm at the antenna");
  check(HeltecV4Fem::radioPowerDbm(Chip::Gc1109, 14) == 3, "V4.2: 14 dBm at the antenna");
  check(HeltecV4Fem::radioPowerDbm(Chip::None, 14) == 14, "without an amplifier nothing changes");

  for (Chip chip : {Chip::None, Chip::Gc1109, Chip::Kct8103l}) {
    for (int want = -9; want <= 22; ++want) {
      const int radio = HeltecV4Fem::radioPowerDbm(chip, (int8_t)want);
      const int antenna = radio + HeltecV4Fem::gainDb(chip);
      check(radio >= -9 && radio <= 22, "the radio chip can do it");
      check(HeltecV4Fem::reachable(chip, (int8_t)want) == (antenna == want), "reachable tells the truth");
      if (HeltecV4Fem::reachable(chip, (int8_t)want)) check(antenna <= want, "never more than was set");
    }
  }
  check(HeltecV4Fem::reachable(Chip::Kct8103l, 5) && !HeltecV4Fem::reachable(Chip::Kct8103l, 4), "V4.3 starts at 5 dBm");
  check(HeltecV4Fem::reachable(Chip::None, -9), "a V3 keeps its whole range");

  if (g_failures == 0) std::printf("OK\n");
  return g_failures ? 1 : 0;
}
