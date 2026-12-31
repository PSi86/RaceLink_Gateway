"""Guards for the clock that the gateway sends with every OPC_SYNC.

The nodes take the time of their effects from it. It has to be the complete
32-bit clock of this gateway, in every SYNC, together with the flag that says
so. A SYNC without the flag brings back the fault of 1.0: nodes that were
switched on at different times disagree by multiples of 4 h 39 min.
"""

from __future__ import annotations

import pathlib
import re
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
MAIN = (ROOT / "src" / "main.cpp").read_text(encoding="utf-8")


def _body(signature: str) -> str:
    start = MAIN.index(signature)
    return MAIN[start:MAIN.index("\n}\n", start)]


class SyncClockTests(unittest.TestCase):
    def setUp(self) -> None:
        self.send_sync = _body("static bool sendSync(")

    def test_all_four_bytes_of_one_reading_are_sent(self) -> None:
        self.assertEqual(self.send_sync.count("millis()"), 1)
        for field, shift in (("ts24_0", 0), ("ts24_1", 8), ("ts24_2", 16), ("turns", 24)):
            value = rf"\(uint8_t\)\(t >> {shift}\)" if shift else r"\(uint8_t\)\(t\)"
            self.assertRegex(self.send_sync, rf"p\.{field}\s*=\s*{value};")

    def test_every_sync_says_that_it_carries_the_whole_clock(self) -> None:
        self.assertRegex(self.send_sync, r"p\.flags\s*=\s*flags \| RaceLinkProto::SYNC_FLAG_TURNS;")
        # Nothing is cut off behind the time any more.
        self.assertNotRegex(self.send_sync, r"\bn\s*(-=|--)|--n")

    def test_sync_is_built_in_one_place_only(self) -> None:
        self.assertEqual(MAIN.count("P_Sync p{}"), 1)

    def test_published_firmware_starts_its_clock_at_zero(self) -> None:
        self.assertEqual(re.findall(r"#define RACELINK_CLOCK_START_MS (\S+)", MAIN), ["0UL"])
        self.assertNotIn("RACELINK_CLOCK_START_MS", (ROOT / "platformio.ini").read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
