"""The amplifier of the Heltec V4 (src/heltec_v4_fem.h), on the host.

Without its control lines the V4 sends through an amplifier that is still set to
receive: nodes heard it 45 to 80 dB too weakly. The program checks the pins and
the power; the other tests check that the firmware uses them, on the V4 only.
The program needs g++; without it that test is skipped.
"""

from __future__ import annotations

import configparser
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
GXX = shutil.which("g++")
MAIN = (ROOT / "src" / "main.cpp").read_text(encoding="utf-8")


def body(signature: str) -> str:
    """The text of a function of main.cpp, without comments."""
    start = MAIN.index(signature)
    return re.sub(r"//[^\n]*", "", MAIN[start:MAIN.index("\n}", start)])


class V4AmplifierTest(unittest.TestCase):
    @unittest.skipUnless(GXX, "g++ is not available")
    def test_pins_and_power(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "program"
            build = subprocess.run(
                [GXX, "-std=gnu++11", "-O1", "-Wall", "-Wextra",
                 "-I", str(ROOT / "tests" / "fem_host"), "-I", str(ROOT / "src"),
                 str(ROOT / "tests" / "fem_host" / "fem.cpp"), "-o", str(exe)],
                capture_output=True, text=True,
            )
            self.assertEqual(build.returncode, 0, build.stderr)
            result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=60)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_only_the_v4_build_has_it(self) -> None:
        ini = configparser.ConfigParser(interpolation=None, inline_comment_prefixes=(";",), strict=False)
        ini.read(ROOT / "platformio.ini", encoding="utf-8")
        having = [name for name in ini.sections()
                  if "RACELINK_FEM_HELTEC_V4" in ini.get(name, "build_flags", fallback="")]
        self.assertEqual(having, ["env:HeltecWiFiLoRa32V4-ESP32S3"])

    def test_the_amplifier_is_on_before_the_radio_starts(self) -> None:
        text = body("void transport_init()")
        self.assertIn("HeltecV4Fem::begin()", text)
        self.assertLess(text.index("HeltecV4Fem::begin()"), text.index("beginCommon"))

    def test_every_radio_start_uses_the_reduced_power(self) -> None:
        self.assertIn("HeltecV4Fem::radioPowerDbm(g_fem, c.tx_power_dbm)", body("phyFromRfConfig(const"))
        # Nobody else hands a power to the radio.
        self.assertEqual(re.findall(r"txPowerDbm\s*=", MAIN), ["txPowerDbm   ="])
        self.assertNotIn("setOutputPower", MAIN)

    def test_a_power_it_cannot_reach_is_refused(self) -> None:
        at = MAIN.index("RfConfigNvs::validate(newCfg)")
        self.assertIn("HeltecV4Fem::reachable(g_fem, newCfg.tx_power_dbm)", MAIN[at:at + 700])


if __name__ == "__main__":
    unittest.main()
