from __future__ import annotations

import json
import shutil
import unittest
from pathlib import Path

from scripts.bump_release_version import bump_release_version, render_header


class BumpReleaseVersionTests(unittest.TestCase):
    def setUp(self) -> None:
        self.workspace = Path(__file__).resolve().parent / ".tmp"
        self.workspace.mkdir(exist_ok=True)

    def tearDown(self) -> None:
        shutil.rmtree(self.workspace, ignore_errors=True)

    def _write_version_file(self, directory: Path, version: str) -> Path:
        directory.mkdir(parents=True, exist_ok=True)
        version_file = directory / "version.json"
        version_file.write_text(
            json.dumps({"version": version}, indent=2) + "\n",
            encoding="utf-8",
        )
        return version_file

    @staticmethod
    def _bump(version_file, version: str) -> str:
        return bump_release_version(
            version_file=version_file, header_file=version_file.with_name("version.h"), version=version)

    def test_accepts_explicit_semver(self) -> None:
        version_file = self._write_version_file(self.workspace / "explicit", "0.1.0")

        version = self._bump(version_file, "1.2.3")

        self.assertEqual(version, "1.2.3")
        self.assertEqual(
            json.loads(version_file.read_text(encoding="utf-8"))["version"],
            "1.2.3",
        )

    def test_normalizes_v_prefix(self) -> None:
        version_file = self._write_version_file(self.workspace / "prefixed", "0.1.0")

        version = self._bump(version_file, "v2.0.1")

        self.assertEqual(version, "2.0.1")
        self.assertEqual(
            json.loads(version_file.read_text(encoding="utf-8"))["version"],
            "2.0.1",
        )

    def test_increments_patch_when_version_is_omitted(self) -> None:
        version_file = self._write_version_file(self.workspace / "implicit", "3.4.5")

        version = self._bump(version_file, "")

        self.assertEqual(version, "3.4.6")
        self.assertEqual(
            json.loads(version_file.read_text(encoding="utf-8"))["version"],
            "3.4.6",
        )

    def test_rejects_invalid_explicit_version(self) -> None:
        version_file = self._write_version_file(self.workspace / "invalid", "0.1.0")

        with self.assertRaises(ValueError):
            self._bump(version_file, "invalid")

    def test_header_carries_the_same_version(self) -> None:
        version_file = self._write_version_file(self.workspace / "header", "0.1.9")
        self._bump(version_file, "1.2.3-rc1")
        header = version_file.with_name("version.h").read_text(encoding="utf-8")
        self.assertIn('#define RACELINK_VERSION "1.2.3-rc1"\n', header)
        for line in ("_MAJOR 1", "_MINOR 2", "_PATCH 3"):
            self.assertIn(f"#define RACELINK_VERSION{line}\n", header)

    def test_version_that_no_device_can_report_changes_nothing(self) -> None:
        version_file = self._write_version_file(self.workspace / "header", "0.1.9")
        before = version_file.read_bytes()
        for version in ("8.0.0", "1.32.0", "1.0.256"):
            with self.assertRaisesRegex(ValueError, "does not fit"):
                self._bump(version_file, version)
        self.assertEqual(version_file.read_bytes(), before)

    def test_committed_header_belongs_to_version_json(self) -> None:
        root = Path(__file__).resolve().parents[1]
        version = json.loads((root / "version.json").read_text(encoding="utf-8"))["version"]
        self.assertEqual((root / "src/racelink_version.h").read_text(encoding="utf-8"), render_header(version))

    def test_release_commits_the_header(self) -> None:
        workflow = (Path(__file__).resolve().parents[1] / ".github" / "workflows" / "release.yml").read_text(encoding="utf-8")
        self.assertIn("git add version.json src/racelink_version.h\n", workflow)


if __name__ == "__main__":
    unittest.main()
