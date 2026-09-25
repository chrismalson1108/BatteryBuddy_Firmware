#!/usr/bin/env python3
"""Read the firmware version out of src/Version.h.

Emits GitHub Actions outputs (version, version_code, major/minor/patch), and
prints them to stderr so a failing run is readable without expanding the step.

!! IT PARSES THE HEADER RATHER THAN TAKING A TAG OR AN INPUT, because
src/Version.h is what the DEVICE reports over BLE. The app compares the
board's reported version against the published one, so if the published number
came from anywhere else the two could disagree - and the visible symptom would
be a board that offers itself an update it already has, forever.

The packing must match fwver::packed():  major<<16 | minor<<8 | patch.
"""

import os
import re
import sys
from pathlib import Path

HEADER = Path(__file__).resolve().parent.parent / "src" / "Version.h"


def read_version(text: str) -> tuple[int, int, int]:
    def one(name: str) -> int:
        # constexpr uint8_t kMajor = 0;
        m = re.search(rf"constexpr\s+uint8_t\s+{name}\s*=\s*(\d+)\s*;", text)
        if not m:
            raise SystemExit(
                f"release_version.py: could not find {name} in {HEADER}.\n"
                "The release pipeline reads the version from this header because "
                "it is what the device reports over BLE. Do not work around this "
                "by hardcoding a version in the workflow - the published number "
                "and the reported number would then be free to disagree."
            )
        return int(m.group(1))

    return one("kMajor"), one("kMinor"), one("kPatch")


def main() -> None:
    major, minor, patch = read_version(HEADER.read_text(encoding="utf-8"))
    for n, v in (("major", major), ("minor", minor), ("patch", patch)):
        if not 0 <= v <= 255:
            raise SystemExit(f"release_version.py: {n} is {v}, which does not fit a uint8_t")

    version = f"{major}.{minor}.{patch}"
    code = (major << 16) | (minor << 8) | patch

    print(f"release_version.py: {version} (code {code})", file=sys.stderr)
    out = [
        f"version={version}",
        f"version_code={code}",
        f"major={major}",
        f"minor={minor}",
        f"patch={patch}",
    ]
    print("\n".join(out))


if __name__ == "__main__":
    main()
