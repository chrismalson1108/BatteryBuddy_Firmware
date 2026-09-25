"""Pre-build guard: the files PlatformIO parses itself must be pure ASCII.

WHY THIS EXISTS. PlatformIO reads the partition CSV in its own
_parse_partitions() with a bare open(), so the file is decoded with the
interpreter's locale encoding. On Windows that is cp1252. A UTF-8 warning-sign
emoji ends in the byte 0x8F, which cp1252 does not define, and the build dies
during the LINK step with:

    *** [checkprogsize] UnicodeDecodeError : 'charmap' codec can't decode
        byte 0x8f in position 93: character maps to <undefined>

Three things make that failure expensive out of proportion to its cause:

  1. The traceback names checkprogsize, Action.py and main.py. It never names
     the CSV, so it reads as a broken toolchain or a corrupt PlatformIO
     install, and the obvious responses (reinstall the platform, clear the
     package cache, change Python) all fail.
  2. It fires AFTER a full clean compile and link succeed, so ~40 objects and
     8 archives build first and everything looks healthy right up to the end.
  3. It CANNOT BE REPRODUCED ON macOS OR LINUX, whose locale encoding is UTF-8.
     The author of the offending comment sees a green build. That is what
     happened on 2026-09-25: the file was written on a Mac and broke only the
     Windows build.

So the rule is not "prefer ASCII here", it is "non-ASCII here is a build
break on someone else's machine that your machine cannot show you". This
script turns it into an immediate, named failure on every platform.

Scope is deliberately narrow: ONLY the files PlatformIO's own Python parses.
C++ sources are read by the compiler, which is told the input is UTF-8, so the
comments in src/ may keep their arrows and degree signs.
"""

from pathlib import Path

Import("env")  # noqa: F821  (injected by PlatformIO)

PROJECT = Path(env.subst("$PROJECT_DIR"))  # noqa: F821

# The partition CSV is resolved from the board config rather than hardcoded, so
# renaming it in platformio.ini cannot silently drop it out of the check.
candidates = ["platformio.ini"]
partitions = env.BoardConfig().get("build.partitions", "")  # noqa: F821
if partitions.endswith(".csv"):
    candidates.append(partitions)

problems = []
for name in candidates:
    path = PROJECT / name
    if not path.is_file():
        continue
    raw = path.read_bytes()
    for lineno, line in enumerate(raw.split(b"\n"), start=1):
        bad = [b for b in line if b > 0x7F]
        if bad:
            shown = line.decode("utf-8", "replace").strip()
            problems.append(
                f"  {name}:{lineno}  bytes {' '.join(f'0x{b:02X}' for b in bad[:6])}"
                f"\n      {shown[:100]}"
            )

if problems:
    print("\ncheck_ascii.py: NON-ASCII IN A FILE PLATFORMIO PARSES ITSELF\n")
    print("\n".join(problems))
    print(
        "\nThese files are decoded with the locale encoding (cp1252 on Windows),"
        "\nnot UTF-8. Leaving this in builds fine here and fails on Windows at"
        "\nthe link step with a UnicodeDecodeError that names checkprogsize"
        "\ninstead of the file. Replace the character with ASCII:"
        "\n  warning emoji -> !!      em dash -> -      micro sign -> u"
        "\n  degree sign   -> deg     ohm sign -> Ohm\n"
    )
    Exit(1)  # noqa: F821
