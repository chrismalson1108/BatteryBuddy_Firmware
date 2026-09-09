"""Pre-build patch for third-party libraries.

The teddokano temperature-sensor libraries declare
`enum mode { COMPARATOR, INTERRUPT }` in several headers
(TempSensors_NXP_Arduino/src/TempSensor.h, and I2C_device_Arduino/src/test_LM75B.h,
which ships in `src/` so PlatformIO compiles it too).

On the ESP32 (xtensa) toolchain <Arduino.h> transitively pulls in
xtensa/config/specreg.h, which does `#define INTERRUPT 226`. That macro rewrites
the enumerator and the header fails to compile
("expected unqualified-id before numeric constant").

Fix: drop the two colliding xtensa register-name macros immediately before each
`enum mode {`. Nothing in this firmware's build uses those register macros.

Runs on every `pio run` via `extra_scripts` in platformio.ini. The edit is
idempotent (guard string) and only touches the downloaded copies under
.pio/libdeps, which is git-ignored - so teammates get it on their first build.
"""

from pathlib import Path

Import("env")  # noqa: F821  (injected by PlatformIO)

LIBDEPS = Path(env.subst("$PROJECT_LIBDEPS_DIR")) / env.subst("$PIOENV")  # noqa: F821

GUARD = "/* batterybuddy: dropped xtensa INTERRUPT/COMPARATOR macros */"
NEEDLE = "\tenum mode {"
SHIM = GUARD + "\n#undef COMPARATOR\n#undef INTERRUPT\n" + NEEDLE

patched = []
for lib in ("TempSensors_NXP_Arduino", "I2C_device_Arduino"):
    src = LIBDEPS / lib / "src"
    if not src.is_dir():
        continue
    for header in src.rglob("*.h"):
        text = header.read_text(encoding="utf-8")
        if GUARD in text or NEEDLE not in text:
            continue
        header.write_text(text.replace(NEEDLE, SHIM), encoding="utf-8")
        patched.append(f"{lib}/src/{header.name}")

if patched:
    print("patch_deps.py: patched xtensa INTERRUPT macro clash in " + ", ".join(patched))
