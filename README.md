# Senior Design 2336 - Battery Buddy

ESP32 firmware, built with PlatformIO + the Arduino framework.

## Repo layout

```
platformio.ini     one env (batterybuddy)
lib/
  Log/             tiny variadic Serial logger
src/
  main.cpp         entry point + config constants  (skeleton)
docs/              (empty)
```

Pins and config are `constexpr` at the top of [`src/main.cpp`](src/main.cpp) - edit those first.

## Build

```bash
pio run              # build
pio run -t upload    # flash
pio device monitor   # serial console
```

The flash / monitor port is auto-detected - just have one ESP plugged in. With
multiple serial devices attached, pass `--upload-port COMx` / `-p COMx` or set
`upload_port` / `monitor_port` in `platformio.ini`.

**Scaffold status:** `main.cpp` is a stub - it just blinks the onboard LED and
logs on boot.

## Building locally

```bash
python3 -m venv /tmp/pioenv && /tmp/pioenv/bin/pip install platformio
/tmp/pioenv/bin/pio run -e batterybuddy
```

⚠️ **Do this before pushing firmware.** Homebrew's Python refuses a global
`pip install` (PEP 668), so PlatformIO goes in a venv — that one line is the
whole reason two builds were merged broken and found by CI five minutes later.
A local build is seven seconds and catches everything the host vectors and the
pre-build guards structurally cannot: ambiguous types, redefinitions,
declaration order, and anything else that needs a real compiler.

The guards catch what a compiler would not say clearly (`check_ascii.py`,
`check_decl_order.py`) and the host vectors cover the maths. Neither replaces
compiling.
