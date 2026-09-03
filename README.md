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
