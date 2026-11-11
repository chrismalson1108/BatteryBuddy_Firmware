# Senior Design 2336 - Battery Buddy firmware

The firmware for the BatteryBuddy board (the V2.8 PCB going forward; V1 is
deprecated): an ESP32 in a car's engine bay that measures a 12 V lead-acid
battery's voltage, current and temperature and serves them over BLE to the
Expo app (`chrismalson1108/BatteryBuddy`). PlatformIO + the Arduino framework.
Current version: `src/Version.h`.

The measurement is the point. A **TI ADS131M02** samples voltage and current
**simultaneously**, so `R = dV/dI` during a crank is a real measurement and not
timing error, and every figure the board publishes carries a qualifier. Read
[`CLAUDE.md`](CLAUDE.md) before changing anything that produces a number.

## Field diagnostics and current zero

See [the 2026-10-07 source audit and field checklist](docs/DATA_REVIEW_2026-10-07.md)
for sample-loss counts, reset/history evidence, and Luke's physical current-zero
procedure. `crank list` does not print `lost_samples`; use `crank csv` or
`crank dump N`. A parked vehicle is not a zero-current calibration fixture.

## Repo layout

```
platformio.ini        one env (batterybuddy_wifi16); extra_scripts run the pre-build guards
partitions_wifi16.csv the table in use (0.46.0): 16 MB, two 3 MiB app slots + 896 KB LittleFS + NVS
partitions_ota.csv    0.45.0's 4 MB table (two 1.5 MiB slots); boards flashed with it take 0.46.0 by OTA
lib/
  Ble/                the GATT server and the byte-exact wire codec (the contract)
  Fault/              one shared "is anything wrong" flag (drives the red LED)
  Log/                tiny variadic Serial logger
src/
  main.cpp            pin map, config constants, setup() wiring, loop()
  AdcSense  Calib  VoltScale   the ADS131M02 front end and its calibration
  Sampler  Store  CrankSlots   continuous acquisition, crank capture, flash storage
  TempSense           P3T1755 board-temperature sensor
  Soc  SocStore  Estimate  OcvWindows  RestWindow  CarState   the estimators (pure maths)
  Live                the latest estimates, shared between loop() and BLE
  Clock  Ota          wall-clock time; over-the-air update
  Console  Monitor    serial command line; the serial status block
  StatusLed  LEDInterface   the RGB status LED
  Version.h           the firmware version, in one place
test/                 *_vectors.cpp - the host suites (see below)
scripts/              run_host_tests.sh, the pre-build guards, the release scripts
docs/                 HARDWARE_FINDINGS, STORAGE_POLICY, PLAN_ESTIMATORS_AND_POWER
.github/workflows/    firmware-test.yml (every PR), firmware-release.yml (publish)
```

The pin map and the config constants live in [`src/main.cpp`](src/main.cpp)
(the `PIN_*` constants - search for `PIN_LED_R`), not in the module headers - edit those
first. `StatusLed`, `TempSense` and `AdcSense` are handed their pins by `setup()`.

## Build, flash, monitor

```bash
pio run              # build; watch the flash percentage in the output
pio run -t upload    # flash over USB
pio device monitor   # serial console
```

The flash / monitor port is auto-detected - just have one ESP plugged in. With
multiple serial devices attached, pass `--upload-port COMx` / `-p COMx` or set
`upload_port` / `monitor_port` in `platformio.ini`.

The first flash after any change of partition table must be over USB: a
partition table cannot arrive through the OTA mechanism it defines. A
USB-flashed image is also **not** covered by the three-boot OTA rollback (see
`docs/STORAGE_POLICY.md`). `scripts/check_flash_size.py` refuses an upload to
a chip smaller than the build's 16 MB header (it would boot-loop). Moving
tables empties the crank store; from 0.46.0 crank numbering continues anyway
(the NVS floor, `crank floor` on the console).

## Tests - run these before you push

```bash
scripts/run_host_tests.sh
```

That one command is the gate. It needs only `g++` and `python3` - no board, no
PlatformIO - and runs:

1. every `test/*_vectors.cpp` (built with `g++ -std=gnu++17 -O1 -Wall -Wextra
   -I src -I lib`, run from the repo root);
2. every `scripts/test_*.py`, run as a script from the repo root;
3. a `-std=gnu++11 -fsyntax-only` compile of every pure header, because the
   **board builds as gnu++11** and the host suites do not - a C++14/17 feature
   in a header passes every suite and then fails the ESP32 compile.

There is no `pio test` environment; do not look for one. The suites cover the
pure code (estimators, car state, crank slots, the CRC and bulk packing, voltage
scaling). `Ble.cpp`, `Store.cpp` and `Ota.cpp` are bound to Arduino and have host
coverage only for what has been extracted into a pure header, so a green run
does not mean the board works - only flashing it does.

### Building locally

```bash
python3 -m venv /tmp/pioenv && /tmp/pioenv/bin/pip install platformio
/tmp/pioenv/bin/pio run -e batterybuddy_wifi16
```

**Do this before pushing firmware.** Homebrew's Python refuses a global
`pip install` (PEP 668), so PlatformIO goes in a venv - that one line is the
whole reason two builds were merged broken and found by CI five minutes later.
A local build is seven seconds and catches everything the host vectors and the
pre-build guards structurally cannot: ambiguous types, redefinitions,
declaration order, and anything else that needs a real compiler.

The pre-build guards catch what a compiler would not say clearly
(`check_ascii.py`, `check_decl_order.py`) and the host vectors cover the maths.
Neither replaces compiling.

## What a merge does

⚠️ **Merging to `main` publishes a STABLE release that every phone running the
app is offered.** `firmware-release.yml` builds the firmware and uploads the
one image to BOTH `stable-wifi16` and `stable` (the app asks the first of a
board with WiFi firmware, the second of one without) when a push to `main`
touches firmware code, as long as `src/Version.h` was bumped on both (the
version gate refuses an unchanged version). A manual run publishes to both
beta channels.

So every change arrives as a **pull request**, never a push to `main`.
`firmware-test.yml` builds the firmware and runs `scripts/run_host_tests.sh` on
every PR, and publishing waits for the same job. Nobody should merge a PR whose
`test` check is red or missing.

Bump `src/Version.h` whenever behaviour the app can observe changes, and say in
the PR what the app has to do to match.

## The wire contract

`lib/Ble/src/Ble.cpp` and the app's `src/device/contract.ts` are one byte-exact
protocol written in two languages. Change an offset, size or opcode in one and
the other misreads - a CRC failure if you are lucky, plausible garbage if not.
Prefer a spare byte so older firmware still decodes, and update the app's
vector tests in the same change.
