# CLAUDE.md - BatteryBuddy firmware

Loaded automatically in every session on this repo, local or cloud.

## What this is

The **live** firmware for the BatteryBuddy V1 board: an ESP32 in a car's engine
bay measuring a 12 V lead-acid battery's voltage, current and temperature, and
serving it over BLE to an Expo app. PlatformIO / Arduino framework. Senior
design project by Impulse Engineering (Chris Malson, Luke Voelker).

**This is the tree that reaches the hardware.** The app repo also contains a
directory called `firmware/` - an ESP-IDF prototype, abandoned since 2026-09-24,
with no `Version.h` and none of the current opcodes. Anything committed there is
dead code. If you can see `src/Version.h`, you are in the right place.

The counterpart repo is `chrismalson1108/BatteryBuddy` (the app + Supabase),
normally at `~/Documents/BatteryBuddy`. Clone it if you need it; a change to the
wire protocol almost always needs both.

## The wire contract is written twice and drifts silently

`lib/Ble/src/Ble.cpp` here and `src/device/contract.ts` in the app repo are the
same byte-exact BLE protocol expressed in two languages. A changed offset,
packet size or opcode misreads on the other side - a CRC failure if you are
lucky, plausible garbage if you are not. When you touch either:

- prefer a **spare byte**, so older firmware still decodes and no following
  offset moves. That is how flash size was added in 0.19.0: byte 5 of
  DeviceInfo was unused, the app reads 0 as "not reported" rather than "0 MB",
  and every field after it kept its offset.
- update the app's `__tests__/contractVectors.test.ts` in the same change and
  confirm the golden hex is unchanged where it should be;
- the app's `__tests__/commandOpcodes.test.ts` pins the opcodes. `ForgetWifi`
  was once `0x0a`, which is `OtaBegin` - sending it would have begun a firmware
  transfer with whatever followed read as its size and CRC. Nothing sent it, but
  the enum exists precisely so that cannot happen.

`SIZE_RAW_STATE` and the other packet sizes in `Ble.cpp` are part of that
contract; the app's decoder accepts several lengths on purpose so an older
board still talks to a newer app.

## The gate

```bash
pio run              # builds; watch the flash percentage in the output
pio test -e native   # the vector suites in test/
```

Both must pass before you claim anything works. Flashing and anything touching
the board is Chris's - a cloud session has no USB, no serial, and no ESP32.

## Flash budget - the ceiling that decides features

4 MB module, dual OTA: two 1.5 MB app slots plus 896 KB spiffs (the waveform
filesystem) and nvs/otadata/coredump. Measured against the 1.5 MB slot:

| build | image | slot |
|---|---|---|
| today (0.19.0) | 1,321,717 B | 84.0 % |
| + WiFi | 1,718,637 B | 109.3 % |
| + WiFi + TLS + HTTPClient | 1,887,965 B | 120.0 % |

So WiFi does not fit on a 4 MB part. U3 is a **socketed** `ESP32-DEVKITC-32D` in
two 19-pin `PPTC191LFBN-RC` headers, so a higher-flash DevKit drops in without a
PCB revision. 0.19.0 reports `ESP.getFlashChipSize()` so the app can say which
module is actually plugged in. Full analysis: `OPEN_WORK.md` section G in the
app repo.

## What is measured, and the honesty rule that follows

The board carries a **TI ADS131M02**: two channels, 24-bit, **simultaneously
sampled** over VSPI (MOSI 23, MISO 19, SCLK 18, CS 5, DRDY 4; AIN0 current,
AIN1 voltage). P3T1755 temperature on I2C at 0x48 (SDA 21, SCL 22).

Simultaneous sampling is the whole engineering argument: because voltage and
current are captured at the same instant, `R = dV/dI` during a crank is a real
measurement rather than timing error. **Never propose anything that multiplexes
one converter between the two channels.**

`OcvWindows.h` implements the CDR's three-window extrapolation -
`V_OCV = (V0*V2 - V1^2) / (V0 - 2*V1 + V2)` over 5-25, 25-45 and 45-65 minutes
after a five-minute settle - and `looksLikeRelaxation()` **refuses** a fit that
is not physically a relaxation curve rather than publishing it. A fit whose
result sits above every window it was built from is not an estimate, it is a
wrong number that looks right. Do not loosen that guard.

WARNING: **the current channel has never been zeroed on real hardware.** The
MAX40056's worst-case offset through the 100 microhm shunt is +/-200 mA -
larger than the parasitic draw the board exists to measure - and the coulomb
counter integrates it into about 8 % of a 64 Ah battery per day of pure drift.
Every current and amp-hour figure carries that until `zero` is run with the
vehicle cable off the busbar.

## Hard-won faults, so they are not re-diagnosed from scratch

- **Zero volts and zero amps intermittently** was the ADC duty-cycling into
  STANDBY, not a dead ADS131M02, not a bad resistor, not heat damage - three
  wrong diagnoses before the right one. `CarState::dutyFor()` now returns
  `{0,0}` always; the original is kept as `dutyForWhenProven()`. `AdcSense`
  carries a watchdog that reinits after `kZeroFramesBeforeReinit` polls of both
  channels reading exactly zero. **Diagnose from data before theorising.**
- **Seven of eight cranks were false.** `finishCrank()` gates at the top, before
  `++g_seq`: `kMinCrankAmps`, `kMaxCrankRestV`, `kMinCrankVminV`.
- `AdcSense::begin()` had to become `reinit()` - ADL resolves `begin()` to
  `std::begin`.

## Layout

```
src/      Sampler AdcSense TempSense Calib VoltScale Soc SocStore Estimate
          OcvWindows CarState CrankSlots Clock Store Ota Console
          StatusLed LEDInterface Live Version main
lib/      Ble (the GATT server and wire codec) Fault Log
test/     *_vectors.cpp - the native suites
docs/     HARDWARE_FINDINGS PLAN_ESTIMATORS_AND_POWER STORAGE_POLICY
partitions_ota.csv   platformio.ini
```

## How to work

- **Branch and PR, never push to `main`.** Chris cannot review a firmware change
  by reading it - he has to flash it - so it arrives as a PR he reads first and
  flashes second.
- Bump `src/Version.h` when behaviour the app can observe changes, and say in
  the PR what the app must do to match.
- Never weaken, skip or delete a test to make it pass.
- Say plainly what you did not get to, and what only Chris can verify on the
  board.

Current version: **0.20.0**. Verify that against `src/Version.h` rather than
trusting this line.
