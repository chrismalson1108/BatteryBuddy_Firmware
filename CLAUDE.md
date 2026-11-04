# CLAUDE.md - BatteryBuddy firmware

Loaded automatically in every session on this repo, local or cloud.

## What this is

The **live** firmware for the BatteryBuddy V1 board: an ESP32 in a car's engine
bay measuring a 12 V lead-acid battery's voltage, current and temperature, and
serving it over BLE to an Expo app. PlatformIO / Arduino framework. Senior
design project by Impulse Engineering (Chris Malson, Luke Voelker).

**This is the tree that reaches the hardware.** The app repo used to contain a
directory called `firmware/` - an ESP-IDF prototype, abandoned since 2026-09-24,
with no `Version.h` and none of the current opcodes. It was removed from the app
repo on 2026-09-28 (24488c9); if one ever reappears there, it is dead code. If
you can see `src/Version.h`, you are in the right place.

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

`SIZE_RAW_STATE` and the other packet sizes are part of that contract; the
app's decoder accepts several lengths on purpose so an older board still talks
to a newer app. Since 0.28.0 the packers live in `lib/Ble/src/BleWire.h` (pure,
host-tested by `test/wire_vectors.cpp` against the app's golden hex) and the
opcodes in `lib/Ble/src/Opcodes.h`. **It is `BleWire.h`, not `Wire.h`, on
purpose:** under `lib_ldf_mode=deep+` a `lib/Ble/src/Wire.h` shadows Arduino's
I2C `<Wire.h>` for every file that includes `Ble.h`, and only the ESP32 build
notices.

## The gate

```bash
scripts/run_host_tests.sh   # every test/*_vectors.cpp, the scripts/test_*.py, a gnu++11
                            # compile of each pure header, and the storage harness
pio run                     # the real ESP32 build (4 MB); watch the flash percentage
pio run -e batterybuddy_wifi16   # the 16 MB WiFi-uplink build (0.35.0); CI builds both
```

The storage harness (`test/littlefs/`, step 5, needs `gcc` as well as `g++`)
builds the REAL `src/Store.cpp` against the vendored littlefs v2.9.1 - the
board's version, bug included - on an emulated 896 KB partition, and runs the
board's own state, migration, 60 days of use, power cuts at ~200 points and a
full partition. Any change to how Store touches the flash must keep it passing.

Both must pass before you claim anything works. There is NO `native` PlatformIO
environment - `pio test -e native` fails; the host script is the test gate, and
CI (`.github/workflows/firmware-test.yml`) runs it then `pio run` on every PR.

⚠️ **THE HOST SUITES BUILD WITH gnu++17; THE BOARD BUILDS WITH gnu++11.** A C++14
feature in a header passes every suite and fails only the ESP32 compile. The
script's last step compiles each pure header as gnu++11 - add every new pure
header to its list.

⚠️ **A MERGE TO `main` PUBLISHES A STABLE RELEASE THAT EVERY PHONE IS OFFERED**
(`.github/workflows/firmware-release.yml`). Merge only what Chris has flashed.

Flashing and anything touching the board is Chris's - a cloud session has no USB,
no serial, and no ESP32.

## Flash budget - the ceiling that decides features

4 MB module, dual OTA: two 1.5 MB app slots plus 896 KB spiffs (the waveform
filesystem) and nvs/otadata/coredump. Measured against the 1.5 MB slot:

| build | image | slot |
|---|---|---|
| 0.19.0 | 1,321,717 B | 84.0 % |
| 0.28.0 (CI-published bin, `firmware_releases.size_bytes`) | 1,356,144 B | 86.2 % |
| 0.29.0 (local build, espressif32 6.9.0; CI's 7.1.3 bin differs by a few hundred bytes) | 1,367,488 B | 86.9 % |
| 0.30.0 (local build, espressif32 7.1.3) | 1,370,669 B | 87.1 % |
| 0.30.1 (local build, espressif32 7.1.3) | 1,372,437 B | 87.3 % |
| 0.30.2 (local build, espressif32 7.1.3) | 1,372,421 B | 87.3 % |
| 0.31.0 (local build, espressif32 7.1.3) | 1,374,649 B | 87.4 % |
| 0.31.1 (local build, espressif32 7.1.3) | 1,375,617 B | 87.5 % |
| 0.31.2 (local build, espressif32 7.1.3) | 1,375,893 B | 87.5 % |
| 0.32.0 (local build, espressif32 7.1.3) | 1,375,929 B | 87.5 % |
| 0.33.0 (local build, espressif32 7.1.3) | 1,383,157 B | 87.9 % |
| 0.34.0 B1.8 FW-TEMP (local build, espressif32 7.1.3; +3,164 B over 0.33.0, incl. +552 B from the three review rounds; batch ceiling 90 % = 1,415,577 B, plan C24) | 1,386,321 B | 88.1 % |
| 0.34.0 + B2.6 FW-ANCHOR (local build, espressif32 7.1.3; +4,856 B over B1.8, +8,020 B over 0.33.0; 24,400 B under the C24 ceiling) | 1,391,177 B | 88.4 % |
| 0.34.0 + B2.6 review fixes (gains_v2_ guard, isKey reads, stamp-trust; +272 B over B2.6, +5,128 B over B1.8, +8,292 B over 0.33.0; 24,128 B under the C24 ceiling) | 1,391,449 B | 88.5 % |
| 0.34.0 + B2.6 review fixes 2 (one-section anchor publish, age latch + clock allowance, clear() backup; +352 B over review fixes 1, +5,480 B over B1.8, +8,644 B over 0.33.0; 23,776 B under the C24 ceiling) | 1,391,801 B | 88.5 % |
| 0.34.0 + B2.4 SHARED-VEC (host tests and scripts only, no src change; +0 B over B2.6 review fixes 2, +8,644 B over 0.33.0; 23,776 B under the C24 ceiling) | 1,391,801 B | 88.5 % |
| 0.34.0 + B2.4 review fixes (host tests and scripts only, no src change; +0 B over B2.4, +8,644 B over 0.33.0; 23,776 B under the C24 ceiling) | 1,391,801 B | 88.5 % |
| 0.34.0 + B3.6 carried fixes (B2.6 review notes: in-boot age, read-side allowance, clear() key by key; B2.4: raw-band refusal in evaluate(); -12 B over B2.4 review fixes) | 1,391,789 B | 88.5 % |
| 0.34.0 + B3.6 FW-CAL (calibration provenance on the wire, `zero measure`, `cal self`, `cal shunt --ref`, calibratedAt, 256-frame BLE zero, zero hold; +3,912 B over the carried fixes, +3,900 B over B2.4 review fixes, +12,544 B over 0.33.0; 19,876 B under the C24 ceiling) | 1,395,701 B | 88.7 % |
| 0.34.0 + B4.7 FW-SAMPLER (current plausibility guard on the SOC integrator, sign-aware crank gate + sign Fault, pre-trigger clip, crank stamps REST_8H / CAPTURE_REV / LOST_LOG2 with the engine clock, self-current subtraction gated on `--bypass`; review round 1: engine clock fed only a synced clock, eng_ep-only restore, CRC blanking flagged; review round 2: refs saved on the CURRENT_REFUSED edge, atomic Fault bits; +5,392 B over B3.6, +17,936 B over 0.33.0; 14,484 B under the C24 ceiling) | 1,401,093 B | 89.1 % |
| 0.34.0 + B5.2 FW-LOG (a log row at every parked load transition, the last OCV reading across a reboot - published, never anchored (C9) - and a zero with no usable temperature refused unless forced; +3,276 B over B4.7 review round 2, +21,212 B over 0.33.0; 11,208 B under the C24 ceiling) | 1,404,369 B | 89.3 % |
| 0.34.0 + B5.2 review round 1 (an edge inside the 10 s rate limit deferred, not dropped (`logtrigger::EdgeLogger`); a restore stamped on an unsynced clock refused; a snapshot cleared since boot not published; the measured 9.4-11.0 mA/degC drift in the comments and `cal itc` help; +480 B over B5.2, +3,756 B over B4.7 review round 2, +21,692 B over 0.33.0; 10,728 B under the C24 ceiling) | 1,404,849 B | 89.3 % |
| 0.34.0 + B5.2 review round 2 (`soc` prints the newest OCV reading queued this boot; a restore older than the commissioned install date dropped; a requested row waits 1.1 s after the last, not 1.0 s (5 % clock correction); ZERO_FORCED's second meaning - a zero forced with no usable temperature - in the comments; reason-neutral BLE zero log; setup's unsynced-stamp line; +920 B over round 1, +4,676 B over B4.7 review round 2, +22,612 B over 0.33.0; 9,808 B under the C24 ceiling) | 1,405,769 B | 89.4 % |
| 0.34.0 + PR #29 folded in (GPIO27 driven HIGH before the sensors, enabling V2.8's analog LDO; L11 is unconnected on earlier boards; +20 B over B5.2 review round 2, +22,632 B over 0.33.0; 9,788 B under the C24 ceiling) | 1,405,789 B | 89.4 % |
| 0.35.0 `batterybuddy` (4 MB; WiFi code compiled out; +556 B over 0.34.1's 1,405,817 B - console and crash-phase strings; static RAM unchanged at 85,076 B) | 1,406,373 B | 89.4 % |
| 0.35.0 `batterybuddy_wifi16` (16 MB table, 3 MiB slots; WiFi + TLS + HTTPClient + uplink; static RAM 108,600 B, +23,524 B over the 4 MB build) | 1,999,933 B | 63.6 % of 3,145,728 B |
| 0.36.0 `batterybuddy` (cal opcodes 0x13-0x18 over BLE, draft incl. zero force; +2,432 B over 0.35.0; static RAM 85,116 B; 6,772 B under the C24 ceiling) | 1,408,805 B | 89.6 % |
| 0.36.0 `batterybuddy_wifi16` (+2,128 B over 0.35.0; static RAM 108,640 B) | 2,002,061 B | 63.6 % of 3,145,728 B |
| 0.36.0 + remote console (0x19, CHR_CONSOLE_OUT, LOG's capture tee; +3,680 B over the cal opcodes, +6,112 B over 0.35.0; static RAM 89,388 B - the 4 KB reply buffer; **3,092 B under the C24 ceiling**. An out-of-line `logOut()` accessor cost 11 KB here and was replaced by a global, like Serial) | 1,412,485 B | 89.8 % |
| 0.36.0 + remote console, `batterybuddy_wifi16` (static RAM 112,912 B, +4,272 B: 4 KB less heap for the uplink's PROVISIONAL 72 KB gate) | 2,005,781 B | 63.8 % of 3,145,728 B |
| 0.36.0 final - 0x18 `zero force` removed (reserved, refused) (-192 B; +5,920 B over 0.35.0; static RAM 89,380 B; **3,284 B under the C24 ceiling**) | 1,412,293 B | 89.8 % |
| 0.36.0 final, `batterybuddy_wifi16` (static RAM 112,904 B) | 2,005,545 B | 63.8 % of 3,145,728 B |
| 0.37.0 `batterybuddy` (ZeroCurrentNoTemp 0x1A, calpol::ZeroMode; +332 B over 0.36.0; static RAM 89,380 B, unchanged; 2,952 B under the C24 ceiling) | 1,412,625 B | 89.8 % |
| 0.37.0 `batterybuddy_wifi16` (static RAM 112,904 B, unchanged) | 2,005,857 B | 63.8 % of 3,145,728 B |
| 0.38.0 `batterybuddy` (ZeroCurrentBenchOverride 0x1B, calpol::ZeroMode::BenchOverride, latest-wins zero slot under its own portMUX; +928 B over 0.37.0, mostly the unchecked-zero log lines; static RAM 89,396 B, +16; **2,024 B under the C24 ceiling**) | 1,413,553 B | 89.9 % |
| 0.38.0 `batterybuddy_wifi16` (+940 B over 0.37.0; static RAM 112,920 B, +16) | 2,006,797 B | 63.8 % of 3,145,728 B |
| 0.39.0 `batterybuddy` (`cal temp`, CalTemp 0x1C, on 0.38.0; +1,972 B over 0.38.0; static RAM 89,404 B, +8; **ONLY 52 B UNDER THE C24 CEILING** - the next 4 MB feature must find bytes first) | 1,415,525 B | 90.0 % |
| 0.39.0 `batterybuddy_wifi16` (+1,932 B over 0.38.0; static RAM 112,928 B, +8) | 2,008,729 B | 63.8 % of 3,145,728 B |
| 0.40.0 `batterybuddy` (Rin EMA 5/95 with a 20-reading running-mean warm-up, temperature-gated jump verdict, linear SOH, new-battery R_new learned over 20 cranks; +560 B over 0.39.0, ~190 B of it log text; static RAM 89,404 B, unchanged; **508 B OVER THE C24 CEILING** - nothing else was trimmed to pay for it; Chris to decide, see the PR) | 1,416,085 B | 90.0 % |
| 0.40.0 `batterybuddy_wifi16` (+560 B over 0.39.0; static RAM 112,928 B, unchanged) | 2,009,289 B | 63.9 % of 3,145,728 B |
| 0.41.0 `batterybuddy` (rest-curve dip filter + 2-10 h projection, projection console-only; +3,332 B over 0.40.0 after replacing libm `powf` (1,720 B) with `ocvw::Windows::powPos`; static RAM 90,068 B, +664; **3,840 B OVER THE C24 CEILING**) | 1,419,417 B | 90.2 % |
| 0.41.0 `batterybuddy_wifi16` (+3,408 B over 0.40.0; static RAM 113,592 B, +664) | 2,012,697 B | 64.0 % of 3,145,728 B |
| + WiFi | 1,718,637 B | 109.3 % |
| + WiFi + TLS + HTTPClient | 1,887,965 B | 120.0 % |

So WiFi does not fit on a 4 MB part. **From 0.35.0 it ships as a second build
on a 16 MB module** - `batterybuddy_wifi16`, `partitions_wifi16.csv`, its own
release channel; `docs/PLAN_WIFI_UPLINK.md` is the plan, the contract and the
bench test. The 4 MB build compiles none of it (`BB_WIFI` 0). U3 is a **socketed** `ESP32-DEVKITC-32D` in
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
`V_OCV = (V0*V2 - V1^2) / (V0 - 2*V1 + V2)`, with V0, V1, V2 averaged over 5-25,
25-45 and 45-65 minutes since the load came off (the first five minutes are a
discarded settle, not an offset) - and `looksLikeRelaxation()` **refuses** a fit that
is not physically a relaxation curve rather than publishing it. A fit whose
result sits above every window it was built from is not an estimate, it is a
wrong number that looks right. Do not loosen that guard.

WARNING: **Luke's installed current-channel zero remains unverified.** The
bench board was documented as zeroed on 2026-10-01; that does not calibrate
Lukesmobile. The MAX40056's worst-case amplifier offset through the 100 microhm
shunt is +/-200 mA, before ADC offset, and can integrate to about 8 % of a
64 Ah battery per day. Engine-off is not zero current. Follow the physical
isolation, safe power and verification checklist in
`docs/DATA_REVIEW_2026-10-07.md` before normal `zero`; never use `zero force`
to bypass a refusal on the installed car. Zero does not calibrate shunt gain.

## Known, accepted risk: the BLE GATT server is unauthenticated

As of 0.28.0 the GATT server has no encryption, bonding or authentication. Any
BLE central in range can issue every command (clear cranks, reboot, zero the
current channel, set the clock) and can flash firmware. OTA integrity is a
client-supplied CRC-32. That is integrity, not authenticity: the release row's
sha256 is provenance, and nothing in the field checks it.

**0.35.0 (wifi16) widens it:** SetWifi carries the user's WiFi password in clear
over this link (a sniffer in range during setup can read it), and any central can
re-point or forget the uplink. The password and token are never readable back
over BLE, but OTA can dump NVS. Encrypting provisioning is follow-up F2 in
docs/PLAN_WIFI_UPLINK.md - worth little before D2's signed OTA.

**0.36.0 widens it again:** the Developer Mode opcodes 0x13-0x17 let any
central in range rewrite the voltage gain, shunt, self-current and itc, and
reset every calibration to defaults. The app's hidden unlock gates its own UI,
not the radio - which is why `zero force` got NO BLE path: a draft 0x18 was
removed before merge and the value is reserved and refused. 0.37.0's
ZeroCurrentNoTemp (0x1A) lets any central store a zero with no temperature
stamp (ZERO_FORCED) - inside the offset band only, as 0x10 would. **0.38.0's ZeroCurrentBenchOverride
(0x1B) has no band at all:** any central in range can store ANY reading as the
current zero - band, 2 A ceiling and temperature waived, flagged ZERO_FORCED -
which on an installed car silently zeroes real current. Chris chose it on
2026-10-26, told why 0x18 was retired, for a bench board with no shunt
installed; 0x18 stays retired and `zero force` console-only. The remote
console (0x19) lets the same central run ANY console command but `crash erase`,
`zero force` and the three bulk exports - `cal reset`, `log clear`, `crank
clear`, `sampler stop`, `wifi psk|token|forget` among them.

The two hardenings that shipped stop a malformed client, not an attacker:
`ota::begin` refuses `crc32 == 0`, and SetTime is refused outside 2020..2100.
The proposal is in the app repo's `OPEN_WORK.md`, "D2 - BLE/OTA authentication
proposal (not built)". Do not describe the board as protected, and do not
implement FactoryReset (0x05, which only LOGs; 0x0D is the live SetAckedSeq) before D2 exists.

## Hard-won faults, so they are not re-diagnosed from scratch

- **Zero volts and zero amps intermittently** was the ADC duty-cycling into
  STANDBY, not a dead ADS131M02, not a bad resistor, not heat damage - three
  wrong diagnoses before the right one. `CarState::dutyFor()` now returns
  `{0,0}` always; the original is kept as `dutyForWhenProven()`. `AdcSense`
  carries a watchdog that reinits after `kZeroFramesBeforeReinit` polls of both
  channels reading exactly zero. **Diagnose from data before theorising.**
- **A temperature that never changes is a stuck sensor, not a stable car.**
  Board 441d644f733a read exactly 19.625 C (raw 0x13A0) for 55 h from
  2026-10-18 11:08Z, through drives, every reading published valid. The
  library's `read_r16()` returns an uninitialised buffer when the data phase
  fails, and `ping()` only checks the address ACK - so all register access is
  `src/I2cRegs.h` now, which reports failure, and `src/TempStuck.h` withholds
  a raw value unchanged for 30 min of engine running or 3 h at any time
  (natural max on that board: 16 min, 70 s charging) and re-writes Conf. It
  un-sticks only after 3 readings in a row move off the value (one glitch is
  not a recovery), and it survives an ESP32 reset in RTC memory (the sensor is
  not power-cycled by one). The estimators drop a dead sensor's last value
  after 60 s instead of holding it for ever. The cause of that freeze is NOT
  proven: `temp conf` shows the SD bit, and a `TempSense: re-init` log line
  says what Conf held when it tripped.
- **Seven of eight cranks were false.** `finishCrank()` gates at the top, before
  `++g_seq`: `kMinCrankAmps`, `kMaxCrankRestV`, `kMinCrankVminV`.
- `AdcSense::begin()` had to become `reinit()` - ADL resolves `begin()` to
  `std::begin`.
- **The ~13 s connect-time resets (0.23.0-0.25.0) are NOT solved.** They are real
  resets, ~11 s after ANY app sync starts, consistent with the 10 s task watchdog
  (`esp_task_wdt_init(10, true)`). It watches loopTask, the sampler, and IDLE0
  (`CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0=y`). Which one starves is unknown.
  Read `docs/RESET_INVESTIGATION_2026-10-01.md` before touching this. From
  0.29.0 every reset describes itself: `crash` on the console, and DeviceInfo
  bytes 16-29 to the app (src/CrashReport.h).
- **Every panic leaves an ELF core dump** in the `coredump` partition (0x3F0000,
  64 KB; `CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH=y`). Read it over USB without
  reflashing:

  ```bash
  esptool.py --chip esp32 read_flash 0x3F0000 0x10000 coredump.bin
  esp-coredump --chip esp32 info_corefile --core coredump.bin --core-format raw firmware.elf
  ```

  On the wifi16 build (16 MB table) the partition is at **0x6F0000**, not
  0x3F0000. The ELF must be the exact build that crashed. Release CI keeps it as a run
  artifact from 0.28.0; earlier releases kept only the .bin. Symbolise a PC
  with `xtensa-esp32-elf-addr2line -pfiaC -e firmware.elf <pcs>`; the summary's
  PCs are IDF's minus 3, the faulting one included.
- **ON THIS CORE, LittleFS RUNNING OUT OF SPACE IS A PANIC, NOT AN ERROR.** The
  bundled littlefs v2.9.1 divides by `cfg->block_count` (which esp_littlefs
  leaves at 0) formatting "No more free space" (lfs.c:689, fixed upstream in
  v2.9.2). Up to 0.29.x every crank on a board with a full log hit it - the
  crank ring's header rewrite copied 97 blocks with ~92 free - and reset ~10 s
  after the start (FD1). 0.30.0's layout (`src/FlashLayout.h`) copies at most
  one small file per write and guards every write that can need a block. Never
  add a Store write that rewrites a large file, or skips `haveRoom()`.

## Layout

```
src/      Arduino-bound: Sampler AdcSense TempSense Calib SocStore Clock Store Ota
          Console Monitor StatusLed LEDInterface CrashReport BootLog FsOps main
          PURE (host-tested, gnu++11-checked): Estimate OcvWindows RestWindow
          VoltScale Soc RinTrend CarState CrankRecord CrankGate CrankAnalysis CrankSlots
          CrankLayouts StorePolicy ClockMath OtaPolicy Crc32 LogSample LogCodec
          Live CrashReport.h Version FlashLayout I2cRegs TempStuck OcvAnchor
          CalibPolicy ZeroTemp CurrentGuard LogTrigger OcvSnapshot RestDespike
          WifiPolicy UplinkPayload CaRoots (0.35.0, the wifi16 uplink)
          WifiLink (Arduino; its radio half compiles only with BB_WIFI=1)
lib/      Ble: Ble.cpp/.h (GATT server), BleWire.h (packers, CRC), Opcodes.h, CalCmd.h,
          RemoteConsole.h, BulkStage.h (the resumable bulk stager)   Fault
          Log (LogCapture.h: the remote console's capture tee)
test/     *_vectors.cpp - the host suites (scripts/run_host_tests.sh)
          shared_vectors.h - GENERATED by the app repo's scripts/backtest/emit-firmware-vectors.mjs
          (plan B2.4): the canonical rows of its __tests__/fixtures/shared/*.json. Never edit it by
          hand; each suite that runs one declares `kSharedSha`, and
          `python3 -I scripts/check_shared_vectors.py --app <app checkout>` compares both repos
          fixtures/crank_<dev>_<seq>.csv - five REAL stored crank waveforms (t_us, mv, da) for
          currentguard_vectors.cpp and crankanalysis_vectors.cpp (B4.7; in-sample pins)
          littlefs/ - the storage harness (build.sh, shims, store_harness.cpp)
          third_party/littlefs - littlefs v2.9.1, vendored on purpose (the board's)
docs/     HARDWARE_FINDINGS PLAN_ESTIMATORS_AND_POWER STORAGE_POLICY
          RESET_INVESTIGATION_2026-10-01
scripts/  run_host_tests.sh, release_check.py, release_publish.py (+ tests)
          ocv_replay/ - the real-rest replay behind docs/OCV_DESPIKE_2026-10-27.md (bb-read, read-only)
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
- **The boot report is sections of aligned fields** (since 0.29.2): `setup()`
  opens each group with `LOG.section("...")`, and a module prints its boot
  lines as `LOG.field("key", values...)`, never a hand-padded `LOG("  key  ")`.
  `src/BootLog` prints the title card first and the `[ OK ]/[WARN]/[FAIL]`
  summary last; a new subsystem gets a row there. Lines that only print later
  (a sync, a crank) keep the `Module: text` style.
- **Bump `kCaptureRev` (src/CrankRecord.h) on ANY change to what a crank record
  measures**: the trigger, the buckets, how v_rest / v_min / i_at_vmin are
  chosen, the r_int arithmetic, or the crank temperature source (plan section
  4.3: 1 before 0.29.0, 2 for 0.29-0.30, 3 for 0.31-0.33, 4 from 0.34.0). Every
  record carries it in flags bits 8-11, and the app splits resistance trends at
  each revision; a change shipped under the old number pools two different
  measurements as one. test/guardratchet_vectors.cpp pins it any-change, so the
  bump is its own visible edit.
- Any merge needs a version bump, even a console-only one:
  `scripts/release_check.py` refuses to publish a version that is not newer
  than the live one.

Current version: **0.41.0** (2026-10-27, renumbered 2026-11-03, on 0.40.0, NOT FLASHED; docs/OCV_DESPIKE_2026-10-27.md
has the method and the real-data before/after. Two things, both in front of / beside the CDR
windows, neither touching the 65-minute fit's guards:
(1) DIP REMOVAL (src/RestDespike.h). Before this NOTHING removed a bad sample - looksLikeRelaxation
and the settled test judge the whole fitted curve. Now the rest stream is binned to 10 s; a bin more
than 0.04 % (~5 mV) off the line through the last 6 accepted bins that RETURNS within 3 bins (30 s)
is replaced by linear interpolation; one that does not return is a real change and kept; a window
with more than 10 % of its samples replaced uses its raw mean (7402's two-level noise). Current is
not consulted (Chris). A window's result can now land up to ~40 s later while a dip is held.
(2) THE 2-10 h PROJECTION, Method::Projected12h = 4 (a NEW ocvMethod value on RawState byte 72 and
in the `ocvsnap` blob, which now decodes 1-4). The CDR windows are horizon 0 of six (65 min, 2, 4,
6, 8, 10 h; settle H/13, windows 4H/13); each horizon from 2 h projects the geometric model to the
12-HOUR READING (not the asymptote - 733a still falls at 12 h under its parasitic draw), refused
only if not monotonic, steps growing (k > kMaxProjRatio 1.02; NOT kMaxDecayRatio, whose reason - an
unbounded asymptote - a finite sum does not have) or out of band. The latest horizon that projects is
published as a new reading (main.cpp compares ocv.horizon as well as the method); V0-V2 and
ocvExtrapolated stay the 65-minute windows and fit for every method; lastOcvRestedS says the horizon.
⚠️ NOT PUBLISHED YET: ocvw::kPublishProjection = false - the app stores every lastOcv* reading in
ocv_readings with rested_s and NO method, and seeds SOC from rested_s >= 4 h as "measured at rest",
so a projection would be taken for a measurement. Until the app decodes method 4 and records the
method, main.cpp only prints each horizon ("OCV: 12h projection (not published) ..."); the wire,
NVS and anchor are 0.39.0's plus the dip filter. Flip the flag in the same change as the app. Anchoring unchanged: Projected12h is kind
Rested65 (only an unanchored counter). Uncertainty +/-(|V(12h) - V2| + 2 mV), derivable on the app
from fields already on the wire. APP FOLLOW-UP: label method 4 (Diagnostics shows the raw number;
restReadings skips it; diagnosticsView calls it 'board-65'). Real data, six clean 733a rests: dip
removal changed accuracy by <1 mV mostly, mixed, one 8 mV worse - a safety net, not a gain; the
projection is 18/15/18 mV mean |error| at 2/4/6 h where the board had published nothing, and no
better than the terminal voltage at 8-10 h.)

0.40.0 (2026-10-27, on 0.39.0, NOT FLASHED: Rin and SOH. `est::smoothR0` is
5 % new / 95 % old (`kR0NewWeight`; it was the CDR's 0.25/0.75 EMA - never a median). SOH is
`clamp(100 * (2 - R25 / R_new), 0, 100)` (was D3's ratio `R_new / R25`; the app's sohEstimation.ts
and sohVectors.json still hold the ratio and must follow), on the PERSISTED Rin baseline's R25 -
the RAM-only `g_r0_smoothed` is gone (at 5 % it would have pinned SOH to the first crank after
each reset). After ANY seed the first `kNewReadings` = 20 readings are a running mean (1/N; the
20th weight is the EMA's 5 %). R_new is `rintrend::rNewOf`: after a battery swap (recommission()
Cleared on a NEW INSTALL DATE, or a rating clear followed by a different date; a rating-only
correction does not count) that warm-up mean is frozen at the 20th as the battery's R_new, and
NO SOH is published while it learns; otherwise the 2.268/CCA rule of thumb. rintrend::fold
judges a Jump/Drop only within `kJumpMaxTempDeltaC` = 10 degC of the baseline's own temperature
(an EMA of crank temperatures with r25's weights); further apart it is Steady, still folded in,
and the latch is left as it was. New NVS keys `rint`, `rinn` (meanN | 0x80 learning), `rinnew`
(in clear()'s list; written right after the first r25 write, before the date - see saveRin).
tempFactor/normaliseR0 unchanged. No wire change; the SOH value on the wire changes meaning.)

0.39.0 (2026-10-26, on 0.38.0, NOT FLASHED: `cal temp <degC>` and BLE CalTemp 0x1C (f32 applied
degC, both builds) fit a board-temperature OFFSET against a reference -
Calib.tempOffsetC(), NVS key `toff`, |x| <= 10 degC, default 0, dated by
calpol::onTrim like `cal itc`. TempSense.cachedCelsius() and readCelsius()
add it, so telemetry, log rows, cranks and the zero's stamp all carry the
calibrated value; readRaw() does not. Fitted against poll()'s UNCORRECTED
median (never cachedCelsius), and refused while stuck, offline, outside -45..85
degC, or when a fresh register read is more than kSpikeC off that median. 0x1C is NOT in Ble.cpp's 0x13-0x17 slots (0x18
is retired for ever, 0x1B is 0.38.0's bench override): it shares their parse site and takes its own g_cal_temp slot. No wire
change but the opcode. setTempOffsetC rebases the stored zero's T0 by the
change, so itc's T - T0 - and the current zero - do not move. Motivated by a board reading ~2 degC high against a
reference (29.19 / 28.6 vs 27.2 degC).)

0.38.0 (2026-10-26, NOT FLASHED: ZeroCurrentBenchOverride
0x1B, both builds, BLE only, for the app's Developer Mode - a current zero with
EVERY check waived (offset band, the 2 A forced ceiling, the temperature; any
reading stored, ZERO_FORCED), for a bench board with NO SHUNT INSTALLED, whose
floating AIN0 read -1146.997 A apparent on 0.37.0 and which nothing, `zero
force` included, could zero. `calpol::ZeroMode::BenchOverride`,
`calpol::waivesCeiling()`, `zeroguard::Verdict::AcceptBenchOverride`. Chris's
explicit decision of 2026-10-26, made knowing why 0x18 was retired (app PR
#69: a phone cannot see the bench the way an operator at a serial cable can);
0x18 stays retired and refused, `zero force` stays console-only, and 0x10 /
0x1A / console `zero` are unchanged. Several zero opcodes queued before one
loop pass run ONCE, as the LAST one sent - one overwritten pending slot under
`g_zero_mux`, `calpol::latestQueuedZero` - so a guarded zero after a bench override is never
widened (Chris, 2026-10-26; the first cut ran the widest). No wire change but the
opcode.)

0.37.0 (2026-10-25, NOT FLASHED: ZeroCurrentNoTemp 0x1A,
both builds - ZeroCurrent with ONE refusal waived, the missing board
temperature (stored unstamped, ZERO_FORCED, T0 0x80, as `zero force` does for
that case); the OFFSET BAND IS NOT WAIVED. `zero force`'s one bool became
`calpol::ZeroMode` {Strict, AllowNoTemp, Force}: waivesBand() is Force alone and
is the only thing AdcSense passes as Calib's `force`; Ble.cpp passes Strict or
AllowNoTemp, never Force (test/calib_vectors.cpp pins it and sweeps
-20000..20000 counts: AllowNoTemp's band verdict is Strict's, never
AcceptForced). No wire change but the opcode.)

0.36.0 (2026-10-25: five CHR_COMMAND opcodes
for the app's Developer Mode, both builds - CalVolts 0x13 (f32 V), CalShunt 0x14
(f32 ohm, u8 ref), CalSelf 0x15 (f32 mA, u8 bypass), CalItc 0x16 (f32
counts/degC), CalReset 0x17; floats IEEE-754 LE, flags 0/1, exact argLen,
refused by `lib/Ble/src/CalCmd.h`; queued and run in servicePending() exactly
as the console runs `cal`. ⚠️ 0x18 is CMD_RETIRED_ZERO_FORCE: a draft BLE
`zero force`, removed by Chris before merge - Ble.cpp logs a refusal and does
nothing, and test/calib_vectors.cpp pins that Ble.cpp has no forced zero at
all (its one AdcSense.zeroCurrent call is ZeroCurrent 0x10's, strict band).
Also a REMOTE CONSOLE: ConsoleLine 0x19 carries one console line (1-127
printable ASCII) that loopTask runs through Console's own dispatch
(`Console.runRemote`), and the text LOG printed comes back on CHR_CONSOLE_OUT
b0a7000e (NOTIFY, [seq u8][flags u8: LAST 1, TRUNCATED 2, REFUSED 4][<= 128 B
text]). LOG tees the calling task's bytes into a 4 KB capture
(lib/Log/src/LogCapture.h); nothing in Log may call Serial directly any more.
`crash erase` and `zero force` (rcon::kConsoleOnly) and `log csv` / `crank
csv` / `crank dump` are refused before dispatch, checked against Console's own
tokenizer by test/remoteconsole_vectors.cpp. Crash phase BP_NotifyConsole 17.)

0.35.0 (2026-10-22, branch `feat/wifi-uplink`, NOT FLASHED:
the WiFi uplink on a 16 MB DevKit, docs/PLAN_WIFI_UPLINK.md. Two builds from one
tree: `batterybuddy` (4 MB, unchanged behaviour - only the version, the `wifi`
console reply and two crash-phase names differ from 0.34.1) and
`batterybuddy_wifi16` (16 MB: dual 3 MiB slots, LittleFS still 896 KB at
0x610000, core dump at 0x6F0000). wifi16 adds CHR_WIFI b0a7000c (84 B) and
CHR_WIFI_SCAN b0a7000d (184 B), handles StartWifiProv 0x06 (scan), SetWifi 0x07,
ForgetWifi 0x0F, SetUplinkToken 0x11 and WifiTestNow 0x12, and posts the sealed
Telemetry/RawState/Status frames as JSON to the app repo's `device-ingest` edge
function with a per-device bearer token - every 15 min parked, 60 s running,
never with a phone connected (except the app's own test), never in key-on or a
crank, never parked below 11.8 V, never under the PROVISIONAL heap thresholds
(72 KB free / 20 KB block, `wifi heap` overrides). Radio OFF between attempts.
TLS pinned to GTS R1/R4 + ISRG X1 (src/CaRoots.h). wifi16 also starts the BT
controller BLE-only (classic memory released) and takes Store's 32.9 KB scratch
at boot. Crash phases LP_Wifi 16, BP_NotifyWifi 15, BP_WifiRead 16 (the app's
crashReport.ts names them). Releases: `stable-wifi16` / `beta-wifi16`, published
only when the repo variable PUBLISH_WIFI16 is 'true'. Heap, power and range are
UNMEASURED - bench steps B0-B11 in the plan.)

0.34.x history: **0.34.0** (in progress on `feat/accuracy-0.34`, one commit per
accuracy-plan package; B1.8 FW-TEMP, 2026-10-20: one reader, one value - poll()
publishes the median of the last 3 good counts as `cachedCelsius()`, and the
crank record, log rows, telemetry and the zero stamp all take it instead of
reading the sensor themselves; a crank gets TEMP_VALID only for a finite,
not-stuck value at most 5 s old (`tempstuck::stampable`), so cranks from 0.34.0
are capture revision 4; a read more than 2 C from both reads before it is a
glitch that neither extends nor ends a stuck run (but while stuck, a read
equal to the stuck value always resets the recovery streak, glitch or not -
the 0.33.0 rule, so 0.34.0 never recovers earlier than 0.33.0 would); every 10 min Conf is read
back, and SD = 1 or a Conf that is not the last value written holds the reading
stuck at once (reason `conf`) and re-initialises the part - including the boot
look, where SD = 1 trips at once (`tempstuck::tripConfAtBoot`; if the restart
write fails, the latch is held on the frozen Temp value read at boot) and the
first poll() runs the periodic check rather than waiting 10 min; `temp` prints the
reason. KNOWN LIMIT of the median: any two consecutive bad reads on the same
side of the true value are published (the second is the median), identical or
not, even when each is flagged a glitch. No wire change. ACCEPTED TRADE-OFF: one Conf byte trips it, unconfirmed
- this bus has delivered an ACKed garbage transfer (the 41.25 C read), so one
corrupted Conf read also withholds the temperature until 3 moved reads, which
at a steady parked temperature can take many minutes (natural one-count runs
reached 16 min). That is the safe direction (a value withheld, never one
published), so it was kept as specified rather than adding a confirming
second read. A Conf latch taken before a boot's first good reading
(count = `kNoCount`) survives a reset like any other.
B2.6 FW-ANCHOR, 2026-10-20: which rested readings move the coulomb count -
`est::ocvAnchorDecision` (src/OcvAnchor.h): every reading is published to
RawState lastOcv*, but it anchors only with a measured temperature (NaN is
refused, never read as 25 C), and a 65-minute result (Extrapolated or
SettledTerminal) anchors only a counter with no anchor yet; RawState byte 2
bit 5, `kRawOcvUnanchored` (0x20), says the last reading did not anchor.
RawState byte 1 = anchored | kind << 1 | ageCode << 2 (kind 1 = a 12-hour
anchor taken THIS boot; a restored one is 0 whatever NVS says, C8; age code
1-31 h, then 4 h steps to 155 h, 63 = older or unknown, rounded up; 63 for a
restored anchor until the app has synced the clock this boot - an anchor
taken this boot ages from millis() alone, latched at 63 once past 155 h so the
49.7-day wrap cannot read small (the epoch age is consulted only after that
latch or for a restored anchor), and the wall-clock ends are widened by the
clock residual since the last sync: the stamp by 10 % (`soc::clockAllowanceS`),
the read by f/(1-f) = 11.1 % (`soc::clockAllowanceReadS`)); 0x00 exactly when
unanchored.
`learn()` is off (`soc::Tracker::kLearnEnabled = false`, D8) and the trip
window closes without learning; SocStore gains-blob version 2 resets v1
gains to the seeds after copying them to NVS key `gains_v1` (console `soc`
prints it; if that backup write fails nothing migrates, no save writes chg,
dsg or gver, and the next boot retries); new NVS keys `anc_k`, `anc_ep`,
`gver`, `gains_v1`. anc_ep is stamped only on a clock synced within a day
(Fresh/Good, `clockTrustedToStamp`), moved earlier by that allowance, else 0
(age 63 after a reboot). socstore::clear() keeps gains_v1; while the v1 gains are not yet backed up it
first copies chg/dsg into gains_v1, and if that write fails it refuses and
clears nothing. (It removes the other keys one by one, magic first, never
prefs.clear(), so a power cut inside it cannot take gains_v1 - B3.6.) The log's soc
is written only when anchored AND a capacity is set (as est.socPct). The app
decodes all of it since B1.4; flip `RAW_FLAG_034_PACKED.OCV_UNANCHORED` landed
with the vectors.
B3.6 FW-CAL, 2026-10-20: calibration provenance on the wire, in Config's last
spare capacity - byte 30 bit 2 (ITC_REPORTED, always set by 0.34), bytes 36-37
= itc as int16 in 0.1 count/degC, byte 28 bit 3 SHUNT_VERIFIED (only `cal shunt
<ohm> --ref`; a plain `cal shunt` clears it), bit 4 ZERO_FORCED (a zero stored
only by `zero force`; the next unforced zero clears it), bit 5 SELF_CURRENT_SET
(a `cal self <mA>` measurement AND `--bypass`, the P7 path test - amendment
C15; B4.7 then made 0.34.0 subtract it from the count and trip sums, never the
park, only under this bit). New NVS keys shver, izforce, iself,
ibypass (absent = false/0). calibratedAt is stamped by every successful `cal
volts`, zero (console or BLE), `cal shunt` and `cal itc`, and is 0 (no date)
while the clock has not been synced since power-on (src/CalibPolicy.h).
`zero measure [n]` (default 1024) prints the offset and the implied itc and
STORES NOTHING. The BLE zero averages 256 frames like the console. With itc
set, an unusable temperature HOLDS the last corrected zero instead of snapping
to the stamp (src/ZeroTemp.h); console `cal` prints the held seconds. Carried
in the same package: evaluate() refuses a fit whose raw formula is outside
10.5-13.5 V instead of publishing ocvExtrapolate's V2 fallback as Extrapolated.)
B4.7 FW-SAMPLER, 2026-10-21: the SOC counter integrates only current the
plausibility guard accepts (src/CurrentGuard.h: a positive rail >= 0.95 fs, a
negative rail with no voltage collapse, a charge above max(5 A, (V - 11.6) /
1 mOhm), and the first 8 conversions after a start or a failed frame are
blanked - refused, their seconds too, and only the start/re-init blanking is
kept out of the flag below, so refused time is never filled with the mean;
soc::passCharge). The 10-18 ground test's +1,200 A adds nothing now (it added
+11.9 points). Refusals since the anchor live in the tracker (NVS key `refs`)
and set RawState byte 2 bit 6, kRawCurrentRefused (0x40), above 1 s; console
`soc` prints them and the lifetime verdict counts. CrankGate refuses current
INTO the battery first (Reject::ChargeNotDraw; NaN and +/-inf draws fail
closed): over all 105 stored records exactly 733a #79-84 change, no real start
is lost (test/crankgate_shared_vectors.cpp, app crankGateVectors.json); three
in a row above 300 A latch FaultId::CurrentSign until a kept record. The clip
flag is cleared BEFORE the pre-trigger scan (crank::scanPreTrigger, 0.98 of the
clip in amps). Crank flags bits 7-15: REST_8H (8 h since max(last crank end,
ENGINE_RUNNING states, |I| >= 5 A), on a synced clock, with the clock residual
taken off both ends and a key-on episode younger than 120 s ignored; unknown -
no evidence since a reboot with no NVS `eng_ep` or one older than the newest
crank (a crank's epoch is a run's START and never stands in), or activity while
the clock was not synced THIS boot (the restored floor clock is not synced) -
is clear), CAPTURE_REV 4, LOST_LOG2. The self-current is subtracted from
the count and the trip sums (never the park) only under SELF_CURRENT_SET, i.e.
`cal self <mA> --bypass` after P7's path test (C15). New NVS keys `refs`,
`eng_ep`. The app decodes all of it (B1.4) and RAW_FLAG_034_PACKED.CURRENT_REFUSED
is true from this change.
B5.2 FW-LOG, 2026-10-21: with the engine off (classifier engineOn() false), a
Resting <-> ParkedActive/KeyOn edge asks Store for a log row at once
(`logtrigger::shouldRequestRow`, src/LogTrigger.h; `Store.requestRow()`), at
most one per 10 s (kRestLogIntervalS) - an edge inside the 10 s is latched and
asked at the end of it if the state is still across it (`logtrigger::EdgeLogger`,
review round 1), so a wake under 10 s has its end logged within 10 s of its
start rather than within ~1 s - never in the same epoch second as the
row before it (it waits 1.1 s after the last row: 1.0 s of millis can be 0.95 s
of the 5 %-corrected epoch, review round 2), through the flash hold and BEHIND any queued rows; it restarts
the cadence; nothing with the log off. Row format unchanged. The last OCV
reading (lastOcv*, method, V0-V2, extrapolation) is saved on every published
reading to NVS key `ocvsnap` (one 44-byte blob, magic 'OCVS', version 1,
CRC-32; src/OcvSnapshot.h; written by socstore::poll once the flash hold lifts,
outside the SOC magic) and after a reboot is PUBLISHED again - never anchored
(C9: no setSoc, RawState byte 2 bit 5 always set) - once the app has synced the
clock this boot; an epoch before 2020 or after now is refused, so is a reading
stamped on a boot whose clock the app never synced (its epoch is the floor
clock's; review round 1), a snapshot `soc clear` removed since boot is dropped,
so is one older than BLE.installedAt() (a battery swap power-cycles the board;
review round 2),
and a reading taken this boot first supersedes it. The rest clock and windows are NOT
restored, and g_last_ocv_method is not either (deviation from C9's text: it
would silence the first post-reboot reading of the same method). A zero
(console `zero` or BLE ZeroCurrent) with no stampable temperature (NaN, stuck,
older than 5 s) is REFUSED; `zero force` stores it unstamped with ZERO_FORCED
set (`calpol::zeroTempVerdict`). ZERO_FORCED (Config byte 28 bit 4) therefore
has TWO meanings from 0.34.0: forced past the offset band, OR stored unstamped
with no usable temperature (T0 byte 29 = 0x80 beside it); the app's
contract.ts CalFlag.ZERO_FORCED and Diagnostics "Zero forced" text describe
only the first (hand-off to B5.3, review round 2). Console `soc` prints "last
OCV at boot" (the PREVIOUS boot's snapshot, decoded once) and "newest OCV this
boot" (what a reboot will restore). New NVS key `ocvsnap` (in `clear()`'s list).
No wire change.
0.33.0 (2026-10-20: a temperature that has not moved one
LSB for 30 min of engine running or 3 h at any time is withheld - NaN to every
consumer, no TEMP_VALID on cranks, INT16_MIN in telemetry and log rows - until
3 readings in a row move off it (held across resets in RTC memory), and
RawState byte 2 bit 4, `kRawTempStuck`, says why; the app must add
`RawFlag.TEMP_STUCK = 1 << 4` to show it. A failed I2C data phase is NaN, not
the library's uninitialised buffer. `temp conf` / `temp reinit` on the console).
0.32.0 (2026-10-20: a crank whose r_int is NaN - no usable dip dI or
dV, e.g. the current amp clipped at the 1200 A rail - goes out as 0xFFFFFFFF,
`kRintNotMeasured`, on CrankRecord bytes 28-31 instead of 0 ohms; the app must decode it
to null). 0.31.2 (2026-10-09: a battery swap also clears the board's SOH
estimate - the smoother and the published figure were the old battery's - and the
boot-time SOH no longer comes from the old battery's last crank; the new battery's
first Rin seed survives a power cut, including a clear and a seed saved together;
Sampler.begin() runs with the ADC offline again, so crankCount reports the cranks on
flash). 0.31.1 (2026-10-09: a re-commission - a new install date
or rating from the app - clears the Rin baseline and `kRawRinJump` at once, so a
battery swap no longer carries the old battery's "sharp rise" over, and no crank
the old battery took (by crank seq, not clock) can re-seed it at the next boot;
`rintrend::recommission`, test/socstore harness).
0.31.0 (Luke-feedback audit fixes, 2026-10-09: the SOC
counter integrates the sampler's full-rate mean rather than one conversion per
loop pass; r_int's dI is measured from the pre-crank current; a sharp Rin rise
between gated cranks sets RawState byte 2 bit 3, `kRawRinJump`, from a
baseline persisted in NVS - src/RinTrend.h). 0.30.2 keeps 0.30.1's bounds buffer off the summary
ring's load() frame, which can run on the sampler task's 4 KB stack during a
crank save; 0.30.1 made a history download decide whole log segments from
their epoch bounds instead of reading all 10,000 rows before its first frame -
docs/PLAN_0.30.1_HISTORY_PROBE.md - on top of 0.30.0's D4 storage layout,
which ends the crash after every crank, 0.29.2's boot report and 0.29.1's zero
guard). The first
0.30 boot migrates the pre-0.30 files once (STORAGE_POLICY.md). 0.28.0 was
published to `stable` on 2026-10-01 at 20:22 UTC (release run 23, git 5f6b6f4);
0.29.1 was on stable by 23:20 UTC. Verify against `src/Version.h` and
`firmware_releases` rather than trusting this line.
