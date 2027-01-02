# CLAUDE.md - BatteryBuddy firmware

Loaded automatically in every session on this repo, local or cloud.

## What this is

The **live** firmware for the BatteryBuddy board (the V2.8 PCB going forward): an ESP32 in a car's engine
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
pio run                     # the real ESP32 build (16 MB table, no WiFi, env batterybuddy_wifi16, the only env)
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

**On a computer that builds other PlatformIO projects too** (Luke's laptop, 2026-12-28): every
ESP32 project shares `~/.platformio/packages`, each build swaps in the versions its own platform
pins, and whichever project is building or flashing at that moment breaks (`can't open file
esptool.py`, a missing header). So `platformio.ini` reads `~/.pio-batterybuddy.ini` when that
file exists (`extra_configs`). On such a computer it holds only `[platformio]` and
`packages_dir = ~/.pio-batterybuddy` - a SHORT path, or every Windows compile fails with
`CreateProcess: No such file or directory` - and this project keeps its own copies. With no
such file nothing changes, and CI has none. ⚠️ ANYTHING ELSE PUT IN THAT FILE CHANGES THE BUILD ON
THAT COMPUTER ONLY, UNDER THE SAME VERSION NUMBER. PlatformIO's Python stays shared, and the
upload uses it: esptool 4.11 runs from this project's own folder and takes only pyserial and
intelhex from there (checked by importing esptool, its commands and its loader), so a change to
`bitstring`, which another project's eFuse script tripped over that day, does not reach it.
The image carries that folder's path 27 times (the Arduino core's own file names, in its error
strings), so its size moves with the path's length, about 27 B a character: 0.50.0 before its
review was 1,499,936 B built from that 32-character folder and 1,500,080 B from the 37-character
one the flash table's row was measured in. Static RAM does not move. With the reviews' fixes
(2026-12-31, six passes) it is 1,508,048 B from the 32-character folder.

⚠️ **A MERGE TO `main` PUBLISHES TO `stable-wifi16` AND `stable`, AND EVERY PHONE
CONNECTED TO ANY BOARD IS OFFERED IT** (`.github/workflows/firmware-release.yml`). Merge
only what Chris has flashed.

Flashing and anything touching the board is Chris's - a cloud session has no USB,
no serial, and no ESP32.

## Flash budget

Since 0.46.0 (Chris, 2026-11-05: "I just want this to work consistently"): one build every
board runs. Env `batterybuddy_wifi16`, `partitions_wifi16.csv`: two 3 MiB app slots, 896 KB
spiffs at 0x610000 (the waveform filesystem), nvs/otadata, core dump at 0x6F0000, under a
**16 MB header**, with WiFi compiled out (`BB_WIFI=0`). A 16 MB header crash-loops a 4 MB
module before `setup()` (`spi_flash: Detected size(4096k) smaller than the size in the binary
image header(16384k). Probe failed.`), so `scripts/check_flash_size.py` reads the chip before
every USB upload and refuses a smaller one, and prints the version it is about to write.
0.45.0 alone used `partitions_ota.csv` (4 MB, 1.5 MiB slots); boards flashed with it keep
that table and take 0.46.0 by OTA (an OTA never touches the bootloader or the table).

**The image must fit the SMALLER slot, 1.5 MiB (1,572,864 B)**, because the same image goes to
boards on both tables. `scripts/release_publish.py` (`APP_PARTITION_BYTES`) refuses one that
does not; the link limit (`board_upload.maximum_size`) is this table's 3 MiB. **At 90 % of
1.5 MiB, flash decides features again**: WiFi does not fit (0.44.0 with it was 2,012,929 B).
Record image and static RAM in the table for every version.

| build | image | % of slot |
|---|---|---|
| 0.35.0 (16 MB table, 3 MiB slots; WiFi + TLS + HTTPClient + uplink; static RAM 108,600 B, +23,524 B over the 4 MB build) | 1,999,933 B | 63.6 % |
| 0.36.0 (+2,128 B over 0.35.0; static RAM 108,640 B) | 2,002,061 B | 63.6 % |
| 0.36.0 + remote console (static RAM 112,912 B, +4,272 B: 4 KB less heap for the uplink's PROVISIONAL 72 KB gate) | 2,005,781 B | 63.8 % |
| 0.36.0 final (static RAM 112,904 B) | 2,005,545 B | 63.8 % |
| 0.37.0 (static RAM 112,904 B, unchanged) | 2,005,857 B | 63.8 % |
| 0.38.0 (+940 B over 0.37.0; static RAM 112,920 B, +16) | 2,006,797 B | 63.8 % |
| 0.39.0 (+1,932 B over 0.38.0; static RAM 112,928 B, +8) | 2,008,729 B | 63.8 % |
| 0.40.0 (+560 B over 0.39.0; static RAM 112,928 B, unchanged) | 2,009,289 B | 63.9 % |
| 0.41.0 (+3,408 B over 0.40.0; static RAM 113,592 B, +664) | 2,012,697 B | 64.0 % |
| 0.42.0 (the 4 MB env and table removed; comments and one OTA error string; +0 B over 0.41.0; static RAM 113,592 B, unchanged) | 2,012,697 B | 64.0 % |
| 0.43.0 (ADC OSR 512: 128 us, 7812.5 SPS; CLOCK written explicitly to 0x030A and read back; capture rev 4->5; OTA gate a confirm RATE over uptime; RateWatch; +16 B over 0.42.0; static RAM 113,608 B, +16; bench checks NOT performed, on Chris's instruction - see Current version) | 2,012,713 B | 64.0 % |
| 0.44.0 (conversion path no longer prints; SAMPLES_LOST no longer refused at est::sohGate; static RAM 113,624 B) | 2,012,929 B | 64.0 % |
| 0.45.0 (4 MB table, 1.5 MiB slots, 4 MB header; BB_WIFI=0; ADC back at OSR 1024; static RAM 90,100 B) | 1,419,417 B | 90.2 % of 1.5 MiB |
| 0.46.0 (16 MB table and header; BB_WIFI=0; OSR 1024; seq floor per crank, `crank floor`; firmware.bin 1,428,480 B, the size release_publish.py checks; static RAM 90,108 B) | 1,421,901 B | 90.4 % of 1.5 MiB |
| 0.47.0 (park sleep: ParkSleep.h incl. AdvGate, ParkStore, GAP-event-driven advertiser, Silent failsafes, `park` console; +11,232 B over 0.46.0; firmware.bin 1,439,712 B, 91.5 % of 1.5 MiB; static RAM 90,252 B, +144) | 1,433,133 B | 91.1 % of 1.5 MiB |
| 0.48.0 (deep sleep: SleepCycle.h, SleepPolicy.h, SleepAuto, SleepMode, CHR_SLEEP, opcodes 0x1D/0x1E; +34,032 B over 0.47.0; firmware.bin 1,473,872 B, 93.7 % of 1.5 MiB, 98,992 B left; static RAM 91,204 B, +952) | 1,467,165 B | 93.3 % of 1.5 MiB |
| 0.49.0 (auto zero: AutoZero.h, ZeroStore, Calib's two automatic setters, soc::Tracker::replaceRestCharge, `zero auto` console; +14,944 B over 0.47.0; firmware.bin 1,454,656 B, 92.5 % of 1.5 MiB, 118,208 B left; static RAM 90,796 B, +544. Measured with 0.48.0 merged in: firmware.bin 1,488,352 B, 94.6 %, static RAM 91,748 B) | 1,448,077 B | 92.1 % of 1.5 MiB |
| 0.50.0 (0.48.0 + 0.49.0 + the diagnostics: CrankDiag.h, Ripple.h, ChargeDiag.h, DiagStore, CHR_DIAG, `diag`; +11,728 B over those two merged; firmware.bin 1,500,080 B, 95.4 % of 1.5 MiB, **72,784 B left**; static RAM 93,508 B, +1,760 over the two merged and +3,256 over 0.47.0) | 1,493,381 B | 94.9 % of 1.5 MiB |
| 0.50.0 with the 2026-12-30/31 review's fixes (the state of charge, the park's sums and the clock's last sync carried through a sleep, the kept REST_LOAD, the signed scale, the charger rule and the baseline-only retraction in AutoZero.h, a drive's start kept through a restart; and from the fifth and sixth passes the figure's time asleep kept with it, the snapshot stamped again at a clock step, the partial drive, the 65-minute hold and the kept judged drive; +8,104 B; ⚠️ MEASURED FROM THE 32-CHARACTER PACKAGES FOLDER, where the row above is 1,493,237 B and 1,499,936 B: firmware.bin 1,508,048 B, 95.9 % of 1.5 MiB, **64,816 B left**; static RAM 94,028 B, +520) | 1,501,341 B | 95.5 % of 1.5 MiB |

**Where 0.50.0's image goes** (from `firmware.map`, 2026-12-28). Bluetooth is 52 % of it: the
Bluedroid host `libbt.a` 584,753 B (39.3 %), the controller `libbtdm_app.a` 125,736 B, the Arduino
BLE library 42,823 B and our `Ble.cpp` 28,246 B. Our own code (`src`, `lib/Ble`, `lib/Log`,
`lib/Fault`) is 259,562 B (17 %), `libc.a` 95,178 B, and nothing else passes 3 %. **The same tree
with `BB_WIFI=1`** (a scratch build, not a release; it compiles as it stands): firmware.bin
2,093,568 B, 133.1 % of the 1.5 MiB slot and 66.6 % of the 3 MiB one; WiFi, TLS and the uplink
cost 593,488 B; static RAM 117,016 B. ⚠️ SO WiFi CANNOT BE MADE TO FIT 1.5 MiB BY TRIMMING OUR
CODE: it is 520,704 B over, twice everything we wrote. It needs the 3 MiB slots (boards on the
16 MB table). The only lever of that size is the BLE stack: NimBLE-Arduino's README claims about
half Bluedroid's flash and one independent sketch measured 412 KB less, which would still leave
WiFi about 110 KB over the small slot, and means porting all of `Ble.cpp` and re-proving every
BLE path on a board.

**287,781 B of `libbt.a` (19 % of the image) is code this firmware never calls** (counted object
by object from the same map): 168,056 B in 102 files that serve only Classic Bluetooth (A2DP,
AVRCP, HFP, SPP, RFCOMM, SDP, the SBC codec) and 119,725 B in 37 files of BLE Mesh. The linker
keeps them because the Arduino core's prebuilt Bluedroid was compiled with both switched on (its
`sdkconfig.h`: `CONFIG_BT_CLASSIC_ENABLED 1`, `CONFIG_BLE_MESH 1`) and its profile table in
`btc_task.c` names their handlers (the map's "included to satisfy" lines: `btc_spp_call_handler`,
`btc_ble_mesh_prov_call_handler`), so no flag in `platformio.ini` drops them. A Bluedroid built
with `CONFIG_BT_CLASSIC_ENABLED` and `CONFIG_BLE_MESH` off would - Arduino as an ESP-IDF
component, or a core rebuilt with esp32-arduino-lib-builder - with `Ble.cpp` unchanged. NOT
TRIED: every sdkconfig value the prebuilt core chose becomes ours to match, and boot, BLE, OTA,
the core dump and LittleFS are to prove again on a board. It is a lower bound
(files shared with BLE shrink too, not measured): 0.50.0 would be about 1,212,000 B, 77 % of
1.5 MiB, and the WiFi build still about 233 KB over it. The GATT client, 25,608 B, is unused as
well (the board is only a server); `BLEDevice::init` guards it with `CONFIG_GATTC_ENABLE`, but
whether the rest of the Arduino BLE library builds without it is not checked.

**The table planned for when WiFi comes back** (Luke, 2026-12-28: "plan to allocate 2MB for
storage, 8MB for firmware and the rest as needed", "plenty of wiggle room for anything we want to
add"; and until then, "for now, leave it alone"). ⚠️ NOT BUILT: `partitions_wifi16.csv` is still
the only table, and nothing below exists in the tree.

| partition | offset | size | |
|---|---|---|---|
| nvs | 0x9000 | 0x5000 | where it is now, so calibration, settings and the crank floor survive |
| otadata | 0xE000 | 0x2000 | where it is now |
| app0 | 0x10000 | 0x400000 (4 MiB) | 3 MiB today |
| app1 | 0x410000 | 0x400000 (4 MiB) | 3 MiB today |
| spiffs | 0x810000 | 0x200000 (2 MiB, 512 blocks) | 0xE0000 (224 blocks) at 0x610000 today |
| coredump | 0xA10000 | 0x10000 | 0x6F0000 today |
| not allocated | 0xA20000 | 0x5E0000 (5.9 MiB) | 9 MB today |

What it brings with it: (1) a table reaches a board only by USB, so a board in a car keeps the
table it has. Today's 3 MiB slots already hold the WiFi image (67 %), so this table is headroom,
not a condition for WiFi. (2) The store moves, so it starts empty; numbering survives (0.46.0).
(3) A bigger partition stores nothing more by itself: `flash::kPartitionBlocks`, the ring sizes
and their static_asserts in `src/FlashLayout.h`, test/flashlayout_vectors.cpp and the storage
harness's 224 blocks (test/littlefs/shim/HarnessShim.h) change together. 288 more blocks are 32
more waveforms if they all go there. (4) Also `board_upload.maximum_size` in platformio.ini,
scripts/test_partitions.py, and the core dump address in CrashReport.cpp's printed command and
in the one below. (5) `APP_PARTITION_BYTES` in release_publish.py stays the SMALLEST slot any
board offered the image has: 1.5 MiB for as long as one image also goes to the 4 MB table.

**Releases go to BOTH channels of a tier** (0.46.0): a push to main publishes the one image to
`stable-wifi16` and `stable`, a manual run to `beta-wifi16` and `beta` (firmware-release.yml,
`TIERS` in release_publish.py, which refuses a lone channel and inserts both rows in one
statement; `release_check.py` gates each channel). The app's `firmwareChannelFor` asks
`stable-wifi16` of a board with GATT.WIFI and plain `stable` of one without: 0.45.0/0.46.0
have none, boards still on 0.35-0.44 WiFi builds do. Plain `stable` was frozen at 0.41.0
before this. Turning `BB_WIFI` back on makes an image that cannot go to plain `stable` - a
channel decision as well as a flash one. `docs/PLAN_WIFI_UPLINK.md` is the uplink's plan.
`ESP.getFlashChipSize()` (DeviceInfo.flashMb) reads the chip's JEDEC ID in this core, so a
16 MB module reports 16, and the app's WiFi screens may offer it "the wifi16 build" that no
env builds now.

**A board takes its table only by USB, and moving tables empties its crank store.** USB-flashing
moves `spiffs` between 0x310000 and 0x610000 (found by label), where LittleFS mounts whatever
is there or formats it empty. **From 0.46.0 crank numbering survives that**: `Store::saveCrank`
raises the NVS floor (`bbclock`/`seqfloor`) to each crank's seq before writing either file,
and the counter seeds from max(both rings, floor), so a wiped store continues above the last
crank the board ever recorded. Only an NVS erase (`erase_flash`) restarts it. Boards whose
store was wiped BEFORE running 0.46.0 have no floor: `crank floor <n>` (console or the app's
remote console) raises it to the phone's highest seq for that board, so the next start is
n + 1 and is not dropped by the app's INSERT OR IGNORE on (device, seq). Board 1c8f5733cfae
lost two starts that way on 2026-11-05.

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

**0.49.0 takes the zero from the car's own rest instead** (`src/AutoZero.h`,
`docs/AUTO_ZERO.md`; Luke, 2026-12-28; on by default). ⚠️ ENGINE-OFF IS STILL NOT
ZERO CURRENT, AND AN AUTOMATIC ZERO DOES NOT MAKE IT SO: the first one calls
whatever the car draws at rest "zero", so the rest reading no longer measures the
standing draw (Config ZERO_AUTO says so), and the count reads high by it until
`zero auto draw <mA>` gives it a clamp-meter figure. After the first zero the rule
is one-sided - a rest that reads LOWER than the zero by more than the gate is a
load and is never absorbed. Do not make that rule symmetric, and do not widen
ZeroGuard's band for the first zero: those two are all that stop a real drain
being zeroed away. The other direction has one guard too, added in review: a
battery held at `autozero::kRestCeilingV` (13.0 V) or more is on a charger, and
gives no first zero and no step up past the gate. ⚠️ THE CURRENT SCALE IS
NEGATIVE ON EVERY BOARD (`kCurrentSign`): see the fault below before touching
anything that turns amps back into counts.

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
**0.47.0:** the same remote console runs `park ...`, so any central in range can turn park sleep
off, or set `park silent 1` so a board stops advertising after a day parked (it still wakes on a door,
key, crank or charge). `park adcduty` is console-only.
**0.48.0:** SetSleepConfig (0x1D) and SleepNow (0x1E) let any central in range turn automatic deep
sleep on or off, change its settings, or put a parked board to sleep, and the remote console runs
`sleep ...`, `sleep auto now force` included. A sleeping board can be reached for a few seconds a
minute and can miss an engine start.
**0.49.0:** it also runs `zero auto ...`: any central in range can switch auto zero off, tell it the
car's standing draw is anything from 0 to 500 mA (the rest reading and the count then carry that),
drop its tempco fit, or `zero auto restore` the last zero taken by hand - a forced one included, but
only one an operator stored on this board before.
**0.50.0:** CHR_DIAG (b0a70010) is READ-only and `diag` changes nothing, so they give a central in range
nothing new to do - but it can read how the starter and the charging system are doing.
**0.50.0's review fixes widen SetTime:** the last sync is carried through a deep sleep, and a time set back
below the saved floor is no longer undone at the next boot (`clockmath::floorIsStale`). So a wrong time from
any central in range now outlasts the boot it was sent in: every wake resumes it with TIME_SYNCED set, and it
stamps log rows and cranks and decides REST_8H until a phone syncs again or the board loses power. Before,
the next boot - on a sleeping board the next wake, a minute later - stepped the clock back up to the floor.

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
  the seq is assigned: `kMinCrankAmps`, `kMaxCrankRestV`, `kMinCrankVminV`.
- `AdcSense::begin()` had to become `reinit()` - ADL resolves `begin()` to
  `std::begin`.
- **The ~13 s connect-time resets (0.23.0-0.25.0) are NOT solved.** They are real
  resets, ~11 s after ANY app sync starts, consistent with the 10 s task watchdog
  (`esp_task_wdt_init(10, true)`). It watches loopTask, the sampler, and IDLE0
  (`CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0=y`). Which one starves is unknown.
  Read `docs/RESET_INVESTIGATION_2026-10-01.md` before touching this. From
  0.29.0 every reset describes itself: `crash` on the console, and DeviceInfo
  bytes 16-29 to the app (src/CrashReport.h).
- **Every panic leaves an ELF core dump** in the `coredump` partition (0x6F0000,
  64 KB; `CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH=y`). Read it over USB without
  reflashing:

  ```bash
  esptool.py --chip esp32 read_flash 0x6F0000 0x10000 coredump.bin
  esp-coredump --chip esp32 info_corefile --core coredump.bin --core-format raw firmware.elf
  ```

  Boards still on the old 4 MB table keep it at 0x3F0000. The ELF must be the exact build that crashed. Release CI keeps it as a run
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
- **A PURE HEADER'S TEST IS ONLY AS REAL AS THE NUMBERS FED TO IT, SIGN INCLUDED.**
  0.49.0's auto zero passed 96 host checks and could not have taken one zero on
  a board. `AdcSense.ampsPerCount()` is NEGATIVE, about -143 uA, on every board
  built (`kCurrentSign = -1`: the sense leads are reversed and the sign is
  turned over in code, so a load RAISES the raw counts). ZeroStore.cpp marked a
  pass usable only for `apc > 0`, AutoZero.h's judge() refused a non-positive
  scale, and the suite fed +143.05e-6. Found on 2026-12-30 by reviewing the
  whole branch against `main` before merging, with twenty-three other faults of
  the same kind over six passes: right in the pure header, wrong where it meets the board or the app
  (CHANGELOG.md, "Found in review"). ⚠️ AND TEN OF THE FIXES WERE THEMSELVES
  WRONG OR INCOMPLETE, found only by reviewing the fixes: review a fix as hard as the fault.
  One of those was caught by the reboot harness before any reviewer saw it (a retry gate the boot's
  own first save had armed): a fix to Arduino-bound code is worth a harness that runs the real file. Feed a pure header the board's own values,
  run anything that depends on a sign both ways, and read the glue, not only
  the header. Three more from that review to keep in mind:
  - **Every timed wake of a sleep cycle is a boot.** Anything "once per boot"
    happens 1,440 times a day (the clock floor did), anything in RAM is gone
    every minute (the state of charge, the last clock sync, REST_LOAD were), and
    anything read "at boot, before the first temperature" is uncorrected on every
    wake (the probe's current was). RTC memory with a magic and a CRC is what
    carries a fact through; NVS per wake is never the answer.
  - **`ota::confirmPending()` is asked every loop pass and must not read NVS.**
    An NVS read is a flash read with the cache off on both cores.
  - **The app that is already released reads the wire too.** An automatic zero
    that re-dated the calibration (Config bytes 24-27) would have made it treat
    every resting reading as taken before the voltage was calibrated
    (app `socCharge.ts`, `chargeCalFromSnapshots`). Before changing what an
    existing byte means or how often it moves, read what the app does with it.

## Layout

```
src/      Arduino-bound: Sampler AdcSense TempSense Calib SocStore Clock Store Ota
          Console Monitor StatusLed LEDInterface CrashReport BootLog FsOps SleepMode SleepAuto main
          PURE (host-tested, gnu++11-checked): Estimate OcvWindows RestWindow
          VoltScale Soc RinTrend CarState CrankRecord CrankGate CrankAnalysis CrankSlots
          CrankLayouts StorePolicy ClockMath OtaPolicy Crc32 LogSample LogCodec
          Live CrashReport.h Version FlashLayout I2cRegs TempStuck OcvAnchor
          CalibPolicy ZeroTemp CurrentGuard LogTrigger OcvSnapshot RestDespike
          WifiPolicy UplinkPayload CaRoots (0.35.0, the wifi16 uplink) ParkSleep (0.47.0)
          SleepPolicy SleepCycle (0.48.0)
          AutoZero (0.49.0) CrankDiag Ripple ChargeDiag (0.50.0)
          ParkStore (Arduino: park sleep's NVS "bbpark" and the `park` command)
          ZeroStore (Arduino: auto zero's NVS "bbzero" and the `zero auto` command)
          DiagStore (Arduino: the diagnostics' results, the `diag` command, the last drive in RTC memory)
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
docs/     HARDWARE_FINDINGS PLAN_ESTIMATORS_AND_POWER PLAN_PARK_SLEEP STORAGE_POLICY
          RESET_INVESTIGATION_2026-10-01 SLEEP_BACKBONE (deep sleep, its bench checks)
          APP_SLEEP_INTEGRATION (deep sleep, what the app must do)
          AUTO_ZERO (0.49.0: the rules, the app's four bits, checks on a car)
          DIAGNOSTICS (0.50.0: starter, engine and charging) APP_DIAGNOSTICS_INTEGRATION (what the app must do)
          APP_HANDOFF (the index of the three app guides, for whoever updates the app)
scripts/  run_host_tests.sh, release_check.py, release_publish.py (+ tests)
          ocv_replay/ - the real-rest replay behind docs/OCV_DESPIKE_2026-10-27.md (bb-read, read-only)
partitions_wifi16.csv (the table)   partitions_ota.csv (0.45.0's)   platformio.ini
CHANGELOG.md  each version's notes in plain words, from 0.48.0 (see How to work)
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
  4.3: 1 before 0.29.0, 2 for 0.29-0.30, 3 for 0.31-0.33, 4 for 0.34-0.42 and again from 0.45.0,
  5 for 0.43-0.44, OSR 512, never recorded on a board. 0.45.0 is the 0.42.0 capture plus
  0.44.0's no-print fix, which removes lost conversions that read r_int 2-4 % low on a
  few earlier cranks; it stays 4 so the app pools it, a call for Chris). Every
  record carries it in flags bits 8-11, and the app splits resistance trends at
  each revision; a change shipped under the old number pools two different
  measurements as one. test/guardratchet_vectors.cpp pins it any-change, so the
  bump is its own visible edit.
- Any merge needs a version bump, even a console-only one:
  `scripts/release_check.py` refuses to publish a version that is not newer
  than the live one.
- **The notes a phone shows before an update are the merge commit's message.**
  firmware-release.yml hands `github.event.head_commit.message` to
  release_publish.py as `NOTES`, the first 2,000 characters go into the release
  row, and the app prints them on its Firmware screen. 0.47.0's read "Merge pull
  request #60 from ... Firmware 0.47.0: park sleep ...". `CHANGELOG.md` (from
  0.48.0) keeps each version's notes in plain words and a block sized for that
  message: add the version's entry in the same change as the bump, and paste the
  block when merging.

Current version: **0.50.0** (2026-12-28, on 0.49.0; branch `feat/diagnostics`, which holds 0.48.0, 0.49.0 and
this together. ⚠️ PUSHED TO `main` ON 2027-01-01 ON LUKE'S EXPLICIT INSTRUCTION, WITH NO PULL REQUEST AND BEFORE ANY BOARD HAD RUN IT: THE BENCH CHECKS WERE NOT PERFORMED, AND THE APP'S SLEEP AND ZERO_AUTO HANDLING WAS NOT RELEASED FIRST. NOT FLASHED, NOT MEASURED; docs/DIAGNOSTICS.md, and
docs/APP_DIAGNOSTICS_INTEGRATION.md and docs/APP_HANDOFF.md for the app. Starter, engine and charging
diagnostics, on Luke's request. ⚠️ EVERY LIMIT IS PROVISIONAL: set from the four healthy starts in
test/fixtures and NO faulty one; the faults in the tests are injected by hand. (1) A START
(`src/CrankDiag.h`, pure, test/crankdiag_vectors.cpp): the sampler analyses each record in finishCrank,
BEFORE the save, on a static `crankdiag::Work` (the task's stack is 4 KB), and keeps eight bytes in
`CrankMeta::reserved` - the record stays 96 bytes, the wire summary 64, and `kCaptureRev` stays 4 because
nothing the record measures has changed. Levels are fractions of the start's own cranking level (the mean
100-400 ms after the inrush): closed at 0.6, open under 0.25 for 2 ms. A closure after more than 0.3 s open
is another turn of the key (7402 #4 really has two); after less it is a RESTRIKE (solenoid). A sample under
0.6 of its +/-10 ms surroundings and back over 0.8 within 5 ms is a DROPOUT (commutator), flagged at three,
and NOT LOOKED FOR in a record wider than 256 us a point. Strokes are the peaks of a 5 ms average past an
8 % hysteresis: their median spacing is the cranking speed in strokes a minute (rpm = that x 2 / cylinders,
which the board does not know). Compression balance is judged only with 8 strokes, the first and last left
out - A NORMAL START HAS 2-4 AND IS NOT JUDGED - and flagged at 75 % of the median. (2) A DRIVE
(`src/Ripple.h`, `src/ChargeDiag.h`, pure, test/chargediag_vectors.cpp) opens at every finished crank (or at
the first charging voltage) and closes after 120 s with no running engine. The sampler folds every
conversion outside a crank into 64-conversion windows (16.4 ms) and their peak-to-peak into a histogram
under g_mux; `Sampler.rippleTake` hands it to loopTask each pass. Per drive: mean and highest charging
voltage, seconds under 13.4 V and at 14.8 V and 15.0 V or more, MEDIAN ripple in volts and amps (never one
window: healthy single windows reach 239 mV against a 250 mV line), amps into the battery 10, 60 and 300 s
after charging began with the Ah in those 300 s (no verdict), and sag: under 13.0 V with over 10 A out for
10 s or more after it had been charging. ⚠️ THE VERDICTS FOLLOW THE APP'S OWN FIELD RULES AND MUST NOT
CONTRADICT THEM (app alerts.ts R4, E45): the low line is 13.4 V less 18 mV/degC above 25 and wants ten
minutes, because 733a charges at 13.3-13.5 V hot; the high line 14.8 V plus 18 mV/degC below 25, one minute
at a stretch; SAG also wants 40 mV of ripple, because an engine stopped with the key on reads like a dead
alternator. (3) `src/DiagStore` holds the newest start, the drive in progress and the last finished one
(kept in RTC memory through a reset); nothing writes flash or NVS. Console `diag`. (4) Wire: CHR_DIAG
b0a70010, READ, 110 bytes (`wire::packDiag`): a 28-byte start block and two 40-byte drive blocks; 16
characteristics now, inside the 48 handles. (5) The app guide carries three finished TypeScript files - the
decoder, the SAME start analysis for waveforms the app holds (marks for its graph, every past start), and
the alerts, chart spans and report lines - type-checked and run against these golden bytes and the four
real starts: change CrankDiag.h and that guide together. Simulated: one closure and no dropout on all four
real starts; 27 injected notches counted; one weak cylinder of four found as every fourth stroke at 50 %.)

⚠️ REVIEWED 2026-12-30/31, BEFORE ANY MERGE: twenty-four faults found across 0.48.0-0.50.0 in SIX passes and
fixed on the branch, and ten faults in earlier passes' own fixes. ⚠️ THE SIXTH PASS STILL FOUND FIVE (10, 7, 5, 5, 4,
5): THE RATE HAD NOT FALLEN TO ZERO WHEN THE REVIEWING STOPPED, AND THE SIXTH ROUND'S FIXES ARE UNREVIEWED. Review
again after the bench checks - IT WAS MERGED ON 2027-01-01 WITHOUT THEM AND WITHOUT THAT REVIEW (CHANGELOG.md has the faults in plain words; "Hard-won
faults" above has the lesson). What the code does NOW, where
it differs from the three paragraphs here and below: (a) AUTO ZERO takes a scale of either sign
(`autozero::scaleOk`, `rawCounts`; sizes use `fabsf`, directions the sign; every scenario in
test/autozero_vectors.cpp runs twice). A window whose mean voltage is `kRestCeilingV` 13.0 V or more gives no
first zero, no step up past the gate (`Verdict::Charging`) and no tempco point. `calpol::onAutoZero` and
`Calib::setCurrentTcAuto` do NOT move the calibration date. REST_LOAD is kept in RTC memory
(`autozero::RestKept`): a load sets it, a rest at the car's usual draw clears it, a charger or a refused reading
leaves it (`restLoadAfter`), and switching auto zero off clears it. A rest is judged with the draw its zero was
STORED with (`Standing::drawA`, NVS `zd`): a changed `zero auto draw` is written in at the next known rest and
is never read as current. `zero auto restore` moves the kept stamp by any `cal temp` change since (NVS `mzo`,
`rebasedStamp`). At known rest only the count's BASELINE is taken back - the median of the window's bins of
counted current times the seconds counted (`Window::chgAs/dsgAs/countedS`), so a real load inside a calm window
stays counted - and never what closeWindow()'s clamp discarded (`soc::Tracker::clampLostPts`, passed to
`replaceRestCharge`). The simulated figures move a little with that: 4 unanchored days read +7.5 with the draw
unknown and 0.0 with it typed in. (b) A DRIVE with seq 0 - charging voltage with no start seen, which is also what a battery
charger looks like - is measured and never judged (`chargediag::judged`); the app module's `driveJudged()` is
the same rule. So a restart mid-drive must not lose the start: DiagStore keeps the open drive's seq in RTC
memory and `Watch::resume()` gives it to the drive that shows charging within 120 s of the boot
(`chargediag::resumeSeq` also takes a crank saved to flash under 120 s before the boot). A drive closed by the
next start is kept (`Watch::started` returns it). (c) SLEEP: the state of charge goes down with the board in
`sleepcycle::Carry` (magic SCY2; `carrySoc`, `carriedSoc`) and is resumed in setup() with `restoreSoc`, so it is
REPORTED AS RESTORED; each timed wake past 12 h of rest re-anchors and replaces it. It ages by TIME ASLEEP,
added up ACROSS cycles (`socSleptS`, `socSlept`; SleepAuto keeps the tally through a full wake), and is refused
past 12 h of it. The last clock sync is carried in RTC memory (`clockmath::SyncCarry`) and taken back ONLY on
`ESP_RST_DEEPSLEEP`, BEFORE begin()'s floor test, which therefore compares the floor with the CORRECTED clock
(`floorAhead`; a floor ahead of even that drops the sync for good). Drift is never learned from a carried sync
(`driftBaseEpoch`), and only an ACCEPTED SetTime clears that mark. So TIME_SYNCED and `clockTrusted()` now
survive a sleep and nothing else. A floor the last sync set the clock back BELOW is older than that sync (the
RC oscillator ran fast while the board slept): the sync records it (`staleFloorAtSync`) and no boot steps the
clock up to it while it is still the floor in NVS (`floorIsStale`) - after a crash too, which is why the
record outlives one, marked `interrupted` so that only its status ends. The park's four sums go down with the
board as well (`carryPark`, `soc::Tracker::restorePark`), and setup() calls `Store.setSoc` so the first log row
of a boot - a timed wake's only row - carries the state of charge. On a cycle's wake the carry decides ALONE:
a figure it refuses is not kept from NVS either (`soc::Tracker::dropAnchor`). A sync over 30 days old survives
a floor step (`clockmath::correctionOff`: the correction is off by then). The idle clock's return to zero is
kept in RTC memory until NVS has it (`kIdleZeroMark`), and a power-on or brownout boot starts it at zero
(`sleepcycle::idleAtBoot`): a start that browns the board out restarts the 48 h. `socstore::poll` re-stamps an
anchored figure that has not moved every 3 h (`restampDue`), because with an automatic zero a parked count is
flat and applyTo() refuses a stamp over 12 h old. The sampler analyses a start INTO a static
`crankdiag::Result` (`analyseInto`): nothing new sits on its 4 KB stack through `Store.saveCrank()`. The clock floor
is saved on a timed wake only when 600 s behind (`store::wakeFloorDue`, `Store.setSleepWindow`).
`ota::confirmPending()` answers from RAM. The wake probe's current is corrected for temperature:
`TempSense.pollNow()` twice, then `AdcSense.refreshZeroForTemperature(cachedCelsius)` and
`sleepmode::zeroShiftAmps` (no consumer reads the sensor itself; mainwiring pins that). (d) THE APP: its
handling of ZERO_AUTO must be released before this firmware, not only its sleep handling - the released app
takes an automatic zero for one made by hand (docs/AUTO_ZERO.md section 5, docs/APP_HANDOFF.md). (e) FROM THE
FIFTH AND SIXTH PASSES: a resumed figure's TIME ASLEEP is the tracker's (`soc::Tracker::restoreUncounted`,
`uncountedS`; SleepAuto keeps no copy), SocStore saves it with the snapshot (NVS `unc`, written BEFORE the stamp)
and `socstore::tooStaleToRestore(age, unc)` refuses on the two together, so an ordinary restart neither forgets
it nor revives a figure the cycle refused; the restored tracker keeps `unc`, not `unc + age` (a board that never
sleeps is not aged by its resets). socstore::poll() stamps the snapshot again AT ONCE when the clock steps either
way or is first set (`clockStepped`, latched in `stamp_due_`; `stampAhead` for a stamp already in the future),
behind the flash hold, a failed write retried once a minute: a phone correcting a clock that ran fast or slow
through a sleep otherwise left the figure stamped in the future or hours old, and a restart seconds later threw
it away. A drive resumed after a restart is PARTIAL (`chargediag::kFlagPartial`, drive flags bit 5 on the wire,
`Drive::partial`): no acceptance figures (0x7FFF x3, 0 Ah) and never NOT CHARGING; `kFlagFindings` is the five
verdicts. `Watch::finish()` does not let an unjudged session (seq 0) displace a judged last drive. The armed
sleep waits `sleepcycle::calmNeedS(restedS)`: the hour, or 67 min (`kOcvLandsS`) while the REST is younger than
that, so the 65-minute OCV reading lands before the board goes down (`EntryInputs::restedS`, default
`kRestNotKnown` = the plain hour; Luke's rule was 1 hour, and this adds at most 7 minutes after a door or a
voltage step - his to reverse). TWO RULES WERE QUESTIONED AND KEPT: a hand zero with NO temperature stamp is
treated as never zeroed (AutoZero.h judge; ZeroStore logs the replacement; docs/AUTO_ZERO.md section 3 gives both
sides), and with no board temperature a drive is judged on the bare 13.4 V / 14.8 V lines, as the app's
`alternatorTempAllowanceV` does. ⚠️ STILL NOT
FLASHED: the fixes in Clock.cpp, ZeroStore.cpp, SleepMode.cpp, SleepAuto.cpp and Ota.cpp are pinned by tests
that read their source, which shows the wiring and not that it works on a board. SocStore.cpp's run against the
real file in test/socstore/rin_harness.cpp.

0.49.0 (2026-12-28, on 0.48.0; first on branch `feat/auto-zero`; NOT FLASHED,
NOT MEASURED; docs/AUTO_ZERO.md. Auto zero, on Luke's request, ⚠️ **ON BY DEFAULT** (`autozero::kEnabledByDefault`), SO A MERGE
STARTS IT ON EVERY BOARD THAT TAKES THE UPDATE. Why: 733a, never zeroed, reads -468 mA + 11.0 mA/degC x T at
rest, its count drifted up to 19.6 points between anchors, and below about -3 degC the reading passes 0.5 A,
so the classifier never says Resting and nothing that waits for it runs (app repo
docs/DATA_REVIEW_2026-10-20.md 2.3). (1) `src/AutoZero.h` (pure, test/autozero_vectors.cpp) bins the RAW
current counts - 10 s bins, 10 min windows - and NEVER reads car::State, because a wrong zero is what makes
the classifier wrong. A window is calm when the engine did not run, V < 13.2 and moved < 0.15 V, and the
middle 80 % of its bins agree within 150 mA; calm windows that agree (30 mA + 20 mA/degC) make a quiet run;
36 of them, 6 h, are "known rest". (2) From then each window's median is the zero, stamped with its
temperature (`Calib::setCurrentZeroAuto`, never unstamped, never ZERO_FORCED, rewritten only for 5 mA).
First zero: inside ZeroGuard's 4000-count band or refused. With a standing zero: higher is taken; lower by
up to the gate (60 mA + 20 mA/degC from the stamp, 5 mA/degC once a tempco is known) is drift; LOWER BY MORE
IS A LOAD AND IS NOT ABSORBED; past the band only by steps inside the gate; never past 2 A. (3) The tempco
is fitted inside each quiet run, from 2 h in (one slope, an intercept per run, sums in NVS "bbzero", 3 % fade
per run) and applied (`setCurrentTcAuto`, ITC_AUTO) once n >= 16, Sxx >= 60 degC^2 and its standard error is
under 20 % or 8 counts/degC. (4) `soc::Tracker::replaceRestCharge`: what the count integrated in known rest
is taken back - the whole 6 h at the first window - and the standing draw counted instead; reset when the
count is re-anchored. The park and trip sums are not touched. (5) Console `zero auto [on|off|tempco on|off|
draw <mA>|restore|forget]`, over the remote console too; a zero by hand is saved before the first automatic
one replaces it. (6) Wire: four spare Config bits, byte 28 bit 6 ZERO_AUTO and bit 7 ITC_AUTO, byte 30 bit 3
AUTO_ZERO_ON and bit 4 REST_LOAD; no size change, every existing golden unchanged. THE APP must relabel
"parked draw" under ZERO_AUTO (it is the draw above the car's usual now) and show REST_LOAD. (7) LIMITS: the
standing draw is unknown until `zero auto draw <mA>`, and the count reads high by it (1.9 %/day of 50 Ah at
40 mA); a drain present at the first zero, or under the gate, is invisible; a never-zeroed 733a cannot take
its first zero below about -6 degC (the band); the quiet run is RAM only. Simulated on 733a's law: rest
reading -398 mA -> 0, tempco 77.1 fitted against 76.9, 4 unanchored days -23.7 points -> +0.1 with the draw
typed in, +7.7 without.)

0.48.0 (2026-12-28, on 0.47.0; first on branch `feat/deep-sleep`; NOT FLASHED,
NOT MEASURED; docs/SLEEP_BACKBONE.md, and docs/APP_SLEEP_INTEGRATION.md for the app. A deep-sleep
cycle, on Luke's request, ⚠️ **ON BY DEFAULT** (`sleepcycle::kEnabledByDefault`, Luke, 2026-12-28), SO A
MERGE STARTS IT ON EVERY BOARD THAT TAKES THE UPDATE: do SLEEP_BACKBONE.md section 2 on a bench board
first, and release the app change first. (1) The first sleep comes after 48 h with no phone and no
change in the car's state (Resting throughout; a door begins it again). The board deep-sleeps, analog
rail off (GPIO27 held low), and wakes every 60 s **FOR 5 S IN ALL**, restart and going down included,
timed from the tick the timer fired at (`SleepMode.onMs()`, `sleepcycle::windowStep`): the 500 ms
voltage mean, then fast advertising. It stays awake for a phone, a 10 mV change since the last wake (up
or down), 0.5 A, 13.2 V, no reading, or advertising that will not start. Advertising never gets under
2 s (`sleepmode::kMinAdvMs`); only a restart too slow for that runs past 5 s. After a wake it sleeps
again after ONE quiet hour (`kCalmS`; a phone or a door begins the hour again), until the car is USED
(`sleepcycle::inUse`: key on, crank, engine, charger), which brings the 48 h back. A door is ParkedActive,
0.5 A to under 2 A; one that draws 2 A or more reads as the key. The rules run start to finish in
test/sleepcycle_vectors.cpp. (2) ⚠️ EVERY WAKE IS TIMED, THERE IS NO INTERRUPT WAKE: the radio is off
and the battery voltage reaches only the unpowered ADC, so a phone or a change is seen up to 60 s late
and **a crank between wakes is not recorded**, not even right after a door. This is the ONE exception to
0.47.0's rule below that the classifier must see conversions whenever advertising can be off: the timed
wake stands in for it. (3) A wake is a boot.
`SleepAuto.load()` must run before socstore::begin() (one restart is counted per sleep, not per wake)
and before BLE.begin(); `SleepMode.wake()` must release GPIO27 before the rail is switched on. RTC
SRAM carries the last voltage and the rest and park clocks, and is used once, so a crash in a wake
leads to an ordinary boot. (4) Wire: CHR_SLEEP b0a7000f (26 B, READ), SetSleepConfig 0x1D, SleepNow
0x1E, and 8 bytes of manufacturer data in the scan response during a timed wake only; an awake board
advertises exactly as 0.47.0 did. (5) `sleep force`, `sleep last` and `sleep calc` are the bench test for
a current meter. (6) The app must follow docs/APP_SLEEP_INTEGRATION.md: today's gives up connecting after
12 s, reads each wake as a restart, and connects by itself whenever it is opened near the car or the
phone comes home, which begins the 48 h again every time.)

0.47.0 (2026-12-28, on 0.46.0; NOT FLASHED, NOT MEASURED; docs/PLAN_PARK_SLEEP.md.
Park sleep, on Chris's request. (1) Tiers (src/ParkSleep.h, pure, test/parksleep_vectors.cpp): Awake
(today's behaviour); Light after 3 days parked with no crank/charge/run (Resting advertises 5.0-6.0 s,
the steady green LED goes dark); Silent after 7 days, Resting, and nothing to report: **BLE
ADVERTISING STOPS ENTIRELY**. Safe only because the MCU never sleeps and the ADC is never duty-cycled
in Silent: the car::Classifier on continuous conversions is the wake path (a door, key, crank, charge
restarts advertising in the same loop pass), and Silent is refused while the ADC is not measuring, on
any fault or the Rin jump latch, after an SOC drop of 5 points since the Light snapshot (rest-voltage
SOC first, coulomb SOC can only add), below 50 % SOC, within 15 min of a phone link, boot or any
non-Resting state. Those conditions make Resting in Light advertise at 500-750 ms instead ("watch").
NEVER let anything stop the classifier seeing conversions while advertising can be off. (2)
`Ble::applyAdvertisingRate()` now STOPS AND RESTARTS the advertiser on a changed interval: before,
the setters only wrote a struct start() reads, so a state edge changed nothing until the next
disconnect, and a phone dropped mid-drive left 100-150 ms advertising for the whole park. And
start() returns void, so the decision is park::AdvGate's (pure, fuzzed), fed the controller's
ADV_START/STOP_COMPLETE events by onGap(), run every loop pass: start timeout 2 s, retries 1-32 s,
a stop until a STOP_COMPLETE proves it idle, reboot after 8 failures (>= 10 min up). The service
UUID is added once (it was appended on every disconnect). FAILSAFES, because no board can be
re-flashed: a 30 s medium-rate beacon every 30 min in Silent; Silent ends for good at 21 days parked
(7 + kSilentMaxDays 14, on the persisted clock); an advertiser fault refuses Silent until a drive;
every boot advertises for 15 min. (3) NVS
"bbpark": config and the no-drive clock (hourly, never during the flash hold). (4) Console `park ...`,
over the remote console too, except `park adcduty` (rcon::kConsoleOnly): the opt-in that applies
dutyForWhenProven() in Light only - UNPROVEN, default off, car::dutyFor() untouched. No wire change;
the app must do nothing, but a silent board is invisible to it until the car is used or a door opens.)

0.46.0 (2026-11-05, on 0.45.0 and stage A's 0.45.1; NOT FLASHED. The one
build every board runs. (1) The 16 MB table and header again, `BB_WIFI=0`, ADC OSR 1024,
capture revision 4, with stage A's upload guard (`scripts/check_flash_size.py`). (2) Crank
numbering survives a wiped or moved LittleFS: `Store::saveCrank` raises the NVS seq floor to
each crank's seq first (under a FreeRTOS mutex shared with `clearCranks` and `crank floor`;
never lowered), `finishCrank` numbers with `store::nextSeq(g_seq, floor)`, and `Store::begin`
reads the floor before the mount. A cut between the floor and the files leaves a gap, never a
reuse (storage harness `floor`). (3) Console `crank floor [n]`: prints the floor, the highest
stored seq and the next; `n` raises it (1..1,000,000, refused while the flash is held); runs
over the remote console. (4) Releases go to both channels of a tier (flash budget). No wire
change. Boards that lost numbering before 0.46.0 need `crank floor <phone's highest seq>`.)

0.45.0 (2026-11-05, on 0.44.0, on Chris's instruction after a module on
Luke's laptop crash-looped under 0.44.0 and its clock-only test build. Three changes. (1) PR #45
is reverted: the ADC is back at its reset default, OSR 1024, 3906.25 SPS, 256 us; no CLOCK
write, no `RateWatch`, `kBucketSampInit` 1, capture revision 4, and the OTA confirm gate back
to > 3000 SPS. 0.44.0's FD2 print fix and SAMPLES_LOST change stay. (2) `BB_WIFI=0`: no
uplink, no CHR_WIFI, no WiFi opcodes. (3) The 4 MB table and header, `partitions_ota.csv` (0.46.0 went back to 16 MB).
NOT FLASHED. No board has reported running anything from 0.40.0 to 0.44.0, so their changes
are as unproven on hardware as this one.)

0.44.0 (2026-11-04, on 0.43.0, NOT FLASHED, NEVER MEASURED ON A BOARD. Two changes, both from FD2. (1) `samplerTask`
no longer prints: the near-miss and trigger lines are noted under g_mux and printed by loopTask (`printDeferredLog`). Every
crank since 0.29 lost conversions at exactly those two prints, so this should stop the loss; lost class on the first 0.44.0
cranks is what proves it (`crank csv` for the count). (2) SAMPLES_LOST no longer refuses a crank at `est::sohGate`, a ratchet
loosening on Chris's decision, 2026-11-04: every real crank since capture rev 2 carries the flag, so the gate refused them
all and the linear SOH (0.40.0), the learned R_new and RIN_JUMP (0.31.0) had never run on a real crank. Evidence at the
constant in `src/Estimate.h`. Capture rev stays 5: no board has recorded a rev 5 crank.)

0.43.0 (2026-11-03, on 0.42.0, NOT FLASHED, NEVER MEASURED ON A BOARD. ⚠️ THE BENCH
CHECKS WERE NOT PERFORMED BEFORE THIS MERGE, ON CHRIS'S EXPLICIT INSTRUCTION TO SHIP WITHOUT THEM: CLOCK
readback, sampler counters at ~7812 SPS, a CS/DRDY scope trace, a phone sync with no resets, an OTA confirm
from a real board, a real crank. The rate's CPU budget is reasoning from the code, not measurement. The ADC runs at OSR
512 - 7812.5 SPS, 128 us - where it was left at the reset default OSR 1024, 3906.25 SPS, 256 us. configure()
and `bitbang` (the two paths that send RESET) write CLOCK = 0x030A (`kAdcClockReg`, CrankRecord.h), 3 tries, and stay offline if
it does not read back; `RateWatch` reads CLOCK during a run of late gaps and reinits a part that
reset itself. kBucketSampInit is 2, so a stored point is still 256 us, the pre-ring still 977 points = 250 ms, and byte
40-41 and the record format do not change; only DeviceInfo.sampleRateHz does (7812). Why not 64 us: 48 us of a
frame is SCLK alone, kSpiHz is 2 MHz, polled on core 1 - the pass and loopTask share what is left. Why two per
point: a 125 ms history moved v_rest 43-69 mV on the four real starts in test/fixtures, and all 90 started cranks in crank_events
were long enough to compress back to 256 us anyway. kFastAlpha and kZeroFramesFast derive from the period; the rest
EMA steps once per 256 us point. OtaPolicy's gate is a RATE now, > 6000 SPS over the uptime, so a sampler that
cannot keep up rolls the OTA back, and a part refusing its CLOCK write does not count as "no ADC". USB-flashed
boards have no such net. Capture revision 5: ⚠️ THE APP MUST ADD REV 5 TO APP_R_SEGMENT AND BOARD_R_SEGMENT
(src/domain/firmwareTimeline.ts) BEFORE THIS REACHES A CAR, or these cranks land in the never-pooled 'null'
segment and the headline SOH filters to it. Its "at 3906 SPS" label in crank/[id].tsx is stale too.)

0.42.0 (2026-11-03, on 0.41.0, NOT FLASHED: one build. The `batterybuddy` 4 MB
env, `partitions_ota.csv` and the `PUBLISH_WIFI16` gate are gone; every merge publishes
`batterybuddy_wifi16` to `stable-wifi16`. No firmware behaviour change from 0.41.0 for a board
already on the 16 MB build: comments, and OTA's "no OTA partition" text. Notes below this line that
say "both builds" or mention a 4 MB build are history.)

0.41.0 (2026-10-27, renumbered 2026-11-03, on 0.40.0, NOT FLASHED; docs/OCV_DESPIKE_2026-10-27.md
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
