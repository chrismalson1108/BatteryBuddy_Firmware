# Where each kind of data lives, and why

Three stores, three different jobs. Putting something in the wrong one is not a
style question here — it decides whether the data survives an over-the-air
update, a power cut, or ten years of write cycles.

| Store | Size | Survives | Holds |
|---|---|---|---|
| **NVS** | 20 KB | reboot, power loss, **OTA** | calibration (`bbcal`), clock floor and drift correction (`bbclock`), OTA boot counter (`bbota`), commissioning - chemistry, rated CCA and Ah, reserve, install date (`bbcomm`, written by `lib/Ble/src/Ble.cpp`), SOC anchor, learned gains and trip accumulators (`bbsoc`) |
| **LittleFS** (`spiffs`) | 896 KB | reboot, power loss, **OTA** | crank records + waveforms, the slow log |
| **RTC RAM** | 8 KB | light/deep sleep only — **not** power loss | nothing durable |

**There are no BLE bonds in NVS, because there is no bonding.** The GATT server
does not pair or authenticate in this firmware (an accepted, documented risk for
0.28.0), so nothing for it is stored. An earlier version of this table listed
"BLE bonds"; that described a feature that was never built.

## Why both survive an OTA

`partitions_ota.csv` puts the two app slots at `0x10000` and `0x190000`, and
`nvs` and `spiffs` are separate partitions outside both. An update rewrites the
inactive app slot and nothing else, so **calibration and every stored crank
survive a firmware update untouched**. That is by construction, not luck — and
it is the reason the OTA split was chosen to leave `spiffs` at its original
offset rather than repacking the flash.

## Why cranks are NOT in NVS

A `CrankRecord` is 32,864 B (8192 waveform points × 4 B + 96 B of summary). NVS is
20 KB in total and is shared with the calibration, the clock floor, the OTA
counter and the SOC state. One crank would not fit, let alone twelve,
and NVS is a key-value config store with wear levelling — not a log. LittleFS is
also power-fail safe, which is the entire point on a board whose defining event
is a voltage collapse.

## Why calibration is NOT in LittleFS

It is small, it is read once at boot, and it must be readable before the
filesystem is mounted. A mount failure that also lost the calibration would turn
a recoverable fault into a board reporting plausible but wrong voltages.

## ⚠️ NVS write wear is the real constraint

20 KB, shared, with ~32 bytes of overhead per entry. The flash endurance is
~100k cycles per sector and NVS spreads writes, but the budget is not infinite:

- **Calibration** — written only when a human calibrates. Negligible.
- **Clock floor** — every 10 minutes, deliberately. Saving on every log row
  would be 1440 writes a day for no real gain.
  ⚠️ **That sentence was not true until 0.27.0 (2026-09-29, commit `831b6e5`).**
  `Store::poll` wrote the ten-minute advance to the NVS key `last_epoch`, and
  `Clock::begin` only ever restored the key `floor`, which was written in exactly
  one place: when a phone connected and synced. So the advance was discarded on
  every cold boot and the clock came back at the time of the LAST BLE SYNC. Rows
  written at that stale clock collapse onto each other in the `(device_id,
  epoch_s)` key. From 0.27.0 `clk::saveFloor()` owns the one floor and
  `Clock::begin` reads the larger of `floor` and `last_epoch` once so boards in
  the field keep their best timestamp.
- **OTA boot counter** — once per boot of an unconfirmed image.
- **SOC anchor and learned gains** — ⚠️ these are the dangerous ones. SOC moves
  every 60 s and gains change once per trip. Persisting SOC on every window
  close would be 1440 writes a day, for a value that is re-anchored against OCV
  anyway. They are written on *meaningful events* — entering rest, car-off, and
  at most every 10 minutes (`socstore::kSaveIntervalMs`, and only when SOC has
  moved) — never on the window tick.
  ⚠️ **Restoring that SOC did not work as designed until 0.27.0.**
  At boot the saved SOC is compared with the restored clock, which is the NVS
  floor. `socstore::kClockFloorSlackS` (900 s) allows a snapshot to be stamped
  slightly *ahead* of the floor, on the stated assumption that the floor advances
  every ten minutes. It did not (see the clock floor above): the floor sat at the
  last phone sync, so a snapshot written since was ahead of it by the whole run,
  well past the slack, `restoredAgeSeconds()` returned -1 and a minutes-old SOC
  was discarded. Same bug, same fix, same date as the clock floor.

The rule: **NVS holds state you would be sorry to lose, written at human
frequency. Anything written at machine frequency goes to LittleFS or nowhere.**

## A USB-flashed image has no rollback protection

An over-the-air update arms a boot counter in NVS (`bbota`): the new image is
**unconfirmed** until it has run healthily, and an unconfirmed image that resets
`kMaxBoots` (3) times is reverted to the previous slot. In 0.28.0 the image is
confirmed from `loop()` after a sustained healthy run (about 90 s of uptime with
the loop running and the sampler producing frames), not at the end of `setup()`,
so a reset loop that starts after `setup()` returns is counted too. Thresholds
live in `src/OtaPolicy.h`; read them there rather than trusting this paragraph.

A **USB-flashed image is not under that net**: nothing armed the counter, so
`boots` is 0 and the image counts as confirmed from the first boot. If it
reset-loops, only another USB flash recovers it, and a BLE update cannot be
delivered to a board that resets every minute or two. A USB flash always boots
`app0` (PlatformIO's upload writes `boot_app0.bin` at `0xe000`), so no `otadata`
erase step is needed first.

## Known cost, deliberately deferred: LittleFS write amplification

`saveCrank` rewrites a 32.9 KB record and the slow log rewrites its header on
every row, which on LittleFS costs many more flash erases than the bytes
written, and a crank save is long enough to have stalled the sampler. The 0.28.0
fix removes the *demonstrated* harm without touching an on-flash format (a write
hold during key-on, watchdog feeds in the save, and a `Store: crank #N saved in
X ms` log line). The layout change that removes the cost itself (per-slot
waveform files and 64-row log segments) touches two on-flash formats and needs a
host littlefs-emulation harness first, so it is deferred. The full design and
the measurement to take on the board before pulling it forward are recorded in
the app repo's `OPEN_WORK.md`, section "D4 - LittleFS write amplification,
deferred design".
