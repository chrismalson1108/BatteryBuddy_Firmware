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

`partitions_wifi16.csv` puts the two app slots at `0x10000` and `0x310000`, and
`nvs` and `spiffs` are separate partitions outside both. An update rewrites the
inactive app slot and nothing else, so **calibration and every stored crank
survive a firmware update untouched**. That is by construction, not luck.

Moving a board from the retired 4 MB table to this one is different. `spiffs`
moves from `0x310000` to `0x610000`, so the first USB flash starts with an empty
LittleFS at the new offset. Pull a board's cranks and logs before that flash.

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

## D4, LittleFS write amplification: it was a crash, and 0.30.0 removes it

Up to 0.29.x each ring (cranks, summaries, log) was ONE file with a 12-byte
header at offset 0, rewritten on every append. LittleFS cannot change bytes in
place - a write copies everything after it into fresh blocks - so:

- every log row copied the whole 120 KB log (~30 blocks) plus its tail: **~45
  block erases a row**, and the flash wear that goes with it;
- every crank's header rewrite copied the whole 395 KB crank ring: **~97
  blocks**, on a partition that had ~92 free once the log filled.

The second one is FD1 in LINK_RISK_REGISTER: LittleFS ran out of space, and the
littlefs this core bundles (v2.9.1) divides by `cfg->block_count` - which
esp_littlefs leaves at 0 - while formatting its "No more free space" message
(lfs.c:689, fixed upstream in v2.9.2). **On this core, LittleFS running out of
space is a PANIC, not an error.** Lukesmobile reset after every crank on
2026-10-01 and kept none of the waveforms.

0.30.0 is the D4 layout (`src/FlashLayout.h` has the files, the budget and the
compile-time proof that the worst case fits):

| | file(s) | an append costs |
|---|---|---|
| waveforms | `/crank/00`..`/crank/11`, one record each (9 blocks) | write `/crank/tmp`, rename over the slot |
| summaries | `/meta/00`..`/meta/13`, 42 per segment (1 block) | one block's copy-on-write |
| log | `/log/00`..`/log/30`, 340 rows per segment (1 block) | one block's copy-on-write |

No header is ever rewritten: where a ring stands is read back from the
segments' own headers at boot. Every write that can need a new block checks for
it first and refuses rather than reaching littlefs's divide. Worst case (every
ring full, a waveform in flight): 179 of 224 blocks.

Measured by the storage harness (`test/littlefs/`, the real `Store.cpp` on the
real littlefs v2.9.1 over an emulated partition; `scripts/run_host_tests.sh`
step 5): **0.96 erases per log row, 10.1 per crank**, the most-worn block on
course for 100k cycles in ~12 years at one row a minute. The pre-0.30 code, on
the same harness with Lukesmobile's flash, dies with the same divide by zero.

Boards migrate at the first 0.30 boot, once: summaries and log first, then the
waveforms one at a time from the end of the old file, cutting each off it
(`fsops::truncate`) so the old and new copies never coexist beyond one record.
A reset anywhere in it resumes without loss or duplication (the harness cuts
power at ~100 points). The migration also leaves an NVS seq floor, so a
rollback to 0.29.x - which no longer finds its files - keeps numbering cranks
above the migrated ones instead of restarting at #1.
