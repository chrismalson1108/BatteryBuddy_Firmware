# Where each kind of data lives, and why

Three stores, three different jobs. Putting something in the wrong one is not a
style question here — it decides whether the data survives an over-the-air
update, a power cut, or ten years of write cycles.

| Store | Size | Survives | Holds |
|---|---|---|---|
| **NVS** | 20 KB | reboot, power loss, **OTA** | calibration, clock floor, OTA counters, SOC anchor, learned gains, BLE bonds |
| **LittleFS** (`spiffs`) | 896 KB | reboot, power loss, **OTA** | crank records + waveforms, the slow log |
| **RTC RAM** | 8 KB | light/deep sleep only — **not** power loss | nothing durable |

## Why both survive an OTA

`partitions_ota.csv` puts the two app slots at `0x10000` and `0x190000`, and
`nvs` and `spiffs` are separate partitions outside both. An update rewrites the
inactive app slot and nothing else, so **calibration and every stored crank
survive a firmware update untouched**. That is by construction, not luck — and
it is the reason the OTA split was chosen to leave `spiffs` at its original
offset rather than repacking the flash.

## Why cranks are NOT in NVS

A `CrankRecord` is 32.9 KB. NVS is 20 KB in total and is shared with the BLE
bonding database and the calibration. One crank would not fit, let alone twelve,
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
- **OTA boot counter** — once per boot of an unconfirmed image.
- **SOC anchor and learned gains** — ⚠️ these are the dangerous ones. SOC moves
  every 60 s and gains change once per trip. Persisting SOC on every window
  close would be 1440 writes a day, for a value that is re-anchored against OCV
  anyway. They are written on *meaningful events* — entering rest, car-off, and
  at most every 10 minutes — never on the window tick.

The rule: **NVS holds state you would be sorry to lose, written at human
frequency. Anything written at machine frequency goes to LittleFS or nowhere.**
