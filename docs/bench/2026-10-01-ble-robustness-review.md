# Read-only review, 2026-10-01: is the BLE link fit for a car, mid-trip?

Three independent read-only reviews: firmware 0.28.0 (origin/main), app JS build
38 (BatteryBuddy 7e9728b, live), and the wire contract between them. Nothing was
changed. Findings marked CONFIRMED were traced in code; PLAUSIBLE were not proven.

Verdict: not yet. The wire contract is sound; the runtime is not proven in a car.

## Firmware (paths relative to this repo)

HIGH
1. PLAUSIBLE - long flash writes still run while BLE is busy: Store::writeRow
   mid-file rewrite of the 120 KB log every 10 s while driving (Store.cpp:832-845);
   saveCrank 3 in-place writes into a 395 KB file on the sampler task, 3-10 s
   (Store.cpp:471-522). Nothing yields inside one f.write. Same mechanism the
   reset investigation ranks first. The bench run had no crank and no drive cadence.
2. PLAUSIBLE - a crank mid-sync: Store has no lock; the LittleFS per-call mutex is
   the only serialisation, so loopTask's bulk pump (metaRingStillAt/loadMeta,
   readLogFrom - Ble.cpp:1124/1162/1219) waits behind a multi-second write.
3. CONFIRMED - a disconnect does not cancel a bulk transfer: Ble::poll returns at
   Ble.cpp:1427 while disconnected, so the !g_connected -> endTransfer() at
   Ble.cpp:1122 never runs; onConnect clears g_bulk_op/g_bulk_cancel but not
   g_xfer (Ble.cpp:357-358). After a reconnect the stale transfer resumes on its
   old xferId and the app can take its Header as the answer to a new request -
   possibly the wrong record type, every CRC valid.
4. PLAUSIBLE - Samples can never finish on a full log ring while driving: two full
   scans per request (Ble.cpp:1154-1171, 1218-1230), no binary search on `since`;
   a 10 s row lands mid-transfer, the oldest slot moves, LOG_MOVED (Store.cpp:952-957).

MEDIUM
5. No notify backpressure: fixed 12 ms pacing (Ble.cpp:981-991); a refused notify
   is counted and the transfer continues, so one drop fails the whole transfer.
   No connection-parameter update requested.
6. The flash hold covers only the slow log: SetTime NVS writes (Clock.cpp:119/150),
   commissioning/acked/durable writes (Ble.cpp:1385-1396), socstore::poll, bulk
   reads and OTA erases ignore it. The phone often connects at KeyOn.
7. OTA writes and the full-image verify run on the Bluedroid host task (Ble.cpp:676,
   539; Ota.cpp:341); ota::busy() can abort() from loopTask concurrently.

LOW: bulk argument tear (Ble.cpp:1256-1270); unlocked Sampler.crank() RAM-ring read
(no-LittleFS fallback only); TempSense read from two tasks; LOG in GATT callbacks.

Correct: SetTime/ClearCranks/zero/commissioning/reboot are flags serviced on
loopTask; bulk pump budgeted (150 ms/pass) and resumable; seqlock; sampler
aggregates locked; advertising restarts; no per-connection heap growth in our code;
brownout-tolerant persistence.

0.29.0 (claude/kind-bell-k95ggb): adds crash breadcrumbs only, no behaviour change
to any item above.

## App (paths relative to BatteryBuddy, build 38)

HIGH
1. CONFIRMED trace - every reconnect stops location tracking: connectInner calls
   disconnect() (store.ts:1134), which calls stopTracking() (store.ts:168) and clears
   the 45-min grace (tripTracker.ts:305). On a locked phone that can let iOS suspend
   the app and stop the reconnect timers (store.ts:216) mid-drive.
2. CONFIRMED - reset storm: every connect sends SetTime (store.ts:1305) and a full
   sync (store.ts:1548); retry after 2 s and success resets backoff (store.ts:239-240).
   With a board that resets ~11 s into a sync: connect-sync-reset every ~15 s, forever.
3. CONFIRMED guard missing - syncs keep running during a firmware OTA
   (store.ts:644-647, firmware.tsx:187); post-OTA reconnect after ~6 s syncs at once
   (firmware.tsx:216-219), against OPEN_WORK Z2 item 4; can trip the 3-boot rollback.

MEDIUM: cut-off transfers keep nothing and restart from zero (bulkAssembler.ts:131,
bleTransport.ts:528-541) though the firmware can resume; no stale-telemetry
watchdog (bleTransport.ts:242-249); no iOS state restoration (bleTransport.ts:62),
retry gives up at 30 min (link.ts:469); waveforms refused with code 2/3 or empty are
re-requested every sync (store.ts:818,830).

LOW: old sync landing on a new link; "Downloading" card every 120 s even with
nothing new; first sync after connect cannot see a crank-counter reset; manual and
auto sync can collide; cancelConnection has no timeout.

Correct: cursors come from what is stored; no duplicate rows; bounded lookback;
connects queued; every GATT step timed out; bounded backoff; safe telemetry decode;
no memory growth over a trip; Bluetooth toggle recovers.

## Contract

No byte-level mismatch on any characteristic (UUIDs, telemetry, RawState, Config,
crank record, commands, OTA, bulk framing, sentinels, sign). 13 shared vectors match
the firmware's own hex.
- MEDIUM CONFIRMED: ListCranks is not retried after FRAME_ERROR 4 (app
  bleTransport.ts:507-515; firmware Ble.cpp:1066-1080 expects one retry). Likely
  around engine start.
- LOW-MEDIUM: 0.22-0.27 boards show "Stored at 127 C" for the zero temperature
  (codec.ts:249 treats only -128 as unknown).
- Note: DeviceInfo bytes 16-29 carry NO crash data in 0.28.0 (BleWire.h:240-256);
  only the reset reason travels, in Status bytes 28-29. OPEN_WORK Z1 overstates this.
