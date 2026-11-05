# Link and runtime risk register

Every suspected way the board, the BLE link or the app can fail in a car, what we
know, the fix, and the safeguard that removes the whole class. Covers BOTH repos:
this firmware and the BatteryBuddy app (paths marked `app:`).

Started 2026-10-01 from three read-only reviews (firmware 0.28.0 at origin/main,
app JS build 38 at BatteryBuddy 7e9728b, and the wire contract) plus the bench
session of the same day. Full review text: branch `bench/2026-10-01-028-usb-flash`,
`docs/bench/2026-10-01-ble-robustness-review.md`.

Rules for this file:
- An item leaves only when its fix is merged AND something asserts it (a host test,
  a published counter, or a recorded drive). Move it to Closed with the commit.
- CONFIRMED = traced in code. PLAUSIBLE = mechanism exists, not proven on hardware.
  Do not upgrade PLAUSIBLE without data (serial capture, core dump, drive log).
- ASCII only.

---

## Part 1 - The limits we are designing against

These are the physical and platform limits every safeguard below is derived
from. If a number here turns out wrong, every budget built on it is wrong too.

| Limit | Value | Source / where it bites |
|---|---|---|
| Task watchdog | 10 s, panic (resets the board) | main.cpp:451. Watches loopTask, the sampler, IDLE0. |
| BLE host task (Bluedroid) | must never block; a blocked host task stops all GATT traffic and starves IDLE0 | Every GATT callback runs on it. |
| Sampler | ~3906 SPS on core 1, DRDY ISR | Sampler.cpp:176, 732. |
| Flash operations | while flash is erased/written, code and ISRs not in IRAM stall; a 4 KB sector erase is tens of ms, a large in-place file rewrite is seconds | LittleFS + NVS share the one SPI flash. |
| LittleFS | one per-call mutex is the only serialisation; Store has no lock of its own | Store.cpp. |
| Crank save | 3 in-place writes into a 395 KB file, 3-10 s by the code's own comment | Store.cpp:471-522. |
| Log | 120 KB ring, a row every 60 s parked, 10 s driving/resting | Store.cpp:832-845. |
| BLE notify pacing | fixed 12 ms per 128-byte frame, no backpressure | Ble.cpp:981-991. A full log ring is ~950 frames, ~11.4 s. |
| iOS background | JS timers run only while something keeps the app alive (here: location); bluetooth-central only wakes for a PENDING connection | app: tripTracker.ts, bleTransport.ts:175. |
| Cranking supply | battery dips toward ~9-10 V or lower; brownout possible | Hardware; firmware cannot prove the regulator margin. |
| OTA | first boot of a BLE-installed image must survive 90 s / 3 boots or it rolls back | OtaPolicy.h. |

---

## Part 2 - The register

### Firmware

**F1. Long flash writes still run while BLE is busy.** PLAUSIBLE, HIGH. Top
suspect for the ~11 s resets (RESET_INVESTIGATION ranks this mechanism first).
- Store::writeRow rewrites mid-file in the 120 KB log on loopTask every 10 s while
  driving (Store.cpp:832-845, called from 802/817). saveCrank does 3 in-place
  writes into a 395 KB file on the sampler task, 3-10 s (Store.cpp:471-522).
  Nothing yields or feeds the watchdog inside one f.write.
- Not exercised by the 2026-10-01 bench run (no crank, no drive cadence).
- Fix: one flash worker (see S1) doing bounded chunks (<= one 4 KB sector per
  step, yield between); append-only log segments instead of a mid-file rewrite
  (D4 / W2-021, deferred until data implicates it - this is that data's slot).
- Proof needed first: a real drive with a crank and the serial log running, or the
  core dump (RESET_INVESTIGATION section 5.1).

**F2. A crank during a sync blocks loopTask on the LittleFS lock.** PLAUSIBLE, HIGH.
- The bulk pump reads flash every pass (metaRingStillAt/loadMeta, readLogFrom -
  Ble.cpp:1124, 1162, 1219). The flash hold lifts 5 s after KeyOn ends
  (StorePolicy.h:46), so a held row can flush while saveCrank is still writing.
  loopTask then waits behind a multi-second write.
- Fix: S1 (all flash through one worker; the pump asks, never waits) and S2.

**F3. A disconnect does not cancel a bulk transfer.** CONFIRMED, HIGH.
- Ble::poll returns at Ble.cpp:1427 while disconnected, so the
  `!g_connected -> endTransfer()` check at Ble.cpp:1122 never runs. onConnect
  clears g_bulk_op and g_bulk_cancel but not g_xfer (Ble.cpp:357-358). After a
  reconnect the stale transfer resumes on its old xferId and the app can take its
  Header as the answer to a NEW request - the wrong record type with every CRC
  valid.
- Fix (small): end the transfer before the early return at Ble.cpp:1427, and clear
  g_xfer through a flag loopTask honours on connect. Tie every transfer to a
  connection generation number (S4). Host test: a reconnect mid-transfer must emit
  nothing from the old xferId.

**F4. Samples can never finish on a full log ring while driving.** PLAUSIBLE, HIGH.
- Two full scans per request (Ble.cpp:1154-1171, 1218-1230); `since` filters but
  does not shorten the scan. A 10 s row lands mid-transfer, the oldest slot moves,
  readLogFrom refuses LOG_MOVED (Store.cpp:952-957); the app retries once and
  likely fails the same way.
- Fix: binary-search `since` (rows are time-ordered from 0.28.0; older rows written
  under the backwards-clock bug are not - guard the search or seed it from a known
  ordered point). Do not refuse when the wrap only dropped rows OUTSIDE the
  requested window.

**F5. No backpressure on bulk notifies.** CONFIRMED in code, impact PLAUSIBLE, MEDIUM.
- Fixed 12 ms pacing; a refused notify is only counted (Ble.cpp:383-396) and the
  transfer carries on, so one drop fails the whole transfer. iOS stretches the
  connection interval when CarPlay/audio share the radio. No connection-parameter
  update is ever requested (only advertising hints, Ble.cpp:764-765).
- Fix: S3 (pace by the stack's congestion signal, retry the refused frame, request
  connection parameters after connect).

**F6. The flash hold covers only the slow log.** CONFIRMED path, MEDIUM.

> Current-source correction, 2026-10-07: `SocStore::poll` now checks
> `Store.flashHeld()`; the historical list below is not a current call-site
> inventory. BLE pending NVS writes still bypass the hold, but their role in
> field loss is not proven. Also, FD2's `crank list` instruction does not
> expose the count: use `crank csv`/`crank dump N`. See
> [the source audit and blocked diagnostics](DATA_REVIEW_2026-10-07.md).

- Not held: SetTime NVS writes (Clock.cpp:119/150), commissioning/acked/durable
  writes (Ble.cpp:1385-1396), socstore::poll (SocStore.cpp:175-199), bulk flash
  reads, OTA erases. The phone often connects AT KeyOn (advertising speeds up then,
  Ble.cpp:795-800).
- The DRDY ISR is IRAM_ATTR (Sampler.cpp:176) but is attached with Arduino's
  attachInterrupt (Sampler.cpp:732); unless the GPIO ISR service is installed with
  ESP_INTR_FLAG_IRAM it is deferred during flash ops. PLAUSIBLE: an NVS erase during
  a crank drops conversions -> SamplesLost -> the SOH gate rejects the crank.
- Fix: S2 (every flash/NVS writer asks the hold), and register DRDY with
  ESP_INTR_FLAG_IRAM (verify the ISR touches only IRAM/DRAM).

**F7. OTA writes and the full-image verify run on the Bluedroid host task.**
CONFIRMED, MEDIUM. ota::write / Update.write erase sectors there (Ble.cpp:676);
Update.end(true) verifies the whole image there (Ble.cpp:539, Ota.cpp:341).
ota::busy() can call abort() from loopTask while the host task writes
(Ota.cpp:223-231) - a race.
- Fix: OTA data goes into a queue; the flash worker (S1) writes it. One owner.

**F8. Bulk arguments can tear.** PLAUSIBLE, LOW. g_bulk_a0/a1 read after g_bulk_op
is taken (Ble.cpp:1256-1270). Fix: copy op+args together under one lock.

**F9. Two unlocked cross-task reads.** CONFIRMED, LOW. Sampler.crank() RAM ring
(only without LittleFS); TempSense.readCelsius() from loopTask and the sampler.
Fix: one owner for the temperature (sampler or loop) and a cached value.

**F10. LOG inside GATT callbacks can block ~180 ms when Serial's buffer is full.**
CONFIRMED, LOW. Fix: no LOG on the host task; queue a message for loopTask.

**F11. Current-zero guard refused every real zero on the bench board.** CLOSED -
see Closed.

### App (BatteryBuddy, paths relative to that repo)

**A1. Every reconnect stops background location, so a locked phone can stop
reconnecting mid-drive.** CONFIRMED trace, HIGH. connectInner calls disconnect()
(app: store.ts:1134), which calls stopTracking() (store.ts:168) and clears the
45-min grace (tripTracker.ts:305). Location is what keeps JS timers alive on a
locked iPhone; without it scheduleReconnect's setTimeout (store.ts:216) can stop.
- Fix: a reconnect must not touch tracking; only a user Disconnect or the grace
  expiry stops it.

**A2. The app turns a board fault into a reset storm.** CONFIRMED, HIGH. Every
connect sends SetTime (store.ts:1305) and starts a full sync (store.ts:1548); retry
after 2 s and success resets backoff (store.ts:239-240). With a board resetting
~11 s into a sync: connect-sync-reset every ~15 s indefinitely.
- Fix: S6 (circuit breaker).

**A3. Syncs keep running during a firmware OTA.** CONFIRMED guard missing, HIGH.
syncIfNeeded checks only autoSyncInFlight/syncProgress (store.ts:644-647); the
120 s timer keeps firing during installFirmware (firmware.tsx:187). Post-OTA
reconnect after ~6 s syncs at once (firmware.tsx:216-219), against OPEN_WORK Z2
item 4 ("leave it 2 minutes"); can trip the 3-boot rollback.
- Fix: an `otaInProgress` lock every sync path checks; after an OTA, reconnect only
  for status reads and hold syncs until the board reports confirmed (or 120 s).

**A4. A cut-off transfer keeps nothing.** CONFIRMED, MEDIUM. BulkAssembler returns
data only on completion (bulkAssembler.ts:131; bleTransport.ts:528-541). After a
reboot every sync asks for the full 6-hour lookback until one finishes
(link.ts:539-541), so transfers are largest exactly when the board is resetting.
The firmware can resume since 0.25.0; the app never uses it.
- Fix: save rows as frames arrive and advance the cursor to the last complete row.

**A5. No stale-telemetry watchdog.** CONFIRMED, MEDIUM. Bad frames are dropped
silently (bleTransport.ts:242-249); nothing watches receivedAt. A board whose loop
is stuck while BLE is up shows frozen readings as live.
- Fix: S5 (heartbeat) - grey the readings and drop/reconnect after N missed frames.

**A6. No iOS state restoration.** CONFIRMED, MEDIUM. new BleManager() has no restore
identifier (bleTransport.ts:62); retry gives up at 30 min (link.ts:469).
- Fix: restore identifier + a pending connect so iOS wakes the app when the board
  is back in range; no give-up while a trip is open.

**A7. Some waveforms re-requested forever.** CONFIRMED, MEDIUM. Only refusal code 1
is remembered (store.ts:830); code 2/3 and empty traces are re-asked every 120 s
(store.ts:818) - up to 12 x 15 s.
- Fix: remember every refusal with a retry budget.

**A8. ListCranks is not retried after FRAME_ERROR 4.** FIXED IN JS BUILD 39 (the
cloud session's PR #13: listCranks retries code 4 once) - verify on a phone, then
move to Closed. Original finding, CONFIRMED, MEDIUM (contract):
Firmware expects one retry (Ble.cpp:1066-1080); app only retries Samples
(bleTransport.ts:507-515, store.ts:755). Most likely around engine start.

**A9. "Stored at 127 C" for boards on 0.22-0.27.** CONFIRMED, LOW-MEDIUM. codec.ts:249
treats only -128 as unknown; 0.27 clamped NaN to 127. Decode 127 with byte 30 bit 7
clear as null.

**A10-A14.** LOW: an old sync's calls landing on a new link; the "Downloading" card
every 120 s with nothing new (show it only when rows arrive); the first sync after a
connect cannot see a crank-counter reset (telemetry is null then); manual and auto
sync collide ("Another transfer is already running"); cancelConnection has no
timeout and can wedge the connect queue (store.ts:541).

### Documentation

**D1. RESOLVED by firmware 0.29.0** (DeviceInfo bytes 16-29 now carry the crash
report, decoded by JS build 39). Original finding: OPEN_WORK Z1 (app) said 0.28.0
sends a crash report in DeviceInfo bytes 16-29. It does not: those bytes are zero (BleWire.h:240-256); only the reset
reason travels, in Status bytes 28-29. The crash report is 0.29.0 work.

---

## Part 3 - Safeguards: make the limits enforced, not hoped for

The individual fixes above close known holes. These close the CLASSES, including
ones nobody has found yet, without giving up a feature. The principle: every
limit in Part 1 gets an owner, a budget, a measurement and a graceful fallback.
Losing a log row is acceptable; resetting the board is not.

**S1. One flash owner.** A single low-priority flash-worker task is the only code
that touches LittleFS or NVS. Everyone else enqueues a request and returns.
Writes are chunked (<= 4 KB per step, yield between) so no single operation can
approach the watchdog. Covers F1, F2, F7, part of F6. Functionality kept: the same
data is written, later and in pieces.

**S2. One flash-hold policy.** The worker, not each caller, checks the hold. During
KeyOn/Cranking (and 5 s after) it writes nothing; it queues. Bounded queue: if it
fills, the OLDEST log row is dropped and counted, a crank record never is. Covers F6.

**S3. BLE flow control.** Pace bulk frames by the stack's congestion state, retry a
refused notify a few times before failing, and request a connection interval after
connect. Covers F5.

**S4. Every transfer belongs to one connection.** A connection generation counter;
a transfer started on generation N is discarded the moment N ends. Covers F3, F8
and the app-side A10.

**S5. Heartbeat both ways.** The board already pushes telemetry at 2 Hz; the app
treats 3 missed frames as stale (greys readings) and 10 as dead (drops and
reconnects). Covers A5 and catches any future hang the watchdog misses.

**S6. Circuit breaker in the app.** Count connections that die within 30 s. After 2,
wait 60 s before syncing on the next connect; after 4, connect for telemetry only and
stop syncing until a connection has stayed up 5 minutes. Never sync during an OTA.
Covers A2, A3 and stops the app from amplifying ANY future firmware fault.

**S7. Measure the limits on the board, and publish them.** Max loop-pass time, max
single flash-op time, max time any task went without feeding the watchdog, notify
refusals, min free heap (already published), samples lost. Put them in RawState and
on the console; the app shows them on Diagnostics and flags any that cross a
threshold (e.g. a flash op > 2 s, a loop pass > 1 s). This is how we find the
issues we have not discovered: budgets watched against data, not assumed.

**S8. Test the limits before a car does.** A soak run on the bench that simulates
drive cadence (10 s rows), repeated cranks (simulation mode), and a phone syncing
every 120 s plus deliberate disconnects mid-transfer, for hours, with S7's
counters read at the end. Host tests pin each budget (e.g. a transfer must end on
disconnect; no flash call on the host task) so a change that breaks one fails CI.

**S9. Crash evidence (0.29.0, in progress on claude/kind-bell-k95ggb).** Names the
starved task and the phase at death, sent to the app. Keep it - it is what turns
the next PLAUSIBLE into CONFIRMED.

What safeguards cannot do: prove the regulator survives every crank dip, or stop
iOS from killing the app outright. Those are bounded by hardware and Apple; the
plan is to survive them (power-loss-safe storage, which exists; state
restoration, A6).

---

## Part 4 - Order of work

1. Evidence first: one real drive with a crank, phone connected, USB serial log
   running (or the core dump). Decides F1/F2 vs something else.
2. App A1, A2/S6, A3 - cheap, over-the-air, and they stop the app making any
   firmware fault worse.
3. Firmware F3 (+S4) and A8 - confirmed bugs with small fixes.
4. S7 counters - so every later step is measured.
5. App event log (B3) - app-only, over the air; the app starts keeping its own
   history immediately.
6. S1/S2 flash owner - the structural fix for F1, F2, F6, F7 - then the board's
   event journal on top of it (B1, B2, B4).
7. F4, S3, A4, A5/S5, A6 - throughput and resilience.
8. S8 soak test before any merge to main that touches Store, Ble or the Sampler.

Status 2026-10-01: NONE of S1-S8 or B1-B4 is implemented yet. What exists is
listed in Part 5, "What is recorded today".

Release state 2026-10-01 23:20 UTC: firmware 0.29.1 on stable (0.29.0 crash
report + the zero guard); app JS build 39 live (crash report decoded, calibration
and js_build pushed, ListCranks retry). The cloud session's work is merged.
Next: re-run the Part 6 coverage audit against build 39 / 0.29.1, then step 1.

## Part 5 - The black box: every failure leaves a record we can read in the car

Requirement (Chris, 2026-10-01): anything that goes wrong - a BLE drop, a board
reset, a safeguard firing, an app error - must be recorded with enough detail to
know exactly what happened, readable WITHOUT USB serial, because on the car the
board talks to the phone and nothing else. Board-side events are stored on the
board and read through the app; app-side events are stored in the app. Both reach
the cloud so they can be read without the phone in hand.

### What is recorded today (verified 2026-10-01)

| Where | What | Limit |
|---|---|---|
| Board, 0.28.0 | Reset reason of the LAST boot, in Status bytes 28-29 | One value. Overwritten by the next boot; says the mechanism (e.g. TASK_WDT), not the task. |
| Board | Reboot counter and min free heap, in RawState | Counts, no detail. |
| Board | ELF core dump in the 64 KB `coredump` partition (0x3F0000) | Only the latest; readable only over USB (esptool). |
| Board | Fault registry (TempSense / Ble / Adc) | Live flags for the LED only; no history. |
| Board | Serial log | Not stored anywhere. Gone unless a USB cable was attached. |
| Board, 0.29.0 (in progress) | Crash crumbs in RTC memory: starved task, loop/BLE/sampler phase, core-dump PC, time since connect/sync -> 14 bytes in DeviceInfo | Only the LAST crash, held in RAM after boot; lost if the board resets again before the phone reads it, and RTC memory does not survive a full power-off. |
| App, build 38 | `link_events`: connect/disconnect with the radio's reason text and the board's reset reason; pushed to the cloud | Phone's view only. |
| App | `estimator_state.reboots`, `min_free_heap` per sync | Counts. |
| App | Its own errors (sync failures, GATT timeouts, transfer refusals, JS exceptions) | NOT RECORDED. `autoSyncError` is in memory only; no error boundary or global handler exists. |

So today: if the board resets in the car, we learn THAT it reset and the broad
reason; not which task, not what it was doing, and not the history if it happened
more than once between phone connections.

### B1. A persistent event journal on the board

- A fixed-size ring of event records on flash (e.g. 512 x 32 bytes = 16 KB,
  inside the existing LittleFS partition), written through the S1 flash owner and
  obeying the S2 hold (events raised during a crank wait in a RAM queue).
- Each record: sequence number, epoch (or uptime if unsynced), event type, and
  type-specific fields. Never cleared by reading; overwritten oldest-first; the
  phone acknowledges a sequence number the same way it does for cranks.
- Survives resets AND power-off. This is the part RTC crumbs cannot do.
- Events to record (each with its numbers, not just a name):
  - BOOT: reset reason, firmware version, the 0.29.0 crash crumbs (starved task,
    phases, core-dump PC/cause), reboot count. Written at the first boot after a
    crash, so a crash survives any number of later resets and a power cut.
  - BLE: connect (phone address hash, MTU, interval), disconnect (HCI reason code,
    connection duration, bytes sent), parameter updates.
  - BULK: start/end/abort per transfer (op, rows, frames, duration), every refusal
    code, every refused notify (S3), a transfer killed by a disconnect (S4).
  - BUDGET (S7): a loop pass, flash op, or watchdog-feed gap over its budget, with
    the measured time and the phase - the near-miss before a reset.
  - FLASH (S2): queue drops (which row type, how many), hold entered/left.
  - FAULT: every Fault registry edge (raised/cleared, which module).
  - OTA: begin, finish, confirm, rollback, refusal (with reason).
  - POWER: brownout reset, supply dips seen by the voltage channel during a crank.
  - CAL: zero stored/refused/forced (counts, temperature), config changes.
- Read over BLE with a new bulk op `ListEvents(sinceSeq)` modelled on ListCranks,
  and on the console (`events`) when a cable is attached.

### B2. Keep the core dump reachable without USB

- At boot, write the core dump's summary (cause, PC, task, backtrace PCs) into a
  BOOT event (0.29.0 already extracts the summary).
- Optional: a bulk op to pull the whole 64 KB dump over BLE on demand from
  Diagnostics, so `esp-coredump` can decode it on a PC with the release ELF
  (release builds now keep the ELF - 0.28.0).

### B3. An app event log - SHIPPED in JS build 40 (BatteryBuddy PR #15)

Shipped 2026-10-01 as Settings -> Problems & events: local app_events (SQLite v19) + public.app_events,
written by src/lib/eventLog.ts. Covers C4 items 1-6 (JS exceptions and screen crashes, telemetry decode
failures, missed traces, sync failures, OTA outcomes, cloud failures). Verified in the iOS simulator.
Original plan below.

- A local `app_events` table, pushed to the cloud like `link_events`: every
  connect attempt and result, GATT timeouts (which call), transfer refusals and
  their codes, each sync (start, duration, rows per type, outcome), OTA steps,
  circuit-breaker trips (S6), stale-telemetry detections (S5), iOS
  background/foreground/terminate, Bluetooth state changes, and every JS
  exception (a global handler plus an error boundary), each with app build, board
  firmware version and board id.
- Bounded locally (e.g. 30 days or 10,000 rows), never blocking the UI.

### B4. One timeline - SHIPPED in JS build 40 (app_events + link_events; board journal B1 not yet)

- Diagnostics gets an "Event history" view merging the board journal (B1) and the
  app log (B3) by time, filterable by board, so a drop reads as one story:
  "17:42:05 board: bulk Samples started; 17:42:16 board: watchdog, IDLE0 starved
  in LP_StorePoll; 17:42:17 app: link lost; 17:42:19 board: boot, reset TASK_WDT".
- The existing export includes both logs, so a trip can be sent to Luke.
- Both logs in Supabase, so they can be read with the phone in the car.

### What the black box cannot capture

- A full power-off during a crash before the BOOT event is written: the RTC crumbs
  are lost; only the reset reason (POWERON) remains. Mitigation: the core dump is in
  flash and survives power-off.
- Anything while the phone app is killed by iOS: the board journal still records
  it, and the app catches up on the next connect.
- Journal space: 512 events is days of normal running and hours of a fault storm;
  the ring keeps the newest. Size it from S7 data.

### Order

B1 needs S1 (flash owner) to write safely, so it lands with or after S1. B3 is
app-only and can ship first, over the air. 0.29.0's crash crumbs (S9) feed B1's
BOOT event; keep them.

## Part 6 - Capture coverage: board -> app screen -> phone DB -> cloud DB

Requirement (Chris, 2026-10-01): everything the board can tell us and everything
the app experiences is (a) shown in the app, (b) stored on the phone, and (c)
stored in the cloud database, so any failure can be traced afterwards. The only
accepted gap is what physically cannot be recorded (e.g. a power cut mid-crash).

Audit 2026-10-01, read-only, app JS build 38 (BatteryBuddy 7e9728b) against
firmware 0.28.0 BleWire.h. Paths are app paths.

### Fully covered end to end (shown, phone, cloud)
Crank summaries (all fields and flags), waveforms, log samples and hourly
rollups, RawState accumulators (trip, gains, OCV fields, park values,
stateSavedAt, reboots, ratedCca, capacityAh, minFreeHeap), Status reset reason /
uptime / heap (devices + link_events), DeviceInfo firmware and hardware,
link_events, location points, alerts.

### C1. On the wire, decoded, but never stored (lost when the screen closes)
- RawState car state (byte 3) - the only lasting record of "engine running, not
  charging" (a dead alternator). Not in recordEstimatorState (db/index.ts:1547-1553).
- Telemetry: device SoC/SoH, flags (engine, charging, at rest, cranking, time
  synced, config valid), netAh, crankCount - live only. Engine/charging state over
  time is lost.
- RawState resting (92), restedS (96-99), version byte (0).
- DeviceInfo contractVersion, flashMb, sampleRateHz, crankCapacity (store.ts:1228
  upserts only firmware/hardware).
- Config calibrationComplete (byte 28 bit 2) - no column.
- OTA status frames - live only.
Fix: an `estimator_state` / telemetry-summary column for each (or a compact
`device_state_log` row per sync and on every flag/car-state change), plus cloud
columns and the push.

### C2. Stored on the phone but never pushed to the cloud
- `device_calibration` - the whole Config snapshot. PUSHED FROM JS BUILD 39
  (sync.ts pushCalibration). Was: cloud table existed, build 38 never pushed it.
- `devices.zeroed` - no cloud column (sync.ts:690).
- `estimator_state.flags` - only park_rest_net is pushed; estimatorsRan is not
  (sync.ts:735).
- `ocv_readings.soc_method` (sync.ts:952), `devices.last_raw_state_error`,
  `soc_state` - local by design; revisit.
- `devices.js_build` - WRITTEN FROM JS BUILD 39. Was: no writer.

### C3. On the wire but never decoded
Nothing meaningful (Config 36-37 always zero; OTA frame has no error text).

### C4. App failures with no record anywhere (feeds Part 5, B3)
1. JS exceptions and render crashes - no ErrorBoundary or global handler in src/.
2. Telemetry decode errors and monitor errors - dropped silently
   (bleTransport.ts:242, 246); a contract mismatch looks like stale data.
3. Waveform misses and bulk refusal codes - in-memory count only (store.ts:834-836).
4. Bulk "timed out" / "stalled" - autoSyncError, memory only (store.ts:673).
5. OTA failures - component state only (firmware.tsx:192, 225-234).
6. Cloud push failures - cloudError, memory only (store.ts:1068).
7. Swallowed: reportDurableToDevice (sync.ts:1241), calibration snapshot write
   (store.ts:1340-1341), link-event writes (.catch(() => {}), store.ts:1192).
8. GATT timeouts are recorded ONLY when they drop the link (link_events reason
   app-timeout:<op>, bleTransport.ts:309).

### C5. Cloud sync that can fail silently
1. Pulls of batteries, devices, alerts read `{ data }` without the error
   (sync.ts:306, 342, 411); an RLS refusal looks like "nothing to restore". The
   waveform pull returns null on any error (sync.ts:229-233).
2. Tombstones: `.update({deleted_at}).eq('id')` (sync.ts:1069-1073) clears the
   local tombstone on "no error", but an RLS-filtered update affects 0 rows with
   no error - a deleted vehicle can come back.
3. A refused row blocks its watermark and is re-sent every 60 s forever; the only
   sign is the in-memory cloudError. (The 20261001* migrations that build 38's new
   columns needed WERE applied on 2026-10-01, so that cause is closed.)
4. Every failure is summed into one `skipped` string and only the first non-
   transport message is shown (sync.ts:1255-1258); anything that looks like a
   dropped link reads as "will retry".

### Fix plan (app-side unless noted; all over the air plus cloud migrations)
1. B3 `app_events` table (Part 5) catching every item in C4, pushed to the cloud.
2. Push `device_calibration`; add and push `devices.zeroed`, `js_build`,
   estimator flags.
3. Persist C1: car state and telemetry flags on change, device SoC/SoH, rest
   fields, DeviceInfo capabilities, OTA outcomes.
4. C5: check every pull's error; verify a tombstone update affected a row; record
   each refused push in app_events with its reason; show per-table sync health on
   Diagnostics.
5. Board side, after S1: the event journal (B1) so failures the phone cannot see
   are stored on the board and pulled like cranks.

Revisit this part after the cloud session's 0.29.0 / app work lands (it changes
DeviceInfo bytes 16-29 and the app's store.ts), then re-run this audit.

## Part 7 - Field data, 2026-10-01 (cloud, read-only)

Lukesmobile (441d644f733a) drove 18:12-19:56 CDT; four cranks. Millennium Falcon (441d644f7402) on the bench.
Both boards report 0.29.1; both phones' last push was JS build 40. Releases: 0.28.0 15:21, 0.29.0 18:06,
0.29.1 18:19 CDT.

**FD1. Every crank today was followed by a PANIC reset ~7-11 s later.** CONFIRMED from link_events, HIGH.
Cranks 18:12:04, 19:49:44, 19:50:29, 19:53:19; 'up' rows with reset_reason 4 (PANIC) and uptime 1.2-1.5 s at
18:12:16, 19:49:57, 19:50:45, 19:53:32. estimator_state.reboots moves by exactly one per crank (423->424,
437->438->439->440). The window matches saveCrank (3 in-place writes, 3-10 s, F1). Not a TASK_WDT: an
exception. The crash report was NOT captured: those 'up' rows carry no crash columns and their reason text has
no "crash=" part, so the phone that recorded them ran a build before 39. The core dump is on the board.
Next: USB `crash` on that board, or reconnect it with a build-40 phone and read Diagnostics -> Last reset.

**FD1 update, 20:08 CDT - the crash report arrived (Luke's phone on build 40).** Two PANICs, both with
crash_flags 0x87 (PRESENT, CORE_SUMMARY_OK, CRUMBS_VALID, WAS_CONNECTED), loop phase BleBulk, sampler phase
SaveCrank, bulk op ListCranks, and the SAME exception PC 0x4010550a, which the 0.29.1 release ELF (CI run
36939912426) resolves to lfs_alloc (esp_littlefs littlefs/lfs.c:689) - LittleFS's block allocator, at an
assert/argument-setup site. So: the sampler task was writing the crank to flash while loopTask was serving
the phone's crank-list download, and the board died inside the filesystem's allocator. Store has no lock of
its own (F2). The first PANIC (boot 20:01:49) had ds_since_bulk saturated - no bulk request in that
session - yet a ListCranks was in flight: a stale transfer surviving a reconnect, which is F3 seen in the
field. Each crank is followed by a phone connect (advertising speeds up at KeyOn) and an immediate sync, so
the two always overlap. Full backtrace still wanted: USB `crash` on Luke's board.

**FD1 ROOT CAUSE (supersedes the concurrency reading above): the filesystem runs out of space during
saveCrank, and this SDK's littlefs panics (divide by zero in its "No more free space" message) instead of
returning LFS_ERR_NOSPC.** Proven from the release ELF and the core dump; full write-up and fix in
docs/CRASH_2026-10-01_LFS_NOSPC.md. The ListCranks overlap was coincidence.

**FD2. Every 0.29.x crank is SAMPLES_LOST and has no waveform.** CONFIRMED, HIGH. flags 68/76 = TEMP_VALID |
SAMPLES_LOST (| REST_UNCERTAIN), WAVEFORM_STORED clear; cranks up to 9-30 were 6 (WAVEFORM_STORED |
TEMP_VALID) with a trace in the cloud. SAMPLES_LOST makes every crank fail isMeasurementGrade, so health
cannot update from new cranks. Consistent with F6 (flash/NVS work stalling the DRDY ISR during a crank) and
with FD1 (the board dies before the waveform is written). Crank 13 (9-30, older firmware) also has no trace.

**FD3. 13 board restarts in ~10 minutes while driving, with no phone connected.** CONFIRMED count, cause
unknown, HIGH. reboots 424 (18:28) -> 437 (19:49); the 19:41 'up' had 3783 s uptime, so the board booted at
18:38:53 and was stable after. The link was down 18:30-19:41, so these were not sync-triggered. One
candidate is a firmware install (the 0.29.0 -> 0.29.1 window), unproven.

**FD4. A 70-minute hole in Luke's drive log.** CONFIRMED in the cloud, cause unproven, MEDIUM. samples has
nothing 18:30-19:40 (the disconnected window) though the board logs every 10 s while driving. Either not yet
downloaded, or lost to FD3. Check after the next connected sync.

**FD5. Board history downloads time out.** CONFIRMED, MEDIUM. app_events: "Downloading history timed out"
twice on the bench board (19:02, 20:02 CDT). Matches F4/F5.

**FD6. Crank CCA estimates run ~1.7x the rated 625 CCA.** CONFIRMED values, cause unproven, MEDIUM. cca_est
971-1126 and i_peak -842 to -902 A on a 625 CCA battery; r_int 4.9-5.4 mOhm. cca_est is the 5.4 V endpoint
with no derate (documented), but a current scale that reads high would inflate it the same way - the 100 uOhm
shunt value is still unverified (`cal shunt` against a clamp meter).

**FD7. Problem-log rows can carry the wrong firmware.** CONFIRMED, LOW. A connect.failed for the old
Toyota board (441d645096ae, 0.14.0) is stamped firmware 0.29.1: eventLog's context is the LAST connected
board, applied even when the row names a different one. Fix: stamp firmware only when deviceId matches.

**Good news in the same data.** The bench board's current reads -0.03 to -0.04 A from 18:30 CDT on (0.30 A
before): the 0.29.1 zero took. Luke's alternator charges to 14.1 V while driving. The problem log worked on
both phones on its first night (7 rows).

## Part 8 - Field data after 0.30.x, 2026-10-02 (cloud, read-only)

Full write-up: docs/FIELD_2026-10-02_0.30.md. In short:

- **FD1 - FIXED in 0.30.0, confirmed in the field.** Cranks #19 (0.30.0) and #20 (0.30.1) on Lukesmobile
  both saved with their waveforms uploaded, and the restart counter did not move after either.
- **FD2, 2026-11-04: cause found in the stored traces, fix in 0.44.0, unproven until a board runs it.** The holes start at
  the two prints `samplerTask` used to make: the near miss, at the first conversion 0.3 V below rest (usually about 20 ms
  before the trigger, on the pre-crank sag), and the trigger. Across 104 full-rate traces the step leaving each is 3-6x its
  neighbours, and on the 7 where the 0.3 V crossing lands on the dip's own fall the next point is up to 4 V lower. Both
  prints moved to loopTask. **F6 stays open for the rest:** 733a #106 lost a further 28 ms mid-crank, a different cause.
  Check: lost class on the first 0.44.0 cranks, and `crank csv` for the count.
- **FD2 - STILL OPEN, and now the top item.** Both 0.30.x cranks are flags 70 = WAVEFORM_STORED |
  TEMP_VALID | SAMPLES_LOST, so they are still rejected for state of health (kSohRejectCflags). The lost
  count (CrankRecord::lost_samples) is not on the BLE wire, so read it from the serial console
  (`crank list`) before choosing between F6 (a stall during capture) and a tolerance.
- **FD5 - FIXED in 0.30.1 (+ app build 43), confirmed.** The history Probe read the whole log before its
  first frame; it now decides whole segments from their epoch bounds (docs/PLAN_0.30.1_HISTORY_PROBE.md).
  No history timeout on either board since.
- **FD7 - FIXED in app build 41.** Problem-log rows carry a firmware version only for the board they name.
- **New, watch:** free heap bottoms out at ~23-25 KB once the 33 KB waveform scratch is allocated.
- **New, app:** the "keeps restarting" alert counts USB flashing (POWERON boots); iOS's speed -1
  ("unknown") is stored as a speed in location_points. App repo OPEN_WORK.md section Y.

## Closed

- B3 / B4 (app side) - app event log and the Problems & events timeline: JS build 40, BatteryBuddy
  PR #15, migration 20261001233700. Asserted by BatteryBuddy __tests__/problems.test.ts. The board-side
  journal (B1) is still open and depends on S1.
- F11 - current-zero guard (band 4000 counts, console `zero force`): firmware
  0.29.1, PR #14, published to stable 2026-10-01. Asserted by
  test/zeroguard_vectors.cpp. Bench confirmation on the board still to record.
