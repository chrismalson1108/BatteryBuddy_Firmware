# Root cause investigation (second attempt): 13-second resets on connect, firmware 0.25.0, device 441d644f733a

> **Status, 2026-10-01 (added when this report was committed).** The cause is
> NOT yet proven. Sections 4 and 5 were written against 977f47e. What the
> 0.28.0 branch adds on top:
>
> - It moves every flash/NVS write off the Bluedroid task.
> - It replaces the 156-open crank search with one ordering pass.
> - It adds the self-describing crash report of section 5.2: core-dump summary,
>   RTC breadcrumbs, the starved task, and DeviceInfo bytes 16-29. The firmware
>   `crash` console command prints it too. The layout that shipped is the one
>   in src/CrashReport.h, not the proposal in 5.2.
> - The release CI now keeps firmware.elf.
>
> The samples-probe binary search and the LittleFS append-only redesign
> (section 4, status C) are DEFERRED until a crash report or the serial capture
> of section 5.1 implicates them. This project has shipped three wrong diagnoses
> of one fault by fixing before measuring. Do section 5.1 step 0 first.


Written 2026-10-01. Read-only on all three repositories. Every claim is tagged
VERIFIED (code or data I looked at, with the file:line or the SQL) or INFERRED
(reasoning from verified facts, or framework behaviour recalled but not read in
source here, because arduino-esp32 2.0.17 ships ESP-IDF 4.4 as prebuilt .a files).

Trees used: 0.25.0 = a8877c5 (a detached worktree); current = 977f47e via
`git show`; app build 37 = 80a9309; app HEAD = 176af0f (BatteryBuddy repo).

---------------------------------------------------------------------------

## 0. The answer in one paragraph

The deaths are real resets, not phone-side drops (VERIFIED by reboot-counter
arithmetic, 1.3). They happen about 10-11 s after ANY sync starts, not only the
connect-time one: sessions that outlived the first sync died at exactly 120+11 s
and 240+11 s, i.e. 11 s after the app's periodic autosync fired (VERIFIED, 1.4).
The syncs that kill are the small "nothing new" ones; syncs that moved 2,021 rows
plus waveforms survived (VERIFIED, 1.4). The one long-lived session ran on a boot
where the estimator never executed - every RawState field written inside
pollEstimators() after its volts guard was still at its initialiser after 20
minutes at rest - which means the sampler produced no finite conversion on that
boot (ADC offline at boot: no sampler task, no TWDT subscription, no DRDY
interrupt, no log writes, no estimator); it is NOT evidence that NVS failed
(VERIFIED code path, 1.5). Taken together the data say: a software reset, fired a
fixed ~10 s after the sync-start workload begins, present only while a central
is connected, absent when the sampler/estimator/log-write machinery is absent.
That is the signature of the 10 s task watchdog panic (esp_task_wdt_init(10,
true), main.cpp:248) with IDLE0 or loopTask starved; which one, and what loopTask
was doing, the available data cannot say (section 3). The SetTime-on-Bluedroid
NVS write - the lead's top candidate - cannot be the cause of the 251 s and 131 s
deaths, because a periodic sync sends no SetTime (VERIFIED, 1.4). The decisive,
cheap proof is a USB serial capture of one death (it prints the starved task's
name) plus the ELF core dump already in the coredump partition on the car
(section 5).

---------------------------------------------------------------------------

## 1. What the data say (SQL run read-only on project nykujnarummkpzvabcqc)

### 1.1 Session lifetimes

```sql
with ev as (select epoch_s, event from link_events where device_id='441d644f733a'),
ups as (select u.epoch_s up_at,
  (select min(d.epoch_s) from ev d where d.event='down' and d.epoch_s > u.epoch_s) down_at,
  (select min(u2.epoch_s) from ev u2 where u2.event='up' and u2.epoch_s > u.epoch_s) next_up
  from ev u where u.event='up')
select life, count(*) n from (select down_at-up_at life from ups
  where down_at is not null and (next_up is null or down_at <= next_up)) s
group by life order by life;
```
VERIFIED: 377 closed sessions; 351 (93.1 %) between 11 and 20 s; mode 13 s (144),
then 14 (71), 15 (35), 11 (24), 16 (21), 17 (17), 12 (16). Long sessions: 1217,
948, 499, 363, 251 x3, 144, 132, 131, 87, 84, 74, 51 x2, 47, 38, 28 s.

### 1.2 When, and on which firmware

```sql
select to_char(to_timestamp(floor(epoch_s/600)*600),'MM-DD HH24:MI') b,
  sum((event='up')::int) ups, sum((event='down')::int) downs
from link_events where device_id='441d644f733a' group by 1 order by 1;
```
VERIFIED storm windows (UTC): 09-29 17:08-17:43 (26 sessions, median 15 s);
09-29 19:29-21:09 (255 sessions, median 13-14 s, ZERO estimator_state rows);
09-30 01:26-01:37 (21, median 19 s); 09-30 02:02-02:10 (15); 09-30 03:14-03:28
(8, incl. three 251 s sessions); 09-30 16:40-16:47 (20, median 11 s);
09-30 22:04-22:37 (31, median 12 s); 10-01 02:01 (1, 51 s).

Firmware era. VERIFIED: 0.25.0 was committed 2026-09-29 21:34:16 UTC (a8877c5)
and published 21:35:33 UTC (firmware_releases). crank_events.uptime_ms give boot
instants: crank 5 (19:20:33, uptime 6291 s) -> boot 17:35:42; crank 6 (20:36:17,
4.3 s) -> boot 20:36:13; crank 7 (01:26:07 on 09-30, 15391 s) -> boot 21:09:36
on 09-29; crank 8 (03:14:42, 100.4 s) -> boot 03:13:02; crank 9 (16:39:05,
47484 s) -> boot 03:27:41. INFERRED: the 255-session storm of 19:29-21:09 ran
on a build booted before 0.25.0 existed (0.23.0 unless Chris USB-flashed an
uncommitted tree); the board then ran unbroken 21:09:36 -> 01:26:07 with no
phone connected (link_events gap): zero resets disconnected. devices.firmware =
'0.25.0' was written at the 03:28:44 connect, so every session from 03:14 on
09-30 is VERIFIED 0.25.0. 0.23.0 and 0.25.0 give the same lifetime shape
(medians 13-14 vs 11-13 s).

### 1.3 The deaths are resets (reboot-counter arithmetic)

estimator_state.reboots is socstore's NVS boot counter, published in RawState
byte 64 (Ble.cpp 0.25.0:757). In the 03:14-03:28 window (VERIFIED):

| session up | life | reboots read in session | arithmetic |
|---|---|---|---|
| 03:14:01 | 251 s | 348 (03:14:35), 348 (03:15:48) | |
| 03:18:20 / 03:18:36 / 03:18:52 | 11 / 11 / 12 s | - | |
| 03:19:09 | 251 s | 352 (03:19:27, 03:21:40) | 348 + 4 deaths |
| 03:23:25 | 11 s | - | |
| 03:23:49 | 251 s | 354 (03:24:08) | 352 + 2 |
| 03:28:20 | 74 s | 355 (03:28:44) | 354 + 1; still 355 at 16:41:02 |

Every 11 s and 251 s session end advanced the counter by exactly one; the 74 s
session end (03:29:34) did not - that was the phone leaving. The first
investigator's lead (c) - all 377 'down' rows have NULL reason - is a VERIFIED
fact but the inference "matches the app's timeout-driven dropLink()" is wrong:
dropLink emits phase 'error' with message 'The monitor stopped responding'
(bleTransport.ts@80a9309:267-272) and the drop handler records s.message for the
error phase (store.ts@80a9309:602-604), so a dropLink would leave a non-NULL
reason. NULL means the native onDisconnected fired with a null error
(store.ts:594-596) - consistent with a link lost to a reset.

### 1.4 Deaths come ~11 s after a sync starts, whatever the sync carries

In build 37 the 'up' row is written after connect, readInfo, SetTime, readConfig,
subscribeTelemetry and readStatus, immediately before refreshFleet and
syncIfNeeded() (store.ts@80a9309:805-825), so 'up' is sync start to within ~1 s.
The autosync timer is 120 s (store.ts:816).

```sql
with ev as (...), ups as (...), s as (select up_at, down_at, down_at-up_at life from ups where down_at is not null)
select to_timestamp(up_at) up_at, life,
 (select count(*) from estimator_state e where e.device_id='441d644f733a' and e.read_at between s.up_at-2 and s.down_at+1) est_reads,
 (select min(extract(epoch from to_timestamp(e.read_at)) - s.up_at) from estimator_state e where ...) est_dt,
 (select count(*) from samples sm where sm.device_id='441d644f733a' and sm.synced_at between to_timestamp(s.up_at-2) and to_timestamp(s.down_at+1)) samples_in,
 (select count(*) from crank_events c where ...) cranks_in, (select count(*) from waveforms w where ...) waves_in
from s where up_at >= extract(epoch from timestamp '2026-09-30 01:30:00+00') order by up_at;
```
VERIFIED:
- 03:14:01 (251 s): first sync completed at +34 s (11 samples); death at 251 =
  240 s timer + 11 s. Same for 03:19:09 (251; syncs completed at +18 and +151)
  and 03:23:49 (251; +19, +154, +227).
- 16:40:28 (131 s): first sync moved 2,021 samples + 1 crank + 1 waveform and
  completed at +34 s; death at 131 = 120 + 11, on a sync with nothing new.
- 22:04:10 (132 s): 3 cranks + 3 waveforms synced at +45 s; death at 132 = 120 + 12.
- Every 11-14 s session: no estimator_state row, i.e. death before the sync
  reached DB.recordEstimatorState (which follows getSamples).
- The 1217 s survivor (02:49:50): 11 syncs every 120 s, each complete in ~8 s.

So the lethal workload begins at sync start and the death follows ~10-11 s later;
transfer volume is irrelevant (the large syncs lived). Lead (a) VERIFIED.
Nothing in a periodic sync sends CMD_SET_TIME (store.ts@80a9309:670 is in
connectTo only; sync() :888-1070 sends no command), so the SetTime/NVS path
cannot be the cause of the 251 s and 131 s deaths. SetDurableSeq is sent from
sync.ts:829 after a cloud push, and Store::setDurableSeq returns before any NVS
write unless the value rises (Store.cpp:511) - not a per-sync write either.

Sync speed is itself a clue: on normal boots a tiny sync took 18-34 s; on the
survivor boot 8 s (VERIFIED). Something on normal boots roughly triples the
board-side sync time.

### 1.5 The survivor boot: estimator never ran; NVS state unknown

```sql
select to_timestamp(read_at), reboots, state_saved_at, anchored, trip_chg_as, trip_dsg_as,
  park_seconds, park_open, rated_cca, ocv_method from estimator_state
where device_id='441d644f733a' order by read_at;
select to_timestamp(epoch_s), volts, amps, temp_c from samples where device_id='441d644f733a'
 and epoch_s between extract(epoch from timestamp '2026-09-30 01:50:00+00') and extract(epoch from timestamp '2026-09-30 03:16:00+00') order by 1;
```
VERIFIED: 12 reads 02:02:38-03:09:59 all read reboots 0, state_saved_at 0,
trip_chg_as 0.0, trip_dsg_as 0.0, park_seconds 0, park_open false, rated_cca
null, while the car sat at 12.63-12.71 V / -0.5 A (rows 02:41:20, 03:13:40); no
log rows at all between 02:41:20 and 03:13:40.

Code (VERIFIED, 0.25.0): every one of those fields is written only in
pollEstimators() AFTER `if (!isfinite(a.volts)) return;` (main.cpp:312; writers
:466-485 and :430-443). a.volts is g_volts (Sampler.cpp:705), assigned only on a
successful conversion in samplerTask (:387), NAN at boot (:26) and never reset -
resetWindow() clears min/max/sums only (:734-740). A boot whose RawState is all
initialiser after 20 minutes is therefore a boot on which the sampler produced
no finite conversion: Sampler.begin() returned false (AdcSense offline -> "not
starting", Sampler.cpp:632-636: no task, no esp_task_wdt_add, no DRDY interrupt)
or every frame failed. On such a boot Store.poll() writes no rows either
(Store.cpp:795), matching the empty log. reboots=0 is the UNPUBLISHED field, not
proof that SocStore::begin() failed; and park_seconds=0 over 20 min at rest is
incompatible with a running estimator whether or not NVS opened (the SOC tracker
does not depend on NVS). Lead (b) stands as a data point - the only long session
was on an anomalous boot - but its mechanism is corrected: that boot had no
sampler/estimator/log-writer, not no NVS. INFERRED: a USB power-cycle or console
session around 02:41 (lone row at 02:41:20; reboot at 03:13:02 with no phone
connected) is the likeliest origin; only Chris knows.

The 14 short sessions 02:04-02:10 each left a first-poll row with a real
timestamp 20-40 s apart (02:04:19, 02:05:02, 02:05:30, 02:06:35, 02:06:45,
02:07:20, 02:07:45, 02:08:25, 02:08:46, 02:10:14 - VERIFIED) and a socstore save
at 02:10:04 (state_saved_at 1790734204): those boots had NVS and a restored clock
floor and still died every ~15 s.

### 1.6 Parked vs running

VERIFIED: the 03:14-03:28 deaths happened with the alternator up (13.7-13.8 V,
+10 A at 03:14:53-03:15:53); the 22:04-22:37 deaths with the car parked. Same
lifetimes. Nothing supply-related distinguishes them.

---------------------------------------------------------------------------

## 2. Enumeration of reset paths from the connect/sync sequence

Framework facts (VERIFIED in ~/.platformio/packages/framework-arduinoespressif32/tools/sdk/esp32/sdkconfig):
TWDT watches IDLE0 only (CHECK_IDLE_TASK_CPU0=y, CPU1 not set), default 5 s;
main.cpp:248 re-inits to 10 s with panic, :249 subscribes loopTask; Sampler.cpp
:648 subscribes the sampler. loopTask core 1 (CONFIG_ARDUINO_RUNNING_CORE=1,
8 KB stack); sampler core 1 prio 5, 4 KB stack (Sampler.cpp:639-640); Bluedroid
host and controller core 0 (BTDM_CTRL_PINNED_TO_CORE=0, HLI on). INT WDT 300 ms
both cores. Brownout level 0. Coredump to flash, ELF, CRC32, CHECK_BOOT. Flash
erase yields every 10 ms. LittleFS READ/PROG 128 B, cache 512, lookahead 128,
ASSERTS=y. drdyIsr is IRAM_ATTR (Sampler.cpp:144) but arduino-esp32 2.0.x
attachInterrupt does not allocate the GPIO ISR with ESP_INTR_FLAG_IRAM, so DRDY
edges are masked during flash operations (INFERRED).

### 2.1 (i) IDLE0 starved for 10 s on core 0

Nothing of ours is pinned to core 0, so IDLE0 can be starved by:

(a) A Bluedroid busy loop. Our GATT callbacks on the BTC thread: SetTime ->
Store.setEpochAtBoot -> clk::syncFromPhone (settimeofday + NVS putUInt "floor",
putFloat "ppm" on a second sync; Clock.cpp:90,98) then clock_prefs.putUInt
"last_epoch" (Store.cpp:835); Config write -> saveCommissioning (5 NVS puts,
Ble.cpp:374-381); Acked/DurableSeq (Store.cpp:506, :519-520); CMD_REBOOT /
OTA_FINISH delay()s. All blocking waits, not spins; all connect-time or rare.

(b) Core-1 flash operation sequences. Every SPI-flash read/program/erase from
core 1 goes through spi_flash_disable_interrupts_caches_and_other_cpu(): take
the flash-op mutex, suspend the scheduler on core 1, park core 0 via IPC in
spi_flash_op_block_func (prio 24, interrupts disabled, spinning until the op
ends) - INFERRED from IDF 4.4 cache_utils.c. During the park nothing on core 0
runs but the BT controller's high-level interrupts. Between ops core 0 resumes;
IDLE0 gets a slot only if BTC/BTU/esp_timer/controller are all blocked at that
instant. A long back-to-back flash sequence on core 1 while the host has work
in every gap (connected phone: our 12 ms notifies, ACKs, reads, telemetry)
starves IDLE0; the same sequence with no phone leaves the gaps idle. This is the
only mechanism found that is (1) only-while-connected, (2) volume-independent,
(3) absent when the sampler/estimator/log-writer is absent. The core-1 flash
sequences in a sync:
 - BULK_LIST_CRANKS: Store.crankCount() + 12 x loadCrankMeta(i), each an
   orderSlotsByAge (12 readSlotMeta opens of the 395 KB crank file) plus one
   more open: 156 LittleFS open/seek/read/close, unbudgeted, inside one
   serviceBulk() (Ble.cpp:1218-1233; Store.cpp:712-726, :672-678). Reads only;
   INFERRED 0.5-2 s.
 - BULK_SAMPLES probe: 157 x Store.readLog(row, 64) (Ble.cpp:1102-1121,
   Store.cpp:896-913): header open + file open + 64 seek/read pairs over a
   120 KB CTZ file, thousands of small flash reads per 150 ms pump pass for
   several seconds, only delay(20) between passes. Reads only.
 - Store.poll() row write (Store.cpp:809-821): a 12-byte write in the MIDDLE of
   the 120 KB ring. LittleFS implements a mid-file write by copying the rest of
   the file forward on flush (the "188 KB per 12-byte row" fact): tens of block
   erases plus hundreds of 128-byte programs per row, INFERRED 1-5 s of nearly
   back-to-back flash ops, every 10 s in rest/drive capture, every 60 s
   otherwise. Absent on the survivor boot (no finite volts -> no row). Also
   happens all day while disconnected without killing the board - exactly what
   the gap argument predicts.
 - finishCrank -> Store.saveCrank on the sampler task: 32.9 KB into the middle
   of a 395 KB file, same O(file) copy, INFERRED several seconds, cranks only
   (main.cpp:238-242 raised the TWDT to 10 s for this).
 - socstore::saveNow (8 NVS puts, SocStore.cpp:651-658), 10-min floor save: ms.
 What (b) does NOT explain cleanly: the death latency clusters at 11-13 s with a
 ~2 s spread, so the lethal sequence starts 0-2 s after sync start on every
 sync. The LIST scan and the probe start there; a 10 s row write would start at
 a random phase relative to the sync and give a 0-20 s spread. Either the
 probe's read bursts alone keep IDLE0 out while sync traffic fills the gaps, or
 two sequences overlap. Not settleable from the code; one serial capture or the
 core dump settles it.

### 2.2 (ii) The sampler fails to reach esp_task_wdt_reset() for 10 s

The sampler loop (Sampler.cpp:355-410) feeds at the top of every pass and blocks
only in ulTaskNotifyTake(100 ms) and vTaskDelay(5). Other blocking primitives:
the SPI mutex in AdcSense.sampleNoWait() (sole SPI user while running; main.cpp
:572 skips AdcSense.poll()); LittleFS and Wire locks inside finishCrank() -
cranks only; portENTER_CRITICAL(&g_mux) shared with loopTask's snapshot()
(microseconds). During loopTask flash ops the sampler is frozen for the op's
duration and resumes between ops, so it keeps feeding. No sync-correlated 10 s
block on the sampler exists in the code. The survivor's "no sampler task" fits
(ii) but equally (i)(b), since no sampler also means no estimator and no rows.

### 2.3 (iii) Other reset paths

- INT WDT (300 ms): erase chunks are 10 ms with yields; our critical sections
  are microseconds; the IPC park ends with each op. Weak.
- Brownout (reason 9): needs a connect-correlated supply dip; against: identical
  lifetimes parked and charging (1.6), zero resets in 29 h disconnected including
  -870 A cranks, fixed ~10 s latency after a software event. One read of
  esp_reset_reason() decides it.
- abort()/assert: CONFIG_LITTLEFS_ASSERTS=y (an inconsistent FS aborts);
  Bluedroid osi_malloc failure (66,720 B free at connect per the team; each
  in-flight notify ~150 B). Weak; the dump shows them.
- Stack overflow (CANARY -> panic): sampler 4 KB with finishCrank's float printf
  + LittleFS write path - cranks only; loopTask 8 KB with two 768 B
  LogSample[64] arrays in pumpBulk - plausible headroom. Weak.
- loopTask blocked forever in BLECharacteristic::notify(): esp_ble_gatts_send_indicate
  -> btc_transfer_context -> osi_thread_post(..., OSI_THREAD_MAX_TIMEOUT), and
  osi/thread.h:66 says MAX_TIMEOUT "means blocking forever" (VERIFIED header). If
  the BTC queue is full because the BTC thread is stalled, loopTask blocks and
  the TWDT fires on loopTask. What stalls BTC for seconds: our callbacks doing
  NVS (connect-time only) or the BTC thread frozen by core-1 flash sequences
  (back to (i)(b)). A real loopTask-TWDT path; the dump distinguishes it
  (loopTask's backtrace ends in xQueueGenericSend from btc_transfer_context).
- BLE supervision timeout without a reset: EXCLUDED by 1.3.

---------------------------------------------------------------------------

## 3. Ranking

1. TWDT (10 s, panic), IDLE0 starved, by long core-1 flash sequences (LittleFS
   log-row copy-on-write; the LIST scan; the samples probe) parking core 0
   repeatedly while Bluedroid host work fills every gap. FOR: resets confirmed
   (1.3); only while connected; fixed latency after sync start, volume-
   independent (1.4); vanishes when the estimator/log-writer is absent (1.5);
   0.23 -> 0.25 unchanged because none of those sequences changed; syncs run 3x
   slower on normal boots (flash contention). AGAINST: the ~2 s tightness of the
   latency is not derived; no single sequence is proven to reach 10 s.
2. TWDT with loopTask starved: blocked in the BTC post queue inside notify(), or
   busy >10 s in LIST scan + probe + a coincident row write. FOR: loopTask does
   the sync work; latency fits. AGAINST: the survivor's loopTask ran the same scan
   and probe and lived (without row writes).
3. TWDT with the sampler starved. FOR: the survivor had no sampler task. AGAINST:
   no sync-correlated blocking primitive on the sampler; crank-only at most.
4. Brownout - against as in 2.3; one byte of esp_reset_reason() decides.
5. Bluedroid/LittleFS abort or heap failure - weak; the dump shows it.
6. INT WDT, stack overflow - weak.

Not discriminable with the available data: 1 vs 2 vs 3 (same reset class,
TASK_WDT, different named task), and within 1 which flash sequence is the long
one. All settled by the serial line at the moment of death or by the dump's
per-task backtraces.

The team's 0.23.0 diagnosis ("~3-4 s of connect then ~10 s of blocked loop()
inside the full-log transfer") identified the reset CLASS correctly and the
blocking WORK wrongly: making the transfer resumable (0.25.0) and bounding the
refetch (build 37) changed nothing (1.2), because the "nothing new" syncs that
still kill the board stream almost no data.

---------------------------------------------------------------------------

## 4. Status against 977f47e and the in-flight lanes

| candidate | 977f47e | in flight (fw-ble / fw-main-wiring) | status | minimal fix if still open |
|---|---|---|---|---|
| SetTime NVS writes on the Bluedroid task | live: Ble.cpp:532-533 -> Store.setEpochAtBoot -> syncClock -> clk::saveFloor NVS (Store.cpp:849, Clock.cpp:147-150) | fw-ble WAVE-2 item 1 + FW-02 move all flash/NVS off the BTC thread | B | n/a - hygiene, not the cause (1.4) |
| 156-open LIST scan / 12-open waveform search | Store.findSlotBySeq / loadCrankBySlot exist (Store.cpp:351, :609) but Ble.cpp still loops loadCrankMeta (:1240) and loadCrank (:1273) | fw-ble item 2 | B (LIST still needs one orderSlotsByAge per sync: 12 opens) | n/a |
| Samples probe (full-ring scan of 10,000 rows every sync) | unchanged (Ble.cpp:1102-1121) | pump/BulkStage kept; no algorithmic change | C | rows are time-ordered: binary-search the first row >= since over l.used (O(log n) reads), count forward; fall back to the scan only if a clock step broke monotonicity |
| Log-row copy-on-write (O(file) per 12 B) | unchanged (Store.cpp:811-817) | fw-store deferred "W2-021 LittleFS design" (app-docs brief item 5) | C | append-only chunk files /log/NNN.bin of 64 rows, delete the oldest on wrap: one 12 B append per row; interim: never write mid-file |
| Crank save copy-on-write (32.9 KB into 395 KB) | unchanged | per-slot files in the same deferred design | C (crank-only, not this fault) | same design |
| loopTask blocked in notify() on a full BTC queue | unchanged (Ble.cpp:1065-1069) | none | C, only if the dump shows it | bound in-flight frames per connection interval; wait on CONF/congestion before posting (needs raw esp_ble_gatts callbacks; BLEServerCallbacks has no CONGEST) |
| Reset reason visible to the app | done: Status 28-29 = esp_reset_reason() since 0.26.0 (Ble.cpp:975, :1349 at 977f47e); app HEAD decodes (src/domain/resetReason.ts; 7b692f2, c516e6e) | app lane adds link_events.reset_reason/uptime_ms | A - but the board runs 0.25.0 and writes 0 | OTA to 0.27.1 first |
| Sampler TWDT re-subscription after stop/start | done in 0.25.0 (Sampler.cpp:697) | - | A | - |

Note for the fw-ble lane: its root-cause paragraph names the SetTime/NVS path
as "the highest-value change". The periodic-sync deaths (1.4) rule that out as
the cause. Moving flash off the BTC thread is still right; it will not stop the
resets.

---------------------------------------------------------------------------

## 5. The proof

### 5.1 Chris, today, on the 0.25.0 board over USB, no reflash

Step 0 - cheapest decisive test (10 minutes, no ELF). Plug USB, `pio device
monitor -b 115200`, connect the phone, wait ~13 s. The ESP-IDF 4.4 TWDT ISR
prints: "Task watchdog got triggered. The following tasks did not reset the
watchdog in time:" then one line per starved task (IDLE0 (CPU 0) / loopTask
(CPU 1) / sampler (CPU 1)), "Tasks currently running: CPU 0: <name> CPU 1:
<name>", "Aborting.", a backtrace of the interrupted task, "Rebooting..." - or a
Guru Meditation Error with EXCCAUSE, or "Brownout detector was triggered". The
next boot prints "Boot: reset reason N" (main.cpp:257): 6 TASK_WDT, 4 PANIC,
5 INT_WDT, 9 BROWNOUT. Save the whole capture; it decides 3.1-3.4. Two 30 s
variants on the same cable: (a) `log every 0` on the console (disables the slow
log, Store.cpp:775) then reconnect - if the deaths stop, the row copy-on-write is
the lethal sequence; (b) boot with the ADC cable off (sampler never starts) -
should reproduce the survivor.

Step 1 - pull the core dump already on the car (READ ONLY; esptool resets the
board into the bootloader and back; RTC memory is lost, flash untouched):
```
esptool.py --chip esp32 --port <PORT> --baud 921600 read_flash 0x8000 0xC00 ptable.bin
python3 gen_esp32part.py ptable.bin        # proves 'coredump' at 0x3F0000/0x10000 is ON THE BOARD
esptool.py --chip esp32 --port <PORT> --baud 921600 read_flash 0x3F0000 0x10000 coredump.bin
esptool.py --chip esp32 --port <PORT> --baud 921600 read_flash 0xE000 0x2000 otadata.bin
esptool.py --chip esp32 --port <PORT> --baud 921600 read_flash 0x10000 0x180000 app0.bin   # 0x190000 for app1
esptool.py image_info --version 2 app0.bin  # project, compile date/time, IDF version, ELF SHA256 of the RUNNING build
```
The coredump partition has been in the table since the dual-OTA commit b09d5a9
(2026-09-25; VERIFIED `git log -S coredump -- partitions_ota.csv`) and that table
had to be USB-flashed (README.md:55), so it should be on the board (INFERRED;
gen_esp32part proves it). The partition holds only the LATEST panic (each dump
overwrites): the 10-01 02:01 or 09-30 22:37 death - still a 0.25.0 sync death.

Step 2 - decode. `pip install esp-coredump`, then
`esp-coredump --chip esp32 info_corefile --core coredump.bin --core-format raw <firmware.elf>`
(`dbg_corefile` for GDB: `info threads`, `thread apply all bt`). For a TWDT
death expect: crashed task = whatever core 0 ran when the ISR fired (IDLE0 or a
BT task), backtrace ending task_wdt_isr -> abort, EXCCAUSE 0 (panic_abort's
trap). The answer is in the OTHER threads: where loopTask sat (lfs_*, nvs_*,
xQueueGenericSend from btc_transfer_context, vTaskDelay) and where the sampler
sat (ulTaskNotifyTake vs lfs_*). esp_reset_reason() is not in the dump; the
serial boot line gives it.

The ELF problem. The release workflow archives firmware.bin only
(firmware-release.yml last step); 0.25.0's ELF is gone. VERIFIED from commit
e589cb1 (citing run 36780578220): the CI toolchain for the 0.27.1 publish was
PlatformIO 6.2.0, Espressif 32 7.1.3, arduino-esp32 2.0.17, xtensa
8.4.0+2021r2-patch5, libs 1.1.1/1.2.0/1.0.1 (I could not read the LukeVoelker
repo's Actions from this session). The container build uses espressif32 6.9.0
and came out 208 B smaller than CI for 0.27.0 (1,332,048 vs 1,332,256; VERIFIED
proof_final.out vs firmware_releases) - a different platform release shifts the
link layout, so a 6.9.0 ELF must NOT symbolise the car's dump. Byte-for-byte
identity is impossible by construction even with the right platform:
fwver::kBuildDate = __DATE__ " " __TIME__ (Version.h:24) and the esp_app_desc_t
time/date/app_elf_sha256 differ per build, which is also why the published
sha256 (0e4a2e0b...) can never be reproduced. What CAN be shown: rebuild a8877c5
with platform espressif32@7.1.3, PlatformIO 6.2.0 and the three pinned libs;
(1) firmware.bin must be exactly 1,332,096 B (firmware_releases.size_bytes for
0.25.0); (2) download the official bin (Actions artifact firmware-0.25.0, or
Supabase storage stable/batterybuddy-0.25.0-0e4a2e0b93fc.bin) and
`cmp -l official.bin rebuilt.bin`: differences confined to the app-descriptor
region (image offset 0x20-0x120) and the 20-byte kBuildDate string prove code
and rodata are laid out identically, so the rebuilt ELF's symbols are valid for
the dump. If the sizes differ, CI's platform at 21:35 on 09-29 was not 7.1.3;
that publish run's "Build" step log says which.

Without any ELF: the raw partition is a 24-byte header (data_len, version,
tasks_num, tcb_sz, mem_segs_num; u32) followed by an ELF core (INFERRED layout
from IDF 4.4 core_dump_elf.c). `readelf -n` on the sliced ELF lists per-task
CORE/NT_PRSTATUS notes (PC, A0-A15 per task) and PT_LOAD segments with each TCB
and stack; FreeRTOS pcTaskName[16] sits at TCB offset 52 (pxTopOfStack, two
20-byte list items, uxPriority, pxStack, then the name), so `strings -n 4` shows
every task name; the EXTRA_INFO note carries the crashed TCB pointer, EXCCAUSE,
EXCVADDR, EPC1-7; ESP_CORE_DUMP_INFO carries the app ELF SHA256 to match against
image_info. Task names and raw PCs come out with no ELF; symbol names need the
rebuilt one.

### 5.2 The 0.28.0 diagnostic (INFERRED ~2-4 KB against ~226 KB headroom; measure with pio run)

(1) Boot-time core-dump summary, after ota::beginAndCheckRollback() and LOG.begin():
```
if (esp_core_dump_image_check() == ESP_OK) {              // VERIFIED exported by libespcoredump.a
  auto *s = (esp_core_dump_summary_t*)malloc(sizeof *s);
  if (s && esp_core_dump_get_summary(s) == ESP_OK) {       // VERIFIED exported; needs TO_FLASH + ELF format, both set
    LOG("CORE: task", s->exc_task, "pc", s->exc_pc, "cause", s->ex_info.exc_cause,
        "vaddr", s->ex_info.exc_vaddr, "elf", (const char*)s->app_elf_sha256);
    for (uint32_t i = 0; i < s->exc_bt_info.depth; ++i) LOG("CORE: bt", i, s->exc_bt_info.bt[i]);
    g_lastDeath.fromSummary(*s);
  }
  free(s);
}
```
Do not erase the image (Chris may still pull it over USB). For a TWDT death
exc_task is the task the ISR interrupted on core 0, not the starved one - the
breadcrumbs carry that.

(2) RTC_NOINIT breadcrumbs. `RTC_NOINIT_ATTR static struct { uint32_t magic,
loopFeedMs, samplerFeedMs, syncStartMs; uint8_t loopPhase, blePhase,
samplerPhase, bulkOp, starved; } g_crumbs;` written at: top of loop()
(loopFeedMs; loopPhase 1..6 before BLE.poll, pollEstimators, Console.poll,
TempSense, Store.poll, StatusLed); inside pumpBulk/serviceBulk (bulkOp; blePhase
list-scan / probe / send / end); around the Store.poll row write and
socstore::saveNow (loopPhase LOG_WRITE / NVS_WRITE); top of samplerTask
(samplerFeedMs) and around finishCrank (samplerPhase); every BLE callback
(blePhase = opcode). Override the weak hook:
```
extern "C" void IRAM_ATTR esp_task_wdt_isr_user_handler(void) {  // VERIFIED weak in libesp_system.a
  const uint32_t now = (uint32_t)(esp_timer_get_time() / 1000); // IRAM-safe; NO TWDT API, NO LOG, NO flash
  uint8_t s = 0;
  if (now - g_crumbs.loopFeedMs    > 9000) s |= 1;
  if (now - g_crumbs.samplerFeedMs > 9000) s |= 2;
  if (!s) s = 4;                                                // neither of ours: IDLE0
  g_crumbs.starved = s; g_crumbs.magic = 0xDEAD5EED;
}
```
At boot, if esp_reset_reason() is PANIC/INT_WDT/TASK_WDT/WDT/BROWNOUT and the
magic matches, copy the struct into g_lastDeath, then clear the magic (RTC RAM
is random after power-on, hence the magic).

(3) Wire, no offset moves. DeviceInfo bytes 16-29 are genuinely spare: Ble.cpp
0.25.0:926-945 writes 0-15 and the CRC at 30-31 only, and the app's
decodeDeviceInfo reads bytes 0,1,2,3,4,5,6-11,12,14 only (codec.ts, VERIFIED).
Status is NOT usable: decodeStatus reads byte 2 as rssi and bytes 24-27 as an
IP (codec.ts, VERIFIED), so an old app would render junk. Config 30-37 are
claimed by FW-08; RawState's remaining spares after the lanes (75, 93-95, 121)
should stay for estimator use. Proposed DeviceInfo layout (static per boot, read
on every connect - the right cadence for a last-death record):
```
16  u8  resetReason      esp_reset_reason() of this boot (duplicate of Status 28-29)
17  u8  deathFlags       bit0 coredump present, bit1 summary parsed, bit2 crumbs valid,
                         bit3 loopTask starved, bit4 sampler starved, bit5 neither (IDLE0), bits 6-7 reserved
18  u8  loopPhase   19 u8 blePhase   20 u8 samplerPhase   21 u8 bulkOp
22  u32 excPc            (0 when no dump)
26  u32 msSinceSyncStart (loopFeedMs - syncStartMs at death; 0xFFFFFFFF = no sync in flight)
```
Degradation: an old app ignores 16-29 (never read; CRC stays at 30-31); old
firmware sends zeros and the new app treats byte 17 == 0 as "not reported" (the
rule RawState byte 2 already uses). Full detail - exc_task[16], EXCCAUSE/EXCVADDR,
backtrace, the whole crumb struct - over a new bulk op BULK_DIAG = 0x04 as a
flat buffer through the existing resumable pump (unknown ops hit "unhandled
bulk op" and send nothing). The app requests it only when byte 17 bit1 is set
AND firmware >= 0.28.0, else an old board leaves the app waiting out its 15 s
bulk timeout. Pin the op in __tests__/commandOpcodes.test.ts and the 14 bytes in
__tests__/contractVectors.test.ts (golden hex for bytes 0-15 and 30-31 unchanged).

(4) CI: add .pio/build/batterybuddy/firmware.elf to the upload-artifact path in
firmware-release.yml (and firmware-test.yml), and record the ELF SHA256 (from
`esptool.py image_info --version 2 firmware.bin`, which is what the dump's
app_elf_sha256 matches) in firmware_releases.notes or a new nullable column.

---------------------------------------------------------------------------

## 6. Not done / not verifiable here

- LukeVoelker repo Actions logs unreadable from this session; the platform
  version CI used on 2026-09-29 21:35 is INFERRED from the 0.27.1 run.
- AdcSense::refreshZeroForTemperature() not read (not in AdcSense.cpp; presumably
  inline in AdcSense.h); if it touches SPI while the sampler runs it belongs in 2.2.
- IDF 4.4 internals cited (cache_utils flash guard, task_wdt ISR text and
  abort(), btc_transfer_context's MAX_TIMEOUT post, core-dump header/note
  layout, TCB name offset) are from memory of the IDF sources; the prebuilt .a
  files only allowed verifying exported symbols and headers.
- In-flight lane state was read from the lane briefs and 977f47e, not from the lanes' trees.
