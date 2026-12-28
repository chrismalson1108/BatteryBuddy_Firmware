# Plan: park sleep (0.47.0)

Status: **built and host-tested, NOT FLASHED, NOT MEASURED.** Requested by Chris on
2026-12-28 through the batterybuddy agent, with a follow-up the same day: "in the
deepest tier, stop BLE advertising entirely while the car is parked". Code:
`src/ParkSleep.h` (pure policy), `src/ParkStore.{h,cpp}` (NVS + `park` console
command), `lib/Ble/src/Ble.cpp` (`applyAdvertisingRate`, `startAdvertising`),
`src/main.cpp` (`pollPark`, `applyDuty`), `src/StatusLed.*`. Tests:
`test/parksleep_vectors.cpp` (220 checks, three fuzzers), `test/remoteconsole_vectors.cpp`
(`park adcduty` is console-only).

**Revision 2 (same day, Chris: "I cannot re-flash any board; test it as hard as
you can and ship it"):** failsafes so a board can never end up permanently
invisible (section 2.2), the advertiser rebuilt as a pure, fuzzed state machine
driven by the controller's own completion events (section 4.1), and the
pre-existing service-UUID accumulation fixed (section 1.2).

Every value below marked **CHRIS** is a best-justified default that he should
confirm; everything marked **BENCH** cannot be known without a board.

**Update, 0.48.0:** an optional deep-sleep cycle now sits beside these tiers
(`docs/SLEEP_BACKBONE.md`, on by default). After 48 h with no phone and no change in
the car's state the board sleeps and wakes every 60 s, for 5 s in all, to check the
voltage and advertise, so it normally never reaches Silent at 7 days. Section 4's rule,
that the classifier keeps running whenever advertising is off, does not hold during
those sleeps: the timed wake takes its place, and a car event can be seen up to 60 s
late. With it off, everything below is unchanged.

## 1. What exists, and what this changes

| | before 0.47.0 | 0.47.0 |
|---|---|---|
| ADC duty cycling | `car::dutyFor()` continuous in every state (disabled 2026-09-25, all-zero counts after STANDBY) | **unchanged by default.** Opt-in `park adcduty on` (console/USB only) applies `dutyForWhenProven()` in the Light tier only |
| BLE advertising | 100-150 ms driving, 500-750 ms ParkedActive, 2.0-2.5 s Resting | the same while Awake; 5.0-6.0 s in Light; **off** in Silent |
| advertising interval on a state change | written to a struct that only `start()` reads, so it changed nothing until the next disconnect (see 1.1) | a changed interval stops and restarts the advertiser |
| status LED | solid green whenever nominal, for ever | dark in Light and Silent when nominal; fault red and connected blue unchanged |
| MCU sleep | none | **none** (and that is what makes Silent safe, section 4) |

### 1.1 A latent bug this fixes

Arduino's `BLEAdvertising::setMinInterval/setMaxInterval` only write
`m_advParams`; `start()` is what hands them to the controller. Before 0.47.0,
`Ble::applyAdvertisingRate()` only called the setters, and the advertiser was
started only at boot (state Unknown, so 2.0-2.5 s) and after each disconnect. So
the "fast when somebody is at the car" rate took effect only if a phone happened
to disconnect while the car was in a driving state, and then the board
advertised at 100-150 ms (Ble.cpp's own figure: about 7 mA) **until the next
disconnect**, typically for the whole following park. Now a changed interval
restarts the advertiser (only with no phone on the link). This changes today's
behaviour for every board, Awake tier included: the table is the same, it is
just finally applied. Pinned in `test/parksleep_vectors.cpp`.

### 1.2 A second latent bug, found in the review

`startAdvertising()` ran after every disconnect and called
`addServiceUUID(SVC_UUID)` each time. That call APPENDS to a vector, so the
advertised UUID list grew by 16 bytes per phone session; from the second
session it no longer fits the 31-byte advertisement, and every `start()`
allocated 16 x sessions bytes. What Bluedroid then advertised was never observed
(the app's `BBUD-` name-prefix fallback would hide a missing UUID). The
advertisement is now configured once, in `begin()`.

## 2. The tiers

| tier | entered when | radio | LED | ADC | flash |
|---|---|---|---|---|---|
| **Awake** | every non-parked state; or parked < `lightDays` | today's table | today | continuous | today |
| **Light** | Resting/ParkedActive for >= `lightDays` (**3 d, CHRIS**) with no crank, charge or run | Resting: **5.0-6.0 s**; ParkedActive: 500-750 ms (unchanged) | steady green off | continuous (opt-in: 25 % duty, **unproven**) | today |
| **Silent** | >= `silentDays` (**7 d, CHRIS**) AND Resting AND nothing to report (below) | **advertising OFF** | off | **continuous, always** | today |

"No drive" is reset by Cranking, Charging or RunningNotCharging (the engine ran).
KeyOn alone (radio on, no start) is not a drive: it wakes the board for as long
as it lasts but keeps the clock. The clock counts Resting and ParkedActive time
(a 0.5 A drain is still a park), is kept in NVS (`bbpark/q`), written at most
hourly while it grows and at once on a drive, and a reboot can lose up to an
hour of it - delaying a tier, never advancing one.

**Silent requires all of:** Resting (not ParkedActive); 15 minutes of
uninterrupted Resting (a door or key restarts it); no phone connected and no
connect/disconnect/boot in the last 15 minutes; the ADC measuring (a conversion
this pass, above 1 V, ADC online, sampler running); no raised fault
(`Fault.any()`: ADC, temperature sensor, BLE, current sign) and no latched Rin
jump; no SOC decline since the snapshot; rest-voltage SOC known and >= `lowSocPct`.
The console's `park` prints which of these is holding it.

### 2.2 The failsafes: a board must never end up permanently invisible

There is no re-flash path for boards in cars, so Silent is bounded four ways
(`src/ParkSleep.h`, all host-tested):

1. **Beacon:** every 30 minutes Silent advertises for 30 s at the medium rate
   (500-750 ms, 40-60 events). A scanning phone finds it within about a second
   of the window opening; somebody beside a silent car waits at most 30 minutes
   without touching it. Cost: medium is 0.31-0.94 mA on the 3.3 V rail, so 30 s
   in 1800 s averages **0.005-0.016 mA** - about 6 % of what Silent saves.
2. **Hard cap:** Silent ends for good (Light, 5-6 s) once the park reaches
   silentDays + 14 = **21 days**, until the next drive. It is measured on the
   persisted no-drive clock, so a reboot cannot extend it, and a corrupted clock
   (any value past 21 days) can only mean "never Silent". Fourteen days of
   Silent saves at most 0.03-0.09 Ah; past three weeks being findable is worth
   more.
3. **Advertiser fault latch:** any start that failed or timed out since the last
   drive refuses Silent until the next drive.
4. **Reboot into advertising:** a boot counts as a phone link and resets the
   calm clock, so every boot advertises for at least 15 minutes whatever NVS
   says. As the last resort the advertiser reboots the board after 8 failed
   starts in a row (about 95 s of retries with backoff), never more often than
   every 10 minutes of uptime, never in a key/crank/drive state.

### 2.3 Why these defaults

- **lightDays = 3.** A daily driver never reaches it (the clock resets at every
  start); a weekend car does on Wednesday. Light changes nothing anybody can
  see except a 5-6 s advertising interval and a dark LED, so a short threshold
  costs nothing.
- **silentDays = 7.** A week parked is a car in storage, at an airport, or
  forgotten. Waiting a week also means the board has had several 12-hour rests
  and the rest voltage is a settled OCV.
- **Light interval 5.0-6.0 s.** The spec ceiling is 10.24 s. Six seconds keeps
  a foreground scan to one or two events when somebody opens the app at the car.
- **Silent is not slower advertising, it is none** - Chris's follow-up. Section 4
  is why that is safe at all.

## 3. Current: what each tier saves, and what cannot be said

All radio figures use Ble.cpp's own advertising model. **Its two example lines
disagree**: "130 mA for ~1.5 ms per event" gives 0.1 mA at 2 s, but it also says
"100 ms -> 4.5 % duty -> about 7 mA" (which implies ~4.5 ms per event) and
"2000 ms -> about 1.1 mA" (which neither implies). So this gives a range from
1.5 ms (low) to 4.5 ms (high) per event, at the 3.3 V rail:

| | mean interval | radio, 3.3 V rail | saved vs today's Resting |
|---|---|---|---|
| today, Resting | 2.25 s | 0.087-0.26 mA | - |
| Light | 5.5 s | 0.035-0.106 mA | **0.05-0.15 mA** |
| Silent | off | 0 | **0.087-0.26 mA** |
| Silent with its beacon (30 s in 30 min at medium) | - | 0.005-0.016 mA | **0.08-0.25 mA** |
| watch (Light with something to report) | 0.625 s | 0.31-0.94 mA | costs 0.2-0.7 mA more |

**Status LED (Light and Silent).** On the V1 board the RGB LED's green channel
is driven from a GPIO through 270 ohm with a 3.0-3.2 V forward drop:
(3.3 - 3.0..3.2) / 270 = **0.4-1.1 mA** while solid green
(BatteryBuddy-Hardware docs/V2-CHANGES.md section 5). That is an estimate from
the V1 schematic; the V2.8 ballast was not checked here. It is probably the
biggest saving in this change, and it costs no measurement and no reachability.

**ADC duty opt-in (Light, Resting, only if `park adcduty on`).** 2.07 mA
converting vs 1.3 uA standby (HARDWARE_FINDINGS section 6) at 25 % duty: about
**1.5 mA** saved. **BENCH**: unproven; see section 6.

**Battery side.** These are rail currents. The 13 mA parked figure is measured
off the battery, and on V1 the 3.3 V rail sits behind a 5 V buck and a linear
LDO, so a milliamp saved at 3.3 V is very roughly 0.45 mA saved at 12 V
(5/12 at ~90 % buck efficiency). **BENCH**: V2.8's power path and efficiency
were not verified, so treat battery-side numbers as that factor times the table.

**Over a 30-day park** (rail side, upper bound of each range): Silent's radio
0.19 Ah; LED 0.8 Ah; ADC opt-in 1.1 Ah. Against today's 9.4 Ah, the default
tiers (radio + LED) are worth **roughly 2-10 %** of the parked drain. They are
not the ~50 % the old plan's table aimed at.

**Not quantifiable without hardware:** the ESP32's own draw (the planning doc's
"ESP32 + BLE ~5 mA, light sleep + modem sleep" row was never built; no
`esp_pm`/`esp_light_sleep` exists anywhere in the tree); whether the BT
controller draws less with advertising stopped (no modem sleep is configured, so
probably only the advertising events go away); the real LED current on V2.8;
any battery-side figure.

**Where the real saving is, and why it is not here:** the CPU. MCU light sleep
cannot coexist with continuous conversion (DRDY every 256 us would wake it ~3900
times a second), so it is gated behind the same ADC STANDBY problem as the
opt-in. **And Silent cannot use it at all**, because Silent's only wake path is
the classifier seeing conversions (section 4). A future deep tier with MCU
sleep would need a hardware wake: an RTC-capable GPIO on MAX40056 COP or
P3T1755 ALERT (both unconnected on V1; hardware repo SWEEP-FINDINGS).

## 4. Why "BLE off" is safe here, and only here

Ble.cpp's rule was "slowly, never off": there is no second radio, no button on a
GPIO, and no other wake path, so a board that stops advertising is unreachable
until power-cycled. Silent keeps that rule's reason and removes its premise:

- **The wake trigger is the ADC/CarState classifier, not new hardware.** It runs
  on every continuous conversion and already calls `applyAdvertisingRate()` on
  every state edge. Detection is by voltage and current only: KeyOn at >= 2 A or
  a 0.2 V dip, Cranking at a 0.5 V dip with >= 50 A, Charging at >= 13.2 V,
  ParkedActive at >= 0.5 A (opening a door with an interior light is enough).
- **"BLE off" is a property of the radio only.** In Silent the MCU never sleeps
  and the ADC is never duty-cycled - `park::duty()` returns continuous for Silent
  even with the opt-in on, and `car::dutyFor()` is untouched.
- **The wake is the same pass.** `pollPark()` runs every loop pass, before
  pollEstimators' no-reading return, feeds this pass's state, and on any tier
  change calls `BLE.applyAdvertisingRate()`, which restarts the advertiser before
  `loop()` returns (~25 ms).
- **A board that cannot see the car is never silent.** An ADC that stops, goes
  offline, or reads under 1 V (the all-zero failure) sets `measuring = false`
  and Silent ends on that pass.
- **The advertiser cannot believe it is on while it is off** (section 4.1).
- **Unbonded GATT, so nothing goes stale.** Ble.cpp has no `BLESecurity`, no
  bonding, no stored keys; the address is the chip's public BT MAC
  (`esp_read_mac(ESP_MAC_BT)`), and the name `BBUD-XXXX` and service UUID are
  unchanged. Restarting advertising is the same `start()` the board runs after
  every disconnect today, so the app reconnects exactly as it does now (scan on
  service UUID / name prefix, connect). No host test can show the radio does it;
  that is bench check B2.

### 4.1 The advertiser, rebuilt after an adversarial review

What the review found in the first version's stop/restart path:

- `BLEAdvertising::start()` returns `void` and swallows every error (it logs and
  returns). The controller reports the real outcome later as
  `ESP_GAP_BLE_ADV_START_COMPLETE_EVT`. So the first version, and every version
  before it, could believe it was advertising when the controller had refused.
- A start issued just before a phone connects can complete beside the live
  connection (Bluedroid allows more than one).
- A start whose completion is lost, or that times out, may still have started
  the radio. **The fuzzer found this one:** with a lost completion followed by
  Silent during the retry backoff, the gate sent no stop and the radio stayed
  up. The opposite of the feared failure, but the same class: belief and radio
  disagreeing.

Now `park::AdvGate` (pure) makes every decision once per loop pass, from what
the controller said: `onGap()` (chained with `BLEDevice::setCustomGapHandler`,
recording only, under a spinlock, on the BTC task) feeds it START_COMPLETE
status and STOP_COMPLETE. A start with no completion in 2 s is a failure; a
failure retries after 1, 2, 4 ... 32 s with a stop first; only a STOP_COMPLETE
proves the controller idle, so a change of interval or a pass that wants
nothing sends a stop until one arrives (re-sent every 10 s); a start completing
beside a connection is stopped; `Ble::poll()` runs it every pass, so nothing
waits for a state edge; 8 failures in a row reboots (above). Nothing it does
blocks: `stop()`/`start()` only queue HCI commands, so the task watchdog is not
involved. Tested in `test/parksleep_vectors.cpp` against a simulated controller
over 1,000 chaotic sequences (refused starts, lost start and stop completions,
connects and disconnects at random, 1-4 pass event delays): after 75 s of
healthy controller the radio always runs exactly the wanted interval, or
nothing when nothing is wanted, and never advertises beside a connection for
more than 8 passes. Three hand mutations of the gate (no idle proof, no
timeout, no connected-race stop) each fail the suite.

**What Silent costs the user:** while silent, a phone cannot find the board
until the car is used or something comes on - in practice, opening the door.
Somebody at home checking a car in a garage 20 m away (inside BLE range)
will see nothing. That is the trade Chris asked for; `park silent off` removes it.

## 5. Alerts versus silence (an interpretation - CHRIS TO CONFIRM)

The original brief said sleep tiers must never suppress an alert. The follow-up
asked for advertising fully off. **These conflict**: with `BB_WIFI=0` and no
other radio, advertising is the only way the app can learn anything; a silent
board can tell nobody that its battery is falling.

Reconciliation implemented: **the silent tier is reserved for "nothing to
report"**, and the SOC-decline tier is NOT the silent one. The moment any of
these is true, Silent ends on that pass and a Resting board in Light advertises
at the ParkedActive rate (500-750 ms) - easier to find than today's 2.0-2.5 s,
because that is exactly when the phone needs to find it:

- a fault (`Fault.any()`) or the latched Rin jump (`kRawRinJump`);
- an SOC drop of `declinePct` since the Light snapshot (latched until the next drive);
- a rest-voltage SOC under `lowSocPct`;
- a driving state (KeyOn, Cranking, Charging, RunningNotCharging): fast, Awake.

If Chris meant the opposite - silence the declining battery to save its charge -
the change is one line in `Tracker::update` (drop `declined_` from the Silent
gate), but then nothing can tell the owner before the car will not start.

Watch only applies once a park has reached Light. In Awake (the first 3 days)
the board behaves exactly as today, alarm or not.

### 5.1 The decline signal

- **Primary: the rest voltage as SOC.** `est::socFromOcv(g_car.restVolts(),
  chemistry, board temperature)`. After days at rest the terminal voltage is the
  OCV, and this path never touches the current channel, whose zero on an
  installed car can be +/-200 mA off and integrate to ~8 % a day (CLAUDE.md).
- **Secondary: the coulomb SOC**, only when anchored. It can only add a decline,
  never mask one; a false one keeps the board advertising (the safe direction).
  On a board with a bad current zero this may mean Silent never engages.
- **Snapshot**: the first finite value of each once Light is reached, kept in NVS
  (`bbpark/sv`, `bbpark/sc`, 0.1 % units).
- **declinePct = 5 points (CHRIS).** Resolution: the flooded table's slope is
  6.8-8.4 mV per % (kOcvTable, Flooded 11.89-12.65 V; AGM 10.5 mV/%), so 5 points
  is ~40 mV - well above the rest EMA's noise and above a 10 degC day/night
  swing's uncorrected error (board temperature is not battery temperature, so
  the 1.3 mV/degC correction can be off by ~13 mV, ~1.5 points). Self-discharge
  alone (lead-acid ~3-5 %/month at 25 degC, AGM less) takes a month to lose 5
  points; a 50 mA parasitic draw on 60 Ah (~2 %/day) takes ~2.5 days. So 5 points
  separates "sitting" from "being drained" within a few days of entering Light.
- **lowSocPct = 50 % (CHRIS).** 12.24 V flooded at 25 degC, the conventional
  "recharge now" point below which sulfation accelerates.

## 6. The ADC duty opt-in (default OFF - recommend it stays off)

`park adcduty on` applies `car::dutyForWhenProven()` (Resting 25 %, ParkedActive
50 %, 1 s period) **in Light only**. It is console-only: `rcon::kConsoleOnly`
refuses it over the app's remote console, like `zero force`. It exists so the
code is ready and tested, not so it ships on.

On 2026-09-25 a real board came back from STANDBY converting all-zero counts
with a passing CRC (CarState.h above `dutyFor()`, HARDWARE_FINDINGS section 6).
AdcSense's zero-frame watchdog is the net, not the fix. **Before anyone sets this
on a car, Chris must soak it on a bench board**: many real park/wake cycles, each
confirming `wake()` restored real readings - not zeros, not a watchdog re-init.
No host test can show that. Recommendation: keep it off in 0.47.0 regardless of
the tier decision.

## 6.1 OTA compatibility (checked in code, not on a board)

- **Into 0.47.0:** every image since 0.28 accepts an OTA image when
  `total <= next slot size && crc32 != 0` (`ota::beginAllowed`), with no version
  check on the board. The slots: 3 MiB (`partitions_wifi16.csv`, 0x300000) and
  1.5 MiB (`partitions_ota.csv`, 0x180000, the table every 4 MB-table board has
  had since v0.27). firmware.bin is 1,439,712 B: 45.8 % and 91.5 %, margins
  1,706,016 B and 133,152 B. The app offers it when `version_code` is higher and
  `size_bytes` fits the board's reported slot (`src/lib/firmwareUpdate.ts`);
  `scripts/release_check.py` refuses a version not newer than the live one on
  each channel; 0.47.0 > 0.46.0.
- **Out of 0.47.0:** Ota.cpp/OtaPolicy.h are unchanged, so a later image is
  accepted exactly as 0.46.0 would. A board in Silent is reached for an OTA the
  way it is for anything else: the car used, a door opened, or the beacon.
- **Rollback:** the new image confirms itself after 90 s, 1000 loop passes and
  > 270,000 conversions, none of which this change touches (no ADC duty by
  default). That also means a BLE fault would NOT roll back: the image would
  confirm with a broken radio. The advertiser's reboot and the 15-minute boot
  advertising are the net for that, not the OTA rollback.

## 7. Bench checks (none performed - no board was available)

- B1. `park` on the console prints sane values; `park light 1` / `park silent 1`
  plus `park reset` and a day's wait reach Light then Silent (or temporarily
  build with smaller day units).
- B2. In Silent, a phone scanning for BBUD-* sees nothing; open a door or turn
  the key: the board appears within a second or two, and the app connects and
  syncs normally (no pairing prompt, same device ID).
- B3. A board whose phone disconnects mid-drive is back at 2.0-2.5 s once parked
  (section 1.1) - a scanner app shows the interval.
- B4. Parked current, battery side, in Awake / Light / Silent: the only way to
  turn section 3's ranges into numbers.
- B5. Pull the ADC's CS or DRDY in Silent (or `sampler stop`): advertising
  must restart on the same pass.
- B5a. In Silent, a scanner sees a 30 s burst every 30 minutes.
- B5b. Reboot a silent board (power cycle): it advertises at once.
- B5c. On the console, `ble`/logs show no "advertising start FAILED" across a
  day of park/drive cycles - the GAP-event path is the one part of the gate the
  host cannot exercise (it assumes Bluedroid delivers ADV_START_COMPLETE and
  ADV_STOP_COMPLETE through BLEDevice's handler, which the core's source shows).
- B6. (Only if the opt-in is ever wanted) the soak in section 6.

## 8. Configuration and the app

No wire change. Settings are console commands, reachable from the app's
Developer screen through the existing remote console (opcode 0x19):

```
park                      status: tier, days parked, why not silent
park on | off             park sleep at all (off = 0.46.0's behaviour, plus 1.1's fix)
park light <days>         1..120, default 3
park silent <days>|on|off >= light, default 7
park decline <points>     2..50, default 5
park low <pct>            0..90, default 50
park reset                restart the no-drive clock
park adcduty on|off       USB console only
```

Config is not on any characteristic: Config (40 B) has no spare bytes (36-37
carry itc, 38-39 the CRC), and the app writes only bytes 1-11. A dedicated UI
would need a wire field and app work; the remote console covers it until Chris
decides the tiers are worth a settings screen. **App follow-ups (optional):** a
line on the device screen saying a long-parked board may be silent until a door
is opened; RawState has spare bit space if the app should ever show the tier.
