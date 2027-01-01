# Starter, engine and charging diagnostics: app integration guide (firmware 0.50.0)

For whoever adds these to the app (`chrismalson1108/BatteryBuddy`), and for an AI coding
assistant working in that repository. App files and line numbers refer to app `main` at
0bb5f87. How the firmware does it is in `docs/DIAGNOSTICS.md`; the app does not need it.

**Status: tested on a computer, never run on a monitor or a phone.** The three TypeScript
files in the appendices were type-checked against the app's `contract.ts` and `codec.ts`,
and 144 checks ran against the firmware's own test bytes and its four real stored starts.

⚠️ **Every limit is provisional.** They were set from four healthy starts on two cars and
no faulty one. Word every finding as something to look at, not as a diagnosis.

## 0. Using this guide with an AI assistant

Give the assistant this file and say:

> Read `docs/APP_DIAGNOSTICS_INTEGRATION.md` from the firmware repository. Add support for
> the monitor's diagnostics frame to this app. Do the work in the order of section 9, add
> the tests in section 10 first, and do not change any wording in section 5 without
> asking. Stop and ask before touching the database schema or a Supabase migration.

What the assistant should keep in mind:

- **The appendices are finished code.** Copy them in as they are, to the paths given. They
  import only `../device/contract` and `../device/codec`, which exist today.
- **The byte layout is fixed by the firmware.** If a decoded value looks wrong, the
  decoder is wrong, not the layout. Section 3.3 has bytes to test against.
- **Nothing here needs the firmware source.** Everything the app needs is in this file.
- **An older monitor does not have the characteristic.** Every read must cope with that
  (section 2), and every screen must still work without it.
- **Three kinds already exist** (`alternator_low`, `alternator_high`, `alternator_fault`),
  with rules learnt from real drives. Do not loosen or duplicate them (section 5.3).

## 1. What is new

The monitor now reads three more things off what it already measures:

| | from | where the app gets it |
|---|---|---|
| **The starter circuit and commutator** | each start's waveform | the new frame, and the app's own copy of the waveform |
| **Cranking speed and compression balance** | each start's waveform | the same two places |
| **The charging system** over a whole drive: voltage, ripple, charge acceptance, sag | every conversion while the engine runs | the new frame only |

One new read-only characteristic carries it. No existing frame, command or size changes.

What the app has to do:

| # | task | section |
|---|---|---|
| 1 | Read and decode the frame when the monitor publishes it | 2, 3 |
| 2 | Run the same start analysis on the waveforms the app already holds, so past starts and the graph get it too | 4 |
| 3 | Raise five new alert kinds, and feed three existing ones from finished drives | 5 |
| 4 | Mark the engine-start graph and shade the voltage chart | 6 |
| 5 | Add a start report and a charging report to the screens and the export | 7 |
| 6 | Store each start's and each drive's result | 8 |

## 2. Does this monitor have it?

It does if it publishes the characteristic `b0a70010-9e1f-4b3a-8c2d-1f4e5a6b7c8d`. Check
that the way `wifiPublished()` does (`bleTransport.ts:798`), and return `null` from the
read when it is absent, as `readWifiLink()` does (`bleTransport.ts:783`).

Do not go by the version number. Add to `GATT` in `src/device/contract.ts`:

```ts
  /** READ - Diagnostics: the newest start, the last drive, the drive in progress (firmware 0.50.0+). */
  DIAG: B('0010'),
```

(`B('000f')` is the sleep state from firmware 0.48.0, `docs/APP_SLEEP_INTEGRATION.md`.)

## 3. The frame

110 bytes, read-only, little-endian, sealed with the app's existing `crc16` over bytes
0-107. The monitor refreshes it about once a second. There is no notification.

**When to read it:**

- once after connecting;
- after each start has been synced (a new `crank_events` row);
- about every 10 s while a vehicle screen is open and the engine is running;
- once more about 2.5 minutes after the engine stops. A drive closes 120 s after the
  monitor last saw the engine running, and only then moves to "last drive".

### 3.1 The whole frame

| bytes | field | notes |
|---|---|---|
| 0 | version | 1. Refuse any other value. |
| 1 | flags | bit 0: the start block is valid. Bit 1: its bars are there. Bit 2: the last finished drive is valid. Bit 3: a drive is in progress. "Last finished" is the last one the monitor could judge, while it has one: a charger's session that ends afterwards does not replace it (section 5.2). |
| 2-5 | crank seq | u32. The start that bytes 6-27 describe: `crank_events.seq`. |
| 6 | start flags | table below |
| 7 | turns of the key | inside the one recording |
| 8 | restrikes | the starter circuit opened and closed again within 0.3 s |
| 9 | dropouts | sharp notches in the cranking current. Meaningless when flag bit 4 of byte 6 is set. |
| 10 | strokes | compression strokes found |
| 11-12 | time between strokes | u16, 0.1 ms. 0: fewer than two strokes. |
| 13 | weakest stroke | % of the median. 0: not judged (too few strokes). |
| 14 | weak stride | strokes from one weak stroke to the next. 0: no repeat. |
| 15 | bars | how many of the next 12 bytes are used |
| 16-27 | each stroke's swing | % of the median. 255: that or more. |
| 28-67 | the last finished drive | a drive block, section 3.2. All zero when flag bit 2 is clear. |
| 68-107 | the drive in progress | a drive block. All zero when flag bit 3 is clear. |
| 108-109 | checksum of bytes 0-107 | u16 |

| byte 6 bit | name | meaning |
|---|---|---|
| 0 (`0x01`) | RESTRIKE | the starter circuit opened and closed again: a fault to show |
| 1 (`0x02`) | DROPOUTS | three or more dropouts: a fault to show |
| 2 (`0x04`) | UNEVEN | the weakest judged stroke is at 75 % or under: a fault to show |
| 3 (`0x08`) | FEW_STROKES | under 8 strokes: compression was **not judged**. Not a fault. |
| 4 (`0x10`) | NOT_RESOLVED | the recording is too long to show dropouts: they were **not looked for**. Not a fault. |

**After a monitor restart the bars are gone** (flag bit 1 clear, byte 15 zero) but bytes
6-14 are still there, read back from the crank record on flash. Compute the bars from the
waveform instead (section 4).

### 3.2 A drive block (40 bytes, offsets from its start)

| bytes | field | notes |
|---|---|---|
| 0-3 | crank seq that began the drive | u32. 0: the monitor did not see the start. **Such a block is never judged: byte 21 is 0** (section 5.2). |
| 4-5 | seconds charging | u16, at 13.2 V or more |
| 6-7 | seconds running without charging | u16 |
| 8-9 | time from the start's record to 13.4 V | u16, 0.1 s. `0xFFFF`: never, or the start was not seen. |
| 10-11 | mean voltage while charging | u16, mV. 0: none. |
| 12-13 | highest voltage | u16, mV. 0: none. |
| 14-15 | seconds charging under 13.4 V | u16 |
| 16-17 | seconds at 14.8 V or more | u16 |
| 18-19 | seconds at 15.0 V or more | u16. This is `OVERCHARGE_VOLTAGE` in `chemistry.ts`. |
| 20 | mean monitor temperature while charging | i8, degC. -128: none. The monitor's, not the battery's. |
| 21 | drive flags | table below |
| 22-23 | ripple while charging | u16, mV: the median peak-to-peak inside 16 ms. `0xFFFF`: under 30 s of charging. |
| 24-25 | ripple current while charging | u16, 0.1 A. `0xFFFF`: the same. |
| 26-27 | ripple while running without charging | u16, mV. `0xFFFF`: under 5 s of it. |
| 28-29 | amps into the battery 10 s after charging began | i16, 0.1 A. `0x7FFF`: the drive did not get that far, or it is PARTIAL (below). |
| 30-31 | ...60 s after | the same |
| 32-33 | ...300 s after | the same |
| 34-35 | amp-hours in the first 300 s of charging | i16, 0.01 Ah. 0 and meaningless on a PARTIAL drive. |
| 36-37 | seconds sagging | u16: under 13.0 V with more than 10 A out of the battery, in stretches of 10 s or more |
| 38-39 | lowest voltage in a sag | u16, mV. 0: no sag. |

| byte 21 bit | name | meaning |
|---|---|---|
| 0 (`0x01`) | VOLT_LOW | 10 minutes of charging, and the mean under the low line |
| 1 (`0x02`) | VOLT_HIGH | one minute at a stretch at or over the high line |
| 2 (`0x04`) | RIPPLE | median ripple 250 mV or more |
| 3 (`0x08`) | SAG | a sag of 10 s or more with the alternator still turning |
| 4 (`0x10`) | NOT_CHARGING | 5 minutes running without charging, and under 30 s of charging |
| 5 (`0x20`) | PARTIAL | **not a finding.** The monitor restarted during this drive, and the block holds only what came after the restart. |

**A PARTIAL drive** keeps its start (bytes 0-3) and is judged, but two things in it are
not given, because they would be wrong. Its charge acceptance (bytes 28-35) reads as not
measured: "10 s after charging began" would count from the restart, and print about 4 A
for a battery that took 40 A twenty minutes earlier. And NOT_CHARGING is never set with
it: "under 30 s of charging" cannot see the charging before the restart. VOLT_LOW,
VOLT_HIGH, RIPPLE and SAG describe the stretch they were measured over and stand. Say so
where you show one (`drivePartial()` and `chargingReport()` in appendix C do).

The low line is 13.4 V less 18 mV per degC above 25, never under 13.0 V. The high line is
14.8 V plus 18 mV per degC below 25, never over 15.3 V. `lowLineV()` and `highLineV()` in
appendix C compute them.

Out-of-range figures saturate (65534 for a u16) and never read as the "none" value.

### 3.3 Test bytes

These are pinned in the firmware's `test/chargediag_vectors.cpp`. Use the same ones in
`contractVectors.test.ts`.

```
010f02010000040100020cb00434040c836434656364336466633561
02010000b0042d000e001637e6370c00000000001f0078009900ffff6901dc002b006f0000000000
030100004b000000fffffe33d0343c0000000000fc0c36012c01ffffe7ff0a00ff7ffeff1600a631
c0c7
```

(Four lines for reading: the start, the last drive, the drive in progress, the checksum.
It is one 110-byte frame.) It decodes to:

```json
{
  "start": { "seq": 258, "flags": 4, "attempts": 1, "restrikes": 0, "dropouts": 2, "dropoutsLookedFor": true,
             "strokes": 12, "strokeMs": 120, "weakestPct": 52, "weakStride": 4,
             "bars": [131, 100, 52, 101, 99, 100, 51, 100, 102, 99, 53, 97] },
  "lastDrive": { "seq": 258, "chargingS": 1200, "notChargingS": 45, "toGoodS": 1.4, "meanV": 14.102, "maxV": 14.31,
                 "underS": 12, "highS": 0, "overS": 0, "boardTempC": 31, "flags": 0, "rippleMv": 120, "rippleA": 15.3,
                 "rippleNotChargingMv": null, "amps10": 36.1, "amps60": 22, "amps300": 4.3, "ah300": 1.11,
                 "sagS": 0, "sagMinV": null },
  "drive": { "seq": 259, "chargingS": 75, "notChargingS": 0, "toGoodS": null, "meanV": 13.31, "maxV": 13.52,
             "underS": 60, "highS": 0, "overS": 0, "boardTempC": -4, "flags": 12, "rippleMv": 310, "rippleA": 30,
             "rippleNotChargingMv": null, "amps10": -2.5, "amps60": 1, "amps300": null, "ah300": -0.02,
             "sagS": 22, "sagMinV": 12.71 }
}
```

Flipping any one bit of the frame must make `decodeDiag` throw.

A second frame, pinned in the same firmware test as `kPartialFrame`: no start, no drive
in progress, and a last finished drive that is PARTIAL (start 31, twenty minutes at
13.3 V after a restart).

```
01040000000000000000000000000000000000000000000000000000
1f000000b0040000fffff43362344c0400000000142178009600ffffff7fff7fff7f000000000000
00000000000000000000000000000000000000000000000000000000000000000000000000000000
5f5d
```

```json
{
  "start": null,
  "lastDrive": { "seq": 31, "chargingS": 1200, "notChargingS": 0, "toGoodS": null, "meanV": 13.3, "maxV": 13.41,
                 "underS": 1100, "highS": 0, "overS": 0, "boardTempC": 20, "flags": 33, "rippleMv": 120, "rippleA": 15,
                 "rippleNotChargingMv": null, "amps10": null, "amps60": null, "amps300": null, "ah300": 0,
                 "sagS": 0, "sagMinV": null },
  "drive": null
}
```

Flags 33 is VOLT_LOW (1) with PARTIAL (32).

## 4. Starts: two sources, one arithmetic

A start's result reaches the app two ways, and they agree:

- **The frame** has the newest start only, without the places of things in time.
- **`analyseStart()`** (appendix B) runs the same arithmetic on a waveform the app already
  holds. It works for every start in `waveforms`, including ones recorded before 0.50.0,
  and it returns the marks for the graph.

Use the frame for the alert on the newest start when its waveform has not been downloaded.
Use `analyseStart()` for the graph, the report and history.

**Pass the waveform with its real time axis.** `decodeWaveform(bytes, durationMs,
bucketMs, prePoints)` must be given the record's `bucketMs` and `prePoints`, as
`crank/[id].tsx` does today. `analyseStart()` reads the point spacing from `tMs`.

On the firmware's four real starts both give:

| start | turns of the key | restrikes | dropouts | strokes | ms between strokes |
|---|---|---|---|---|---|
| 733a #1 | 1 | 0 | 0 | 2 | 103.7 |
| 733a #75 | 1 | 0 | 0 | 3 | 122.0 |
| 7402 #9 | 1 | 0 | 0 | 4 | 148.5 |
| 7402 #4 (1.024 ms a point) | 2 | 0 | not looked for | 5 | 136.7 |

**Cranking speed:** the monitor reports strokes a minute, because it does not know how
many cylinders the engine has. Engine rpm is strokes a minute times 2 divided by the
cylinders. `crankingSpeed(strokeMs, cylinders)` does that. If the app does not hold the
cylinder count, show strokes a minute, or ask for the count once per vehicle.

**Compression balance needs a long crank.** A normal start has 2 to 4 strokes and is not
judged (FEW_STROKES). Eight are needed. Offer it as a deliberate test: "Hold the
accelerator to the floor and crank for five seconds. Most fuel-injected engines do not
start like that. Check your handbook first." Then show the bars as a bar chart, one bar a
stroke, with a line at 75 %.

## 5. Alerts

### 5.1 New kinds

Add each to the `AlertKind` union in `src/domain/alerts.ts`, to `EVALUATED` in
`src/domain/alertKinds.ts` (a compile error until you do) and to `src/ui/alertDisplay.ts`.

| kind | severity | raised when | title, after the vehicle's name |
|---|---|---|---|
| `starter_restrike` | warn | start flag RESTRIKE | the starter cut out and came back |
| `starter_dropout` | warn | start flag DROPOUTS | the starter's current dropped out |
| `compression_uneven` | warn | start flag UNEVEN | one compression stroke was weak |
| `alternator_ripple` | warn | drive flag RIPPLE | the alternator's output is rough |
| `alternator_sag` | warn | drive flag SAG | the alternator did not keep up |

`startFindings(vehicleName, start)` and `driveFindings(vehicleName, drive)` return them
with their full text, in the shape of `Candidate`. Their `kind` is a `string`: cast it once
the kinds are in the union.

Suggested advice lines for `alertDisplay.ts`, in the style of the existing ones:

| kind | advice |
|---|---|
| `starter_restrike` | Check the battery connections, then have the starter solenoid looked at. |
| `starter_dropout` | Have the starter motor checked if it happens again. |
| `compression_uneven` | Have a compression test done. |
| `alternator_ripple` | Have the alternator checked soon. |
| `alternator_sag` | Have the drive belt and the alternator checked. |

### 5.2 When to raise and when to clear

These are suggestions. Nothing has measured them.

- **A start's finding** belongs to that start. Raise it when the newest start has it.
  Clear `starter_restrike` and `compression_uneven` when a later start that could show
  them is clean. For `starter_dropout`, wait for two flagged starts in the last five
  before raising: one start is not proof.
- **A drive's finding** belongs to the last finished drive. Raise it from `lastDrive`,
  never from the drive in progress, whose figures are still moving. Clear it when a later
  finished drive with at least 10 minutes of charging is clean.
- **Charging with no start seen is not a drive to judge** (`seq` null, `driveJudged()`
  false). A battery charger on a parked car holds the battery at 13.2 V or more, and the
  monitor cannot tell it from an alternator: a maintainer floating at 13.3 V for an hour
  would otherwise be "charging voltage low" on a car that was never started. The firmware
  sets no flag on such a block, `driveFindings()` returns nothing for one whatever its
  flags say, and `chargingReport()` opens with a line that says what it is. Do not raise
  from it, and do not let it clear an open alert: it says nothing about the alternator
  either way. A start the monitor missed (asleep, or a reset) is not judged for the same
  reason; the next start is.
- **The monitor keeps a judged drive until the next judged one.** A phone has usually gone
  by the time a drive closes, and reads it at its next visit. So a session with no start
  that ends in between (a maintainer overnight, a solar panel, a start the monitor slept
  through) does not replace the last drive it could judge. You see such a session as the
  drive in progress while it runs, and as the last drive only when the monitor has no
  judged one.
- **A PARTIAL drive (flags bit 5) is judged, with two exceptions.** The monitor restarted
  in it, so the block covers only the part after the restart. Raise its VOLT_LOW,
  VOLT_HIGH, RIPPLE and SAG as for any drive. Never raise "not charging" from one, and
  never show its charge acceptance. It may clear an open alert only for what it could
  have shown: with 10 minutes of charging after the restart it can clear "charging voltage
  low"; it says nothing about "not charging".
- **`resolveMissingAlerts` closes any evaluated kind the pass did not raise.** So keep the
  last flagged start and the last finished drive in the alert context and raise from them
  on every pass, until a clean one replaces them. Raising only on the pass that first
  read the frame would open the alert and close it one pass later.

### 5.3 The three kinds that already exist

`alerts.ts` already raises `alternator_low`, `alternator_high` and `alternator_fault` from
live telemetry, with rules learnt from real drives (R4 and E45 there). The monitor now
judges the same things over a whole drive it recorded with no phone connected.

- **Feed them, do not duplicate them.** `driveFindings()` returns these three kinds for
  VOLT_LOW, VOLT_HIGH and NOT_CHARGING. One open alert per kind per vehicle, whichever
  source raised it.
- **The lines differ on purpose, and the frame lets the app keep its own.** The monitor's
  low line starts at 13.4 V, the app's `ALTERNATOR_OK.min` is 13.6 V. The monitor's high
  line is 14.8 V, the app's `OVERCHARGE_VOLTAGE` is 15.0 V. Both lower the low line by
  18 mV per degC above 25. To apply the app's lines to a recorded drive, use
  `lowLineV(drive.boardTempC, ALTERNATOR_OK.min)` against `drive.meanV`, and
  `drive.overS >= 60` for overcharge.
- **`alternator_fault` from a drive is a warning, not critical.** The monitor cannot tell
  a dead alternator from an engine stopped with the key on, which is why `alerts.ts` asks
  the phone's GPS (`movingDuringFault`). A recorded drive has no GPS. Its text says so.
- **`drive.rippleNotChargingMv` is new evidence for that case.** About 10 mV means nothing
  was turning (key on, engine off). Tens of millivolts means the engine was running. It is
  not judged yet: no faulty car has been recorded. Show it beside the alert.

### 5.4 Parked draw, from firmware 0.49.0

`parasitic_drain` is retired (`alertKinds.ts`, `RETIRED_ALERT_KINDS`), and its note says a
later parked-draw alert must use a new id. Firmware 0.49.0 gives that alert something to
stand on: the Config bit REST_LOAD (byte 30, bit 4) is set when the car drew more at its
last long rest than the automatic zero allows. Use a new kind, for example
`parked_draw_rise`. The details are in `docs/AUTO_ZERO.md`, section 5.

## 6. Plot markings

### 6.1 The engine-start graph

`analyseStart(points).marks` is a list of `{ tMs, kind, label }` on the waveform's own
time axis, in time order:

| kind | what it marks | suggested drawing |
|---|---|---|
| `inrush` | the starter kicking in, with its peak current in the label | a dot on the current panel |
| `stroke` | each compression stroke's peak, numbered | a small tick above the current trace |
| `release` | the starter letting go | a thin vertical line |
| `attempt` | the key turned again | a vertical line with its label |
| `restrike` | the starter circuit closing again by itself | a vertical line in the warning colour |
| `dropout` | a dropout | a dot in the warning colour on the current trace |

`CrankStackedChart` (`src/ui/CrankStackedChart.tsx`) takes `sameInstant` and `judged`
today. Add one optional prop, `marks?: readonly StartMark[]`, and draw them on the current
panel with the chart's own `x(ms)`. A healthy start has an inrush, two to four strokes and
a release: draw those quietly. Keep the existing "same instant" line as it is.

The existing `INRUSH_TEXT` label and the new `inrush` mark describe the same thing. Keep
one.

### 6.2 The voltage chart of a drive

`chargingSpans(rows)` takes a drive's logged rows (`epoch_s`, `volts`, `amps`, `temp_c`,
10 s apart while the engine runs) and returns the stretches to shade:

| kind | when | label |
|---|---|---|
| `low` | charging (13.2 V or more) but under the low line for that row's temperature | Charging voltage low |
| `high` | at or over the high line | Charging voltage high |
| `sag` | under 13.0 V with more than 10 A out of the battery | Battery carrying the load |

Draw them as ribbons, the way `__tests__/trendChartRibbons.test.tsx` already tests ribbons
on the trend charts. This needs no new firmware: it works on every drive already in
`samples`.

⚠️ Give it only the rows of a drive the app knows began with a start. A battery charger on
a parked car is "charging but under the low line" too, and this function cannot tell.

Ripple cannot be drawn from logged rows. It comes only from the frame, one figure a drive.
Show it as a number on the drive, with 84-161 mV as the usual range.

## 7. Reports

`startReport(start, cylinders)` and `chargingReport(drive)` return plain lines, written to
be shown as they are. For the frame in section 3.3 they give:

```
One turn of the key.
Starter circuit: closed once and stayed closed.
Starter current dropouts: 2 (too few to call a fault).
Cranking speed: 500 compression strokes a minute (about 250 rpm), from 12 strokes.
Compression balance: the weakest stroke took 52 % of the usual effort, repeating every 4 strokes.
```

```
Charging for 20 min, and 45 s running without charging.
Charging voltage: 14.10 V on average, 14.31 V at most, monitor at 31 °C. Expected at least 13.29 V.
Time under 13.4 V: 12 s. Time at 14.8 V or more: 0 s.
The alternator reached 13.4 V 1.4 s after the start was recorded.
Ripple: 120 mV and 15.3 A, typical within a sixtieth of a second (limit 250 mV).
Charge acceptance: 36.1 A after 10 s, 22.0 A after 1 min, 4.3 A after 5 min; 1.11 Ah back in the first 5 min.
Voltage sag under load: none.
```

Where to show them:

- **The start report:** on the engine-start screen (`src/app/crank/[id].tsx`), under the
  graph. Use `analyseStart()` on that start's waveform, so it works for every start.
- **The charging report:** on the drive screen, for the drive whose start seq matches. Use
  the stored frame for that drive (section 8).
- **The export** (`src/domain/exportBuilder.ts`): one "Starting system" block per start and
  one "Charging system" block per drive, made of the same lines.

**Charge acceptance has no verdict.** A full battery accepts little current, and so does a
worn one. Show the three figures with the state of charge at the start of the drive beside
them, and compare drives that began at a similar state of charge.

## 8. Storing it

The frame holds only the newest start and two drives, so store what is read. Suggested
tables, local and in Supabase, following `crank_events`:

```sql
-- one row per start the monitor analysed, or the app analysed from a waveform
create table start_diagnostics (
  device_id      text    not null,
  seq            integer not null,          -- crank_events.seq
  source         text    not null,          -- 'monitor' (the frame) or 'app' (analyseStart)
  flags          integer not null,
  attempts       integer not null,
  restrikes      integer not null,
  dropouts       integer,                   -- null: not looked for
  strokes        integer not null,
  stroke_ms      real,                      -- null: fewer than two strokes
  weakest_pct    integer,                   -- null: not judged
  weak_stride    integer,
  bars           text,                      -- JSON array, or null
  primary key (device_id, seq, source)
);

-- one row per finished drive
create table drive_diagnostics (
  device_id      text    not null,
  start_seq      integer,                   -- null: the monitor did not see the start
  read_at        integer not null,          -- epoch seconds when the phone read it
  charging_s     integer not null,
  not_charging_s integer not null,
  to_good_s      real,
  mean_v         real,
  max_v          real,
  under_s        integer not null,
  high_s         integer not null,
  over_s         integer not null,
  board_temp_c   integer,
  flags          integer not null,
  ripple_mv      integer,
  ripple_a       real,
  ripple_not_charging_mv integer,
  amps_10        real,
  amps_60        real,
  amps_300       real,
  ah_300         real not null,
  sag_s          integer not null,
  sag_min_v      real
);
```

A finished drive has no identity but its start seq and its figures. To avoid storing one
drive twice, skip a `lastDrive` whose `start_seq` and `charging_s` equal the newest stored
row for that device.

A Supabase migration needs Chris's go-ahead, as every live migration does.

## 9. Files to change, in order

| step | file | change |
|---|---|---|
| 1 | `src/device/diag.ts` | new: appendix A |
| 2 | `src/domain/startDiagnostics.ts` | new: appendix B |
| 3 | `src/domain/chargingDiagnostics.ts` | new: appendix C |
| 4 | `src/device/contract.ts` | `GATT.DIAG` (section 2) |
| 5 | `src/device/transport.ts` | `readDiag(): Promise<DiagFrame \| null>`, beside `readWifiLink` (line 140) |
| 6 | `src/device/bleTransport.ts` | implement it: `null` when the characteristic is absent, else `decodeDiag(await this.readChar(GATT.DIAG))` |
| 7 | `src/device/simTransport.ts`, `simEngine.ts` | return a frame from the simulator, so the screens can be built without a monitor |
| 8 | `src/db/schema.ts`, `src/db/index.ts` | the two tables in section 8 |
| 9 | `src/state/store.ts` | read the frame on the schedule in section 3, store it, keep the last flagged start and last finished drive for the alert pass |
| 10 | `src/domain/alerts.ts`, `alertKinds.ts`, `src/ui/alertDisplay.ts` | the five kinds, and the feed into the three existing ones (section 5) |
| 11 | `src/ui/CrankStackedChart.tsx`, `src/app/crank/[id].tsx` | the `marks` prop and the start report (sections 6.1, 7) |
| 12 | the drive screen, `src/ui/driveVerdict.ts` | the charging report and the spans (sections 6.2, 7) |
| 13 | `src/domain/exportBuilder.ts` | the two report blocks |
| 14 | `supabase/migrations/` | the two tables, when approved |

Steps 1 to 4 are already done on the app repository's branch `feat/monitor-0.50`, with the
tests in section 10 for them. They change nothing a user sees.

## 10. Tests to add

- `contractVectors.test.ts`: the frame in section 3.3 decodes to the JSON beside it; every
  single flipped bit is refused; 109 bytes are refused; version 2 is refused.
- `startDiagnostics.test.ts`: the table in section 4, from the four real waveforms. They
  are in the firmware repository at `test/fixtures/crank_*.csv` (columns `t_us, mv, da`;
  build points as `{ tMs: (i - pre) * bucketMs, volts: mv / 1000, amps: da / 10 }`, with
  `pre` the count of rows whose `t_us` is negative, and `bucketMs` 0.256 except 1.024 for
  7402 #4). Start #75's marks are `inrush` at -4 ms, `stroke` at 275, 406 and 519 ms and
  `release` at 578 ms (whole milliseconds, rounded towards zero).
- The same file: open the circuit for 40 ms in #75 (set amps to -25 A from 200 to 240 ms,
  then add a decaying 300 A) and expect one restrike, marked at about 240 ms.
- `chargingDiagnostics.test.ts`: `lowLineV(45)` is 13.04, `highLineV(0)` is 15.25; a
  healthy drive raises nothing; the flagged drive in section 3.3 raises `alternator_ripple`
  and `alternator_sag`; NOT_CHARGING raises `alternator_fault` as a warning.
- `chargingSpans`: rows at 13.25 V and 20 degC are `low`, the same at 47 degC are not.
- `alertKinds`: adding a kind to the union without `EVALUATED` already fails to compile.
- A screen test: a start with a restrike shows the mark and the alert text.

## 11. Not proven yet

- Nothing here has run on a monitor or a phone.
- No faulty starter, alternator, belt or cylinder has been recorded. Every limit is
  provisional, and the raise and clear rules in section 5.2 are suggestions.
- Ripple reads low at high engine speed, because the monitor's converter filters it. A
  failed diode's ripple is slower and reads well. This is from the datasheet, not measured.
- A car whose computer lowers the alternator on purpose will show time under 13.4 V with
  nothing wrong.
- The Bluetooth link has no authentication. This frame is read-only, so it adds nothing a
  nearby phone can change.

## Appendix A: `src/device/diag.ts`

```ts
/**
 * The monitor's diagnostics frame (firmware 0.50.0+): GATT.DIAG, b0a70010, READ,
 * 110 bytes. What the newest start's waveform says about the starter and the
 * engine, and what the last drive and the one in progress say about the charging
 * system. Byte layout: the firmware repo's docs/APP_DIAGNOSTICS_INTEGRATION.md,
 * section 3. Pure.
 */
import { ContractError, crc16 } from './codec';

export const DIAG_UUID = 'b0a70010-9e1f-4b3a-8c2d-1f4e5a6b7c8d';
export const DIAG_BYTES = 110;
export const DIAG_VERSION = 1;
const DRIVE_BYTES = 40;

/** Byte 6: what the start's waveform showed. FEW_STROKES and NOT_RESOLVED are "not looked at", not faults. */
export const StartFlag = { RESTRIKE: 1, DROPOUTS: 2, UNEVEN: 4, FEW_STROKES: 8, NOT_RESOLVED: 16 } as const;
/**
 * Byte 21 of a drive block. PARTIAL is not a finding: the monitor restarted during
 * the drive, and the block holds only what came after. Its amps10/60/300 are then
 * null and ah300 is 0 (not measured), and NOT_CHARGING is never set with it.
 */
export const DriveFlag = { VOLT_LOW: 1, VOLT_HIGH: 2, RIPPLE: 4, SAG: 8, NOT_CHARGING: 16, PARTIAL: 32 } as const;

export interface StartDiag {
  /** The crank this describes (crank_events.seq). */
  seq: number;
  flags: number;
  /** Turns of the key inside the one record. */
  attempts: number;
  /** Times the starter circuit opened and closed again within 0.3 s. */
  restrikes: number;
  /** Sharp notches in the cranking current. Meaningless when dropoutsLookedFor is false. */
  dropouts: number;
  dropoutsLookedFor: boolean;
  /** Compression strokes found. */
  strokes: number;
  /** Median time between strokes, ms. null: fewer than two strokes. */
  strokeMs: number | null;
  /** The weakest stroke's swing, % of the median. null: too few strokes to judge. */
  weakestPct: number | null;
  /** Strokes from one weak stroke to the next. null: no repeat found. */
  weakStride: number | null;
  /** Each stroke's swing, % of the median, 255 = that or more. null: not in this frame (the app can compute them from the waveform). */
  bars: number[] | null;
}

export interface DriveDiag {
  /** The crank that began the drive. null: the monitor did not see the start. */
  seq: number | null;
  /** Seconds at 13.2 V or more. */
  chargingS: number;
  /** Seconds the monitor classed as engine running, not charging. */
  notChargingS: number;
  /** Seconds from the start's record to the first 13.4 V. null: never, or the start was not seen. */
  toGoodS: number | null;
  meanV: number | null;
  maxV: number | null;
  /** Seconds charging under 13.4 V. */
  underS: number;
  /** Seconds at 14.8 V or more, and at 15.0 V or more. */
  highS: number;
  overS: number;
  /** The monitor's own temperature, mean while charging. Not the battery's. */
  boardTempC: number | null;
  flags: number;
  /** Median peak-to-peak inside 16 ms while charging. null: under 30 s of charging. */
  rippleMv: number | null;
  rippleA: number | null;
  /** The same while running without charging: near 10 mV means nothing was turning. */
  rippleNotChargingMv: number | null;
  /** Amps into the battery 10, 60 and 300 s after charging began. null: the drive did not get that far, or it is PARTIAL. */
  amps10: number | null;
  amps60: number | null;
  amps300: number | null;
  /** Net amp-hours in the first 300 s of charging. 0 and meaningless on a PARTIAL drive. */
  ah300: number;
  /** Seconds under 13.0 V with more than 10 A out of the battery, in stretches of 10 s or more. */
  sagS: number;
  sagMinV: number | null;
}

export interface DiagFrame {
  /** The newest start. null: none analysed (no start since a 0.50.0 monitor was installed). */
  start: StartDiag | null;
  /** The last drive that finished. Lost by a power cut, kept through a reset. */
  lastDrive: DriveDiag | null;
  /** The drive in progress. */
  drive: DriveDiag | null;
}

function decodeDrive(dv: DataView, o: number): DriveDiag {
  const u16 = (at: number) => dv.getUint16(o + at, true);
  const i16 = (at: number) => dv.getInt16(o + at, true);
  const orNull = (v: number, none: number, scale: number) => (v === none ? null : v / scale);
  const seq = dv.getUint32(o, true);
  const t = dv.getInt8(o + 20);
  return {
    seq: seq === 0 ? null : seq,
    chargingS: u16(4),
    notChargingS: u16(6),
    toGoodS: orNull(u16(8), 0xffff, 10),
    meanV: orNull(u16(10), 0, 1000),
    maxV: orNull(u16(12), 0, 1000),
    underS: u16(14),
    highS: u16(16),
    overS: u16(18),
    boardTempC: t === -128 ? null : t,
    flags: dv.getUint8(o + 21),
    rippleMv: orNull(u16(22), 0xffff, 1),
    rippleA: orNull(u16(24), 0xffff, 10),
    rippleNotChargingMv: orNull(u16(26), 0xffff, 1),
    amps10: orNull(i16(28), 0x7fff, 10),
    amps60: orNull(i16(30), 0x7fff, 10),
    amps300: orNull(i16(32), 0x7fff, 10),
    ah300: i16(34) / 100,
    sagS: u16(36),
    sagMinV: orNull(u16(38), 0, 1000),
  };
}

export function decodeDiag(b: Uint8Array): DiagFrame {
  if (b.length < DIAG_BYTES) throw new ContractError('Diag', `expected ${DIAG_BYTES} bytes, got ${b.length}`);
  const dv = new DataView(b.buffer, b.byteOffset, b.byteLength);
  if (dv.getUint8(0) !== DIAG_VERSION) throw new ContractError('Diag', `version ${dv.getUint8(0)}`);
  if (crc16(b, 0, DIAG_BYTES - 2) !== dv.getUint16(DIAG_BYTES - 2, true)) throw new ContractError('Diag', 'checksum');
  const flags = dv.getUint8(1);
  let start: StartDiag | null = null;
  if (flags & 1) {
    const f = dv.getUint8(6);
    const n = Math.min(12, dv.getUint8(15));
    const period = dv.getUint16(11, true);
    start = {
      seq: dv.getUint32(2, true),
      flags: f,
      attempts: dv.getUint8(7),
      restrikes: dv.getUint8(8),
      dropouts: dv.getUint8(9),
      dropoutsLookedFor: (f & StartFlag.NOT_RESOLVED) === 0,
      strokes: dv.getUint8(10),
      strokeMs: period === 0 ? null : period / 10,
      weakestPct: dv.getUint8(13) === 0 ? null : dv.getUint8(13),
      weakStride: dv.getUint8(14) === 0 ? null : dv.getUint8(14),
      bars: (flags & 2) && n > 0 ? Array.from(b.subarray(16, 16 + n)) : null,
    };
  }
  return {
    start,
    lastDrive: flags & 4 ? decodeDrive(dv, 28) : null,
    drive: flags & 8 ? decodeDrive(dv, 28 + DRIVE_BYTES) : null,
  };
}
```

## Appendix B: `src/domain/startDiagnostics.ts`

```ts
/**
 * What a start's waveform says about the starter and the engine: the same
 * arithmetic as the monitor's (firmware src/CrankDiag.h, 0.50.0), so the app can
 * mark the engine-start graph and judge starts the monitor recorded before it
 * had this, from the waveforms it already holds.
 *
 * ⚠️ KEEP THIS IN STEP WITH CrankDiag.h. The constants below are its constants.
 * __tests__/startDiagnostics.test.ts runs both over the same four real starts
 * (the firmware repo's test/fixtures) and expects the same numbers.
 *
 * ⚠️ PROVISIONAL. The lines were set from four healthy starts on two cars and no
 * faulty one. Word every finding as something to look at, not as a diagnosis.
 *
 * Pure: no database, no clock, no React.
 */
import type { WaveformPoint } from '../device/contract';
import { StartFlag, type StartDiag } from '../device/diag';

const MIN_INRUSH_DA = 1500;
const ON_FRAC = 0.6, OFF_FRAC = 0.25, OFF_FLOOR_DA = 300;
const NOTCH_FRAC = 0.6, NOTCH_END_FRAC = 0.8;
const STROKE_HYST_FRAC = 0.08, STROKE_HYST_FLOOR_DA = 100;
const REF_FROM_MS = 100, REF_TO_MS = 400, REF_FALLBACK = 0.3;
const OFF_MIN_MS = 2, RESTRIKE_GAP_MS = 300;
const NOTCH_AROUND_MS = 10, NOTCH_MAX_MS = 5, NOTCH_SKIP_MS = 20, SMOOTH_MS = 5;
export const MIN_DROPOUTS = 3;
export const MIN_STROKES = 8;
export const UNEVEN_PCT = 75;
const WEAK_PCT = 80;
const MAX_STROKES = 32;
export const BARS = 12;

export type StartMarkKind = 'inrush' | 'attempt' | 'restrike' | 'dropout' | 'stroke' | 'release';
/** One thing to mark on the engine-start graph, on the waveform's own time axis. */
export interface StartMark { tMs: number; kind: StartMarkKind; label: string }

export interface StartAnalysis {
  valid: boolean;
  flags: number;
  attempts: number;
  restrikes: number;
  dropouts: number;
  dropoutsLookedFor: boolean;
  inrushA: number;
  levelA: number;
  strokes: number;
  strokeMs: number | null;
  judged: number;
  weakestPct: number | null;
  weakStride: number | null;
  /** Each stroke's swing, % of the median. */
  bars: number[];
  marks: StartMark[];
}

const EMPTY: StartAnalysis = {
  valid: false, flags: 0, attempts: 0, restrikes: 0, dropouts: 0, dropoutsLookedFor: false, inrushA: 0, levelA: 0,
  strokes: 0, strokeMs: null, judged: 0, weakestPct: null, weakStride: null, bars: [], marks: [],
};

function median(v: number[]): number {
  if (v.length === 0) return 0;
  const s = [...v].sort((a, b) => a - b);
  return s.length % 2 ? s[(s.length - 1) / 2] : 0.5 * (s[s.length / 2 - 1] + s[s.length / 2]);
}
const pct = (ratio: number) => Math.max(0, Math.min(255, Math.floor(ratio * 100 + 0.5)));

/**
 * Analyse one stored waveform (decodeWaveform's output, with its real time axis:
 * pass the record's bucketMs and prePoints to decodeWaveform, or the times mean nothing).
 */
export function analyseStart(points: readonly WaveformPoint[]): StartAnalysis {
  const n = points.length;
  if (n < 16) return EMPTY;
  const bucketMs = (points[n - 1].tMs - points[0].tMs) / (n - 1);
  if (!(bucketMs > 0)) return EMPTY;
  const us = Math.round(bucketMs * 1000);
  const mag = (k: number) => { const da = Math.round(points[k].amps * 10); return da < 0 ? -da : 0; };   // deci-amps drawn
  const samplesIn = (ms: number) => Math.max(1, Math.min(60000, Math.floor((ms * 1000 + Math.floor(us / 2)) / us)));

  let peak = 0, kPeak = 0;
  for (let k = 0; k < n; k++) { const m = mag(k); if (m > peak) { peak = m; kPeak = k; } }
  if (peak < MIN_INRUSH_DA) return EMPTY;
  let sum = 0, cnt = 0;
  for (let k = kPeak + samplesIn(REF_FROM_MS); k < kPeak + samplesIn(REF_TO_MS) && k < n; k++) {
    const m = mag(k);
    if (m * 10 > peak) { sum += m; cnt++; }
  }
  const levelA = cnt >= 50 ? sum / cnt / 10 : (REF_FALLBACK * peak) / 10;
  const level = levelA * 10;
  if (!(level > 300)) return EMPTY;

  const marks: StartMark[] = [];
  const resolved = us <= 256;
  const onDa = ON_FRAC * level, offDa = Math.max(OFF_FRAC * level, OFF_FLOOR_DA), offMin = samplesIn(OFF_MIN_MS);
  let attempts = 0, restrikes = 0, bestA = 0, bestB = 0, releaseK = -1;
  {
    let on = false, segA = 0, lowRun = 0, lastOff = 0, anyOff = false;
    for (let k = 0; k < n; k++) {
      const m = mag(k);
      if (!on) {
        if (m >= onDa) {
          on = true; segA = k; lowRun = 0;
          if (!anyOff) { attempts = 1; }
          else if ((k - lastOff) * us <= RESTRIKE_GAP_MS * 1000) { restrikes++; marks.push({ tMs: points[k].tMs, kind: 'restrike', label: 'Starter circuit closed again' }); }
          else { attempts++; marks.push({ tMs: points[k].tMs, kind: 'attempt', label: 'Key turned again' }); }
        }
      } else if (m < offDa) {
        if (++lowRun >= offMin) {
          const end = k + 1 - lowRun;
          on = false; anyOff = true; lastOff = end;
          if (end - segA > bestB - bestA) { bestA = segA; bestB = end; }
          releaseK = end;
        }
      } else {
        lowRun = 0;
      }
    }
    if (on) { if (n - segA > bestB - bestA) { bestA = segA; bestB = n; } releaseK = -1; }
  }
  marks.push({ tMs: points[kPeak].tMs, kind: 'inrush', label: `Starter kicks in: ${(peak / 10).toFixed(0)} A` });
  if (releaseK >= 0) marks.push({ tMs: points[releaseK].tMs, kind: 'release', label: 'Starter lets go' });

  let dropouts = 0;
  if (resolved && bestB > bestA) {
    const h = samplesIn(NOTCH_AROUND_MS), skip = samplesIn(NOTCH_SKIP_MS), maxLen = samplesIn(NOTCH_MAX_MS);
    let s = 0, lo = bestA, hi = bestA, inNotch = false, len = 0, startK = 0;
    for (let k = bestA + skip; k < bestB; k++) {
      const wantLo = Math.max(bestA, k - h), wantHi = Math.min(bestB, k + h + 1);
      while (hi < wantHi) s += mag(hi++);
      while (lo < wantLo) s -= mag(lo++);
      const around = s / (hi - lo), m = mag(k);
      if (!inNotch) {
        if (m < NOTCH_FRAC * around && around >= onDa * 0.5) { inNotch = true; len = 1; startK = k; }
      } else if (m >= NOTCH_END_FRAC * around) {
        if (len <= maxLen) { dropouts++; marks.push({ tMs: points[startK].tMs, kind: 'dropout', label: 'Current dropped out' }); }
        inNotch = false;
      } else {
        len++;
      }
    }
  }

  const peakK: number[] = [], peakV: number[] = [], valleyBefore: number[] = [], valleyAfter: number[] = [];
  let total = 0;
  if (bestB > bestA) {
    const sw = samplesIn(SMOOTH_MS), hyst = Math.max(STROKE_HYST_FRAC * level, STROKE_HYST_FLOOR_DA);
    let s = 0, up = true, first = true, best = -1, lastValley = 0, bestK = bestA;
    for (let k = bestA; k < bestB; k++) {
      s += mag(k);
      if (k >= bestA + sw) s -= mag(k - sw);
      const have = Math.min(k - bestA + 1, sw), v = s / have;
      const at = k >= bestA + Math.floor(sw / 2) ? k - Math.floor(sw / 2) : bestA;
      if (up) {
        if (v > best) { best = v; bestK = at; }
        else if (v < best - hyst) {
          if (first) { first = false; }
          else {
            if (peakK.length < MAX_STROKES) { peakK.push(bestK); peakV.push(best); valleyBefore.push(lastValley); valleyAfter.push(-1); }
            total++;
          }
          up = false; best = v; bestK = at;
        }
      } else if (v < best) { best = v; bestK = at; }
      else if (v > best + hyst) {
        lastValley = best;
        if (peakK.length > 0 && valleyAfter[peakK.length - 1] < 0 && total === peakK.length) valleyAfter[peakK.length - 1] = best;
        up = true; best = v; bestK = at;
      }
    }
  }
  const np = peakK.length;
  let strokeMs: number | null = null;
  if (np >= 2) strokeMs = median(peakK.slice(1).map((k, j) => ((k - peakK[j]) * us) / 1000));

  let judged = 0, weakestPct: number | null = null, weakStride: number | null = null;
  const bars: number[] = [];
  let flags = 0;
  if (np > 0) {
    const swing = peakV.map((p, j) => Math.max(0, p - (valleyAfter[j] >= 0 ? 0.5 * (valleyBefore[j] + valleyAfter[j]) : valleyBefore[j])));
    const judge = np >= MIN_STROKES, j0 = judge ? 1 : 0, j1 = judge ? np - 1 : np;
    const med = median(swing.slice(j0, j1));
    if (med > 0) {
      for (let j = 0; j < Math.min(np, BARS); j++) {
        bars.push(pct(swing[j] / med));
        marks.push({ tMs: points[peakK[j]].tMs, kind: 'stroke', label: `Compression stroke ${j + 1}` });
      }
      if (judge) {
        judged = j1 - j0;
        let weakest = Infinity;
        for (let j = j0; j < j1; j++) weakest = Math.min(weakest, swing[j] / med);
        weakestPct = Math.max(1, pct(weakest));
        if (weakestPct <= UNEVEN_PCT) flags |= StartFlag.UNEVEN;
        for (let stride = 2; stride <= 12 && weakStride === null; stride++) {
          for (let phase = 0; phase < stride && weakStride === null; phase++) {
            let weakAt = 0, strongAt = 0, weakOff = 0;
            for (let j = j0; j < j1; j++) {
              const weak = (swing[j] / med) * 100 < WEAK_PCT;
              if (j % stride === phase) { if (weak) weakAt++; else strongAt++; }
              else if (weak) weakOff++;
            }
            if (weakAt >= 2 && strongAt === 0 && weakOff === 0) weakStride = stride;
          }
        }
      }
    }
  }
  if (restrikes) flags |= StartFlag.RESTRIKE;
  if (!resolved) flags |= StartFlag.NOT_RESOLVED;
  if (dropouts >= MIN_DROPOUTS) flags |= StartFlag.DROPOUTS;
  if (judged === 0) flags |= StartFlag.FEW_STROKES;
  marks.sort((a, b) => a.tMs - b.tMs);
  return {
    valid: true, flags, attempts, restrikes, dropouts, dropoutsLookedFor: resolved, inrushA: peak / 10, levelA,
    strokes: Math.min(255, total), strokeMs, judged, weakestPct, weakStride, bars, marks,
  };
}

/** Compression strokes a minute; and engine rpm when the cylinder count is known (rpm = strokes a minute x 2 / cylinders). */
export function crankingSpeed(strokeMs: number | null, cylinders?: number | null): { strokesPerMin: number; rpm: number | null } | null {
  if (strokeMs == null || !(strokeMs > 0)) return null;
  const spm = 60000 / strokeMs;
  return { strokesPerMin: spm, rpm: cylinders && cylinders > 0 ? (spm * 2) / cylinders : null };
}

export type FindingSeverity = 'info' | 'warn' | 'critical';
/** The shape of alerts.ts Candidate, with the kind left as a string: add the new kinds to AlertKind before using it there. */
export interface Finding { kind: string; severity: FindingSeverity; title: string; body: string }

/** What either source says of a start: the monitor's frame (StartDiag) or analyseStart() on a stored waveform. */
export type StartFacts = Pick<StartDiag, 'flags' | 'attempts' | 'restrikes' | 'dropouts' | 'dropoutsLookedFor' | 'strokes' | 'strokeMs' | 'weakestPct' | 'weakStride'>;

const times = (n: number) => (n === 1 ? 'once' : n === 2 ? 'twice' : `${n} times`);

/** The findings worth an alert. Empty for a healthy start. `v` is the vehicle's name, as alerts.ts puts it first. */
export function startFindings(v: string, s: StartFacts): Finding[] {
  const out: Finding[] = [];
  if (s.flags & StartFlag.RESTRIKE) {
    out.push({
      kind: 'starter_restrike', severity: 'warn',
      title: `${v}: the starter cut out and came back`,
      body: `During the last start the starter's circuit opened and closed again ${times(s.restrikes)} in under a third of a second. A sticking or arcing starter solenoid does this. So does a battery or a cable connection too weak to hold the solenoid in, so check those first.`,
    });
  }
  if (s.flags & StartFlag.DROPOUTS) {
    out.push({
      kind: 'starter_dropout', severity: 'warn',
      title: `${v}: the starter's current dropped out`,
      body: `While cranking, the current the starter drew fell away sharply ${times(s.dropouts)}, for a few thousandths of a second each time. Worn starter brushes or a damaged commutator do this. One start is not proof: see whether the next starts show it too.`,
    });
  }
  if (s.flags & StartFlag.UNEVEN && s.weakestPct != null) {
    const less = 100 - s.weakestPct;
    out.push({
      kind: 'compression_uneven', severity: 'warn',
      title: `${v}: one compression stroke was weak`,
      body: s.weakStride
        ? `While cranking, every ${s.weakStride}${s.weakStride === 2 ? 'nd' : s.weakStride === 3 ? 'rd' : 'th'} compression stroke took about ${less} % less effort than the others. On an engine with ${s.weakStride} cylinders that is one cylinder with low compression. Have a compression test done to confirm.`
        : `While cranking, at least one compression stroke took about ${less} % less effort than the others (${s.strokes} strokes seen). That can be a cylinder with low compression. Have a compression test done to confirm.`,
    });
  }
  return out;
}

/** The lines of a start report, healthy or not. */
export function startReport(s: StartFacts, cylinders?: number | null): string[] {
  const out: string[] = [];
  out.push(s.attempts > 1 ? `The key was turned ${times(s.attempts)} in this recording.` : 'One turn of the key.');
  out.push(s.restrikes ? `Starter circuit: opened and closed again ${times(s.restrikes)}.` : 'Starter circuit: closed once and stayed closed.');
  out.push(!s.dropoutsLookedFor ? 'Starter current dropouts: not looked for (the recording is too long to show them).'
    : s.dropouts ? `Starter current dropouts: ${s.dropouts}${s.dropouts < MIN_DROPOUTS ? ' (too few to call a fault)' : ''}.` : 'Starter current dropouts: none.');
  const sp = crankingSpeed(s.strokeMs, cylinders);
  out.push(sp ? `Cranking speed: ${sp.strokesPerMin.toFixed(0)} compression strokes a minute${sp.rpm != null ? ` (about ${sp.rpm.toFixed(0)} rpm)` : ''}, from ${s.strokes} strokes.`
    : `Cranking speed: not measured (${s.strokes} stroke${s.strokes === 1 ? '' : 's'} seen; two are needed).`);
  out.push(s.weakestPct == null ? `Compression balance: not judged. ${s.strokes} strokes seen, and ${MIN_STROKES} are needed: a normal start is too short.`
    : `Compression balance: the weakest stroke took ${s.weakestPct} % of the usual effort${s.weakStride ? `, repeating every ${s.weakStride} strokes` : ''}.`);
  return out;
}
```

## Appendix C: `src/domain/chargingDiagnostics.ts`

```ts
/**
 * What a drive says about the charging system, from the monitor's diagnostics
 * frame (firmware 0.50.0, device/diag.ts): alerts, report lines, and the spans to
 * mark on a voltage chart.
 *
 * ⚠️ THE MONITOR'S LINES AND alerts.ts MUST NOT CONTRADICT EACH OTHER. The
 * monitor judges a whole drive it recorded with no phone there; alerts.ts judges
 * live telemetry. Both lower the "low" line by 18 mV per degC above 25 (rule R4,
 * from this fleet's hot drives). The monitor's low line starts at 13.4 V and
 * alerts.ts's at ALTERNATOR_OK.min (13.6 V); the monitor's high line is 14.8 V
 * and alerts.ts's OVERCHARGE_VOLTAGE is 15.0 V. The frame carries the mean, the
 * board temperature and the seconds at 15.0 V, so alerts.ts's own lines can be
 * applied to it: lowLineV() and the figures below take the base as an argument.
 *
 * ⚠️ PROVISIONAL: no faulty charging system has been recorded.
 *
 * ⚠️ ONLY A DRIVE THAT BEGAN WITH A START THE MONITOR SAW IS JUDGED (`seq` not
 * null). To the monitor a battery charger on a parked car looks like an
 * alternator: both hold the battery at 13.2 V or more. A maintainer floating at
 * 13.3 V would be "charging voltage low" on a car that was never started. The
 * firmware sets no flag on such a block (ChargeDiag.h, judge); driveFindings()
 * returns nothing for one whatever its flags say, and chargingReport() says what
 * it is. chargingSpans() works on logged rows and cannot know: give it only the
 * rows of a drive the app knows began with a start.
 *
 * ⚠️ A DRIVE THE MONITOR RESTARTED IN IS PARTIAL (DriveFlag.PARTIAL). The block has
 * the start's number but only what came after the restart. Its charge acceptance
 * is not measured (the monitor no longer knows when charging began) and it is
 * never called "not charging" (how long it charged before the restart is not
 * known). Its other findings describe the stretch they were measured over and
 * stand. chargingReport() says so; do not print amps10 or ah300 for one.
 *
 * Pure: no database, no clock, no React.
 */
import { CHARGING_VOLTS } from '../device/contract';
import { DriveFlag, type DriveDiag } from '../device/diag';
import type { Finding } from './startDiagnostics';

export const GOOD_MIN_V = 13.4;
export const HIGH_V = 14.8;
export const RIPPLE_MV = 250;
export const SAG_V = 13.0;
export const SAG_A = -10;
const TEMP_SLOPE = 0.018, TEMP_REF_C = 25, LOW_FLOOR_MIN_V = 13.0, HIGH_CEIL_MAX_V = 15.3;
/** Ripple on the monitor's four healthy reference starts, mV: the median of 16 ms windows. */
export const HEALTHY_RIPPLE_MV = { from: 84, to: 161 } as const;

/** The mean a drive's charging must reach. No allowance below 25 degC. `base` is 13.4 for the monitor's own line. */
export function lowLineV(tempC: number | null, base: number = GOOD_MIN_V): number {
  const drop = tempC != null && Number.isFinite(tempC) && tempC > TEMP_REF_C ? TEMP_SLOPE * (tempC - TEMP_REF_C) : 0;
  return Math.max(LOW_FLOOR_MIN_V, base - drop);
}
/** At or over this for a minute at a stretch is "high". A cold regulator charges higher on purpose. */
export function highLineV(tempC: number | null, base: number = HIGH_V): number {
  const rise = tempC != null && Number.isFinite(tempC) && tempC < TEMP_REF_C ? TEMP_SLOPE * (TEMP_REF_C - tempC) : 0;
  return Math.min(HIGH_CEIL_MAX_V, base + rise);
}

const mins = (s: number) => (s < 90 ? `${Math.round(s)} s` : `${Math.round(s / 60)} min`);

/** Did this block begin with a start the monitor saw? Without one it is measured, never judged. */
export function driveJudged(d: DriveDiag): boolean {
  return d.seq != null;
}

/** Did the monitor restart during this drive? Then the block holds only what came after the restart. */
export function drivePartial(d: DriveDiag): boolean {
  return (d.flags & DriveFlag.PARTIAL) !== 0;
}

/** The findings worth an alert. Empty for a healthy drive, and for charging with no start seen. */
export function driveFindings(v: string, d: DriveDiag): Finding[] {
  const out: Finding[] = [];
  if (!driveJudged(d)) return out;
  if (d.flags & DriveFlag.VOLT_HIGH) {
    out.push({
      kind: 'alternator_high', severity: 'critical',
      title: `${v}: charging voltage too high`,
      body: `On the last drive the charging voltage stayed at ${highLineV(d.boardTempC).toFixed(1)} V or more for over a minute (highest ${d.maxV != null ? d.maxV.toFixed(2) : '?'} V, ${mins(d.highS)} at ${HIGH_V} V or more). A regulator fault at this level overcharges the battery.`,
    });
  }
  // Never of a partial drive: the monitor does not set it on one, and an older block is not trusted to.
  if (d.flags & DriveFlag.NOT_CHARGING && !drivePartial(d)) {
    out.push({
      kind: 'alternator_fault', severity: 'warn',
      title: `${v}: the battery was not being charged`,
      body: `For ${mins(d.notChargingS)} after the last start the battery supplied the car and the voltage never reached 13.2 V. Either the alternator is not charging, or the engine was off with the ignition left on: the monitor cannot always tell these apart.`,
    });
  } else if (d.flags & DriveFlag.VOLT_LOW && d.meanV != null) {
    out.push({
      kind: 'alternator_low', severity: 'warn',
      title: `${v}: charging voltage was low`,
      body: `Over ${mins(d.chargingS)} of charging on the last drive the voltage averaged ${d.meanV.toFixed(2)} V, under the ${lowLineV(d.boardTempC).toFixed(2)} V expected${d.boardTempC != null ? ` with the monitor at ${d.boardTempC} °C` : ''}. A weak alternator or a slipping belt does this. So does a car that lowers its charging on purpose to save fuel.`,
    });
  }
  if (d.flags & DriveFlag.RIPPLE && d.rippleMv != null) {
    out.push({
      kind: 'alternator_ripple', severity: 'warn',
      title: `${v}: the alternator's output is rough`,
      body: `On the last drive the charging voltage moved ${d.rippleMv.toFixed(0)} mV within a sixtieth of a second, as a typical figure for the whole drive (${HEALTHY_RIPPLE_MV.from}-${HEALTHY_RIPPLE_MV.to} mV is usual on this monitor). A failed alternator diode or a damaged stator winding does this.`,
    });
  }
  if (d.flags & DriveFlag.SAG) {
    out.push({
      kind: 'alternator_sag', severity: 'warn',
      title: `${v}: the alternator did not keep up`,
      body: `On the last drive the voltage fell to ${d.sagMinV != null ? d.sagMinV.toFixed(2) : 'under 13'} V for ${mins(d.sagS)} while the battery, not the alternator, supplied the car, with the alternator still turning. A slipping belt or a weak alternator does this under a heavy electrical load.`,
    });
  }
  return out;
}

/** The lines of a charging report, healthy or not. */
export function chargingReport(d: DriveDiag): string[] {
  const out: string[] = [];
  const judged = driveJudged(d);
  const partial = drivePartial(d);
  if (!judged) out.push('No engine start was recorded before this: a battery charger, or a start the monitor did not see. The figures are shown, not judged.');
  if (partial) out.push('The monitor restarted during this drive. These figures cover only the part after the restart.');
  out.push(`Charging for ${mins(d.chargingS)}${d.notChargingS ? `, and ${mins(d.notChargingS)} running without charging` : ''}.`);
  if (d.meanV != null) {
    // "Expected at least" is what an alternator should reach: not said of a charger.
    out.push(`Charging voltage: ${d.meanV.toFixed(2)} V on average, ${d.maxV != null ? d.maxV.toFixed(2) : '?'} V at most${d.boardTempC != null ? `, monitor at ${d.boardTempC} °C` : ''}.${judged ? ` Expected at least ${lowLineV(d.boardTempC).toFixed(2)} V.` : ''}`);
    out.push(`Time under ${GOOD_MIN_V} V: ${mins(d.underS)}. Time at ${HIGH_V} V or more: ${mins(d.highS)}.`);
  }
  if (d.toGoodS != null) out.push(`The alternator reached ${GOOD_MIN_V} V ${d.toGoodS.toFixed(1)} s after the start was recorded.`);
  out.push(d.rippleMv != null ? `Ripple: ${d.rippleMv.toFixed(0)} mV and ${d.rippleA != null ? d.rippleA.toFixed(1) : '?'} A, typical within a sixtieth of a second (limit ${RIPPLE_MV} mV).`
    : 'Ripple: not measured (under 30 s of charging).');
  out.push(partial ? 'Charge acceptance: not measured (the monitor restarted during this drive).'
    : d.amps10 != null
    ? `Charge acceptance: ${d.amps10.toFixed(1)} A after 10 s${d.amps60 != null ? `, ${d.amps60.toFixed(1)} A after 1 min` : ''}${d.amps300 != null ? `, ${d.amps300.toFixed(1)} A after 5 min` : ''}; ${d.ah300.toFixed(2)} Ah back in the first 5 min.`
    : 'Charge acceptance: not measured (charging lasted under 10 s).');
  out.push(d.sagS ? `Voltage sag under load: ${mins(d.sagS)}, down to ${d.sagMinV != null ? d.sagMinV.toFixed(2) : '?'} V.` : 'Voltage sag under load: none.');
  return out;
}

export type ChargingSpanKind = 'low' | 'high' | 'sag';
/** A stretch of a voltage chart to shade, in the rows' own seconds. */
export interface ChargingSpan { fromS: number; toS: number; kind: ChargingSpanKind; label: string }

/** One logged row, as far as this needs it (samples: epoch_s, volts, amps, temp_c). */
export interface ChargingRow { epoch_s: number; volts: number | null; amps: number | null; temp_c?: number | null }

/**
 * The stretches of a drive's logged rows to shade on a voltage chart: charging
 * (13.2 V or more) but under the low line, at or over the high line, or under
 * 13.0 V with more than 10 A out. Rows are 10 s apart while the engine runs, so
 * a span is good to about 10 s; `gapS` is how far apart two rows may be and
 * still join.
 * ⚠️ Rows of a DRIVE: a battery charger on a parked car is "charging but under
 * the low line" too. The caller decides what a drive is; this cannot.
 */
export function chargingSpans(rows: readonly ChargingRow[], gapS = 30): ChargingSpan[] {
  const out: ChargingSpan[] = [];
  const kindOf = (r: ChargingRow): ChargingSpanKind | null => {
    if (r.volts == null || !Number.isFinite(r.volts)) return null;
    const t = r.temp_c ?? null;
    if (r.volts >= highLineV(t)) return 'high';
    if (r.volts < SAG_V && r.amps != null && r.amps < SAG_A) return 'sag';
    if (r.volts >= CHARGING_VOLTS && r.volts < lowLineV(t)) return 'low';
    return null;
  };
  const LABEL: Record<ChargingSpanKind, string> = { low: 'Charging voltage low', high: 'Charging voltage high', sag: 'Battery carrying the load' };
  let cur: ChargingSpan | null = null;
  for (const r of rows) {
    const k = kindOf(r);
    if (cur && (k !== cur.kind || r.epoch_s - cur.toS > gapS)) { out.push(cur); cur = null; }
    if (k) {
      if (cur) cur.toS = r.epoch_s;
      else cur = { fromS: r.epoch_s, toS: r.epoch_s, kind: k, label: LABEL[k] };
    }
  }
  if (cur) out.push(cur);
  return out;
}
```
