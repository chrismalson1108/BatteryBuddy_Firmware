# Diagnostics (0.50.0): the starter, the engine and the charging system

**Status: built and tested on a computer. Not run on a board.**

⚠️ **Every limit here is provisional.** They were set from four healthy starts on two cars
(733a #1 and #75, 7402 #4 and #9, in `test/fixtures`) and no faulty one. The fault shapes
are from the workshop literature, and the tests inject them by hand. Until a real faulty
start or drive has been recorded, show these as "worth a look", not as a diagnosis.

What the app has to do is in `docs/APP_DIAGNOSTICS_INTEGRATION.md`.

| code | what it holds |
|---|---|
| `src/CrankDiag.h` | a start's waveform: starter circuit, commutator, cranking speed, compression (`test/crankdiag_vectors.cpp`) |
| `src/Ripple.h` | peak-to-peak inside 16 ms windows, at the full conversion rate |
| `src/ChargeDiag.h` | a drive: voltage window, ripple, charge acceptance, sag (`test/chargediag_vectors.cpp`) |
| `src/DiagStore.h/.cpp` | holding the results, the `diag` command, the last drive through a reset |
| `lib/Ble/src/BleWire.h` | `packDiag`: the 110-byte frame on characteristic `b0a70010` |

## 1. A start

The sampler analyses each crank record when it finishes, before saving it. Eight bytes of
the result are kept inside the record on flash, in room that was already reserved, so the
record's size and the wire's 64-byte summary do not change.

| what | how it is found | called a fault when |
|---|---|---|
| **Turns of the key** | the starter circuit closing after a pause of more than 0.3 s | never: it is reported |
| **Restrikes** (solenoid) | the circuit opening for 2 ms or more and closing again within 0.3 s | one or more |
| **Dropouts** (commutator) | a sample under 60 % of the 20 ms around it, back over 80 % within 5 ms | three or more |
| **Cranking speed** | the time between compression strokes, which are the slow rise and fall of the current | never: it is reported |
| **Compression balance** | each stroke's swing against the median of the others | the weakest at 75 % or under |

"Open" means under 25 % of the start's own cranking level (and under 30 A). "Closed" means
back over 60 % of it. The cranking level is the mean current from 100 to 400 ms after the
inrush.

### What the real starts show

| start | turns of the key | restrikes | dropouts | strokes | time between strokes |
|---|---|---|---|---|---|
| 733a #1 | 1 | 0 | 0 | 2 | 104 ms |
| 733a #75 | 1 | 0 | 0 | 3 | 122 ms (492 a minute) |
| 7402 #9 | 1 | 0 | 0 | 4 | 149 ms |
| 7402 #4 | **2** | 0 | not looked for | 5 | 137 ms |
| 733a #79 (the rail fault) | not a start | | | | |

7402 #4 is a real start that needed two tries: the key was turned again 1.1 s after the
first attempt. It is counted as two turns and not as a restrike.

### Faults injected into real start #75

| what was done to the waveform | result |
|---|---|
| circuit opened for 40 ms, then a new inrush | 1 restrike |
| the same three times | 3 restrikes |
| a 0.5 ms notch to 40 % every 15 ms (27 of them) | 27 dropouts, flagged |
| the same notches only to 70 % | 1 counted, not flagged |
| 8 A of noise on every point | nothing |

### Limits

- **A normal start is too short to judge compression.** It has 2 to 4 strokes. The first is
  pushed from standstill (177 % of the others on #75) and the last is helped by cylinders
  firing. Balance is judged only with 8 or more strokes, with the first and last left out.
  That takes a long crank: a hard start, or cranking with the accelerator held to the floor,
  which makes most fuel-injected engines cut the fuel. Check the car's handbook first.
- **The board does not know how many cylinders the engine has.** It reports strokes a
  minute. Engine speed is that times 2 divided by the cylinders. When one stroke in every N
  is weak it reports N, which is the cylinder count only if the engine has N cylinders.
- **Dropouts need one conversion per point.** A record longer than 2.1 s halves its
  resolution and keeps the lowest-voltage conversion of each pair, which is never the one
  where the current fell away. Then dropouts are not looked for, and the frame says so.
- **A dropout shorter than about 0.5 ms is smeared by the ADC's filter** and may not lose
  the 40 % it needs to be counted.
- **A weak battery makes a good solenoid chatter.** A restrike is a fact about the circuit,
  not a verdict on the solenoid.

## 2. A drive

A drive opens when a start is recorded, or at the first charging voltage if the board did
not see the start. It closes when the car-state classifier has seen no running engine for
120 s. The board keeps the drive in progress and the last one that finished. There is one
slot for the last, and the phone usually reads a drive at its next visit, so **a drive the
board could judge is not displaced by one it could not**: a night on a maintainer, a sunny
day on a solar panel or a start the board slept through ends as a session with no start,
and is kept only while there is no judged drive to keep.

⚠️ **Only a drive that began with a start the board saw is judged.** The classifier calls
any 13.2 V or more "charging": it cannot tell an alternator from a battery charger on a
parked car. Without the start, the figures below are still measured and sent, the crank
number is 0, and no fault is flagged. `diag` prints "no start seen ... NOT JUDGED".

| what | how it is measured | called a fault when |
|---|---|---|
| **Voltage** | mean, highest, and seconds under 13.4 V, at 14.8 V or more and at 15.0 V or more, while charging | **low:** 10 minutes of charging with the mean under the low line. **High:** one minute at a stretch at or over the high line. |
| **Ripple** | the median peak-to-peak inside 16 ms windows, volts and amps | 250 mV or more, after 30 s of charging |
| **Charge acceptance** | amps into the battery 10, 60 and 300 s after charging began, and amp-hours in those 300 s | never: it is reported |
| **Sag** (belt slip, weak alternator) | seconds under 13.0 V with more than 10 A out of the battery, 10 s or more at a stretch, after it had been charging | 10 s or more, **and** 40 mV or more of ripple during it |
| **Not charging** | seconds the classifier called "running, not charging" | 5 minutes, with under 30 s of charging |

- **The low line** is 13.4 V, less 18 mV for each degC the board is above 25, and never
  under 13.0 V.
- **The high line** is 14.8 V, plus 18 mV for each degC the board is below 25, and never
  over 15.3 V.

### Why the lines move with temperature

The app already judges the alternator from this fleet's own drives
(`src/domain/alerts.ts` in the app repo, rules R4 and E45), and these verdicts must not
contradict it:

- **Car 733a charged at 13.3 to 13.5 V on hot afternoon drives** (board at 41 to 54 degC)
  and at 14.0 to 14.1 V on cool mornings. That is a regulator lowering its voltage as it
  warms, not a weak alternator. A fixed 13.4 V line would have flagged every hot drive.
  The 18 mV per degC and the ten minutes are the app's.
- **An engine stopped with the key on reads exactly like a dead alternator:** under 13.0 V
  with 8 to 17 A out. The app waits five minutes and asks the phone's GPS whether the car
  moved. The board has no GPS, so its sag verdict also wants ripple, which a stopped
  alternator does not make. "Not charging" has no such test, and its text says so.

The app's own lines are 13.6 V and 15.0 V. The frame carries the mean, the board
temperature and the seconds at 15.0 V so the app can apply them to the same drive.

### What the simulated drives show

`test/chargediag_vectors.cpp` runs made-up drives through the real classifier.

| drive | result |
|---|---|
| 20 min at 14.1 V | nothing flagged; ripple 120 mV; 36, 22 and 4 A at 10, 60 and 300 s; 1.15 Ah in 300 s |
| 20 min at 13.35 V, board at 47 degC | not low (the line there is 13.00 V) |
| the same at 20 degC | low |
| 61 s at 15.0 V in one stretch | high |
| 5 s at 14.9 V in every minute for an hour | not high: 300 s counted, no stretch reaches a minute |
| 5 min at 15.0 V, board at 0 degC | not high (the line there is 15.25 V) |
| median ripple 300 mV for 10 min | ripple |
| 20 s of 300 mV inside a healthy 20 min | nothing: the median does not move |
| 40 s at 12.7 V, 18 A out, 80 mV of ripple | sag |
| 65 s at 12.38 V, 13 A out, 8 mV of ripple (engine stopped, key on) | counted, not a sag |
| a car that drops to 12.9 V on purpose, 4 A out, a minute at a time | nothing |
| 6 min at 12.3 V, 14 A out after a start, never charging | not charging |

### Limits

- **Ripple reads low at high engine speed.** The ADC's filter is 3 dB down near 1 kHz. A
  healthy alternator's ripple is about 1 kHz at idle and several kHz when revved, so it is
  attenuated. A failed diode puts ripple at a sixth of that frequency, which this reads
  well. This is reasoned from the ADC's datasheet, not measured.
- **Judge the median, never one window.** On the four real starts the half second of
  charging after the engine caught has a median of 84 to 161 mV and single windows up to
  239 mV.
- **A car whose computer lowers the alternator on purpose** will spend time under 13.4 V
  with nothing wrong.
- **Charge acceptance has no verdict.** A full battery accepts little, and so does a worn
  one. It needs the state of charge beside it to mean anything.
- **The last finished drive survives a reset, not a power cut.** The drive in progress
  survives neither.
- **A charger is kept out only when no start came before it.** One connected within two
  minutes of stopping the engine, or always connected and holding 13.2 V or more, is
  counted into that drive: its hours at float voltage pull the mean toward the charger's.
- **A drive whose start the board missed is not judged** (asleep between timed wakes, or a
  start the board refused to record, such as a restart with the battery still over 13.0 V
  from the last drive). The next start is.
- **A restart in the middle of a drive keeps the drive's start**, in RTC memory, and the
  drive that shows charging within two minutes of the boot is judged as that start's. What
  it had measured before the restart is lost, so that drive is marked PARTIAL (drive flags
  bit 5; `diag` prints it). A partial drive gives no charge acceptance, because "10 s
  after charging began" would count from the restart, and is never called NOT CHARGING,
  because the charging before the restart is not known. Low, high, ripple and sag are
  judged over the part that was measured. A start saved moments before the board went
  down (a weak battery browning it out on the crank) is picked up from flash the same way.
  Not covered: after a restart the board no longer knows the engine was running, so a car
  that never reaches 13.2 V again opens no drive at all.
- **A drive closed by the next start is kept**, as one that ends by itself is.
- **With no board temperature there is no allowance.** A drive during which the
  temperature sensor gave nothing is judged on the bare 13.4 V and 14.8 V lines, as the
  app's own rule does for an unknown temperature (`alternatorTempAllowanceV`). A hot drive
  at 13.35 V is then called low. The two were kept the same on purpose; changing one
  means changing both.
- **The 40 mV "alternator is turning" line** rests on two things seen in four records:
  about 10 mV of ripple with the key on before the starter, and 84 to 161 mV once charging.

## 3. The `diag` command

`diag` prints the newest start, the last drive and the drive in progress. It works on USB
and through the app's remote console. It changes nothing.

## 4. Checks on a car before merging

Only a board can show these.

1. Flash, start the car, then type `diag`. The start should show one turn of the key, no
   restrike and no dropout, with a stroke time close to what the same start shows in the
   app's graph.
2. Let it idle for a minute and type `diag` again. "This drive" should show a charging
   voltage and, after 30 s, a ripple figure. On 733a expect roughly 80 to 160 mV.
3. Drive for 20 minutes, switch off, wait three minutes and type `diag`. "Last drive"
   should be filled in with nothing flagged.
4. Switch on the headlights, the rear demister and the blower at idle, and check that no
   sag is reported on a healthy car.
5. A compression test: with the accelerator held to the floor (if the handbook says that
   cuts the fuel), crank for five seconds. `diag` should show 8 or more strokes and a
   weakest stroke above 85 %.
6. `crank dump 0` and `crash` should be unchanged from 0.49.0, and the sampler's "stack
   headroom after the save" line should still show a comfortable margin.
7. A restart in a drive: with the engine running and charging, type `reboot`. Within two
   minutes `diag` should show "this drive" under the same start number with a PARTIAL
   line, charging seconds counting from the restart, and no acceptance figures.

## 5. Where the numbers come from

- **From Luke, on 2026-12-28:** 13.4 to 14.5 V good, 14.8 V and over a fault, 250 mV of
  ripple a fault, a repeated inrush for the solenoid, dips towards zero for the commutator.
- **From the app's field rules:** 18 mV per degC, ten minutes for "low", one minute for
  "high", five minutes for "not charging", 15.0 V counted beside 14.8 V.
- **From the four real starts:** the 0.6 and 0.25 levels, the 60 % notch, the 8 % stroke
  hysteresis, the 40 mV "turning" line, and the rule that ripple is judged on a median.
- **Set here with nothing to measure them against:** three dropouts, eight strokes, 75 %
  for uneven compression, 10 A and 10 s for a sag, 0.3 s between a restrike and another
  turn of the key.
