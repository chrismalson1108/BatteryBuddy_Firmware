# Auto zero (0.49.0): the current zero and its tempco from the car's own rest

**Status: built and tested on a computer. Not run on a board.** Reviewed before merging
(0.50.0); section 9 lists what the review found and changed.

⚠️ **It is on by default** (`autozero::kEnabledByDefault`), so a merge starts it on every
board that takes the update. `zero auto off` stops it. `zero auto restore` puts back the last
zero taken by hand.

| code | what it holds |
|---|---|
| `src/AutoZero.h` | every rule, pure (`test/autozero_vectors.cpp`) |
| `src/ZeroStore.h/.cpp` | settings, the saved fit, the `zero auto` command, and doing what the rules decide |
| `src/Calib.cpp` | `setCurrentZeroAuto`, `setCurrentTcAuto`: the bounds nothing may pass |
| `src/Soc.h` | `replaceRestCharge`: the count at known rest |

## 1. Why

The current channel's offset is bigger than a parked car's draw, and it follows the board's
temperature. On car 733a, which was never zeroed by hand, the app repo's review of 269
parked hours found (`docs/DATA_REVIEW_2026-10-20.md`, section 2.3):

```
reading at rest = -468 mA + 11.0 mA/degC x board temperature     (r = 0.95)
```

- The state-of-charge count drifted by -19.6 to +9.8 points in the 1 to 4 days between
  voltage anchors.
- Below about -3 degC the reading passes 0.5 A. The classifier then calls the car
  "parked, something drawing" and never "resting", so nothing that waits for a rest runs:
  no resting-voltage reading, no anchor, no park sleep.
- A zero taken at one temperature is wrong at another. A zero from a 10 degC night reads
  about +450 mA in a 55 degC engine bay after a drive.

A zero by hand needs the battery cable off the busbar
(`docs/DATA_REVIEW_2026-10-07.md`). It was never done on that car.

## 2. What it does

1. **It looks for rest in the raw readings.** Time is cut into 10 s bins and 10 minute
   windows. A window is *calm* when the engine did not run, the voltage stayed under
   13.2 V and moved less than 0.15 V, and the middle 80 % of its bins agree within 150 mA.
   Calm windows that agree with each other (30 mA, plus 20 mA per degC of temperature
   change) form a quiet run.
2. **Six hours into a quiet run is "known rest".** The median of each window from then on
   is where the zero belongs, stamped with the board temperature. The zero is rewritten
   only when it has moved 5 mA.
3. **It fits the tempco.** Temperature changes inside a quiet run, from two hours in, give
   the slope. The fit is centred on each run, so the car drawing more on one night than on
   another cannot bend it. It is applied once it has at least 16 points over enough
   temperature (60 degC² of spread) and its standard error is under 20 % (or 8 counts per
   degC).
4. **It corrects the count.** The steady baseline the count integrated during known rest
   is taken back, and the standing draw is counted in its place. The first time in each
   rest, that covers the whole six hours. The baseline is the median: a real load inside a
   calm window (a module waking for some seconds) stays counted. What the count's 0-100 %
   limit had already discarded is not taken back either.

It uses raw ADC counts and never the car-state classifier. A wrong zero is what makes the
classifier wrong, so it must not be able to hide the rest that would correct it.

### What a rest reading leads to

| the rest reading, against the zero in use | result |
|---|---|
| never zeroed, and within the offset band (572 mA) | stored |
| never zeroed, and outside the band | refused. Zero once by hand, or wait for a milder day (section 3). |
| within 5 mA | nothing written |
| never zeroed, and the battery is at 13.0 V or more | refused: **a charger** (section 3) |
| zeroed by hand with **no temperature stamp** | treated as never zeroed: the three rows above (section 3) |
| higher (less discharge), any amount inside the band, battery under 13.0 V | stored: the old zero had a load in it, or the offset moved |
| higher by more than the gate, battery at 13.0 V or more | **a charger. Not taken.** The zero stays, and the count keeps counting the charge. |
| lower by up to the gate | stored: drift |
| lower by more than the gate | **a load. Not absorbed.** The reading shows it, the count counts it, and the app is told (section 5). |
| over 2 A | refused |

The gate is 60 mA, plus 20 mA per degC between this rest and the zero's stamp while no
tempco is known, or 5 mA per degC once one is.

## 3. What it cannot know

**The car's own standing draw.** Engine off is not zero current. An offset and a steady
draw are one number at the shunt, so the first zero calls whatever the car draws at rest
"zero". Three things follow:

- **The count reads high by the real draw.** A car that really draws 40 mA loses about
  1.9 % of a 50 Ah battery a day that the count does not see, until the next voltage
  anchor. One clamp-meter reading fixes this: measure the parked draw more than an hour
  after switching off, and type `zero auto draw <mA>`. The rest reading is then set to
  minus that value. No cable has to come off.
- **A drain that was there at the first zero is invisible.** So is a new one under the
  gate (about 60 mA). A new one above it is reported.
- **"Parked draw" in the app changes meaning.** With an automatic zero it is the draw
  above the car's usual, not the total.

**A never-zeroed board in hard cold.** The first zero must be inside the offset band. On
733a the rest reading leaves it below about -6 degC, so the first zero waits for a rest
warmer than that. After the first zero, cold is followed in small steps. The band was not
widened: it is the only thing that stops a real load being taken for zero the first time.

**A zero by hand with no temperature stamp is not a starting point.** Every rule after
the first zero works from the zero's temperature: how far it should have drifted, and how
wide the gate is. A zero stored by `zero force` or by the app's "zero without temperature"
with the sensor withheld, or by firmware older than 0.34.0, has no stamp (`cal` shows it).
The board cannot tell that zero's own drift from a load, so it treats the board as never
zeroed: the first known rest inside the offset band replaces it, and whatever the car
draws then, a drain included, becomes zero. The log says so when it happens, and the
hand zero is kept for `zero auto restore`. To have a zero by hand steer the automatic
one, take it with a working temperature (`zero`, not `zero force`). ⚠️ This is a choice,
not a law: the other way round (keep the hand zero, and call anything 60 mA under it a
load) protects a drain from being zeroed away, and leaves such a board reading its own
cold-weather drift as a load until someone zeroes it again.

**A load at the first zero that fits inside the band** is taken for zero (a 0.5 A light on
a board whose own offset happens to cancel part of it). When it goes off, the next rest
reads higher and the zero follows it up by itself.

**A charger that does not lift the battery to 13.0 V.** A maintainer or a solar panel
pushes the reading up for as long as it is connected, and the rule "a rest that reads
higher is taken" assumes nothing does. A battery left alone for six hours does not hold
13.0 V (the highest quiet voltage in the field data is 12.986 V, 28 seconds after an engine
stopped), so at 13.0 V or more there is no first zero and no step up past the gate, and such
a window gives the tempco fit no point. A trickle too weak to hold the battery that high is
not seen: its current is taken into the zero, and when it is unplugged the rest reads low,
is called a load, and stays that way until the zero is taken again by hand or with
`zero auto off` and `on` after a `zero`.

**Which way the counts go.** On every board built so far the two sense leads land on the
shunt the other way round, and the firmware turns the sign over (`AdcSense.cpp`,
`kCurrentSign`). So one raw count is about -143 uA: a load raises the raw counts, and the
tempco in counts per degC is negative where the reading's is positive (733a: about -77
counts per degC for +11 mA per degC). The rules work in amps and take the sign into
account; `zero auto` prints both.

**Under about 2 hours of data it knows no tempco**, and a tempco is only fitted from
temperatures the car has rested at. Its use at 60 degC after a drive is a straight line
drawn from cooler readings. The review's data was linear from 20 to 59 degC.

## 4. What the tests show

`test/autozero_vectors.cpp` runs the rules against a simulated board with 733a's measured
offset. The car, its temperatures and its wake-ups are made up.

| | result |
|---|---|
| first zero | 6 to 9 hours into the first park; the rest reading goes from -398 mA to 0 |
| tempco after three weeks of one drive a day | 77.1 counts per degC in size fitted, against 76.9 (as -77.1 on a board as built) |
| reading at 55 degC after a drive, true current -40 mA | -1 mA (with a zero and no tempco: about +456 mA) |
| zero writes to flash in 21 days | 4 |
| a 200 mA drain starting on day 12 | called a load at the next known rest, and still shown six days later |
| a maintainer holding 13.1 V with 150 mA going in, for 12 hours | the zero does not move; unplugged, the rest reads 0 again |

Every scenario runs twice, with the scale negative (the board as built) and positive, and
gives the same result both ways.

Count error after 4 days with no voltage anchor, in points of state of charge (50 Ah
battery, true standing draw 40 mA):

| engine bay at rest | no auto zero | auto zero, draw unknown | auto zero, draw typed in |
|---|---|---|---|
| about 30 degC | -23.7 | +7.5 | 0.0 |
| about 10 degC | -73.0 | +8.4 | -0.1 |

The -23.7 matches what the review measured on the car (up to -19.6 in 1 to 4 days).

## 5. What the app sees

Four spare bits in the Config frame (40 bytes, unchanged in size). They are sent only when
byte 30 bit 2 is set, as bits 3-5 of byte 28 already are. An older app ignores them.

| where | name | meaning |
|---|---|---|
| byte 28, bit 6 (`0x40`) | ZERO_AUTO | the stored zero was taken from rest, not by hand |
| byte 28, bit 7 (`0x80`) | ITC_AUTO | the tempco in bytes 36-37 was fitted from rest |
| byte 30, bit 3 (`0x08`) | AUTO_ZERO_ON | auto zero is switched on |
| byte 30, bit 4 (`0x10`) | REST_LOAD | at the last known rest the car drew more than the zero allows |

REST_LOAD is kept through a reset and through deep sleep (RTC memory; a power cut loses
it). A known rest that reads as a load sets it, and one that reads as the car's usual draw
clears it; that takes six hours into a park with the board awake. A charger, or a reading
the rules refuse, leaves it as it was. Switching auto zero off clears it. A drive does not.

**The calibration date (bytes 24-27) does not move with an automatic zero or tempco.** It
stays the date of the last calibration by hand. Bytes 34-35 (the zero), byte 29 (its
temperature) and bytes 36-37 (the tempco) do change, several times a week.

⚠️ **The app that is released today takes an automatic zero for one made by hand.** Two of
its rules must change before a board runs this, in the same app release as the sleep
changes:

- `src/domain/socCharge.ts`, `chargeCalFromSnapshots`: a change of zero temperature starts
  a new "zeroed since" run. With ZERO_AUTO that happens every few days at least, so the
  count is banded as unzeroed up to the newest snapshot and as hand-zeroed after it. Neither
  is right. With ZERO_AUTO the offset is followed at every rest, and what the count cannot
  see is the car's standing draw: band it for a draw of unknown size (a healthy car is 20 to
  80 mA; 40 mA is 1.9 % of a 50 Ah battery a day) from the last voltage anchor, whatever the
  snapshots' zero temperatures did.
- `src/domain/diagnosticsView.ts`, `zeroCoversWindow`, and `configZeroed`: the board's date
  no longer says when the zero last changed. With ZERO_AUTO set, do not use it as proof that
  the zero covers a window.

The board does not say on the wire whether a standing draw was typed in. Treat it as
unknown unless the app sent `zero auto draw` itself.

What else the app should change:

- **With ZERO_AUTO set, relabel "parked draw".** The figure from the park accumulators is
  now the draw above the car's usual. A healthy car reads about 0. Do not show "0 mA" as the
  car's total draw.
- **With REST_LOAD set, say so:** "Something is drawing about N mA more than usual while
  parked", with N from the resting park accumulator. This is the parasitic-drain warning.
- **Stop warning that the zero was never taken** once ZERO_AUTO or the existing zeroed bit
  is set. Show "zeroed automatically at rest" and the zero's temperature (byte 29). There is
  no date for it: bytes 24-27 are the last calibration by hand.
- **Offer the standing draw as a setting** in Developer Mode: one number in mA, sent as the
  console line `zero auto draw <mA>` through the remote console.
- `contractVectors.test.ts`: the existing Config rows do not change. Add one with all four
  bits set.

## 6. Commands

| command | what it does |
|---|---|
| `zero auto` | status: the quiet run, the last known rest, the zero, the fit |
| `zero auto on` / `off` | saved in flash; on by default |
| `zero auto tempco on` / `off` | apply the fitted tempco (on by default). Off still fits and reports it. |
| `zero auto draw <mA>` | the car's measured standing draw, 0 to 500. 0 means not measured. The rest reading takes the new figure at the next known rest, six hours into a park. |
| `zero auto restore` | put back the last zero taken by hand and its tempco, and switch auto zero off |
| `zero auto forget` | drop the fit's data. The tempco in use stays (`cal itc 0` clears it). |

They work on USB and through the app's remote console. `zero`, `zero force` and
`zero measure` are unchanged. A zero by hand that carries a temperature stamp is the
starting point: the automatic zero follows it by the rules of section 2. One with no stamp
is not (section 3). Either is saved before the first automatic one replaces it.

## 7. Checks on a car before merging

Only a board can show these.

1. Flash, then `zero auto`. It should say ON and "no window yet".
2. Park for 7 hours with the phone away. The log should show `Zero: set at rest`, `cal`
   should say "zero from rest (auto)", and the current at rest should read within a few mA
   of 0.
3. After about a week, `zero auto` should show a trusted fit. On 733a it should be near
   -77 counts per degC, which it prints as 11 mA per degC. If it is far off, or never
   trusted, send the status text.
4. Measure the parked draw with a clamp meter more than an hour after switching off, and
   type `zero auto draw <mA>`.
5. With the zero established, leave an interior light on for a night. The log should say
   `a load, NOT absorbed`, and the reading should show the light's current.
6. Check the state of charge against the 12-hour resting readings over a week. The
   corrections at each anchor should be a few points, not ten or more.
7. With a battery charger connected overnight, `zero auto` should say the rest was refused
   ("held above a resting voltage") or that the engine was running or charging, and the
   zero should be unchanged in the morning.
8. `cal` before and after a week of automatic zeros: "calibrated at" must not have changed.

## 8. Where the numbers come from

- **6 hours:** asked for on 2026-12-28.
- **10 s bins:** the cadence of the rest log the dip filter was tuned on (`RestDespike.h`).
- **150 mA spread, middle 80 %:** 733a's parked wake-ups are 0.1 to 0.2 A for about 10 s, a
  few times an hour.
- **20 mA per degC:** about twice the tempco measured on the two boards (9.4 and 11.0).
- **572 mA band, 2 A ceiling:** `ZeroGuard.h`, unchanged.
- **60 mA gate, 5 mA minimum move, 5 mA per degC once the tempco is known, and the fit's
  limits:** set here. Nothing measured them.
- **13.0 V resting ceiling:** above the highest quiet voltage in the field data (12.986 V,
  `CurrentGuard.h`), and the figure `CrankGate.h` already refuses a "rest" at.

## 9. Found in review before merging (0.50.0)

Each of these was in 0.49.0 as first written. None had run on a board.

| what was wrong | what it would have done | now |
|---|---|---|
| The code asked for a positive current scale. On a board it is negative. | No window was ever usable, so no zero was ever taken. The feature did nothing, and said it was on. | Sizes use the scale's magnitude and directions its sign. Every test runs with both signs. |
| A rest that read higher was always taken. | A maintainer under 13.2 V was taken into the zero. Unplugged, the rest read low and was called a load for good. | No first zero and no step up past the gate at 13.0 V or more. |
| An automatic zero dated the calibration. | The released app reads that date as the latest the voltage gain can have changed, so every resting reading became "before the voltage was calibrated". On a clock not synced since the boot it wrote 0 over a hand calibration's date. | The date is the last calibration by hand. An automatic zero or tempco does not touch it. |
| REST_LOAD lived in RAM. | A drain flagged at hour 6 of a park was forgotten at the first sleep wake, and never set again. | Kept in RTC memory through a reset and a sleep. |
| A rest was judged with today's standing draw, whatever draw the zero was stored with. | Correcting `zero auto draw 440` to `40` read as 400 mA of drain at every rest from then on, never cleared, and counted. | Judged with the draw the zero was stored with (kept in NVS, key `zd`). A change of 5 mA or more is written in at the next known rest. A change that would carry the zero out of the offset band in one step is refused. |
| `zero auto restore` put the hand zero's temperature stamp back as it was kept. | After a `cal temp` change in between, the drift correction was off by the tempco times that change. | The offset in force is kept with the stamp (key `mzo`) and the stamp is moved by the difference. |
| At known rest ALL that the count had integrated was taken back. | A real load inside a calm window was erased with the offset: a module drawing 3 A for 20 s every ten minutes is 2.4 Ah a day. | Only the baseline (the median of the window's counted current) is taken back. |
| ...including what the count's 0-100 % limit had discarded. | Anchored at 100 % with a rest reading of +0.2 A, the count fell to 97.8 % at the first known rest with nothing having left the battery. | The discarded part is tallied (`soc::Tracker::clampLostPts`) and left out. |

