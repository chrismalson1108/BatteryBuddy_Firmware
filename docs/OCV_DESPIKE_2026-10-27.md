# Rest-curve dip removal and the 2-10 h OCV projection (0.40.0), against real data

2026-10-27. Code: `src/RestDespike.h`, `src/OcvWindows.h`. Synthetic tests:
`test/restdespike_vectors.cpp` and the 0.40.0 block of `test/ocvwindows_vectors.cpp`.
Real-data replay: `scripts/ocv_replay/` (below). **NOT FLASHED.**

## 1. Was spike removal implemented before this? No.

Before 0.40.0 `ocvw::Windows::add()` summed every conversion into the three window
accumulators. There was no per-sample outlier test. What did exist judges the
**fitted curve as a whole**, after the window means are formed:

- `Windows::looksLikeRelaxation()`: the first step is at least 4 mV
  (`kMinFirstStepV`), the curve is monotonic, `k = d2/d1 < 0.70`
  (`kMaxDecayRatio`), and the asymptote lies beyond V2;
- `evaluate()`'s settled branch: same sign, `|d2| <= |d1| + 0.5 mV`
  (`kSettledGrowthV`);
- the 10.5-13.5 V band on the raw formula.

These checks refuse an implausible curve. They cannot find one bad sample inside a good
curve, remove it, or fill the gap. All of them are unchanged in 0.40.0.

## 2. What 0.40.0 adds

### Dip removal (`src/RestDespike.h`, ahead of every window)

1. The stream is averaged into **10 s bins** on the rest clock (`kBinMs`).
2. A straight line through the last **6 accepted bins** (`kTrendBins`, one minute)
   is projected to the new bin. A bin more than **0.04 % of the trend** away from
   that line is an excursion (`kDipFrac`, about 5.0 mV at 12.6 V).
3. If the curve **returns to the trend within 3 bins** (`kMaxRunBins`, 30 s), the
   excursion was a dip (or a spike). Each held bin is replaced by the straight line
   between the accepted bin before it and the returning bin after it, and keeps its
   sample count.
4. If the curve does not return, the excursion is a **real change** (a step, a load
   that stays on, a bend). It is kept exactly as measured, and the trend restarts from it.
5. If more than **10 % of a window's samples** were replaced (`kMaxReplacedPct`),
   that window uses its raw mean. The filter is then choosing between two levels,
   not removing dips (see 7402 below).

Current is not consulted, per Chris's instruction. A board-side rest already ends
at 0.5 A (`CarState restingAmps`), so the filter only ever sees loads below that.

Why these values:

- On the three 733a rests with no dips, consecutive 10 s rows after the settle
  differ by at most 1 mV.
- The one-minute trend line misses the next row by at most 1.2 mV (99th
  percentile), which is the log's own 1 mV quantisation.
- 5 mV is four times that. The real dips are 6-11 mV.
- A percentage, because the instruction asked for an error-% and it scales with
  the pack.

### The 2-10 h projection (`Method::Projected12h = 4`)

The CDR's three windows (5-25 / 25-45 / 45-65 min) become **horizon 0** of a set
of six. Each horizon H uses the same three equal windows in the same proportions:
a settle of H/13, then windows of 4H/13 each. The horizons are 65 min, 2 h, 4 h,
6 h, 8 h and 10 h; 12 h is the measurement itself (`TrueRested`). All six
accumulate from the start of the rest.

Each horizon from 2 h on is **projected to the 12-hour reading**, using the same
geometric model the CDR formula assumes:

    V(12 h) = V2 + d2 * k (1 - k^n) / (1 - k),   k = d2/d1,
    n = (12 h - centre of W2) / window width   (16.75, 7, 3.75, 2.125, 1.15)

It predicts V(12 h), not the asymptote, because on 733a the battery is still
falling at 12 h under its 100-300 mA parasitic draw. The asymptote with no draw
sits 10-45 mV under what the board reads at 12 h, and "rested" on this board
*means* the 12-hour reading.

The projection is refused when:

- the windows are not monotonic;
- the steps grow (k > `kMaxProjRatio` = 1.02);
- the result is outside the 10.5-13.5 V band.

`kMaxDecayRatio` (0.70) is **not** applied to the projection. The cap exists
because the formula's travel d2·k/(1-k) is unbounded as k → 1, whereas the
finite sum is at most about n·|d2|. With the board's time-weighted windows,
733a's real rests run k = 0.74-0.88 from 4 h on, so the 0.70 cap would refuse
all of them. **The 65-minute CDR fit keeps 0.70; nothing about it changed.**

**Uncertainty:** ±(|V(12 h) - V2| + 2 mV). This is the modelled part of the
answer plus a floor, and it shrinks as the horizon grows (§4).

⚠️ **The projection is not published in this build** (`ocvw::kPublishProjection = false`).

- **Why:** the app writes every `lastOcv*` reading into `ocv_readings` with its
  `rested_s` and no method column. It then seeds SOC from any row with
  `rested_s >= 4 h` as "measured at rest" (`store.ts`, `SETTLED_REST_S`). A
  projection published there would be stored and used as a measurement.
- **What the board does meanwhile:** it computes every horizon and prints
  `OCV: 12h projection (not published) <V> V +/- <mV> mV from <min> min; dips removed <n>`.
  The wire, NVS and anchor see exactly what 0.39.0 would, plus the dip filter.
- **What turns it on:** the app decodes method 4 and records the method. Flip the
  flag in that same change.
- **Once enabled:** the latest horizon that projects wins and replaces the
  65-minute result. V0-V2 and `extrapolated` stay the CDR's 65-minute windows and
  fit for every method, because the app reruns the CDR formula on them. The
  horizon's own windows are not on the wire.

**Anchoring is unchanged** (`est::ocvAnchorDecision`). `Projected12h` is a
prediction, so it gets kind `Rested65` and anchors only an unanchored counter.
`ocvanchor_vectors` pins this.

## 3. The real data

The source is `ocv_readings` rows with `rested_s = 43200` (7 rows, 2 devices) and
the `samples` rows behind each, read-only via `bb-read`. Logged rows are 10 s for
the first ~70 minutes and 60 s after that, with 1 mV resolution.

- A rest starts after the last row with |I| ≥ 0.5 A (the board's own `restingAmps`),
  V > 13 V, or V < 10 V.
- Each row is fed through the **real** `src/OcvWindows.h`, weighted by its seconds
  to the next row (the board's windows are time-weighted). Each row sits in its own
  10 s bin.
- "Old" is the same code with `setDespike(false)`.
- `replay_main.cpp` runs origin/main's header on the same rests and gives the same
  65-minute results as "old".

**7402 (2026-09-26) is not a 12-hour rest by the current rules.** Its log shows the
engine running until 6.2 h before its "12 h" reading, and a 0.7 A load at 1.99 h
before it. Today's board ends a rest at 0.5 A, so it would never have reached
12 h. That reading came from pre-0.28 firmware. The rest is shown in the table,
but it is excluded from every accuracy figure. It is also the rest whose 27 mV
two-level noise the 10 % fallback was built for.

### Per rest

Error = estimate − the 12-hour reading (`ocv_readings.volts`), in mV.
"Old / new" means without / with dip removal. ±U is the stated uncertainty with
dip removal on. ✓ = closer with removal, ✗ = further, = = same.

| rest (device, 12 h epoch) | rest per log | bins removed | max % of a window | 2h old / new / ±U | 4h old / new / ±U | 6h old / new / ±U | 8h old / new / ±U | 10h old / new / ±U |
|---|---|---|---|---|---|---|---|---|
| 7402 1790406494 | 1.99 h | 113 (all fell back to raw: 11 windows) | 61.7 | — | — | — | — | — |
| 733a 1791044122 | 12.00 h | 3 | 1.4 | +1.7 / +2.3 ✗ / 76 | +14.7 / +14.1 ✓ / 35 | +14.0 / +13.8 ✓ / 19 | +9.1 / +9.1 = / 13 | +5.8 / +5.9 ✗ / 9 |
| 733a 1791662184 | 12.00 h | 0 | 0.0 | +12.4 / +12.4 = / 68 | -34.3 / -34.3 = / 85 | -48.0 / -48.0 = / 73 | -40.6 / -40.6 = / 45 | -24.5 / -24.5 = / 19 |
| 733a 1791831761 | 12.00 h | 24 | 5.5 | — / — / — | +3.8 / +12.1 ✗ / 42 | -8.5 / -6.0 ✓ / 45 | -4.8 / -4.9 ✗ / 32 | -2.1 / -2.0 ✓ / 19 |
| 733a 1791928966 | 12.00 h | 0 | 0.0 | +6.5 / +6.5 = / 37 | -11.6 / -11.6 = / 40 | -17.8 / -17.8 = / 34 | -14.3 / -14.3 = / 21 | -6.1 / -6.1 = / 8 |
| 733a 1792100027 | 12.00 h | 0 | 0.0 | +32.4 / +32.4 = / 37 | -11.3 / -11.3 = / 61 | -21.1 / -21.1 = / 54 | -18.8 / -18.8 = / 37 | -10.7 / -10.7 = / 19 |
| 733a 1792429999 | 12.00 h | 17 | 4.2 | +38.9 / +34.9 ✓ / 73 | +13.3 / +8.9 ✓ / 75 | +0.9 / -1.5 ✗ / 64 | -8.2 / -8.1 ✓ / 51 | -6.7 / -6.9 ✗ / 32 |

The **65-minute CDR result** is the same with and without dip removal on every
rest:

- **7402:** SettledTerminal, 12.1448 V (+12.9 mV against a reading the current
  firmware would not have made).
- **All six 733a rests:** nothing. Every one is refused because its steps grow
  after a drive (k > 0.70), as `kMaxDecayRatio`'s comment already records.

**Before this change, the board published nothing on these six rests until 12 h.**

### By horizon (the six clean rests)

| horizon | projections | mean abs err, no filter | mean abs err, filter | median ±U | inside ±U | terminal voltage at that hour, mean abs err |
|---|---|---|---|---|---|---|
| 2 h | 5 of 6 | 18.4 mV | 17.7 mV | 68 mV | 5 of 5 | 69.4 mV |
| 4 h | 6 of 6 | 14.8 mV | 15.4 mV | 51 mV | 6 of 6 | 44.3 mV |
| 6 h | 6 of 6 | 18.4 mV | 18.0 mV | 50 mV | 6 of 6 | 24.7 mV |
| 8 h | 6 of 6 | 16.0 mV | 16.0 mV | 34 mV | 6 of 6 | 12.6 mV |
| 10 h | 6 of 6 | 9.3 mV | 9.3 mV | 19 mV | 5 of 6 | 6.6 mV |

The last column is a baseline: the time-weighted terminal voltage over the last
10 minutes before that hour, taken as the 12-hour value.

## 4. What this shows, honestly

**Dip removal did not measurably improve accuracy on this fleet's real rests.**

- It removed real dips: 3, 24 and 17 bins on three rests, 0 on the other three.
  They are single -6 to -11 mV rows that return immediately, logged with
  -0.1..-0.2 A, so most likely brief wake-ups of something on the car.
- The change in error is under ±1 mV at most horizons, mixed in sign.
- The one large move is **8.3 mV worse** at 4 h on 10-12. That rest has the most
  dips (24 bins, 5.5 % of one window), and the 4 h projection's n = 7 amplifies a
  few tenths of a millivolt of change in the window means.
- Dips this size, in windows of 120-1,100 samples, move a window mean by well
  under a millivolt. The filter is a **safety net** for a rest with a large or
  frequent dip, not an accuracy gain on these curves.
- The 10 % fallback is what stops it doing harm on noisy data. Without the
  fallback, 7402's two-level noise would have been "despiked" into a +20 mV bias.
- At the board's loop rate (hundreds of conversions per 10 s bin) the dips may
  look different from the 60 s log. A long wake-up (over 30 s) is kept, not removed.

**The projection is a real improvement over what the board had, but only up to 6 h.**

- At 2-6 h it is far better than the terminal voltage at that hour: 18 / 15 / 18 mV
  against 69 / 44 / 25 mV. The 65-minute fit, which is what the board had before,
  published nothing on any of these rests.
- At 8-10 h the plain terminal voltage is slightly better: 12.6 / 6.6 mV against
  16.0 / 9.4 mV.
  - Most of that gap is one rest, 1791662184. Its voltage rose 15 mV over the last
    3 hours with +0.1..0.2 A on the log (a charge from somewhere), which no
    relaxation model can foresee.
  - Without that rest, 8 h is 11.0 vs 13.7 mV and 10 h is 6.4 vs 5.9 mV: even.
- The projection is not biased one way. The terminal voltage always reads high.
- The stated uncertainty narrows: median 68 → 51 → 50 → 34 → 19 mV from 2 h to 10 h.
  It contained the error on 28 of 29 projections. The miss is the same rising rest
  at 10 h (-24.5 mV against ±18.7).

**The sample is thin.** These are six rests from one car (733a), in-sample, and
the thresholds were chosen looking at the same data. Treat the figures as
regression pins, not proof of accuracy.

## 5. Reproducing it

```bash
# read-only; needs bb-read on PATH
python3 -I scripts/ocv_replay/pull.py /tmp/rests.json          # ocv_readings rested_s=43200 + samples
python3 -I scripts/ocv_replay/export.py /tmp/rests.json /tmp/rests.csv
g++ -std=gnu++17 -O1 -I src scripts/ocv_replay/replay.cpp -o /tmp/replay && /tmp/replay /tmp/rests.csv > /tmp/replay_results.csv
python3 -I scripts/ocv_replay/summarize.py /tmp/replay_results.csv /tmp/rests.csv
g++ -std=gnu++17 -O1 -I src scripts/ocv_replay/dips.cpp -o /tmp/dips && /tmp/dips /tmp/rests.csv   # every replaced row
# origin/main for comparison (its OcvWindows.h and Estimate.h in a directory of their own):
#   g++ -std=gnu++17 -O1 -I <dir> scripts/ocv_replay/replay_main.cpp -o /tmp/rm && /tmp/rm /tmp/rests.csv
```

## 6. What only the board can show

- Whether the loop-rate stream has the dips the log shows, and how long they last.
  More than 30 s and they are kept, by design.
- The console prints `OCV: projected from <min> min, +/- <mV> mV; dips removed <n>`
  with each projection.
- How many readings a rest now publishes: up to 5 projections plus the 65-minute
  result plus 12 h. Each one is a RawState publish and one `ocvsnap` NVS write.
