# Failed-start prediction: a temperature x Rin x Imax table with recency

> **STATUS: scoped/designed, not implemented.** No firmware, app or database change.
> Written 2026-10-27 (overnight job 20261027-231714-ed7a) against firmware `main` 97143b7
> (0.39.0) and app `origin/main` 10e0ad8. Chris's requests #7, #8, #9.
> **Validation (req #9) is blocked on hardware Chris does not have yet: a reference
> AGM battery.** See section 8.

## TL;DR

- **The question to answer:** "If raw (not temperature-normalised) Rin was X mOhm at
  Y degC, will this battery hold the voltage needed to start this car?"
- **The table:** a per-battery **condition table** of cranks, keyed by
  **temperature bin** and admitted only at **SOC > 70 %**. Each cell holds raw Rin,
  the dip current, the starter-circuit resistance and v_min, plus **recency-weighted
  statistics** with a 60-day half-life.
- **The prediction:**
  - Model the crank as the battery's Thevenin source against the **starter circuit's
    own resistance**, both learnt per temperature:
    `V_min = V_rest x R_ext / (R_batt + R_ext)`.
  - Compare against a **per-vehicle start floor** learnt from that car's own good and
    failed starts.
  - This replaces the CDR's `willStart()`, which assumes a fixed crank current.
    `est::willStart()` exists in `src/Estimate.h:373` and is host-tested, but **nothing
    in the firmware or app calls it.**
- **Where it lives:** **cloud-first.**
  - Derived from the `crank_events` rows the app already syncs, computed in the app,
    optionally materialised in Supabase.
  - **Not firmware NVS for now:** the 4 MB build was 52 B under its 90 % flash ceiling at 0.39.0, but open PRs #42 (+508 B over) and #43 (+3,220 B over) each exceed it alone, and both together would be ~3,780 B over; and
    the table is only worth having after months of data.
- **The data problem is the headline, and it is honest bad news:**
  - The fleet's best-populated board (733a) has **105 cranks, 103 with a
    temperature, every one between 19.6 and 67.2 degC of BOARD temperature**.
  - **Only 4 are capture revision 4** (0.34.0+, the current temperature source), and
    **only 1 carries `REST_8H`.**
  - The cells that matter for a failed start (cold) are **empty**, and will stay
    empty until a winter has passed on 0.34+ firmware.
  - Until then, prediction at cold temperatures is an **extrapolation**. That is what
    req #8's de-normalised EMA is for, and it must be labelled as such.
- **On req #8 and the Rin/SOH job's normalisation decision:** keep `tempFactor()` **as a
  function** whatever is decided about the stored EMA. This design needs it only as
  the **labelled fallback** for cold cells the table has not seen yet. If the EMA
  itself stops being normalised, it is no longer a valid input at any one
  temperature, and the table replaces it rather than complementing it. Section 6.

---

## 1. What the data on hand actually is

From `bb-read` of `crank_events`, 2026-10-27, read-only:

| Device | Cranks | With temp | temp_c range | Notes |
|---|---|---|---|---|
| 441d644f733a | 105 | 103 | 19.6 - 67.2 | Lukesmobile; capture revs 1-4, **4 at rev 4**, **1 with REST_8H**, 6 with NO_START |
| 441d644f7402 | 10 | 10 | 29.4 - 39.1 | |
| others | 1 each | | | phantom / test boards |
| aabbcc010203 | 200 | | | **the simulator, excluded** |

733a, raw r_int by board-temperature bin (r_int in 3-100 mOhm, all capture revs pooled,
**illustration only, not evidence**):

| Board temp | n | r_int median | v_min median | i_peak median |
|---|---|---|---|---|
| 15-25 C | 20 | 5.45 mOhm | 8.00 V | -834 A |
| 25-35 C | 14 | 5.38 | 7.94 | -841 |
| 35-45 C | 32 | 5.28 | 8.12 | -849 |
| 45-55 C | 24 | 5.11 | 8.30 | -844 |
| 55-65 C | 11 | 5.12 | 8.32 | -844 |

What this shows:

- **The temperature is the board's, not the battery's.**
  - The P3T1755 sits on the PCB in the engine bay.
  - After a drive it reads 50-67 degC, while the battery's electrolyte lags far
    behind.
  - A crank after an overnight soak (`REST_8H`) is the only one where board
    temperature approximates battery temperature.
  - **The table must key on temperature only for cranks where that proxy holds**
    (section 3).
- **Raw r_int moves ~6 % across 20-60 degC of board temperature.** `tempFactor()`
  predicts 1.04 / 0.95, about 9.5 %, over the same range. Pooled revisions,
  board-temperature confusion and one battery make that unanswerable either way.
  **Nothing in the fleet data tests tempFactor's cold side** (1.2x at 0 C, 1.55x at
  -20 C), which is the side that decides a failed start.
- **The starter circuit is a stable, measurable resistance.**
  - `R_ext = v_min / |i_at_vmin|` on 733a: **median 9.64 mOhm** (range 8.93-10.18,
    n = 99).
  - Against `R_batt` ~5.4 mOhm, `V_rest x R_ext / (R_batt + R_ext)` = 12.47 x 9.64 /
    15.04 = **7.99 V**, the observed v_min (computed).
  - This two-resistance model reproduces the data. The fixed-current `willStart()`
    model does not account for a weaker battery drawing *less* current.

---

## 2. The prediction model

```
        R_batt(T)          R_ext(T)  (starter + cables + contacts, at stall/inrush)
 V_rest ---/\/\/---+------/\/\/---+
                   |              |
                 V_min           GND

 I_dip  = V_rest / (R_batt + R_ext)
 V_min  = V_rest * R_ext / (R_batt + R_ext)
```

- **`V_rest(T, SOC)`:**
  - `est::ocvFromSoc(SOC, chem, T)` for "tomorrow morning" (a predicted state); or
  - the latest rested OCV for "right now".
  - The chemistry row's caveats apply (doc 02).
- **`R_batt(T)`:** the battery's **raw** dip resistance at T. This is the table's main
  output: `crank::dipResistance` = (v_rest - v_min) / (I_dip - I_pre).
- **`R_ext(T)`:** v_min / |I_dip|, also per temperature. Cold oil and a cold starter
  raise the torque the starter needs. At the inrush (stall) instant the motor is a
  resistance, but colder copper is *lower* resistance. Net direction: an empirical
  question, which is why it is learnt, not assumed.
- **Why the inrush trough and not the plateau:**
  - The trough is where an ECU browns out and resets mid-crank. That failure mode
    looks like "cranks but won't start".
  - The **plateau** (150-400 ms, `crank::plateauResistance`, `r_plateau`) decides
    whether the starter turns fast enough.
  - Both should be predicted. **`r_plateau` is stored on flash but is NOT on the wire
    and NOT in the cloud** (CrankRecord.h: "the 64-byte record has no spare byte").
  - The plateau prediction therefore needs either a wire change or a bulk-export path.
    Phase 2, section 7.

### Decision logic

| Output | Rule | Shown as |
|---|---|---|
| **OK** | predicted `V_min >= V_floor + margin` AND predicted at an interpolated (populated) temperature | "Should start" with the predicted Vmin range |
| **Marginal** | `V_floor <= V_min_pred < V_floor + margin`, OR the prediction is an extrapolation (section 6) | "May struggle at X degC" |
| **At risk** | `V_min_pred < V_floor` | "Likely to fail to start below X degC": an alert kind, `start_risk` |
| **Unknown** | fewer than `n_min` effective cranks in total, or no temperature, or uncommissioned | "Not enough starts yet (N of M)" |

- **`V_floor`: the per-vehicle minimum that still started**
  - Defined as the lowest `v_min` among the vehicle's **kept, started** cranks (gate
    passed, `NO_START` clear, `t_catch_ms > 0`), minus a small allowance.
  - Raised to the highest `v_min` of any **genuine** NO_START record if one sits above
    it.
  - Default until learnt: **7.2 V**, the SAE J537 CCA endpoint, labelled as a default,
    not a measured property of this car.
  - 9.6 V is a load-*test* pass line (half-CCA, 15 s, ~21 degC), not a crank-trough
    floor. 733a starts at ~8.0 V, and the fleet minimum v_min is 7.65 V.
- **`margin`:** the prediction's own uncertainty (section 4), not a constant.
- **Accuracy needs a real failure, and SOC > 70 % rarely produces one.**
  - Chris's spec keys the table at SOC > 70 %, which matches `kSohMinSocPct`, so the
    resistance is not confounded by low charge.
  - But failed starts mostly happen at **low** SOC, and R_batt rises as SOC falls.
  - The model therefore predicts "would this battery start **if charged**" honestly.
  - Predicting a low-SOC morning needs an SOC correction to R_batt. It is **out of
    scope here and flagged as the next model step.** It must not be guessed into the
    > 70 % table.

---

## 3. Table schema

**One row per (battery, temperature bin, capture revision family).** Bins are 5 degC,
from -30 to +70.

| Field | Type | Meaning |
|---|---|---|
| `battery_id` | uuid | the commissioned battery; a swap / re-commission starts a new table, as `rintrend::recommission` does for the Rin baseline |
| `device_id` | text | the board that measured it |
| `temp_bin_c` | int | lower edge of the 5 degC bin |
| `temp_source` | enum | `soak` (`REST_8H` set: board ~ battery temperature) or `warm` (not soaked: board temperature, battery cooler). **Kept separate; only `soak` rows answer a cold-morning question** |
| `capture_family` | int | `kCaptureRev` group. Rev 4 (0.34.0+) is the current temperature source. **Rows from different revisions are never pooled**, per CLAUDE.md's capture-rev rule |
| `n` | int | cranks admitted |
| `n_eff` | real | the recency-weighted count, sum of w_i |
| `r_batt_raw_mohm` | real | weighted median of raw r_int |
| `r_batt_mad_mohm` | real | weighted MAD, the spread |
| `r_ext_mohm`, `r_ext_mad_mohm` | real | weighted median and MAD of v_min / \|i_at_vmin\| |
| `i_dip_a` | real | weighted median of \|i_at_vmin\|, for display; **derived, not an input**: the model computes I from the resistances |
| `i_peak_a` | real | weighted median of the peak draw ("Imax" in the request) |
| `v_rest_v`, `v_min_v` | real | weighted medians |
| `soc_pct_mean` | real | the SOC the admitted cranks had (all > 70 %) |
| `first_epoch`, `last_epoch` | bigint | the oldest and newest crank in the cell |
| `updated_at` | timestamptz | |

### Admission (fail closed, reusing the existing gates)

A crank is admitted only if all of these hold:

- `est::sohGate(...) == Ok`. That gives:
  - finite r_int;
  - no clip, rest-uncertain, no-start or samples-lost flag;
  - `TEMP_VALID`;
  - v_rest >= 11.0 V;
  - SOC > 70 % from `socFromOcv`;
  - commissioned.
- **Except `Cold`:** the gate refuses <= 0 degC outright, and this table *needs*
  cold cranks. Admit them here, still requiring TEMP_VALID and a finite r_int.
  This is the one deliberate divergence from the SOH gate, and it is the same
  product question `Estimate.h` already records ("which cold-crank rule is right is
  a product decision").
- `crank::gate` kept it (`kMinCrankAmps`, `kMaxCrankRestV`, `kMinCrankVminV`,
  ChargeNotDraw).
- **Re-cranks within 120 s of a previous crank are excluded.** The battery is still
  recovering, and `RinTrend.h`'s note on loaded re-cranks applies.

### Recency ("age") weighting

```
w_i = 0.5 ^ (age_days_i / H)      H = 60 days (half-life)
```

- **Why decay at all:** the battery ages, so a cell populated last winter describes a
  younger battery. Without decay, an old cold cell would vouch for a battery that has
  since lost 20 % of its CCA.
- **Why 60 days:** it is long enough that one winter's cold cells still count the
  following month, and short enough that last winter's are at ~1/16 weight a year
  later. It is a design starting point to tune against data, **not a derived
  constant**.
- **Ageing a stale cold cell forward:**
  - The table tracks the battery's overall resistance drift from its warm, populated
    cells, which are refreshed weekly.
  - A cold cell's value is scaled by that drift since its `last_epoch`:
    `r_cold_now = r_cold_then x (r_warm_now / r_warm_then)`, both warm values from
    the same `temp_source`.
  - This is labelled "aged forward" in the output and widens the margin.
- **Thresholds:** a cell is **populated** when `n_eff >= 3`, **stale** when
  `n_eff < 1`. A stale cell is used only as an aged-forward extrapolation.

---

## 4. Uncertainty and the margin

- **Propagation:** the predicted V_min's spread comes from the R_batt and R_ext MADs
  through the model's partial derivatives, plus the interpolation or extrapolation
  term, plus the V_rest uncertainty (the existing qualifier's ocv-band).
- **Display:** the app's qualifier (`src/domain/qualifier.ts`) already carries ranges
  and tiers. The prediction is a new qualified quantity, `start_vmin_volts`, so it is
  shown with its range and tier like every other figure.
  - An extrapolated prediction can never be tier `confirmed` or `good`.
  - The tier sentence names the coldest temperature actually seen.

---

## 5. Where it lives and how it is populated

| Option | Pros | Cons | Verdict |
|---|---|---|---|
| **App-computed from synced `crank_events`** (the app already holds every crank locally and in Supabase) | no firmware flash; one TypeScript implementation; the app already has the gates (`crankAdmission.ts`), qualifier and alert pipeline | prediction available only in the app | **Phase 1** |
| Supabase materialised table (`crank_conditions`), refreshed by the app's sync or an edge function | the same table across a user's phones and shared vehicles; input to server-side push (doc 03 stage 2) | a live migration (Chris); per-row provenance gaps (W1-012) | **Phase 2**, alongside push |
| Firmware NVS | the board could light a "start risk" LED with no phone | 20 bins x 2 sources x ~32 B ~ 1.3 KB NVS, fine, but **the 4 MB image was 52 B under its 90 % ceiling at 0.39.0, and is over it if either open PR merges: #42 alone 508 B over, #43 alone 3,220 B over, both ~3,780 B over**; and the decision logic would be duplicated in C++ and TS (another contract to keep in sync) | **Not now.** Revisit only for wifi16, after phase 1 is validated |

### Cloud inputs that already exist

- `crank_events`: `v_rest`, `v_min`, `i_peak`, `r_int`, `temp_c`, `flags` (REST_8H,
  NO_START, TEMP_VALID, capture rev in bits 8-11), `capture_rev`, `epoch_s`,
  `battery_id`.
- `i_at_vmin` is present: the bb-read above returned it.

### Missing for phase 2

- `r_plateau` (not on the wire).
- A per-crank `t_catch_ms`, if it is not already synced. Check the app's decoder
  before relying on it.

### Population is slow by nature

- One battery yields roughly 1-3 qualifying cranks a day, and REST_8H soak cranks
  about one per day per car, at the morning start.
- Each temperature bin fills only in the weather that produces it. A full -10 to
  +35 degC table needs **a full year** of 0.34+ firmware on the car.
- The app should show coverage ("seen: 18-38 degC soak; nothing below 18 degC yet")
  rather than imply a complete model.

---

## 6. Req #8: also de-normalise the 25 degC Rin EMA to current ambient?

**Yes, as the labelled fallback, and only as that.**

- **The fallback:** for a target temperature T with no populated soak cell,
  `R_batt(T) ~= R25_EMA x tempFactor(T)` (`Estimate.h:189`, the CDR's piecewise-
  linear curve: 1.55 at -20 C, 1.20 at 0 C, 1.00 at 25 C, 0.95 at 60 C).
- **Tier:** that prediction is tagged `extrapolated-tempFactor` and capped at tier
  `estimated` or below, because the cold side of tempFactor is the CDR's four points,
  unvalidated against any fleet crank.
- **Once real cells exist:**
  - **Interpolate between real cells, never through tempFactor.**
  - When T is outside every populated cell, anchor on the **nearest** real cell and
    apply tempFactor's *ratio* from that cell's temperature to T:
    `R(T) = R(T_near) x tempFactor(T) / tempFactor(T_near)`.
  - That uses the curve only for the gap it must cover.
- **Self-checking tempFactor:** every new cold cell is a test of it. Log the
  residual `r_cell / (R25_EMA x tempFactor(T_cell))`. That residual is the data that
  can eventually replace the CDR curve.
- **Note:** **no Arrhenius model exists anywhere in this codebase.** The only
  temperature-resistance relation is `tempFactor`. The app's research doc mentions
  Arrhenius-weighted *ageing* means, which is a different quantity, and none is
  implemented.

### Interaction with the parallel Rin/SOH job's "Decision needed"

- **Status:** that job had **not opened a PR** when this was written. Its worktree
  shows in-progress edits to `Estimate.h`, `RinTrend.h` and `SocStore.cpp`, so this
  reasons from the brief.
- **Its edits observed so far:**
  - a 0.05 / 0.95 EMA (`kR0NewWeight`);
  - a linear SOH `100 x (2 - R25 / R_new)`;
  - a `kJumpMaxTempDeltaC = 10` gate that judges a Rin step only between readings
    within 10 degC of the baseline.
- **How each possible decision lands here:**

  | Rin/SOH decision | Effect on this design |
  |---|---|
  | **Keep normalisation** (the EMA stays R25) | The fallback above works as written |
  | **Remove normalisation from the EMA** (the EMA averages raw r_int at whatever temperatures occurred) | The EMA is then **not a valid input at any single temperature**: it is a weather-weighted mixture. **Do not de-normalise it** (there is nothing to undo). The fallback becomes "nearest real cell x tempFactor ratio" only, and with no cell at all, **Unknown**, not a guess. This design does not depend on the EMA in that case; the table replaces it |
  | **Remove `tempFactor()` from the codebase entirely** | It is needed here only as the labelled extrapolation ratio. **Recommend keeping the function** (pure, host-tested, `sohReference.ts` mirrors it) even if no published estimator calls it. Otherwise cold-side prediction is "Unknown" until a winter's data exists |

- **Recommendation to that job:** decide normalisation **for the EMA**, and keep
  `tempFactor()` **as a function** either way.
- **A caveat its 10 degC temperature-apart gate inherits:** crank `temp_c` is **board
  temperature**. Within 10 degC of board temperature, a soak start and a warm restart
  can still be compared, and a warm restart's battery is cooler than its board
  reading. Splitting by `REST_8H` (soak vs warm) is a cheaper, more physical guard.

---

## 7. Implementation phases (when this is picked up)

1. **Phase 1, app only (~3-5 days):**
   - a pure `startPrediction.ts`: admission, binning, weighting, model, decision;
   - golden fixtures built from 733a's real cranks, in-sample only and labelled so;
   - a "Start readiness" card with coverage, range and tier;
   - an alert kind `start_risk` (warn) that fires only on a non-extrapolated
     At-risk.
2. **Phase 2:**
   - the `crank_conditions` Supabase table (live migration: Chris);
   - server-side evaluation for push (doc 03 stage 2);
   - put `r_plateau` on the wire, needing a wire-contract change in both repos (a
     record-size bump or a bulk field), for the plateau prediction.
3. **Phase 3 (optional):** on-device, wifi16 only, after phase 1's accuracy is known.

None of this changes `kCaptureRev`: it reads crank records and does not change what
they measure.

---

## 8. Validation (req #9): BLOCKED ON HARDWARE

**Chris wants this prediction's accuracy validated against a reference AGM battery.
He does not have one yet. Until he does, the accuracy of this design is UNKNOWN and
must be presented that way: not inferred from in-sample fits to 733a, and not
skipped.**

The protocol, once the battery exists:

1. Commission it as AGM. The OCV row's own caveats are in doc 02. That AGM row is a
   rule-of-thumb line, which is a second reason to validate on this battery.
2. Measure its R_batt across temperature on a crank simulator or a real starter on
   the bench:
   - a calibrated load at ~CCA/2 for 3 s, at **3+ battery temperatures** (room,
     fridge ~4 degC, freezer ~-15 degC soaked >= 12 h);
   - battery temperature measured **on the case** with the reference thermometer
     `cal temp` already uses, not the board's sensor.
3. For each temperature, **predict V_min before the test**, then compare against the
   measured trough. The acceptance criterion is to be set by Chris; a starting
   proposal is |error| <= 0.3 V at every temperature, and no At-risk/OK
   misclassification at the vehicle's V_floor.
4. Test the tempFactor fallback directly: populate only the room-temperature cell,
   predict the cold cells through tempFactor, then compare. This is the one
   experiment that says whether req #8's fallback is fit for purpose.
5. Repeat at SOC ~60 % and ~40 % to size the SOC correction that section 2 defers.

**The board's own `temp_c` cannot stand in for the battery temperature in this
experiment** (section 1). Until a board measures battery temperature directly (a
probe on the case; a hardware change), the field table's temperature axis is board
temperature at soak, and the validation step measures how good that proxy is.
