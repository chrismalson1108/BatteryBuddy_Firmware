# BatteryBuddy algorithm pipeline: end-to-end flow chart (as of 2026-10-27)

> **STATUS: documentation only.** This page describes the pipeline as it stands on
> the night of 2026-10-27. It covers `main` (0.39.0), two open, unmerged firmware PRs
> (#42 and #43, both NOT FLASHED) and the design docs 01-04 in this directory (PR #41).
> No code changed with it.
>
> It was proofread against the code on these branches:
>
> | Source | Branch | Head |
> |---|---|---|
> | main | `main` | 97143b7 |
> | PR #42 | `cc/20261027-231702-4f12` | 59f1d1c |
> | PR #43 | `cc/20261027-231708-58b5` | 0f5691f |
> | PR #41 | `cc/20261027-231714-ed7a` | f6af519 |
>
> If any of those PRs changes before merge, re-check the boxes it touches.

## How to read the chart

Each box is tagged in its text **and** styled. Tagging the text means the status still
reads correctly in a black-and-white printout.

| Style | Tag in the box | Meaning |
|---|---|---|
| Solid grey | `EXISTING` | On `main` (0.39.0), unchanged tonight |
| Solid blue, thick border | `PR 42` / `PR 43` | Written and host-tested tonight, **unmerged, pending review, NOT FLASHED** |
| Dashed blue | `PR 43 - BUILT, NOT LIVE` | Code exists but is switched off (`ocvw::kPublishProjection = false`) |
| Dashed green | `DESIGN ONLY` | Scoped in docs 01-04, **not built** |
| Dashed orange | `ON HOLD` | Built or designed, but may be dropped (Chris's OCV correction, see D2) |
| Red hexagon | `DECISION` | An open question only Chris can answer |

Arrows show data flow: a value produced on the left or top is consumed on the right
or bottom. A dotted arrow means the input is optional, or the link is only proposed.

## 1. Full pipeline (written report / poster)

```mermaid
flowchart TB
  %% ---------- sensors ----------
  subgraph S0["Sensing (hardware)"]
    ADC["ADS131M02 - V and I sampled SIMULTANEOUSLY<br/>24-bit, 3906 SPS (256 µs) - EXISTING"]
    TMP["P3T1755 board temperature, I2C 0x48<br/>EXISTING"]
  end

  %% ---------- stage 1 ----------
  subgraph S1["1 - Crank capture"]
    CAP["Crank record: 8192 points at 256 µs<br/>977 pre-trigger buckets - EXISTING"]
    GATE["Crank gate: draw ≥ 50 A, V_rest ≤ 13 V,<br/>V_min ≥ 4 V, current into battery refused<br/>EXISTING"]
    RINT["r_int = (V_rest − V_min) / abs(I_at_Vmin − I_pre)<br/>one dip, dV/dI - EXISTING"]
    HS["64 µs capture (OSR 256), wifi16 first,<br/>after an SPI speed-up - DESIGN ONLY (doc 01)"]
  end

  %% ---------- stage 2 ----------
  subgraph S2["2 - Temperature handling"]
    TCLEAN["Median of 3 + stuck-sensor detector<br/>+ cal temp offset - EXISTING"]
    TF["tempFactor(): piecewise-linear table<br/>−20 °C 1.55x, 0 °C 1.20x, 25 °C 1.00x, 60 °C 0.95x<br/>R25 = r_int / factor - EXISTING, STILL USED FOR SOH"]
    D1{{"DECISION D1 (req 15): 'remove Arrhenius'<br/>No Arrhenius exists - the only candidate is tempFactor.<br/>(a) keep for SOH (recommended)  (b) remove  (c) replace<br/>PENDING CHRIS"}}
  end

  %% ---------- stage 3 ----------
  subgraph S3["3 - Rin filtering and SOH"]
    SGATE["SOH admission gate: no flags, temp valid,<br/>T > 0 °C, V_rest ≥ 11 V, SOC > 70 %, CCA set<br/>EXISTING"]
    WARM["Warm-up: first 20 readings after ANY seed<br/>averaged with weight 1/N - PR 42"]
    EMA["Rin EMA: 5 % new / 95 % old (was 25/75)<br/>persisted in NVS, SOH reads it - PR 42"]
    JUMP["Jump / drop alarm: ±20 % vs baseline,<br/>judged only within 10 °C of baseline temp<br/>RawState kRawRinJump - EXISTING, gate PR 42"]
    RNEW["New battery (swap): 20-reading mean frozen as<br/>this battery's R_new; no SOH while learning - PR 42"]
    SOH["SOH = clamp(100 x (2 − R25 / R_new), 0, 100)<br/>R_new = learned, else 2.268 / CCA - PR 42"]
  end

  %% ---------- stage 4 ----------
  subgraph S4["4 - Resting open-circuit voltage"]
    DESP["Dip removal on the rest curve: 10 s bins,<br/>> 0.04 % off trend and back within 30 s<br/>→ interpolated - PR 43 (safety net, no accuracy gain)"]
    W65["65-min CDR fit: windows 5-25 / 25-45 / 45-65 min<br/>refused unless it looks like a relaxation<br/>EXISTING"]
    T12["12 h true rest: measured, not estimated<br/>EXISTING"]
    PROJ["2 / 4 / 6 / 8 / 10 h projections to the 12 h reading<br/>console only - PR 43 - BUILT, NOT LIVE<br/>ON HOLD"]
    D2{{"DECISION D2: 'the OCV isn't a good idea here'<br/>Does it mean (a) the 2-10 h projection<br/>or (b) de-normalising R25 to ambient (req 8)?<br/>PENDING CHRIS"}}
  end

  %% ---------- stage 5/6 ----------
  subgraph S5["5 - State of charge"]
    CHEM["OCV → SOC table, 4 chemistry rows<br/>Flooded = BCI data; AGM / EFB / Gel = rules of thumb<br/>EXISTING - PARTIALLY REAL"]
    CHEMNEW["Sourced AGM / EFB / Gel rows, both repos together<br/>DESIGN ONLY (doc 02)"]
    ANCH["Anchor decision: 12 h anchors always (with temp);<br/>65-min result only an un-anchored counter - EXISTING"]
    CC["Coulomb counter + current plausibility guard<br/>EXISTING"]
    SOC["SOC %"]
  end

  %% ---------- stage 7 ----------
  subgraph S7["7 - Alarms, LED, notifications"]
    BLE["BLE GATT → app (Telemetry, RawState, cranks)<br/>EXISTING"]
    TIER["App: SOC / SOH confidence pill coloured on every tier<br/>estimated = amber; no colour by value - EXISTING, CONFIRMED"]
    LED["LED: 3 states - Fault red fast blink,<br/>Connected blue blink, Nominal solid green - EXISTING"]
    LEDNEW["LED: colour = class, blink count = which fault;<br/>temp-sensor fault stays green; fault mask on the wire<br/>DESIGN ONLY (doc 03)"]
    ALERTS["In-app alerts on the phone (Alerts tab only)<br/>EXISTING"]
    PUSH["Push notifications: expo-notifications installed,<br/>imported by nothing - NOT BUILT (doc 03)"]
  end

  %% ---------- stage 8 ----------
  subgraph S8["8 - Failed-start prediction"]
    FS["Per-battery temp-bin table of raw Rin, R_ext, I_max<br/>V_min = V_rest x R_ext / (R_batt + R_ext) vs learnt floor<br/>DESIGN ONLY (doc 04), cloud / app first"]
    DENORM["Cold fallback: R(T) = R25 x tempFactor(T)<br/>(req 8) - DESIGN ONLY, ON HOLD"]
    BLOCK["Validation BLOCKED: needs a reference AGM battery"]
  end

  %% ---------- flows ----------
  ADC --> CAP --> GATE --> RINT
  HS -.-> CAP
  TMP --> TCLEAN
  TCLEAN -->|crank temp_c| SGATE
  RINT --> SGATE --> TF
  D1 -.- TF
  TF -->|R25| WARM --> EMA
  EMA --> JUMP
  WARM --> RNEW
  EMA -->|R25| SOH
  RNEW -->|R_new| SOH
  TCLEAN -->|baseline temp| JUMP

  ADC -->|rest voltage| DESP --> W65
  DESP --> PROJ
  ADC -->|rest voltage| T12
  D2 -.- PROJ
  W65 --> CHEM
  T12 --> CHEM
  PROJ -.->|only if switched on| CHEM
  TCLEAN -->|OCV temp correction| CHEM
  CHEMNEW -.-> CHEM
  CHEM --> ANCH --> CC
  ADC -->|current| CC --> SOC
  CHEM -->|SOC of crank V_rest| SGATE

  SOC --> BLE
  SOH --> BLE
  JUMP --> BLE
  BLE --> TIER
  BLE --> ALERTS
  ALERTS -.-> PUSH
  LED -.-> LEDNEW

  RINT -.-> FS
  EMA -.-> DENORM
  TF -.-> DENORM
  D2 -.- DENORM
  DENORM -.-> FS
  FS -.- BLOCK

  %% ---------- styles ----------
  classDef existing fill:#eceff1,stroke:#546e7a,stroke-width:1px,color:#1b1b1b
  classDef tonight fill:#e3f2fd,stroke:#1565c0,stroke-width:3px,color:#0d1b2a
  classDef notlive fill:#e3f2fd,stroke:#1565c0,stroke-width:2px,stroke-dasharray:6 4,color:#0d1b2a
  classDef design fill:#f1f8e9,stroke:#2e7d32,stroke-width:2px,stroke-dasharray:6 4,color:#1b2a1b
  classDef hold fill:#fff3e0,stroke:#e65100,stroke-width:2px,stroke-dasharray:6 4,color:#2a1600
  classDef decision fill:#ffebee,stroke:#c62828,stroke-width:3px,color:#2a0000
  classDef blocked fill:#ffffff,stroke:#c62828,stroke-width:2px,stroke-dasharray:2 2,color:#c62828

  class ADC,TMP,CAP,GATE,RINT,TCLEAN,TF,SGATE,W65,T12,CHEM,ANCH,CC,SOC,BLE,TIER,LED,ALERTS,JUMP existing
  class WARM,EMA,RNEW,SOH,DESP tonight
  class PROJ hold
  class HS,CHEMNEW,LEDNEW,FS,PUSH design
  class DENORM hold
  class D1,D2 decision
  class BLOCK blocked
```

**Notes on the chart:**

- **`JUMP` is grey but says "gate PR 42".** The ±20 % jump alarm has existed since
  0.31.0. PR #42 adds only the 10 °C temperature gate to it.
- **`PROJ` is orange, not dashed-blue.** It is both "built, not live" (PR #43) and
  "on hold" (D2). The chart shows the stronger of the two warnings.
- **`CHEM --> SGATE`:** SOH admits a crank only when the battery was above 70 % SOC.
  The gate reads that SOC from the crank's own V_rest through the same OCV table
  (`est::sohGate` calls `socFromOcv`), not from the coulomb counter.

## 2. Slide version (one stage per box)

Use this one on a slide. It keeps the eight stages and the two decisions, and drops
the detail.

```mermaid
flowchart LR
  A["Sense<br/>V + I simultaneous, 256 µs<br/>board temperature"]:::existing
  B["1 Crank capture<br/>gate + r_int = dV/dI"]:::existing
  C["2 Temperature<br/>tempFactor → R25"]:::existing
  D["3 Rin filter<br/>20-reading warm-up, 5/95 EMA,<br/>10 °C-gated jump alarm"]:::tonight
  E["5 SOH<br/>100 x (2 − R25/R_new)"]:::tonight
  F["4 Rest OCV<br/>dip removal, 65 min fit, 12 h"]:::tonight
  G["6 OCV → SOC<br/>4 chemistries, Flooded real"]:::existing
  H["SOC<br/>coulomb count + anchors"]:::existing
  I["7 App + LED<br/>tier colours, 3-state LED"]:::existing
  J["8 Failed-start prediction"]:::design
  K["2-10 h OCV projection"]:::hold
  L["LED expansion + push"]:::design
  D1{{"D1: keep tempFactor?"}}:::decision
  D2{{"D2: which OCV to drop?"}}:::decision

  A --> B --> C --> D --> E --> I
  A --> F --> G --> H --> I
  F -.-> K
  D2 -.- K
  D1 -.- C
  D -.-> J
  I -.-> L

  classDef existing fill:#eceff1,stroke:#546e7a,stroke-width:1px,color:#1b1b1b
  classDef tonight fill:#e3f2fd,stroke:#1565c0,stroke-width:3px,color:#0d1b2a
  classDef design fill:#f1f8e9,stroke:#2e7d32,stroke-width:2px,stroke-dasharray:6 4,color:#1b2a1b
  classDef hold fill:#fff3e0,stroke:#e65100,stroke-width:2px,stroke-dasharray:6 4,color:#2a1600
  classDef decision fill:#ffebee,stroke:#c62828,stroke-width:3px,color:#2a0000
```

In the slide version, a blue box means *at least part of the stage* changed tonight in
an unmerged PR. Stage 4 is blue for the dip filter only; its projection half is the
orange box beside it.

---

## 3. Stage by stage

Each stage gives what it does, why, and its status in one sentence. The code references
are where to check it.

### Stage 1: Crank-event sampling

- **What it does:** The ADS131M02 converts battery voltage and current **at the same
  instant**, 3906 times a second (one pair every 256 µs). When a crank starts, the
  board keeps an 8192-point record (about 2.1 s), including 977 pre-trigger buckets
  from just before the starter engaged.
- **Gate:** Before a record counts as a crank, the gate requires:
  - a draw of at least 50 A out of the battery;
  - a resting voltage no higher than 13 V (the engine is not already running);
  - a minimum voltage of at least 4 V;
  - current flowing out of the battery, not in.
- **Measurement:** r_int is the dip's dV/dI: `(V_rest − V_min) / |I_at_Vmin − I_pre|`.
- **Why:** Simultaneous sampling is the engineering argument. Because V and I come from
  the same conversion, `R = dV/dI` is a real measurement of the battery's internal
  resistance, not an artefact of timing between two readings. The gate exists
  because, before it, seven of eight recorded "cranks" were false.
- **Status:** Existing and unchanged tonight. 64 µs capture is shown to be achievable
  with the current clock (doc 01), but is **not implemented**. It is limited by ESP32
  RAM and core-1 CPU, not by the ADC.
- **Code:** `src/CrankRecord.h` (`kAdcPeriodUs = 256`, `kWaveformPoints = 8192`,
  `kPreBuckets = 977`), `src/CrankGate.h`, `src/CrankAnalysis.h`.

### Stage 2: Temperature handling

- **What it does:**
  - **Reading:** The board temperature is the median of the last 3 good readings.
    A sensor whose reading has not moved for 30 min of engine running, or for 3 h, is
    treated as stuck and withheld. The calibration offset (`cal temp`) is added.
  - **Normalising:** Each crank's r_int is converted to an equivalent resistance at
    25 °C with `tempFactor()`, a **piecewise-linear table**:
    −20 °C 1.55x, 0 °C 1.20x, 25 °C 1.00x, 60 °C 0.95x, clamped outside. The result is
    `R25 = r_int / factor`.
- **Why:** Cold lead-acid shows a higher resistance at the same health. Without
  normalisation, a winter morning would condemn a sound battery.
- **Status:** Existing, **and still used for SOH tonight.** PR #42 left `tempFactor()`
  and `normaliseR0()` untouched.
  - **Decision D1 is open.** Chris asked to "remove the Arrhenius temperature
    normalization", but no Arrhenius equation exists anywhere in the firmware. The only
    temperature normalisation is this table.
  - PR #42 asks Chris to choose:
    - **(a)** keep it for SOH (recommended);
    - **(b)** remove it everywhere, so SOH swings with the weather;
    - **(c)** replace it with doc 04's measured temperature table, as its own PR.
  - Doc 04 recommends keeping the function in every case, as the cold-side fallback.
- **Code:** `src/Estimate.h` `tempFactor` / `normaliseR0`, `src/TempStuck.h`,
  `src/TempSense.cpp`.
- **Honest caveat for the report:**
  - The temperature is the **board's engine-bay temperature**, not the battery's. On
    733a it spans 19.6 to 67.2 °C.
  - The cold half of the table is the CDR's four points. No fleet crank has tested it:
    there is none below 19.6 °C.

### Stage 3: Rin filtering

- **What it does:** A crank that passes the SOH admission gate (listed below) is folded
  into one persisted baseline, in three parts:
  1. **Warm-up (PR #42):** for the first 20 readings after **any** seed, the baseline
     is a plain running mean, with weight 1/N for the Nth reading. The 20th weight,
     1/20, equals the EMA's 5 %, so the hand-over is seamless.
  2. **EMA (PR #42):** after that, `R0 = 0.05 x new + 0.95 x old` (it was 0.25/0.75).
     This has always been an EMA, never a median. The baseline lives in NVS, so it
     survives the board's frequent resets. SOH now reads this baseline instead of the
     old RAM-only copy.
  3. **New-battery R_new (PR #42):** after a battery swap (a new install date from the
     app), the 20-reading mean is frozen as **that battery's own R_new**. No SOH is
     published while it learns.
     - A first commissioning, an upgraded board, or a rating-only change never learns
       one, because none of them proves the battery is new.
- **The SOH admission gate (existing)** requires all of:
  - a finite r_int;
  - no clip, rest-uncertain, no-start or lost-samples flag;
  - a valid record temperature above 0 °C;
  - V_rest of at least 11 V;
  - SOC above 70 %;
  - a commissioned CCA.
- **Jump / drop alarm:** It is raised when a crank's R25 is more than ±20 % from the
  baseline (existing since 0.31.0). **PR #42 adds a gate:** the step is judged only
  when the crank is within 10 °C of the baseline's own temperature. That temperature
  is an EMA of crank temperatures with the same weights. Further apart, the reading is
  still folded in, but cannot raise or clear the alarm.
- **Why:** At 5 %, one bad crank barely moves the baseline, and the time constant is
  about 20 cranks. The warm-up stops the first crank after a seed from dominating for
  those 20 cranks. The 10 °C gate stops normalisation error from faking an alarm: at
  10 °C apart, the correction is at most 8 %, against a 20 % threshold.
- **Status:** Shipped tonight in **PR #42, unmerged and not flashed**. Host tests pass
  and both builds compile.
- **Code:** PR #42 `src/RinTrend.h` (`fold`, `kNewReadings = 20`,
  `kJumpMaxTempDeltaC = 10`, `rNewOf`), `src/Estimate.h` (`kR0NewWeight = 0.05`),
  `src/SocStore.cpp` (NVS keys `rint`, `rinn`, `rinnew`).

### Stage 4: Resting open-circuit voltage

- **What it does:** When the car is parked and resting, the board watches the voltage
  recover. It reads open-circuit voltage (OCV) in two ways:
  - **65-minute CDR fit (existing):** three windows averaged over 5-25, 25-45 and
    45-65 min, extrapolated with `V_OCV = (V0·V2 − V1²)/(V0 − 2V1 + V2)`.
    `looksLikeRelaxation()` refuses a fit that is not physically a relaxation curve.
  - **12-hour true rest (existing):** after 12 h at rest the voltage is a
    measurement, not an estimate.
- **Dip removal (PR #43):** It runs in front of every window.
  - **Binning:** samples go into 10 s bins.
  - **Flagging:** a bin more than 0.04 % (about 5 mV) off the trend of the last six
    bins is flagged.
  - **Replacement:** if the curve returns within 30 s, the flagged bins are replaced by
    linear interpolation. A change that does not return is kept as measured.
  - **Fallback:** a window with more than 10 % of its samples replaced falls back to
    its raw mean.
- **2-10 h projection (PR #43, BUILT, NOT LIVE):** It runs five more horizons, at 2, 4,
  6, 8 and 10 h, each projecting to the 12-hour reading. They are printed on the
  console only (`ocvw::kPublishProjection = false`). They are kept off the wire because
  the app would store them as measured rests.
- **Why:** Below 12 h, the terminal voltage is still recovering, so a raw reading
  under-states the charge. A single 6-11 mV dip (something on the car waking briefly)
  should not bend a fit that is meant to describe the battery alone.
- **Status:**
  - The **dip filter is in PR #43, unmerged.** It was validated on the 7 real 12-hour
    rests, and it is an **honest negative result**: it removed real dips, but moved
    the error by under ±1 mV, mixed in sign. It is a safety net, not an accuracy gain.
  - The **projection is built but switched off, and ON HOLD** pending decision D2.
- **Decision D2:** Chris wrote overnight, "the OCV isn't a good idea here so you can
  omit that here". It is not yet clear which item he means:
  - **(a)** this 2-10 h projection; or
  - **(b)** doc 04's idea of de-normalising the 25 °C Rin to the current temperature
    (stage 8).
  Both are marked ON HOLD until he confirms. Neither is live today.
- **Code:** PR #43 `src/RestDespike.h`, `src/OcvWindows.h` (`kHorizons = 6`,
  `Method::Projected12h = 4`, `kPublishProjection`). The existing guards
  (`kMinFirstStepV`, `kMaxDecayRatio = 0.70`, the 10.5-13.5 V band) are unchanged.

### Stage 5: SOC and SOH estimation

- **SOC (existing):**
  - **Counting:** a coulomb counter integrates the current that the plausibility guard
    accepts.
  - **Anchoring:** a rested OCV re-anchors the count through the chemistry's OCV
    table. A 12-hour reading anchors whenever the temperature was measured. A 65-minute
    result anchors only a counter that has no anchor yet. (PR #43's projection would
    count as 65-minute in this rule, if it were ever switched on.)
- **SOH (PR #42):** `SOH = clamp(100 x (2 − R25 / R_new), 0, 100)`.
  - 100 % when R25 equals R_new; 50 % at 1.5x R_new; 0 % at 2x R_new.
  - It never goes above 100 % or below 0.
  - R_new is the battery's own learned value after a swap, or else the rule of thumb
    `2.268 / CCA`.
  - It replaces the D3 ratio `R_new / R25`. Example: Lukesmobile reads 57.7 % on the
    new formula against 70.3 % on the old one.
- **Colour coding in the app (existing, confirmed unchanged):**
  - `tierColor()` colours the confidence pill for **every** tier: confirmed / good is
    green, **estimated is amber**, rough is red, withheld is grey.
  - Estimated values are coloured too.
  - SOC is never coloured by its own value. There is no "red when low"; the colour
    means confidence.
- **Why:** The linear SOH matches the CDR's endpoint, 0 % at twice the new
  resistance. It makes the number proportional to resistance growth.
- **Status:** SOC is unchanged. **The SOH change is in PR #42, unmerged, and the app
  has not followed it yet** (see the inconsistencies below).

### Stage 6: Chemistry-aware OCV table

- **What it does:** `socFromOcv()` reads one of four rows of `kOcvTable`, indexed by
  the chemistry byte the app commissions: Flooded, AGM, EFB, Gel. Before the lookup,
  the voltage is corrected to 25 °C at +1.3 mV/°C.
- **Why:** AGM and Gel rest higher than flooded at the same charge. A flooded table
  would under-read them.
- **Status:** **Partially real.**
  - The structure is complete in both repos, and pinned by shared test vectors.
  - Only the **Flooded row is sourced data** (BCI).
  - AGM and Gel are straight lines, and EFB is Flooded + 0.03 V. All three are
    labelled `[ROT]` in the code.
  - All 6 live batteries are Flooded, so no live SOC uses a placeholder row today.
  - Doc 02 proposes sourced rows. It is **design only**.
- **Code:** `src/Estimate.h` `kOcvTable`, `socFromOcv`, `kOcvTempcoVPerC`.

### Stage 7: Alarms, LED and notifications

- **LED today (existing):** three states.
  - **Fault:** red fast blink, for any fault.
  - **Connected:** blue blink, when a phone is connected.
  - **Nominal:** solid green.
  - All four fault sources (temperature sensor, BLE, ADC, current sign) look
    identical.
- **App alerts (existing):** the phone evaluates alerts during a BLE sync, including
  the existing `rin_jump`, and shows them on the Alerts tab. **Nothing leaves the
  screen.**
- **Push (not built):** `expo-notifications` is installed in the app but imported by
  nothing. `push_tokens` is empty. No sender exists.
- **Designed, not built (doc 03):**
  - **LED:** the colour gives the fault class and the blink count gives which fault.
    A temperature-sensor fault stays solid green, per Chris.
  - **Wire:** the fault mask is appended to RawState, so the app can see faults it
    cannot see today, such as `CurrentSign`.
  - **Notifications:** local ones in about 2-3 days of work. Remote push in about
    1.5-3 weeks plus Apple / FCM setup, useful mainly for the wifi16 build.
- **Status:** The LED and alerts are existing and unchanged. The expansion and push
  are design only.
- **Code:** `src/StatusLed.cpp`, `lib/Fault/src/Fault.h`, app `src/domain/alerts.ts`.

### Stage 8: Failed-start prediction

- **What it would do (doc 04):**
  - **Table:** a per-battery table of cranks in 5 °C bins of raw Rin, starter-circuit
    resistance R_ext and peak current, with a 60-day recency half-life.
  - **Prediction:** `V_min = V_rest x R_ext / (R_batt + R_ext)`, compared against a
    start floor learnt for each car.
  - **Where:** computed in the app or cloud first, not in firmware.
- **Cold fallback (ON HOLD):** for temperature bins with no data, scale the 25 °C Rin
  by `tempFactor(T)`, labelled as an extrapolation. This is the req #8 idea that
  decision D2 may remove.
- **Why:** A start fails when the voltage falls below what the car needs. That depends
  on the battery's resistance **at today's temperature** and on the car's own starter
  circuit, not on SOH alone.
- **Status:** **Design only.**
  - Validation is **blocked on a reference AGM battery**.
  - The fleet data has no crank below 19.6 °C board temperature, only 4 at capture rev
    4, and 1 with `REST_8H`.
  - `est::willStart()` exists in the code but has no caller.

---

## 4. Open decisions (also on the chart)

| ID | Question | Options | Where it's argued |
|---|---|---|---|
| **D1** | Req #15, "remove the Arrhenius temperature normalization" | (a) keep `tempFactor()` for SOH, as built (recommended); (b) remove it everywhere; (c) replace it with doc 04's measured table, in its own PR | PR #42, "Decision needed"; doc 04 section 6 |
| **D2** | "the OCV isn't a good idea here so you can omit that here" | Drop (a) PR #43's 2-10 h projection; (b) doc 04's de-normalised Rin fallback; or both | This doc. Both items are drawn ON HOLD |

## 5. Inconsistencies across PRs #41, #42 and #43 (for Chris)

Found while building this chart. None of them is a bug in any single PR, but each
matters when the PRs are merged together.

1. **Both firmware PRs claim 0.40.0.**
   - PR #42 and PR #43 each bump `src/Version.h` to 0.40.0.
   - Both also edit `src/main.cpp`, `CLAUDE.md` and `test/mainwiring_vectors.cpp`.
   - Whichever merges second needs a rebase and **0.41.0**, because
     `release_check.py` refuses a version that is not newer than the live one.
2. **Flash: both PRs are over the C24 90 % ceiling, and together they are worse.**
   - Over 0.39.0, PR #42 is +560 B (508 B over the ceiling) and PR #43 is +3,272 B
     (3,220 B over).
   - Merged together, the estimate is about **+3,830 B, so about 3,780 B over**. This
     is not built, so it is an estimate.
   - Both still fit the 1.5 MB slot.
   - Doc 04 (PR #41) still says the 4 MB build is "52 B under its ceiling". That is
     true on `main` and stale once either PR lands.
3. **SOH units drift between board and app.**
   - PR #42 changes the meaning of the SOH on the wire.
   - The app's `sohEstimation.ts` and `sohVectors.json` still use the ratio form.
   - `kSohReplaceBelow = 0.65` and the app's replace and watch bands are still ratio
     thresholds: 0.65 ratio is about 46 % on the new scale.
   - Until the app follows, phone and board disagree. Lukesmobile reads 70.3 % against
     57.7 %.
4. **The "new-battery 20-reading bootstrap" is broader than its name.**
   - In PR #42, **every** seed warms up as a 20-reading mean: a first commissioning,
     a rating change and a torn save included.
   - Only a swap **freezes** the result as R_new.
   - The chart shows the warm-up and the R_new freeze as two boxes for this reason.
5. **PR #43's description reads as if the projection were live.**
   - It says "the latest horizon that projects is published" and "now it publishes
     from 2 h".
   - In the code, `kPublishProjection = false`. The only line printed is
     `OCV: 12h projection (not published) ...`.
   - The `OCV: projected from ...` line it lists under "only the board can show"
     prints only once the flag is on.
6. **The 10 °C gate and doc 04 both rest on board temperature, which neither PR can
   fix.**
   - `temp_c` is the engine-bay board temperature.
   - PR #42 and doc 04 agree on this, and both suggest a `REST_8H` split later.
   - Only 1 of 105 stored cranks carries `REST_8H`.
7. **Stale line references in doc 04 after PR #42.**
   - Doc 04 cites `Estimate.h:373` for `willStart()`. After PR #42's edits it is line
     398.
   - `tempFactor` stays at line 189.
8. **D2 interacts with D1.**
   - If D1 goes to (b), removing `tempFactor()`, doc 04's cold fallback loses its
     input, whatever D2 decides.
   - Doc 04 recommends keeping the function in every case.
