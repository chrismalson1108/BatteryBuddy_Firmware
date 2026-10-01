# Plan: continuous estimation, power, provenance

> **Historical plan, written 2026-09-25. What shipped: see the table below.**
> Sections further down are the plan as written and still speak in the future
> tense about things that have since been built (or deliberately not built). Read
> the code, not this file, to learn what the board does today.

Scope: make the board measure SOC / SOH / EOL continuously and accurately, stop
it flattening the battery it is monitoring, carry every number to the phone with
its provenance, and let a second method be compared against the team's own.

Written 2026-09-25. When it was written, nothing was built except §3.1
(`src/Estimate.h`, validated on the host by `test/estimate_vectors.cpp`).

### What shipped (checked against the code on 2026-10-01, firmware 0.27.1)

| Plan item | Status | Where / note |
|---|---|---|
| §3.1 estimators | **Shipped** | `src/Estimate.h`, `test/estimate_vectors.cpp` |
| §3.2 continuous SOC, `LogSample.soc` populated | **Shipped** (log field since 0.25.0, commit `a8877c5`) | `src/Soc.h`; `Store.cpp` writes `soc` from the tracker (tenths of a percent), `0xFFFF` while it has no anchor |
| §3.2 persist SOC / gains / trip accumulators | **Shipped** | `src/SocStore.cpp`, NVS namespace `bbsoc`, saved at most every `kSaveIntervalMs` (600 s) and after `learn()` |
| §2 car state machine | **Shipped as a classifier only** | `src/CarState.h` exists and classifies. The **duty cycling is designed but DISABLED**: `dutyFor()` returns "continuous" for every state because STANDBY made the ADC read zeros; the intended policy is kept as `dutyForWhenProven()`. **Do not read the 50 / 250 SPS table in §2 as shipped.** |
| OCV windows (CDR three-window extrapolation) | **Shipped** | `src/OcvWindows.h`, guarded by `looksLikeRelaxation()` |
| §6.5 archive instead of delete | **Shipped, in the app** | app repo `src/db/index.ts` (`archiveVehicle`, `unarchiveVehicle`, `listArchivedVehicles`), not firmware |
| §8 item 3, shunt value | **Assumed, unverified** | 100 µΩ in `src/Calib.h` (`kDefaultShuntOhms`), chosen 2026-09-24, not measured. Not "unknown", and not "confirmed" |
| §3.3 SOH / EOL on device | **Verify before listing** | Not claimed here; read `src/main.cpp` and `src/Estimate.h` for what the gate is today |
| §3.4 methods side by side, §4 RTC timekeeping, §5 BLE contract v3, §7 staging | **Not audited here** | Treat as plan, not status |

---

## 1. The constraint everything else bends around

`docs/HARDWARE_FINDINGS.md` §6, measured against the V1 board:

| Load | Running | Idle |
|---|---|---|
| MAX40056U current amp | **6 mA** | **no shutdown pin** — V1 cannot turn it off |
| ADS131M02 | 2.07 mA | **1.3 µA** in STANDBY (0x0022) |
| ESP32 + BLE | ~5 mA | light sleep + modem sleep |
| **Total** | **~13 mA** | target **~6.5 mA** |

A 30-day park at 13 mA is **9.4 Ah** — about 16% of a 60 Ah battery, from the
device that exists to tell you the battery is fine.

**The floor on V1 is 6 mA and it is the MAX40056.** Everything below halves the
total; it cannot do better than halve it until V2 puts that amp on a switchable
LDO. Say so plainly in the app rather than implying the monitor is free.

## 2. Car state machine

One classifier, five states, driving both the sample rate and what is measured.
Derived from terminal voltage, current and their rates of change — no extra
hardware, because the two pins that could have helped (P3T1755 ALERT, MAX40056
COP) are **both unconnected on V1**.

| State | Entry condition | ADC rate | ESP32 | What runs |
|---|---|---|---|---|
| `RESTING` | parked, abs(I) < 0.5 A, V stable ≥ 5 min | 50 SPS | light sleep between DRDY | OCV windows, slow coulomb |
| `PARKED_ACTIVE` | parked, accessory load | 250 SPS | awake | coulomb counting |
| `KEY_ON` | load step, V dips ≥ 0.2 V | **3906 SPS** | awake | armed for crank |
| `CRANKING` | V dip ≥ 0.5 V and abs(I) over threshold | 3906 SPS | awake | waveform + R0 |
| `CHARGING` | V > 13.2 V | 3906 SPS | awake, BLE fast | coulomb, sync, heavy work |
| `RUNNING_NOT_CHARGING` | engine ran, V < 13.0 V | 250 SPS | awake | **alternator fault alert** |

**⚠️ Not built, and the reasoning below is therefore untested on hardware: the
50 / 250 SPS policy is disabled (see the status table above).**

**⚠️ Why dropping to 50 SPS while parked does not lose the crank.** A crank is
preceded by a human turning a key: ACC comes on, loads step, and the starter
engages **at least 500 ms later**. At 50 SPS that is 25 samples of warning, and
at 250 SPS it is 125 — ample to command the ADC back to 3906 SPS before the
starter draws. The pre-trigger ring keeps filling at whatever the current rate
is, so the worst case is a coarser pre-crank baseline, never a missed event.

**⚠️ The residual risk is remote start**, which skips the human. Mitigation:
`RESTING` still samples, and the dip is caught on the next sample; the first
~20 ms of inrush would be coarse. Accepted and documented rather than hidden —
the alternative is never sleeping, which costs 9.4 Ah a month.

## 3. Estimators

### 3.1 Built and host-validated — `src/Estimate.h`

Pure functions, no Arduino, run by `test/estimate_vectors.cpp` on the host
against the CDR's own worked examples. `c++ -std=c++17 -O1 -Wall -o /tmp/estv
test/estimate_vectors.cpp && /tmp/estv`.

Covers: `ahFromCca`, `k25FromCca` (600 CCA → 2160 As exactly), `ocvExtrapolate`
(the CDR's V0/V1/V2 formula, reproducing its 12.3144 V), `socFromOcv`,
`tempFactor` (the four CDR gains), `normaliseR0`, `rNewFromCca` (**both**
methods), `sohFromR0`, `smoothR0`, `willStart`, `dR0PerDay`, `daysToEol`.

**⚠️ R_new: the CDR slide's `2160/CCA` is wrong under both unit readings.**
A battery measuring exactly what a healthy one of its rating should measure must
read 100% SOH — that is the definition of the scale. Measured:

| | 400 CCA | 600 CCA | 800 CCA |
|---|---|---|---|
| `(V_rest−7.2)/CCA` (derived) | **100.0%** | **100.0%** | **100.0%** |
| `2160/CCA` read as ohms | 199.8% | 199.8% | 199.8% |
| `2160/CCA` read as milliohms | −50.0% | −50.0% | −50.0% |

2160 is `K₂₅` from the coulomb slide three pages earlier. Both are implemented
(`RNewMethod`) so the comparison stays available on real data.

### 3.2 Continuous SOC — **built** (see the status table; text below is the original plan)

Per the CDR's coulomb flowchart, on the device, every 60 s:
`A_chg`/`A_dsg` accumulated from the sampler · `T_avg`, `I_avg` over the window ·
gains `G_c`, `G_d` from a temperature/current LUT · `ΔSOC₆₀ = A_chg·G_c + A_dsg·G_d`
· `SOC += ΔSOC₆₀` · **write it into `LogSample.soc`**, which today is hardcoded
`0xFFFF` ("not computed") on every row.

Error learning on car-off: predict OCV from the three recovery windows,
`SOC_true = f(T_avg, V_oc)`, then nudge the LUT gains `0.9·old + 0.1·new`.

Persist SOC, the LUT and the trip accumulators to NVS — a monitor that forgets
its coulomb count every reboot is a monitor with no coulomb count.

### 3.3 To build — SOH / EOL on device (verify before listing as shipped)

R0 per crank via `normaliseR0` → `smoothR0` → `sohFromR0`. Gate exactly as the
CDR says: SOC > 70%, T > 0 °C, rest > 8 h. EOL from the filtered dR0/day.

### 3.4 To build — alternative methods, side by side

Every estimate carries **which method produced it**, and the app shows them
together. Not a debug feature: it is how this project demonstrates its own
algorithm is better than the obvious alternatives.

| Quantity | Team method | Alternative(s) to display alongside |
|---|---|---|
| SOC | LUT coulomb counting + OCV error learning | plain OCV lookup · unadjusted coulomb count (η = 1) |
| SOH | R0 vs `(V−7.2)/CCA` | R0 vs `2160/CCA` (the slide) · CCA-estimate ratio `cca_est/rated_cca` |
| EOL | filtered dR0/day → days | linear SOH regression over time |

Stored as rows keyed `(booking of measurement, method)` so a chart can overlay
them and a CSV export carries all of them.

## 4. Timekeeping

Today `Store.epochNow()` is `epoch_at_boot + millis()/1000`, with the clock
floored in NVS. **`millis()` does not advance across deep sleep**, so the moment
§2 lands this silently under-counts every timestamp.

Move to the RTC domain (`esp_timer` / RTC slow clock, epoch held in
`RTC_DATA_ATTR`), re-synced from the phone on every connect. **Verify whether
the V1 board fits a 32.768 kHz crystal** — without one the RTC runs off an
internal RC at roughly ±2%, which is ~30 min a day and not good enough to
timestamp an overnight OCV window. If absent, the phone's clock on connect is
the authority and drift between connects must be recorded, not ignored.

## 5. BLE contract v3

BLE stays — **iOS does not expose Bluetooth Classic SPP to third-party apps**
without MFi certification, so Classic would mean abandoning iOS. It is also not
a bottleneck: everything here is small. Only the 32 KB waveform is bulky and
that already works.

Additions: telemetry gains `soc_permille`, `soh_permille`, `car_state`,
`est_flags` · a readable estimator block (LUT gains, trip accumulators, OCV
window state) for validation · `DeviceInfo.firmware` already exists and must
start being *shown*.

## 6. Versioning and provenance

- **Firmware**: semantic version + build date compiled in, exposed in
  `DeviceInfo.firmware` (field exists) **and** re-asserted in telemetry so live
  diagnostics always shows what is actually running.
- **App**: version and the **OTA update id** visible in Settings, so an
  over-the-air update is observable. Today Settings shows only
  `expoConfig.version`, which does not move on an OTA.
- **Database**: `devices.firmware` is written on every sync and shown on the
  vehicle screen; every stored estimate records the firmware and app version
  that produced it, because an algorithm change must not silently reinterpret
  old data.

## 6.5 Nothing is ever deleted — measurements are archived

**Shipped in the app** (`archiveVehicle` in the app repo's `src/db/index.ts`
replaced the user-facing delete). The text below is the plan as written; "today"
in it means 2026-09-25, before that landed.

**⚠️ TODAY, DELETING A VEHICLE DESTROYS EVERY MEASUREMENT IT EVER TOOK.**
`deleteVehicleDeep` issues seven `DELETE FROM` statements — waveforms,
crank_events, samples, sample_rollups, soc_state, ocv_readings, devices — then
the batteries and the vehicle. For a project whose whole purpose is validating
an algorithm against recorded data, that is the single most expensive button in
the app, and it is labelled "Delete".

The rule from here: **a user action may hide data, never destroy it.**

- `vehicles.archived_at` replaces the delete. The row stays, its children are
  untouched, and the fleet list simply filters it out.
- **No child measurement is ever removed by a user action.** Cranks, waveforms,
  OCV readings and samples are keyed by `device_id` and survive the vehicle,
  the battery and the pairing. Re-pair the same monitor later and its history
  is still there.
- The UI says **Archive**, with an Archived section to review and restore. A
  button that says Delete and means it has no place here.
- The cloud already soft-deletes (`vehicles.deleted_at`); that becomes archive
  semantics, and the pull restores archived vehicles as archived rather than
  skipping them.

**Two existing prunes are NOT user actions and stay**, with the reasoning
stated so nobody mistakes them for the above:

- `rollupAndPrune` drops raw samples older than 30 days **from the phone**. The
  hourly rollups are kept for ever, and the cloud's `purge_old_samples()` is
  wired to nothing — so the full-resolution history lives in Postgres
  indefinitely. The phone is a cache, not the archive.
- `removeDemoData` deletes only rows written with `transport='sim'`. Nothing
  real is ever written with that marker, so it cannot touch a measurement.

## 7. Staging

1. Estimators + host vectors — **done** (§3.1)
2. Car state machine + sample-rate policy + power states
3. SOC on device, `LogSample.soc` populated, NVS persistence
4. SOH/EOL on device with method tagging
5. Contract v3, app decode, schema, sync
5b. Archive-not-delete (§6.5) — schema, DB layer, UI, sync — **shipped in the app**
6. App screens: live state, SOC/SOH/EOL with method comparison, versions
7. Validate against real cranks and a real overnight rest

## 8. Open questions

1. **R_new** — confirm the derived `(V_rest−7.2)/CCA` as primary (§3.1).
2. **32.768 kHz crystal on V1?** Decides whether timestamps survive sleep (§4).
3. **Shunt value** — 100 µΩ is **assumed, unverified** (chosen 2026-09-24, in
   `src/Calib.h`), so every current, and therefore every coulomb count, carries
   that uncertainty on top of the never-zeroed amplifier offset. This blocks
   quantitative SOC validation.
4. **Accept the remote-start gap** (§2), or never sleep and spend the 9.4 Ah?
