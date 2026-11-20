// State of charge, state of health and end of life — the CDR algorithms.
//
// PURE MATHS, NO ARDUINO, ON PURPOSE. Everything here is free functions and
// plain structs so it compiles on a host and can be run against the CDR's own
// worked examples without flashing a board. test/estimate_vectors.cpp does
// exactly that; a formula nobody can execute is a formula nobody has checked.
//
// Sources are the Critical Design Review, and where this file departs from a
// slide it says so and why.

#pragma once
#include <math.h>
#include <stdint.h>

namespace est {

/* ------------------------------------------------------------------ *
 * Capacity and the coulomb constant
 * ------------------------------------------------------------------ */

/** CDR: "C_Ah ≈ CCA / 10". A 600 CCA battery is treated as 60 Ah. */
inline float ahFromCca(float cca) { return cca / 10.0f; }

/**
 * Amp-seconds that move state of charge by exactly one percent, at 25 C.
 *
 * CDR worked example: 600 CCA -> 60 Ah -> 1% of 60 Ah = 0.6 Ah
 * -> 0.6 * 3600 = 2160 amp-seconds. So K = 36 * C_Ah.
 */
inline float k25FromCca(float cca) { return 36.0f * ahFromCca(cca); }

/* ------------------------------------------------------------------ *
 * Open circuit voltage
 * ------------------------------------------------------------------ */

/**
 * Extrapolate the true rested OCV from three averaged recovery windows.
 *
 *   V_OCV = (V0*V2 - V1^2) / (V0 - 2*V1 + V2)
 *
 * V0, V1, V2 are mean terminal voltage over 5-25, 25-45 and 45-65 minutes
 * after load removal. The CDR measured 0.300% error against a true 12-hour
 * rest, which is why this exists at all: nobody leaves a car for 12 hours with
 * the phone attached, but an hour of quiet happens every night.
 *
 * ⚠️ THE DENOMINATOR IS A SECOND DIFFERENCE AND GOES TO ZERO ON A FLAT CURVE.
 * A battery already at rest produces V0 == V1 == V2, and the "correct" answer
 * there is simply V2 - not a division by ~0 that lands anywhere between
 * -1e30 and +1e30. Guarded, and the guard is the common case rather than the
 * exotic one. The raw formula is ocvFormula (NaN under the floor);
 * ocvExtrapolate below adds the band and the V2 fallback.
 */
inline float ocvFormula(float v0, float v1, float v2) {
  const float denom = v0 - 2.0f * v1 + v2;
  if (!isfinite(denom) || fabsf(denom) < 1e-4f) return NAN;
  return (v0 * v2 - v1 * v1) / denom;
}

/**
 * Is the raw formula a fit at all? A geometric extrapolation can overshoot on
 * noise; it can never be outside the plausible resting range of a 12 V
 * lead-acid pack. NaN (the denominator floor above) is not a fit either.
 */
inline bool ocvFormulaInBand(float f) { return isfinite(f) && f >= 10.5f && f <= 13.5f; }

/**
 * ocvFormula inside the band, else V2.
 *
 * ⚠️ THE V2 FALLBACK IS A TERMINAL VOLTAGE, NOT A FIT, and a caller that
 * labels its result must not call it one (B2.4 found it, B3.6 fixed it):
 * 11.00 / 10.75 / 10.60 V has the true fit 10.375 V, outside the band, so this
 * returns 10.60 V - and OcvWindows::evaluate() published that as Extrapolated
 * until it applied ocvFormulaInBand to the raw formula itself. Use
 * ocvFormula + ocvFormulaInBand wherever the answer is labelled a fit.
 */
inline float ocvExtrapolate(float v0, float v1, float v2) {
  const float ocv = ocvFormula(v0, v1, v2);
  return ocvFormulaInBand(ocv) ? ocv : v2;
}

/* ------------------------------------------------------------------ *
 * Rested OCV -> state of charge (cross:X-01, D1, 2026-10-01)
 *
 * ⚠️ ONE CURVE, WRITTEN TWICE, PINNED TO ONE SET OF GOLDEN ROWS. This table
 * is byte-for-byte the app's OCV_TABLE in src/domain/chemistry.ts, and
 * test/ocvsoc_vectors.cpp asserts the same rows as the app's
 * __tests__/fixtures/ocvSocVectors.json. Before this the board used the CDR's
 * straight line and the app an unsourced table with a tempco of the wrong
 * sign, so the two SOC figures the user sees disagreed by 10-20 points from
 * the SAME anchor and nobody could tell method drift from coulomb drift.
 *
 * Source: docs/research/soc-soh-science.md Appendix A/C (app repo).
 *   Flooded  BCI table, verified          (doc:422/455)
 *   EFB      Flooded + 0.03 V             [ROT] "weakest number in section 1" (doc:442)
 *   AGM      11.80..12.85 V linear        [ROT] 12.85 = midpoint of 12.8-12.9, 10.5 mV/%
 *   Gel      11.77..12.85 V linear        [ROT] 12.85 anchor, 10.8 mV/% (D1 option a)
 * Piecewise-linear through SOC 0/25/50/75/100 % at 25 C.
 *
 * ⚠️ WIRE ORDER, NOT THE RESEARCH DOC'S. The wire Chemistry enum is
 * {Flooded=0, AGM=1, EFB=2, Gel=3}; the doc's chem_t is {FLOODED, EFB, AGM,
 * GEL}. Rows here are indexed by the WIRE byte. Copying the doc's arrays by
 * position hands an AGM battery the EFB curve.
 * ------------------------------------------------------------------ */
constexpr float kOcvTable[4][5] = {
  { 11.89f, 12.06f,   12.24f,  12.45f,   12.65f },   // 0 Flooded (BCI)
  { 11.80f, 12.0625f, 12.325f, 12.5875f, 12.85f },   // 1 AGM     [ROT]
  { 11.92f, 12.09f,   12.27f,  12.48f,   12.68f },   // 2 EFB     [ROT]
  { 11.77f, 12.04f,   12.31f,  12.58f,   12.85f },   // 3 Gel     [ROT]
};

/**
 * OCV temperature coefficient, volts per degree C, for a 12 V pack.
 *
 * ⚠️ POSITIVE. A warm battery reads a few millivolts HIGHER at the same
 * charge, so a reading at T is brought to 25 C with v25 = v - K*(T-25). The
 * app shipped -0.0022 V/C for weeks: that is the charging-voltage coefficient
 * (-3..-5 mV/C per cell) with the sign carried over, and it biased every warm
 * reading optimistic. The 45 C and -10 C rows in ocvsoc_vectors pin the sign.
 * (doc:322,424)
 */
constexpr float kOcvTempcoVPerC = 0.0013f;

/** Is this wire chemistry byte one the tables know? Callers LOG when not. */
inline bool isChemistry(uint8_t chem) { return chem <= 3; }

/**
 * Rested OCV -> state of charge, percent, clamped 0..100.
 *
 * `tempC` is the temperature the voltage was read at; non-finite means
 * unknown and is treated as 25 C (no correction), never as 0 C.
 *
 * ⚠️ AN UNKNOWN CHEMISTRY FALLS BACK TO FLOODED AND THE CALLER MUST LOG IT.
 * The app refuses outright (RangeError) and its callers guard with
 * isChemistry(); a board whose byte is out of range still has to count
 * coulombs between anchors, so this returns the Flooded figure - but it is a
 * defence, not a path. The byte is written by the app and is always 0-3. Check
 * isChemistry() at the call site and say so on the console when it fails.
 */
inline float socFromOcv(float ocv, uint8_t chem, float tempC) {
  if (!isfinite(ocv)) return NAN;
  const float* t = kOcvTable[isChemistry(chem) ? chem : 0];
  const float v25 = ocv - kOcvTempcoVPerC * ((isfinite(tempC) ? tempC : 25.0f) - 25.0f);
  if (v25 <= t[0]) return 0.0f;
  if (v25 >= t[4]) return 100.0f;
  for (int i = 0; i < 4; i++) {
    if (v25 <= t[i + 1]) return 25.0f * (i + (v25 - t[i]) / (t[i + 1] - t[i]));
  }
  return 100.0f;   // unreachable: v25 < t[4] was handled by the loop
}

/** The exact inverse: percent (clamped 0..100) -> terminal volts at tempC. */
inline float ocvFromSoc(float pct, uint8_t chem, float tempC) {
  if (!isfinite(pct)) return NAN;
  const float* t = kOcvTable[isChemistry(chem) ? chem : 0];
  const float p = pct < 0.0f ? 0.0f : (pct > 100.0f ? 100.0f : pct);
  int i = (int)(p / 25.0f);
  if (i > 3) i = 3;
  const float v25 = t[i] + (p - 25.0f * i) / 25.0f * (t[i + 1] - t[i]);
  return v25 + kOcvTempcoVPerC * ((isfinite(tempC) ? tempC : 25.0f) - 25.0f);
}

/**
 * SUPERSEDED, COMPARISON ONLY. The CDR's straight line: "Rested Voc to SOC% -
 * very linear relation", 11.82 V at 0% to 12.80 V at 100% (Qays et al. 2020,
 * reproduced in the CDR). This was the board's curve through 0.27; the app
 * shows it as an explicitly labelled 'superseded' row so the method change is
 * visible rather than hidden. Not used for any published number.
 */
inline float socFromOcvCdrLine(float ocv) {
  const float pct = (ocv - 11.82f) / (12.80f - 11.82f) * 100.0f;
  return pct < 0.0f ? 0.0f : (pct > 100.0f ? 100.0f : pct);
}

/* ------------------------------------------------------------------ *
 * Internal resistance, temperature and state of health
 * ------------------------------------------------------------------ */

/**
 * Normalise a measured R0 to 25 C.
 *
 * CDR gains: -20 C 1.55x, 0 C 1.2x, 25 C 1.0x, 60 C 0.95x. Cold lead-acid
 * measures a HIGHER resistance for the same health, so an un-normalised winter
 * reading condemns a sound battery. Piecewise-linear between the four stated
 * points and clamped outside them - a polynomial through four points will
 * happily curl away at the ends, and there is no data out there to justify it.
 *
 * Returns the DIVISOR: r25 = r_measured / factor(T).
 */
inline float tempFactor(float tempC) {
  if (tempC <= -20.0f) return 1.55f;
  if (tempC <= 0.0f)   return 1.55f + (tempC - -20.0f) * (1.20f - 1.55f) / 20.0f;
  if (tempC <= 25.0f)  return 1.20f + (tempC -   0.0f) * (1.00f - 1.20f) / 25.0f;
  if (tempC <= 60.0f)  return 1.00f + (tempC -  25.0f) * (0.95f - 1.00f) / 35.0f;
  return 0.95f;
}

inline float normaliseR0(float rMeasured, float tempC) {
  const float f = tempFactor(tempC);
  return (f > 0.0f) ? rMeasured / f : rMeasured;
}

/* ------------------------------------------------------------------ *
 * State of health (cross:X-02, D3, 2026-10-01; redefined 0.40.0)
 *
 * ⚠️ ONE R_new ON BOTH SIDES; THE FORMULA CHANGED IN 0.40.0 AND THE APP MUST
 * FOLLOW. D3 (2026-10-01) settled on the ratio clamp(R_new / R25, 0, 1)
 * against the rule-of-thumb R_new below. Chris's req #13 (2026-10-27)
 * redefines it as LINEAR in resistance:
 *
 *     R_new = (12.6 - 7.2) * CCA_DERATE / CCA = 2.268 / CCA  ohm
 *             (or the battery's own measured new R25 - rintrend::rNewOf)
 *     SOH   = clamp(100 * (2 - R25 / R_new), 0, 100)
 *
 * 100 % at R25 == R_new, 0 % at R25 == 2 R_new, linear between - the CDR's
 * "SOH = 0 % when R0 is twice R_new" endpoint, and the same arithmetic as the
 * comparison-only sohFromR0 below. Above 100 % is clamped: a battery reading
 * below its R_new is "as new", not healthier than new. kSohReplaceBelow is
 * still the D3 RATIO threshold (0.65 ratio = 46 % on this scale). The app has
 * restated its bands at the same resistance: replace 46.2 %, watch 75 %.
 *
 * CCA_DERATE = 0.42 is a rule of thumb (+/-30 %) and is presented as such in
 * the app. test/soh_vectors.cpp pins the golden rows, and the app's
 * __tests__/fixtures/sohVectors.json holds the same linear rows.
 * ------------------------------------------------------------------ */
constexpr float kCcaDerate      = 0.42f;
constexpr float kSohReplaceBelow = 0.65f;   // and watch below 0.80

/** R_new in ohms for a healthy battery of this rating; NaN without a rating. */
inline float rNewRuleOfThumb(float cca) {
  return (cca > 0.0f) ? ((12.6f - 7.2f) * kCcaDerate / cca) : NAN;
}

/**
 * SOH in percent: clamp(100 * (2 - r25 / rNew), 0, 100). NaN when either is
 * unusable. (The name is D3's; the ratio form it computed is gone - 0.40.0.)
 */
inline float sohRatioPct(float r25, float rNew) {
  if (!isfinite(r25) || !isfinite(rNew) || r25 <= 0.0f || rNew <= 0.0f) return NAN;
  const float soh = 100.0f * (2.0f - r25 / rNew);
  return soh < 0.0f ? 0.0f : (soh > 100.0f ? 100.0f : soh);
}

/* ---- the admission gate, fail CLOSED ------------------------------------- *
 * ⚠️ THE OLD GATE SUBSTITUTED 25 C FOR A MISSING TEMPERATURE, took the SOC
 * from a tracker that might not be anchored (and passed when it was NaN), used
 * the loop's temperature rather than the crank's own, and replayed the stored
 * crank after every reboot. Each of those admits a resistance that is a
 * measurement of the conditions, not of the battery. It returns the FIRST
 * failing reason in its own order, so a console line names the first thing
 * that disqualified the crank.
 *
 * ⚠️ MODELLED ON THE APP'S isMeasurementGrade, BUT NOT THE APP'S GATE. The
 * board refuses every crank at tempC <= 0 C (Cold, the CDR's condition); the
 * app's measurementRefusal (src/domain/estimation.ts) deliberately admits and
 * normalises cold cranks through the same tempFactor curve. So on a winter
 * start the app grades a crank the board will not: the board publishes no SOH
 * (TF_SOH_VALID clear) while the app shows one. The two disagree by PRESENCE,
 * never by value - each side refuses or normalises honestly. The individual
 * checks and their order also differ in detail (the app has no r_int or CCA
 * check there and tests chemistry first). Which cold-crank rule is right is a
 * product decision recorded in the app repo's OPEN_WORK.md; do not align
 * either side without it. Since E45 F1 the board may also judge charge from its
 * own counter (sohCounterSocPct below), which the app's sohSocGate does not see:
 * a second difference by presence, listed for the app in the E45 F1 PR.
 *
 * Normalise with the RECORD's temp_c afterwards, never the live one.
 * -------------------------------------------------------------------------- */
enum class SohGate : uint8_t {
  Ok = 0,
  NoRint,     // r_int not finite or <= 0
  BadFlags,   // a kSohRejectCflags bit is set
  NoTemp,     // the record has no temperature - never substitute 25 C
  Cold,       // tempC <= 0 C: the CDR refuses cold cranks outright
  LowRest,    // v_rest < 11.0 V: not a battery at rest
  LowSoc,     // socFromOcv(v_rest, chem, tempC) <= 70 %
  NoCca,      // uncommissioned: no R_new to compare against
};

/**
 * The crank flags that disqualify a crank from SOH, as CrankRecord.h numbers
 * them: CurrentClipped (1<<0) | RestUncertain (1<<3) | NoStart (1<<4). Copied,
 * not included - this header must stay free of Sampler.h and CrankRecord.h so
 * it runs on a host - and main.cpp static_asserts the copy against the
 * originals (B07).
 *
 * ⚠️ SAMPLES_LOST (1<<6) IS NOT A REFUSAL ANY MORE (0.44.0). It was, and it
 * stopped this whole path: evaluateCrankForSoh returns at this gate, before the
 * Rin baseline, R_new and SOH, and 99 of 99 cranks in the fleet since capture
 * rev 2 carry the flag (FD2, 2026-10-02). So the linear SOH of 0.40.0
 * and the RIN_JUMP alert of 0.31.0 have never run on a real crank, and 338
 * RawState rows and the alerts table show none. The app dropped this same gate
 * in JS build 45 on Chris's decision; the firmware never followed.
 * Evidence, 104 full-rate started cranks with a stored trace (92 flagged): the
 * stored minimum equals the record's v_min on all 104, and on 87 of the 92 flagged
 * the whole fall into the trough is there, sample by sample. On the other 5 the
 * near-miss print landed on the fall and took the trough with it; those read r_int
 * 2-4 % low against their neighbours, about the normal scatter, and an EMA at 5 %
 * new cannot be moved far by one crank. Limit: every crank from #14 on carries the
 * flag, so no clean crank from the same firmware exists to compare against; the
 * step from the unflagged #1-#13 coincides with the 0.29 capture change (app
 * OPEN_WORK R7). The two prints are gone from the conversion path (Sampler.cpp,
 * DeferredLog), which is the fix for the loss itself; the flag stays on the record,
 * and lost class on the first 0.44.0 cranks is what proves it.
 */
constexpr uint16_t kSohRejectCflags = (1u << 0) | (1u << 3) | (1u << 4);

constexpr float kSohMinRestV   = 11.0f;
constexpr float kSohMinSocPct  = 70.0f;

/* ---- the charge the gate judges: the counter, when it can be trusted (E45 F1) -- *
 * ⚠️ A CRANK'S v_rest IS NOT A RESTED VOLTAGE WHEN THE KEY IS ALREADY ON. It is the
 * terminal just before the starter, under whatever the car draws with the key in.
 * On Luke's Camry that load sits under the 5 A REST_UNCERTAIN line, so the record is
 * clean, but v_rest reads ~0.15 V under the battery's rested voltage: the gate took
 * the charge from it and refused 18 of the car's 36 cold-soak starts as LowSoc, where
 * the app's anchored gate refuses about 1 (OPEN_WORK E44).
 *
 * So the gate may take the charge from the board's own coulomb counter instead, but
 * only when every one of these holds - each is a way the counter can be wrong:
 *   - it is anchored by a 12-HOUR reading (AnchorKind Rested12h). A 65-minute anchor
 *     read 17-186 mV high on 733a (2-23 points), more than the error being fixed;
 *   - the anchor has a wall-clock epoch, at or after the commissioned install date -
 *     a reading of THIS battery, not the one in the bin (E45 item 1);
 *   - its age is known and at most kSohCounterMaxAgeS (24 h);
 *   - nothing has charged the battery since the anchor (no Charging or
 *     RunningNotCharging pass, no pass charging at 0.5 A or more): the count is
 *     discharge alone, where the uncertain charge-efficiency gains (0.70-0.90 seeds,
 *     the Corolla's count ran 3-4 points above each following rest) never enter;
 *   - the current guard refused nothing since the anchor (the count has no holes);
 *   - a capacity is commissioned.
 * And then not the count itself but its LOWER BOUND: the count less kSohCounterDriftA
 * (0.2 A, the MAX40056's worst-case offset through the 100 uOhm shunt before any zero -
 * CLAUDE.md) integrated over the anchor's age. At 24 h on a 50 Ah battery that is 9.6
 * points; on the Camry's nights (anchor ~3.5-6.5 h before the morning start) 1.4-2.6.
 * The bound is generous on purpose: both car boards' zeros are forced and one was
 * taken in a park, so the offset is not known to be small.
 *
 * ⚠️ FLOODED ONLY (review R-F1, lead's decision on Chris's delegation, 2026-11-20): the
 * Flooded table is the validated domain. The 0.2 A x age deduction covers the current
 * offset, not the 12-hour anchor's OWN settling, which on the Corolla's AGM went on
 * 12.519 V at 12.31 h -> 12.497 V at 19.0 h (ce4a 11-17): 2.1 points, more than the
 * 1.8-point margin of the one AGM start it would have admitted (#9). AGM, EFB and Gel
 * judge v_rest exactly as 0.46.0.
 *
 * Anything else: NaN, and the gate judges v_rest exactly as before. Which starts this
 * admits changed (a v_rest under 70 % with a fresh counter over it), so it is a
 * loosening of the SOC test: the evidence is in the PR and at the vectors.
 * -------------------------------------------------------------------------- */
constexpr double kSohCounterMaxAgeS = 24.0 * 3600.0;
constexpr float  kSohCounterDriftA  = 0.2f;

struct SohCounter {
  bool     anchored = false;
  bool     anchor12h = false;         // the anchor is a 12-hour (TrueRested) reading
  uint32_t anchorEpoch = 0;           // 0 = no trustworthy wall clock when it was taken
  uint32_t installedAt = 0;           // the commissioned install date, 0 = none
  double   ageS = -1.0;               // negative = unknown
  bool     chargedSinceAnchor = true; // unknown counts as charged
  bool     currentRefused = true;
  float    socPct = NAN;
  float    capacityAh = 0.0f;
  uint8_t  chem = 0xFF;               // the commissioned chemistry byte; only 0 (Flooded) qualifies
};

enum class SohCounterWhy : uint8_t {
  Used = 0, NotAnchored, Not12h, NoEpoch, OtherBattery, AgeUnknown, TooOld, Charged, Refused, NoCapacity,
  NotFlooded,   // AGM / EFB / Gel / unknown: v_rest as 0.46.0
  NoLatch,      // no parked or key-on pass (engine off) latched in the 2 min before this crank's trigger
};

inline const char* sohCounterWhyName(SohCounterWhy w) {
  switch (w) {
    case SohCounterWhy::Used:         return "counter";
    case SohCounterWhy::NotAnchored:  return "v_rest (counter not anchored)";
    case SohCounterWhy::Not12h:       return "v_rest (anchor is not a 12-hour reading)";
    case SohCounterWhy::NoEpoch:      return "v_rest (anchor has no clock)";
    case SohCounterWhy::OtherBattery: return "v_rest (anchor predates the install date)";
    case SohCounterWhy::AgeUnknown:   return "v_rest (anchor age unknown)";
    case SohCounterWhy::TooOld:       return "v_rest (anchor over 24 h old)";
    case SohCounterWhy::Charged:      return "v_rest (charged since the anchor)";
    case SohCounterWhy::Refused:      return "v_rest (current refused since the anchor)";
    case SohCounterWhy::NoCapacity:   return "v_rest (no capacity)";
    case SohCounterWhy::NotFlooded:   return "v_rest (not a Flooded battery)";
    case SohCounterWhy::NoLatch:      return "v_rest (no engine-off pass latched before this crank, or another crank since)";
  }
  return "?";
}

/** The counter's lower-bound charge for the gate, percent; NaN (and *why) when it may not be used. */
inline float sohCounterSocPct(const SohCounter& c, SohCounterWhy* why = nullptr) {
  SohCounterWhy w = SohCounterWhy::Used;
  if (c.chem != 0u)                                             w = SohCounterWhy::NotFlooded;
  else if (!c.anchored || !isfinite(c.socPct))                  w = SohCounterWhy::NotAnchored;
  else if (!c.anchor12h)                                        w = SohCounterWhy::Not12h;
  else if (c.anchorEpoch == 0u)                                 w = SohCounterWhy::NoEpoch;
  else if (c.installedAt == 0u || c.anchorEpoch < c.installedAt) w = SohCounterWhy::OtherBattery;
  else if (!(c.ageS >= 0.0) || !isfinite(c.ageS))               w = SohCounterWhy::AgeUnknown;
  else if (c.ageS > kSohCounterMaxAgeS)                         w = SohCounterWhy::TooOld;
  else if (c.chargedSinceAnchor)                                w = SohCounterWhy::Charged;
  else if (c.currentRefused)                                    w = SohCounterWhy::Refused;
  else if (!(c.capacityAh > 0.0f))                              w = SohCounterWhy::NoCapacity;
  if (why) *why = w;
  if (w != SohCounterWhy::Used) return NAN;
  const double driftPct = (double)kSohCounterDriftA * (c.ageS / 3600.0) / (double)c.capacityAh * 100.0;
  return (float)((double)c.socPct - driftPct);
}

/**
 * May a figure latched at `latchMs` stand for a crank triggered at `triggerMs` (both
 * millis())? Only one taken at most kSohLatchBeforeMs before the trigger, or within
 * kSohLatchAfterMs after it (the classifier can trail the sampler's trigger by a pass).
 * main.cpp latches only on engine-off passes (car::preCrankPass), so nothing taken
 * after the starter engaged can qualify; this bounds how STALE the figure may be.
 */
constexpr uint32_t kSohLatchBeforeMs = 120000u;
constexpr uint32_t kSohLatchAfterMs  = 1000u;
inline bool sohLatchInWindow(uint32_t triggerMs, uint32_t latchMs) {
  const int32_t before = (int32_t)(triggerMs - latchMs);   // + = latched before the trigger
  return before >= -(int32_t)kSohLatchAfterMs && before <= (int32_t)kSohLatchBeforeMs;
}

/**
 * `counterSocPct` is sohCounterSocPct()'s result: finite = judge the charge on it,
 * NaN = on v_rest as before. Every other test, and the order, is unchanged.
 */
inline SohGate sohGate(float rInt, uint16_t flags, bool tempValid, float tempC,
                       float vRest, uint8_t chem, float cca, float counterSocPct) {
  if (!isfinite(rInt) || rInt <= 0.0f)         return SohGate::NoRint;
  if (flags & kSohRejectCflags)                return SohGate::BadFlags;
  if (!tempValid || !isfinite(tempC))          return SohGate::NoTemp;
  if (tempC <= 0.0f)                           return SohGate::Cold;
  if (!isfinite(vRest) || vRest < kSohMinRestV) return SohGate::LowRest;
  const float soc = isfinite(counterSocPct) ? counterSocPct : socFromOcv(vRest, chem, tempC);
  if (!(soc > kSohMinSocPct))                  return SohGate::LowSoc;
  if (!(cca > 0.0f))                           return SohGate::NoCca;
  return SohGate::Ok;
}

/** The v_rest-only gate (every caller before E45, and the boot-time evaluation). */
inline SohGate sohGate(float rInt, uint16_t flags, bool tempValid, float tempC,
                       float vRest, uint8_t chem, float cca) {
  return sohGate(rInt, flags, tempValid, tempC, vRest, chem, cca, NAN);
}

inline const char* sohGateName(SohGate g) {
  switch (g) {
    case SohGate::Ok:       return "ok";
    case SohGate::NoRint:   return "no-rint";
    case SohGate::BadFlags: return "bad-flags";
    case SohGate::NoTemp:   return "no-temp";
    case SohGate::Cold:     return "cold";
    case SohGate::LowRest:  return "low-rest";
    case SohGate::LowSoc:   return "low-soc";
    case SohGate::NoCca:    return "no-cca";
  }
  return "?";
}

/* ---- CDR formula, comparison only ---------------------------------------- *
 * Everything from here to sohFromR0 is the CDR's own SOH arithmetic, kept so it
 * can be compared against the ratio form on real data. NOT the published SOH
 * since 0.28.
 *
 * ⚠️ THE CDR SLIDE SAYS "R_new ~= 2160 / CCA" AND THAT NUMBER IS ALMOST
 * CERTAINLY THE COULOMB CONSTANT PASTED BY MISTAKE - 2160 is K_25 for the 600
 * CCA example three slides earlier. Derived properly from the CCA definition,
 * which is the current a battery sustains for 30 s at -18 C without falling
 * below 7.2 V:
 *
 *     R_new = (V_rest - 7.2) / CCA = 5.4 / CCA ohms   (V_rest 12.6)
 *
 * 600 CCA -> 9.0 mOhm, which is the UNDERATED endpoint; the rule of thumb
 * above derates it by 0.42 to 3.78 mOhm. Under the CDR's linear SOH a 9.0 mOhm
 * R_new saturated: every real battery on the fleet (5-6 mOhm) came out above
 * 100 % and clamped. Sampler.cpp's cca_est still uses the 5.4 V endpoint and
 * its round trip with rNewCcaEndpoint is kept as a self-consistency check.
 * -------------------------------------------------------------------------- */
enum class RNewMethod : uint8_t {
  CcaEndpoint = 0,  // (V_rest - 7.2) / CCA  -- derived, underated
  CdrSlide    = 1,  // 2.160 / CCA           -- the slide, units fixed
};

/**
 * The CDR slide's constant. ⚠️ UNIT BUG FIXED 2026-10-01: this was `2160.0f /
 * cca`, i.e. 3.6 OHM for 600 CCA, which no reading of the slide intends; the
 * slide's figure is in milliohms, so 2.160/CCA ohm = 3.6 mOhm. Kept so the two
 * can be compared on real data; never the published R_new.
 */
inline float rNewCdrSlide(float cca) {
  return (cca > 1.0f) ? (2.160f / cca) : NAN;
}

/** Derived from the CCA definition, underated. See the note above. */
inline float rNewCcaEndpoint(float cca) {
  return (cca > 1.0f) ? (5.4f / cca) : NAN;
}

inline float rNewFromCca(float cca, RNewMethod m = RNewMethod::CcaEndpoint) {
  return (m == RNewMethod::CdrSlide) ? rNewCdrSlide(cca) : rNewCcaEndpoint(cca);
}

/**
 * CDR: SOH = 100 - ((R0 - R_new) / R_new) * 100, and "SOH = 0% when R0 is
 * twice the R_new resistance" - which the same expression already gives, so
 * the two statements agree and the clamp is only for beyond-dead batteries.
 * Comparison only: it saturates at 100 for any R0 below R_new.
 *
 * ⚠️ SINCE 0.40.0 THIS IS THE PUBLISHED ARITHMETIC TOO - sohRatioPct computes
 * the same 100 * (2 - R0 / R_new) (soh_vectors pins them equal). What stays
 * comparison-only is pairing it with the 5.4/CCA endpoint or the slide's
 * constant; the published SOH divides by rintrend::rNewOf.
 */
inline float sohFromR0(float r0, float rNew) {
  if (!isfinite(r0) || !isfinite(rNew) || rNew <= 0.0f) return NAN;
  const float soh = 100.0f - ((r0 - rNew) / rNew) * 100.0f;
  return soh < 0.0f ? 0.0f : (soh > 100.0f ? 100.0f : soh);
}

/**
 * The Rin EMA: R0 = kR0NewWeight * R_measured + (1 - kR0NewWeight) * R_last.
 * First reading seeds itself.
 *
 * ⚠️ 5 % NEW / 95 % OLD SINCE 0.40.0 (Chris, req #1, 2026-10-27: "5% new and
 * 90% old" - which does not sum to 1; 95 % is the only completion that is an
 * EMA). The CDR's 0.25 / 0.75 moved a quarter of the way per crank; at 0.05 a
 * single crank moves it a twentieth, and the time constant is ~20 gated
 * cranks. It was never a median of anything - this has been an EMA since the
 * CDR. Only rintrend::fold calls it, on the persisted baseline.
 */
constexpr float kR0NewWeight = 0.05f;
inline float smoothR0(float rMeasured, float rLast) {
  if (!isfinite(rLast)) return rMeasured;
  return kR0NewWeight * rMeasured + (1.0f - kR0NewWeight) * rLast;
}

/**
 * CDR predictive start: the engine turns if the terminal voltage stays above
 * the starter's minimum under the expected crank draw.
 *
 *   V_rest - (R_at_temp * I_crank) > V_car_start
 */
inline bool willStart(float vRest, float r0At25, float tempC,
                      float iCrank, float vCarStart) {
  const float rAtTemp = r0At25 * tempFactor(tempC);
  return (vRest - rAtTemp * fabsf(iCrank)) > vCarStart;
}

/* ------------------------------------------------------------------ *
 * End of life
 * ------------------------------------------------------------------ */

/**
 * CDR: "A large dR0 is a huge signifier of a battery nearing its EOL.
 * (Filtered discrete moving derivative)".
 *
 * Ohms per day, from a filtered first difference. Days rather than seconds
 * because plate degradation is a seasonal process and a per-second slope is
 * all noise.
 */
inline float dR0PerDay(float r0Now, float r0Then, float secondsBetween) {
  if (!(secondsBetween > 3600.0f)) return NAN;  // under an hour is noise
  return (r0Now - r0Then) / (secondsBetween / 86400.0f);
}

/**
 * Days until SOH reaches zero, at the present rate of decay.
 *
 * ⚠️ RETURNS NAN WHEN THE BATTERY IS NOT DEGRADING, AND THAT IS THE ANSWER.
 * A flat or improving trend extrapolates to "infinity days", which a UI will
 * happily render as a number. There is no honest finite estimate from a
 * non-negative slope, and "we cannot tell yet" is the truthful thing to show.
 */
inline float daysToEol(float r0Now, float rNew, float dPerDay) {
  if (!isfinite(dPerDay) || dPerDay <= 0.0f) return NAN;
  const float rDead = 2.0f * rNew;          // SOH = 0 by the definition above
  if (r0Now >= rDead) return 0.0f;
  return (rDead - r0Now) / dPerDay;
}

}  // namespace est
