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
 * exotic one.
 */
inline float ocvExtrapolate(float v0, float v1, float v2) {
  const float denom = v0 - 2.0f * v1 + v2;
  if (!isfinite(denom) || fabsf(denom) < 1e-4f) return v2;
  const float ocv = (v0 * v2 - v1 * v1) / denom;
  // A geometric extrapolation can overshoot on noise; it can never be outside
  // the plausible resting range of a 12 V lead-acid pack.
  if (!isfinite(ocv) || ocv < 10.5f || ocv > 13.5f) return v2;
  return ocv;
}

/**
 * Rested OCV -> state of charge, percent.
 *
 * CDR: "Rested Voc to SOC% - very linear relation", 11.82 V at 0% to 12.80 V
 * at 100% (Qays et al. 2020, reproduced in the CDR).
 */
inline float socFromOcv(float ocv) {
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

/**
 * The resistance a HEALTHY battery of this rating should show, in ohms.
 *
 * ⚠️ THE CDR SLIDE SAYS "R_new ~= 2160 / CCA" AND THAT NUMBER IS ALMOST
 * CERTAINLY THE COULOMB CONSTANT PASTED BY MISTAKE - 2160 is K_25 for the 600
 * CCA example three slides earlier. Derived properly from the CCA definition,
 * which is the current a battery sustains for 30 s at -18 C without falling
 * below 7.2 V:
 *
 *     R_new = (V_rest - 7.2) / CCA = 5.4 / CCA ohms   (V_rest 12.6)
 *
 * 600 CCA -> 9.0 mOhm. The slide's 2160/CCA gives 3.6 - which is 2.5x lower,
 * and since SOH = 100 - (R0 - R_new)/R_new * 100, a too-small R_new makes every
 * healthy battery look catastrophically degraded. Sampler.cpp's own cca_est
 * already uses the 5.4 V endpoint, so this keeps the firmware self-consistent:
 * feed cca_est back in and SOH of a new battery is 100.
 *
 * FLAGGED FOR THE TEAM rather than silently chosen - see the report.
 */
enum class RNewMethod : uint8_t {
  CcaEndpoint = 0,  // (V_rest - 7.2) / CCA  -- derived, default
  CdrSlide    = 1,  // 2160 / CCA            -- as literally printed
};

/** The CDR slide as printed, kept so the two can be compared on real data. */
inline float rNewCdrSlide(float cca) {
  return (cca > 1.0f) ? (2160.0f / cca) : NAN;
}

/** Derived from the CCA definition. See the note above. */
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
 */
inline float sohFromR0(float r0, float rNew) {
  if (!isfinite(r0) || !isfinite(rNew) || rNew <= 0.0f) return NAN;
  const float soh = 100.0f - ((r0 - rNew) / rNew) * 100.0f;
  return soh < 0.0f ? 0.0f : (soh > 100.0f ? 100.0f : soh);
}

/** CDR: R0 = 0.25 * R_measured + 0.75 * R_last. First reading seeds itself. */
inline float smoothR0(float rMeasured, float rLast) {
  if (!isfinite(rLast)) return rMeasured;
  return 0.25f * rMeasured + 0.75f * rLast;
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
