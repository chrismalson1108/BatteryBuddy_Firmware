// Which rested readings may anchor the coulomb counter (0.34.0, B2.6).
//
// PURE, NO ARDUINO: test/ocvanchor_vectors.cpp runs it on a host, and main.cpp's
// anchor block calls it (test/mainwiring_vectors.cpp pins that).
//
// ⚠️ ITS OWN HEADER, NOT Estimate.h. OcvWindows.h includes Estimate.h, so
// Estimate.h cannot include OcvWindows.h for ocvw::Method without a cycle that
// breaks whichever of the two a file happens to include first. This header sits
// above both and above Soc.h (for soc::AnchorKind). The function keeps the
// est:: namespace the plan names.
//
// Until 0.34.0 every OCV-method change called setSoc() - 65-minute results
// included, which on 733a read 17-186 mV high (9 accepted in 21 days, 4 of
// them ending at exactly 100 %) - and a NaN temperature was read as 25 C. Since
// 0.33.0 NaN is what a stuck sensor gives, so in winter that put 20-45 mV
// (2.4-6 points) of error into the anchor with nothing saying so. The rule now:
//
//   publish = m != None && isfinite(volts)
//   anchor  = publish && isfinite(tempC) && (m == TrueRested || !anchored)
//   kind    = TrueRested ? Rested12h : Rested65
//
// The reading is ALWAYS published (RawState lastOcv*, temperature NaN if so);
// only the anchor is refused, and RawState byte 2 bit 5 (kRawOcvUnanchored)
// says so.
//
// Why each refusal (plan B2.6, decisions D6 and D7):
//   - temperature: the error of assuming 25 C is 1.3 mV/C x |T - 25|, and the
//     tempco itself is uncertain up to 4.3 mV/C, so it has no useful bound;
//   - 65 minutes while anchored: its bias of +17..+186 mV (2-23 points) is
//     larger than a day of counter drift. A fresh or stale board (unanchored)
//     still gets a labelled, low-grade first anchor (kind Rested65).

#pragma once
#include <math.h>
#include <stdint.h>
#include "Estimate.h"
#include "OcvWindows.h"
#include "Soc.h"

namespace est {

/** Why the decision came out as it did - for the console's LOG line. */
enum class AnchorReason : uint8_t {
  None = 0,               // nothing to publish: no method, or the volts are not finite
  Anchored,               // published and anchored
  RefusedTempInvalid,     // published; the temperature is NaN (stuck, failed, absent)
  Refused65WhileAnchored, // published; a 65-minute result does not re-anchor an anchor
};

struct OcvAnchorDecision {
  bool publish = false;
  bool anchor = false;
  soc::AnchorKind kind = soc::AnchorKind::None;
  AnchorReason reason = AnchorReason::None;
};

inline OcvAnchorDecision ocvAnchorDecision(ocvw::Method m, float volts, float tempC, bool anchored) {
  OcvAnchorDecision d;
  d.publish = (m != ocvw::Method::None) && isfinite(volts);
  if (!d.publish) return d;
  d.kind = (m == ocvw::Method::TrueRested) ? soc::AnchorKind::Rested12h : soc::AnchorKind::Rested65;
  if (!isfinite(tempC)) {
    d.reason = AnchorReason::RefusedTempInvalid;
  } else if (m != ocvw::Method::TrueRested && anchored) {
    d.reason = AnchorReason::Refused65WhileAnchored;
  } else {
    d.anchor = true;
    d.reason = AnchorReason::Anchored;
  }
  return d;
}

inline const char* anchorReasonName(AnchorReason r) {
  switch (r) {
    case AnchorReason::None:                   return "none";
    case AnchorReason::Anchored:               return "anchored";
    case AnchorReason::RefusedTempInvalid:     return "not anchored: temperature not measured";
    case AnchorReason::Refused65WhileAnchored: return "not anchored: a 65-minute result does not replace an anchor";
  }
  return "?";
}

/**
 * The SOH gate's charge as of the last engine-off pass before a crank (E45 F1).
 * Pure, so test/sohlatch_vectors.cpp runs it on real crank waveforms; main.cpp
 * pollEstimators feeds it every pass with a reading, evaluateCrankForSoh reads it.
 *
 *   - `charged`: has anything charged the battery since the counter's anchor? A
 *     new anchor taken THIS boot starts it at "no"; anything else (unanchored, a
 *     restored anchor - its count lost up to ten minutes at the reset and what ran
 *     before it is not known) at "yes". Any Charging or RunningNotCharging pass, or
 *     a pass charging at ocvw::kWakeMaxChargeA (0.5 A) or more, sets it.
 *   - the latch: sohCounterSocPct() on every car::preCrankPass (engine off), so a
 *     crank is judged on the charge it started from, never on a pass from the ramp
 *     after the start (review R-F1).
 *   - ⚠️ AND ONLY FOR THE FIRST CRANK AFTER IT (review R-RC). After a start that
 *     stalls, or a no-start, the engine-on hold keeps every key-on pass from
 *     latching, so the recrank found the latch taken before the PREVIOUS crank -
 *     a figure that never saw that crank's ~0.25 Ah or the Charging between - and
 *     took the counter path where 0.46.0 refused on its depressed v_rest (cfae #36
 *     caught and stalled, #37 10.85 s later, 11-16 18:56Z, the new battery's first
 *     two starts). The first Cranking pass after a latch is recorded; a trigger
 *     more than kSohLatchAfterMs after it is a later crank and gets NoLatch.
 */
struct SohChargeLatch {
  bool     charged = true;
  uint32_t gen = 0;
  bool     valid = false;
  uint32_t ms = 0;
  float    socPct = NAN;
  SohCounterWhy why = SohCounterWhy::NotAnchored;
  bool     cranked = false;   // a Cranking pass came after the latch
  uint32_t crankMs = 0;       // ...the first one

  /** One pass. `c` is the counter now; its chargedSinceAnchor is ignored (the flag here is used). */
  void pass(car::State st, bool engineOn, float passA, uint32_t anchorGen, bool anchoredThisBoot,
            uint32_t nowMs, SohCounter c) {
    if (anchorGen != gen) { gen = anchorGen; charged = !anchoredThisBoot; }
    if (st == car::State::Charging || st == car::State::RunningNotCharging
        || (isfinite(passA) && passA >= ocvw::kWakeMaxChargeA)) charged = true;
    if (car::preCrankPass(st, engineOn)) {
      c.chargedSinceAnchor = charged;
      valid = true;
      ms = nowMs;
      socPct = sohCounterSocPct(c, &why);
      cranked = false;
    } else if (st == car::State::Cranking && valid && !cranked) {
      cranked = true;
      crankMs = nowMs;
    }
  }
  /** The anchor no longer describes the battery (a swap): the count is not discharge-only from it. */
  void markCharged() { charged = true; }
  /** The figure for a crank triggered at `triggerMs`; NaN with why NoLatch when none qualifies. */
  float forCrank(uint32_t triggerMs, SohCounterWhy* w) const {
    const bool laterCrank = cranked && (int32_t)(triggerMs - crankMs) > (int32_t)kSohLatchAfterMs;
    if (!valid || laterCrank || !sohLatchInWindow(triggerMs, ms)) { if (w) *w = SohCounterWhy::NoLatch; return NAN; }
    if (w) *w = why;
    return socPct;
  }
};

}  // namespace est
