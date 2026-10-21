// ZeroTemp - the current zero corrected for the board's temperature, pure, so
// the host can test what AdcSense::updateZeroForTempAt does
// (test/adcsense_vectors.cpp; it had no test before 0.34.0, plan O13 / B3.6).
//
//   zeroNow = z + round((T - T0) * itc)        counts
//
// z is the stored zero, T0 the temperature it was taken at, itc the offset
// tempco set by `cal itc` (counts/degC; 0 = correction off).
//
// ⚠️ AN UNUSABLE TEMPERATURE HOLDS THE LAST CORRECTED ZERO; IT NO LONGER SNAPS
// TO THE STAMP (B3.6). With itc set, falling back to z is a step of
// (T_last - T0) * itc: at 77 counts/degC and 20 degC from the stamp that is
// 1540 counts, 220 mA, in one pass, and back again when the sensor answers.
// Over minutes the offset at the last valid temperature is closer to the truth
// than the offset at the stamp temperature, so the last value is held, and the
// time spent holding is counted (console `cal` prints it). At boot the held
// value is z itself (AdcSense sets zeroNow_ = z before the first correction).

#pragma once
#include <math.h>
#include <stdint.h>

namespace zerotemp {

/** The range a car can be in; outside it a finite reading is rubbish, not a temperature. */
inline bool usable(float c) { return isfinite(c) && c >= -45.0f && c <= 130.0f; }

/** Is the correction on? itc set AND a temperature recorded with the zero. */
inline bool correctionOn(float itc, float zeroTempC) { return itc != 0.0f && !isnan(zeroTempC); }

struct Next {
  int32_t zeroNow;
  bool    held;     // the temperature was unusable and the previous zeroNow was kept
};

/** The zero to use now, given the previous one (`prev`; z at boot). */
inline Next next(int32_t z, float itc, float zeroTempC, float nowC, int32_t prev) {
  if (!correctionOn(itc, zeroTempC)) return { z, false };
  if (!usable(nowC)) return { prev, true };
  return { z + (int32_t)lroundf((nowC - zeroTempC) * itc), false };
}

/**
 * Held time, accumulated between consecutive calls that both held. `heldMs`
 * is the running total, `wasHeld` the previous call's state, `dtMs` the time
 * since it. The first held call adds nothing (the hold starts there).
 */
inline uint32_t accumulate(uint32_t heldMs, bool wasHeld, bool isHeld, uint32_t dtMs) {
  if (!(wasHeld && isHeld)) return heldMs;
  return heldMs > UINT32_MAX - dtMs ? UINT32_MAX : heldMs + dtMs;
}

}  // namespace zerotemp
