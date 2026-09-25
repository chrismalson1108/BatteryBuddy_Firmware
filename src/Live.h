// The latest estimates, shared between the loop that computes them and the BLE
// layer that reports them.
//
// ⚠️ A PLAIN SHARED BLOCK RATHER THAN THE BLE LAYER REACHING INTO THE
// ESTIMATORS. Ble.cpp is a library under lib/ and has no business knowing that
// a coulomb tracker exists; and the estimators run on the loop task while
// packTelemetry runs from the BLE callback, so anything richer than
// "write whole values, read whole values" invites a torn read across tasks.
// Each field is a single 32-bit word, written in one store and read in one
// load, which on Xtensa is atomic. NaN is the only "not computed" marker -
// there is no separate validity flag to fall out of step with the value.

#pragma once
#include <math.h>
#include <stdint.h>

namespace live {

struct Estimates {
  float   socPct   = NAN;   // continuous coulomb count, corrected by OCV
  float   sohPct   = NAN;   // from the most recent qualifying crank
  float   r0Ohm    = NAN;   // temperature-normalised internal resistance
  float   ocvPct   = NAN;   // SOC implied by the last rested OCV, for comparison
  uint8_t carState = 0;     // car::State
};

/** The one instance. */
inline Estimates& get() {
  static Estimates e;
  return e;
}

}  // namespace live
