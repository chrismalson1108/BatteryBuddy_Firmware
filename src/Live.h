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

/* ------------------------------------------------------------------ *
 * The RAW inputs those estimates were computed from.
 *
 * ⚠️ THE BOARD REPORTED ANSWERS AND THREW AWAY THE QUESTIONS. Everything
 * above is a conclusion: a percentage, a normalised resistance. Once those are
 * all that leaves the device, no later version of the maths can ever be run
 * over recorded history - a change to the temperature curve or the efficiency
 * model applies going forward only, and two methods can never be compared on
 * the same real data. On a project whose deliverable IS the algorithm, that is
 * the wrong way round.
 *
 * Chris: "we should be doing that with everything that we calculate... so we
 * can always download and use this data to alter our algorithms."
 *
 * So these are the accumulators themselves, unnormalised and undivided:
 * amp-seconds in and out, the learned gain table, and the rested voltage the
 * anchor came from with the temperature it was measured at.
 *
 * ⚠️ SAME WHOLE-WORD RULE AS ABOVE. Written by the loop task, read from the
 * BLE callback, no lock. Every field is one 32-bit word. The gain arrays are
 * read as eight independent words and a torn read would mix two generations of
 * one table - harmless here, because a gain moves by 10% of its error per
 * learn and any mixture of two adjacent generations is still a usable table.
 * ------------------------------------------------------------------ */
struct RawState {
  float    tripChgAs = 0.0f;   // amp-seconds INTO the battery this trip
  float    tripDsgAs = 0.0f;   // amp-seconds OUT, kept negative
  // Since the engine last stopped. parkAs is everything taken out (what SOC
  // needs); parkRestAs counts only genuinely quiescent passes (what a
  // parasitic fault shows up in). Both negative.
  float    parkAs = 0.0f;
  uint32_t parkSeconds = 0;
  float    parkRestAs = 0.0f;
  uint32_t parkRestSeconds = 0;
  uint8_t  parkOpen = 0;
  float    gainsChg[4] = { NAN, NAN, NAN, NAN };
  float    gainsDsg[4] = { NAN, NAN, NAN, NAN };
  float    lastOcvVolts = NAN; // the rested terminal voltage the anchor used
  float    lastOcvTempC = NAN; // and the temperature it was measured at
  uint32_t lastOcvEpoch = 0;   // 0 = never, or no clock at the time
  uint32_t lastOcvRestedS = 0; // how long it had been resting
  uint32_t stateSavedAt = 0;   // epoch of the last NVS snapshot
  uint32_t reboots = 0;        // how many times this board has come up
  float    ratedCca = NAN;     // the capacity the tracker is scaled to
  /* ---- how the last OCV was arrived at, and from what ------------------- *
   * ⚠️ THE METHOD IS PART OF THE MEASUREMENT. An OCV extrapolated from three
   * 20-minute windows and one read after a 12-hour rest are different claims
   * with different errors, and storing the number without saying which makes
   * them indistinguishable afterwards - which is exactly when it matters,
   * because the whole point of keeping both is measuring one against the
   * other.
   * ----------------------------------------------------------------------- */
  uint8_t  ocvMethod = 0;      // ocvw::Method
  float    ocvV0 = NAN, ocvV1 = NAN, ocvV2 = NAN;
  /** The extrapolation, kept even after a 12-hour reading supersedes it. */
  float    ocvExtrapolated = NAN;
  uint8_t  anchored = 0;
  /**
   * The board's OWN rest timer, and whether it is running.
   *
   * ⚠️ NOT lastOcvRestedS. That one is the rest BEHIND the last reading, so it
   * is zero until a reading exists - which makes it useless as the one thing
   * somebody standing next to a parked car actually wants: how far through the
   * 65 minutes the CDR extrapolation needs. The app had no way to show that at
   * all, and inferred it from its own timer, which only advances while the
   * phone is connected.
   *
   * Resets to zero the moment the car leaves Resting, and on every reboot -
   * which is exactly the behaviour that has to be visible, because 14 reboots
   * in one session is why no reading ever landed.
   */
  uint8_t  resting = 0;
  uint32_t restedS = 0;
};

inline RawState& raw() {
  static RawState r;
  return r;
}

/** The one instance. */
inline Estimates& get() {
  static Estimates e;
  return e;
}

}  // namespace live
