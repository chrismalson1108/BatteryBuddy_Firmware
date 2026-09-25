// The CDR's open-circuit-voltage method: three averaged windows, extrapolated.
//
// Pure, so test/ocvwindows_vectors.cpp runs it on the host:
//   c++ -std=c++17 -O1 -Wall -o /tmp/ocv test/ocvwindows_vectors.cpp && /tmp/ocv
//
// ⚠️ THE FIRMWARE WAS NOT DOING THIS. est::ocvExtrapolate has existed and been
// unit-tested since the estimators were written, and nothing ever called it -
// the fourth thing in this project written, covered and never wired up. What
// main.cpp actually did was wait 30 minutes and take the instantaneous rest
// voltage, which is a different and worse measurement.
//
// How much worse, from the CDR's own recovery curve: the true rested value is
// 12.3514 V and at 30 minutes the terminal is around 12.29 V. That is 61 mV
// low, and on a 0.98 V state-of-charge span it is SIX POINTS, in the same
// direction every single time. A consistent bias is the kind of error that
// never looks like an error - the battery just always reads a bit flat.
//
// THE METHOD. Lead-acid terminal voltage relaxes asymptotically after a load
// is removed, so three equally spaced averages let you solve for the asymptote
// instead of waiting for it:
//
//     V_OCV = (V0*V2 - V1^2) / (V0 - 2*V1 + V2)
//
// with V0, V1, V2 averaged over 5-25, 25-45 and 45-65 minutes. The first five
// minutes are discarded because the surface charge is collapsing fastest there
// and the curve is least like the model. The CDR measured 0.3% against a
// 12-hour rest.
//
// ⚠️ THREE TIERS, AND THE THIRD ONE IS THE TRUTH. Under 65 minutes there is no
// estimate at all - a partial curve fitted to this formula can produce
// anything, including a negative denominator. From 65 minutes the
// extrapolation stands. Past 12 hours the battery IS rested and the direct
// reading replaces it. When both exist for one rest they are BOTH kept, which
// is what lets the 0.3% claim be checked against real data rather than cited.

#pragma once
#include <math.h>
#include <stdint.h>
#include "Estimate.h"

namespace ocvw {

// The CDR's windows, in milliseconds since the load came off.
constexpr uint32_t kSettleMs = 5u  * 60u * 1000u;   // discarded
constexpr uint32_t kW0EndMs  = 25u * 60u * 1000u;
constexpr uint32_t kW1EndMs  = 45u * 60u * 1000u;
constexpr uint32_t kW2EndMs  = 65u * 60u * 1000u;

// Past this the battery is rested by the CDR's own definition and the terminal
// voltage IS the open-circuit voltage.
constexpr uint32_t kTrueRestMs = 12u * 3600u * 1000u;

// ⚠️ A WINDOW WITH ALMOST NOTHING IN IT IS NOT AN AVERAGE. The ADC is duty
// cycled while resting and the board can be asleep or busy, so a window can
// close having seen a handful of samples. Twenty minutes should contribute
// thousands; below this the mean is noise and the extrapolation built on it is
// worse than no answer.
constexpr uint32_t kMinSamplesPerWindow = 60;

enum class Method : uint8_t {
  None        = 0,   // not rested long enough to say anything
  Extrapolated = 1,  // the three-window fit, 65 min and up
  TrueRested   = 2,  // 12 h and up, measured directly
};

struct Result {
  Method  method = Method::None;
  float   volts = NAN;        // what to use as the OCV
  float   v0 = NAN, v1 = NAN, v2 = NAN;
  /** Kept alongside the truth once both exist, so the error is measurable. */
  float   extrapolated = NAN;
  uint32_t restedMs = 0;
};

/**
 * Accumulates the three windows across one rest.
 *
 * Reset when the car stops resting. Fed a voltage and the time since the load
 * came off; it does not care how often.
 */
class Windows {
 public:
  void reset() { *this = Windows{}; }

  void add(uint32_t restedMs, float volts) {
    if (!isfinite(volts) || volts <= 0.0f) return;
    rested_ms_ = restedMs;
    if (restedMs < kSettleMs) return;
    if (restedMs < kW0EndMs)      { s0_ += volts; ++n0_; }
    else if (restedMs < kW1EndMs) { s1_ += volts; ++n1_; }
    else if (restedMs < kW2EndMs) { s2_ += volts; ++n2_; }
    else                          { last_ = volts; }   // past the windows
  }

  /**
   * ⚠️ THE THIRD WINDOW MUST HAVE ENDED, NOT MERELY BE WELL POPULATED. A
   * sample count alone passes at 64 minutes, when V2 is missing its last and
   * highest minute - the curve is still climbing, so a short window biases V2
   * low and the extrapolated asymptote with it. The CDR specifies 45-65; the
   * clock decides, and the sample counts only reject windows the board slept
   * through.
   */
  bool windowsComplete() const {
    return rested_ms_ >= kW2EndMs
        && n0_ >= kMinSamplesPerWindow && n1_ >= kMinSamplesPerWindow
        && n2_ >= kMinSamplesPerWindow;
  }

  /**
   * What can be said right now.
   *
   * `liveVolts` is the present terminal reading, used only for the 12-hour
   * tier - by then the windows are long closed and the battery is rested, so
   * the instantaneous value is the answer rather than an input to a fit.
   */
  Result evaluate(float liveVolts) const {
    Result r;
    r.restedMs = rested_ms_;
    r.v0 = n0_ ? (float)(s0_ / n0_) : NAN;
    r.v1 = n1_ ? (float)(s1_ / n1_) : NAN;
    r.v2 = n2_ ? (float)(s2_ / n2_) : NAN;

    if (windowsComplete()) {
      const float e = est::ocvExtrapolate(r.v0, r.v1, r.v2);
      // ⚠️ SANITY-BOUND THE FIT. The denominator goes to zero on a flat curve
      // and the result runs away; est::ocvExtrapolate already falls back to V2
      // there, but a noisy near-flat curve can still throw the answer outside
      // anything a 12 V battery does. Refusing is better than publishing it.
      if (isfinite(e) && e > 10.0f && e < 14.0f) r.extrapolated = e;
    }

    if (rested_ms_ >= kTrueRestMs && isfinite(liveVolts) && liveVolts > 10.0f) {
      r.method = Method::TrueRested;
      r.volts  = liveVolts;
      return r;                     // extrapolated stays set if it was computed
    }
    if (isfinite(r.extrapolated)) {
      r.method = Method::Extrapolated;
      r.volts  = r.extrapolated;
    }
    return r;
  }

  uint32_t samples0() const { return n0_; }
  uint32_t samples1() const { return n1_; }
  uint32_t samples2() const { return n2_; }

 private:
  double   s0_ = 0, s1_ = 0, s2_ = 0;
  uint32_t n0_ = 0, n1_ = 0, n2_ = 0;
  uint32_t rested_ms_ = 0;
  float    last_ = NAN;
};

}  // namespace ocvw
