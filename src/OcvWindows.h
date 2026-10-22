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

// ⚠️ A WINDOW WITH ALMOST NOTHING IN IT IS NOT AN AVERAGE. Duty cycling is
// disabled (CarState.h dutyFor returns {0,0} in every state); a window can
// still be thin after a reboot or a busy loop, so it can close having seen a
// handful of samples. Twenty minutes should contribute thousands; below this
// the mean is noise and the extrapolation built on it is worse than no answer.
constexpr uint32_t kMinSamplesPerWindow = 60;

// See Windows::looksLikeRelaxation.
constexpr float kMinFirstStepV  = 0.004f;   // 4 mV across the first 20 minutes
// ⚠️ 0.70, DOWN FROM 0.90 ON 2026-10-01 (cross:X-10, W2-006; Chris's call, a
// tightening). The remaining travel past V2 is d2*k/(1-k): at 0.90 the fit may
// sit NINE times the last step beyond the data, at 0.70 at most 2.33 times.
// On 733a the post-drive median d2/d1 is 1.250 (quartiles 0.997 / 1.617, the
// 37 first post-drive stretches, plan B2.4's measured set): the steps GROW
// after a drive, so 35 of 37 post-drive stretches are refused, and the refused
// values read 130-397 mV above V(12 h) on 10 of the 11 rests where a later
// 12-hour value exists (DATA_REVIEW_2026-10-20, ocv-1; +129.7..+412.5 mV on
// B2.4's stretch windows) - the 11th has an out-of-band formula (8.70 V,
// which falls back to V2). ⚠️ NOT EVERY REFUSED VALUE IS ABOVE V2: the raw formula
// lands above V2 on 28 of the 35 refusals (B2.4; 33 of 37 on B2.1's set). The
// other 7 fall and decelerate, only too slowly (0.70 < k < 1), with the formula
// BELOW V2 - the right side of a falling curve; the 0.70 cap alone refuses
// them, and they are what a looser cap would publish. The guard is right; do
// not loosen it. (This used to say every real rest had k between 0.29 and 0.51;
// the 733a data contradicts that.)
constexpr float kMaxDecayRatio  = 0.70f;    // step 2 must be meaningfully smaller
// The settled branch's non-accelerating allowance: |d2| <= |d1| + this.
constexpr float kSettledGrowthV = 0.0005f;  // half a millivolt

enum class Method : uint8_t {
  None        = 0,   // not rested long enough to say anything
  Extrapolated = 1,  // the three-window fit, 65 min and up
  TrueRested   = 2,  // 12 h and up, measured directly
  /**
   * Both window steps inside kMinFirstStepV: V2 reported as the OCV because
   * the limit of a flat sequence is the sequence - NOT a fit, and
   * looksLikeRelaxation was never consulted. A MEASURED terminal voltage at
   * 65 minutes, which the app qualifies below a fit, never above. Published
   * only when the steps are non-accelerating (see evaluate).
   */
  SettledTerminal = 3,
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

  /**
   * ⚠️ LATCHED ONCE THE THIRD WINDOW CLOSES (W2-009, 2026-10-01). millis()
   * wraps at 49.7 days and restedMs wraps with it, so on a bench or a
   * float-maintained battery the windows started a second lap and the mixed
   * means (one lap falling after a charge, one flat at the true rest) made a
   * fit that passed the guard and replaced a MEASURED 12-hour reading. After
   * kW2EndMs nothing is added to the windows and the rest clock never goes
   * back, so a TrueRested result cannot regress within one rest. last_ still
   * tracks the terminal.
   */
  void add(uint32_t restedMs, float volts) {
    if (!isfinite(volts) || volts <= 0.0f) return;
    if (closed_) {
      if (restedMs > rested_ms_) rested_ms_ = restedMs;   // saturate, never regress
      last_ = volts;
      return;
    }
    rested_ms_ = restedMs;
    if (restedMs < kSettleMs) return;
    if (restedMs < kW0EndMs)      { s0_ += volts; ++n0_; }
    else if (restedMs < kW1EndMs) { s1_ += volts; ++n1_; }
    else if (restedMs < kW2EndMs) { s2_ += volts; ++n2_; }
    else                          { closed_ = true; last_ = volts; }   // past the windows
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
  /**
   * Do these three windows actually describe a battery relaxing?
   *
   * The CDR's extrapolation is an Aitken limit on a geometric sequence, and it
   * is only meaningful when the samples ARE one: monotonic, and each step
   * smaller than the last. Given anything else it still returns a number, and
   * the number can be on the wrong side of the data.
   *
   * ⚠️ kMinFirstStepV EXISTS BECAUSE NOISE PASSES EVERY OTHER TEST. Three
   * readings a few tenths of a millivolt apart can be monotonic and
   * decelerating by chance, and the fit then divides by that noise. A real
   * relaxation over the first twenty minutes moves millivolts.
   *
   * ⚠️ kMaxDecayRatio BOUNDS HOW FAR THE ASYMPTOTE MAY BE. The remaining
   * travel past V2 is d2*k/(1-k), so a ratio near 1 puts the limit
   * arbitrarily far away on evidence that cannot support it.
   */
  static bool looksLikeRelaxation(float v0, float v1, float v2, float fit) {
    if (!isfinite(v0) || !isfinite(v1) || !isfinite(v2)) return false;
    const float d1 = v1 - v0;
    const float d2 = v2 - v1;
    if (fabsf(d1) < kMinFirstStepV) return false;          // nothing but noise
    if ((d1 > 0.0f) != (d2 > 0.0f)) return false;          // not monotonic
    const float k = fabsf(d2) / fabsf(d1);
    if (!(k < kMaxDecayRatio)) return false;               // flat or accelerating
    // The asymptote lies BEYOND the last window, in the direction of travel.
    return (d1 > 0.0f) ? (fit >= v2) : (fit <= v2);
  }

  Result evaluate(float liveVolts) const {
    Result r;
    bool settled = false;           // which branch filled r.extrapolated
    r.restedMs = rested_ms_;
    r.v0 = n0_ ? (float)(s0_ / n0_) : NAN;
    r.v1 = n1_ ? (float)(s1_ / n1_) : NAN;
    r.v2 = n2_ ? (float)(s2_ / n2_) : NAN;

    if (windowsComplete()) {
      // ⚠️ THE BAND IS APPLIED TO THE RAW FORMULA (B3.6; found by B2.4). e is
      // exactly est::ocvExtrapolate, whose out-of-band fallback is V2 - a
      // measured terminal voltage. That V2 used to reach the branch below, pass
      // the 10-14 V band (V2 in 10.0-10.5 or 13.5-14.0 V) and the wrong-side
      // test (e == V2), and go out as Extrapolated: 11.00 / 10.75 / 10.60 V
      // published 10.600 V as a fit whose true value is 10.375 V. `fit` refuses
      // it, as the app's own cdrWorkings ('band') and boardVerdict do.
      const float raw = est::ocvFormula(r.v0, r.v1, r.v2);
      const bool  fit = est::ocvFormulaInBand(raw);
      const float e   = fit ? raw : r.v2;
      // ⚠️ A PLAUSIBILITY BAND IS NOT A VALIDITY TEST, and this used to be only
      // `e > 10 && e < 14`. Measured on a real overnight rest, 2026-09-26:
      //
      //   V0 12.1797  V1 12.1781  V2 12.1755  ->  published 12.187 V
      //
      // The windows FALL but their steps GROW (-1.6 mV then -2.6 mV), so the
      // denominator went NEGATIVE (-1.0 mV) and the formula returned a value
      // ABOVE V2 - which for a falling curve is physically impossible. It sat
      // inside 10..14 V, so it passed, and it OVERWROTE a good reading taken
      // 2.5 hours earlier on a genuinely decaying curve.
      //
      // The cause is that by then the battery had been resting for hours: it
      // was no longer relaxing, just being drained by the 80-170 mA parasitic
      // load. Fitting a relaxation model to a slow linear discharge is
      // meaningless, and the arithmetic says so through the sign of the second
      // difference. So ask the shape, not just the magnitude.
      const float d1 = r.v1 - r.v0, d2 = r.v2 - r.v1;
      if (fabsf(d1) < kMinFirstStepV && fabsf(d2) < kMinFirstStepV) {
        // ⚠️ SETTLED IS NOT INVALID - BUT IT HAS TO BE SETTLED. When all three
        // windows sit inside the noise floor the battery has stopped moving,
        // and the limit of a flat sequence is the sequence - so V2 IS the
        // open-circuit voltage. The formula must not be handed sub-millivolt
        // steps: on the 22:45 rest it read -1.6 then -2.6 mV and returned a
        // value ABOVE all three.
        //
        // ⚠️ AND THE SAME 22:45 REST SHOWS WHY "UNDER THE FLOOR" IS NOT ENOUGH
        // (cross:X-10, 2026-10-01). -1.6 then -2.6 mV is a fall that is
        // SPEEDING UP: a battery being drained by the parasitic load, not one
        // that has settled. The V2 this branch published for it sat 43.6 mV
        // above the same battery's 12-hour reading the next day. The live
        // board's only anchor (12.6335/12.6325/12.6295: -1.0 then -3.0 mV) is
        // the same shape. So the branch asks the same question the fit does -
        // is this sequence converging? - in the only form sub-floor steps can
        // answer: same direction (or a zero step), and the second step no
        // larger than the first plus half a millivolt of noise. Anything else
        // is None. A board may go longer without an anchor; that is the
        // honest outcome.
        const bool sameSign = (d1 == 0.0f) || (d2 == 0.0f) || ((d1 > 0.0f) == (d2 > 0.0f));
        const bool nonAccelerating = fabsf(d2) <= fabsf(d1) + kSettledGrowthV;
        if (sameSign && nonAccelerating) {
          r.extrapolated = r.v2;
          settled = true;
        }
      } else if (fit && isfinite(e) && e > 10.0f && e < 14.0f
                 && looksLikeRelaxation(r.v0, r.v1, r.v2, e)) {
        r.extrapolated = e;
      }
    }

    if (rested_ms_ >= kTrueRestMs && isfinite(liveVolts) && liveVolts > 10.0f) {
      r.method = Method::TrueRested;
      r.volts  = liveVolts;
      return r;                     // extrapolated stays set if it was computed
    }
    if (isfinite(r.extrapolated)) {
      r.method = settled ? Method::SettledTerminal : Method::Extrapolated;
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
  bool     closed_ = false;        // the third window has ended; see add()
};

}  // namespace ocvw
