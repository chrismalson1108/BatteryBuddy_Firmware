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
#include "CarState.h"
#include "Estimate.h"
#include "RestDespike.h"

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

// ---------------------------------------------------------------------------
// 0.41.0: THE 12-HOUR PROJECTION, FROM 2 TO 10 HOURS OF REST.
//
// Between the 65-minute fit and the 12-hour reading there used to be nothing:
// two methods, ten hours apart. The CDR's windows are horizon 0 of a family: for a
// horizon H, the same three equal windows in the same proportions - settle H/13,
// each window 4H/13 - so H = 65 min is exactly 5-25 / 25-45 / 45-65 minutes.
// Every horizon accumulates from the start of the rest; each is read once its
// last window has closed.
//
// ⚠️ A LONGER HORIZON PREDICTS THE 12-HOUR READING, NOT THE ASYMPTOTE. On the six
// clean 12-hour rests on Supabase (733a, 2026-10-03..19) the battery is still
// falling at 12 h under its 100-300 mA parasitic draw, so the CDR formula's
// limit - where the curve would end with NO draw - sits 10-45 mV under the
// value the board will read at 12 h. What the board calls rested (kTrueRestMs,
// Method::TrueRested) is that 12-hour reading, so that is what these predict: the
// same geometric model the formula assumes (window means V0, V1, V2 with ratio
// k = d2/d1), summed forward to t = 12 h instead of to infinity:
//
//     V(12 h) = V2 + d2 * k (1 - k^n) / (1 - k),  n = (12 h - centre of W2) / width
//
// A linear drain is the k -> 1 end of the same model, and a finite sum stays finite
// there: the travel is at most about n x |d2| however small or noisy the steps -
// which is why neither kMinFirstStepV nor kMaxDecayRatio applies here (see
// kMaxProjRatio): the formula divides by the second difference and can be thrown
// anywhere by noise, the finite sum cannot.
//
// The horizons: 65 min (the CDR's, published as before), then 2, 4, 6, 8, 10 h.
// 12 h is the measurement itself. Six sets of three windows, 432 bytes with the
// raw sums the dip filter's fallback needs.
constexpr uint8_t  kHorizons = 6;
constexpr uint32_t kHorizonEndMs[kHorizons] = {
  kW2EndMs, 2u * 3600000u, 4u * 3600000u, 6u * 3600000u, 8u * 3600000u, 10u * 3600000u,
};
constexpr uint32_t horizonSettleMs(uint32_t endMs) { return endMs / 13u; }
constexpr uint32_t horizonWidthMs(uint32_t endMs)  { return endMs / 13u * 4u; }
static_assert(horizonSettleMs(kHorizonEndMs[0]) == kSettleMs
              && kSettleMs + horizonWidthMs(kHorizonEndMs[0]) == kW0EndMs
              && kSettleMs + 2u * horizonWidthMs(kHorizonEndMs[0]) == kW1EndMs,
              "horizon 0 must be exactly the CDR's 5/25/45/65-minute windows");

// ⚠️ HOW SURE, AND WHY IT SHRINKS. A projection is a measurement (V2) plus a
// modelled remainder (V(12 h) - V2). The remainder is the part that can be wrong,
// so the stated uncertainty is that remainder plus kProjFloorV for what the model
// cannot see at all - the board's own resolution and a draw that changes after
// the last window. A later horizon has less of the 12 hours left to model and a
// curve that has slowed, so the remainder - and the uncertainty - shrinks towards
// the floor as the rest goes on: on the six clean 12-hour rests its median is
// 68 / 51 / 50 / 34 / 19 mV at 2 / 4 / 6 / 8 / 10 h, and it held the real error
// on 28 of 29 projections (docs/OCV_DESPIKE_2026-10-27.md). The floor, 2 mV, is
// the log's 1 mV quantisation twice. It is reported with the reading; it does not
// gate it (the anchor rules do).
constexpr float kProjFloorV = 0.002f;

// ⚠️ THE PROJECTION'S OWN RATIO CAP, NOT kMaxDecayRatio. 0.70 exists because the
// formula's remaining travel d2*k/(1-k) runs to infinity as k -> 1. The 12-hour sum
// cannot: at k = 1 it is n*d2, a straight line continued (n = 16.75 window widths
// from the 2 h horizon, 1.15 from the 10 h one). With the board's time-weighted
// windows, 733a's real rests run k = 0.74-0.88 from 4 h on - every one of them
// refused at 0.70, and every one a curve still slowing down. What is refused is a
// curve SPEEDING UP: steps more than 2 % larger than the last (2 %, not 0, so a
// linear drain measured in float - k = 1.0000x - is still a line; at k = 1.02 the
// 2 h horizon's travel is 19 % more than the line's, the 10 h one's 1 %).
// The CDR fit at 65 minutes keeps 0.70; do not loosen that one.
constexpr float kMaxProjRatio = 1.02f;

// ⚠️ OFF UNTIL THE APP CAN TELL A PROJECTION FROM A MEASUREMENT (review, 2026-10-27).
// The app writes every lastOcv* reading into ocv_readings with its rested_s and NO
// method column, and seeds the SOC from any row with rested_s >= 4 h as "measured
// at rest" (store.ts, SETTLED_REST_S). A 4-10 h projection published there would
// be stored and used as a measurement. Until the app decodes Method 4 and records
// the method, main.cpp computes every horizon and prints it on the console, and
// nothing new reaches the wire, NVS or the anchor. Flip this with that app change.
constexpr bool kPublishProjection = false;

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
  /**
   * 0.41.0: the three-window model of a LONGER horizon (2-10 h, `horizon` 1-5)
   * projected to the 12-hour reading - see kHorizonEndMs. A prediction, so it
   * anchors exactly as a 65-minute result does (soc::AnchorKind::Rested65: only
   * an unanchored counter); only TrueRested is a measurement.
   */
  Projected12h = 4,
};

struct Result {
  Method  method = Method::None;
  float   volts = NAN;        // what to use as the OCV
  float   v0 = NAN, v1 = NAN, v2 = NAN;
  /** Kept alongside the truth once both exist, so the error is measurable. */
  float   extrapolated = NAN;
  uint32_t restedMs = 0;
  /** Which kHorizonEndMs the windows above are: 0 the CDR's 65 minutes. */
  uint8_t horizon = 0;
  /** Projected12h only: +/- volts, see kProjFloorV. NaN otherwise. */
  float   uncertainty = NAN;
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
   * ⚠️ LATCHED ONCE THE LAST HORIZON'S THIRD WINDOW CLOSES (W2-009, 2026-10-01;
   * at 65 minutes until 0.41.0, at 10 hours since). millis()
   * wraps at 49.7 days and restedMs wraps with it, so on a bench or a
   * float-maintained battery the windows started a second lap and the mixed
   * means (one lap falling after a charge, one flat at the true rest) made a
   * fit that passed the guard and replaced a MEASURED 12-hour reading. After
   * that nothing is added to the windows and the rest clock never goes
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
    // ⚠️ THROUGH THE DIP FILTER, A BIN AT A TIME (0.41.0, RestDespike.h). A
    // sample opens a new bin when it is past the current one; the closed bin goes
    // to the filter, which hands the windows each bin as measured or, inside a dip
    // that came back, as the straight line across it.
    const uint32_t t = restedMs - restedMs % despike::kBinMs;
    if (bin_.n && t != bin_.tMs) closeBin();
    if (t >= kHorizonEndMs[kHorizons - 1]) {
      // Past the last horizon: nothing more can return to say a held bin was a
      // dip, so it is kept as measured, and the windows latch.
      if (despike_) filter_.flush(Sink{this});
      closed_ = true;
      last_ = volts;
      return;
    }
    if (!bin_.n) bin_.tMs = t;
    bin_.sum += volts;
    ++bin_.n;
  }

  /** Test hook: false feeds the windows the raw bins, as before 0.41.0. */
  void setDespike(bool on) { despike_ = on; }
  uint32_t despikedBins() const { return filter_.removedBins(); }
  uint32_t despikedSamples() const { return filter_.removedSamples(); }

  /**
   * ⚠️ THE THIRD WINDOW MUST HAVE ENDED, NOT MERELY BE WELL POPULATED. A
   * sample count alone passes at 64 minutes, when V2 is missing its last and
   * highest minute - the curve is still climbing, so a short window biases V2
   * low and the extrapolated asymptote with it. The CDR specifies 45-65; the
   * clock decides, and the sample counts only reject windows the board slept
   * through.
   */
  bool windowsComplete() const { return horizonComplete(0); }

  /**
   * ⚠️ "ENDED" ALSO MEANS THE FILTER HAS LET GO OF IT (0.41.0). The bin being
   * filled, or one held as a possible dip, has not reached the windows; until it
   * does, the last window is short, exactly as above. A bin is held at most
   * kMaxRunBins bins after it closes.
   */
  bool horizonComplete(uint8_t h) const {
    return h < kHorizons && rested_ms_ >= kHorizonEndMs[h] && heldFromMs() >= kHorizonEndMs[h]
        && n_[h][0] >= kMinSamplesPerWindow && n_[h][1] >= kMinSamplesPerWindow
        && n_[h][2] >= kMinSamplesPerWindow;
  }

  /** Despiked, unless the filter replaced too much of it (despike::kMaxReplacedPct). */
  float windowMean(uint8_t h, uint8_t w) const {
    if (h >= kHorizons || w >= 3 || !n_[h][w]) return NAN;
    const bool tooMuch = (uint64_t)rep_[h][w] * 100u > (uint64_t)n_[h][w] * despike::kMaxReplacedPct;
    return (float)((tooMuch ? raw_[h][w] : s_[h][w]) / n_[h][w]);
  }

  /**
   * Horizon h (1..kHorizons-1) projected to the 12-hour reading. False when it
   * is not a curve the model can carry forward: not monotonic, a flat first step
   * under a moving second, steps growing (k above kMaxProjRatio), or a result
   * outside the plausible band.
   */
  bool project(uint8_t h, float* volts, float* uncertainty) const {
    if (h == 0 || !horizonComplete(h)) return false;
    const float v0 = windowMean(h, 0), v1 = windowMean(h, 1), v2 = windowMean(h, 2);
    const float d1 = v1 - v0, d2 = v2 - v1;
    float travel = 0.0f;
    if (d2 != 0.0f) {
      if (d1 == 0.0f || (d1 > 0.0f) != (d2 > 0.0f)) return false;
      const float k = d2 / d1;
      if (!(k <= kMaxProjRatio)) return false;
      const float end = (float)kHorizonEndMs[h];
      const float n = ((float)kTrueRestMs - end * 11.0f / 13.0f) / (end * 4.0f / 13.0f);
      travel = (fabsf(k - 1.0f) < 0.001f) ? d2 * n : d2 * k * (1.0f - powPos(k, n)) / (1.0f - k);
    }
    const float p = v2 + travel;
    if (!est::ocvFormulaInBand(p)) return false;
    *volts = p;
    *uncertainty = fabsf(travel) + kProjFloorV;
    return true;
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

  Result evaluate(float liveVolts, bool allowProjection = true) const {
    return evaluate(liveVolts, allowProjection, rested_ms_ >= kTrueRestMs);
  }

  /**
   * The same, with the 12-hour tier decided by the caller (E45 F1): main.cpp
   * passes RestClock::trueRestReady(), which carries the 12 hours across short
   * parked module wakes that restart THESE windows. The two-argument form above
   * is the windows' own uninterrupted clock, exactly as before.
   */
  Result evaluate(float liveVolts, bool allowProjection, bool trueRest) const {
    Result r;
    bool settled = false;           // which branch filled r.extrapolated
    r.restedMs = rested_ms_;
    r.v0 = windowMean(0, 0);
    r.v1 = windowMean(0, 1);
    r.v2 = windowMean(0, 2);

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

    if (trueRest && isfinite(liveVolts) && liveVolts > 10.0f) {
      r.method = Method::TrueRested;
      r.volts  = liveVolts;
      return r;                     // extrapolated stays set if it was computed
    }
    // ⚠️ THE LONGEST HORIZON THAT PROJECTS WINS, and it replaces the 65-minute
    // result: more of the curve, less left to model. Horizons only complete in
    // order and never reopen, so the horizon published never goes back.
    // ⚠️ V0-V2 AND `extrapolated` STAY THE CDR'S 65-MINUTE WINDOWS AND FIT, as they
    // are for TrueRested (review): the app reruns the CDR formula and its refusal
    // tests on those fields as the 5-65 minute windows. The horizon's own windows
    // are windowMean(horizon, 0..2).
    for (uint8_t h = kHorizons - 1; allowProjection && h >= 1; --h) {
      float p, u;
      if (!project(h, &p, &u)) continue;
      r.method = Method::Projected12h;
      r.volts = p;
      r.uncertainty = u;
      r.horizon = h;
      return r;
    }
    if (isfinite(r.extrapolated)) {
      r.method = settled ? Method::SettledTerminal : Method::Extrapolated;
      r.volts  = r.extrapolated;
    }
    return r;
  }

  /** Samples in horizon h's window w, and how many of them the dip filter replaced. */
  uint32_t samples(uint8_t h, uint8_t w) const { return (h < kHorizons && w < 3) ? n_[h][w] : 0; }
  uint32_t replaced(uint8_t h, uint8_t w) const { return (h < kHorizons && w < 3) ? rep_[h][w] : 0; }
  /**
   * k^n for 0 < k <= kMaxProjRatio and 0 <= n < 32: the whole part by
   * multiplication, the fraction a bit at a time by repeated square roots, to
   * 1/256 of a window. ⚠️ NOT powf: libm's powf is 1.7 KB of flash, and nothing
   * else on the board calls it.
   */
  static float powPos(float k, float n) {
    float r = 1.0f;
    const uint32_t whole = (uint32_t)n;
    for (uint32_t i = 0; i < whole; ++i) r *= k;
    float f = n - (float)whole, s = k;
    for (uint8_t b = 0; b < 8; ++b) {
      s = sqrtf(s);
      f *= 2.0f;
      if (f >= 1.0f) { r *= s; f -= 1.0f; }
    }
    return r;
  }

  uint32_t samples0() const { return n_[0][0]; }
  uint32_t samples1() const { return n_[0][1]; }
  uint32_t samples2() const { return n_[0][2]; }

 private:
  void closeBin() {
    const despike::Bin b = bin_;
    bin_ = despike::Bin{};
    if (despike_) filter_.push(b, Sink{this});
    else          take(b, b.sum);
  }

  // Into every horizon whose windows hold this bin.
  void take(const despike::Bin& b, double measured) {
    for (uint8_t h = 0; h < kHorizons; ++h) {
      const uint32_t settle = horizonSettleMs(kHorizonEndMs[h]);
      if (b.tMs < settle || b.tMs >= kHorizonEndMs[h]) continue;
      const uint32_t w = (b.tMs - settle) / horizonWidthMs(kHorizonEndMs[h]);
      if (w > 2) continue;
      s_[h][w] += b.sum;
      raw_[h][w] += measured;
      n_[h][w] += b.n;
      if (b.sum != measured) rep_[h][w] += b.n;
    }
  }

  // The earliest rest time the windows do not hold yet: the open bin, or a bin
  // the filter is holding as a possible dip.
  uint32_t heldFromMs() const {
    const uint32_t open = bin_.n ? bin_.tMs : UINT32_MAX;
    const uint32_t held = filter_.oldestHeldMs();
    return open < held ? open : held;
  }

  struct Sink {
    Windows* w;
    void operator()(const despike::Bin& b, double measured) const { w->take(b, measured); }
  };

  double   s_[kHorizons][3] = {};     // despiked
  double   raw_[kHorizons][3] = {};   // as measured
  uint32_t n_[kHorizons][3] = {};
  uint32_t rep_[kHorizons][3] = {};   // samples in replaced bins
  despike::Bin    bin_;           // the bin being filled
  despike::Filter filter_;
  bool     despike_ = true;
  uint32_t rested_ms_ = 0;
  float    last_ = NAN;
  bool     closed_ = false;        // the third window has ended; see add()
};

// ---------------------------------------------------------------------------
// E45 F1: THE 12-HOUR REST ACROSS A SHORT PARKED MODULE WAKE.
//
// ⚠️ THE 12-HOUR READING HAD STOPPED HAPPENING ON THE CAMRY. Any pass at or above
// car::Thresholds::restingAmps (0.5 A) is ParkedActive, and main.cpp restarted the
// rest on every non-Resting pass, so the 12 hours had to be 12 hours with not one
// pass over 0.5 A. Luke's Camry (1c8f5733cfae) wakes its modules on a timer after
// key-off - about +0.5 h (0.5-0.7 A for ~30 s, ~6 mAh) and +5 h or +7 h (0.4-1.5 A,
// mean ~0.56 A, for 8.5-9 min, ~90-104 mAh) - and parked 15.8-18.5 h each night of
// 11-16..11-20: long enough for a 12-hour reading every night, and it got none
// (test/fixtures/park_cfae_*.csv, test/restclock_vectors.cpp: under this rule all four
// give it 12.20-12.21 h after key-off, across 2-3 wakes of 102-108 mAh). The Corolla
// (1c8f5733ce4a) has the same kind of wakes (0.8-1.3 A for up to 9.7 min, a few
// -2 A rows) and got its readings only on parks long enough to fit 12 quiet hours
// after the last one.
//
// THE RULE. A parked wake pauses the rest clock instead of restarting it when ALL
// of these hold, judged on the board's own passes:
//   - the engine is off (car::Classifier::engineOn() false: no crank or charging
//     voltage in the last 120 s of quiet), and every pass is Resting, ParkedActive
//     or KeyOn. A Cranking, Charging, RunningNotCharging or Unknown pass ends the
//     rest, so a start, a drive or a charger can never be inside a wake;
//   - no pass puts charge INTO the battery at kWakeMaxChargeA or more (a charger,
//     an alternator at a voltage too low to classify as Charging), and no WAKE pass
//     has a net-charging mean at all: the rest ends;
//   - the wake lasts at most kWakeMaxMs (15 min), carries at most kWakeMaxAh
//     (0.5 Ah) and averages at most kWakeMaxMeanA (2 A) over its active passes;
//   - the wakes of one rest carry at most kRestMaxWakeAh (1 Ah) between them.
// Anything else ends the rest exactly as before 0.47: a sustained load is a load.
//
// A tolerated wake does not count as rest time (quiet time is paused, not run on),
// and the 12-hour reading needs kTrueRestMs of quiet in total AND kQuietAfterWakeMs
// (2 h) of uninterrupted quiet since the last wake. The 65-minute and projected
// windows are NOT carried across a wake - main.cpp restarts them as before, so the
// fitted readings are exactly what they were; only the 12-hour reading, a measured
// terminal voltage, uses this clock.
//
// WHY THESE NUMBERS (real rows, 1c8f5733cfae 11-17..11-20, 15-minute means around
// each +5/+7 h wake): the terminal drops 42-49 mV during the wake, comes back to
// 11-17 mV under its pre-wake level by +30 min, peaks at +30..+45 min and then
// falls at about the pre-wake rate (~9 mV/h, the battery still giving up surface
// charge 5-12 h after a drive). So the recovery transient is over in under 45 minutes on
// all four nights; 2 h is more than 2.5 times that. What does not come back is the
// discharge itself - surface charge the battery would otherwise have given up over
// the following hours - so a wake can only move the 12-hour reading DOWN, towards
// the equilibrium, never up: on charge it errs low. 0.5 Ah is 1 % of a 50 Ah battery
// (~1.2 mV of OCV on the flooded table) and 2.7 times the largest real wake; 15 min is
// 1.45 times the longest (both the Corolla's, ce4a 11-17 at +5.18 h: 622 s, 187 mAh as
// RestClock counts it on the logged rows); 2 A is the classifier's own KeyOn line
// (accessoryAmps), so a key left in ACC with its 10-19 A of accessories ends the rest.
// The 1 Ah total keeps a car that wakes over and over from adding up to a load.
// kWakeCloseMs: the Camry's +5 h wake dips below 0.5 A for single rows inside it, so
// quiet must last a minute before the wake is over.
// ---------------------------------------------------------------------------
constexpr uint32_t kWakeMaxMs        = 15u * 60u * 1000u;
constexpr float    kWakeMaxAh        = 0.5f;
constexpr float    kWakeMaxMeanA     = 2.0f;
constexpr float    kWakeMaxChargeA   = 0.5f;   // = car::Thresholds::restingAmps
constexpr float    kRestMaxWakeAh    = 1.0f;
constexpr uint32_t kWakeCloseMs      = 60u * 1000u;
constexpr uint32_t kQuietAfterWakeMs = 2u * 3600u * 1000u;

/** Why RestClock ended a rest (for the console). None = it did not. */
enum class RestEnd : uint8_t {
  None = 0,
  NotParked,      // Cranking, Charging, RunningNotCharging or Unknown
  EngineOn,       // a wake inside the classifier's 120 s engine-on hold
  Charge,         // a pass charging the battery at kWakeMaxChargeA or more
  WakeTooLong,    // over kWakeMaxMs
  WakeTooMuch,    // over kWakeMaxAh
  WakeMeanHigh,   // mean over kWakeMaxMeanA
  WakesTotal,     // the rest's wakes over kRestMaxWakeAh
};

inline const char* restEndName(RestEnd e) {
  switch (e) {
    case RestEnd::None:         return "none";
    case RestEnd::NotParked:    return "the car is not parked (start, charge or drive)";
    case RestEnd::EngineOn:     return "a load inside the engine's 120 s hold";
    case RestEnd::Charge:       return "charge into the battery";
    case RestEnd::WakeTooLong:  return "a wake longer than 15 min";
    case RestEnd::WakeTooMuch:  return "a wake over 0.5 Ah";
    case RestEnd::WakeMeanHigh: return "a wake averaging over 2 A";
    case RestEnd::WakesTotal:   return "this rest's wakes over 1 Ah";
  }
  return "?";
}

/**
 * The 12-hour rest clock (E45 F1). Pure; main.cpp calls update() on every pass
 * with a finite reading, with the classifier's state for that pass, its engine-on
 * hold, the pass's mean current (+ = into the battery) and millis().
 */
class RestClock {
 public:
  enum class Phase : uint8_t { Off, Quiet, Wake };

  /** What this pass did, for the caller's console lines. */
  struct Step {
    RestEnd ended = RestEnd::None;   // a rest ended on this pass
    bool started = false;            // a rest (re)started on this pass
    bool wakeOpened = false;         // a wake began on this pass
    bool wakeClosed = false;         // a wake was tolerated and closed on this pass
  };

  Step update(car::State st, bool engineOn, float amps, uint32_t nowMs) {
    Step s;
    const uint32_t prevMs = have_ ? lastMs_ : nowMs;
    const uint32_t dtMs = nowMs - prevMs;
    have_ = true;
    lastMs_ = nowMs;
    const bool parkedLoad = st == car::State::ParkedActive || st == car::State::KeyOn;
    if (st != car::State::Resting && !parkedLoad) {
      s.ended = end(RestEnd::NotParked);
      return s;
    }
    if (isfinite(amps) && (amps >= kWakeMaxChargeA || (parkedLoad && amps > 0.0f))) {
      // Charge going in is never part of a rest, whatever the state says; the next
      // quiet pass starts a new one. And a wake pass whose MEAN is net charging, at
      // any size, ends it too (review R-F1): a tolerated wake is discharge only, so
      // it can only move the 12-hour reading down.
      s.ended = end(RestEnd::Charge);
      return s;
    }
    if (phase_ == Phase::Off) {
      if (st == car::State::Resting) { start(nowMs); s.started = true; }
      return s;
    }
    if (phase_ == Phase::Quiet) {
      if (!parkedLoad) return s;
      if (engineOn) { s.ended = end(RestEnd::EngineOn); return s; }
      // The load began somewhere after the last quiet pass: the quiet stops THERE,
      // and this pass's draw is the wake's (both the conservative side).
      quietAtWakeMs_ = quietMs(prevMs);
      phase_ = Phase::Wake;
      wakeStartMs_ = prevMs;
      wakeAs_ = 0.0;
      wakeActiveMs_ = 0u;
      closeStartMs_ = 0u;
      closing_ = false;
      s.wakeOpened = true;
    } else if (!parkedLoad && !closing_) {
      closing_ = true;
      closeStartMs_ = nowMs;
    }
    // Phase::Wake from here.
    if (parkedLoad) {
      if (engineOn) { s.ended = end(RestEnd::EngineOn); return s; }
      closing_ = false;
      wakeActiveMs_ += dtMs;
      if (isfinite(amps)) wakeAs_ += (double)fabsf(amps) * (double)dtMs / 1000.0;
    }
    const uint32_t closeAt = closeStartMs_;
    const bool wasClosing = closing_;
    const uint32_t activeEndMs = closing_ ? closeStartMs_ : nowMs;
    RestEnd broke = RestEnd::None;
    if (activeEndMs - wakeStartMs_ > kWakeMaxMs)                         broke = RestEnd::WakeTooLong;
    else if (wakeAs_ > (double)kWakeMaxAh * 3600.0)                      broke = RestEnd::WakeTooMuch;
    else if (wakesAs_ + wakeAs_ > (double)kRestMaxWakeAh * 3600.0)       broke = RestEnd::WakesTotal;
    else if (closing_ && nowMs - closeStartMs_ >= kWakeCloseMs) {
      // The mean over the passes that drew.
      const double activeS = (double)wakeActiveMs_ / 1000.0;
      if (activeS > 0.0 && wakeAs_ / activeS > (double)kWakeMaxMeanA) broke = RestEnd::WakeMeanHigh;
    }
    if (broke != RestEnd::None) {
      s.ended = end(broke);
      // A limit broken while the closing quiet ran: that quiet is a rest of its own,
      // begun when it began.
      if (wasClosing) { start(closeAt); s.started = true; }
      return s;
    }
    if (closing_ && nowMs - closeStartMs_ >= kWakeCloseMs) {
      pausedMs_ += closeStartMs_ - wakeStartMs_;
      lastWakeEndMs_ = closeStartMs_;
      lastWakeAs_ = wakeAs_;
      lastWakeMs_ = closeStartMs_ - wakeStartMs_;
      wakesAs_ += wakeAs_;
      if (wakes_ < 255u) ++wakes_;
      phase_ = Phase::Quiet;
      s.wakeClosed = true;
    }
    return s;
  }

  Phase phase() const { return phase_; }
  bool resting() const { return phase_ != Phase::Off; }
  /** Quiet time in this rest so far: wall time since it began, less every tolerated wake. */
  uint32_t quietMs(uint32_t nowMs) const {
    if (phase_ == Phase::Off) return 0u;
    if (phase_ == Phase::Wake) return quietAtWakeMs_;
    return nowMs - startMs_ - pausedMs_;
  }
  /** Uninterrupted quiet since the last tolerated wake (since the start when there was none). */
  uint32_t quietSinceWakeMs(uint32_t nowMs) const {
    if (phase_ != Phase::Quiet) return 0u;
    return nowMs - (wakes_ ? lastWakeEndMs_ : startMs_);
  }
  /** May the terminal voltage now be published as the 12-hour reading? */
  bool trueRestReady(uint32_t nowMs) const {
    return phase_ == Phase::Quiet && quietMs(nowMs) >= kTrueRestMs && quietSinceWakeMs(nowMs) >= kQuietAfterWakeMs;
  }
  uint8_t wakes() const { return wakes_; }
  /** Charge the tolerated wakes of this rest took out, amp-hours (|I| integrated). */
  float wakesAh() const { return (float)(wakesAs_ / 3600.0); }
  float lastWakeAh() const { return (float)(lastWakeAs_ / 3600.0); }
  uint32_t lastWakeMs() const { return lastWakeMs_; }
  /** The wake being judged now (Phase::Wake): its active charge and elapsed time. */
  float openWakeAh() const { return (float)(wakeAs_ / 3600.0); }

 private:
  void start(uint32_t nowMs) {
    const uint32_t keepLast = lastMs_;
    const bool keepHave = have_;
    *this = RestClock{};
    have_ = keepHave;
    lastMs_ = keepLast;
    phase_ = Phase::Quiet;
    startMs_ = nowMs;
  }
  RestEnd end(RestEnd why) {
    if (phase_ == Phase::Off) return RestEnd::None;   // nothing to end
    const uint32_t keepLast = lastMs_;
    const bool keepHave = have_;
    *this = RestClock{};
    have_ = keepHave;
    lastMs_ = keepLast;
    return why;
  }
  Phase    phase_ = Phase::Off;
  bool     have_ = false;
  uint32_t lastMs_ = 0;
  uint32_t startMs_ = 0;
  uint32_t pausedMs_ = 0;
  uint32_t lastWakeEndMs_ = 0;
  uint8_t  wakes_ = 0;
  double   wakesAs_ = 0.0;
  double   lastWakeAs_ = 0.0;
  uint32_t lastWakeMs_ = 0;
  // The open wake.
  uint32_t wakeStartMs_ = 0;
  uint32_t quietAtWakeMs_ = 0;
  double   wakeAs_ = 0.0;
  uint32_t wakeActiveMs_ = 0;
  bool     closing_ = false;
  uint32_t closeStartMs_ = 0;
};

/**
 * E45 F1 (reviews R-F1, R-RC): within one park, a 12-hour reading is not replaced by
 * a lesser one. Once a park publishes a TrueRested reading, a later 65-minute,
 * settled or projected result of the SAME park (a key-on load or a long wake ended
 * that rest, no engine run) is logged and not published: on cfae 11-19 a 20 s, 5.3 A
 * load at 16.5 h let one replace the 12-hour reading in lastOcv* and ocvsnap before
 * any phone had read it. A later 12-hour reading always publishes. An engine run
 * ends the park; so does a battery swap (the reading that held it described the
 * previous battery, and the new one's results must publish and may anchor).
 * Boot-local: a reboot starts a new hold.
 */
struct ParkHold {
  bool has12h = false;
  bool mayPublish(Method m) const { return !has12h || m == Method::TrueRested; }
  void published(Method m) { if (m == Method::TrueRested) has12h = true; }
  void engineRan() { has12h = false; }
  void swapped() { has12h = false; }
};

}  // namespace ocvw
