// Dip removal on the rest curve, ahead of the OCV windows (0.40.0).
//
// PURE, NO ARDUINO: test/restdespike_vectors.cpp runs it on a host, and
// ocvw::Windows (OcvWindows.h) owns one and feeds its windows only through it.
//
// ⚠️ WHAT EXISTED BEFORE THIS, AND WHY IT WAS NOT THIS. Windows::looksLikeRelaxation()
// and evaluate()'s settled-branch test judge the FITTED CURVE: three window means
// that do not decay geometrically are refused as a whole. Nothing looked at a
// single SAMPLE. Every conversion went into s0_/s1_/s2_, so one short dip inside
// an otherwise clean relaxation went into a window mean, and the fit built on it
// was either refused or published slightly off. This filter works one level down:
// it removes the dip from an otherwise-good curve before any window sees it.
//
// THE REAL DIPS. 733a's logged rests (10 s rows for the first 70 min, 60 s after)
// carry single rows 7-11 mV below both neighbours that return at once, e.g.
// 12.640 / 12.629 / 12.640 V at 8 h 27 min of the 2026-10-12 rest. They arrive
// with -0.1..-0.2 A on the row: brief wake-ups of something on the car. They are
// not part of the battery's relaxation, so they must not be part of its fit.
//
// THE METHOD (Chris's specification, 2026-10-27):
//   1. Average the stream into kBinMs bins, aligned to the rest clock, so the
//      decision does not depend on how fast loopTask happens to run. A bin that
//      changes nothing passes its exact sum and count on, so with no dip the
//      windows hold what they held before this filter existed.
//   2. Project the local trend - a straight line through the last kTrendBins
//      accepted bins - to the new bin's time. A bin more than kDipFrac of the
//      trend away from it is an excursion.
//   3. An excursion that RETURNS to the trend within kMaxRunBins bins was a dip
//      (or a spike): each of its bins is replaced by the straight line between the
//      accepted bin before it and the returning bin after it, keeping its
//      sample count. Linear is enough: at most 30 s of a curve whose time
//      constants are tens of minutes is a straight line to well under a millivolt.
//   4. An excursion that does NOT return is a real change in the curve (a step, a
//      load that stays on, a genuine bend) and is kept exactly as measured; the
//      trend restarts from it. That is the test that keeps a real relaxation
//      feature: it does not come back.
// It does not look at the current. Chris's instruction: a dip is removed whether
// or not a load was measured during it, because the window means are only ever
// meant to describe the battery's own recovery.

#pragma once
#include <math.h>
#include <stdint.h>

namespace despike {

// One bin is ten seconds of the rest clock. At loopTask's rate that is hundreds
// of conversions, so a bin mean carries a fraction of a millivolt of ADC noise;
// and it is the cadence of the rest-capture log rows the thresholds were set on.
constexpr uint32_t kBinMs = 10000u;

// ⚠️ 0.04 % OF THE TREND, ABOUT 5 mV AT 12.6 V. Chosen from the seven 12-hour
// rests on Supabase (docs/OCV_DESPIKE_2026-10-27.md):
//   - on the three 733a rests with no dips, consecutive 10 s rows after the
//     settle differ by at most 1 mV, and a straight line through the last minute
//     misses the next row by at most 1.2 mV (99th percentile) - the log's own
//     1 mV quantisation, four times under the threshold;
//   - the real dips are 7-11 mV, so they are all caught;
//   - a percentage rather than millivolts because the instruction was an
//     error-%, and because it scales with the pack (a 24 V system would need 10 mV).
// Lower, and the log's quantisation starts to trip it; higher, and the 7 mV dips pass.
constexpr float kDipFrac = 0.0004f;

// The trend is the line through the last six ACCEPTED bins (one minute at
// 10 s): long enough that one noisy bin does not tilt it, short enough to follow
// the curve's bend in the 5-25 minute window.
constexpr uint8_t kTrendBins = 6;

// ⚠️ AN EXCURSION LONGER THAN 30 s IS KEPT. A dip that does not come back within
// three bins is not "a sample that drops low and returns" - it is a load that
// stayed on, or the curve changing, and replacing half a minute or more with a
// straight line would be inventing data. At most 3 of the 120 bins in one of the
// CDR's 20-minute windows can be replaced by one dip.
constexpr uint8_t kMaxRunBins = 3;

// ⚠️ A FILTER THAT REPLACES A LOT IS NOT REMOVING DIPS, IT IS PICKING A LEVEL.
// 7402's logged rest of 2026-09-26 alternates 12.136 / 12.163 V row by row (27 mV,
// the pre-0.28 firmware's noise). Every low row "returns" on the next, so 114 of
// its rows were replaced by the high level - a +20 mV bias manufactured by the
// filter. So the windows keep the raw sums beside the cleaned ones, and a window
// in which more than this share of the samples was replaced uses the raw mean
// (OcvWindows.h windowMean). On 733a's real dips the most any window lost was
// 5.5 % (the 10-12 rest, at the log's 60 s granularity, where one row stands for
// a minute); on the board's 10 s bins a dip is a smaller share still.
constexpr uint32_t kMaxReplacedPct = 10;

struct Bin {
  uint32_t tMs = 0;   // start of the bin, rest clock
  double   sum = 0;   // sum of the volts in it
  uint32_t n = 0;     // how many
  float mean() const { return n ? (float)(sum / n) : NAN; }
};

class Filter {
 public:
  void reset() { *this = Filter{}; }

  /**
   * One closed bin in; zero or more bins out through `out(const Bin& b, double
   * measuredSum)`, in time order - b.sum is what the windows should use, the
   * second what was measured (equal unless b is inside a dip). At most
   * kMaxRunBins are held back, so a bin leaves within 40 s.
   */
  template <class Out> void push(const Bin& b, Out out) {
    if (!b.n || !isfinite(b.mean())) return;
    // Time that does not move forward has no trend to compare with: keep it and
    // start again (only a wrapped clock can do this, and the windows latch first).
    if (nt_) {
      const uint32_t newest = np_ ? pend_[np_ - 1].tMs : ring_[(head_ + nt_ - 1) % kTrendBins].tMs;
      if (b.tMs <= newest) { flush(out); nt_ = 0; }
    }
    if (nt_ == 0) { accept(b, out); return; }
    const float p = predict(b.tMs);
    const bool off = fabsf(b.mean() - p) > kDipFrac * fabsf(p);
    if (!off) {
      if (np_) bridge(b, out);   // it came back: the held bins were a dip
      accept(b, out);
      return;
    }
    if (np_ < kMaxRunBins) { pend_[np_++] = b; return; }
    // Still away after kMaxRunBins: a real change. Keep every bin as measured
    // and restart the trend from them.
    nt_ = 0;
    flush(out);
    accept(b, out);
  }

  /** Release any held bins as measured: nothing will come to say they were a dip. */
  template <class Out> void flush(Out out) {
    for (uint8_t i = 0; i < np_; ++i) accept(pend_[i], out);
    np_ = 0;
  }

  /** Bins replaced by a straight line since reset(), and the samples in them. */
  uint32_t removedBins() const { return removed_bins_; }
  uint32_t removedSamples() const { return removed_samples_; }
  /** How many bins are held back waiting for the curve to return or not. */
  uint8_t pending() const { return np_; }
  /** The start of the oldest held bin; UINT32_MAX when none is held. */
  uint32_t oldestHeldMs() const { return np_ ? pend_[0].tMs : UINT32_MAX; }

 private:
  float predict(uint32_t tMs) const {
    const Bin& last = ring_[(head_ + nt_ - 1) % kTrendBins];
    const float vl = last.mean();
    if (nt_ < 2) return vl;
    const Bin& first = ring_[head_];
    const float dt = (float)(last.tMs - first.tMs);
    const float slope = dt > 0.0f ? (vl - first.mean()) / dt : 0.0f;
    return vl + slope * (float)(tMs - last.tMs);
  }

  template <class Out> void accept(const Bin& b, Out& out) {
    if (nt_ < kTrendBins) {
      ring_[(head_ + nt_) % kTrendBins] = b;
      ++nt_;
    } else {
      ring_[head_] = b;
      head_ = (uint8_t)((head_ + 1) % kTrendBins);
    }
    out(b, b.sum);
  }

  // Each held bin onto the line from the last accepted bin to `back`.
  template <class Out> void bridge(const Bin& back, Out& out) {
    const Bin& a = ring_[(head_ + nt_ - 1) % kTrendBins];
    const float va = a.mean(), vb = back.mean();
    const float span = (float)(back.tMs - a.tMs);
    for (uint8_t i = 0; i < np_; ++i) {
      Bin f = pend_[i];
      const float v = va + (vb - va) * (float)(f.tMs - a.tMs) / span;
      f.sum = (double)v * f.n;
      ++removed_bins_;
      removed_samples_ += f.n;
      out(f, pend_[i].sum);
    }
    np_ = 0;
  }

  Bin      ring_[kTrendBins];
  Bin      pend_[kMaxRunBins];
  uint8_t  head_ = 0, nt_ = 0, np_ = 0;
  uint32_t removed_bins_ = 0, removed_samples_ = 0;
};

}  // namespace despike
