// AutoZero - the current zero, and how it moves with temperature, taken from the
// car's own rest (0.49.0, on Luke's request). docs/AUTO_ZERO.md.
//
// PURE, NO ARDUINO, gnu++11: test/autozero_vectors.cpp drives it on a host.
// ZeroStore.cpp is the glue: NVS, the `zero auto` command, Calib, the SOC count.
//
// WHY. At rest the current channel's offset is bigger than the signal, and it
// follows the board's temperature. 733a, never zeroed by hand, read
//     amps = -468 mA + 11.0 mA/degC x T     (269 parked hours, r = 0.95)
// and its count drifted -19.6 to +9.8 points in the 1-4 days between anchors
// (app repo, docs/DATA_REVIEW_2026-10-20.md, section 2). Below about -3 degC
// that reading passes 0.5 A, the classifier calls the car ParkedActive, and
// nothing that waits for Resting runs at all: no OCV window, no anchor.
// A zero by hand needs the battery cable off the busbar.
//
// WHAT IT DOES
//   1. Bins the RAW current counts: 10 s bins, 10 min windows. A window is CALM
//      when the engine did not run, the voltage stayed under charging, and its
//      bins agree. Calm windows that agree with each other make a quiet run.
//      Raw counts, and never the classifier's state: a wrong zero must not be
//      able to hide the rest that would correct it.
//   2. Six hours into a quiet run is "known rest". From there each window's
//      median is where the zero belongs, stamped with its temperature.
//   3. Temperature changes INSIDE a run give the tempco (the fit is centred per
//      run, so the car drawing more on one night than another cannot bend it).
//   4. What the SOC count integrated during known rest is taken back, and the
//      standing draw counted in its place (soc::Tracker::replaceRestCharge).
//
// ⚠️ WHAT IT CANNOT KNOW: THE CAR'S OWN STANDING DRAW. Engine off is not zero
// current (docs/DATA_REVIEW_2026-10-07.md). An offset and a steady draw are one
// number at the shunt, so the first zero calls whatever the car draws at rest
// "zero". Type a clamp-meter reading in (`zero auto draw <mA>`) and the rest
// reading is set to minus that instead. After the first zero the rule is
// one-sided, because a load can only pull the reading DOWN:
//   - a rest that reads HIGHER than the zero allows is taken (the old zero had
//     a load in it, or the offset moved);
//   - a rest that reads LOWER by more than the gate is a load. It is NOT
//     absorbed: the reading shows it, the count counts it, Config says so.
// So a NEW drain of more than about 60 mA stays visible. One that was there at
// the first zero, or one under the gate, does not.
//
// ⚠️ A CHARGER BREAKS "ONLY DOWN". A maintainer or a solar panel pushes the reading
// UP for as long as it is connected, and under 13.2 V its windows are calm. So a
// rest whose voltage is at or over kRestCeilingV - more than a battery holds by
// itself after six hours - gives no first zero and no step up past the gate
// (Verdict::Charging). A trickle too weak to lift the battery that far is not seen.
//
// ⚠️ THE SCALE IS SIGNED, AND ON EVERY BOARD BUILT SO FAR IT IS NEGATIVE. The two
// sense leads land on the shunt the other way round and AdcSense.cpp turns the
// sign over (kCurrentSign = -1), so amps per count is about -143 uA and a load
// RAISES the raw counts. Below, a SIZE uses the scale's magnitude and a DIRECTION
// (more discharge, less) uses its sign. 0.49.0 as first written asked for a positive
// scale and could not have taken one zero on a board; test/autozero_vectors.cpp
// now runs every scenario with both signs.

#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "ZeroGuard.h"

namespace autozero {

// ⚠️ ON BY DEFAULT (Luke, 2026-12-28), SO A MERGE STARTS IT ON EVERY BOARD THAT
// TAKES THE UPDATE. `zero auto off` stops it; `zero auto restore` puts the last
// zero taken by hand back.
constexpr bool kEnabledByDefault = true;

struct Config {
  bool  enabled = kEnabledByDefault;
  bool  tempco  = true;    // fit the offset tempco from rest, and apply it once it is trusted
  float drawA   = 0.0f;    // the car's measured standing draw, amps, >= 0. 0 = not measured
};
constexpr float kMaxDrawA = 0.5f;
inline bool drawOk(float a) { return isfinite(a) && a >= 0.0f && a <= kMaxDrawA; }

/** A stored configuration: a draw out of range reads as 0, never as a refusal to run. */
inline Config loadConfig(uint8_t en, uint8_t tc, float drawA) {
  Config c;
  c.enabled = en != 0;
  c.tempco  = tc != 0;
  c.drawA   = drawOk(drawA) ? drawA : 0.0f;
  return c;
}

// ---- time ------------------------------------------------------------------------
constexpr uint32_t kBinMs   = 10000;
constexpr uint8_t  kBins    = 60;     // one window: 10 minutes
constexpr uint8_t  kMinBins = 45;     // of them with data, and with a temperature
constexpr float    kMinBinS = 5.0f;   // of a bin's 10 s measured
constexpr uint16_t kRestWindows    = 36;   // 6 h: "known rest" (Luke, 2026-12-28)
// The fit takes points from 2 h into a run: the app repo's review fitted hourly
// means "at least 2 h into a park" and got r = 0.95. Earlier than that the bay is
// still cooling unevenly.
constexpr uint16_t kSlopeFromWindow = 12;

// ---- what "calm" and "the same" mean -------------------------------------------------
constexpr float kChargingVolts = 13.2f;    // the classifier's own charging threshold (CarState.h)
// The middle 80 % of a window's bins. 733a's parked wake-ups are 0.1-0.2 A for
// about 10 s (RestDespike.h): a few bins, outside the middle 80 %.
constexpr float kMaxSpreadA   = 0.150f;
constexpr float kMaxVoltSpanV = 0.150f;
// Two windows of one run: this, plus the temperature term. 20 mA/degC is about
// twice the tempco measured on the two boards (9.4 and 11.0 mA/degC).
constexpr float kStepA    = 0.030f;
constexpr float kStepPerC = 0.020f;
// A rest reading this far BELOW the standing zero is a load, not offset.
constexpr float kGateA             = 0.060f;
constexpr float kGatePerCUntrusted = 0.020f;   // per degC from the zero's stamp, tempco not yet known
constexpr float kGatePerCTrusted   = 0.005f;   // ...and once it is
constexpr float kMinMoveA          = 0.005f;   // the zero is not rewritten for less
constexpr float kMinTcMove         = 3.0f;     // counts/degC: nor the tempco
// More than a battery holds by itself six hours after anything charged it. The
// highest quiet voltage in the field data is 12.986 V, 28 s after an engine stopped
// (CurrentGuard.h, kOcvCeilV), and CrankGate.h refuses a "rest" at 13.0 V too.
constexpr float kRestCeilingV      = 13.0f;

/** Amps per raw count: finite and not zero. Its SIGN is the board's (see the top of this file). */
inline bool scaleOk(float ampsPerCount) { return isfinite(ampsPerCount) && ampsPerCount != 0.0f; }
/** A reading turned back into RAW counts: the zero that was taken off goes back on. */
inline double rawCounts(int32_t zeroInUse, float amps, float ampsPerCount) {
  return static_cast<double>(zeroInUse) + static_cast<double>(amps) / ampsPerCount;
}

enum class Calm : uint8_t { Yes = 0, NoData, Active, Spread, VoltSpan, NoTemp };
inline const char* calmName(Calm c) {
  switch (c) {
    case Calm::Yes:      return "calm";
    case Calm::NoData:   return "too few readings";
    case Calm::Active:   return "engine running or charging";
    case Calm::Spread:   return "the current moved";
    case Calm::VoltSpan: return "the voltage moved";
    case Calm::NoTemp:   return "no board temperature";
  }
  return "?";
}

/** One loop pass. */
struct Pass {
  float  dtS;         // seconds the mean below covers
  double counts;      // mean RAW current counts over it (no zero taken off)
  float  volts;
  float  tempC;       // NaN: none usable
  bool   usable;      // a finite reading, nothing refused by the current guard
  bool   active;      // a crank in progress, or the classifier says the engine is running
  double countedAs;   // amp-seconds the SOC count integrated for this pass
  float  countedS;    // ...over this many seconds; 0: it integrated nothing
  double clampedPts;  // SOC points the count's 0-100 % clamp threw away since the last pass
};
inline Pass noPass() {
  Pass p;
  p.dtS = 0.0f; p.counts = 0.0; p.volts = NAN; p.tempC = NAN;
  p.usable = false; p.active = false; p.countedAs = 0.0; p.countedS = 0.0f; p.clampedPts = 0.0;
  return p;
}

/** One 10-minute window, when it closes. */
struct Window {
  bool   closed;
  Calm   calm;
  double counts;         // median of its bin means, raw counts
  float  tempC, volts;
  float  seconds;        // measured
  float  spreadCounts;
  // ⚠️ THE BASELINE the SOC count integrated in it, NOT everything it integrated:
  // the median of the bins' mean counted current, times the seconds counted. In
  // (chgAs) or out (dsgAs, negative), never both. Calm is judged on the middle
  // 80 % of the bins, so up to a tenth of a calm window can be a real load - a
  // module waking and drawing amps for seconds - and that current flowed. Taking
  // back ALL that was counted, as this first did, erased it: a module drawing
  // 3 A for 20 s every ten minutes is 2.4 Ah a day the count never saw.
  double chgAs, dsgAs;
  float  countedS;       // seconds the count integrated in it; 0: too few to say
  double clampedPts;     // SOC points its clamp threw away in it (soc::Tracker::replaceRestCharge)
};
inline Window noWindow() {
  Window w;
  w.closed = false; w.calm = Calm::NoData; w.counts = 0.0; w.tempC = NAN; w.volts = NAN;
  w.seconds = 0.0f; w.spreadCounts = 0.0f; w.chgAs = 0.0; w.dsgAs = 0.0; w.countedS = 0.0f; w.clampedPts = 0.0;
  return w;
}

class Binner {
 public:
  void reset(uint32_t nowMs) {
    started_ = true;
    binStartMs_ = nowMs;
    clearBin();
    clearWindow();
  }

  /** Fold one pass in. Returns a window when one closes on this pass. */
  Window pass(const Pass& p, uint32_t nowMs, float ampsPerCount) {
    Window out = noWindow();
    if (!started_) reset(nowMs);
    uint32_t elapsed = nowMs - binStartMs_;
    // A stall longer than a whole window: nothing in hand describes it.
    if (elapsed >= static_cast<uint32_t>(kBins) * kBinMs) {
      reset(nowMs);
      out.closed = true;
      return out;
    }
    while (elapsed >= kBinMs) {
      closeBin();
      binStartMs_ += kBinMs;
      elapsed -= kBinMs;
      if (nBins_ >= kBins) out = closeWindow(ampsPerCount);
    }
    if (p.active || (isfinite(p.volts) && p.volts >= kChargingVolts)) bActive_ = true;
    if (p.usable && isfinite(p.counts) && isfinite(p.volts) && p.dtS > 0.0f && isfinite(p.dtS)) {
      bSumC_ += p.counts * p.dtS;
      bSumV_ += static_cast<double>(p.volts) * p.dtS;
      bDt_   += p.dtS;
      if (isfinite(p.tempC)) { bSumT_ += static_cast<double>(p.tempC) * p.dtS; bTDt_ += p.dtS; }
    }
    if (isfinite(p.countedAs) && isfinite(p.countedS) && p.countedS > 0.0f) { bAs_ += p.countedAs; bCs_ += p.countedS; }
    if (isfinite(p.clampedPts)) clamp_ += p.clampedPts;
    return out;
  }

  /** The SOC count was re-anchored: nothing integrated before now is owed back. */
  void forgetCounted() { bAs_ = 0.0; bCs_ = 0.0f; nA_ = 0; cs_ = 0.0f; clamp_ = 0.0; }

 private:
  void clearBin() { bSumC_ = bSumV_ = bSumT_ = 0.0; bDt_ = bTDt_ = 0.0f; bActive_ = false; bAs_ = 0.0; bCs_ = 0.0f; }
  void clearWindow() {
    nBins_ = nValid_ = nTemp_ = 0;
    vMin_ = 1e9f; vMax_ = -1e9f;
    tSum_ = vSum_ = 0.0; secs_ = 0.0f; active_ = false;
    nA_ = 0; cs_ = 0.0f; clamp_ = 0.0;
  }
  void closeBin() {
    if (bActive_) active_ = true;
    // What the count integrated in this bin, as a mean current (for the window's baseline).
    if (bCs_ >= kMinBinS && nA_ < kBins) { binsA_[nA_++] = static_cast<float>(bAs_ / bCs_); cs_ += bCs_; }
    if (bDt_ >= kMinBinS && !bActive_ && nValid_ < kBins) {
      bins_[nValid_++] = static_cast<float>(bSumC_ / bDt_);
      const float v = static_cast<float>(bSumV_ / bDt_);
      if (v < vMin_) vMin_ = v;
      if (v > vMax_) vMax_ = v;
      vSum_ += v;
      if (bTDt_ >= kMinBinS * 0.5f) { tSum_ += bSumT_ / bTDt_; ++nTemp_; }
    }
    secs_ += bDt_;
    ++nBins_;
    clearBin();
  }
  /** Median of the first n of v, sorted in place (60 floats: insertion sort). 0 for none. */
  static double medianOf(float* v, uint8_t n) {
    for (uint8_t i = 1; i < n; ++i) {
      const float x = v[i];
      int8_t j = static_cast<int8_t>(i) - 1;
      while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; --j; }
      v[j + 1] = x;
    }
    if (n == 0) return 0.0;
    return (n & 1) ? v[n / 2] : 0.5 * (static_cast<double>(v[n / 2 - 1]) + v[n / 2]);
  }
  Window closeWindow(float ampsPerCount) {
    Window w = noWindow();
    w.closed = true;
    w.seconds = secs_;
    w.clampedPts = clamp_;
    // The count's baseline in this window (Window::chgAs says why not all of it). With
    // too few bins counted there is no baseline, and nothing is owed.
    if (nA_ >= kMinBins) {
      const double baseAs = medianOf(binsA_, nA_) * cs_;
      if (baseAs > 0.0) w.chgAs = baseAs; else w.dsgAs = baseAs;
      w.countedS = cs_;
    }
    if (active_) {
      w.calm = Calm::Active;
    } else if (nValid_ < kMinBins) {
      w.calm = Calm::NoData;
    } else {
      float s[kBins];
      memcpy(s, bins_, sizeof(float) * nValid_);
      const uint8_t n = nValid_, cut = static_cast<uint8_t>((n - 1) / 10);
      w.counts = medianOf(s, n);
      w.spreadCounts = s[n - 1 - cut] - s[cut];
      w.volts = static_cast<float>(vSum_ / n);
      if (w.spreadCounts * fabsf(ampsPerCount) > kMaxSpreadA) w.calm = Calm::Spread;   // a size: the magnitude
      else if (vMax_ - vMin_ > kMaxVoltSpanV)          w.calm = Calm::VoltSpan;
      else if (nTemp_ < kMinBins)                      w.calm = Calm::NoTemp;
      else { w.calm = Calm::Yes; w.tempC = static_cast<float>(tSum_ / nTemp_); }
    }
    clearWindow();
    return w;
  }

  bool     started_ = false;
  uint32_t binStartMs_ = 0;
  double   bSumC_ = 0.0, bSumV_ = 0.0, bSumT_ = 0.0;
  float    bDt_ = 0.0f, bTDt_ = 0.0f;
  bool     bActive_ = false;
  float    bins_[kBins];
  uint8_t  nBins_ = 0, nValid_ = 0, nTemp_ = 0;
  float    vMin_ = 1e9f, vMax_ = -1e9f;
  double   tSum_ = 0.0, vSum_ = 0.0;
  float    secs_ = 0.0f;
  bool     active_ = false;
  // The SOC count in this window: per bin, and the bins' mean currents.
  double   bAs_ = 0.0;
  float    bCs_ = 0.0f;
  float    binsA_[kBins];
  uint8_t  nA_ = 0;
  float    cs_ = 0.0f;
  double   clamp_ = 0.0;
};

/** What a closed window means for the quiet run. */
struct RestEvent {
  bool     rest;        // known rest: counts and tempC are where the zero belongs
  bool     restarted;   // this window began a new run
  bool     slope;       // (tempC, counts) is a point for the tempco fit
  uint16_t windows;     // the run's length, this window included; 0: no run
  double   counts;
  float    tempC;
  float    volts;       // the window's mean: a battery held up by a charger is not at rest
  // Owed to the SOC count on a rest event: the whole run at the first, one window after.
  // The count's BASELINE over `seconds` it integrated (Window::chgAs), and what its clamp threw away.
  double   chgAs, dsgAs;
  float    seconds;
  double   clampedPts;
};
inline RestEvent noEvent() {
  RestEvent e;
  e.rest = e.restarted = e.slope = false; e.windows = 0; e.counts = 0.0; e.tempC = NAN; e.volts = NAN;
  e.chgAs = e.dsgAs = 0.0; e.seconds = 0.0f; e.clampedPts = 0.0;
  return e;
}

class Run {
 public:
  RestEvent add(const Window& w, float ampsPerCount) {
    RestEvent e = noEvent();
    if (!w.closed) return e;
    if (w.calm != Calm::Yes) { clear(); return e; }
    // Against the window before it, and against the run's first: a slow ramp that
    // temperature does not explain is not rest either.
    const bool joins = n_ > 0 && agrees(w, lastCounts_, lastTemp_, kStepA, ampsPerCount)
                              && agrees(w, firstCounts_, firstTemp_, 2.0f * kStepA, ampsPerCount);
    if (!joins) {
      clear();
      e.restarted = true;
      firstCounts_ = w.counts;
      firstTemp_ = w.tempC;
    }
    if (n_ < 0xFFFF) ++n_;
    lastCounts_ = w.counts;
    lastTemp_ = w.tempC;
    owedChg_ += w.chgAs;
    owedDsg_ += w.dsgAs;
    owedS_ += w.countedS;
    owedClamp_ += w.clampedPts;
    e.windows = n_;
    e.counts = w.counts;
    e.tempC = w.tempC;
    e.volts = w.volts;
    e.slope = n_ > kSlopeFromWindow;
    if (n_ >= kRestWindows) {
      e.rest = true;
      e.chgAs = owedChg_;
      e.dsgAs = owedDsg_;
      e.seconds = owedS_;
      e.clampedPts = owedClamp_;
      forgetOwed();
    }
    return e;
  }
  /** The SOC count was re-anchored: what it integrated before that is no longer owed. */
  void forgetOwed() { owedChg_ = owedDsg_ = 0.0; owedS_ = 0.0f; owedClamp_ = 0.0; }
  void clear() { n_ = 0; forgetOwed(); }
  uint16_t windows() const { return n_; }
  bool     resting() const { return n_ >= kRestWindows; }

 private:
  static bool agrees(const Window& w, double counts, float tempC, float stepA, float ampsPerCount) {
    return fabs(w.counts - counts) * fabsf(ampsPerCount) <= stepA + kStepPerC * fabsf(w.tempC - tempC);   // a size
  }
  uint16_t n_ = 0;
  double   lastCounts_ = 0.0, firstCounts_ = 0.0;
  float    lastTemp_ = NAN, firstTemp_ = NAN;
  double   owedChg_ = 0.0, owedDsg_ = 0.0;
  float    owedS_ = 0.0f;
  double   owedClamp_ = 0.0;
};

// ---- the tempco fit -------------------------------------------------------------------
//
// counts = a(run) + k x T. One slope for the board, one intercept per run, so the
// sums are centred on each run's own mean: the car's draw may differ from park to
// park without moving k. Older runs fade (kFade per run), so the fit follows the
// part as it ages.
struct FitState {
  double sxx, sxy, syy;   // centred sums: degC^2, degC x counts, counts^2
  float  n;               // points beyond each run's first
};
inline FitState noFit() {
  FitState f;
  f.sxx = f.sxy = f.syy = 0.0; f.n = 0.0f;
  return f;
}
constexpr float kFade        = 0.97f;
constexpr float kMinFitN     = 16.0f;
constexpr float kMinFitSxx   = 60.0f;    // degC^2: e.g. 14 points across 8 degC is 75
constexpr float kMaxTc       = 150.0f;   // counts/degC, 21 mA/degC: twice anything measured
constexpr float kMaxTcStdErr = 8.0f;     // counts/degC, or kMaxTcRelErr of the slope if that is more
constexpr float kMaxTcRelErr = 0.20f;

inline bool fitSane(const FitState& f) {
  return isfinite(f.sxx) && isfinite(f.sxy) && isfinite(f.syy) && isfinite(f.n) &&
         f.sxx >= 0.0 && f.syy >= 0.0 && f.n >= 0.0f && f.n < 1e6f && f.sxx < 1e9 && f.syy < 1e15;
}

class Fit {
 public:
  void restore(const FitState& f) { s_ = fitSane(f) ? f : noFit(); gn_ = 0; }
  const FitState& state() const { return s_; }
  void clear() { s_ = noFit(); gn_ = 0; }

  /** A new run: its points are centred on their own mean. */
  void newGroup() {
    if (gn_ >= 2) { s_.sxx *= kFade; s_.sxy *= kFade; s_.syy *= kFade; s_.n *= kFade; }
    gn_ = 0;
    gT_ = gY_ = 0.0;
  }
  void add(float tempC, double counts) {
    if (!isfinite(tempC) || !isfinite(counts)) return;
    ++gn_;
    const double dT = tempC - gT_, dY = counts - gY_;
    gT_ += dT / gn_;
    gY_ += dY / gn_;
    s_.sxx += dT * (tempC - gT_);
    s_.sxy += dT * (counts - gY_);
    s_.syy += dY * (counts - gY_);
    if (gn_ >= 2) s_.n += 1.0f;
  }
  float slope() const { return s_.sxx > 0.0 ? static_cast<float>(s_.sxy / s_.sxx) : 0.0f; }
  /** Standard error of the slope, counts/degC; +inf while there is nothing to say. */
  float stdErr() const {
    if (!(s_.sxx > 0.0) || s_.n < 3.0f) return INFINITY;
    const double k = s_.sxy / s_.sxx;
    double res = s_.syy - k * s_.sxy;
    if (res < 0.0) res = 0.0;
    return static_cast<float>(sqrt(res / (s_.n - 1.0) / s_.sxx));
  }
  bool trusted() const {
    const float k = slope(), se = stdErr();
    const float lim = kMaxTcRelErr * fabsf(k) > kMaxTcStdErr ? kMaxTcRelErr * fabsf(k) : kMaxTcStdErr;
    return s_.n >= kMinFitN && s_.sxx >= kMinFitSxx && fabsf(k) <= kMaxTc && se <= lim;
  }

 private:
  FitState s_ = noFit();
  uint32_t gn_ = 0;
  double   gT_ = 0.0, gY_ = 0.0;
};

// ---- the decision ----------------------------------------------------------------------
struct Standing {
  bool    zeroed;         // Calib.hasZero()
  int32_t zeroCounts;
  float   zeroTempC;      // NaN: no stamp
  float   tcCountsPerC;   // as applied; 0: none
  bool    tcTrusted;      // typed in by hand, or a fit that passed
  // The standing draw that was in force when this zero was stored AUTOMATICALLY
  // (ZeroStore keeps it in NVS). NaN: a zero by hand, which holds no draw, or not
  // known. judge() says why it matters.
  float   drawA = NAN;
};

/** The draw a standing zero was taken with, or today's when that is not known. */
inline float zeroDrawA(const Standing& s, const Config& c) { return drawOk(s.drawA) ? s.drawA : c.drawA; }
enum class Verdict : uint8_t {
  None = 0,
  Store,     // write zeroCounts, stamped with this temperature
  Keep,      // the standing zero is right to within kMinMoveA
  Load,      // more discharge than the gate: a load, not absorbed
  Band,      // too far for an offset, and not reached by small steps
  Ceiling,   // past 2 A: no offset is that large
  NoTemp,    // never stored without a stamp
  Charging,  // the battery is held at kRestCeilingV or more: what flows in is a charger, not offset
};
inline const char* verdictName(Verdict v) {
  switch (v) {
    case Verdict::None:    return "no known rest yet";
    case Verdict::Store:   return "zero set";
    case Verdict::Keep:    return "zero confirmed";
    case Verdict::Load:    return "a load, not absorbed";
    case Verdict::Band:    return "refused: outside the offset band";
    case Verdict::Ceiling: return "refused: over 2 A";
    case Verdict::NoTemp:  return "refused: no board temperature";
    case Verdict::Charging: return "refused: the battery is held above a resting voltage (a charger?)";
  }
  return "?";
}
struct Decision {
  Verdict v;
  int32_t zeroCounts;    // Store: what to write
  bool    beyondBand;    // ...outside the normal offset band, reached by small steps from a standing zero
  float   residualA;     // the rest reading against the standing zero, plus the draw: negative = more discharge
  float   gateA;
};

/**
 * What a known-rest window means for the zero. `restCounts`, `tempC` and `restVolts`
 * are the window's; `ampsPerCount` is SIGNED (the top of this file): the target and
 * the residual below are right for either sign, and nothing here takes its magnitude.
 */
inline Decision judge(double restCounts, float tempC, float restVolts, const Standing& s, const Config& c,
                      float ampsPerCount, bool tcChange) {
  Decision d;
  d.v = Verdict::None; d.zeroCounts = 0; d.beyondBand = false; d.residualA = 0.0f; d.gateA = 0.0f;
  if (!isfinite(tempC) || tempC <= -45.0f || tempC >= 130.0f || !isfinite(restCounts) || !scaleOk(ampsPerCount)) {
    d.v = Verdict::NoTemp;
    return d;
  }
  // The zero that makes the rest reading equal minus the standing draw.
  const double target = restCounts + static_cast<double>(c.drawA) / ampsPerCount;
  if (fabs(target) > static_cast<double>(zeroguard::kForceCeilingCounts)) { d.v = Verdict::Ceiling; return d; }
  d.zeroCounts = static_cast<int32_t>(lround(target));
  const bool inBand = zeroguard::magnitude(d.zeroCounts) <= zeroguard::kMaxPlausibleZeroCounts;
  // Held up by a charger? Written so that a voltage that is not a number counts as held.
  const bool held = !(restVolts < kRestCeilingV);

  // Nothing to steer by: never zeroed, or a zero with no temperature. The band decides -
  // but never from a battery on a charger: its current would be the whole of the zero.
  // ⚠️ AN UNSTAMPED ZERO BY HAND IS THEREFORE REPLACED, NOT FOLLOWED (sixth review: kept,
  // and said out loud). Without its temperature neither its drift nor the gate can be
  // worked out, so a drain inside the band at the first known rest is zeroed away on a
  // board its operator believes is zeroed. The other choice - dT = 0 and the bare 60 mA
  // gate - keeps the hand zero and reads that zero's own cold-weather drift (733a:
  // 11 mA/degC) as a load for good, which is the drift this feature exists to end.
  // ZeroStore logs the replacement and keeps the hand zero for `zero auto restore`;
  // docs/AUTO_ZERO.md section 3 says how to make a hand zero steer instead.
  if (!s.zeroed || !isfinite(s.zeroTempC)) {
    d.v = held ? Verdict::Charging : (inBand ? Verdict::Store : Verdict::Band);
    return d;
  }
  const float dT = tempC - s.zeroTempC;
  const double standing = static_cast<double>(s.zeroCounts) + static_cast<double>(dT) * s.tcCountsPerC;
  // ⚠️ THE REST IS JUDGED WITH THE DRAW THE STANDING ZERO WAS TAKEN WITH, NOT
  // TODAY'S (review, 0.50.0). An automatic zero holds the draw that was typed in
  // when it was stored. Judged against a different one, the whole change showed
  // up as a residual: `zero auto draw 440` corrected to `40` read as 400 mA of
  // drain, a load at every rest from then on, never absorbed and never cleared,
  // with 9.6 Ah a day counted that nothing drew. The residual below is the
  // offset's own movement; the target above is where today's draw puts the zero,
  // and a changed draw is a reason to write it.
  const float   takenWith = zeroDrawA(s, c);
  const double  asTaken   = restCounts + static_cast<double>(takenWith) / ampsPerCount;
  const bool    drawMoved = fabsf(c.drawA - takenWith) >= kMinMoveA;
  d.residualA = static_cast<float>((asTaken - standing) * ampsPerCount);
  d.gateA = kGateA + (s.tcTrusted ? kGatePerCTrusted : kGatePerCUntrusted) * fabsf(dT);
  if (d.residualA < -d.gateA) { d.v = Verdict::Load; return d; }
  // "Higher is taken" rests on a load only ever pulling the reading down. A charger
  // pushes it up, so past the gate a higher reading is taken only from a battery
  // that is not being held up. Inside the gate it is drift either way.
  if (held && d.residualA > d.gateA) { d.v = Verdict::Charging; return d; }
  if (!inBand) {
    // Past the band only by steps inside the gate - and a step is everything the
    // write would move, the draw's own change included: a typed-in draw must not
    // carry the zero out of the band in one jump either.
    const float moveA = static_cast<float>((target - standing) * ampsPerCount);
    if (d.residualA > d.gateA || fabsf(moveA) > d.gateA) { d.v = Verdict::Band; return d; }
    d.beyondBand = true;
  }
  d.v = (fabsf(d.residualA) < kMinMoveA && !tcChange && !drawMoved) ? Verdict::Keep : Verdict::Store;
  return d;
}

/**
 * The temperature stamp of a zero kept aside (ZeroStore's "zero by hand"), put on
 * today's temperature offset. `cal temp` moves the live zero's stamp by the change
 * (Calib::setTempOffsetC), so T - T0 stays what it was; a stamp kept elsewhere must
 * move the same way when it comes back, or the drift correction is off by
 * tempco x the change from then on. NaN in: no stamp, or the offset in force
 * when it was kept is not known - returned as it is.
 */
inline float rebasedStamp(float stampC, float offsetThenC, float offsetNowC) {
  if (!isfinite(stampC) || !isfinite(offsetThenC) || !isfinite(offsetNowC)) return stampC;
  return stampC + (offsetNowC - offsetThenC);
}

/** Does this verdict mean the window was the car at its standing draw? */
inline bool atRest(Verdict v) { return v == Verdict::Store || v == Verdict::Keep; }

/**
 * REST_LOAD after a known-rest window with verdict `v`, given what it was. A load
 * sets it; a window that WAS the car at its standing draw clears it; anything
 * else - a charger holding the battery up, a reading outside the band, no
 * temperature - says nothing about what the car draws, and leaves it as it was.
 */
inline bool restLoadAfter(bool was, Verdict v) {
  if (v == Verdict::Load) return true;
  return atRest(v) ? false : was;
}

// ---- the last known rest's warning, through a reset and a deep sleep (0.50.0, review) ----
//
// REST_LOAD (Config byte 30 bit 4) is decided at a known-rest window, six hours
// into an AWAKE rest. It lived in RAM, and every timed wake of a sleep cycle is
// a boot: a drain flagged at hour 6 of a park was forgotten at hour 48, and the
// owner who connected on day 4 was told nothing. After its first sleep the
// board is never awake six hours at a stretch, so nothing set it again either.
// It is now kept in RTC memory (ZeroStore.cpp): lost with the power, kept
// through a reset and a sleep, and changed only by the NEXT known rest or by
// switching auto zero off. Not by a drive: the next park's own sixth hour
// replaces it, and until then "at the last known rest the car drew more than
// usual" is still the newest thing the board knows.
struct RestKept {
  uint32_t magic;
  uint32_t load;        // 1: the last known rest was Verdict::Load
  float    residualA;   // that rest against the zero; negative = more discharge
  float    gateA;
  uint32_t epoch;       // when, by the board's clock; 0: not known
  uint32_t crc;         // over everything before it
};
constexpr uint32_t kRestKeptMagic = 0x5A524C31u;   // "ZRL1"
constexpr size_t   kRestKeptCrcBytes = offsetof(RestKept, crc);
/** Is a kept record one to believe? `intact`: the magic and the CRC matched. */
inline bool restKeptLoad(const RestKept& k, bool intact) {
  return intact && k.magic == kRestKeptMagic && k.load == 1u && isfinite(k.residualA) && isfinite(k.gateA) &&
         k.residualA < 0.0f;
}

// ---- all of it, one pass at a time -------------------------------------------------------
/** What the glue must do after a pass. Nothing, unless `event`. */
struct Action {
  bool     windowClosed;
  Calm     calm;          // of the window that closed
  uint16_t windows;       // the quiet run's length now
  bool     event;         // a known-rest window: `decision` says what it means
  Decision decision;
  float    tempC;         // the window's
  bool     setTc;         // with a Store: apply this tempco in the same write
  float    tc;
  // With a Store or a Keep: take this back from the SOC count (soc::Tracker::replaceRestCharge).
  bool     retract;
  double   chgAs, dsgAs;
  float    seconds;
  double   clampedPts;
};

class Tracker {
 public:
  Action pass(const Pass& p, uint32_t nowMs, const Standing& s, const Config& c, float ampsPerCount) {
    Action a;
    a.windowClosed = false; a.calm = Calm::NoData; a.windows = run_.windows(); a.event = false;
    a.decision.v = Verdict::None; a.decision.zeroCounts = 0; a.decision.beyondBand = false;
    a.decision.residualA = 0.0f; a.decision.gateA = 0.0f;
    a.tempC = NAN; a.setTc = false; a.tc = 0.0f;
    a.retract = false; a.chgAs = a.dsgAs = 0.0; a.seconds = 0.0f; a.clampedPts = 0.0;
    const Window w = binner_.pass(p, nowMs, ampsPerCount);
    if (!w.closed) return a;
    a.windowClosed = true;
    a.calm = w.calm;
    const RestEvent e = run_.add(w, ampsPerCount);
    a.windows = e.windows;
    if (e.restarted) fit_.newGroup();
    // No tempco point from a battery on a charger: what it puts in moves with its own
    // float voltage, which follows temperature too, and would pass for the board's.
    if (e.slope && e.volts < kRestCeilingV) { fit_.add(e.tempC, e.counts); fitDirty_ = true; }
    if (!e.rest) return a;
    const bool wantTc = c.tempco && fit_.trusted() && fabsf(fit_.slope() - s.tcCountsPerC) >= kMinTcMove;
    a.event = true;
    a.tempC = e.tempC;
    a.decision = judge(e.counts, e.tempC, e.volts, s, c, ampsPerCount, wantTc);
    if (a.decision.v == Verdict::Store && wantTc) { a.setTc = true; a.tc = fit_.slope(); }
    if (atRest(a.decision.v)) {
      a.retract = true;
      a.chgAs = e.chgAs;
      a.dsgAs = e.dsgAs;
      a.seconds = e.seconds;
      a.clampedPts = e.clampedPts;
    }
    return a;
  }
  /** The SOC count was set from a voltage reading: nothing before now is owed back. */
  void reanchored() { binner_.forgetCounted(); run_.forgetOwed(); }
  /** Switched off, or the sampler stopped: start again from nothing (the fit is kept). */
  void restart(uint32_t nowMs) { binner_.reset(nowMs); run_.clear(); }

  const Fit& fit() const { return fit_; }
  void restoreFit(const FitState& f) { fit_.restore(f); fitDirty_ = false; }
  void clearFit() { fit_.clear(); fitDirty_ = true; }
  bool fitDirty() const { return fitDirty_; }
  void fitSaved() { fitDirty_ = false; }
  uint16_t windows() const { return run_.windows(); }
  bool     resting() const { return run_.resting(); }

 private:
  Binner binner_;
  Run    run_;
  Fit    fit_;
  bool   fitDirty_ = false;
};

}  // namespace autozero
