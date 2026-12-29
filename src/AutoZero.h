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
};
inline Pass noPass() {
  Pass p;
  p.dtS = 0.0f; p.counts = 0.0; p.volts = NAN; p.tempC = NAN;
  p.usable = false; p.active = false; p.countedAs = 0.0;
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
  double chgAs, dsgAs;   // what the SOC count integrated in it: in, and out (negative)
};
inline Window noWindow() {
  Window w;
  w.closed = false; w.calm = Calm::NoData; w.counts = 0.0; w.tempC = NAN; w.volts = NAN;
  w.seconds = 0.0f; w.spreadCounts = 0.0f; w.chgAs = 0.0; w.dsgAs = 0.0;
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
    if (isfinite(p.countedAs)) {
      if (p.countedAs > 0.0) chg_ += p.countedAs;
      else                   dsg_ += p.countedAs;
    }
    return out;
  }

  /** The SOC count was re-anchored: nothing integrated before now is owed back. */
  void forgetCounted() { chg_ = 0.0; dsg_ = 0.0; }

 private:
  void clearBin() { bSumC_ = bSumV_ = bSumT_ = 0.0; bDt_ = bTDt_ = 0.0f; bActive_ = false; }
  void clearWindow() {
    nBins_ = nValid_ = nTemp_ = 0;
    vMin_ = 1e9f; vMax_ = -1e9f;
    tSum_ = vSum_ = 0.0; secs_ = 0.0f; chg_ = dsg_ = 0.0; active_ = false;
  }
  void closeBin() {
    if (bActive_) active_ = true;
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
  Window closeWindow(float ampsPerCount) {
    Window w = noWindow();
    w.closed = true;
    w.seconds = secs_;
    w.chgAs = chg_;
    w.dsgAs = dsg_;
    if (active_) {
      w.calm = Calm::Active;
    } else if (nValid_ < kMinBins) {
      w.calm = Calm::NoData;
    } else {
      float s[kBins];
      memcpy(s, bins_, sizeof(float) * nValid_);
      for (uint8_t i = 1; i < nValid_; ++i) {       // 60 floats: insertion sort
        const float x = s[i];
        int8_t j = static_cast<int8_t>(i) - 1;
        while (j >= 0 && s[j] > x) { s[j + 1] = s[j]; --j; }
        s[j + 1] = x;
      }
      const uint8_t n = nValid_, cut = static_cast<uint8_t>((n - 1) / 10);
      w.counts = (n & 1) ? s[n / 2] : 0.5 * (static_cast<double>(s[n / 2 - 1]) + s[n / 2]);
      w.spreadCounts = s[n - 1 - cut] - s[cut];
      w.volts = static_cast<float>(vSum_ / n);
      if (w.spreadCounts * ampsPerCount > kMaxSpreadA) w.calm = Calm::Spread;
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
  double   chg_ = 0.0, dsg_ = 0.0;
  bool     active_ = false;
};

/** What a closed window means for the quiet run. */
struct RestEvent {
  bool     rest;        // known rest: counts and tempC are where the zero belongs
  bool     restarted;   // this window began a new run
  bool     slope;       // (tempC, counts) is a point for the tempco fit
  uint16_t windows;     // the run's length, this window included; 0: no run
  double   counts;
  float    tempC;
  // Owed to the SOC count on a rest event: the whole run at the first, one window after.
  double   chgAs, dsgAs;
  float    seconds;
};
inline RestEvent noEvent() {
  RestEvent e;
  e.rest = e.restarted = e.slope = false; e.windows = 0; e.counts = 0.0; e.tempC = NAN;
  e.chgAs = e.dsgAs = 0.0; e.seconds = 0.0f;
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
    owedS_ += w.seconds;
    e.windows = n_;
    e.counts = w.counts;
    e.tempC = w.tempC;
    e.slope = n_ > kSlopeFromWindow;
    if (n_ >= kRestWindows) {
      e.rest = true;
      e.chgAs = owedChg_;
      e.dsgAs = owedDsg_;
      e.seconds = owedS_;
      forgetOwed();
    }
    return e;
  }
  /** The SOC count was re-anchored: what it integrated before that is no longer owed. */
  void forgetOwed() { owedChg_ = owedDsg_ = 0.0; owedS_ = 0.0f; }
  void clear() { n_ = 0; forgetOwed(); }
  uint16_t windows() const { return n_; }
  bool     resting() const { return n_ >= kRestWindows; }

 private:
  static bool agrees(const Window& w, double counts, float tempC, float stepA, float ampsPerCount) {
    return fabs(w.counts - counts) * ampsPerCount <= stepA + kStepPerC * fabsf(w.tempC - tempC);
  }
  uint16_t n_ = 0;
  double   lastCounts_ = 0.0, firstCounts_ = 0.0;
  float    lastTemp_ = NAN, firstTemp_ = NAN;
  double   owedChg_ = 0.0, owedDsg_ = 0.0;
  float    owedS_ = 0.0f;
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
};
enum class Verdict : uint8_t {
  None = 0,
  Store,     // write zeroCounts, stamped with this temperature
  Keep,      // the standing zero is right to within kMinMoveA
  Load,      // more discharge than the gate: a load, not absorbed
  Band,      // too far for an offset, and not reached by small steps
  Ceiling,   // past 2 A: no offset is that large
  NoTemp,    // never stored without a stamp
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

inline Decision judge(double restCounts, float tempC, const Standing& s, const Config& c, float ampsPerCount,
                      bool tcChange) {
  Decision d;
  d.v = Verdict::None; d.zeroCounts = 0; d.beyondBand = false; d.residualA = 0.0f; d.gateA = 0.0f;
  if (!isfinite(tempC) || tempC <= -45.0f || tempC >= 130.0f || !isfinite(restCounts) || !(ampsPerCount > 0.0f)) {
    d.v = Verdict::NoTemp;
    return d;
  }
  // The zero that makes the rest reading equal minus the standing draw.
  const double target = restCounts + static_cast<double>(c.drawA) / ampsPerCount;
  if (fabs(target) > static_cast<double>(zeroguard::kForceCeilingCounts)) { d.v = Verdict::Ceiling; return d; }
  d.zeroCounts = static_cast<int32_t>(lround(target));
  const bool inBand = zeroguard::magnitude(d.zeroCounts) <= zeroguard::kMaxPlausibleZeroCounts;

  // Nothing to steer by: never zeroed, or a zero with no temperature. The band decides.
  if (!s.zeroed || !isfinite(s.zeroTempC)) {
    d.v = inBand ? Verdict::Store : Verdict::Band;
    return d;
  }
  const float dT = tempC - s.zeroTempC;
  const double standing = static_cast<double>(s.zeroCounts) + static_cast<double>(dT) * s.tcCountsPerC;
  d.residualA = static_cast<float>((target - standing) * ampsPerCount);
  d.gateA = kGateA + (s.tcTrusted ? kGatePerCTrusted : kGatePerCUntrusted) * fabsf(dT);
  if (d.residualA < -d.gateA) { d.v = Verdict::Load; return d; }
  if (!inBand) {
    if (d.residualA > d.gateA) { d.v = Verdict::Band; return d; }
    d.beyondBand = true;
  }
  d.v = (fabsf(d.residualA) < kMinMoveA && !tcChange) ? Verdict::Keep : Verdict::Store;
  return d;
}

/** Does this verdict mean the window was the car at its standing draw? */
inline bool atRest(Verdict v) { return v == Verdict::Store || v == Verdict::Keep; }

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
};

class Tracker {
 public:
  Action pass(const Pass& p, uint32_t nowMs, const Standing& s, const Config& c, float ampsPerCount) {
    Action a;
    a.windowClosed = false; a.calm = Calm::NoData; a.windows = run_.windows(); a.event = false;
    a.decision.v = Verdict::None; a.decision.zeroCounts = 0; a.decision.beyondBand = false;
    a.decision.residualA = 0.0f; a.decision.gateA = 0.0f;
    a.tempC = NAN; a.setTc = false; a.tc = 0.0f;
    a.retract = false; a.chgAs = a.dsgAs = 0.0; a.seconds = 0.0f;
    const Window w = binner_.pass(p, nowMs, ampsPerCount);
    if (!w.closed) return a;
    a.windowClosed = true;
    a.calm = w.calm;
    const RestEvent e = run_.add(w, ampsPerCount);
    a.windows = e.windows;
    if (e.restarted) fit_.newGroup();
    if (e.slope) { fit_.add(e.tempC, e.counts); fitDirty_ = true; }
    if (!e.rest) return a;
    const bool wantTc = c.tempco && fit_.trusted() && fabsf(fit_.slope() - s.tcCountsPerC) >= kMinTcMove;
    a.event = true;
    a.tempC = e.tempC;
    a.decision = judge(e.counts, e.tempC, s, c, ampsPerCount, wantTc);
    if (a.decision.v == Verdict::Store && wantTc) { a.setTc = true; a.tc = fit_.slope(); }
    if (atRest(a.decision.v)) {
      a.retract = true;
      a.chgAs = e.chgAs;
      a.dsgAs = e.dsgAs;
      a.seconds = e.seconds;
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
