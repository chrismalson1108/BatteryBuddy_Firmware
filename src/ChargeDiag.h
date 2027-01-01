// ChargeDiag - what one drive says about the charging system (0.50.0, on Luke's
// request). docs/DIAGNOSTICS.md.
//
// PURE, NO ARDUINO, gnu++11: test/chargediag_vectors.cpp drives it through whole
// made-up drives with the real car::Classifier.
//
// A DRIVE opens at a start that caught (or at the first charging voltage, if the
// board did not see the start) and closes when the classifier has seen no running
// engine for kEndQuietS. The last one that closed is kept, for the phone's next visit -
// the last one the board could JUDGE, while there is one (finish()).
//
// ⚠️ ONLY A DRIVE THAT BEGAN WITH A START THE BOARD SAW IS JUDGED (review, 0.50.0).
// The classifier calls any 13.2 V or more Charging: it cannot tell an alternator
// from a battery charger on a parked car. A maintainer floating at 13.3 V for an
// hour would be "ten minutes of charging under the low line", and the app would
// tell the owner of a car that was never started that its alternator is weak; a
// charger's absorption stage reaches 14.8 V on purpose, and a cheap one ripples.
// So with seq 0 the figures are still measured and sent, and judge() sets no
// flag. The cost: a drive whose start the board missed (asleep between timed
// wakes, or a start CrankGate refused) is not judged either. The next start is.
//
// ⚠️ A RESTART IN THE MIDDLE OF A DRIVE MUST NOT COST IT ITS START. This board
// resets - on some phones about once per sync - and a weak battery can brown it
// out on the very crank it has just saved. DiagStore keeps the open drive's
// crank number in RTC memory, and Watch::resume() gives it to the drive that
// opens when charging is next seen, within kEndQuietS of the boot. What the
// drive had measured before the restart is lost; its start is not.
// ⚠️ SO THAT DRIVE IS PARTIAL, AND SAYS SO (fifth review, kFlagPartial). It holds
// only what came after the restart, under the start's number. Two things in it
// would be wrong and are therefore not given: the acceptance figures, which
// count from "when charging began" and would count from the restart instead
// (4 A "after 10 s" on a battery that took 40 A twenty minutes earlier); and
// NOT CHARGING, whose "charged under 30 s" cannot see the charging before the
// restart. The rest - the mean, the high run, the ripple, a sag - describe the
// stretch they were measured over and stand.
// (Not covered: after a restart the classifier no longer knows the engine was
// running, so a car that never reaches 13.2 V again opens no drive at all.)
//
// Over a drive:
//   Voltage     the mean while charging, and the time under 13.4 V and over 14.8 V
//   Ripple      the median peak-to-peak inside 16 ms, volts and amps (Ripple.h)
//   Acceptance  the current into the battery 10, 60 and 300 s after charging
//               began, and the amp-hours in those 300 s
//   Sag         time under 13.0 V with more than 10 A coming OUT of the battery
//               after it had been charging: the alternator not carrying the load
//
// ⚠️ THE APP ALREADY JUDGES THE ALTERNATOR, FROM THIS CAR'S OWN DRIVES, AND THESE
// VERDICTS MUST NOT CONTRADICT IT (app repo src/domain/alerts.ts, rules R4 and
// E45). What it found, and what is taken from it here:
//   - 733a charged at 13.3-13.5 V on hot afternoon drives (board 41-54 degC) and
//     at 14.0-14.1 V on cool mornings. That is a regulator lowering its voltage
//     with temperature, not a weak alternator. So the low line drops 18 mV per
//     degC above 25 (kTempSlope), and LOW wants ten minutes of charging.
//   - An engine stopped with the key on reads exactly like a dead alternator:
//     under 13.0 V, 8-17 A out. The app waits five minutes and asks the phone's
//     GPS. Here SAG also wants ripple, which a stopped alternator does not make.
// Luke's lines (2026-12-28): 13.4-14.5 V good, 14.8 V and over a fault, 250 mV of
// ripple a fault. The app's own are 13.6 V and 15.0 V; the seconds at 15.0 V are
// counted as well so it can keep its rule.
//
// ⚠️ PROVISIONAL: NO FAULTY CHARGING SYSTEM HAS BEEN RECORDED. The ripple and sag
// lines rest on four healthy starts. And a car whose computer lowers the
// alternator on purpose to save fuel will spend time under 13.4 V with nothing
// wrong: the verdicts are for the app to show as "worth a look", not as a fault
// code.

#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "CarState.h"
#include "Ripple.h"

namespace chargediag {

constexpr float kGoodMinV      = 13.4f;    // Luke
constexpr float kHighV         = 14.8f;    // Luke
constexpr float kOverV         = 15.0f;    // the app's OVERCHARGE_VOLTAGE: counted, not judged here
constexpr float kTempSlope     = 0.018f;   // V per degC: the app's alternatorTempAllowanceV
constexpr float kTempRefC      = 25.0f;
constexpr float kLowFloorMinV  = 13.0f;    // the low line never drops under the classifier's runningVolts
constexpr float kHighCeilMaxV  = 15.3f;    // ...nor the high line over this, however cold
constexpr float kLowMinChargeS = 600.0f;   // the app's SUSTAIN_ALTERNATOR_LOW_S
constexpr float kHighRunS      = 60.0f;    // the app's SUSTAIN.alternator: one run this long, not a total
constexpr float kNotChargingS  = 300.0f;   // the app's SUSTAIN_ALTERNATOR_FAULT_S
constexpr float kNotChargingMaxChargeS = 30.0f;
constexpr float kRippleV       = 0.250f;   // Luke: the median of a drive's windows
constexpr uint32_t kRippleMinWindows = 1800;   // 30 s of charging before a median is given
constexpr float kSagV          = 13.0f;
constexpr float kSagA          = -10.0f;   // more than 10 A out of the battery
constexpr float kSagMinS       = 10.0f;    // at a stretch
// The alternator is turning: on the four real starts the key-on quiet before the
// starter is about 10 mV in a window, and the charging after it 84-161 mV.
constexpr float kTurningRippleV = 0.040f;
constexpr uint32_t kTurningMinWindows = 300;
constexpr float kEndQuietS     = 120.0f;   // CarState's own engine-off hold
constexpr float kMinEvidenceS  = 5.0f;     // a drive with less is not kept
constexpr float kAcceptWindowS = 300.0f;
// A start whose record is this fresh on flash at boot is the start of the drive
// that follows, whether or not DiagStore had heard of it before the restart.
constexpr uint32_t kResumeCrankAgeS = 120;

/**
 * At boot: which start does a drive seen in the next kEndQuietS belong to?
 * `openSeq` is the drive that was open when the board went down (RTC memory, 0:
 * none). `newestSeq` and `newestEpoch` are the newest crank on flash, `nowEpoch`
 * the clock (0: not known). A record saved moments before a brownout never
 * reached DiagStore: if it is newer than the open drive and at most
 * kResumeCrankAgeS old, it is the one.
 */
inline uint32_t resumeSeq(uint32_t openSeq, uint32_t newestSeq, uint32_t newestEpoch, uint32_t nowEpoch) {
  const bool fresh = newestSeq != 0u && newestEpoch != 0u && nowEpoch >= newestEpoch &&
                     nowEpoch - newestEpoch <= kResumeCrankAgeS;
  return (fresh && newestSeq > openSeq) ? newestSeq : openSeq;
}

constexpr uint8_t kFlagVoltLow     = 1 << 0;   // ten minutes charging, and the mean under the low line
constexpr uint8_t kFlagVoltHigh    = 1 << 1;   // a minute at a stretch at or over the high line
constexpr uint8_t kFlagRipple      = 1 << 2;   // median ripple 250 mV or more
constexpr uint8_t kFlagSag         = 1 << 3;   // the alternator turning, and the battery carrying the load
constexpr uint8_t kFlagNotCharging = 1 << 4;   // five minutes running without charging (or the key left on)
// Not a finding: the board restarted during this drive, and the block holds only what came after.
constexpr uint8_t kFlagPartial     = 1 << 5;
constexpr uint8_t kFlagFindings    = kFlagVoltLow | kFlagVoltHigh | kFlagRipple | kFlagSag | kFlagNotCharging;

/** Under this mean, ten minutes of charging is "low". No allowance below 25 degC, as the app. */
inline float lowLineV(float tempC) {
  const float drop = (isfinite(tempC) && tempC > kTempRefC) ? kTempSlope * (tempC - kTempRefC) : 0.0f;
  const float v = kGoodMinV - drop;
  return v < kLowFloorMinV ? kLowFloorMinV : v;
}
/** At or over this for a minute is "high". A cold regulator charges higher on purpose. */
inline float highLineV(float tempC) {
  const float rise = (isfinite(tempC) && tempC < kTempRefC) ? kTempSlope * (kTempRefC - tempC) : 0.0f;
  const float v = kHighV + rise;
  return v > kHighCeilMaxV ? kHighCeilMaxV : v;
}

struct Drive {
  bool     valid;
  uint32_t seq;             // the crank that began it; 0: the board did not see the start - NOT JUDGED (judge())
  float    chargeS;         // classifier Charging (13.2 V or more)
  float    notChargeS;      // classifier RunningNotCharging
  float    toGoodS;         // from the start's record to the first 13.4 V; NaN: never, or no start seen
  float    meanV, maxV;     // while charging; NaN: none
  float    underS;          // charging, under 13.4 V
  float    highS, overS;    // at 14.8 V or more; at 15.0 V or more
  float    highRunS;        // the longest stretch at or over the high line
  float    tempC;           // the board, mean while charging; NaN: none
  float    rippleV, rippleA;   // medians while charging; NaN: too few windows
  float    rippleNotV;         // median while running without charging; NaN
  float    rippleSagV;         // median in the sags; NaN
  float    i10, i60, i300;     // amps into the battery that long after charging began; NaN: not reached
  float    ah300;              // net amp-hours in the first 300 s of charging
  float    sagS, sagMinV;      // sagMinV NaN: no sag
  uint8_t  flags;
  bool     partial;            // resumed after a restart: only what came after it (kFlagPartial)
};
inline Drive noDrive() {
  Drive d;
  memset(&d, 0, sizeof d);
  d.toGoodS = d.meanV = d.maxV = d.tempC = d.rippleV = d.rippleA = d.rippleNotV = d.rippleSagV = NAN;
  d.i10 = d.i60 = d.i300 = d.sagMinV = NAN;
  return d;
}

/** Was this the engine, started where the board could see it? Crank numbers start at 1 (StorePolicy.h). */
inline bool judged(const Drive& d) { return d.seq != 0u; }

inline uint8_t judge(const Drive& d) {
  if (!judged(d)) return 0;   // a charger, or a start the board did not see: measured, never judged
  uint8_t f = 0;
  if (d.chargeS >= kLowMinChargeS && isfinite(d.meanV) && d.meanV < lowLineV(d.tempC)) f |= kFlagVoltLow;
  if (d.highRunS >= kHighRunS) f |= kFlagVoltHigh;
  if (isfinite(d.rippleV) && d.rippleV >= kRippleV) f |= kFlagRipple;
  if (d.sagS >= kSagMinS && isfinite(d.rippleSagV) && d.rippleSagV >= kTurningRippleV) f |= kFlagSag;
  // Not of a partial drive: how long it charged before the restart is not known.
  if (!d.partial && d.notChargeS >= kNotChargingS && d.chargeS < kNotChargingMaxChargeS) f |= kFlagNotCharging;
  if (d.partial) f |= kFlagPartial;
  return f;
}

/** One loop pass. */
struct Pass {
  float      dtS;
  bool       have;     // a finite reading
  float      volts;    // mean over the pass
  float      amps;     // + into the battery
  float      tempC;    // NaN: none usable
  car::State st;
  const ripple::Stats* rip;   // the windows closed since the last pass; may be null
};

class Watch {
 public:
  Watch() { reset(); last_ = noDrive(); pendingSeq_ = 0; pendingS_ = 0.0f; }

  /**
   * A start that caught: a drive begins with crank `seq`. A drive already open is
   * closed first; returns true when that one was worth keeping and last() changed,
   * exactly as pass() does when a drive closes by itself.
   */
  bool started(uint32_t seq) {
    const bool kept = open_ ? finish() : false;
    reset();
    open_ = true;
    seq_ = seq;
    fromStart_ = true;
    pendingSeq_ = 0;
    return kept;
  }

  /**
   * After a restart: the drive that start `seq` began was open when the board went
   * down. The drive that opens within kEndQuietS takes that start, and is judged.
   */
  void resume(uint32_t seq) { pendingSeq_ = seq; pendingS_ = 0.0f; }
  /** The start a restart must not lose: the open drive's, or one still waiting to be resumed. 0: none. */
  uint32_t resumableSeq() const { return open_ ? seq_ : pendingSeq_; }

  /** Fold one pass in. Returns true when a drive closed on it and last() changed. */
  bool pass(const Pass& p) {
    const float dt = (isfinite(p.dtS) && p.dtS > 0.0f) ? p.dtS : 0.0f;
    const bool charging = p.have && p.st == car::State::Charging;
    const bool running  = charging || (p.have && p.st == car::State::RunningNotCharging);
    if (!open_) {
      if (!charging) {
        // A start waiting to be resumed: the engine has kEndQuietS to show.
        if (pendingSeq_ != 0u) { pendingS_ += dt; if (pendingS_ >= kEndQuietS) pendingSeq_ = 0u; }
        return false;
      }
      const uint32_t resumed = pendingSeq_;
      reset();
      open_ = true;
      seq_ = resumed;              // 0: the board did not see this drive's start
      partial_ = resumed != 0u;    // a known start, and only the part after the restart
      pendingSeq_ = 0u;
    }
    t_ += dt;
    quiet_ = running ? 0.0f : quiet_ + dt;
    if (quiet_ >= kEndQuietS) return finish();
    if (!p.have || !isfinite(p.volts)) return false;
    const float v = p.volts, a = isfinite(p.amps) ? p.amps : 0.0f;

    if (began_) tc_ += dt;
    if (charging) {
      began_ = true;
      chargeS_ += dt;
      sumV_ += static_cast<double>(v) * dt;
      if (v > maxV_) maxV_ = v;
      if (isfinite(p.tempC)) { sumT_ += static_cast<double>(p.tempC) * dt; tempS_ += dt; }
      if (v < kGoodMinV) underS_ += dt;
      if (v >= kHighV) highS_ += dt;
      if (v >= kOverV) overS_ += dt;
      if (v >= highLineV(p.tempC)) { highRun_ += dt; if (highRun_ > highRunMax_) highRunMax_ = highRun_; }
      else highRun_ = 0.0f;
      if (!reached_ && v >= kGoodMinV) { reached_ = true; toGood_ = t_; }
      if (p.rip) { ripple::add(&hv_, p.rip->v); ripple::add(&ha_, p.rip->a); }
    } else {
      highRun_ = 0.0f;
      if (p.st == car::State::RunningNotCharging) {
        notS_ += dt;
        if (p.rip) ripple::add(&hvNot_, p.rip->v);
      }
    }

    // Acceptance: the current into the battery at set times after charging began.
    if (began_) {
      if (tc_ <= kAcceptWindowS) ah_ += static_cast<double>(a) * dt / 3600.0;
      around(tc_, 10.0f, 2.0f, a, dt, &s10_, &w10_);
      around(tc_, 60.0f, 5.0f, a, dt, &s60_, &w60_);
      around(tc_, 300.0f, 10.0f, a, dt, &s300_, &w300_);
    }

    // Sag: it had been charging, and now the battery is carrying the car.
    if (chargeS_ >= kMinEvidenceS && v < kSagV && a < kSagA) {
      run_ += dt;
      if (v < runMin_) runMin_ = v;
      if (p.rip) ripple::add(&hvSag_, p.rip->v);
    } else {
      endRun();
    }
    return false;
  }

  bool open() const { return open_; }
  bool haveLast() const { return last_.valid; }
  const Drive& last() const { return last_; }
  void restoreLast(const Drive& d) { last_ = d; }
  /** The drive in progress, with what can be said so far. */
  Drive current() const {
    Drive d = noDrive();
    if (!open_) return d;
    d.valid = true;
    d.seq = seq_;
    d.chargeS = chargeS_;
    d.notChargeS = notS_;
    d.toGoodS = (fromStart_ && reached_) ? toGood_ : NAN;
    d.meanV = chargeS_ > 0.0f ? static_cast<float>(sumV_ / chargeS_) : NAN;
    d.maxV = chargeS_ > 0.0f ? maxV_ : NAN;
    d.underS = underS_;
    d.highS = highS_;
    d.overS = overS_;
    d.highRunS = highRunMax_;
    d.tempC = tempS_ > 0.0f ? static_cast<float>(sumT_ / tempS_) : NAN;
    d.rippleV = ripple::median(hv_, ripple::kVoltBin, kRippleMinWindows);
    d.rippleA = ripple::median(ha_, ripple::kAmpBin, kRippleMinWindows);
    d.rippleNotV = ripple::median(hvNot_, ripple::kVoltBin, kTurningMinWindows);
    d.rippleSagV = ripple::median(hvSag_, ripple::kVoltBin, kTurningMinWindows);
    // Acceptance counts from when charging BEGAN. A partial drive only knows when it
    // was next seen after the restart, so it gives none (the wire's "did not get that far").
    d.partial = partial_;
    d.i10 = (!partial_ && w10_ > 0.0f) ? s10_ / w10_ : NAN;
    d.i60 = (!partial_ && w60_ > 0.0f) ? s60_ / w60_ : NAN;
    d.i300 = (!partial_ && w300_ > 0.0f) ? s300_ / w300_ : NAN;
    d.ah300 = partial_ ? NAN : static_cast<float>(ah_);
    const bool runCounts = run_ >= kSagMinS;
    d.sagS = sagS_ + (runCounts ? run_ : 0.0f);
    const float m = (runCounts && runMin_ < sagMin_) ? runMin_ : sagMin_;
    d.sagMinV = m < 1e8f ? m : NAN;
    d.flags = judge(d);
    return d;
  }

 private:
  static void around(float t, float at, float half, float a, float dt, float* sum, float* w) {
    if (t >= at - half && t <= at + half) { *sum += a * dt; *w += dt; }
  }
  void endRun() {
    if (run_ >= kSagMinS) {
      sagS_ += run_;
      if (runMin_ < sagMin_) sagMin_ = runMin_;
    }
    run_ = 0.0f;
    runMin_ = 1e9f;
  }
  bool finish() {
    endRun();
    const Drive d = current();
    open_ = false;
    if (d.chargeS + d.notChargeS < kMinEvidenceS) return false;   // a start that did not catch: nothing to keep
    // ⚠️ A DRIVE THE BOARD COULD JUDGE IS NOT DISPLACED BY ONE IT COULD NOT (sixth review).
    // There is one slot, and the phone has usually left before a drive closes, so it
    // reads that drive at its NEXT visit. A maintainer overnight, a solar panel each
    // sunny day, or a start the board slept through all finish in between as seq 0 -
    // and the drive with the verdict was gone before anything had read it. An unjudged
    // session is kept only while there is no judged drive to keep; while it runs it is
    // still the wire's "drive in progress".
    if (!judged(d) && last_.valid && judged(last_)) return false;
    last_ = d;
    return true;
  }
  void reset() {
    open_ = false; fromStart_ = false; began_ = false; reached_ = false; partial_ = false;
    seq_ = 0;
    t_ = quiet_ = tc_ = chargeS_ = notS_ = tempS_ = underS_ = highS_ = overS_ = 0.0f;
    highRun_ = highRunMax_ = toGood_ = 0.0f;
    sumV_ = sumT_ = ah_ = 0.0;
    maxV_ = -1e9f;
    s10_ = w10_ = s60_ = w60_ = s300_ = w300_ = 0.0f;
    run_ = 0.0f; runMin_ = 1e9f; sagS_ = 0.0f; sagMin_ = 1e9f;
    ripple::clear(&hv_); ripple::clear(&ha_); ripple::clear(&hvNot_); ripple::clear(&hvSag_);
  }

  bool     open_, fromStart_, began_, reached_, partial_;
  uint32_t seq_;
  uint32_t pendingSeq_;   // resume(): not touched by reset()
  float    pendingS_;
  float    t_, quiet_, tc_, chargeS_, notS_, tempS_, underS_, highS_, overS_, highRun_, highRunMax_, toGood_, maxV_;
  double   sumV_, sumT_, ah_;
  float    s10_, w10_, s60_, w60_, s300_, w300_;
  float    run_, runMin_, sagS_, sagMin_;
  ripple::Hist hv_, ha_, hvNot_, hvSag_;
  Drive    last_;
};

}  // namespace chargediag
