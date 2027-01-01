// Continuous state of charge — the CDR's coulomb flowchart, as runnable maths.
//
// PURE, NO ARDUINO, so test/soc_vectors.cpp can run it on a host. Everything
// here is deterministic given (dt, amps, tempC).
//
// ⚠️ THE CDR SAYS THE GAIN LUT "WILL BE DERIVED ... USING MATLAB SIMULINK".
// It does not exist yet. So this ships a SEEDED table plus the CDR's own error
// -learning step, which is the honest shape: start from published lead-acid
// behaviour, then let each measured OCV correct the gains. A LUT invented here
// and presented as derived would be a fiction that looks like data.
//
// ⚠️ SINCE 0.34.0 THE LEARNING STEP IS OFF (Tracker::kLearnEnabled, decision
// D8): one trip's evidence is far noisier than the seed it would correct, so
// the board counts with the seeded table and learn() stays compiled and tested.

#pragma once
#include <math.h>
#include <stdint.h>
#include "Estimate.h"

namespace soc {

/* ------------------------------------------------------------------ *
 * Capacity vs temperature
 * ------------------------------------------------------------------ */

/**
 * Usable capacity as a fraction of the 25 C rating.
 *
 * Lead-acid loses a large part of its capacity cold — this is a different
 * effect from the resistance rise in Estimate.h's tempFactor and must not be
 * confused with it. Seed values from published discharge curves. (The old
 * note said learn() refines them in service; it never did - learn() moves the
 * efficiency gains, not this curve - and it is off since 0.34.0.)
 */
inline float capacityFactor(float tempC) {
  if (tempC <= -20.0f) return 0.60f;
  if (tempC <=   0.0f) return 0.60f + (tempC - -20.0f) * (0.80f - 0.60f) / 20.0f;
  if (tempC <=  25.0f) return 0.80f + (tempC -   0.0f) * (1.00f - 0.80f) / 25.0f;
  if (tempC <=  40.0f) return 1.00f + (tempC -  25.0f) * (1.02f - 1.00f) / 15.0f;
  return 1.02f;
}

/**
 * Amp-seconds for a FULL charge of `ah` amp-hours at this temperature.
 *
 * CDR worked example lives one derivative away: 600 CCA -> 60 Ah, and 1% of
 * that is 2160 As, so a full charge is 216000 As at 25 C.
 */
inline float fullChargeAsFromAh(float ah, float tempC) {
  return 3600.0f * ah * capacityFactor(tempC);
}

/** The CCA/10 form of the same thing, for callers that only have a CCA. */
inline float fullChargeAs(float cca, float tempC) {
  return fullChargeAsFromAh(est::ahFromCca(cca), tempC);
}

/* ------------------------------------------------------------------ *
 * Gains
 * ------------------------------------------------------------------ */

/**
 * Coulombic efficiency, charge and discharge, learned per temperature band.
 *
 * ⚠️ EFFICIENCY, NOT THE CDR's COMBINED G = eta/K_temp. Storing the combined
 * gain bakes the battery's CAPACITY into the table, so the learned LUT stops
 * being valid the moment a different battery is fitted - which on a project
 * that replaces batteries to test SOH is the normal case, not an edge one.
 * Efficiency is dimensionless and transfers; K is recomputed from the rating.
 */
struct Gains {
  // Four temperature bands matching capacityFactor's knees.
  float chg[4] = { 0.70f, 0.80f, 0.90f, 0.88f };   // charge acceptance
  float dsg[4] = { 1.00f, 1.00f, 1.00f, 1.00f };   // discharge is ~lossless in coulombs
};

inline int tempBand(float tempC) {
  if (tempC <= -10.0f) return 0;
  if (tempC <=  10.0f) return 1;
  if (tempC <=  32.0f) return 2;
  return 3;
}

/**
 * The current to feed Tracker::sample() for one loop pass: the time-weighted
 * mean of every conversion the sampler integrated since the last pass, or
 * `fallback` (the latest single conversion) when it integrated nothing.
 *
 * ⚠️ THE MEAN, NOT ONE CONVERSION (audit item 18, 2026-10-09). The loop runs
 * at most every 50 ms and used to integrate snapshot().amps - the single most
 * recent 256 us conversion - times the whole 50 ms. The ADC converts 3906
 * times a second, so 194 of every 195 readings were thrown away and the
 * counter integrated a 0.5 % sample of the current. Unbiased for steady
 * current, but anything that moves faster than the loop - injector and
 * ignition pulses, PWM fans, alternator ripple, a module waking - was aliased
 * rather than averaged, and the park mean inherited every single sample's
 * ~35 mA peak-to-peak noise.
 *
 * Mean x wall-clock dt, rather than the amp-seconds alone, so a sampler gap
 * longer than its 100 ms cut-off is filled at the interval's mean instead of
 * read as zero current. seconds == 0 means the sampler did not run (stopped
 * for a console diagnostic): the old single-reading behaviour is the honest
 * fallback there.
 */
inline float intervalAmps(double ampSeconds, double seconds, float fallback) {
  if (seconds > 0.0 && isfinite(ampSeconds)) return (float)(ampSeconds / seconds);
  return fallback;
}

/**
 * What one loop pass feeds Tracker::sample(), once the current guard has had its say (0.34.0, B4.7):
 * `s`/`as` are the seconds and amp-seconds the guard ACCEPTED, `refusedS` the seconds it refused
 * (Sampler::chargeInterval), `dt` the wall time of the pass.
 *
 *   - accepted time:     integrate as/s over dt x s / (s + refusedS) - the refused fraction of the pass is
 *                        NOT filled with the accepted mean (the old dt would have credited a rail's 21 s
 *                        with the drive's mean current instead);
 *   - only refused time: integrate nothing (main.cpp notes the refusal instead);
 *   - neither (the sampler did not run - a console diagnostic): the single latest conversion, as before,
 *                        but only when the guard accepts it too (`fallbackAccepted`).
 *
 * integrate false means "do not call sample() this pass".
 */
struct PassCharge {
  bool  integrate;
  float amps;
  float dt;
};
inline PassCharge passCharge(double as, double s, double refusedS, float fallback, bool fallbackAccepted,
                             float dt) {
  const bool refused = refusedS > 0.0 && isfinite(refusedS);
  if (s > 0.0 && isfinite(as)) {
    const float w = refused ? (float)((double)dt * s / (s + refusedS)) : dt;
    return PassCharge{ true, (float)(as / s), w };
  }
  if (refused || !fallbackAccepted) return PassCharge{ false, 0.0f, 0.0f };
  return PassCharge{ true, fallback, dt };
}

/* ------------------------------------------------------------------ *
 * The anchor: what kind of reading set the count, and how long ago
 * ------------------------------------------------------------------ */

/**
 * What kind of rested reading anchored the counter (0.34.0, B2.6).
 *
 * ⚠️ NOT ALL ANCHORS ARE THE SAME CLAIM. A 12-hour reading (TrueRested) is a
 * measured open-circuit voltage; a 65-minute result (Extrapolated or
 * SettledTerminal) read 17-186 mV high on 733a (9 accepted in 21 days, 4 of
 * them ending at exactly 100 %). The kind travels on the wire (RawState byte 1
 * bit 1) so the app can tell them apart, and it is what stops a 65-minute
 * result re-anchoring a counter that already has an anchor (OcvAnchor.h).
 *
 * None = an anchor with no stated provenance: the one-argument setSoc() the
 * host vectors use, or a snapshot restored from a firmware that did not save
 * the kind. It goes out exactly like a 65-minute/restored anchor (bit 1 clear).
 */
enum class AnchorKind : uint8_t {
  None      = 0,
  Rested65  = 1,   // a 65-minute result: Extrapolated or SettledTerminal
  Rested12h = 2,   // TrueRested: 12 h of uninterrupted quiet, measured directly
};

/**
 * The anchor age code, RawState byte 1 bits 2-7 (plan 4.1). `ageS` is an age
 * in seconds; `known` false means the board cannot say.
 *
 *   h = max(1, ceil(ageS / 3600))
 *   code = h <= 31 ? h : min(62, 31 + ceil((h - 31) / 4))
 *   unknown, non-finite, negative or over 155 h -> 63
 *
 * ⚠️ ROUNDED UP, SO THE ROUNDING NEVER UNDER-REPORTS: the app reads code N as
 * "at most N hours" (31 + 4(N - 31) above 31). 1-hour steps to 31 h, then
 * 4-hour steps to 155 h, beyond the longest gap observed (91.7 h on 733a).
 * The INPUT age is made not-short separately: Tracker::anchorAgeS latches a
 * millis() age past 155 h (so a 49.7-day wrap cannot read small), and main.cpp
 * widens both wall-clock ends by the RC clock's residual (clockAllowanceS at
 * the stamp, clockAllowanceReadS at the read).
 *
 * ⚠️ A NEGATIVE AGE IS UNKNOWN (63), NOT "AT MOST 1 h". A cross-boot age
 * (now - anchor epoch) goes negative when the clock was stepped backwards, and
 * max(1, ...) would then report the oldest anchor as the freshest. The app's
 * anchorAgeCode (src/domain/rawState.ts, B1.4) applies the same table; the
 * rows in test/socwiring_vectors.cpp are the rows its tests pin.
 *
 * 0 ("not reported") is never returned: an unanchored counter sends byte 1 =
 * 0x00 exactly, which packRawState enforces whatever this says.
 */
constexpr uint8_t kAgeCodeUnknown   = 63;
constexpr uint8_t kAgeCodeLastHour  = 31;
constexpr uint8_t kAgeCodeLastBound = 62;
constexpr uint32_t kAgeMaxBoundedS  = 155u * 3600u;

/**
 * The wall clock's worst-case rate error after its correction, f (B2.6 review).
 *
 * ⚠️ 10 %, DERIVED, NOT MEASURED. The RTC's RC oscillator runs "roughly
 * +/-2-5%" (Clock.h) and the drift correction is clamped to +/-5 %
 * (clk::correctionPpm). A correction learned at one temperature and applied at
 * another can sit on the far side of the raw rate, so |raw - correction| <= 10 %.
 * The phone is the only authority; this bounds how far the board's own clock
 * can have wandered from it since.
 *
 * ⚠️ THE TWO ENDS NEED DIFFERENT FRACTIONS OF THE MEASURED INTERVAL. `s` is the
 * time since the sync AS THE BOARD COUNTED IT; the true time t lies in
 * [s/(1+f), s/(1-f)]. So the board can be AHEAD by at most s - s/(1+f) =
 * s*f/(1+f) <= s*f (the stamp side, clockAllowanceS), but BEHIND by up to
 * s/(1-f) - s = s*f/(1-f), 11.1 % of s at f = 10 % (the read side,
 * clockAllowanceReadS). Using f on the read side under-covered a slow clock by
 * 1.1 % of the interval (B2.6 review notes, B3.6).
 */
constexpr uint32_t kClockResidualInv = 10;   // f = 1 / 10
constexpr double kClockResidualFraction = 1.0 / kClockResidualInv;

/** ceil(s / d) in integers: exact, where s * 0.1 in double can land a hair above an integer. */
inline uint32_t ceilDiv(uint32_t s, uint32_t d) { return s / d + (s % d ? 1u : 0u); }

/** Stamp side: seconds the clock may be AHEAD, ceil(s * f); 0 if never synced. */
inline uint32_t clockAllowanceS(uint32_t sinceSyncS) {
  if (sinceSyncS == UINT32_MAX) return 0u;
  return ceilDiv(sinceSyncS, kClockResidualInv);
}

/** Read side: seconds the clock may be BEHIND, ceil(s * f/(1-f)) = ceil(s / 9) (11.1 %); 0 if never synced. */
inline uint32_t clockAllowanceReadS(uint32_t sinceSyncS) {
  if (sinceSyncS == UINT32_MAX) return 0u;
  return ceilDiv(sinceSyncS, kClockResidualInv - 1u);
}

/**
 * The epoch to STAMP a new anchor with: now moved EARLIER by the allowance, so
 * every later age (now - stamp) is at least the truth even if this clock is
 * ahead. 0 (= untrusted) stays 0.
 */
inline uint32_t anchorStampEpoch(uint32_t nowEpoch, uint32_t sinceSyncS) {
  if (nowEpoch == 0u) return 0u;
  const uint32_t a = clockAllowanceS(sinceSyncS);
  return nowEpoch > a ? nowEpoch - a : 0u;
}

/**
 * The "now" to count an anchor's age to: moved LATER by the read-side
 * allowance (f/(1-f) of the interval), so a clock running behind cannot make
 * the age short. 0 stays 0; saturates.
 */
inline uint32_t anchorAgeNowEpoch(uint32_t nowEpoch, uint32_t sinceSyncS) {
  if (nowEpoch == 0u) return 0u;
  const uint32_t a = clockAllowanceReadS(sinceSyncS);
  return nowEpoch <= UINT32_MAX - a ? nowEpoch + a : UINT32_MAX;
}

inline uint8_t anchorAgeCode(bool known, double ageS) {
  if (!known || !isfinite(ageS) || ageS < 0.0 || ageS > (double)kAgeMaxBoundedS) return kAgeCodeUnknown;
  double h = ceil(ageS / 3600.0);
  if (h < 1.0) h = 1.0;
  if (h <= (double)kAgeCodeLastHour) return (uint8_t)h;
  const double c = (double)kAgeCodeLastHour + ceil((h - (double)kAgeCodeLastHour) / 4.0);
  return (uint8_t)(c < (double)kAgeCodeLastBound ? c : (double)kAgeCodeLastBound);
}

/* ------------------------------------------------------------------ *
 * The tracker
 * ------------------------------------------------------------------ */

/** What one 60-second window accumulated. */
struct Window {
  double asChg = 0.0;      // amp-seconds in  (current > 0)
  double asDsg = 0.0;      // amp-seconds out (current < 0, kept negative)
  double tempSum = 0.0;
  double currSum = 0.0;
  uint32_t n = 0;
  // ⚠️ ITS OWN COUNT. A NaN temperature (a dropped I2C ping) is left out of
  // tempSum, so it must be left out of the divisor too - dividing by n read
  // 20 C plus one missed ping as 10 C, and this average picks the gain band.
  uint32_t tempN = 0;
  float seconds = 0.0f;

  void add(float amps, float tempC, float dt) {
    if (!(dt > 0.0f) || !isfinite(amps)) return;
    if (amps >= 0.0f) asChg += (double)amps * dt;
    else              asDsg += (double)amps * dt;
    if (isfinite(tempC)) { tempSum += tempC; tempN++; }
    currSum += amps;
    n++;
    seconds += dt;
  }
  float tempAvg() const { return tempN ? (float)(tempSum / tempN) : NAN; }
  float currAvg() const { return n ? (float)(currSum / n) : NAN; }
  void reset() { *this = Window{}; }
};

class Tracker {
 public:
  /**
   * The capacity the counter divides by, in amp-hours.
   *
   * ⚠️ THE RATED Ah WINS; CCA/10 IS ONLY THE FALLBACK (cross:X-03, W2-002).
   * The app has sent rated_ah in the commissioning write since the start and
   * this tracker ignored it, scaling to CCA/10 instead - 62.5 Ah for
   * Lukesmobile's 625 CCA / 50 Ah battery, +25 %; +42 % on the 640 CCA / 45 Ah
   * Toyota. The phone divided by the real Ah, so the two SOC figures diverged
   * from the same anchor before either re-anchored. Both sides now apply
   * `ratedAh > 0 ? ratedAh : cca / 10`, and the Ah in use goes out in RawState
   * bytes 73-74 so a disagreement is visible rather than inferred.
   */
  void setCapacity(float cca, float ratedAh) {
    const float ah = (ratedAh > 0.0f) ? ratedAh : est::ahFromCca(cca);
    capacityAh_ = (isfinite(ah) && ah > 0.0f) ? ah : 0.0f;
  }
  /** The CCA-only form every pre-0.28 caller used: the CCA/10 fallback. */
  void setCapacity(float cca) { setCapacity(cca, 0.0f); }
  /** Amp-hours in use; 0 until something has been commissioned. */
  float capacityAh() const    { return capacityAh_; }
  /**
   * Anchor the counter with no stated provenance: kind None, age unknown.
   * The host vectors use it; main.cpp always uses the four-argument form.
   */
  void setSoc(float pct)      { setSoc(pct, AnchorKind::None, 0u, 0u); anchorMsValid_ = false; }
  /**
   * Anchor the counter from a rested reading taken NOW (B2.6).
   *
   * `nowMs` is millis() at the anchor, so the age within this boot is exact.
   * `epoch` is the wall clock at the anchor ONLY when the clock is trustworthy
   * (synced since power-on AND within the last day - main.cpp
   * clockTrustedToStamp()), else 0: it is what the age is counted from after
   * a reboot, and a guessed or drifted epoch would make a stale anchor look
   * fresh. main.cpp passes anchorStampEpoch(), already moved earlier by the
   * clock's residual.
   */
  void setSoc(float pct, AnchorKind kind, uint32_t nowMs, uint32_t epoch) {
    soc_ = clamp(pct);
    anchored_ = true;
    anchorKind_ = kind;
    anchorMs_ = nowMs;
    anchorMsValid_ = true;
    msAgedOut_ = false;
    anchorEpoch_ = epoch;
    restored_ = false;
    // A new anchor starts a new count: the holes the guard left in the old
    // one are behind it (RawState CURRENT_REFUSED is "since the last anchor").
    refusedAs_ = 0.0;
    refusedSeconds_ = 0.0;
    uncountedS_ = 0u;   // ...and nothing has gone uncounted since it
    ++anchorGen_;
  }
  /**
   * Resume an anchored count from NVS (socstore::applyTo).
   *
   * ⚠️ A RESTORED ANCHOR IS REPORTED AS RESTORED, WHATEVER KIND IT WAS (C8).
   * The snapshot is up to kMaxRestoreAgeS old and up to kSaveIntervalMs of
   * integration was lost with the reset - 5-10 Ah during a drive - so a
   * restored TrueRested anchor is no longer the 12-hour measurement it was.
   * wireKindBit() is 0 for it; the stored kind and epoch are kept for the
   * console and for the age code only. The age comes from the epoch, never from
   * millis(): this boot did not see the anchor.
   */
  void restoreSoc(float pct, AnchorKind kind, uint32_t epoch) {
    soc_ = clamp(pct);
    anchored_ = true;
    anchorKind_ = kind;
    anchorMs_ = 0;
    anchorMsValid_ = false;
    msAgedOut_ = false;
    anchorEpoch_ = epoch;
    restored_ = true;
    uncountedS_ = 0u;   // restoreUncounted() says otherwise
  }
  /**
   * How long the resumed figure had gone uncounted, asleep, since its anchor
   * (0.50.0, fifth review). Called right after restoreSoc(), as restoreRefused() is.
   *
   * The count stops while the board is in deep sleep. SleepCycle.h adds that time
   * up (socSleptS) and refuses the figure past 12 h of it. The tally lived in
   * SleepAuto's RAM, so an ordinary restart between two cycles - this board
   * resets at about every app sync on some phones - brought the figure back from
   * NVS with the tally at 0, and a figure the cycle had ALREADY refused came back
   * to life the same way. It is the figure's own property, so it lives here with
   * the figure: SocStore saves it with the snapshot (key `unc`) and the sleep
   * cycle carries it. A new anchor clears it.
   */
  void restoreUncounted(uint32_t seconds) { uncountedS_ = seconds; }
  /** Seconds asleep since the anchor of a resumed figure; 0 for one anchored this boot, and when unanchored. */
  uint32_t uncountedS() const { return (anchored_ && restored_) ? uncountedS_ : 0u; }
  /**
   * A sleep cycle's wake whose carried figure is too old to resume (SleepCycle.h,
   * carriedSoc): whatever SocStore put back from NVS is that same figure or an
   * older one, so the count goes unanchored and waits for a rested reading - as
   * SocStore::applyTo leaves a snapshot that is too stale. The gains stay.
   */
  void dropAnchor() {
    anchored_ = false;
    restored_ = false;
    anchorKind_ = AnchorKind::None;
    anchorEpoch_ = 0u;
    anchorMsValid_ = false;
    uncountedS_ = 0u;
  }
  bool anchored() const       { return anchored_; }
  /** The kind of reading behind the anchor (the restored one's, after a reboot). */
  AnchorKind anchorKind() const { return anchorKind_; }
  /** True when the anchor was resumed from NVS rather than taken this boot. */
  bool anchorRestored() const { return restored_; }
  /** Wall clock at the anchor, 0 = not trustworthy when it was taken. */
  uint32_t anchorEpoch() const { return anchorEpoch_; }
  /** Bumped by every setSoc(): SocStore saves the anchor keys when it moves. */
  uint32_t anchorGeneration() const { return anchorGen_; }

  /**
   * RawState byte 1 bit 1: 1 only for a TrueRested anchor taken THIS boot.
   * Restored anchors and 65-minute results are 0 (C8). 0 when unanchored, so
   * byte 1 can never be non-zero with bit 0 clear.
   */
  uint8_t wireKindBit() const {
    return (anchored_ && !restored_ && anchorKind_ == AnchorKind::Rested12h) ? 1u : 0u;
  }

  /**
   * How old the anchor is, in seconds, or a negative number when unknowable.
   *
   *   - taken this boot and not latched: millis() - anchorMs_ ALONE. It is
   *     exact (the crystal timer, unaffected by the RC wall clock), and the
   *     wall-clock age is not consulted: both of its ends are widened by the
   *     clock residual, so it can only over-report, and within a Good clock by
   *     hours (B2.6 review notes, B3.6 - it used to win when LARGER);
   *   - taken this boot and latched (below): over 155 h, or the epoch age when
   *     that is larger still - it is code 63 either way;
   *   - restored (or no ms stamp): the epoch age alone, only when the clock is
   *     synced since power-on and the anchor has an epoch. A negative epoch age
   *     (the clock stepped backwards) is unknown, not "just now".
   *
   * ⚠️ millis() WRAPS AT 49.7 DAYS, AND AN UNSTAMPED ANCHOR HAS NOTHING ELSE
   * (B2.6 review). So the first call that sees the millis() age past 155 h
   * (kAgeMaxBoundedS, already code 63) LATCHES it: from then on the ms age
   * reads as "over 155 h" until the next anchor, and a wrap can no longer bring
   * it back to a small number. main.cpp calls this every pass, so the latch is
   * set within one pass of 155 h - about 43 days before any wrap. (A caller that
   * first asks after the wrap cannot be protected; none does.)
   *
   * The wall-clock ends are the caller's: main.cpp passes anchorAgeNowEpoch()
   * and stamps with anchorStampEpoch(), each widened by the clock residual,
   * so a drifted clock over-reports the age rather than under-reporting it.
   */
  double anchorAgeS(uint32_t nowMs, uint32_t nowEpoch, bool clockSynced) const {
    if (!anchored_) return -1.0;
    const bool haveEpoch = clockSynced && anchorEpoch_ > 0u && nowEpoch > 0u;
    const double ep = haveEpoch ? (double)((int64_t)nowEpoch - (int64_t)anchorEpoch_) : -1.0;
    if (anchorMsValid_) {
      const uint32_t elapsedMs = (uint32_t)(nowMs - anchorMs_);
      if ((double)elapsedMs > (double)kAgeMaxBoundedS * 1000.0) msAgedOut_ = true;
      if (!msAgedOut_) return (double)elapsedMs / 1000.0;   // exact within the boot
      const double latched = (double)kAgeMaxBoundedS + 1.0;
      return (ep > latched) ? ep : latched;
    }
    return ep;   // negative = unknown (no epoch, no clock, or the clock went back)
  }

  /** RawState byte 1 bits 2-7; 0 when unanchored. */
  uint8_t wireAgeCode(uint32_t nowMs, uint32_t nowEpoch, bool clockSynced) const {
    if (!anchored_) return 0u;
    const double a = anchorAgeS(nowMs, nowEpoch, clockSynced);
    return anchorAgeCode(a >= 0.0, a);
  }
  float soc() const           { return soc_; }
  const Gains& gains() const  { return g_; }
  void setGains(const Gains& g) { g_ = g; }

  /* ---- current the plausibility guard refused (0.34.0, B4.7, SOC-2) ------- *
   * main.cpp hands over what the sampler refused each pass (CurrentGuard.h):
   * the amp-seconds and seconds of current the guard JUDGED implausible - a
   * rail, a negative rail with no collapse, a charge the battery could not
   * take - with the blanked conversions after a start already taken out. None
   * of it is integrated and its time is not filled; this only remembers that
   * the count since the anchor has holes, and how big. Reset by setSoc();
   * persisted with the snapshot (SocStore key "refs") and restored with a
   * restored anchor. */
  void noteRefused(double refusedAs, double refusedS) {
    if (!(refusedS > 0.0) || !isfinite(refusedS)) return;
    refusedSeconds_ += refusedS;
    if (isfinite(refusedAs)) refusedAs_ += refusedAs;
  }
  void restoreRefused(double refusedAs, double refusedS) {
    refusedAs_ = isfinite(refusedAs) ? refusedAs : 0.0;
    refusedSeconds_ = (isfinite(refusedS) && refusedS > 0.0) ? refusedS : 0.0;
  }
  double refusedAs() const      { return refusedAs_; }
  double refusedSeconds() const { return refusedSeconds_; }
  /** RawState byte 2 bit 6 (kRawCurrentRefused): more than kRefusedFlagS (1 s) refused since the anchor. */
  bool currentRefused() const   { return refusedSeconds_ > kRefusedFlagS; }
  static constexpr double kRefusedFlagS = 1.0;   // = iguard::kRefusedFlagS (pinned by a host vector)

  /* ---- the board's own supply current (0.34.0, B4.7, SOC-5) ---------------- *
   * ⚠️ ONLY ONCE MEASURED AND SHOWN TO BYPASS THE SHUNT (amendment C15, D32).
   * main.cpp passes Calib.selfCurrentSet() ? Calib.selfCurrentA() : 0 - the
   * flag needs both a `cal self <mA>` measurement and `--bypass`, the P7 path
   * test's verdict. If the board's ground return runs through the shunt its
   * draw is already in `amps`, and subtracting it again would double count; an
   * unmeasured correction is an unguarded number. 0 = no subtraction. */
  void setSelfCurrent(float amps) { selfA_ = (isfinite(amps) && amps > 0.0f) ? amps : 0.0f; }
  float selfCurrent() const { return selfA_; }

  /**
   * Fold one sample in. dt in seconds.
   *
   * ⚠️ THE COUNT AND THE TRIP SEE THE BATTERY'S CURRENT; THE PARK SEES THE
   * SHUNT'S. With a measured, bypassing self-current the battery delivers
   * amps - selfA_ (the board's own draw never crosses the shunt), so the
   * window and the trip sums take that. The park accumulators keep the raw
   * shunt amps: the park figure is the CAR's draw, which is what a parasitic
   * fault shows up in.
   */
  void sample(float amps, float tempC, float dt) {
    const float batt = amps - selfA_;
    w_.add(batt, tempC, dt);
    tripChg_ += (batt > 0.0f) ? (double)batt * dt : 0.0;
    tripDsg_ += (batt < 0.0f) ? (double)batt * dt : 0.0;
    if (tripOpen_) tripSeconds_ += dt;

    /* ---- the park accumulator ---------------------------------------- *
     * ⚠️ INTEGRATED HERE, IN DOUBLE, AT LOOP RATE - NEVER DERIVED FROM THE
     * LOGGED SAMPLES. The stored series quantises current at 0.1 A, so a
     * 200 mA parasitic fault is two counts and a healthy 30 mA draw is zero;
     * every resting sample on 2026-09-27 read exactly 0.00 A. Reconstructing
     * a multi-day drain from that series would be summing rounding error. The
     * amps fed in here are the full-rate mean over the pass (intervalAmps,
     * since 0.31.0) and this is the only place it is still at full precision.
     *
     * ⚠️ TWO ACCUMULATORS, NOT ONE, AND THE SECOND IS THE ONE THAT ANSWERS
     * THE QUESTION. parkAs_ is everything that flowed since the engine
     * stopped, which is what state of charge needs. parkRestAs_ counts only
     * the passes where the car was genuinely quiescent - so somebody sitting
     * with the radio on does not read as a parasitic fault, and a real fault
     * is not hidden inside a large legitimate draw. A single number cannot
     * tell those apart, and telling them apart is the whole feature.
     *
     * ⚠️ BOTH SIGNS, A SIGNED NET INTEGRAL (cross:X-09, L-002, 2026-10-01).
     * This used to add only passes with amps < 0. The current channel sits
     * in about +/-81 mA of noise at rest, so with NOTHING drawn half the
     * passes were summed and half dropped, and the "mean quiescent draw" was
     * ~40 mA of rectified noise before any real load - the board said ~97 mA
     * for a car whose signed mean is ~45. A rectified statistic is an upper
     * bound, not a measurement. Net, the noise cancels and a trickle charger
     * shows up as the negative draw it is. RawState byte 2 bit 1
     * (kRawParkRestIsNet) tells the app which semantics it is looking at.
     */
    if (parkOpen_) {
      parkSeconds_ += dt;
      parkAs_ += (double)amps * dt;
      if (quiescent_) {
        parkRestSeconds_ += dt;
        parkRestAs_ += (double)amps * dt;
      }
    }
  }

  /**
   * Known rest (AutoZero.h, 0.49.0): take back what the count integrated while
   * the car sat at its standing draw, and count that draw instead.
   *
   * `countedChgAs` (>= 0) and `countedDsgAs` (<= 0) are the amp-seconds sample()
   * was given over that time AS A BASELINE (AutoZero.h takes the median, so a
   * real load on top of it stays counted), `restAs` what really flowed (<= 0:
   * the standing draw, and a bypassing self-current). The same gains as
   * closeWindow(), at `tempC`. The park and trip sums are NOT touched: they
   * report what the shunt read, and the app shows them as such.
   *
   * ⚠️ `clampLostPts`: WHAT closeWindow() COMPUTED OVER THAT TIME AND THE 0-100 %
   * CLAMP THREW AWAY (clampLostPts() then, less its value at the start). The
   * count never held it, so it must not be taken back: a never-zeroed board
   * reading +0.2 A at rest with the battery anchored at 100 % stays pinned at
   * 100 for six hours, and without this term the first known rest took 1.2 Ah
   * "back" and showed 97.6 % with nothing having left the battery.
   * Returns the points of SOC applied; 0 while unanchored or with no capacity,
   * when closeWindow() counted nothing either.
   */
  float replaceRestCharge(double countedChgAs, double countedDsgAs, double restAs, float tempC,
                          double clampLostPts = 0.0) {
    if (!anchored_ || !(capacityAh_ > 0.0f)) return 0.0f;
    if (!isfinite(countedChgAs) || !isfinite(countedDsgAs) || !isfinite(restAs) || !isfinite(clampLostPts)) return 0.0f;
    const float t = isfinite(tempC) ? tempC : 25.0f;
    const float full = fullChargeAsFromAh(capacityAh_, t);
    if (!(full > 0.0f)) return 0.0f;
    const int b = tempBand(t);
    const double rest = restAs > 0.0 ? restAs * g_.chg[b] : restAs * g_.dsg[b];
    const float d = (float)((rest - countedChgAs * g_.chg[b] - countedDsgAs * g_.dsg[b]) / full * 100.0 + clampLostPts);
    const float before = soc_;
    soc_ = clamp(soc_ + d);
    return soc_ - before;
  }
  /**
   * Points of SOC closeWindow() has computed and the clamp at 0 or 100 % has
   * thrown away, summed since boot: positive at the top, negative at the bottom.
   * ZeroStore takes the difference over a known rest for replaceRestCharge().
   */
  double clampLostPts() const { return clampLost_; }

  /**
   * A sleep cycle's wake (SleepCycle.h, carryPark): the park the board went to
   * sleep in is still this park, so its sums go on from where they stood. The
   * time asleep adds nothing to them: nothing was measured in it.
   */
  void restorePark(double as, double restAs, double seconds, double restSeconds) {
    if (!isfinite(as) || !isfinite(restAs) || !isfinite(seconds) || !isfinite(restSeconds) || seconds < 0.0 ||
        restSeconds < 0.0)
      return;
    parkAs_ = as; parkRestAs_ = restAs;
    parkSeconds_ = seconds; parkRestSeconds_ = restSeconds;
    parkOpen_ = true;
  }

  /* ---- park window -------------------------------------------------- *
   * Opened when the engine stops and closed when it starts, so "since the car
   * was turned off" is literal. Idempotent for the same reason startTrip is:
   * car::Classifier has no hysteresis, so a parked car crosses between
   * Resting and ParkedActive whenever a module wakes, and a reset on each
   * crossing would restart a multi-day measurement every few minutes.
   */
  void startPark() {
    if (parkOpen_) return;
    parkAs_ = 0.0; parkRestAs_ = 0.0;
    parkSeconds_ = 0.0; parkRestSeconds_ = 0.0;
    parkOpen_ = true;
  }
  void endPark() { parkOpen_ = false; }

  /** Is the car quiescent right now - no accessory load, engine off? */
  void setQuiescent(bool q) { quiescent_ = q; }

  bool   parkOpen() const         { return parkOpen_; }
  double parkAs() const           { return parkAs_; }          // signed net; negative = out
  double parkSeconds() const      { return parkSeconds_; }
  double parkRestAs() const       { return parkRestAs_; }      // signed net; negative = out
  double parkRestSeconds() const  { return parkRestSeconds_; }

  /**
   * Mean quiescent draw in amps - SIGNED, positive = net draw, negative = net
   * charge (a maintainer) - or NaN before there is enough to say. This is the
   * number a parasitic fault shows up in.
   *
   * ⚠️ NaN UNTIL kMinParkRestSeconds, DELIBERATELY. Over the first seconds of
   * a park the modules have not gone to sleep - a car draws amps for several
   * minutes after the key comes out while CAN buses time out - so an early
   * mean is large, correct, and nothing to do with a fault. Reporting it as a
   * quiescent draw would raise an alarm on every healthy car, every time.
   */
  float parkRestMeanAmps() const {
    if (parkRestSeconds_ < kMinParkRestSeconds) return NAN;
    return (float)(-parkRestAs_ / parkRestSeconds_);
  }

  /** Modules keep talking after key-off; below this a mean means nothing. */
  static constexpr float kMinParkRestSeconds = 1800.0f;   // 30 minutes

  /**
   * Close the 60 s window and advance SOC. Returns the delta applied.
   *
   * CDR: dSOC60 = (A_chg * G_c) + (A_dsg * G_d), with A_dsg negative so the
   * discharge term subtracts on its own.
   */
  float closeWindow() {
    if (w_.n == 0 || !anchored_ || !(capacityAh_ > 0.0f)) { w_.reset(); return 0.0f; }
    const float t = w_.tempAvg();
    const float full = fullChargeAsFromAh(capacityAh_, isfinite(t) ? t : 25.0f);
    if (!(full > 0.0f)) { w_.reset(); return 0.0f; }
    const int b = tempBand(isfinite(t) ? t : 25.0f);
    const float d = (float)((w_.asChg * g_.chg[b] + w_.asDsg * g_.dsg[b]) / full) * 100.0f;
    // What the clamp throws away, for replaceRestCharge(). In double: a float sum next
    // to 100 resolves 8 millionths of a point, and this adds up over hundreds of windows.
    const double want = (double)soc_ + (double)d;
    soc_ = clamp(soc_ + d);
    clampLost_ += want - (double)soc_;
    w_.reset();
    return d;
  }

  /**
   * The CDR's error-learning step, run when the car goes off and a true OCV
   * has been established.
   *
   * ⚠️ ONLY THE SIDE THAT DOMINATED THE TRIP IS ADJUSTED. The CDR splits on
   * P_chg = T_chg/(T_chg+T_dsg): below 0.2 the trip was essentially all
   * discharge and only G_d is solvable; above 0.8 only G_c is. In between both
   * are entangled and neither can be attributed - attempting it there would
   * push error from one gain into the other and oscillate.
   *
   * Applied as 0.9*old + 0.1*new, per the CDR.
   *
   * ⚠️ NOT CALLED ON THE BOARD SINCE 0.34.0: kLearnEnabled is false (decision
   * D8, plan SOC-4). Kept compiled and host-tested so it can be re-enabled on
   * evidence, not re-written. Why it is off:
   *
   *   - One trip's implied gain is (dSoC_true / dSoC_counted) x gain, and
   *     dSoC_true is the difference of TWO OCV readings, each about 2.8 SoC
   *     points of uncertainty (the study's empirical scatter of the 12-hour
   *     truth, sigma about 2.8 points (CI 0-5.7),
   *     OCV_PREDICTOR_AND_COULOMB_2026-10-20; plan B2.3 "truth noise sigma 2.8
   *     points"). So
   *       SE(gain) ~= sqrt(2) x 2.8 / dSoC_chg
   *     which is 0.79 at the kMinTripPctSoc = 5 % floor (sqrt(2) x 2.8 / 5),
   *     falling as 1/dSoC for longer trips (0.40 at 10 %, 0.20 at 20 %).
   *   - Through the EMA (alpha 0.1) a floor trip moves a gain by 0.1 x 0.79,
   *     and if every trip sat at the floor the stationary spread of the EMA
   *     would be 0.79 x sqrt(0.1 / (2 - 0.1)) ~= 0.18 - more than the seed's
   *     own +/-0.10. Even 10 % trips give 0.40 x 0.23 ~= 0.09, the seed's
   *     whole band.
   *   - The one value it ever learned (733a chg[3] 0.880 -> 0.848) came from
   *     65-minute anchors that read high, i.e. an artefact; the study's
   *     learned-efficiency counter scored 0.0 [-2.6, +2.7] points against the
   *     published count (OCV_PREDICTOR_AND_COULOMB_2026-10-20).
   *
   * SocStore's gains-blob version 2 put the seeds back on every board and kept
   * the learned values in NVS key gains_v1.
   */
  static constexpr bool kLearnEnabled = false;

  /**
   * Close the trip window without learning: what main.cpp does where it used
   * to call learn(), while kLearnEnabled is false. Same bookkeeping as learn()'s
   * own resetTrip(), so the trip totals on the wire keep their meaning ("since
   * the crank, until the rest after it").
   */
  void closeTrip() { resetTrip(); }

  void learn(float socTrue, float tempAvg) {
    if (!anchored_ || !(capacityAh_ > 0.0f) || !isfinite(socTrue)) { resetTrip(); return; }
    const double total = tripChg_ - tripDsg_;          // tripDsg_ is negative
    if (!(total > 1.0)) { resetTrip(); return; }
    // ⚠️ A TRIP TOO SMALL TO MEASURE CLOSES WITHOUT TEACHING. See
    // tripIsInformative: the comparison is against an OCV estimate carrying
    // about 2 % SOC of its own error, so a short drive moves the gains by
    // noise. Closing rather than skipping matters - leaving the window open
    // would merge this drive into the next one and mis-attribute both.
    if (!tripIsInformative()) { resetTrip(); return; }
    const float pChg = (float)(tripChg_ / total);
    const float full = fullChargeAsFromAh(capacityAh_, tempAvg);
    const float dTrue = socTrue - socAtTripStart_;
    const int b = tempBand(tempAvg);

    if (pChg < 0.2f && tripDsg_ < -1.0) {
      const float implied = (dTrue * full / 100.0f - (float)tripChg_ * g_.chg[b]) / (float)tripDsg_;
      if (isfinite(implied) && implied > 0.2f && implied < 2.0f)
        g_.dsg[b] = 0.9f * g_.dsg[b] + 0.1f * implied;
    } else if (pChg > 0.8f && tripChg_ > 1.0) {
      const float implied = (dTrue * full / 100.0f - (float)tripDsg_ * g_.dsg[b]) / (float)tripChg_;
      if (isfinite(implied) && implied > 0.2f && implied < 2.0f)
        g_.chg[b] = 0.9f * g_.chg[b] + 0.1f * implied;
    }
    resetTrip();
  }

  /**
   * Open the coulomb window for a drive.
   *
   * ⚠️ IDEMPOTENT, AND THAT IS THE WHOLE FIX. main.cpp calls this on every
   * transition INTO Cranking or Charging, and car::Classifier is a pure
   * function of the instantaneous voltage with no hysteresis and no dwell -
   * `volts >= 13.2` is Charging and anything less is not. Ordinary alternator
   * behaviour crosses 13.2 V repeatedly (a heavy load switching in, idle, and
   * every engine shutdown on the way down), so each crossing re-entered
   * Charging and the old unconditional reset wiped the accumulators MID-DRIVE.
   *
   * Measured on Millennium Falcon, 2026-09-27, from the phone's own read
   * timestamps: tripChgAs went 320.6 -> 1111.0 and then BACK to 1051.4, which
   * a monotonic integral cannot do. About 1111 As - a third of that drive's
   * charge - was discarded silently. The trip is meant to be "from the crank
   * until the car is turned off"; it was "since the last time the voltage
   * happened to cross 13.2 V upwards".
   *
   * Closing the window stays where it was: learn() on a settled rest.
   */
  void startTrip() {
    if (tripOpen_) return;
    resetTrip();
    socAtTripStart_ = soc_;
    tripOpen_ = true;
  }

  bool   tripOpen() const        { return tripOpen_; }
  double tripChargeAs() const    { return tripChg_; }
  double tripDischargeAs() const { return tripDsg_; }
  /** Wall seconds the window has been open, so a bench blip is not a drive. */
  double tripSeconds() const     { return tripSeconds_; }
  /** Amp-seconds moved either way - the size of the evidence, not the net. */
  double tripThroughputAs() const { return tripChg_ - tripDsg_; }

  /**
   * Is this trip big enough for its outcome to teach us anything?
   *
   * ⚠️ learn() USED TO ACCEPT ANY TRIP THAT MOVED MORE THAN 1 AMP-SECOND, and
   * that is well inside the noise of the thing it is compared against. The
   * measurement on the other side is SOC_true from the OCV extrapolation,
   * whose own stated error is 0.3 % of about 12.3 V, i.e. ~37 mV. Near 50 %
   * charge the flooded OCV curve runs about 18 mV per 1 % SOC, so 37 mV is
   * roughly 2 % SOC of pure uncertainty. Feeding the EMA a trip that moved
   * less than that is not learning, it is stirring noise into the gains at
   * 0.1 per trip - and the gains are what every future SOC reading is scaled
   * by, so it degrades quietly and permanently.
   *
   * The floor is therefore expressed against the SAME constant the CDR uses
   * for SOC itself - K25 amp-seconds per 1 % - rather than as a bare number,
   * so it scales with the battery instead of being right for one size. And
   * against the SAME capacity the counter divides by: this used to take
   * k25AmpSeconds(cca) while closeWindow used the Ah, so on a 625 CCA / 50 Ah
   * battery the floor was 2250 As per percent against a counter at 1800.
   *
   * ⚠️ AND A TIME FLOOR, because charge alone can be delivered in seconds. A
   * 300 A crank for 4 s is 1200 As and is not a drive; without this a
   * crank-and-switch-off would qualify on throughput.
   *
   * Reference: today's real drive moved ~4876 As on a 640 CCA battery, which
   * is about 2.1 % SOC - so it correctly does NOT qualify, and the gains stay
   * where they are until a longer drive is recorded.
   */
  bool tripIsInformative() const {
    if (!(capacityAh_ > 0.0f)) return false;
    const double perPct = (double)k25FromAh(capacityAh_);
    return tripThroughputAs() >= kMinTripPctSoc * perPct
        && tripSeconds_ >= kMinTripSeconds;
  }

  /** Amp-seconds for a 1 % SOC change at 25 C. 60 Ah -> 2160 As, 50 Ah -> 1800. */
  static float k25FromAh(float ah) { return 36.0f * ah; }
  /** The CDR's K25 from a CCA alone - the CCA/10 fallback. 600 CCA -> 2160 As. */
  static float k25AmpSeconds(float cca) { return cca * 3.6f; }

  /** Below this the outcome is inside the OCV method's own error. */
  static constexpr float kMinTripPctSoc  = 5.0f;
  /** And a drive has to have lasted, not just moved charge. */
  static constexpr float kMinTripSeconds = 600.0f;

 private:
  static float clamp(float p) { return p < 0.0f ? 0.0f : (p > 100.0f ? 100.0f : p); }
  void resetTrip() { tripChg_ = 0.0; tripDsg_ = 0.0; tripSeconds_ = 0.0; tripOpen_ = false; }

  Window w_;
  Gains  g_;
  float  capacityAh_ = 0.0f;   // 0 = not commissioned: the tracker stays inert
  float  soc_ = 50.0f;
  bool   anchored_ = false;
  // The anchor's provenance (B2.6). See setSoc / restoreSoc / anchorAgeS.
  AnchorKind anchorKind_ = AnchorKind::None;
  uint32_t anchorMs_ = 0;
  bool     anchorMsValid_ = false;
  // Set once the millis() age passes 155 h; cleared by the next anchor. Mutable
  // because the age is read through const paths; only the main loop reads it.
  mutable bool msAgedOut_ = false;
  uint32_t anchorEpoch_ = 0;
  bool     restored_ = false;
  uint32_t uncountedS_ = 0;   // restoreUncounted()
  uint32_t anchorGen_ = 0;
  double tripChg_ = 0.0, tripDsg_ = 0.0;
  // ⚠️ DOUBLE, NOT FLOAT, AND A PARK IS WHY. These are summed at loop rate
  // (dt >= 0.05 s, so up to 20 a second) across a park that can last weeks. In
  // float32 the accumulated representation error is systematic rather than
  // random: measured over 8 simulated days at 20 Hz, a float reached 782968 s
  // against a true 691200 - a 13 % OVER-count. parkRestMeanAmps divides by
  // this, so the reported quiescent draw came out ~13 % LOW on exactly the
  // long park the feature exists for. The numerators were already double; it
  // was only ever the denominator that was wrong.
  double tripSeconds_ = 0.0;
  bool   tripOpen_ = false;
  double parkAs_ = 0.0, parkRestAs_ = 0.0;
  double parkSeconds_ = 0.0, parkRestSeconds_ = 0.0;
  double clampLost_ = 0.0;   // clampLostPts()
  bool   parkOpen_ = false, quiescent_ = false;
  float  socAtTripStart_ = 50.0f;
  // 0.34.0 (B4.7): the guard's refusals since the anchor, and the subtracted self-current.
  double refusedAs_ = 0.0, refusedSeconds_ = 0.0;
  float  selfA_ = 0.0f;
};

}  // namespace soc
