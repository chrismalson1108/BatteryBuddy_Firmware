// The clock's decisions, pure, so test/clock_vectors.cpp can make every one of
// them on the host:
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/clock_vectors.cpp -o /tmp/ck && /tmp/ck
// Clock.cpp owns the RTC, the NVS and the lock; this file owns the arithmetic.
//
// ⚠️ EVERY SetTime SET THE BOARD CLOCK BACK BY ITS UPTIME (W2-020). Ble.cpp
// computed `epoch - millis()/1000` - the epoch AT BOOT - and handed that to a
// Store method whose name, setEpochAtBoot, said it wanted exactly that; the
// Store method then handed it to clk::syncFromPhone, which wants NOW. So a
// phone reconnecting after the board had been up sixteen hours set the clock
// sixteen hours into the past, and every crank, log row and OCV epoch after it
// was stamped into history that had already happened: some refused by the
// phone's time filter, some inserted as a 13.4 V charging drive in the middle
// of a parked night. The arithmetic was one subtraction. The signature was the
// bug: Store::syncClock(uint32_t nowEpoch) now says what the argument is, and
// nothing in this header or Clock.cpp subtracts an uptime from anything.
//
// The two guards here are what stop the NEXT wrong time from doing damage:
// a plausibility window on what the phone sends, and a step/drift test so a
// stale floor, a phone with a wrong clock, or the bug above being re-created,
// is treated as a STEP to be adopted and never folded into the oscillator's
// correction - which is applied to every future second.

#pragma once
#include <stdint.h>
#include <math.h>

namespace clockmath {

// A phone epoch outside [2020-01-01, 2100-01-01) is not a clock, whatever it
// is. 2020 is the existing floor (0 is the contract's "never synced" and a
// 1970 date would render); 2100 catches a sign error, a millisecond value, or
// 0xFFFFFFFF from an uninitialised buffer.
constexpr uint32_t kEpochMin = 1577836800u;
constexpr uint32_t kEpochMax = 4102444800u;

// Drift correction clamp, +/-5 %. Far beyond the RC oscillator's real spread,
// so a genuinely bad oscillator is still learned; see Clock.h.
constexpr float kMaxCorrectionPpm = 50000.0f;

// Under five minutes between syncs is all quantisation: 1 s of error over
// 300 s is already 3333 ppm, so nothing shorter can measure the oscillator.
constexpr int32_t kMinDriftElapsedS = 300;

// ⚠️ THE STEP/DRIFT BOUNDARY: 10 % of the elapsed time, floored at 60 s. A real
// oscillator error is under 5 % (the clamp); an error of more than 10 % over
// the interval is not drift, it is a step - a stale floor the clock booted
// from, a phone whose own clock is wrong, the uptime bug. Folding a step into
// correction_ppm would make the clamp the only limit on how fast every future
// second runs. Twice the clamp cannot suppress real drift; the 60 s floor
// keeps a 5-minute interval from refusing a few seconds of RC wander.
constexpr float kStepFraction = 0.10f;
constexpr int32_t kStepFloorS = 60;

// Correction is applied over the time since the last sync. Past this much
// elapsed the base is not credible - the only way to get here is a torn read
// of the 64-bit sync base or a sync that straddled something - and the
// uncorrected RTC is returned instead (W2-017, reader-side consistency check).
constexpr int64_t kMaxCorrectionElapsedUs = 30LL * 86400LL * 1000000LL;

inline bool acceptPhoneEpoch(uint32_t e) { return e >= kEpochMin && e < kEpochMax; }

/** Whether the persisted floor may move to `candidate`: forward only, never 0. */
inline bool floorShouldAdvance(uint32_t lastSaved, uint32_t candidate) {
  return candidate != 0 && candidate > lastSaved;
}

struct SyncDecision {
  bool  accept;         // adopt phoneEpoch as now
  bool  learnDrift;     // the error was small enough to be oscillator drift
  // The error was TOO LARGE to be drift: a stale floor, the old uptime bug, a
  // phone with a wrong clock. Only set when drift could otherwise have been
  // learned (a prior sync, a clock, enough elapsed) - a re-sync within
  // kMinDriftElapsedS or the first sync of a boot is neither drift nor a step,
  // and the console line that reports a step is gated on this, not on
  // !learnDrift, so it never says "step of 0 s".
  bool  step;
  float driftPpm;       // measured drift when learnDrift, else NAN
  float correctionPpm;  // the correction to carry forward (unchanged unless learnDrift)
};

/**
 * What to do with a phone's epoch, given ours and the last sync.
 *
 * `ours` is our estimate of now (0 when never set); `lastSyncEpoch` the phone's
 * value at the previous sync (0 when none this boot); `correctionPpm` the
 * correction in force. Drift is learned only when there WAS a previous sync,
 * we had a clock, more than kMinDriftElapsedS passed, and the error is inside
 * the step boundary. Everything else is accepted as a step with the correction
 * left alone.
 */
inline SyncDecision decideSync(uint32_t phoneEpoch, uint32_t ours, uint32_t lastSyncEpoch,
                               float correctionPpm) {
  SyncDecision d;
  d.accept = acceptPhoneEpoch(phoneEpoch);
  d.learnDrift = false;
  d.step = false;
  d.driftPpm = NAN;
  d.correctionPpm = correctionPpm;
  if (!d.accept || !lastSyncEpoch || !ours) return d;

  const int32_t elapsed = (int32_t)(phoneEpoch - lastSyncEpoch);
  if (elapsed <= kMinDriftElapsedS) return d;
  const int32_t err = (int32_t)(ours - phoneEpoch);
  const int32_t absErr = err < 0 ? -err : err;
  const float bound = (float)elapsed * kStepFraction;
  const float stepBound = bound > (float)kStepFloorS ? bound : (float)kStepFloorS;
  if ((float)absErr > stepBound) { d.step = true; return d; }   // a step, not drift

  d.learnDrift = true;
  d.driftPpm = (float)err / (float)elapsed * 1e6f;
  // Accumulate rather than replace: each sync refines the same oscillator.
  float next = correctionPpm - d.driftPpm;
  if (next >  kMaxCorrectionPpm) next =  kMaxCorrectionPpm;
  if (next < -kMaxCorrectionPpm) next = -kMaxCorrectionPpm;
  d.correctionPpm = next;
  return d;
}

/**
 * The epoch to report for an RTC reading of `nowUs`, with the drift
 * correction applied over the time since `lastSyncUs`.
 *
 * Below the 2020 epoch the RTC has never been set at all: 0 is the contract's
 * "no time sync" sentinel. No correction when there has been no sync this
 * boot, when the correction is zero, or when the elapsed time is negative or
 * beyond kMaxCorrectionElapsedUs - a torn base must return the plain RTC,
 * not E + 2.5 years.
 */
inline uint32_t correctedEpoch(int64_t nowUs, int64_t lastSyncUs, float correctionPpm) {
  if (nowUs < (int64_t)kEpochMin * 1000000LL) return 0;
  if (lastSyncUs == 0 || correctionPpm == 0.0f) return (uint32_t)(nowUs / 1000000LL);
  const int64_t elapsed = nowUs - lastSyncUs;
  if (elapsed < 0 || elapsed > kMaxCorrectionElapsedUs) return (uint32_t)(nowUs / 1000000LL);
  return (uint32_t)((nowUs + (int64_t)((double)elapsed * (double)correctionPpm / 1e6)) / 1000000LL);
}

}  // namespace clockmath
