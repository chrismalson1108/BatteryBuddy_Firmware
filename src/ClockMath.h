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
#include <stddef.h>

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

/* ---- the last sync, carried through a deep sleep (0.50.0, review) -------------- *
 * The sync lived in RAM, and every deep-sleep wake (0.48.0) is a boot. So a
 * board that had slept read "never synced" until a phone connected, although
 * its RTC had counted the whole time. The start after a long park - the best
 * rested start there is - was then stored without REST_8H, the drive after it
 * left the engine reference unknown, and anchors and OCV readings went
 * unstamped (crank::rest8h, main.cpp clockTrusted()).
 *
 * The sync is kept in RTC memory and taken back on a boot that IS the wake from
 * a deep sleep, and on no other: that is the one reset through which this clock
 * demonstrably kept counting with nothing unpowered. Its AGE is real, so
 * confidence() says Stale after a day, and every allowance sized on the time
 * since the sync (soc::clockAllowanceS, 10 %) grows with it - which covers the
 * RTC's RC oscillator, the only thing counting while the board sleeps.
 *
 * ⚠️ A CARRIED SYNC IS NOT A BASE TO LEARN DRIFT FROM. The time since it ran
 * mostly on that RC oscillator, hundreds of times worse than the crystal the
 * awake clock runs on. Folding its error into correction_ppm would bend every
 * awake second afterwards. Clock.cpp gives decideSync() no previous sync for
 * the first sync after a wake (driftBaseEpoch), as on any boot.
 * ------------------------------------------------------------------------- */
struct SyncCarry {
  uint32_t magic;
  uint32_t epoch;        // the phone's value at the sync
  int64_t  us;           // our RTC at that moment
  uint32_t staleFloor;   // the persisted floor this sync set the clock back BELOW; 0: it did not (staleFloorAtSync)
  uint32_t interrupted;  // 1: a reset that was not a deep sleep came after the sync: its STATUS is over
  uint32_t crc;          // over everything before it
};
constexpr uint32_t kSyncCarryMagic = 0x434C4B31u;   // "CLK1"
constexpr size_t   kSyncCarryCrcBytes = offsetof(SyncCarry, crc);
// A sync sets the RTC to the phone's second and reads it straight back, so the
// two agree to well under this.
constexpr int64_t  kSyncCarrySlackUs = 2000000LL;

/**
 * Has this clock counted without a break since the sync in the record? The record
 * is intact (magic and CRC: RTC memory kept power), plausible in itself, and not
 * from the future (after the reset pin the RTC starts again at 0, far behind it).
 * True through a deep sleep AND through a crash or a watchdog reset.
 */
inline bool ranSinceSync(bool intact, uint32_t carriedEpoch, int64_t carriedUs, int64_t nowUs) {
  if (!intact || !acceptPhoneEpoch(carriedEpoch)) return false;
  const int64_t want = (int64_t)carriedEpoch * 1000000LL;
  const int64_t off = carriedUs > want ? carriedUs - want : want - carriedUs;
  return off <= kSyncCarrySlackUs && nowUs >= carriedUs;
}

/**
 * May the sync's STATUS be taken back at this boot (confidence, TIME_SYNCED, the
 * correction's base)? Only on the wake from a deep sleep, with a clock that has
 * run since it.
 */
inline bool syncCarryUsable(bool deepSleepWake, bool intact, uint32_t carriedEpoch, int64_t carriedUs,
                            int64_t nowUs) {
  return deepSleepWake && ranSinceSync(intact, carriedEpoch, carriedUs, nowUs);
}

/* ---- a floor the last sync has overtaken (0.50.0, third review) ----------------- *
 * The persisted floor never moves backwards (W1-034), and that is right. But a
 * board that has slept for days kept time on the RTC's RC oscillator, and if
 * that ran fast, the clock - and the floor saved from it every ten minutes - is
 * ahead of the truth, by minutes for each percent over each day. The phone's
 * sync then sets the clock BACK below the floor. At the next boot the floor was
 * "ahead of the clock", the clock was stepped up to it, and the sync dropped:
 * every wake after a visit undid the phone's correction, stamped its rows in the
 * future and called the clock never set.
 *
 * A floor that the last sync set the clock back below is OLDER than that sync,
 * and wrong by its own clock's error. So the sync records which floor that was,
 * and while that same floor is still the one in NVS - nothing can advance it
 * until real time passes it - a clock that has run since the sync is not stepped
 * to it. Once real time has passed it the floor moves again and is a floor
 * again. This holds after a crash too, not only after a sleep: the record says
 * the clock ran on, whatever became of the sync's status.
 * ------------------------------------------------------------------------- */
/** At a sync: the floor it set the clock back below, to be recorded; 0 when it did not. */
inline uint32_t staleFloorAtSync(uint32_t phoneEpoch, uint32_t floorSaved) {
  return floorSaved > phoneEpoch ? floorSaved : 0u;
}
/** At boot: is the floor in NVS still the one the last sync overtook, on a clock that has run since? */
inline bool floorIsStale(bool ranSince, uint32_t recordedStaleFloor, uint32_t floorEpoch) {
  return ranSince && recordedStaleFloor != 0u && recordedStaleFloor == floorEpoch;
}

/**
 * Is the persisted floor ahead of the clock, so that begin() must step the clock up
 * to it? `nowEpoch` is epochNow(): 0 while the clock has never been set.
 *
 * ⚠️ THE FLOOR IS SAVED FROM THE CORRECTED CLOCK, SO IT MUST BE COMPARED WITH THE
 * CORRECTED CLOCK. Clock.cpp therefore takes a carried sync back BEFORE this test:
 * with the correction running again the clock reads at least what the floor was
 * saved from, and nothing is stepped. Comparing with the raw RTC instead stepped a
 * sleeping board's clock up by the whole correction so far - and the base, still in
 * RTC memory, then applied that correction a second time at the next wake, and a
 * third at the one after the next floor save (found in the review of this very fix).
 * If the floor IS ahead of even the corrected clock - and is not one the last sync
 * overtook (floorIsStale, above) - the carried sync no longer describes this
 * clock, and Clock.cpp drops it for good before stepping.
 */
inline bool floorAhead(uint32_t nowEpoch, uint32_t floorEpoch) { return floorEpoch != 0u && nowEpoch < floorEpoch; }

/**
 * Is the drift correction switched off for a sync this old? correctedEpoch() stops
 * correcting past kMaxCorrectionElapsedUs (30 days: its guard against a torn base).
 *
 * A board parked over 30 days since its last sync therefore reads the plain RTC
 * again, which with a positive correction is BEHIND the floor that was saved from
 * the corrected clock. begin() steps the clock up to that floor, as on any boot.
 * But the sync is still the sync: with the correction off there is nothing left to
 * apply twice, so it is kept (fourth review, 0.50.0 - dropping it there cost the
 * first start after a month's park its REST_8H). Only a floor ahead of a clock
 * that IS being corrected means the sync no longer describes the clock.
 */
inline bool correctionOff(int64_t nowUs, int64_t lastSyncUs) {
  return lastSyncUs == 0 || nowUs - lastSyncUs > kMaxCorrectionElapsedUs || nowUs < lastSyncUs;
}

/** The previous sync decideSync() may measure drift against: none when that sync was carried through a sleep. */
inline uint32_t driftBaseEpoch(uint32_t lastSyncEpoch, bool carriedThroughSleep) {
  return carriedThroughSleep ? 0u : lastSyncEpoch;
}

/** How far the persisted floor is behind the clock, seconds. UINT32_MAX: no clock, or no floor yet. */
inline uint32_t floorBehindS(uint32_t nowEpoch, uint32_t floorEpoch) {
  if (nowEpoch == 0u || floorEpoch == 0u) return UINT32_MAX;
  return nowEpoch > floorEpoch ? nowEpoch - floorEpoch : 0u;
}

}  // namespace clockmath
