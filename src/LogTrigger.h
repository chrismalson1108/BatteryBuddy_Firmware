// LogTrigger - a slow-log row at every parked load transition (0.34.0, B5.2, OCV-11).
//
// Pure (no Arduino), so test/logtrigger_vectors.cpp can drive it on a host;
// scripts/run_host_tests.sh also compiles it as gnu++11.
//
// ⚠️ A SHORT WAKE CAN FALL ENTIRELY BETWEEN TWO LOG ROWS. After the 70-minute
// rest capture the log runs at its base cadence (60 s). A car wake-up shorter
// than that is caught only if a row happens to land inside it: the miss
// probability is about max(0, 1 - d/c) for a wake of d seconds at a cadence of
// c. On 733a the wakes the 10 s capture resolved last a median 55 s (20-528 s;
// rests.json, 31 wakes), so at 60 s about one in five of them would leave no
// row at all - and a wake nobody saw is exactly what lets a late-window OCV
// reading through the app's recovery guard (plan OCV-2: three accepted cases
// at +27, +37 and -37 mV). The board itself always knows: its classifier
// leaves Resting the moment the load appears and returns when it goes. So it
// asks Store for a row at both edges, and the log - and every algorithm the
// app re-runs over it (the EMA, rest splitting, the projection's pause guard)
// - sees the wake whatever its length.
//
// The trigger: the engine is off, and the state moved between Resting and
// {ParkedActive, KeyOn}, either way. Rate-limited to one request per
// kRestLogIntervalS (10 s), so a flapping load costs at most 360 rows an hour;
// a normal night adds about 8 rows to 1,440 (+0.6 %). The row is a normal row
// (format unchanged), written through Store's flash hold and its RAM queue.
//
// ⚠️ AN EDGE INSIDE THE RATE LIMIT IS DEFERRED, NOT DROPPED (B5.2 review). A
// wake shorter than 10 s, or one whose current flaps around the classifier's
// 0.5 A, would otherwise leave its END unlogged until the next periodic row
// (up to 60 s later). EdgeLogger latches the suppressed edge and asks once the
// 10 s have passed - if the state is still across it from what the last
// requested row logged. So such an edge is logged within 10 s of the previous
// request rather than within ~1 s; a flap that has come back costs no row; the
// rate stays one request per 10 s.

#pragma once
#include <stdint.h>
#include "CarState.h"
#include "ClockMath.h"   // kMaxCorrectionPpm, for kMinGapToLastRowMs

namespace logtrigger {

// The rest-capture cadence (Store.cpp) and the trigger's rate limit are one number.
constexpr uint16_t kRestLogIntervalS = 10;
constexpr uint32_t kMinRequestSpacingMs = (uint32_t)kRestLogIntervalS * 1000u;
// "No request yet this boot" for msSinceLast.
constexpr uint32_t kNever = 0xFFFFFFFFu;

// ⚠️ ONE ROW PER EPOCH SECOND. The cloud keys samples on (device_id, epoch_s)
// with INSERT OR IGNORE (Store.h), so a requested row stamped in the same
// second as the row before it would be silently discarded upstream. Store
// therefore waits until at least this long after its last row; the edge is
// still logged within ~1.1 s.
//
// ⚠️ NOT 1000 MS: THE GAP IS MEASURED IN millis(), THE STAMP IS NOT. epoch_s
// comes from the drift-corrected clock (clk::epochNow), which may run up to
// clockmath::kMaxCorrectionPpm (5 %) slower than millis(). 1000 ms of millis
// can then be 950 ms of epoch, and a row at x.02 s followed by one at x.97 s
// shares the second - and the cloud drops it. Two rows land in different
// epoch seconds whenever >= 1 s of corrected epoch separates them, i.e.
// gap * (1 - 5 %) >= 1000 ms, gap >= 1053 ms (kMinGapForClampMs). 1100 ms
// covers that with margin (B5.2 review round 2). A phone SetTime between the
// two rows can still step the clock; no gap guards against a step.
constexpr uint32_t kMinGapForClampMs =
    (uint32_t)((1000ull * 1000000ull + (1000000ull - (uint64_t)clockmath::kMaxCorrectionPpm) - 1ull)
               / (1000000ull - (uint64_t)clockmath::kMaxCorrectionPpm));
constexpr uint32_t kMinGapToLastRowMs = 1100;
static_assert(kMinGapToLastRowMs >= kMinGapForClampMs,
              "a requested row could share an epoch second with the row before it at the clock's slowest correction");
static_assert(kMinGapToLastRowMs < kMinRequestSpacingMs, "the gap must stay well inside the 10 s rate limit");

/** ParkedActive or KeyOn: something is drawing with the engine off. */
inline bool isParkedLoad(car::State s) {
  return s == car::State::ParkedActive || s == car::State::KeyOn;
}

/**
 * Should this pass ask Store for a row? `prev` and `now` are the classifier's
 * state before and after this pass's update; `engineOff` is !Classifier::
 * engineOn() (false for 120 s after a crank or charging); `msSinceLast` is the
 * time since the last request this boot (kNever if none).
 *
 * Charging/Cranking/Unknown edges never trigger: the drive capture already
 * logs every 10 s, and Unknown -> Resting is the boot, which Store logs anyway
 * (its first-row-of-boot rule).
 */
/** Resting -> {ParkedActive, KeyOn} or back: a parked load edge (engine state not considered). */
inline bool isLoadEdge(car::State prev, car::State now) {
  return (prev == car::State::Resting && isParkedLoad(now))
      || (isParkedLoad(prev) && now == car::State::Resting);
}

inline bool shouldRequestRow(car::State prev, car::State now, bool engineOff, uint32_t msSinceLast) {
  if (!engineOff) return false;
  return isLoadEdge(prev, now) && msSinceLast >= kMinRequestSpacingMs;
}

/**
 * A latched (rate-limited) edge, asked again on a later pass: due once the
 * rate limit has passed, with the engine still off, and only while `now` is
 * Resting or a parked load on the OTHER side from `lastRequested` (the state
 * the last requested row logged). ParkedActive and KeyOn count as one side.
 */
inline bool deferredRowDue(bool latched, car::State now, car::State lastRequested, bool engineOff,
                           uint32_t msSinceLast) {
  if (!latched || !engineOff || msSinceLast < kMinRequestSpacingMs) return false;
  if (now != car::State::Resting && !isParkedLoad(now)) return false;
  return isParkedLoad(now) != isParkedLoad(lastRequested);
}

/**
 * The per-boot trigger state main.cpp keeps: one step() per estimator pass,
 * after the classifier's update. True = call Store.requestRow() now.
 */
struct EdgeLogger {
  uint32_t   lastMs = 0;                          // when the last request was made
  bool       valid = false;                       // any request yet this boot
  bool       latched = false;                     // an edge was suppressed by the rate limit
  car::State lastState = car::State::Unknown;     // the state the last request logged

  bool step(car::State prev, car::State now, bool engineOff, uint32_t nowMs) {
    if (!engineOff) { latched = false; return false; }   // the drive capture logs every 10 s
    const uint32_t since = valid ? nowMs - lastMs : kNever;
    bool fire = shouldRequestRow(prev, now, engineOff, since);
    if (!fire && isLoadEdge(prev, now)) { latched = true; return false; }
    if (!fire) fire = deferredRowDue(latched, now, lastState, engineOff, since);
    if (fire) { lastMs = nowMs; valid = true; lastState = now; latched = false; }
    return fire;
  }
};

/**
 * May Store write a requested row on this pass? Only once a row is pending,
 * and never in the same second as the last row (see kMinGapToLastRowMs).
 * `anyRowYet` false = no row written this boot, so there is nothing to collide with.
 */
inline bool requestedRowDue(bool requested, bool anyRowYet, uint32_t msSinceLastRow) {
  return requested && (!anyRowYet || msSinceLastRow >= kMinGapToLastRowMs);
}

}  // namespace logtrigger
