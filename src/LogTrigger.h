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

#pragma once
#include <stdint.h>
#include "CarState.h"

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
// still logged within ~1 s.
constexpr uint32_t kMinGapToLastRowMs = 1000;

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
inline bool shouldRequestRow(car::State prev, car::State now, bool engineOff, uint32_t msSinceLast) {
  if (!engineOff) return false;
  const bool edge = (prev == car::State::Resting && isParkedLoad(now))
                 || (isParkedLoad(prev) && now == car::State::Resting);
  return edge && msSinceLast >= kMinRequestSpacingMs;
}

/**
 * May Store write a requested row on this pass? Only once a row is pending,
 * and never in the same second as the last row (see kMinGapToLastRowMs).
 * `anyRowYet` false = no row written this boot, so there is nothing to collide with.
 */
inline bool requestedRowDue(bool requested, bool anyRowYet, uint32_t msSinceLastRow) {
  return requested && (!anyRowYet || msSinceLastRow >= kMinGapToLastRowMs);
}

}  // namespace logtrigger
