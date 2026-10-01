// Every crank-record layout that ever reached a board's flash, and the pure
// conversion of each into the current CrankRecord.
//
// No Arduino, so test/crankmigrate_vectors.cpp can run the conversions on the
// host - under AddressSanitizer, which is the only tool that sees a read past
// the end of a 1 KB record:
//   g++ -std=gnu++17 -O1 -g -fsanitize=address -fno-omit-frame-pointer -I src -I lib test/crankmigrate_vectors.cpp -o /tmp/cm && /tmp/cm
//
// ⚠️ THESE LIVED IN Store.cpp's ANONYMOUS NAMESPACE, WHERE NOTHING COULD TEST
// THEM, AND TWO OF THE THREE BRANCHES READ 31,744 BYTES PAST THEIR SOURCE. The
// v1 and v2 branches copied `sizeof(dst->wave)` - 8192 points, 32,768 bytes -
// out of a 256-point, 1,024-byte array. On the board that is a silent read of
// whatever the heap put after a malloc'd CrankRecordV1, written into the
// migrated record beyond `points`, where nothing reads it. It only runs on a
// board still holding a v1 or v2 ring, which is why it survived: none of the
// three live boards has one. It is still a memory-safety bug in the one path
// that exists to preserve measurements, and it is fixed here by copying the
// SOURCE's size, the way the v3/v4 branch always did with `swn`.
//
// ⚠️ ONE SNAPSHOT PER SHIPPED LAYOUT, KEPT FOR EVER. A board in a car is not
// reflashed in lockstep with this repo, so any of these may be what is actually
// on its flash. CrankRecord carries reserved[] precisely so this list stops
// growing - the next field comes out of the reserve and costs no migration.
// Field order is a copy of each old struct. It is declared rather than computed
// so the compiler works out the offsets; hand-counting them is how a migration
// puts i_peak where r_int should be and produces plausible wrong numbers.

#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include "CrankRecord.h"

// The layout this ring held before epoch_s was added.
struct CrankRecordV1 {
  uint32_t seq;
  uint32_t uptime_ms;
  float    v_rest;
  float    v_min;
  float    i_peak;
  uint32_t duration_ms;
  float    r_int;
  uint16_t cca_est;
  float    temp_c;
  uint16_t sample_count;
  uint16_t flags;
  uint16_t points;
  // ⚠️ 256 HARDCODED. This said kWaveformPoints, which WAS 256 when it was
  // written and is 8192 now - so the snapshot silently grew and stopped
  // describing the layout it exists to describe. Its magic is derived from
  // sizeof(), so the ring on a real board would have matched nothing, been read
  // as an unrecognisable layout, and reset itself: four cranks off a vehicle
  // deleted because a constant changed elsewhere.
  WaveformPoint wave[256];
};
// The layout as it stood between adding epoch_s and adding the summary fields.
struct CrankRecordV2 {
  uint32_t seq;
  uint32_t uptime_ms;
  uint32_t epoch_s;
  float    v_rest;
  float    v_min;
  float    i_peak;
  uint32_t duration_ms;
  float    r_int;
  uint16_t cca_est;
  float    temp_c;
  uint16_t sample_count;
  uint16_t flags;
  uint16_t points;
  WaveformPoint wave[256];   // 256 hardcoded, as in V1
};
// The layout as it stood with the summary fields but only 256 waveform points.
// ⚠️ ITS wave[] IS A DIFFERENT LENGTH FROM THE CURRENT ONE, which is why this
// snapshot hardcodes 256 rather than using kWaveformPoints.
struct CrankRecordV3 {
  uint32_t seq, uptime_ms, epoch_s;
  float    v_rest, v_min, v_max, i_peak, i_max;
  uint32_t duration_ms, t_vmin_ms, t_ipeak_ms, t_recover_ms, t_catch_ms;
  float    r_int;
  uint16_t cca_est;
  float    temp_c;
  uint16_t sample_count, flags, points;
  uint16_t bucket_ms, pre_points;
  uint8_t  reserved[20];
  WaveformPoint wave[256];
};
// The 1024-point layout from f55fd5b. It was on git for under an hour and
// probably never reached a board, but a snapshot is ten lines and the
// alternative is a silent ring reset on whoever did pull it.
struct CrankRecordV4 {
  uint32_t seq, uptime_ms, epoch_s;
  float    v_rest, v_min, v_max, i_peak, i_max;
  uint32_t duration_ms, t_vmin_ms, t_ipeak_ms, t_recover_ms, t_catch_ms;
  float    r_int;
  uint16_t cca_est;
  float    temp_c;
  uint16_t sample_count, flags, points, bucket_ms, pre_points;
  uint8_t  reserved[20];
  WaveformPoint wave[1024];
};
// v3 and v4 differ only in wave[]'s length, so one conversion serves both by
// reading the scalars through this prefix. The compiler proves the prefix is
// shared; a hand-counted offset would not.
static_assert(offsetof(CrankRecordV3, wave) == offsetof(CrankRecordV4, wave),
              "V3 and V4 must share their scalar prefix");
// The sizes the old magics are derived from. These are the numbers that decide
// whether a ring on flash is recognised at all, so they are pinned.
static_assert(sizeof(CrankRecordV1) == 44 + 4 * 256, "V1 layout drifted");
static_assert(sizeof(CrankRecordV2) == 48 + 4 * 256, "V2 layout drifted");
static_assert(sizeof(CrankRecordV3) == 96 + 4 * 256, "V3 layout drifted");
static_assert(sizeof(CrankRecordV4) == 96 + 4 * 1024, "V4 layout drifted");

// ⚠️ THE RING DEPTH EVERY OLD LAYOUT WAS WRITTEN WITH. v1 through v4 all used
// 32 slots; only the current layout uses kMaxCranksOnDisk (12). A migration
// reads the OLD file, so it must use the OLD geometry.
constexpr uint32_t kOldCranksOnDisk = 32;
constexpr uint32_t kCrankMagicV1 = 0x43524e4b;   // the pre-epoch_s magic
constexpr uint32_t kCrankMagicV2 = 0x43524e4b ^ (uint32_t)sizeof(CrankRecordV2);
constexpr uint32_t kCrankMagicV3 = 0x43524e4b ^ (uint32_t)sizeof(CrankRecordV3);
constexpr uint32_t kCrankMagicV4 = 0x43524e4b ^ (uint32_t)sizeof(CrankRecordV4);

namespace cranklayout {

// How many waveform points a v1 or v2 record can hold - the bound its `points`
// is clamped to. The array length is the layout's fact; the constant just
// names it so the clamp cannot quietly drift to kWaveformPoints again.
constexpr uint16_t kV12Points = (uint16_t)(sizeof(CrankRecordV1().wave) / sizeof(WaveformPoint));
static_assert(kV12Points == 256, "v1/v2 held 256 points");

inline uint16_t clampPoints(uint16_t points, uint16_t cap) { return points > cap ? cap : points; }

// ⚠️ THE v1/v2 RECORDS PREDATE THE CURRENT-SIGN FIX, AND COPYING THEIR i_peak /
// r_int / cca_est FORWARD PRESENTS THEM AS MEASUREMENTS. They are finite and
// plausible, so no isfinite() guard downstream can ever catch them: the board
// printed "Rint 87.87 mOhm, CCA est 10 A" for a battery whose real figure is
// about 12 mOhm. i_peak latched the most negative sample and discharge read
// positive then, so what it actually measured was the peak ALTERNATOR CHARGE -
// which is a real reading, of the other thing, and is moved to i_max where it
// belongs. The summary fields the capturing firmware never measured stay at
// their zero/NaN defaults, and the console prints them as "not recorded".
inline void markPreSignFix(CrankRecord *dst) {
  dst->v_max     = NAN;
  dst->i_max     = dst->i_peak;
  dst->i_peak    = NAN;
  dst->i_at_vmin = NAN;
  dst->r_int     = NAN;
  dst->cca_est   = 0;
  dst->flags    |= kCflagPreSignFix;
}

/**
 * v1 -> current. Returns false for a never-written slot (seq 0), which the
 * caller skips. `dst` is zeroed first, so every field the old layout did not
 * carry reads as its "not recorded" default.
 */
inline bool migrateV1(const CrankRecordV1 &src, CrankRecord *dst) {
  if (!dst || src.seq == 0) return false;
  memset(dst, 0, sizeof(*dst));
  dst->seq          = src.seq;
  dst->uptime_ms    = src.uptime_ms;
  // ⚠️ 0, NOT back-dated from the clock we happen to hold now. The contract is
  // explicit that 0 means "no time sync at capture", and inventing a time for
  // a record captured under a board whose clock read 2066 would put a
  // confident wrong date on a real measurement.
  dst->epoch_s      = 0;
  dst->v_rest       = src.v_rest;
  dst->v_min        = src.v_min;
  dst->i_peak       = src.i_peak;
  dst->duration_ms  = src.duration_ms;
  dst->r_int        = src.r_int;
  dst->cca_est      = src.cca_est;
  dst->temp_c       = src.temp_c;
  dst->sample_count = src.sample_count;
  dst->flags        = src.flags;
  // ⚠️ THE SOURCE'S LENGTH, TWICE. sizeof(src.wave) is 1,024 bytes; the old
  // line copied sizeof(dst->wave), 32,768, and read 31,744 bytes of whatever
  // followed the record on the heap (W1-016). And `points` is clamped to the
  // 256 the source could hold, not to today's 8192: a corrupt count must not
  // make a migrated record claim points it never had, which the v3/v4 branch
  // already got right with swn.
  dst->points       = clampPoints(src.points, kV12Points);
  memcpy(dst->wave, src.wave, sizeof(src.wave));
  markPreSignFix(dst);
  return true;
}

/** v2 -> current; the same as v1 plus epoch_s, which v2 did carry. */
inline bool migrateV2(const CrankRecordV2 &src, CrankRecord *dst) {
  if (!dst || src.seq == 0) return false;
  memset(dst, 0, sizeof(*dst));
  dst->seq          = src.seq;
  dst->uptime_ms    = src.uptime_ms;
  dst->epoch_s      = src.epoch_s;
  dst->v_rest       = src.v_rest;
  dst->v_min        = src.v_min;
  dst->i_peak       = src.i_peak;
  dst->duration_ms  = src.duration_ms;
  dst->r_int        = src.r_int;
  dst->cca_est      = src.cca_est;
  dst->temp_c       = src.temp_c;
  dst->sample_count = src.sample_count;
  dst->flags        = src.flags;
  dst->points       = clampPoints(src.points, kV12Points);   // see migrateV1
  memcpy(dst->wave, src.wave, sizeof(src.wave));
  markPreSignFix(dst);
  return true;
}

/**
 * v3 or v4 -> current. `scalars` is the shared prefix (a CrankRecordV4 may be
 * passed through a CrankRecordV3 pointer - the static_assert above is what
 * licenses that), `wave` its waveform and `swn` that waveform's length: 256 for
 * v3, 1024 for v4. A 256-point record keeps its own `points` and its own
 * bucket width, so it still renders on exactly the axis it was captured on.
 */
inline bool migrateV34(const CrankRecordV3 *scalars, const WaveformPoint *wave,
                       uint16_t swn, CrankRecord *dst) {
  if (!dst || !scalars || !wave || scalars->seq == 0) return false;
  if (swn > kWaveformPoints) swn = kWaveformPoints;
  memset(dst, 0, sizeof(*dst));
  dst->seq          = scalars->seq;
  dst->uptime_ms    = scalars->uptime_ms;
  dst->epoch_s      = scalars->epoch_s;
  dst->v_rest       = scalars->v_rest;
  dst->v_min        = scalars->v_min;
  dst->v_max        = scalars->v_max;
  dst->i_peak       = scalars->i_peak;
  dst->i_max        = scalars->i_max;
  dst->duration_ms  = scalars->duration_ms;
  dst->t_vmin_ms    = (int32_t)scalars->t_vmin_ms;
  dst->t_ipeak_ms   = (int32_t)scalars->t_ipeak_ms;
  dst->t_recover_ms = (int32_t)scalars->t_recover_ms;
  dst->t_catch_ms   = (int32_t)scalars->t_catch_ms;
  dst->r_int        = scalars->r_int;
  dst->cca_est      = scalars->cca_est;
  dst->temp_c       = scalars->temp_c;
  dst->sample_count = scalars->sample_count;
  dst->flags        = scalars->flags;
  dst->bucket_us    = (uint32_t)scalars->bucket_ms * 1000u;
  dst->pre_points   = scalars->pre_points;
  dst->points       = clampPoints(scalars->points, swn);
  memcpy(dst->wave, wave, (size_t)swn * sizeof(WaveformPoint));
  return true;
}

}  // namespace cranklayout
