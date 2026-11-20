// OcvSnapshot - the last OCV reading, kept across a reboot (0.34.0, B5.2, OCV-12).
//
// Pure (no Arduino): test/ocvsnapshot_vectors.cpp round-trips the codec and
// makes every restore decision on a host; scripts/run_host_tests.sh compiles it
// as gnu++11. SocStore keeps the bytes in NVS key "ocvsnap"; main.cpp decides.
//
// ⚠️ THE READING WAS LOST ON EVERY REBOOT. RawState lastOcv* lived only in RAM,
// and this board resets often: on 733a 202 of 617 estimator reads (32.7 %, 21.7
// days) held no reading at all, and 183 of those came after a reboot that had
// thrown away a reading taken earlier (estimator_state.json). The reading is a
// measurement the board already published; a reboot does not make it untrue.
//
// What comes back, and what does NOT:
//   - the reading itself, byte for byte as it was published: volts, the
//     temperature it was read at, its OWN epoch (so the app ages it and
//     de-duplicates it against the copy it already holds), the rest behind it,
//     the method, V0-V2 and the raw extrapolation;
//   - ⚠️ NEVER AN ANCHOR (amendment C9). The restore is a publish, nothing
//     more: it does not go through est::ocvAnchorDecision, never calls setSoc,
//     and sets RawState byte 2 bit 5 (kRawOcvUnanchored) whatever the reading
//     did before the reboot - this boot's counter was not anchored by it. The
//     counter's own anchor comes back, or not, through socstore::applyTo alone;
//   - ⚠️ NEVER THE REST CLOCK OR THE WINDOWS. A reboot still ends the rest: the
//     windows restart from zero, so the next reading is a new rest's;
//   - ⚠️ NEVER AN UNDATABLE OR FUTURE EPOCH. A reading older than the 2020
//     floor (or 0, never stamped) is refused; until the app has synced the
//     clock this boot the decision is DEFERRED (the restored floor clock lacks
//     every unpowered second, so "not in the future" cannot be judged yet);
//     once synced, an epoch after now is refused. A reading taken this boot
//     before the restore ran supersedes it and the restore is dropped.
//
// Layout of the 44-byte blob (little-endian, version 1):
//    0 magic u32 'OCVS'   4 version   5 method   6 flags   7 reserved (0)
//    8 volts f32   12 tempC f32   16 epoch u32   20 restedS u32
//   24 v0 f32      28 v1 f32      32 v2 f32      36 extrapolated f32
//   40 CRC-32 (Crc32.h) of bytes 0-39
// flags bit 0: the reading did not anchor before the reboot (console only -
// the restore reports bit 5 regardless); bit 1: its epoch was stamped on a
// clock the app had synced that boot (console only).

#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "ClockMath.h"   // clockmath::kEpochMin / kEpochMax - the plausible floor and ceiling
#include "Crc32.h"
#include "Live.h"

namespace ocvsnap {

constexpr uint32_t kMagic   = 0x5356434Fu;   // 'O' 'C' 'V' 'S' in memory order
constexpr uint8_t  kVersion = 1;
constexpr size_t   kBytes   = 44;
constexpr uint8_t  kFlagUnanchored  = 0x01;
constexpr uint8_t  kFlagStampSynced = 0x02;
// A restored terminal voltage outside this is not a battery reading (the app's
// MIN_PLAUSIBLE_VOLTS is 6.0; nothing a 12 V lead-acid rests at reaches 20 V).
constexpr float kMinVolts = 6.0f;
constexpr float kMaxVolts = 20.0f;

struct Snapshot {
  float    volts = NAN;
  float    tempC = NAN;      // NaN is meaningful: no measured temperature (why it did not anchor)
  uint32_t epoch = 0;
  uint32_t restedS = 0;
  uint8_t  method = 0;       // ocvw::Method: 1 Extrapolated, 2 TrueRested, 3 SettledTerminal, 4 Projected12h
  float    v0 = NAN, v1 = NAN, v2 = NAN;
  float    extrapolated = NAN;
  bool     unanchored = false;
  bool     stampSynced = false;
};

/** The reading exactly as main.cpp just published it to RawState. */
inline Snapshot fromRaw(const live::RawState &r, bool unanchored, bool stampSynced) {
  Snapshot s;
  s.volts = r.lastOcvVolts;  s.tempC = r.lastOcvTempC;
  s.epoch = r.lastOcvEpoch;  s.restedS = r.lastOcvRestedS;
  s.method = r.ocvMethod;
  s.v0 = r.ocvV0; s.v1 = r.ocvV1; s.v2 = r.ocvV2;
  s.extrapolated = r.ocvExtrapolated;
  s.unanchored = unanchored; s.stampSynced = stampSynced;
  return s;
}

namespace detail {
inline void putU32(uint8_t *b, size_t at, uint32_t v) {
  b[at] = (uint8_t)v; b[at + 1] = (uint8_t)(v >> 8); b[at + 2] = (uint8_t)(v >> 16); b[at + 3] = (uint8_t)(v >> 24);
}
inline uint32_t getU32(const uint8_t *b, size_t at) {
  return (uint32_t)b[at] | ((uint32_t)b[at + 1] << 8) | ((uint32_t)b[at + 2] << 16) | ((uint32_t)b[at + 3] << 24);
}
inline void putF32(uint8_t *b, size_t at, float f) { uint32_t u; memcpy(&u, &f, 4); putU32(b, at, u); }
inline float getF32(const uint8_t *b, size_t at) { const uint32_t u = getU32(b, at); float f; memcpy(&f, &u, 4); return f; }
}  // namespace detail

inline void encode(const Snapshot &s, uint8_t *b) {
  memset(b, 0, kBytes);
  detail::putU32(b, 0, kMagic);
  b[4] = kVersion;
  b[5] = s.method;
  b[6] = (uint8_t)((s.unanchored ? kFlagUnanchored : 0) | (s.stampSynced ? kFlagStampSynced : 0));
  detail::putF32(b, 8, s.volts);
  detail::putF32(b, 12, s.tempC);
  detail::putU32(b, 16, s.epoch);
  detail::putU32(b, 20, s.restedS);
  detail::putF32(b, 24, s.v0);
  detail::putF32(b, 28, s.v1);
  detail::putF32(b, 32, s.v2);
  detail::putF32(b, 36, s.extrapolated);
  detail::putU32(b, 40, ota::crc32Update(0, b, 40));
}

enum class Decode : uint8_t { Ok, Absent, BadLength, BadMagic, BadVersion, BadCrc, BadValue };

inline const char *decodeName(Decode d) {
  switch (d) {
    case Decode::Ok:         return "ok";
    case Decode::Absent:     return "none saved";
    case Decode::BadLength:  return "wrong length";
    case Decode::BadMagic:   return "bad magic";
    case Decode::BadVersion: return "unknown version";
    case Decode::BadCrc:     return "CRC mismatch";
    default:                 return "implausible contents";
  }
}

/**
 * Bytes read back from NVS -> a snapshot. Anything but Ok leaves *out alone
 * and is never restored. Checked in this order: length, magic, version, CRC,
 * then the contents (a known method, finite volts in 6-20 V, the reserved
 * byte and flag bits zero).
 */
inline Decode decode(const uint8_t *b, size_t n, Snapshot *out) {
  if (n == 0) return Decode::Absent;
  if (n != kBytes) return Decode::BadLength;
  if (detail::getU32(b, 0) != kMagic) return Decode::BadMagic;
  if (b[4] != kVersion) return Decode::BadVersion;
  if (detail::getU32(b, 40) != ota::crc32Update(0, b, 40)) return Decode::BadCrc;
  Snapshot s;
  s.method = b[5];
  s.volts = detail::getF32(b, 8);
  if (s.method < 1 || s.method > 4) return Decode::BadValue;   // 4: Projected12h, 0.41.0
  if (!(s.volts >= kMinVolts && s.volts <= kMaxVolts)) return Decode::BadValue;   // NaN fails too
  if (b[7] != 0 || (b[6] & (uint8_t)~(kFlagUnanchored | kFlagStampSynced))) return Decode::BadValue;
  s.unanchored  = (b[6] & kFlagUnanchored) != 0;
  s.stampSynced = (b[6] & kFlagStampSynced) != 0;
  s.tempC = detail::getF32(b, 12);
  s.epoch = detail::getU32(b, 16);
  s.restedS = detail::getU32(b, 20);
  s.v0 = detail::getF32(b, 24);
  s.v1 = detail::getF32(b, 28);
  s.v2 = detail::getF32(b, 32);
  s.extrapolated = detail::getF32(b, 36);
  *out = s;
  return Decode::Ok;
}

enum class Restore : uint8_t { Apply, Defer, RejectImplausible, RejectFuture, RejectUnsyncedStamp };

inline const char *restoreName(Restore r) {
  switch (r) {
    case Restore::Apply:             return "restored";
    case Restore::Defer:             return "deferred until the app syncs the clock";
    case Restore::RejectImplausible: return "refused: epoch before 2020 or not a date";
    case Restore::RejectUnsyncedStamp: return "refused: stamped on a clock the app had not synced";
    default:                         return "refused: epoch in the future";
  }
}

/**
 * May a decoded reading stamped `epoch` be published now? `stampSynced` is the
 * snapshot's own flag (the clock was synced on the boot that STAMPED it),
 * `nowEpoch` the board clock, `clockSynced` whether the app has synced it THIS boot.
 *   1. epoch outside [2020-01-01, 2100-01-01) - never stamped, or garbage: refused;
 *   2. stamped on a boot whose clock the app never synced: refused. Its epoch
 *      came from the floor clock (main.cpp stamps Store.epochNow() whatever the
 *      clock state), which lacks the time the board was unpowered, so it reads
 *      too early and would age the reading wrongly (B5.2 review);
 *   3. clock not synced this boot: deferred (asked again every pass);
 *   4. epoch after now: refused;
 *   5. otherwise: applied.
 * No age limit: the reading keeps its own epoch and the app ages it.
 */
inline Restore restoreDecision(uint32_t epoch, bool stampSynced, uint32_t nowEpoch, bool clockSynced) {
  if (epoch < clockmath::kEpochMin || epoch >= clockmath::kEpochMax) return Restore::RejectImplausible;
  if (!stampSynced) return Restore::RejectUnsyncedStamp;
  if (!clockSynced || nowEpoch < clockmath::kEpochMin) return Restore::Defer;
  if (epoch > nowEpoch) return Restore::RejectFuture;
  return Restore::Apply;
}

/**
 * Was the reading taken BEFORE the battery now commissioned was installed?
 * `installedAt` is BLE.installedAt() (epoch s, 0 = uncommissioned). A battery
 * swap always power-cycles the board - it runs from the battery it measures -
 * so without this the OLD battery's last reading would be published again
 * after the swap, under the new battery (B5.2 review round 2). True = drop
 * the pending restore. Uncommissioned (0) never drops: there is no install
 * date to compare against, and the restore's other checks still apply. Only a
 * tightening: it can withhold a reading, never publish one.
 */
inline bool predatesInstall(uint32_t epoch, uint32_t installedAt) {
  return installedAt != 0u && epoch < installedAt;
}

/**
 * What a commissioned install date takes away (E45 F1). main.cpp asks on EVERY
 * pass once the date has settled, not once per boot.
 *
 * ⚠️ predatesInstall RAN ONCE PER BOOT, AT THE CLOCK SYNC - BEFORE THE APP WROTE
 * THE NEW DATE. The app's SetTime lands first and its Config write after, so on
 * 11-16 the restore was decided against the OLD battery's date and the old
 * battery's 12.509 V reading was republished under the new one; nothing looked
 * again. Asked every pass, a Config write that moves the date is acted on within
 * two passes (the date must read alike twice: main.cpp refreshRinCommissioning).
 *
 *   unanchor   - the counter's anchor: on a CHANGED date always (the app's pickers
 *                are month-granular, so the old battery's last rest can carry an
 *                epoch after the new date: only the change itself proves the swap),
 *                and on any pass when it has an epoch before the date (the date
 *                reached the board before this firmware did, or a reboot came
 *                between the write and the act). An anchor with no epoch is kept
 *                unless the date changed: its battery cannot be told.
 *   dropShown  - the reading RawState publishes (lastOcv*): on a CHANGED date always
 *                (every reading the board holds then was taken before it learned of
 *                the swap, and a month-granular date cannot say which battery it
 *                was; a reading costs one rest to retake), otherwise when it
 *                predates the date.
 * The saved copies (the NVS ocvsnap a reboot would republish, a queued one) follow
 * the same rule in socstore::forgetOcvBefore (main.cpp passes UINT32_MAX on a change).
 * Only tightenings: each withholds; nothing here can publish or anchor.
 *
 * NOT A SWAP: a chemistry (or rating) correction that keeps the date. The anchor
 * stays, with the percentage it was taken at - read off the OLD chemistry's table
 * (review R-RC). That errs on the safe side for the usual correction, Flooded to
 * AGM/EFB/Gel: every other table reads LOWER than Flooded at the same voltage. The
 * next rest reading re-anchors on the new table; the SOH gate's counter path is
 * Flooded-only (est::sohCounterSocPct) whatever the anchor was taken under.
 */
struct InstallCheck {
  bool unanchor = false;
  bool dropShown = false;
};

inline InstallCheck installCheck(uint32_t installedAt, bool dateChanged,
                                 bool anchored, uint32_t anchorEpoch,
                                 bool haveShown, uint32_t shownEpoch) {
  InstallCheck c;
  if (installedAt == 0u) return c;   // uncommissioned: nothing to compare against
  c.unanchor  = anchored && (dateChanged || (anchorEpoch != 0u && anchorEpoch < installedAt));
  c.dropShown = haveShown && (dateChanged || predatesInstall(shownEpoch, installedAt));
  return c;
}

/**
 * Take the published reading off RawState: every lastOcv* field back to "never"
 * (the struct's own initialisers, which the wire sends as no reading) and byte 2
 * bit 5 clear - there is no reading for it to describe. The caller brackets it.
 */
inline void clearReading(live::RawState &r) {
  const live::RawState blank = live::RawState();
  r.lastOcvVolts    = blank.lastOcvVolts;
  r.lastOcvTempC    = blank.lastOcvTempC;
  r.lastOcvEpoch    = blank.lastOcvEpoch;
  r.lastOcvRestedS  = blank.lastOcvRestedS;
  r.ocvMethod       = blank.ocvMethod;
  r.ocvV0           = blank.ocvV0;
  r.ocvV1           = blank.ocvV1;
  r.ocvV2           = blank.ocvV2;
  r.ocvExtrapolated = blank.ocvExtrapolated;
  r.flags &= (uint8_t)~live::kRawOcvUnanchored;
}

/**
 * Publish a restored reading into RawState: the reading fields only, and byte 2
 * bit 5 SET (C9). The caller brackets it with live::beginRawWrite/endRawWrite.
 * The anchor fields (byte 1), the rest clock (restedS, resting) and every
 * accumulator are not touched - and nothing here can reach the tracker.
 */
inline void applyTo(const Snapshot &s, live::RawState &r) {
  r.lastOcvVolts    = s.volts;
  r.lastOcvTempC    = s.tempC;
  r.lastOcvEpoch    = s.epoch;
  r.lastOcvRestedS  = s.restedS;
  r.ocvMethod       = s.method;
  r.ocvV0           = s.v0;
  r.ocvV1           = s.v1;
  r.ocvV2           = s.v2;
  r.ocvExtrapolated = s.extrapolated;
  r.flags |= live::kRawOcvUnanchored;
}

}  // namespace ocvsnap
