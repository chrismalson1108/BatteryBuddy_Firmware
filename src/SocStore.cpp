// SocStore - see the header for why this exists and how often it writes.

#include "SocStore.h"

#include <Preferences.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <Arduino.h>
#include <Log.h>
#include "Store.h"   // Store.flashHeld() - the crank-plausible flash hold poll() honours

namespace socstore {

/**
 * How far ahead of the restored clock a snapshot may be stamped and still be
 * treated as current. Store::poll advances the persisted clock floor every
 * kSaveIntervalMs-scale interval (600 s), so a snapshot written since then is
 * legitimately ahead of what this boot first reads. See restoredAgeSeconds.
 */
constexpr uint32_t kClockFloorSlackS = 900;
namespace {

// ⚠️ NVS KEYS ARE CAPPED AT 15 CHARACTERS AND A LONGER ONE FAILS SILENTLY -
// the write returns 0 and the read comes back as the default, so the state
// looks saved and is gone after a reboot. Calib.cpp records the same trap.
constexpr const char *kNs      = "bbsoc";
constexpr const char *kMagic   = "magic";
constexpr const char *kSoc     = "soc";
constexpr const char *kAnch    = "anch";
constexpr const char *kChg     = "chg";      // blob, 4 floats
constexpr const char *kDsg     = "dsg";      // blob, 4 floats
constexpr const char *kTripC   = "tripc";
constexpr const char *kTripD   = "tripd";
constexpr const char *kAt      = "at";
constexpr const char *kBoots   = "boots";
// The Rin trend baseline (0.31.0). Its own keys, outside the SOC magic: a
// board upgraded from 0.30 has none and starts from a seeded baseline, and a
// missing one costs one crank of comparison rather than anything the SOC
// restore depends on. rinr NaN or absent = no baseline.
constexpr const char *kRinR    = "rinr";
constexpr const char *kRinSeq  = "rinseq";
constexpr const char *kRinAt   = "rinat";
constexpr const char *kRinCca  = "rincca";
constexpr const char *kRinJump = "rinjump";   // float pct; NaN = not jumped
constexpr const char *kRinInst = "rininst";   // u32, 0.31.1: install date it was built under
// E45 F1 (review R-F1): rintrend::Baseline::clearedDate, the date in force when a RATING change cleared
// the baseline. RAM-only before, so a reboot between the app's rating write and its date write lost it,
// and the swap's date change was then not seen as one (only the anchor's epoch could still catch it).
constexpr const char *kRinClr  = "rinclr";    // u32, absent = 0
// 0.40.0: absent on an older board = temperature unknown, warmed up (the
// 0.25/0.75 filter it was built with has long forgotten its seed), not
// learning, no rNew.
constexpr const char *kRinT    = "rint";      // float degC, the baseline's temperature
constexpr const char *kRinN    = "rinn";      // u8: meanN | kRinLearn
constexpr const char *kRinNew  = "rinnew";    // float ohm, the learned new-battery R25
constexpr uint8_t     kRinLearn = 0x80;       // rinn bit: learnNew
// 0.34.0 (B2.6). Inside the SOC magic like the rest of the snapshot; a 0.33
// snapshot has none of them and restores as: anchor kind None, epoch 0 (age
// unknown), gains version 1 (reset to the seeds, backed up to gains_v1).
constexpr const char *kAncK    = "anc_k";     // u8 soc::AnchorKind of the anchor
constexpr const char *kAncEp   = "anc_ep";    // u32 epoch of the anchor, 0 = clock not trusted then
constexpr const char *kGver    = "gver";      // u8 gains-blob version; absent = 1
constexpr const char *kGainsV1 = "gains_v1";  // blob, 8 floats: the v1 chg[4] then dsg[4] (C28)
// 0.34.0 (B4.7). refs: the current guard's refusals since the anchor, blob of 2 doubles (As, s), part of
// the snapshot (written before the magic, restored only with a restored anchor). eng_ep: when the engine
// last ran (crank::EngineClock), u32 epoch already moved later by its clock residual, 0xFFFFFFFF = unknown;
// independent of the snapshot's magic, like the Rin keys.
constexpr const char *kRefs    = "refs";
constexpr const char *kEngEp   = "eng_ep";
// 0.34.0 (B5.2): the last OCV reading, one blob with its own magic/version/CRC (src/OcvSnapshot.h);
// independent of the snapshot's magic, like eng_ep.
constexpr const char *kOcvSnap = "ocvsnap";

constexpr uint32_t kMagicV1 = 0x534F4301;    // 'SOC\1'

Preferences prefs;
bool     open_ = false;
bool     restored_ = false;
Snapshot snap_;

uint32_t last_save_ms_ = 0;
float    last_saved_soc_ = NAN;
// The stamp of the last SUCCESSFUL save, for the wire. Deliberately not a
// field of snap_ - see lastSaveEpoch() in the header.
uint32_t last_save_epoch_ = 0;
// The tracker's anchorGeneration() at the last successful save: a new anchor
// makes the periodic save due even when the percentage did not move.
uint32_t last_saved_anchor_gen_ = 0;
// The guard's refusals (B4.7, key refs) at the last SUCCESSFUL save: seconds, and whether they were past
// soc::Tracker::kRefusedFlagS (RawState CURRENT_REFUSED). Refused current is never integrated, so a
// refusal at rest leaves the SOC where it was; without these the "only when SOC moved" skip in poll()
// kept refs out of NVS and a reboot restored "nothing refused" (B4.7 review round 2).
double   last_saved_refused_s_ = 0.0;
bool     last_saved_refused_flag_ = false;
// May saveNow() write chg/dsg and gver = 2? Only once the gains are KNOWN to be
// version 2: NVS held gver >= 2 at boot, or there was no snapshot to migrate,
// or begin() backed the v1 gains up to gains_v1 and put the seeds in. ⚠️ FALSE
// WHILE A v1 BLOB IS NOT BACKED UP. saveNow() used to write gver = 2 on every
// save, so a gains_v1 write that failed once (a nearly full NVS) left the
// learned v1 gains labelled v2 after the first periodic save: the next boot
// kept them for ever and no backup existed. With this false, saveNow() leaves
// chg, dsg and gver exactly as 0.33 wrote them and the next boot migrates again.
bool gains_v2_ = false;

rintrend::Baseline rin_;
bool rin_stored_finite_ = false;   // does NVS hold a finite r25 (see saveRin)
bool rin_clear_pending_ = false;   // a cleared baseline was noted and not yet saved
bool rin_dirty_ = false;
uint32_t rin_try_ms_ = 0;

// eng_ep, queued by noteEngineEpoch() and written by poll() once Store's flash hold lifts.
uint32_t eng_ep_ = 0;
bool     eng_dirty_ = false;
uint32_t eng_try_ms_ = 0;

// ocvsnap (B5.2): what NVS held at boot, decoded once; and the newest reading queued for NVS.
ocvsnap::Decode   ocv_boot_dc_ = ocvsnap::Decode::Absent;
ocvsnap::Snapshot ocv_boot_;
uint8_t  ocv_q_[ocvsnap::kBytes];
bool     ocv_dirty_ = false;
uint32_t ocv_try_ms_ = 0;
bool     ocv_noted_ = false;   // a reading was queued this boot (ocv_q_ holds it), for printStatus
uint32_t ocv_q_epoch_ = 0;     // the queued reading's own epoch (E45 F1: forgetOcvBefore)
// What the ocvsnap KEY holds now (E45 F1): a decodable reading and its epoch. Set at boot and by every write.
bool     nvs_ocv_have_ = false;
uint32_t nvs_ocv_epoch_ = 0;

// E45 F1, a battery swap: anch = 0 and/or the ocvsnap removal, written FIRST in poll() (see forgetAnchor).
bool     anchor_drop_pending_ = false;
bool     ocv_remove_pending_ = false;
uint32_t drop_try_ms_ = 0;

bool saveRin() {
  // r25 last: it is what restore keys on, so a brownout part-way leaves the
  // previous r25 standing beside newer seq/epoch - that crank then reads as
  // already counted and its verdict is lost, one crank. ⚠️ r25 FIRST WHEN THE
  // BASELINE OR NVS HAS NONE:
  //  - a cleared baseline (rintrend::recommission): its NaN first, so a cut
  //    loses the old battery's baseline rather than restoring it under the new
  //    battery's date with the latch half-cleared;
  //  - the first seed after one: written last, a cut left NaN beside the new
  //    crank's seq, and that crank was refused at boot as the old battery's -
  //    the new battery's first seed lost. Written first, a cut leaves the seed
  //    beside the clear's seq, and the boot re-evaluation folds the same crank
  //    into itself: steady, no change.
  //  - a clear and the first seed saved TOGETHER (the re-commission and the
  //    new battery's first crank both landed during one flash hold): NVS still
  //    holds the OLD finite r25, so writing it last would let a cut restore the
  //    old baseline - and its latch - under the new battery's date. NaN first,
  //    the seed last: a cut can lose the seed, never restore the old battery.
  //
  // ⚠️ 0.40.0: rinnew, THEN rinn, BEFORE THE DATE. A swap's clear writes
  // rininst = 0 below, after which the next boot can only Adopt the new date
  // - so a learned rNew still standing in NVS at that point would be the OLD
  // battery's, restored for good under the new one. Written here, a cut
  // leaves the old date beside them and the next pass clears again. rinnew
  // first, because begin() trusts it only beside a rinn that is not learning:
  // a cut between the two at the freeze leaves rinn still learning, and the
  // next crank freezes it again. A cut beside an r25 written later can
  // miscount the running mean by one reading, no more.
  const bool rFirst = !isfinite(rin_.r25) || !rin_stored_finite_;
  const bool wipeFirst = !rFirst && rin_clear_pending_;
  bool ok = true;
  if (rFirst) ok &= prefs.putFloat(kRinR, rin_.r25) > 0;
  if (wipeFirst) ok &= prefs.putFloat(kRinR, NAN) > 0;
  ok &= prefs.putFloat(kRinNew, rin_.rNew) > 0;
  ok &= prefs.putUChar(kRinN, (uint8_t)(rin_.meanN | (rin_.learnNew ? kRinLearn : 0))) > 0;
  ok &= prefs.putUInt(kRinSeq, rin_.seq) > 0;
  ok &= prefs.putUInt(kRinAt, rin_.epoch) > 0;
  ok &= prefs.putUInt(kRinInst, rin_.installedAt) > 0;
  ok &= prefs.putUInt(kRinClr, rin_.clearedDate) > 0;   // after the date: see kRinClr
  ok &= prefs.putFloat(kRinCca, rin_.cca) > 0;
  ok &= prefs.putFloat(kRinJump, rin_.jumped ? rin_.jumpPct : NAN) > 0;
  ok &= prefs.putFloat(kRinT, rin_.tempC) > 0;
  if (!rFirst) ok &= prefs.putFloat(kRinR, rin_.r25) > 0;
  if (ok) { rin_stored_finite_ = isfinite(rin_.r25); rin_clear_pending_ = false; }
  else LOG("SocStore: Rin baseline save FAILED - will retry");
  return ok;
}

}  // namespace

void begin() {
  if (!prefs.begin(kNs, false)) {
    LOG("SocStore: NVS would not open - estimator state will not survive a reboot");
    return;
  }
  open_ = true;

  snap_.reboots = prefs.getUInt(kBoots, 0) + 1;
  prefs.putUInt(kBoots, snap_.reboots);

  // eng_ep is independent of the snapshot too: a board with no SOC snapshot can still know when the engine
  // last ran. Absent = 0 = unknown, so REST_8H stays clear until the engine runs again (B4.7).
  eng_ep_ = prefs.isKey(kEngEp) ? prefs.getUInt(kEngEp, 0) : 0u;
  snap_.engineEpoch = eng_ep_;

  // The last OCV reading (B5.2), independent of the snapshot too. Read into a buffer one byte longer than
  // the blob, so a longer (newer-format) blob reads as the wrong length instead of being truncated to fit.
  if (prefs.isKey(kOcvSnap)) {
    uint8_t b[ocvsnap::kBytes + 1];
    const size_t n = prefs.getBytes(kOcvSnap, b, sizeof(b));
    ocv_boot_dc_ = n ? ocvsnap::decode(b, n, &ocv_boot_) : ocvsnap::Decode::BadLength;
    nvs_ocv_have_ = ocv_boot_dc_ == ocvsnap::Decode::Ok;
    nvs_ocv_epoch_ = nvs_ocv_have_ ? ocv_boot_.epoch : 0u;
  }

  // The Rin baseline is independent of the SOC snapshot's magic - see kRinR.
  // ⚠️ seq, epoch and the install date come back WITHOUT an r25 too. A
  // baseline recommission() cleared is "no baseline, but the last crank folded
  // was #seq" - and this board resets about once per sync, so dropping that
  // on the first reboot would let the boot-time re-evaluation seed the new
  // battery from the OLD battery's newest crank. Absent keys read 0: nothing.
  {
    rin_.seq         = prefs.getUInt(kRinSeq, 0);
    rin_.epoch       = prefs.getUInt(kRinAt, 0);
    rin_.installedAt = prefs.getUInt(kRinInst, 0);
    rin_.clearedDate = prefs.getUInt(kRinClr, 0);   // E45 F1
    // Learning state comes back without an r25 too: a swap cleared the
    // baseline and armed it before the new battery's first crank. A count
    // out of range reads as warmed up; rinnew counts only once learning is
    // over (see saveRin).
    const uint8_t n  = prefs.getUChar(kRinN, rintrend::kNewReadings);
    const uint8_t mn = n & (uint8_t)~kRinLearn;
    rin_.meanN    = mn > rintrend::kNewReadings ? rintrend::kNewReadings : mn;
    rin_.learnNew = (n & kRinLearn) != 0 && mn <= rintrend::kNewReadings;
    const float rn = prefs.getFloat(kRinNew, NAN);
    if (!rin_.learnNew && isfinite(rn) && rn > 0.0f && rn < 1.0f) rin_.rNew = rn;
    const float r = prefs.getFloat(kRinR, NAN);
    if (isfinite(r) && r > 0.0f && r < 1.0f) {
      rin_stored_finite_ = true;
      rin_.r25     = r;
      rin_.cca     = prefs.getFloat(kRinCca, 0.0f);
      rin_.jumpPct = prefs.getFloat(kRinJump, NAN);
      rin_.jumped  = isfinite(rin_.jumpPct);
      rin_.tempC   = prefs.getFloat(kRinT, NAN);
    }
  }

  if (prefs.getUInt(kMagic, 0) != kMagicV1) {
    // No snapshot: nothing was ever restored from chg/dsg, so there is no v1
    // table to keep (0.33 wrote the magic last, so a magic-less chg/dsg is at
    // most a first save torn part-way, never restored by any firmware). The
    // tracker counts with the seeds and the first save writes them as v2.
    gains_v2_ = true;
    LOG.field("saved state", "none yet - this is boot", snap_.reboots);
    return;
  }

  snap_.soc      = prefs.getFloat(kSoc, 50.0f);
  snap_.anchored = prefs.getUChar(kAnch, 0) != 0;
  snap_.tripChg  = prefs.getDouble(kTripC, 0.0);
  snap_.tripDsg  = prefs.getDouble(kTripD, 0.0);
  snap_.savedAtEpoch = prefs.getUInt(kAt, 0);
  // 0.34.0. Absent (a 0.33 snapshot): kind None and epoch 0 - age unknown. An
  // out-of-range kind byte is None too: it is only ever a label. isKey() first
  // on every key a 0.33 snapshot lacks: reading an absent key logs a
  // Preferences NOT_FOUND error on the UART (Clock.cpp, Ota.cpp do the same).
  {
    const uint8_t k = prefs.isKey(kAncK) ? prefs.getUChar(kAncK, 0) : 0;
    snap_.anchorKind  = k <= (uint8_t)soc::AnchorKind::Rested12h ? k : 0;
    snap_.anchorEpoch = prefs.isKey(kAncEp) ? prefs.getUInt(kAncEp, 0) : 0u;
    // 0.34.0 (B4.7): the guard's refusals since that anchor. Absent or short = none recorded.
    double r[2] = {0.0, 0.0};
    if (prefs.isKey(kRefs) && prefs.getBytes(kRefs, r, sizeof(r)) == sizeof(r)) {
      snap_.refusedAs = isfinite(r[0]) ? r[0] : 0.0;
      snap_.refusedS  = (isfinite(r[1]) && r[1] > 0.0) ? r[1] : 0.0;
    }
  }
  // Until this boot saves, the last save IS the restored one.
  last_save_epoch_ = snap_.savedAtEpoch;

  // ⚠️ CHECK THE LENGTH getBytes RETURNS. A short or missing blob leaves the
  // destination partly written, and a half-updated gain table is worse than
  // the defaults: it is plausible, it is wrong, and nothing says so. Keeping
  // the compiled-in defaults on a bad read is the safe direction.
  soc::Gains g;
  const size_t nc = prefs.getBytes(kChg, g.chg, sizeof(g.chg));
  const size_t nd = prefs.getBytes(kDsg, g.dsg, sizeof(g.dsg));
  if (nc == sizeof(g.chg) && nd == sizeof(g.dsg)) {
    bool sane = true;
    for (int i = 0; i < 4; i++) {
      // The same band a learned gain is clamped to in Tracker::learn.
      if (!isfinite(g.chg[i]) || g.chg[i] < 0.2f || g.chg[i] > 2.0f) sane = false;
      if (!isfinite(g.dsg[i]) || g.dsg[i] < 0.2f || g.dsg[i] > 2.0f) sane = false;
    }
    if (sane) snap_.gains = g;
    else LOG("SocStore: stored gains are out of range - keeping defaults");
  } else if (nc || nd) {
    LOG("SocStore: gain blob is the wrong size - keeping defaults");
  }

  /* ---- gains-blob version 2: the seeds back, the learned values kept ------ *
   * See kGainsVersion in the header. ⚠️ THE BACKUP FIRST, AND ONLY INTO AN
   * EMPTY KEY. Every put() commits on its own, so a cut after the seeds are
   * written but before gver leaves this to run again on the next boot - and by
   * then chg/dsg already hold the seeds. Copying again would replace the real
   * v1 values with seeds; testing the key first means the first copy wins.
   * The raw bytes are copied (a short blob leaves 0xFF = NaN in the gap), so
   * even a blob the sanity check refused is kept as it was.
   *
   * ⚠️ A FAILED BACKUP LEAVES ALL OF chg, dsg AND gver UNTOUCHED UNTIL A LATER
   * BOOT SUCCEEDS. The v1 gains stay in use this boot, gains_v2_ stays false so
   * saveNow() writes none of the three, and the next boot finds the same v1
   * blob and no gver - and retries. See gains_v2_.
   * ----------------------------------------------------------------------- */
  snap_.gainsVersion = prefs.isKey(kGver) ? prefs.getUChar(kGver, 1) : 1;
  const GainsLoad gl = migrateGains(snap_.gainsVersion, snap_.gains);
  if (!gl.reset) gains_v2_ = true;
  if (gl.reset) {
    if ((nc || nd) && !prefs.isKey(kGainsV1)) {
      uint8_t raw[32];
      memset(raw, 0xFF, sizeof(raw));
      if (nc) prefs.getBytes(kChg, raw, 16);
      if (nd) prefs.getBytes(kDsg, raw + 16, 16);
      if (prefs.putBytes(kGainsV1, raw, sizeof(raw)) != sizeof(raw))
        LOG("SocStore: could not back up the v1 gains - chg/dsg/gver left as they are; the next boot retries");
    }
    // Only once the backup is there (or there was nothing to back up) are the
    // seeds written: losing the learned values is the one thing this must not do.
    const bool backedUp = !(nc || nd) || prefs.isKey(kGainsV1);
    gains_v2_ = backedUp;
    if (backedUp) {
      snap_.gains = gl.gains;
      snap_.gainsReset = true;
      bool ok = prefs.putBytes(kChg, gl.gains.chg, sizeof(gl.gains.chg)) == sizeof(gl.gains.chg);
      ok &= prefs.putBytes(kDsg, gl.gains.dsg, sizeof(gl.gains.dsg)) == sizeof(gl.gains.dsg);
      if (ok) ok &= prefs.putUChar(kGver, kGainsVersion) > 0;
      char v[120];
      snprintf(v, sizeof(v), "v1 reset to the seeds (learning is off, D8); was chg %.3f %.3f %.3f %.3f",
               g.chg[0], g.chg[1], g.chg[2], g.chg[3]);
      LOG.field("gains", v);
      // "kept" only when gains_v1 really holds a copy: with no v1 chg/dsg saved
      // (nc == nd == 0) there was nothing to keep.
      snprintf(v, sizeof(v), "dsg %.3f %.3f %.3f %.3f - %s%s",
               g.dsg[0], g.dsg[1], g.dsg[2], g.dsg[3],
               prefs.isKey(kGainsV1) ? "kept in NVS gains_v1" : "none saved, nothing to keep",
               ok ? "" : " (seed write FAILED - retried next boot)");
      LOG.field("gains", v);
    } else {
      // Keep using what was loaded: no backup, no overwrite - and gains_v2_ is
      // false, so no save this boot writes chg, dsg or gver either. The next
      // boot reads the same v1 blob with no gver and retries the backup.
      LOG.field("gains", "v1 KEPT - backup to gains_v1 failed; not reset, the next boot retries");
    }
  }

  restored_ = true;
  char v[64];
  snprintf(v, sizeof(v), "boot %lu - SOC %.1f %% %s, saved", (unsigned long)snap_.reboots,
           snap_.soc, snap_.anchored ? "(anchored)" : "(not anchored)");
  LOG.field("saved state", v, Utc(snap_.savedAtEpoch));
}

bool restored() { return restored_; }
const rintrend::Baseline& rinBaseline() { return rin_; }
void noteRinBaseline(const rintrend::Baseline &b) {
  if (!isfinite(b.r25)) rin_clear_pending_ = true;   // see saveRin: a later seed must not overwrite it last
  rin_ = b; rin_dirty_ = true; rin_try_ms_ = 0;
}
const Snapshot& snapshot() { return snap_; }
uint32_t lastSaveEpoch() { return last_save_epoch_; }

int32_t restoredAgeSeconds(uint32_t nowEpoch) {
  if (!restored_ || snap_.savedAtEpoch == 0 || nowEpoch == 0) return -1;
  // WARNING: A SNAPSHOT THAT LOOKS SLIGHTLY FUTURE-DATED IS THE NORMAL CASE,
  // NOT A BROKEN CLOCK. At this point nowEpoch is the NVS clock floor, and
  // Store::poll only advances that floor every ten minutes - so ANY snapshot
  // written since the last floor write carries a stamp ahead of it. The bare
  // `nowEpoch < savedAtEpoch` test returned -1 for exactly those, applyTo read
  // -1 as "no usable age", and a perfectly good state of charge from minutes
  // ago was discarded on every single boot. That, with the boot-time overwrite
  // in poll(), is why the app has never shown a charge percentage.
  //
  // The slack is the floor interval plus margin. Beyond it the clock really did
  // go backwards and refusing is right.
  if (nowEpoch < snap_.savedAtEpoch) {
    const uint32_t ahead = snap_.savedAtEpoch - nowEpoch;
    if (ahead > kClockFloorSlackS) return -1;
    return 0;                       // within the floor's own staleness: "just now"
  }
  return (int32_t)(nowEpoch - snap_.savedAtEpoch);
}

bool applyTo(soc::Tracker &t, uint32_t nowEpoch) {
  if (!restored_) return false;

  // Gains first and unconditionally. They describe the BATTERY, not the
  // moment, so age does not invalidate them and re-learning costs real cycles.
  t.setGains(snap_.gains);

  if (!snap_.anchored) return false;

  const int32_t age = restoredAgeSeconds(nowEpoch);
  if (age < 0) {
    LOG.field("SOC", "restored without a usable age - leaving it unanchored");
    return false;
  }
  if (age > kMaxRestoreAgeS) {
    LOG.field("SOC", "saved value is", age / 3600, "h old - too stale to trust,"
              " waiting for a real rest");
    return false;
  }

  // C8: restored, so the wire kind is 0 whatever anc_k says; anc_ep gives the age.
  t.restoreSoc(snap_.soc, (soc::AnchorKind)snap_.anchorKind, snap_.anchorEpoch);
  t.restoreRefused(snap_.refusedAs, snap_.refusedS);   // the holes in the count since that anchor (B4.7)
  // ...which is what NVS holds now, so restoring them is not itself a change worth a write.
  last_saved_refused_s_ = t.refusedSeconds();
  last_saved_refused_flag_ = t.currentRefused();
  char v[96];
  snprintf(v, sizeof(v), "resumed at %.1f %%, saved %ld s ago (anchor %s, reported as restored)",
           snap_.soc, (long)age,
           snap_.anchorKind == (uint8_t)soc::AnchorKind::Rested12h ? "12h"
           : snap_.anchorKind == (uint8_t)soc::AnchorKind::Rested65 ? "65min" : "of unknown kind");
  LOG.field("SOC", v);
  return true;
}

bool saveNow(const soc::Tracker &t, uint32_t nowEpoch) {
  if (!open_) return false;
  const soc::Gains &g = t.gains();

  // ⚠️ THE MAGIC IS WRITTEN LAST. Every put() commits individually, so there
  // is no transaction: magic first plus a later failure - or a brownout
  // mid-crank, which this board is specifically built to sit through - leaves
  // the next boot reading a valid magic over a partly written snapshot.
  // Calib.cpp orders its writes the same way for the same reason.
  bool ok = prefs.putFloat(kSoc, t.soc()) > 0;
  ok &= prefs.putUChar(kAnch, t.anchored() ? 1 : 0) > 0;
  // ⚠️ THE GAINS AND THEIR VERSION ONLY WHEN THEY ARE KNOWN TO BE v2 (gains_v2_).
  // While a v1 blob has no gains_v1 backup, NVS chg/dsg are its only copy and
  // gver must stay absent so the next boot migrates it: none of the three is
  // written. Learning is off (Tracker::kLearnEnabled), so nothing newer is lost.
  if (gains_v2_) {
    ok &= prefs.putBytes(kChg, g.chg, sizeof(g.chg)) == sizeof(g.chg);
    ok &= prefs.putBytes(kDsg, g.dsg, sizeof(g.dsg)) == sizeof(g.dsg);
  }
  ok &= prefs.putDouble(kTripC, t.tripChargeAs()) > 0;
  ok &= prefs.putDouble(kTripD, t.tripDischargeAs()) > 0;
  ok &= prefs.putUInt(kAt, nowEpoch) > 0;
  // 0.34.0: the anchor's provenance and the gains-blob version, before the magic.
  ok &= prefs.putUChar(kAncK, (uint8_t)t.anchorKind()) > 0;
  ok &= prefs.putUInt(kAncEp, t.anchored() ? t.anchorEpoch() : 0u) > 0;
  {
    const double r[2] = { t.refusedAs(), t.refusedSeconds() };   // 0.34.0 (B4.7)
    ok &= prefs.putBytes(kRefs, r, sizeof(r)) == sizeof(r);
  }
  if (gains_v2_) ok &= prefs.putUChar(kGver, kGainsVersion) > 0;
  if (ok) ok &= prefs.putUInt(kMagic, kMagicV1) > 0;

  if (!ok) LOG("SocStore: save FAILED - estimator state will not survive a reboot");
  // Only a save that landed moves the stamp: a failed write must not advertise
  // itself as a fresh snapshot to the app.
  if (ok) {
    // E45 F1: any snapshot that lands after forgetAnchor() carries the post-swap tracker -
    // unanchored (anch = 0, the drop itself) or anchored by a NEW rest reading, which
    // overwrites the old anchor just as well. Either way the drop is done (review R-RC).
    anchor_drop_pending_ = false;
    last_save_epoch_ = nowEpoch;
    last_saved_anchor_gen_ = t.anchorGeneration();
    last_saved_refused_s_ = t.refusedSeconds();
    last_saved_refused_flag_ = t.currentRefused();
  }
  last_save_ms_ = millis();
  last_saved_soc_ = t.soc();
  return ok;
}

/**
 * The Rin baseline on its own clock: whenever one is queued, once Store's
 * flash hold has lifted. A failed save stays dirty and is retried at most once
 * a minute, so a refusing NVS logs a line a minute, not one per 50 ms pass.
 */
static void pollRin(uint32_t now) {
  if (!rin_dirty_ || Store.flashHeld()) return;
  if (rin_try_ms_ && (now - rin_try_ms_) < 60000u) return;
  rin_try_ms_ = now;
  if (saveRin()) { rin_dirty_ = false; rin_try_ms_ = 0; }
}

/** eng_ep on the same terms as the Rin baseline: once the flash hold lifts, retried at most once a minute. */
static void pollEngine(uint32_t now) {
  if (!eng_dirty_ || Store.flashHeld()) return;
  if (eng_try_ms_ && (now - eng_try_ms_) < 60000u) return;
  eng_try_ms_ = now;
  if (prefs.putUInt(kEngEp, eng_ep_) > 0) { eng_dirty_ = false; eng_try_ms_ = 0; }
  else LOG("SocStore: eng_ep save FAILED - REST_8H after a reboot will use the older value moved later");
}

/** ocvsnap on the same terms: once the flash hold lifts, retried at most once a minute (B5.2). */
static void pollOcv(uint32_t now) {
  if (!ocv_dirty_ || Store.flashHeld()) return;
  if (ocv_try_ms_ && (now - ocv_try_ms_) < 60000u) return;
  ocv_try_ms_ = now;
  if (prefs.putBytes(kOcvSnap, ocv_q_, sizeof(ocv_q_)) == sizeof(ocv_q_)) {
    ocv_dirty_ = false; ocv_try_ms_ = 0;
    nvs_ocv_have_ = true; nvs_ocv_epoch_ = ocv_q_epoch_;
    ocv_remove_pending_ = false;   // E45 F1: the key now holds this (newer) reading, not the stale one
  }
  else LOG("SocStore: OCV snapshot save FAILED - the last reading will not survive a reboot; retrying");
}

ocvsnap::Decode ocvSnapshot(ocvsnap::Snapshot *out) {
  if (ocv_boot_dc_ == ocvsnap::Decode::Ok && out) *out = ocv_boot_;
  return ocv_boot_dc_;
}
void noteOcvReading(const ocvsnap::Snapshot &s) {
  ocvsnap::encode(s, ocv_q_); ocv_dirty_ = true; ocv_try_ms_ = 0; ocv_noted_ = true; ocv_q_epoch_ = s.epoch;
}

void forgetAnchor() {
  snap_.anchored = false;          // poll()'s never-unanchored-over-anchored guard: the anchor it protected is void
  anchor_drop_pending_ = true;
  drop_try_ms_ = 0;
}

bool forgetOcvBefore(uint32_t installedAt) {
  if (installedAt == 0u) return false;
  bool any = false;
  if (ocv_boot_dc_ == ocvsnap::Decode::Ok && ocvsnap::predatesInstall(ocv_boot_.epoch, installedAt)) {
    ocv_boot_dc_ = ocvsnap::Decode::Absent;   // pollOcvRestore drops a pending restore on this
    any = true;
  }
  if (ocv_dirty_ && ocvsnap::predatesInstall(ocv_q_epoch_, installedAt)) {
    ocv_dirty_ = false; ocv_noted_ = false; ocv_try_ms_ = 0;
    any = true;
  }
  if (nvs_ocv_have_ && ocvsnap::predatesInstall(nvs_ocv_epoch_, installedAt) && !ocv_remove_pending_) {
    ocv_remove_pending_ = true; drop_try_ms_ = 0;
    any = true;
  }
  return any;
}

/**
 * The swap's NVS writes (forgetAnchor). True when nothing is left pending - the Rin
 * baseline may then record the new date; false while the flash is held, inside the
 * retry minute, or after a failed write. Only pollRin waits on it (review R-F1).
 */
static bool pollSwapDrops(uint32_t now, const soc::Tracker &t, uint32_t nowEpoch) {
  if (!anchor_drop_pending_ && !ocv_remove_pending_) return true;
  if (Store.flashHeld()) return false;
  if (drop_try_ms_ && (now - drop_try_ms_) < 60000u) return false;
  drop_try_ms_ = now;
  if (anchor_drop_pending_ && t.anchored()) {
    // ⚠️ A NEW ANCHOR SINCE THE SWAP (review R-RC): writing anch = 0 now would zero the
    // new battery's anchor in NVS. Save the snapshot instead - it overwrites the old
    // anchor with the new one, and saveNow() clears the pending drop when it lands.
    if (!saveNow(t, nowEpoch)) LOG("SocStore: battery swap - saving the new anchor over the old FAILED; retrying");
  } else if (anchor_drop_pending_) {
    // Only anch and anc_ep: the magic stays, so the snapshot still restores its gains and
    // reboot count - unanchored. saveNow() writes the same two values from an unanchored tracker.
    if (prefs.putUChar(kAnch, 0) > 0 && prefs.putUInt(kAncEp, 0u) > 0) anchor_drop_pending_ = false;
    else LOG("SocStore: battery swap - clearing the saved anchor FAILED; the Rin baseline waits, retrying");
  }
  if (ocv_remove_pending_) {
    if (!prefs.isKey(kOcvSnap) || prefs.remove(kOcvSnap)) {
      ocv_remove_pending_ = false;
      nvs_ocv_have_ = false; nvs_ocv_epoch_ = 0;
    } else {
      LOG("SocStore: battery swap - removing the old OCV reading FAILED; the Rin baseline waits, retrying");
    }
  }
  if (anchor_drop_pending_ || ocv_remove_pending_) return false;
  drop_try_ms_ = 0;
  return true;
}

void noteEngineEpoch(uint32_t epoch) { eng_ep_ = epoch; eng_dirty_ = true; eng_try_ms_ = 0; }
uint32_t engineEpoch() { return snap_.engineEpoch; }

void poll(const soc::Tracker &t, uint32_t nowEpoch) {
  if (!open_) return;
  const uint32_t now = millis();

  // E45 F1: a swap's anchor drop and stale-reading removal land BEFORE the Rin baseline
  // that records the new date (see forgetAnchor). ⚠️ ONLY THE Rin BASELINE WAITS (review
  // R-F1): blocking every write froze eng_ep, ocvsnap and the SOC snapshot behind one
  // stuck key until a reboot, which re-detects the swap and blocks again. The SOC
  // snapshot save writes anch = 0 from the unanchored tracker too (saveNow clears the
  // pending drop when it lands), and a newer ocvsnap write replaces the stale one.
  const bool dropsDone = pollSwapDrops(now, t, nowEpoch);

  // Ahead of the SOC guards below: the Rin baseline does not depend on the anchor.
  if (dropsDone) pollRin(now);
  pollEngine(now);
  pollOcv(now);   // B5.2: the last OCV reading, whatever the counter's state

  // WARNING: NEVER WRITE AN UNANCHORED STATE OVER AN ANCHORED SNAPSHOT.
  // On a fresh boot last_save_ms_ is 0 and last_saved_soc_ is NAN, so BOTH
  // guards below were skipped and saveNow() ran on the first pass of every
  // boot - committing the just-booted, unanchored state over the good one
  // before applyTo had any chance to use it. The anchor is the one thing here
  // that cannot be recreated on demand: it needs the car to sit still for an
  // hour. Losing the number costs ten minutes of counting; losing the anchor
  // costs a night in the driveway.
  if (!t.anchored() && restored_ && snap_.anchored) return;

  // ⚠️ NOT WHILE STORE HOLDS FLASH. Store::poll's rows and the clock floor
  // already stand down while a crank is plausible (KeyOn/Cranking, W2-011);
  // this writer did not, so the ten-minute save could commit NVS - a page
  // erase when the page fills - with the starter about to engage. Return
  // WITHOUT touching last_save_ms_: the cadence stays elapsed, so the first
  // pass after the hold releases saves. The explicit saveNow() after learn()
  // is not this path and is not gated.
  if (Store.flashHeld()) return;

  // ⚠️ THE PASS THAT FIRST SETS CURRENT_REFUSED SAVES AT ONCE (B4.7 review round 2). The bit says "the
  // count has holes since the anchor"; the app reads it clear as "nothing refused". A refusal at rest (a
  // rail while parked - 2026-10-18's rows sat inside a boot burst on a board that resets) does not move
  // the SOC, so neither the ten-minute cadence nor the 0.1 % rule would ever write it, and a reboot
  // restored refs = 0. This edge happens at most once per anchor (a new anchor clears the refusals), so
  // it costs nothing against the wear budget; it still waits for the flash hold above, and a save that
  // failed is retried at most once a minute (kRefusedRetryMs), not on every pass.
  if (t.currentRefused() && !last_saved_refused_flag_
      && (!last_save_ms_ || (now - last_save_ms_) >= kRefusedRetryMs)) {
    saveNow(t, nowEpoch);
    return;
  }

  if (last_save_ms_ && (now - last_save_ms_) < kSaveIntervalMs) return;

  // ⚠️ ONLY WHEN IT HAS ACTUALLY MOVED. A parked car sits at the same state of
  // charge for days; rewriting the identical value every ten minutes spends
  // the wear budget on nothing. 0.1% is below anything the app displays, so a
  // skipped write cannot lose a visible change.
  // A new anchor (0.34.0) is a change worth a write even at the same percentage, and so is more refused
  // time (B4.7: refs keeps the amp-seconds and seconds the count is missing; while a rail persists this
  // is at most one write per kSaveIntervalMs, the cadence the budget above already allows).
  if (isfinite(last_saved_soc_) && fabsf(t.soc() - last_saved_soc_) < 0.1f
      && t.anchorGeneration() == last_saved_anchor_gen_
      && t.refusedSeconds() == last_saved_refused_s_) {
    last_save_ms_ = now;      // re-arm, so this is not re-evaluated every loop
    return;
  }
  saveNow(t, nowEpoch);
}

bool clear() {
  if (!open_) return false;
  // ⚠️ UN-BACKED-UP v1 GAINS ARE BACKED UP FIRST, OR NOTHING IS CLEARED (B2.6
  // review, C28). While gains_v2_ is false the boot's gains_v1 copy failed, so
  // NVS chg/dsg are the ONLY copy of the learned v1 gains. Putting chg/dsg back
  // after the wipe would not save them: with no magic the next boot treats
  // chg/dsg as a torn first save and writes the seeds over them as v2. So the
  // copy into gains_v1 is tried here, exactly as begin() does it (raw bytes,
  // only into an empty key), and a clear that cannot make it refuses.
  if (!gains_v2_ && !prefs.isKey(kGainsV1)) {
    const bool hc = prefs.isKey(kChg), hd = prefs.isKey(kDsg);
    if (hc || hd) {
      uint8_t raw[32];
      memset(raw, 0xFF, sizeof(raw));
      if (hc) prefs.getBytes(kChg, raw, 16);
      if (hd) prefs.getBytes(kDsg, raw + 16, 16);
      if (prefs.putBytes(kGainsV1, raw, sizeof(raw)) != sizeof(raw)) {
        LOG("SocStore: clear REFUSED - the v1 gains are not backed up and the gains_v1 write failed; nothing cleared");
        return false;
      }
    }
  }
  // C28: gains_v1 is kept for ever, so a bench clear NEVER TOUCHES IT. gains_v2_
  // is left as it is: the tracker may still hold the v1 gains in RAM, and the
  // next save must not label them v2. (After this clear such a save writes no
  // chg/dsg/gver; the next boot finds none and writes the seeds as v2, with the
  // v1 values safe in gains_v1.)
  //
  // ⚠️ KEY BY KEY, MAGIC FIRST - NOT prefs.clear() (B2.6 review notes, B3.6).
  // clear() then a put of gains_v1 left a power-cut window between the two in
  // which the only backup of the learned v1 gains was gone. Each remove commits
  // on its own, so the order is the protection: the magic goes first (a cut
  // after it leaves "no snapshot", which begin() already treats as a fresh
  // board), and gains_v1 is never in the list. rinr goes before the other Rin
  // keys, so a cut mid-way leaves "no baseline" rather than a half-cleared one.
  // A magic that will not go refuses the clear with nothing removed.
  static const char *const kClearKeys[] = {
    kMagic, kSoc, kAnch, kChg, kDsg, kTripC, kTripD, kAt, kAncK, kAncEp, kGver, kBoots,
    kRinR, kRinSeq, kRinAt, kRinCca, kRinJump, kRinInst, kRinClr,
    kRinT, kRinN, kRinNew,   // 0.40.0
    kRefs, kEngEp,   // 0.34.0 (B4.7)
    kOcvSnap,        // 0.34.0 (B5.2)
  };
  bool ok = true;
  for (const char *k : kClearKeys) {
    if (!prefs.isKey(k)) continue;           // ESP32 remove() of an absent key returns false
    const bool gone = prefs.remove(k);
    if (!gone && k == kMagic) {
      LOG("SocStore: clear REFUSED - the snapshot magic could not be removed; nothing cleared");
      return false;
    }
    ok &= gone;
  }
  restored_ = false;
  snap_ = Snapshot{};
  rin_ = rintrend::Baseline{};
  rin_stored_finite_ = false;
  rin_clear_pending_ = false;
  rin_dirty_ = false;
  rin_try_ms_ = 0;
  eng_ep_ = 0; eng_dirty_ = false; eng_try_ms_ = 0;
  ocv_boot_dc_ = ocvsnap::Decode::Absent; ocv_dirty_ = false; ocv_try_ms_ = 0; ocv_noted_ = false;
  nvs_ocv_have_ = false; nvs_ocv_epoch_ = 0; ocv_q_epoch_ = 0;
  anchor_drop_pending_ = false; ocv_remove_pending_ = false; drop_try_ms_ = 0;
  last_saved_soc_ = NAN;
  last_save_epoch_ = 0;
  last_saved_anchor_gen_ = 0;
  last_saved_refused_s_ = 0.0;
  last_saved_refused_flag_ = false;
  return ok;
}

void printStatus(uint32_t nowEpoch) {
  LOG("SocStore: open", open_, "restored", restored_, "boots", snap_.reboots);
  if (restored_) {
    const int32_t age = restoredAgeSeconds(nowEpoch);
    LOG("  soc", snap_.soc, "% anchored", snap_.anchored,
        "age", age, "s (max", kMaxRestoreAgeS, ")");
    LOG("  gains chg", snap_.gains.chg[0], snap_.gains.chg[1],
        snap_.gains.chg[2], snap_.gains.chg[3]);
    LOG("  gains dsg", snap_.gains.dsg[0], snap_.gains.dsg[1],
        snap_.gains.dsg[2], snap_.gains.dsg[3]);
    LOG("  gains blob version at boot", snap_.gainsVersion,
        snap_.gainsReset ? "(v1: reset to the seeds this boot)"
        : snap_.gainsVersion < kGainsVersion ? "(v1 KEPT: the gains_v1 backup failed - not reset, retried next boot)"
        : "");
    LOG("  restored anchor kind", snap_.anchorKind, "(0 none, 1 65-min, 2 12h) at epoch",
        snap_.anchorEpoch, "- reported on the wire as restored");
    LOG("  restored guard refusals since that anchor", snap_.refusedAs, "As over", snap_.refusedS, "s");
  }
  if (!open_) return;
  if (ocv_boot_dc_ == ocvsnap::Decode::Ok)
    LOG("  last OCV at boot (ocvsnap):", ocv_boot_.volts, "V method", ocv_boot_.method, "epoch", ocv_boot_.epoch,
        "rested", ocv_boot_.restedS, "s, V0-V2", ocv_boot_.v0, ocv_boot_.v1, ocv_boot_.v2,
        ocv_boot_.unanchored ? "(did not anchor)" : "(anchored)",
        ocv_boot_.stampSynced ? "stamped on a synced clock" : "stamped on an UNSYNCED clock",
        ocv_dirty_ ? "- newer reading queued" : "");
  else
    LOG("  last OCV at boot (ocvsnap):", ocvsnap::decodeName(ocv_boot_dc_), ocv_dirty_ ? "- newer reading queued" : "");
  // ⚠️ "AT BOOT" IS THE PREVIOUS BOOT'S READING. ocv_boot_ is decoded once in
  // begin() and never moves, so after this boot's own 65-minute reading the
  // line above still names the older one. This line names the reading THIS
  // boot queued - the one a reboot will restore - so an operator checking the
  // restore notes it here before rebooting (B5.2 review round 2).
  if (ocv_noted_) {
    ocvsnap::Snapshot q;
    if (ocvsnap::decode(ocv_q_, sizeof(ocv_q_), &q) == ocvsnap::Decode::Ok)
      LOG("  newest OCV this boot:", q.volts, "V method", q.method, "epoch", q.epoch,
          "V0-V2", q.v0, q.v1, q.v2,
          q.stampSynced ? "stamped on a synced clock" : "stamped on an UNSYNCED clock (a reboot will refuse it)",
          ocv_dirty_ ? "- queued, not yet in NVS" : "- written to NVS");
  } else {
    LOG("  newest OCV this boot: none yet");
  }
  LOG("  engine last ran (eng_ep, NVS)", eng_ep_, eng_dirty_ ? "(newer value queued)" : "",
      "- 0 = none, 4294967295 = unknown; either way REST_8H clear until the engine runs on a synced clock");
  if (anchor_drop_pending_ || ocv_remove_pending_)
    LOG("  battery swap (E45): queued for NVS -", anchor_drop_pending_ ? "anchor cleared" : "",
        ocv_remove_pending_ ? "old OCV reading removed" : "", "(written when the flash hold lifts)");
  // C28: the learned v1 gains this firmware set aside, kept for ever.
  float b[8];
  const size_t n = prefs.isKey(kGainsV1) ? prefs.getBytes(kGainsV1, b, sizeof(b)) : 0;
  if (n == sizeof(b)) {
    LOG("  gains_v1 backup chg", b[0], b[1], b[2], b[3]);
    LOG("  gains_v1 backup dsg", b[4], b[5], b[6], b[7]);
  } else {
    LOG("  gains_v1 backup: none", n ? "(wrong size)" : "");
  }
}

}  // namespace socstore
