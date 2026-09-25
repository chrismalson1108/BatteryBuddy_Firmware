// SocStore - see the header for why this exists and how often it writes.

#include "SocStore.h"

#include <Preferences.h>
#include <math.h>
#include <Arduino.h>
#include <Log.h>

namespace socstore {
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

constexpr uint32_t kMagicV1 = 0x534F4301;    // 'SOC\1'

Preferences prefs;
bool     open_ = false;
bool     restored_ = false;
Snapshot snap_;

uint32_t last_save_ms_ = 0;
float    last_saved_soc_ = NAN;

}  // namespace

void begin() {
  if (!prefs.begin(kNs, false)) {
    LOG("SocStore: NVS would not open - estimator state will not survive a reboot");
    return;
  }
  open_ = true;

  snap_.reboots = prefs.getUInt(kBoots, 0) + 1;
  prefs.putUInt(kBoots, snap_.reboots);

  if (prefs.getUInt(kMagic, 0) != kMagicV1) {
    LOG("SocStore: no saved estimator state (boot", snap_.reboots, ")");
    return;
  }

  snap_.soc      = prefs.getFloat(kSoc, 50.0f);
  snap_.anchored = prefs.getUChar(kAnch, 0) != 0;
  snap_.tripChg  = prefs.getDouble(kTripC, 0.0);
  snap_.tripDsg  = prefs.getDouble(kTripD, 0.0);
  snap_.savedAtEpoch = prefs.getUInt(kAt, 0);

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

  restored_ = true;
  LOG("SocStore: restored SOC", snap_.soc, "% anchored", snap_.anchored,
      "saved at", snap_.savedAtEpoch, "(boot", snap_.reboots, ")");
}

bool restored() { return restored_; }
const Snapshot& snapshot() { return snap_; }

int32_t restoredAgeSeconds(uint32_t nowEpoch) {
  if (!restored_ || snap_.savedAtEpoch == 0 || nowEpoch == 0) return -1;
  if (nowEpoch < snap_.savedAtEpoch) return -1;   // clock went backwards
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
    LOG("SocStore: SOC restored without a usable age - leaving it unanchored");
    return false;
  }
  if (age > kMaxRestoreAgeS) {
    LOG("SocStore: saved SOC is", age / 3600, "h old - too stale to trust,"
        " waiting for a real rest");
    return false;
  }

  t.setSoc(snap_.soc);
  LOG("SocStore: resumed at", snap_.soc, "%, saved", age, "s ago");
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
  ok &= prefs.putBytes(kChg, g.chg, sizeof(g.chg)) == sizeof(g.chg);
  ok &= prefs.putBytes(kDsg, g.dsg, sizeof(g.dsg)) == sizeof(g.dsg);
  ok &= prefs.putDouble(kTripC, t.tripChargeAs()) > 0;
  ok &= prefs.putDouble(kTripD, t.tripDischargeAs()) > 0;
  ok &= prefs.putUInt(kAt, nowEpoch) > 0;
  if (ok) ok &= prefs.putUInt(kMagic, kMagicV1) > 0;

  if (!ok) LOG("SocStore: save FAILED - estimator state will not survive a reboot");
  last_save_ms_ = millis();
  last_saved_soc_ = t.soc();
  return ok;
}

void poll(const soc::Tracker &t, uint32_t nowEpoch) {
  if (!open_) return;
  const uint32_t now = millis();
  if (last_save_ms_ && (now - last_save_ms_) < kSaveIntervalMs) return;

  // ⚠️ ONLY WHEN IT HAS ACTUALLY MOVED. A parked car sits at the same state of
  // charge for days; rewriting the identical value every ten minutes spends
  // the wear budget on nothing. 0.1% is below anything the app displays, so a
  // skipped write cannot lose a visible change.
  if (isfinite(last_saved_soc_) && fabsf(t.soc() - last_saved_soc_) < 0.1f) {
    last_save_ms_ = now;      // re-arm, so this is not re-evaluated every loop
    return;
  }
  saveNow(t, nowEpoch);
}

bool clear() {
  if (!open_) return false;
  const bool ok = prefs.clear();
  restored_ = false;
  snap_ = Snapshot{};
  last_saved_soc_ = NAN;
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
  }
}

}  // namespace socstore
