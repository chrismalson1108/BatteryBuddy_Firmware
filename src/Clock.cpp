#include "Clock.h"
#include "ClockMath.h"

#include <Arduino.h>
#include <esp_attr.h>     // RTC_NOINIT_ATTR
#include <Preferences.h>
#include <math.h>
#include <sys/time.h>

#include "../lib/Log/src/Log.h"

namespace clk {
namespace {

Preferences nvs;
bool  nvs_open = false;

// Last successful phone sync, in OUR timebase and the phone's.
// ⚠️ WRITTEN ON THE BLE TASK, READ ON loopTask AND THE SAMPLER TASK, AND
// last_sync_us IS 64 BITS ON A 32-BIT CORE (W2-017). The first sync of a boot
// takes it from 0 to about 1.7e15; a reader that catches the new high word with
// the old low word computes an elapsed of order 1e15 us and, with a correction
// from NVS in force, an epoch years out - for one call, which if it is
// finishCrank's is the crank's permanent stamp. So the plain loads and stores
// of these go under g_mux: snapshot under the lock, compute outside it. The
// window is nanoseconds per connect; the lock costs the same. gettimeofday,
// settimeofday, NVS and LOG stay OUTSIDE the lock - a spinlock around a flash
// write is how a watchdog fires. clockmath::correctedEpoch also bounds the
// elapsed it will correct over, so a torn read that did get through returns
// the plain RTC rather than E + 1.6 years.
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
uint32_t last_sync_epoch = 0;   // phone's value at that moment
int64_t  last_sync_us    = 0;   // our RTC at that moment
float    drift_ppm       = NAN;
float    correction_ppm  = 0.0f;
uint32_t last_floor_save = 0;   // saveFloor's monotonic guard; seeded by begin()

// rtcSetByPhone() (0.47.0, app OPEN_WORK E45 F2). RTC_NOINIT survives a soft
// reset and holds garbage after a power-on, so the marker is a 32-bit magic,
// not a bool: a power-on's random word matching it is 1 in 4e9, and every
// power-on also takes begin()'s floor-restore or never-set branch, which
// clears it. Written only by an accepted syncFromPhone().
constexpr uint32_t kRtcPhoneMagic = 0x50484E31u;   // "PHN1"
RTC_NOINIT_ATTR uint32_t g_rtc_phone_magic;
bool g_rtc_set_by_phone = false;                   // this boot's verdict, loopTask only

int64_t nowUs() {
  timeval tv{};
  gettimeofday(&tv, nullptr);
  return (int64_t)tv.tv_sec * 1000000LL + tv.tv_usec;
}

void setNowUs(int64_t us) {
  timeval tv{};
  tv.tv_sec  = (time_t)(us / 1000000LL);
  tv.tv_usec = (suseconds_t)(us % 1000000LL);
  settimeofday(&tv, nullptr);
}

}  // namespace

void begin() {
  nvs_open = nvs.begin("bbclock", false);
  if (!nvs_open) { LOG.field("clock", "NVS unavailable - time will not survive a reboot"); return; }

  // ⚠️ A FLOOR, NOT A RESTORE. The persisted value is the newest time we are
  // SURE has already happened, so adopting it can only move the clock forward.
  // Restoring it as if it were now would make a board that sat unpowered for a
  // month timestamp today's cranks with last month's date - and those stamps
  // are what the app sorts on to find the earliest cranks for its health
  // baseline, so the oldest-looking record would be the newest measurement.
  // WARNING: THE MAX OF BOTH KEYS, FOR ONE RELEASE. Store used to save its own
  // ten-minute advance into "last_epoch" in this namespace, and begin() never
  // read it - see saveFloor() in Clock.h. Boards in the field still hold a
  // newer value there than in "floor", and dropping it would throw away the
  // only good timestamp they have. saveFloor() writes "floor" from now on, so
  // this fallback can go once every board has cycled through a release.
  const uint32_t ownFloor = nvs.getUInt("floor", 0);
  const uint32_t legacy   = nvs.getUInt("last_epoch", 0);
  const uint32_t floorS   = ownFloor > legacy ? ownFloor : legacy;
  // isKey() first: until the first phone sync there is no "ppm", and reading an
  // absent float makes the core print "[E][Preferences.cpp] ... NOT_FOUND" -
  // straight to the UART, through the middle of the boot report.
  const float ppm = nvs.isKey("ppm") ? nvs.getFloat("ppm", 0.0f) : 0.0f;
  portENTER_CRITICAL(&g_mux);
  correction_ppm = ppm;
  portEXIT_CRITICAL(&g_mux);
  // ⚠️ SEED THE MONOTONIC GUARD WITH WHAT IS ON FLASH, so it spans a reboot.
  // last_floor_save started at 0 on every boot, so the first saveFloor() of a
  // boot could write ANY non-zero value - including one below the floor just
  // restored - and the header's "never moves backwards" was a RAM-only promise.
  last_floor_save = floorS;
  if (floorS && (uint32_t)(nowUs() / 1000000LL) < floorS) {
    setNowUs((int64_t)floorS * 1000000LL);
    g_rtc_phone_magic = 0;
    LOG.field("clock", "restored to", Utc(floorS), "- not synced; log rows held until the app syncs");
  } else if (!floorS) {
    g_rtc_phone_magic = 0;
    LOG.field("clock", "never set - log rows held until the app first syncs it");
  } else if (g_rtc_phone_magic == kRtcPhoneMagic) {
    LOG.field("clock", "carried through the reset -", Utc(epochNow()), "- unconfirmed until the app syncs");
  } else {
    // A soft reset inside a boot no phone had synced: the RTC carried the
    // stale floor clock through. Held like a power loss (PreSync.h).
    LOG.field("clock", "carried a clock no phone set -", Utc(epochNow()), "- log rows held until the app syncs");
  }
  g_rtc_set_by_phone = (g_rtc_phone_magic == kRtcPhoneMagic);
}

uint32_t epochNow() {
  const int64_t us = nowUs();
  // Snapshot the base under the lock, compute outside it - see g_mux.
  portENTER_CRITICAL(&g_mux);
  const int64_t base = last_sync_us;
  const float   ppm  = correction_ppm;
  portEXIT_CRITICAL(&g_mux);
  // Below the 2020 epoch is 0, the contract's "no time sync" sentinel; the
  // correction is applied over the time since the sync, bounded (ClockMath.h).
  return clockmath::correctedEpoch(us, base, ppm);
}

bool rtcSetByPhone() { return g_rtc_set_by_phone; }

bool syncFromPhone(uint32_t phoneEpoch) {
  // ⚠️ phoneEpoch IS NOW. Not the epoch at boot, not now minus uptime: the
  // phone's current time, passed through unchanged from the SetTime payload.
  // W2-020 was one subtraction upstream of this line; nothing here or in
  // Store::syncClock may add or remove an uptime.
  const uint32_t ours = epochNow();
  portENTER_CRITICAL(&g_mux);
  const uint32_t lastEpoch = last_sync_epoch;
  const float    ppmBefore = correction_ppm;
  portEXIT_CRITICAL(&g_mux);

  const clockmath::SyncDecision d = clockmath::decideSync(phoneEpoch, ours, lastEpoch, ppmBefore);
  if (!d.accept) {
    LOG("Clock: refusing implausible time", phoneEpoch, "- outside 2020..2100");
    return false;
  }
  if (d.learnDrift) {
    portENTER_CRITICAL(&g_mux);
    drift_ppm      = d.driftPpm;
    correction_ppm = d.correctionPpm;
    portEXIT_CRITICAL(&g_mux);
    if (nvs_open) nvs.putFloat("ppm", d.correctionPpm);
    LOG("Clock: drift", d.driftPpm, "ppm over", (int32_t)(phoneEpoch - lastEpoch),
        "s; correction now", d.correctionPpm);
  } else if (d.step) {
    // A step: adopted, logged, and deliberately NOT learned - see ClockMath.h.
    // Gated on the decision's own flag: "not learned" also covers a re-sync
    // inside five minutes, which used to print "step of 0 s" here.
    LOG("Clock: step of", (int32_t)(ours - phoneEpoch), "s since the last sync - adopted,"
        " not folded into the drift correction");
  }

  setNowUs((int64_t)phoneEpoch * 1000000LL);
  const int64_t base = nowUs();
  portENTER_CRITICAL(&g_mux);
  last_sync_epoch = phoneEpoch;
  last_sync_us    = base;
  portEXIT_CRITICAL(&g_mux);
  // ⚠️ THROUGH THE GUARD, NOT A DIRECT NVS WRITE OF THE FLOOR KEY (W1-034). The
  // direct write let the floor move BACKWARDS - with the uptime bug feeding it,
  // by the whole uptime on every reconnect - which is the one thing Clock.h
  // promises cannot happen. A board whose floor was once written too high by a
  // bad phone clock now refuses to come down until real time passes it; that
  // is the stated invariant, and the alternative was rows stamped into a window
  // already taken.
  saveFloor(phoneEpoch);
  g_rtc_phone_magic = kRtcPhoneMagic;
  g_rtc_set_by_phone = true;
  LOG("Clock: synced to", phoneEpoch);
  return true;
}

void saveFloor(uint32_t epoch) {
  if (!nvs_open) return;
  if (!clockmath::floorShouldAdvance(last_floor_save, epoch)) return;   // monotonic - see the header
  nvs.putUInt("floor", epoch);
  last_floor_save = epoch;
}

uint32_t secondsSinceSync() {
  portENTER_CRITICAL(&g_mux);
  const uint32_t lastEpoch = last_sync_epoch;
  portEXIT_CRITICAL(&g_mux);
  if (!lastEpoch) return UINT32_MAX;
  const uint32_t now = epochNow();
  return (now > lastEpoch) ? (now - lastEpoch) : 0;
}

float driftPpm() {
  portENTER_CRITICAL(&g_mux);
  const float d = drift_ppm;
  portEXIT_CRITICAL(&g_mux);
  return d;
}
float correctionPpm() {
  portENTER_CRITICAL(&g_mux);
  const float c = correction_ppm;
  portEXIT_CRITICAL(&g_mux);
  return c;
}

Confidence confidence() {
  if (!synced() || secondsSinceSync() == UINT32_MAX) return Confidence::Never;
  const uint32_t age = secondsSinceSync();
  if (age < 3600u)  return Confidence::Fresh;
  if (age < 86400u) return Confidence::Good;
  return Confidence::Stale;
}

}  // namespace clk
