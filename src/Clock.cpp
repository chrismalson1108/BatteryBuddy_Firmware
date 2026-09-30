#include "Clock.h"

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <sys/time.h>

#include "../lib/Log/src/Log.h"

namespace clk {
namespace {

Preferences nvs;
bool  nvs_open = false;

// Last successful phone sync, in OUR timebase and the phone's.
uint32_t last_sync_epoch = 0;   // phone's value at that moment
int64_t  last_sync_us    = 0;   // esp_timer at that moment
float    drift_ppm       = NAN;
float    correction_ppm  = 0.0f;
uint32_t last_floor_save = 0;

constexpr float kMaxCorrectionPpm = 50000.0f;   // +/-5%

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
  if (!nvs_open) { LOG("Clock: NVS unavailable - time will not survive a reboot"); return; }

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
  correction_ppm = nvs.getFloat("ppm", 0.0f);
  if (floorS && (uint32_t)(nowUs() / 1000000LL) < floorS) {
    setNowUs((int64_t)floorS * 1000000LL);
    LOG("Clock: restored floor", floorS, "- unsynced, treat stamps as approximate");
  }
}

uint32_t epochNow() {
  const int64_t us = nowUs();
  // Below the 2020 epoch means the RTC has never been set at all; 0 is the
  // contract's "no time sync" sentinel and must not be a plausible-looking
  // 1970 date that the app would happily render.
  if (us < 1577836800LL * 1000000LL) return 0;

  if (last_sync_us && correction_ppm != 0.0f) {
    const int64_t elapsed = us - last_sync_us;
    return (uint32_t)((us + (int64_t)(elapsed * (double)correction_ppm / 1e6)) / 1000000LL);
  }
  return (uint32_t)(us / 1000000LL);
}

void syncFromPhone(uint32_t phoneEpoch) {
  if (phoneEpoch < 1577836800u) {               // before 2020 - not a real clock
    LOG("Clock: refusing implausible time", phoneEpoch);
    return;
  }
  const uint32_t ours = epochNow();

  // Second and later syncs can measure how far we drifted in between.
  if (last_sync_epoch && ours) {
    const int32_t elapsed = (int32_t)(phoneEpoch - last_sync_epoch);
    if (elapsed > 300) {                        // under 5 min is all quantisation
      const int32_t err = (int32_t)(ours - phoneEpoch);
      drift_ppm = (float)err / (float)elapsed * 1e6f;
      // Accumulate rather than replace: each sync refines the same oscillator.
      float next = correction_ppm - drift_ppm;
      if (next >  kMaxCorrectionPpm) next =  kMaxCorrectionPpm;
      if (next < -kMaxCorrectionPpm) next = -kMaxCorrectionPpm;
      correction_ppm = next;
      if (nvs_open) nvs.putFloat("ppm", correction_ppm);
      LOG("Clock: drift", drift_ppm, "ppm over", elapsed, "s; correction now", correction_ppm);
    }
  }

  setNowUs((int64_t)phoneEpoch * 1000000LL);
  last_sync_epoch = phoneEpoch;
  last_sync_us    = nowUs();
  if (nvs_open) { nvs.putUInt("floor", phoneEpoch); last_floor_save = phoneEpoch; }
  LOG("Clock: synced to", phoneEpoch);
}

void saveFloor(uint32_t epoch) {
  if (!nvs_open || !epoch) return;
  if (epoch <= last_floor_save) return;      // monotonic - see the header
  nvs.putUInt("floor", epoch);
  last_floor_save = epoch;
}

uint32_t secondsSinceSync() {
  if (!last_sync_epoch) return UINT32_MAX;
  const uint32_t now = epochNow();
  return (now > last_sync_epoch) ? (now - last_sync_epoch) : 0;
}

float driftPpm()      { return drift_ppm; }
float correctionPpm() { return correction_ppm; }

Confidence confidence() {
  if (!synced() || !last_sync_epoch) return Confidence::Never;
  const uint32_t age = secondsSinceSync();
  if (age < 3600u)  return Confidence::Fresh;
  if (age < 86400u) return Confidence::Good;
  return Confidence::Stale;
}

}  // namespace clk
