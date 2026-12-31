#include "Clock.h"
#include "ClockMath.h"

#include <Arduino.h>
#include <Preferences.h>
#include <esp_system.h>
#include <math.h>
#include <string.h>
#include <sys/time.h>

#include "Crc32.h"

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

// The last sync, in RTC memory, so the wake from a deep sleep can take it back
// (ClockMath.h, SyncCarry). ⚠️ A POD, NEVER INITIALISED: the wake is a boot, and
// a constructor would wipe it before begin() read it. Random after a power-on,
// hence the magic and the CRC.
RTC_NOINIT_ATTR clockmath::SyncCarry g_sync_carry;
// This boot's sync came from before a deep sleep: not a base for drift (ClockMath.h).
bool sync_carried = false;

uint32_t carryCrc(const clockmath::SyncCarry &c) {
  return ota::crc32Update(0, reinterpret_cast<const uint8_t *>(&c), clockmath::kSyncCarryCrcBytes);
}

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

/**
 * The sync record at boot, BEFORE begin()'s floor test (clockmath::floorAhead).
 * Returns true when the sync's STATUS was taken back: only on the wake from a
 * deep sleep, and only if no other reset came between. After any other reset the
 * clock is unconfirmed until a phone syncs, as it always was - but the record is
 * kept, marked, because it still proves the clock has run since that sync, and
 * the floor test needs that (*ran, *staleFloor: clockmath::floorIsStale).
 */
bool resumeSync(bool *ran, uint32_t *staleFloor) {
  clockmath::SyncCarry c;
  memcpy(&c, &g_sync_carry, sizeof c);
  const bool intact = c.magic == clockmath::kSyncCarryMagic && c.crc == carryCrc(c);
  const bool wake = esp_reset_reason() == ESP_RST_DEEPSLEEP;
  *ran = clockmath::ranSinceSync(intact, c.epoch, c.us, nowUs());
  *staleFloor = *ran ? c.staleFloor : 0u;
  if (!*ran) {
    g_sync_carry.magic = 0;
    return false;
  }
  if (c.interrupted == 0u && clockmath::syncCarryUsable(wake, intact, c.epoch, c.us, nowUs())) {
    portENTER_CRITICAL(&g_mux);
    last_sync_epoch = c.epoch;
    last_sync_us    = c.us;
    portEXIT_CRITICAL(&g_mux);
    sync_carried = true;
    return true;
  }
  if (c.interrupted == 0u) {   // a crash, a watchdog, a restart: the status ends here, the record stays
    c.interrupted = 1u;
    c.crc = carryCrc(c);
    memcpy(&g_sync_carry, &c, sizeof c);
  }
  return false;
}

/** The carried sync no longer describes this clock: forget it, in RAM and in RTC memory. */
void dropSync() {
  portENTER_CRITICAL(&g_mux);
  last_sync_epoch = 0;
  last_sync_us    = 0;
  portEXIT_CRITICAL(&g_mux);
  sync_carried = false;
  g_sync_carry.magic = 0;
}

}  // namespace

void begin() {
  nvs_open = nvs.begin("bbclock", false);
  if (!nvs_open) {
    LOG.field("clock", "NVS unavailable - time will not survive a reboot");
    bool ran = false;
    uint32_t stale = 0;
    if (resumeSync(&ran, &stale)) LOG.field("", "the last sync was carried through the sleep -", secondsSinceSync() / 60u, "min old");
    return;
  }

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
  // ⚠️ THE CARRIED SYNC FIRST, THEN THE FLOOR (0.50.0; ClockMath.h, floorAhead). The
  // floor was saved from the corrected clock, so it is compared with the corrected
  // clock: epochNow() with the sync's base back in force. With no carried sync
  // epochNow() is the RTC itself (0 below 2020), which is what this always compared.
  bool ran = false;
  uint32_t staleFloor = 0;
  const bool resumed = resumeSync(&ran, &staleFloor);
  // A floor the last sync set the clock back below is older than that sync and wrong
  // by its own clock's error: a clock that has run since is not stepped up to it
  // (ClockMath.h, floorIsStale). It stays in NVS until real time passes it.
  const bool stale = clockmath::floorIsStale(ran, staleFloor, floorS);
  if (!stale && clockmath::floorAhead(epochNow(), floorS)) {
    // Ahead of even the corrected clock: whatever the carried sync described, it is
    // not this clock any more. Dropped for good, so no later wake corrects from it -
    // unless the sync is over 30 days old, where the correction has switched itself
    // off and the floor is only the corrected clock's last word (ClockMath.h, correctionOff).
    portENTER_CRITICAL(&g_mux);
    const int64_t base = last_sync_us;
    portEXIT_CRITICAL(&g_mux);
    if (resumed && !clockmath::correctionOff(nowUs(), base)) dropSync();
    setNowUs((int64_t)floorS * 1000000LL);
    LOG.field("clock", "restored to", Utc(floorS), "- not synced, stamps are approximate");
  } else if (!floorS && !resumed) {
    LOG.field("clock", "never set - stamps start when the app first syncs it");
  } else if (resumed) {
    LOG.field("clock", "the last sync was carried through the sleep -", secondsSinceSync() / 60u, "min old",
              stale ? "(the saved floor is older than that sync and ahead of it: not used)" : "");
  } else {
    LOG.field("clock", "carried through the reset -", Utc(epochNow()), "- unconfirmed until the app syncs",
              stale ? "(the saved floor is older than the last sync and ahead of it: not used)" : "");
  }
}

uint32_t floorBehindS() { return clockmath::floorBehindS(epochNow(), last_floor_save); }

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

void syncFromPhone(uint32_t phoneEpoch) {
  // ⚠️ phoneEpoch IS NOW. Not the epoch at boot, not now minus uptime: the
  // phone's current time, passed through unchanged from the SetTime payload.
  // W2-020 was one subtraction upstream of this line; nothing here or in
  // Store::syncClock may add or remove an uptime.
  const uint32_t ours = epochNow();
  portENTER_CRITICAL(&g_mux);
  const uint32_t lastEpoch = last_sync_epoch;
  const float    ppmBefore = correction_ppm;
  portEXIT_CRITICAL(&g_mux);

  // A sync carried through a deep sleep is no base for drift: the time since it ran
  // on the RC oscillator (ClockMath.h). This sync is then the boot's first, as on any boot.
  const clockmath::SyncDecision d =
      clockmath::decideSync(phoneEpoch, ours, clockmath::driftBaseEpoch(lastEpoch, sync_carried), ppmBefore);
  if (!d.accept) {
    LOG("Clock: refusing implausible time", phoneEpoch, "- outside 2020..2100");
    return;
  }
  // ⚠️ ONLY AN ACCEPTED SYNC IS THIS BOOT'S OWN. Cleared above the refusal, any
  // central's SetTime(0) dropped the mark while last_sync_epoch was still the carried
  // one, and the app's real sync that followed learned a sleep's RC error as drift.
  sync_carried = false;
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
  // For the wake from a deep sleep (resumeSync). Built whole and copied, the magic
  // inside the CRC: a reset part-way through fails the check instead of half-matching.
  {
    clockmath::SyncCarry c;
    memset(&c, 0, sizeof c);
    c.magic = clockmath::kSyncCarryMagic;
    c.epoch = phoneEpoch;
    c.us    = base;
    // Did this sync set the clock back below the persisted floor? Then that floor is
    // older than the sync, and no boot may step the clock up to it (floorIsStale).
    // Read BEFORE saveFloor() below, which moves the floor when the sync is past it.
    c.staleFloor = clockmath::staleFloorAtSync(phoneEpoch, last_floor_save);
    c.crc   = carryCrc(c);
    memcpy(&g_sync_carry, &c, sizeof c);
  }
  // ⚠️ THROUGH THE GUARD, NOT A DIRECT NVS WRITE OF THE FLOOR KEY (W1-034). The
  // direct write let the floor move BACKWARDS - with the uptime bug feeding it,
  // by the whole uptime on every reconnect - which is the one thing Clock.h
  // promises cannot happen. A board whose floor was once written too high by a
  // bad phone clock now refuses to come down until real time passes it; that
  // is the stated invariant, and the alternative was rows stamped into a window
  // already taken.
  saveFloor(phoneEpoch);
  LOG("Clock: synced to", phoneEpoch);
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
