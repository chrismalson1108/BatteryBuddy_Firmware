// Wall-clock time that survives sleep, and knows how much to be trusted.
//
// ⚠️ `epoch_at_boot + millis()/1000` DOES NOT SURVIVE SLEEP, AND THAT IS WHY
// THIS EXISTS. Store.cpp built every timestamp that way. millis() is uptime, so
// the moment the board starts sleeping between samples - which is the whole
// point of the power work - every stamp silently under-counts by exactly the
// time spent asleep. Nothing errors; the log just quietly compresses overnight
// into a few minutes, which is undetectable afterwards and ruins the one
// measurement that needs a long baseline: the OCV recovery windows.
//
// settimeofday/gettimeofday is the documented ESP-IDF path and is maintained
// across BOTH light and deep sleep from the RTC. Hand-rolling an RTC_DATA_ATTR
// anchor plus slept-duration accounting reimplements it with more ways to be
// wrong.
//
// ⚠️ THE WROOM-32D (AND -32E) HAS NO 32.768 kHz CRYSTAL, so the RTC runs off an internal
// RC oscillator at roughly +/-2-5% and drifts with temperature - under a car
// bonnet, a lot. That is up to ~30 minutes a day, which is useless for
// timestamping an overnight rest on its own. The phone is therefore the
// authority: every BLE connect re-syncs, the drift since the last sync is
// MEASURED rather than assumed, and a correction is applied going forward.

#pragma once
#include <stdint.h>

namespace clk {

/** How much to trust a timestamp, for the app to render honestly. */
enum class Confidence : uint8_t {
  Never   = 0,  // no sync since power-on; timestamps are 0
  Fresh   = 1,  // synced within the hour
  Good    = 2,  // within a day
  Stale   = 3,  // over a day - could be minutes out
};

/** Restore the persisted floor. Call once from setup(). */
void begin();

/**
 * Advance the persisted floor to `epoch`, if that moves it forward.
 *
 * WARNING: THE PERIODIC ADVANCE USED TO BE WRITTEN TO A KEY NOTHING READ.
 * Store::poll saved every ten minutes into "last_epoch" in this same NVS
 * namespace, while begin() has only ever restored "floor" - and "floor" is
 * written in exactly one other place, sync(), which runs only when a phone
 * connects. So on a board whose RTC was cleared (battery off, blown fuse,
 * brownout, EN reset) the clock came back at the time of the LAST BLE SYNC,
 * not the last ten-minute save, and everything sized against that advance was
 * sized against a mechanism that was not running.
 *
 * Two of those things are load-bearing. Store's own header explains that
 * `samples` is keyed on (device_id, epoch_s) with INSERT OR IGNORE, so rows
 * written at a stale clock collapse onto one another and all but the first is
 * discarded. And socstore::kClockFloorSlackS is 900 s precisely because "the
 * floor advances every ten minutes" - with the floor frozen at the last sync
 * the real gap is the whole run since then, so restoredAgeSeconds returned -1
 * and threw away a state of charge that was minutes old.
 *
 * Monotonic by construction: a floor that could move backwards would let a
 * board that sat unpowered stamp today's cranks with last month's date.
 */
void saveFloor(uint32_t epoch);

/** Seconds since the Unix epoch, or 0 if never synced. */
uint32_t epochNow();

inline bool synced() { return epochNow() != 0; }

/**
 * Accept the phone's clock. `phoneEpoch` is the phone's time NOW.
 *
 * ⚠️ NOW, NOT THE EPOCH AT BOOT. The caller used to hand this `epoch -
 * millis()/1000` through a Store method named setEpochAtBoot, and every sync
 * set the clock back by the board's uptime (W2-020). Store::syncClock(nowEpoch)
 * is the only caller and passes the SetTime payload through unchanged.
 *
 * Measures drift against our own estimate before adopting it, so the error is
 * recorded rather than silently erased - that measurement is the only evidence
 * of how far a long park can wander. An error too large to be the oscillator
 * (ClockMath.h, kStepFraction) is adopted as a step and NOT learned; a value
 * outside 2020..2100 is refused. The persisted floor moves through saveFloor()
 * so it can only advance.
 */
bool syncFromPhone(uint32_t phoneEpoch);   // true when adopted (false: refused, outside 2020..2100)

/**
 * Was the RTC this boot is running on last set by a phone's SetTime - this
 * boot, or an earlier one whose RTC a soft reset carried through?
 *
 * ⚠️ NOT THE SAME AS synced(). After a power loss begin() restores the NVS
 * floor and epochNow() reads a plausible, non-zero time that is minutes to
 * hours behind; a soft reset inside such a boot carries that same stale clock
 * through. Answered from an NVS generation count (Clock.cpp - deliberately not
 * RTC memory): begin() bumps it whenever it restores the floor, an accepted
 * syncFromPhone() records it. Store holds slow-log rows while this is false
 * (PreSync.h).
 */
bool rtcSetByPhone();

/**
 * Boots since the last accepted SetTime that started on a clock no phone set,
 * this one included (NVS "unsyncb", latched at begin()). The held log rows of
 * every one of them but the newest were lost to a reset or a power loss before
 * a phone connected. Status bytes 6-7.
 */
uint32_t unsyncedBoots();

/** Seconds since the last phone sync, or UINT32_MAX if never. */
uint32_t secondsSinceSync();

/** Measured drift at the last sync, parts per million. NaN before the second sync. */
float driftPpm();

Confidence confidence();

/**
 * Drift correction as parts per million, clamped.
 *
 * ⚠️ CLAMPED TO +/-50000 ppm (5%) ON PURPOSE. The correction is derived from
 * two clock readings, and if either is wrong - a phone with a bad clock, a sync
 * that straddles a reboot - the computed rate can be arbitrary. An unclamped
 * gain applied to every future second turns one bad sample into a clock that
 * runs backwards. 5% is already far beyond the RC oscillator's real spread.
 */
float correctionPpm();

}  // namespace clk
