// SocStore - what the estimators must not forget across a reboot.
//
// Chris: "if it restarts, then so what? If it reboots, then so what?"
//
// Today a reboot is not a nothing. soc::Tracker holds the state of charge, the
// anchored flag, eight learned coulombic-efficiency gains and the trip
// accumulators, all in RAM. A blown fuse, a battery disconnect, a brownout
// during a crank - the event this product exists to measure - or an OTA
// update throws the lot away and restarts from published defaults. The gains
// take many charge/discharge cycles to become good, so the accuracy of the
// thing the firmware measures is silently reset by updating the firmware.
//
// ⚠️ NVS, NOT LittleFS, AND THE REASON IS THE SAME ONE Store.h GIVES IN
// REVERSE. Store.h argues a LOG does not belong in NVS: it is a key-value
// config store, it is 20 KB, and a 17 KB/day log would crowd out the
// calibration and the BLE bonds. This is the opposite shape - about fifty
// bytes, rewritten on a slow cadence, and worthless if it is lost - which is
// exactly what a wear-levelled key-value store is for.
//
// ⚠️ THE SAVE CADENCE IS A WEAR BUDGET, NOT A PREFERENCE. NVS pages are rated
// for ~100k erases. Saving on every 60-second window close is 1440 writes a
// day; over a three-year install that is 1.6M, well past the rating, and the
// failure is a flash sector that stops accepting writes. Saving every ten
// minutes is 158k over the same period across a wear-levelled partition, and
// the most that can be lost is ten minutes of coulomb counting - which is
// noise against a battery that takes hours to move a percent.
//
//   - periodic: every kSaveIntervalMs, and only when SOC has actually moved -
//     and never while Store.flashHeld() (a crank is plausible); the first
//     pass after the hold releases makes the save it skipped
//   - immediate: after learn(), because a learned gain is expensive to
//     re-acquire and rare enough that the write costs nothing (learn() is off
//     since 0.34.0 - Tracker::kLearnEnabled - so today this never happens)
//   - a NEW ANCHOR (0.34.0) also makes the next periodic save due even when the
//     percentage did not move 0.1 %, so the anchor's kind and epoch (anc_k,
//     anc_ep) reach NVS within kSaveIntervalMs; so does MORE REFUSED TIME
//     (B4.7, key refs), which a refusal at rest adds without moving the SOC
//   - at once (still not while flashHeld()): the pass on which the guard's
//     refusals first set CURRENT_REFUSED (Tracker::currentRefused()), at most
//     once per anchor; a failed save is retried at most every kRefusedRetryMs
//   - the last OCV reading (0.34.0, B5.2, key ocvsnap): once per published
//     reading (a few a day), queued and written when the flash hold lifts
//
// ⚠️ TRIP TOTALS ARE SAVED BUT NOT RESTORED, ON PURPOSE (decision D33). A
// reboot loses up to kSaveIntervalMs of integration, so a restored trip would
// be a confident wrong number; the trip restarts at the next crank instead.
// tripChg/tripDsg stay in the snapshot for the console only.

#pragma once
#include <stdint.h>
#include "Soc.h"
#include "RinTrend.h"
#include "OcvSnapshot.h"   // the last OCV reading across a reboot (0.34.0, B5.2)

namespace socstore {

/**
 * ⚠️ AN AGE, NOT JUST A VALUE. The board is unpowered while the car keeps
 * drawing its parasitic current, so a state of charge restored from a week ago
 * is a guess and one from ten minutes ago is a measurement. Restoring the
 * number without the timestamp would let the app present a stale estimate with
 * the same confidence as a live one - which on a battery monitor is the
 * failure that matters, because "83%" from last Tuesday is exactly what a flat
 * battery looks like on the morning it will not start.
 *
 * savedAtEpoch is 0 when the clock had never been set, which is itself
 * meaningful: the age cannot be computed at all, so the value is a hint only.
 */
struct Snapshot {
  float    soc = 0.0f;
  bool     anchored = false;
  /**
   * The anchor's kind and wall-clock time (0.34.0, keys anc_k / anc_ep). A
   * snapshot saved by 0.33 or earlier has neither: kind None, epoch 0, so it
   * restores with its age unknown (code 63). Used for the console and the age
   * code ONLY - a restored anchor goes out as kind 0 whatever this says (C8).
   */
  uint8_t  anchorKind = 0;     // soc::AnchorKind
  uint32_t anchorEpoch = 0;
  soc::Gains gains{};
  /** The gains-blob version NVS held at boot: 1 = no gver key (0.33 and before). */
  uint8_t  gainsVersion = 0;
  /** True when this boot reset version-1 gains to the seeds (and backed them up). */
  bool     gainsReset = false;
  double   tripChg = 0.0;
  double   tripDsg = 0.0;
  uint32_t savedAtEpoch = 0;
  uint32_t reboots = 0;        // how many times this board has come up
  /** 0.34.0 (B4.7), key refs: the current guard's refusals since the anchor (As, non-blanked s). */
  double   refusedAs = 0.0;
  double   refusedS = 0.0;
  /** 0.50.0, key unc: seconds asleep since the anchor when this was saved (soc::Tracker::uncountedS). Absent = 0. */
  uint32_t uncountedS = 0;
  /** 0.34.0 (B4.7), key eng_ep: when the engine last ran, as saved (0 = no key, 0xFFFFFFFF = unknown). Not part of the magic. */
  uint32_t engineEpoch = 0;
};

/* ---- the gains-blob version (0.34.0, decision D8, plan SOC-4) ------------ *
 * Version 1 is every blob written before 0.34.0 (no "gver" key): gains that
 * learn() moved on 65-minute anchors that read high - on 733a chg[3] went
 * 0.880 -> 0.848, an artefact. Version 2 is written by 0.34.0, which no longer
 * learns. Loading a version below 2 puts the seeds back, writes them, and
 * KEEPS the discarded values: they are copied to NVS key "gains_v1" (chg[4]
 * then dsg[4], 32 bytes) before anything is overwritten, only if that key is
 * empty, so a power cut part-way can never replace the backup with seeds
 * (amendment C28: never delete data). The console's `soc` prints it.
 *
 * ⚠️ IF THE gains_v1 WRITE FAILS, NOTHING IS MIGRATED THIS BOOT: the v1 gains
 * stay in use, and no save writes chg, dsg or gver until a boot has backed
 * them up - so the next boot sees the same v1 blob and retries. (saveNow()
 * used to write gver = 2 regardless, which would have labelled the un-backed-
 * up v1 gains v2 for ever.) The console's `soc` says "v1 KEPT" meanwhile.
 * ------------------------------------------------------------------------- */
constexpr uint8_t kGainsVersion = 2;

/** The gains a stored blob of `storedVersion` loads as: kept from v2, the seeds below it. */
struct GainsLoad {
  soc::Gains gains;
  bool reset;
};
inline GainsLoad migrateGains(uint8_t storedVersion, const soc::Gains &stored) {
  GainsLoad r;
  r.reset = storedVersion < kGainsVersion;
  r.gains = r.reset ? soc::Gains{} : stored;
  return r;
}

/** Opens NVS and loads whatever is there. Safe to call before the clock is set. */
void begin();
/**
 * A sleep cycle is ONE restart in the count the app reads, however many timed
 * wakes it has (0.48.0, SleepAuto.h). countSleep(): as it begins, one more.
 * skipBootCount(): before begin(), on each of its wakes, no more.
 * ⚠️ ONE, NOT NONE: the counter saw no current while the board slept, and the app
 * breaks its charge band where this count rises. Not one per wake: that is 1,440
 * "restarts" and NVS writes a day.
 */
void countSleep();
void skipBootCount();

/** True if a snapshot was found (as opposed to a virgin board). */
bool restored();

/** What was loaded. Meaningless unless restored(). */
const Snapshot& snapshot();

/**
 * Epoch of the most recent SUCCESSFUL save - this boot's latest saveNow(), or
 * the restored snapshot's stamp until one has happened. 0 = never saved with
 * a clock. This is what RawState.stateSavedAt carries.
 *
 * ⚠️ A SEPARATE VALUE, NOT snapshot().savedAtEpoch (W2-024). The wire used to
 * publish the snapshot's stamp, which is read ONCE at boot and never touched
 * again - so a board that saved its anchored SOC every ten minutes all day
 * reported state_saved_at = 0 (or hours stale) on every row. The obvious fix,
 * updating snap_ inside saveNow(), was rejected: snap_ is the BOOT-RESTORE
 * snapshot that poll()'s never-write-unanchored-over-anchored guard, applyTo()
 * and restoredAgeSeconds() all read, and rewriting it mid-run changes what
 * those guards compare against. So the last save is tracked here, alone.
 */
uint32_t lastSaveEpoch();

/**
 * How old the restored state of charge is, in seconds, or -1 when unknowable.
 *
 * Unknowable means either no snapshot, or no clock at save time, or no clock
 * now. All three are "do not present this as current", which is why they share
 * one sentinel rather than being teased apart by a caller that would only ever
 * do the same thing with each.
 */
int32_t restoredAgeSeconds(uint32_t nowEpoch);

/**
 * Apply a restored snapshot to a tracker, if it is worth applying.
 *
 * ⚠️ REFUSES STALE STATE RATHER THAN TRUSTING IT. Past kMaxRestoreAgeS the
 * coulomb count has been accumulating parasitic drain that nobody measured, so
 * the SOC is restored as UNANCHORED - the gains are still taken, because those
 * are properties of the battery rather than of the moment, and re-learning
 * them costs cycles.
 *
 * ⚠️ AN ANCHOR IT DOES RESTORE IS REPORTED AS RESTORED (C8): Tracker::
 * restoreSoc, so RawState byte 1 bit 1 is 0 even when anc_k says TrueRested.
 * anc_ep gives the age once the clock is synced; until then the age is 63.
 */
bool applyTo(soc::Tracker &t, uint32_t nowEpoch);

/** Call from loop(). Writes on the cadence described above. */
void poll(const soc::Tracker &t, uint32_t nowEpoch);

/** Write immediately - after learn(), and before a deliberate reboot. */
bool saveNow(const soc::Tracker &t, uint32_t nowEpoch);

/**
 * The internal-resistance trend baseline (RinTrend.h, audit item 17), restored
 * at begin(). r25 NaN when there is none - a virgin board, or one cleared.
 */
const rintrend::Baseline& rinBaseline();

/**
 * Queue the baseline for NVS. ⚠️ QUEUED, NOT WRITTEN: this is called from the
 * crank evaluation, seconds after the starter let go and with a re-crank
 * plausible, so the write waits in poll() for Store.flashHeld() to release -
 * the same hold the SOC save honours. Nine small keys, once per gated crank
 * and twice per re-commission (the clear, then the date adopted on the next
 * pass): nothing against the wear budget above.
 */
void noteRinBaseline(const rintrend::Baseline &b);

/**
 * When the engine last ran (crank::EngineClock, B4.7 REST_8H), for the next boot. ⚠️ QUEUED, NOT
 * WRITTEN, like the Rin baseline: poll() writes it once Store.flashHeld() releases. main.cpp queues it at
 * the end of each engine episode and at most every 10 minutes during one (crank::kPersistEveryS), so a
 * reboot loses at most that much - and EngineClock::restore moves the saved value later by that lag.
 * crank::kEngineUnknown (0xFFFFFFFF) = unknown (activity seen on an unsynced clock).
 */
void noteEngineEpoch(uint32_t epoch);
/** The eng_ep NVS held at boot (0 = no key, crank::kEngineUnknown = recorded as unknown). */
uint32_t engineEpoch();

/**
 * The last OCV reading, across a reboot (0.34.0, B5.2, OCV-12; src/OcvSnapshot.h).
 * NVS key "ocvsnap", one 44-byte blob with its own magic, version and CRC -
 * independent of the SOC snapshot's magic, like eng_ep: a reading is a
 * measurement, whatever became of the counter.
 *
 * ocvSnapshot(): what NVS held at boot, decoded; anything but Ok leaves *out
 * alone. main.cpp decides whether and when to publish it (restoreDecision) and
 * never anchors from it (C9).
 *
 * noteOcvReading(): ⚠️ QUEUED, NOT WRITTEN, like the Rin baseline and eng_ep -
 * poll() writes it once Store.flashHeld() releases, retried at most once a
 * minute. main.cpp queues every reading it publishes (each method change: the
 * 65-minute result, then the 12-hour one), a few writes a day. A newer reading
 * queued before the write lands replaces the older one; only the newest is kept.
 */
ocvsnap::Decode ocvSnapshot(ocvsnap::Snapshot *out);
void noteOcvReading(const ocvsnap::Snapshot &s);

/**
 * Forget everything. `cal reset`-style, for the bench.
 *
 * Except NVS gains_v1 (C28), which is put back. While the v1 gains are not yet
 * backed up (the boot's gains_v1 write failed), clear() first makes that copy,
 * and returns false having cleared NOTHING if it cannot: chg/dsg are then the
 * only copy of the learned values.
 */
bool clear();

void printStatus(uint32_t nowEpoch);

// Ten minutes: see the wear budget above.
constexpr uint32_t kSaveIntervalMs = 600000u;

/**
 * An anchored figure that has NOT moved is still saved again once its stamp is
 * this old (fourth review, 0.50.0).
 *
 * poll() writes only when the figure moves 0.1 %, and applyTo() refuses a
 * snapshot whose stamp is over kMaxRestoreAgeS (12 h) old. Until 0.49.0 a parked
 * car's count always moved: the rest reading, offset or real, kept it drifting.
 * With an automatic zero the rest reads 0 and the count is flat, so the last
 * save was the 12-hour anchor, and any reset a day into a park - this board
 * resets at about every app sync on some phones - found "24 h old, too stale"
 * and threw away a state of charge the board had been keeping, awake, the whole
 * time. Three hours is well inside the twelve; the write is the stamp alone
 * (NVS does not rewrite a key whose value has not changed), eight a day.
 */
constexpr uint32_t kRestampAfterS = 3u * 3600u;
inline bool restampDue(bool anchored, uint32_t nowEpoch, uint32_t savedEpoch) {
  return anchored && nowEpoch != 0u && savedEpoch != 0u && nowEpoch > savedEpoch && nowEpoch - savedEpoch >= kRestampAfterS;
}
// The CURRENT_REFUSED edge save above: at most one attempt a minute while it keeps failing.
constexpr uint32_t kRefusedRetryMs = 60000u;

// Below this, a restored SOC is close enough to carry on from. Twelve hours is
// chosen against the parasitic draw this product measures: at the 50 mA a
// healthy car pulls, twelve hours is 0.6 Ah, about 1% of a 60 Ah battery, and
// the coulomb counter's own drift over that period is larger. Past it the
// error is no longer negligible and an unanchored estimate that waits for a
// real rest is more honest than a confident wrong one.
constexpr int32_t kMaxRestoreAgeS = 12 * 3600;

/**
 * Has the saved figure gone uncounted for too long to resume (fifth review, 0.50.0)?
 * `ageS` is restoredAgeSeconds(): the gap since the save. `savedUncountedS` is the
 * time ASLEEP since its anchor that the figure already had when it was saved (the
 * snapshot's `unc`; 0 on every board that has never slept, where this is the old
 * rule exactly). The two together are what kMaxRestoreAgeS bounds.
 *
 * Why: a sleep cycle refuses a figure past 12 h asleep since its anchor
 * (SleepCycle.h, carriedSoc), but SocStore's stamp is fresh from the last full
 * wake. So after an ordinary restart the same figure came back from here - with
 * its time asleep forgotten, or after the cycle had already refused it.
 *
 * The restored tracker keeps `savedUncountedS`, NOT the sum: the gap of an
 * ordinary restart is forgiven once it has passed this test, as it always was.
 * A board that never sleeps must not have its figure aged by every reset.
 */
inline bool tooStaleToRestore(int32_t ageS, uint32_t savedUncountedS) {
  if (ageS < 0 || ageS > kMaxRestoreAgeS) return true;
  return savedUncountedS > static_cast<uint32_t>(kMaxRestoreAgeS) - static_cast<uint32_t>(ageS);
}

/**
 * Is the last save stamped AHEAD of the clock (fifth review, 0.50.0)? Then the
 * clock has been set back since - and the figure is saved again at once, with
 * the clock as it is now.
 *
 * A board that slept for days kept time on the RTC's RC oscillator. If that ran
 * fast, the first save of the wake a phone causes is stamped ahead of the truth,
 * the phone's SetTime then sets the clock back, and no boot steps it up to the
 * old floor again (ClockMath.h, floorIsStale). A restart in the next minutes -
 * an update's own restart, or the reset some phones cause at every sync - found
 * the stamp over kClockFloorSlackS in the future, "no usable age", and threw
 * the state of charge away. restampDue() above cannot help: it wants the clock
 * past the stamp. A minute is far outside what a sync's own second-rounding
 * moves the clock by, and far inside the 900 s a restore tolerates.
 */
constexpr uint32_t kStampAheadS = 60u;
inline bool stampAhead(bool anchored, uint32_t nowEpoch, uint32_t savedEpoch) {
  return anchored && nowEpoch != 0u && savedEpoch > nowEpoch && savedEpoch - nowEpoch > kStampAheadS;
}

/**
 * Did the clock STEP between two polls - either way - or get set for the first
 * time (sixth review, 0.50.0)? `prevEpoch` and `nowEpoch` are the clock at the
 * last poll and at this one (0: not set), `elapsedMs` the millis() between them.
 *
 * stampAhead() sees only a clock set BACK. A clock that ran SLOW through a sleep
 * is stepped FORWARD by the phone, and the stamp of the save just before it then
 * reads hours old: three weeks at 1 % slow is five hours. tooStaleToRestore()
 * counts that as a gap on top of the figure's time asleep, so a restart seconds
 * after the sync refused a figure that was in fact current. The step is the
 * clock's error, not the figure's age: the snapshot is stamped again at once.
 * And a figure saved while the clock had never been set carries stamp 0, "no
 * usable age", until this says the clock now exists.
 *
 * A minute, as stampAhead(): a sync's own rounding and the drift correction move
 * the clock by seconds, never by that.
 */
inline bool clockStepped(uint32_t prevEpoch, uint32_t nowEpoch, uint32_t elapsedMs) {
  if (nowEpoch == 0u) return false;      // no clock: nothing to stamp with
  if (prevEpoch == 0u) return true;      // it has just been set (or this is the boot's first poll)
  const int64_t moved = static_cast<int64_t>(nowEpoch) - static_cast<int64_t>(prevEpoch);
  const int64_t want  = static_cast<int64_t>(elapsedMs / 1000u);
  const int64_t off   = moved > want ? moved - want : want - moved;
  return off > static_cast<int64_t>(kStampAheadS);
}

}  // namespace socstore
