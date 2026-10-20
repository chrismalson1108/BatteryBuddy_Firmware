// Is the temperature sensor still measuring, or repeating itself?
//
// PURE, NO ARDUINO, so test/tempstuck_vectors.cpp can drive it on a host.
// TempSense::poll() feeds it every reading (about 1 Hz) and publishes a
// temperature only while it says the reading is live.
//
// WARNING: A SENSOR THAT ACKS AND REPEATS ITSELF LOOKED HEALTHY FOR 55 HOURS.
// Board 441d644f733a (2026-10-20 data review, production data): from
// 2026-10-18 11:08Z the P3T1755 returned exactly 19.625 C (raw 0x13A0) for
// more than 55 h - about 11,000 samples, over 1,000 of them with the engine
// running - and every one went out as a valid temperature, crank records
// flagged TEMP_VALID. Lead-up: 44 failed reads from 10:54 to 11:08 and one
// spurious 41.25 C, then the freeze; no reboot since. Nothing caught it
// because poll() kept any value read after a successful ping, configure()
// wrote no registers, and the crank path accepted any finite -45..130 C.
// Two candidate mechanisms, neither proven: (a) the part stopped converting
// (shutdown bit, or an internal fault) and its Temp register froze; (b) the
// library's read_r16 returned an uninitialised stack buffer on a failed data
// phase (I2cRegs.h - fixed there regardless). This detector catches (a) and
// anything else that freezes the value; the checked read turns (b) into NaN.
//
// THE THRESHOLDS, FROM THAT BOARD'S OWN HISTORY BEFORE THE FREEZE: the longest
// natural run of one identical 12-bit value (0.0625 C) was 16 minutes, and
// 70 s while charging. A running engine heats the bay within minutes, so:
//
//   kEngineStuckMs  30 min of engine-running time with no change  ~26x the 70 s
//   kAnyStuckMs      3 h of any time with no change               ~11x the 16 min
//
// Both are deliberately loose: a false trip costs a temperature reported as
// "none" until the next 1-LSB change and one harmless register write; a missed
// freeze costs a temperature-normalised health figure that is silently wrong.
//
// ONLY TIME WE WATCHED COUNTS. The run accrues the interval between two
// successful reads, capped at kMaxCreditGapMs, so a sensor that was offline
// for hours and returns the value it last had is not called stuck on its
// first reading back - it has to hold that value under observation.
//
// LATCHED UNTIL THE VALUE MOVES - AND KEEPS MOVING. Once stuck, every reading
// stays invalid until kRecoverReads CONSECUTIVE good readings all differ from
// the stuck value; then it is live again (a re-initialised part converting
// again gets there in a few seconds). One stray value is not a recovery: the
// field lead-up had a spurious 41.25 C, and a frozen register that glitches
// once and returns would otherwise be published as live for another 30 min
// or 3 h every time it glitched. While stuck, the caller is asked to
// re-initialise the part on the trip and every kReinitRetryMs after.
//
// IT SURVIVES A RESET. An ESP32 reset does not power-cycle the sensor, and
// this board has reset after app syncs (docs/RESET_INVESTIGATION_2026-10-01.md);
// a detector that started from zero at every boot would never reach 30 min on
// a board that resets more often than that. TempSense keeps a Saved copy in
// RTC slow memory, which a panic, a watchdog or a brownout reset leave intact
// and a power-on randomises - hence the magic and the check. A power-on also
// power-cycles the sensor, so starting fresh then is right. The reboot gap
// itself is not credited.
//
// ALSO NOT HELD FOR EVER BY THE ESTIMATORS. estimatorTemp() lets loop() ride
// out a few failed reads on the last live value, but not a sensor whose reads
// keep failing (mechanism (b) after the I2cRegs.h fix) - that goes to NaN
// after kEstimatorHoldMs, as a stuck one does at once.
//
// 0.34.0 (TEM-3): ONE GARBAGE TRANSFER NO LONGER REACHES WHOEVER READ IT.
// Five consumers used to read the temperature at five different moments (the
// cached 1 Hz value, a fresh blocking read in the crank, each log row, each
// telemetry push, the zero stamp), so the field's single 41.25 C landed in
// whichever one happened to read then. Now poll() is the only reader and
// publishes the MEDIAN OF THE LAST 3 GOOD COUNTS (Filter, below), and every
// consumer takes that one value. A count more than kSpikeC from both of the two
// counts before it is a GLITCH for the detector: it neither extends nor ends a
// run, and it is not a step towards recovery. And poll() reads Conf back on its
// first pass and every kConfCheckMs after (configure()'s boot look trips on
// SD = 1 too: tripConfAtBoot); a part that has shut down (SD = 1) or lost the configuration
// last written is held stuck at once (Reason::Conf), re-initialised, and must
// then move off its value kRecoverReads times like any other stuck reading.

#pragma once
#include <math.h>
#include <stdint.h>

#include "CarState.h"
#include "I2cRegs.h"

namespace tempstuck {

constexpr uint32_t kEngineStuckMs  = 30UL * 60UL * 1000UL;         // 30 min, engine running
constexpr uint32_t kAnyStuckMs     = 3UL * 60UL * 60UL * 1000UL;   // 3 h, any state
constexpr uint32_t kMaxCreditGapMs = 60UL * 1000UL;                // longest gap credited as "watched"
constexpr uint32_t kReinitRetryMs  = 10UL * 60UL * 1000UL;         // re-init cadence while stuck
constexpr uint8_t  kRecoverReads   = 3;                            // consecutive moved readings to un-stick
constexpr uint32_t kEstimatorHoldMs = 60UL * 1000UL;               // estimators ride out failed reads this long

/**
 * "Engine running" is the wire's definition (car::telemetryFlags'
 * ENGINE_RUNNING): Cranking, Charging and RunningNotCharging. Unknown - the
 * first seconds after boot - is not, so only the 3 h rule applies then.
 */
inline bool engineRunning(car::State s) {
  return (car::telemetryFlags(s) & car::kTfEngineRunning) != 0;
}

/** The P3T1755 Temp register is 12-bit two's complement, left-justified. */
inline int16_t countFromReg(uint16_t reg) { return static_cast<int16_t>(static_cast<int16_t>(reg) / 16); }
inline float celsiusFromReg(uint16_t reg) { return static_cast<int16_t>(reg) / 256.0f; }

enum class Event : uint8_t { None = 0, Tripped = 1, Recovered = 2 };

/**
 * Why the reading is held stuck - the console's `temp` prints it. The values
 * are stored in Saved::reason across a reset: append only.
 */
enum class Reason : uint8_t {
  None      = 0,   // not stuck
  Engine30  = 1,   // one value for > kEngineStuckMs of engine running
  Any3h     = 2,   // one value for > kAnyStuckMs at any time
  Conf      = 3,   // Conf read back with SD = 1, or not what was last written
};
inline const char* reasonName(Reason r) {
  switch (r) {
    case Reason::Engine30: return "engine-30min";
    case Reason::Any3h:    return "any-3h";
    case Reason::Conf:     return "conf";
    default:               return "none";
  }
}

struct Step {
  bool  valid  = false;         // the reading may be published
  Event event  = Event::None;   // an edge, for the log
  bool  reinit = false;         // re-initialise the sensor now
};

struct Detector {
  bool     have          = false;   // a good reading has been seen this boot
  int16_t  count         = 0;       // its 12-bit count
  uint32_t lastOkMs      = 0;       // clock of the previous good reading
  uint32_t runMs         = 0;       // watched time `count` has held (saturating)
  uint32_t runEngineMs   = 0;       // ...of which with the engine running
  bool     stuck         = false;   // latched until kRecoverReads readings move off `count`
  uint8_t  recoverStreak = 0;       // consecutive good readings != count while stuck
  uint32_t sinceReinitMs = 0;       // watched time since the last re-init request
  Reason   reason        = Reason::None;   // why `stuck` (None while live)
  // For the console only; nothing decides on these.
  uint32_t glitches      = 0;       // counts ignored as glitches (0.34.0)
  uint32_t trips         = 0;
  uint32_t recoveries    = 0;
  uint32_t longestRunMs  = 0;
};

inline uint32_t satAdd(uint32_t a, uint32_t b) { return (a > UINT32_MAX - b) ? UINT32_MAX : a + b; }

/**
 * Feed one poll. `readOk` false means the bus transfer failed: that reading is
 * never valid - not the last good one, not a buffer's leftovers - and it
 * neither ends nor extends the run.
 */
/** A new run of `count`, live, starting now. */
inline void startRun(Detector& d, int16_t count, uint32_t nowMs) {
  d.have          = true;
  d.count         = count;
  d.lastOkMs      = nowMs;
  d.runMs         = 0;
  d.runEngineMs   = 0;
  d.stuck         = false;
  d.recoverStreak = 0;
  d.sinceReinitMs = 0;
  d.reason        = Reason::None;
}

/**
 * `glitch` (0.34.0, from Filter::isGlitch): this good read is more than
 * kSpikeC from both reads before it. It NEITHER EXTENDS NOR ENDS a run - no
 * time is credited, the run's value is kept, and while stuck it never counts
 * towards recovery. Without it, a frozen register that glitched once every few
 * minutes would restart its run each time and never trip, and one spurious
 * transfer would be a step out of a stuck latch.
 *
 * While stuck, a read EQUAL to the stuck value always resets the recovery
 * streak, glitch-flagged or not - the 0.33.0 rule ("back on the stuck value:
 * that was a glitch, not a recovery"). Otherwise pairs of identical garbage
 * between single frozen reads (A, A, F, A, A, F...) would make every frozen
 * read a glitch, the streak would climb on the garbage, and the latch would
 * release onto a value 0.33.0 withheld. With this rule the set of sequences
 * that recover is a subset of 0.33.0's.
 */
inline Step update(Detector& d, bool readOk, int16_t count, uint32_t nowMs, bool engineRunning,
                   bool glitch = false) {
  Step s;
  if (!readOk) return s;   // valid = false

  if (!d.have) {
    startRun(d, count, nowMs);
    s.valid = true;
    return s;
  }

  uint32_t dt = nowMs - d.lastOkMs;   // wrap-safe for any gap under 49 days
  if (dt > kMaxCreditGapMs) dt = kMaxCreditGapMs;

  if (glitch) {
    ++d.glitches;
    d.lastOkMs = nowMs;      // the interval is consumed, not credited
    if (d.stuck && count == d.count) d.recoverStreak = 0;   // back on the stuck value: never a recovery
    s.valid = !d.stuck;      // the sensor is live; the caller publishes the window's median, which
                             // IS this count when the read before it was bad on the same side
                             // (the filter note below; pinned in test/tempstuck_vectors.cpp)
    return s;
  }

  if (d.stuck) {
    if (count != d.count) {
      if (++d.recoverStreak >= kRecoverReads) {
        startRun(d, count, nowMs);
        ++d.recoveries;
        s.event = Event::Recovered;
        s.valid = true;
        return s;
      }
    } else {
      d.recoverStreak = 0;   // back on the stuck value: that was a glitch, not a recovery
      d.runMs = satAdd(d.runMs, dt);
      if (engineRunning) d.runEngineMs = satAdd(d.runEngineMs, dt);
      if (d.runMs > d.longestRunMs) d.longestRunMs = d.runMs;
    }
    d.lastOkMs = nowMs;
    d.sinceReinitMs = satAdd(d.sinceReinitMs, dt);
    if (d.sinceReinitMs >= kReinitRetryMs) {
      d.sinceReinitMs = 0;
      s.reinit = true;
    }
    return s;   // still withheld
  }

  if (count != d.count) {
    startRun(d, count, nowMs);
    s.valid = true;
    return s;
  }

  d.lastOkMs = nowMs;
  d.runMs = satAdd(d.runMs, dt);
  if (engineRunning) d.runEngineMs = satAdd(d.runEngineMs, dt);
  if (d.runMs > d.longestRunMs) d.longestRunMs = d.runMs;

  if (d.runMs > kAnyStuckMs || d.runEngineMs > kEngineStuckMs) {
    d.stuck = true;
    d.reason = (d.runEngineMs > kEngineStuckMs) ? Reason::Engine30 : Reason::Any3h;
    d.recoverStreak = 0;
    d.sinceReinitMs = 0;
    ++d.trips;
    s.event  = Event::Tripped;
    s.reinit = true;
    return s;   // this reading is the first one withheld
  }
  s.valid = true;
  return s;
}

/** A count no 12-bit P3T1755 reading can be: "no value to move off yet". */
constexpr int16_t kNoCount = INT16_MIN;

/**
 * The part failed its Conf check (p3t1755::configOk, every kConfCheckMs): held
 * stuck AT ONCE, reason Conf, and - like any stuck reading - live again only
 * after kRecoverReads consecutive non-glitch reads that differ from the value
 * it was holding. With no reading yet this boot there is no value to hold, so
 * the run is kNoCount, which every real count moves off. Already stuck: the
 * streak restarts (the moved reads must come after this re-init) and the
 * original reason is kept. True for a new trip.
 */
inline bool tripConf(Detector& d, uint32_t nowMs) {
  d.recoverStreak = 0;
  d.sinceReinitMs = 0;
  if (d.stuck) return false;
  if (!d.have) {
    d.have        = true;
    d.count       = kNoCount;
    d.lastOkMs    = nowMs;
    d.runMs       = 0;
    d.runEngineMs = 0;
  }
  d.stuck  = true;
  d.reason = Reason::Conf;
  ++d.trips;
  return true;
}

/**
 * configure()'s boot look found Conf with SD = 1 (round-3 review). The boot
 * read IS a Conf check, so the runtime rule applies at once: held stuck,
 * reason Conf (tripConf), after restore() so a latch carried over a reset is
 * kept and only its recovery streak restarts.
 *
 * And when the restart write FAILED (`restarted` false) the part is still not
 * converting, so the Temp register it holds now is the frozen value. That
 * becomes the value the latch must see moved off kRecoverReads times - not
 * kNoCount, which a frozen register moves off on its first read, nor a value
 * restored from before the reset, which the part may no longer hold. The run
 * restarts at 0 because it is a new value. With no Temp read (`haveFrozen`
 * false) the latch keeps whatever tripConf left. A restart that was ACKed
 * leaves the count alone: the part is converting again, and requiring 3 reads
 * off a live value could withhold a steady temperature for minutes.
 * True for a new trip.
 */
inline bool tripConfAtBoot(Detector& d, uint32_t nowMs, bool restarted, bool haveFrozen,
                           int16_t frozenCount) {
  const bool tripped = tripConf(d, nowMs);
  if (!restarted && haveFrozen && d.count != frozenCount) {
    d.count       = frozenCount;
    d.lastOkMs    = nowMs;
    d.runMs       = 0;
    d.runEngineMs = 0;
  }
  return tripped;
}

/* ---- across a reset ------------------------------------------------------ *
 * POD with a fixed layout, read back by the NEXT boot's firmware, which may be
 * a different build: append only, and change kSavedMagic if a field changes
 * meaning. RTC slow memory is random after a power-on, so the magic AND a
 * check over every field must both match before anything is believed.
 * -------------------------------------------------------------------------- */
constexpr uint32_t kSavedMagic = 0x7E3957C1u;

struct Saved {
  uint32_t magic;
  int16_t  count;
  uint8_t  stuck;
  uint8_t  reason;   // Reason, 0.34.0 (was `pad`, always 0). NOT in savedCheck, so
                     // a 0.33.0 copy still restores and 0.33.0 reads a 0.34.0 one
  uint32_t runMs;
  uint32_t runEngineMs;
  uint32_t check;
};
static_assert(sizeof(Saved) == 20, "Saved is read back by the next boot: the layout is fixed");

inline uint32_t savedCheck(const Saved& v) {
  uint32_t h = 2166136261u;   // FNV-1a over the fields, magic included
  const uint32_t w[5] = { v.magic, static_cast<uint32_t>(static_cast<uint16_t>(v.count)),
                          v.stuck, v.runMs, v.runEngineMs };
  for (int i = 0; i < 5; ++i)
    for (int b = 0; b < 4; ++b) { h ^= (w[i] >> (8 * b)) & 0xFFu; h *= 16777619u; }
  return h;
}

/**
 * What to keep. Nothing worth keeping before the first good reading - except a
 * Conf latch (tripConf), which is kept with count = kNoCount and restore()
 * accepts in exactly that shape.
 */
inline Saved save(const Detector& d) {
  Saved v;
  v.magic       = d.have ? kSavedMagic : 0u;
  v.count       = d.count;
  v.stuck       = d.stuck ? 1 : 0;
  v.reason      = d.stuck ? static_cast<uint8_t>(d.reason) : 0;
  v.runMs       = d.runMs;
  v.runEngineMs = d.runEngineMs;
  v.check       = savedCheck(v);
  return v;
}

/**
 * Seed a fresh detector from the previous boot's copy. False - and `d`
 * untouched - unless the copy is intact and plausible. The run resumes from
 * its saved length with the clock restarted at `nowMs`: the reboot gap is not
 * credited.
 */
inline bool restore(Detector& d, const Saved& v, uint32_t nowMs) {
  if (v.magic != kSavedMagic || v.check != savedCheck(v)) return false;
  // A 12-bit count - or kNoCount, which only tripConf() before the boot's first
  // good reading writes, and only as a stuck Conf latch with an empty run. Any
  // other use of it is refused. 0.33.0 refuses this copy too (its range check),
  // which costs that build the latch but never publishes anything.
  const bool confLatchNoCount = v.count == kNoCount && v.stuck == 1
      && v.reason == static_cast<uint8_t>(Reason::Conf) && v.runMs == 0 && v.runEngineMs == 0;
  if (v.stuck > 1 || ((v.count < -2048 || v.count > 2047) && !confLatchNoCount)) return false;
  if (v.runEngineMs > v.runMs) return false;
  d = Detector();
  d.have         = true;
  d.count        = v.count;
  d.lastOkMs     = nowMs;
  d.runMs        = v.runMs;
  d.runEngineMs  = v.runEngineMs;
  d.stuck        = v.stuck != 0;
  d.longestRunMs = v.runMs;
  if (d.stuck) {
    // A 0.33.0 copy has 0 here (it was padding); say which rule it must have been.
    d.reason = (v.reason >= 1 && v.reason <= 3) ? static_cast<Reason>(v.reason)
             : (v.runEngineMs > kEngineStuckMs) ? Reason::Engine30 : Reason::Any3h;
  }
  return true;
}

/**
 * The temperature loop() hands the estimators. The live value when there is
 * one; the last live value through up to kEstimatorHoldMs of failed reads
 * (one dropped transfer should not swap the capacity factor to its 25 C
 * fallback for a pass); NaN when the sensor is held stuck or its reads have
 * failed for longer - the estimators' own NaN handling then applies, rather
 * than a temperature nobody has measured for an unbounded time.
 */
inline float estimatorTemp(float held, float live, bool stuck, uint32_t msSinceLive) {
  if (isfinite(live)) return live;
  if (stuck || msSinceLive > kEstimatorHoldMs) return NAN;
  return held;
}

/* ---- one temperature for every consumer (0.34.0, TEM-3) ------------------- *
 * THE THRESHOLD, FROM THE DATA: over every valid 733a row 10-60 s apart, the
 * largest two-sided natural spike (a row above or below BOTH neighbours) is
 * 1.43 C, and at 1 Hz real changes are smaller still (the steepest heat soak,
 * +20.9 C in 18 min, is a mean +0.02 C/s; between consecutive valid rows
 * 10-60 s apart the steepest rate in the four 10-17 soaks is 0.069 C/s
 * (0.69 C in 10 s), about 1.1 counts per 1 Hz read, and the steepest anywhere
 * on 10-17 is -0.144 C/s (-1.44 C in 10 s), about 2.3 counts per read - all
 * far under kSpikeCounts = 32). The field's garbage transfer was +21.5 C.
 * MEDIAN-OF-3 NEVER INVENTS A VALUE: what it publishes is one of the counts the
 * part delivered. It removes an isolated spike, and two bad reads on opposite
 * sides of the true value; it lags a monotone ramp by one poll (1 s) and
 * passes a real step on its second reading. BUT ANY TWO CONSECUTIVE BAD READS
 * ON THE SAME SIDE OF THE TRUE VALUE ARE PUBLISHED - identical or not, and
 * even when each is flagged a glitch: the second one is the median, on its
 * own poll and, when the first real read back is a glitch against the pair,
 * on the next poll too. test/tempstuck_vectors.cpp pins a 3-read identical
 * burst and the distinct pair 41.25, 38.0 (38.0 published twice) exactly.
 * -------------------------------------------------------------------------- */
constexpr float    kSpikeC         = 2.0f;
constexpr int16_t  kSpikeCounts    = 32;      // kSpikeC on the 0.0625 C grid
static_assert(kSpikeCounts == static_cast<int16_t>(kSpikeC * 16.0f), "kSpikeCounts is kSpikeC in counts");
constexpr uint32_t kFilterMaxAgeMs = 5000UL;  // a count older than 5 poll periods leaves the window
constexpr uint32_t kStampMaxAgeMs  = 5000UL;  // a crank or a zero takes a cached value at most this old
constexpr uint32_t kConfCheckMs    = kReinitRetryMs;   // Conf read-back cadence: 10 min

inline float celsiusFromCount(int16_t count) { return count / 16.0f; }

/** The last 3 good counts, oldest first, with when each arrived. */
struct Filter {
  int16_t  count[3] = {0, 0, 0};
  uint32_t ms[3]    = {0, 0, 0};
  uint8_t  n        = 0;
};

inline int absDiff(int16_t a, int16_t b) {
  const int d = static_cast<int>(a) - static_cast<int>(b);
  return d < 0 ? -d : d;
}

/**
 * Drop counts older than kFilterMaxAgeMs: after an outage the first reading
 * back is not a median with values from minutes ago.
 */
inline void expire(Filter& f, uint32_t nowMs) {
  uint8_t drop = 0;
  while (drop < f.n && nowMs - f.ms[drop] > kFilterMaxAgeMs) ++drop;
  if (drop == 0) return;
  for (uint8_t i = drop; i < f.n; ++i) { f.count[i - drop] = f.count[i]; f.ms[i - drop] = f.ms[i]; }
  f.n = static_cast<uint8_t>(f.n - drop);
}

/**
 * More than kSpikeC from BOTH of the two counts before it - the only
 * neighbours known when it arrives. Never with fewer than two to compare.
 */
inline bool isGlitch(const Filter& f, int16_t count) {
  if (f.n < 2) return false;
  return absDiff(count, f.count[f.n - 2]) > kSpikeCounts
      && absDiff(count, f.count[f.n - 1]) > kSpikeCounts;
}

inline void push(Filter& f, int16_t count, uint32_t nowMs) {
  if (f.n == 3) {
    f.count[0] = f.count[1]; f.ms[0] = f.ms[1];
    f.count[1] = f.count[2]; f.ms[1] = f.ms[2];
    f.n = 2;
  }
  f.count[f.n] = count;
  f.ms[f.n]    = nowMs;
  ++f.n;
}

/**
 * What the window publishes: the median of 3; of 2, the newer only when they
 * agree within kSpikeC (either could be the spike otherwise); of 1, nothing -
 * a lone reading is not a median. False means publish NaN.
 */
inline bool median(const Filter& f, int16_t* out) {
  if (f.n == 3) {
    const int16_t a = f.count[0], b = f.count[1], c = f.count[2];
    *out = (a < b) ? ((b < c) ? b : (a < c ? c : a))
                   : ((a < c) ? a : (b < c ? c : b));
    return true;
  }
  if (f.n == 2 && absDiff(f.count[0], f.count[1]) <= kSpikeCounts) {
    *out = f.count[1];
    return true;
  }
  return false;
}

/**
 * May a crank record or a current zero be stamped with this cached value?
 * Finite, not held stuck, in a range a car can be in, and no older than
 * kStampMaxAgeMs - poll() runs on the loop task, and a loop held up for
 * seconds leaves cachedCelsius() holding what it last fetched.
 */
inline bool stampable(float c, bool stuck, uint32_t ageMs) {
  return isfinite(c) && !stuck && ageMs <= kStampMaxAgeMs && c > -45.0f && c < 130.0f;
}

/* ---- per part: is the sensor configured as it was told to be? ------------ *
 * Behind a per-part function because a TMP1075 swap is planned (hardware repo
 * V2-CHANGE-LIST.md:91) and its Conf register is laid out differently.
 * P3T1755 datasheet Rev 1.3, section 7.5: Conf (pointer 0x01), POR 0x28 =
 * continuous, 55 ms, fault queue 2, comparator, ALERT active low.
 *   bit 7  6  5  4  3  2   1  0
 *       OS R1 R0 F1 F0 POL TM SD
 * -------------------------------------------------------------------------- */
namespace p3t1755 {
constexpr uint8_t kConfSD   = 0x01;
constexpr uint8_t kConfTM   = 0x02;
constexpr uint8_t kConfPOL  = 0x04;
constexpr uint8_t kConfF    = 0x18;
constexpr uint8_t kConfCR   = 0x60;
constexpr uint8_t kConfOS   = 0x80;
constexpr uint8_t kConfPOR  = 0x28;
// OS is write-to-trigger, not configuration, so it is not compared.
constexpr uint8_t kConfCheckMask = kConfSD | kConfTM | kConfPOL | kConfF | kConfCR;

/**
 * Conf as read back, against the last value written (plan amendment C26: not
 * against 0x28, so a deliberate setConversionTime() is not a fault). SD = 1
 * ALONE fails it, even if SD was written: a part that is not converting holds
 * its last Temp for ever, which is exactly what a stuck reading is.
 */
inline bool configOk(uint8_t readBack, uint8_t expected) {
  if (readBack & kConfSD) return false;
  return ((readBack ^ expected) & kConfCheckMask) == 0;
}
}  // namespace p3t1755

constexpr uint8_t kRegTemp = 0x00;   // P3T1755 Temp register pointer

/** One poll's worth: what the bus said, and what may be published. */
struct Reading {
  bool     readOk  = false;   // both bytes arrived
  uint16_t reg     = 0;       // the Temp register - meaningful only if readOk
  int16_t  count   = 0;       // its 12-bit count
  bool     glitch  = false;   // Filter::isGlitch (filtered sample() only)
  float    celsius = NAN;     // PUBLISHABLE value: NaN unless readOk and live; the
                              // window's median in the filtered sample()
  Step     step;
};

/**
 * THE path TempSense::poll() takes, templated over the bus so the host suite
 * runs this exact code with a fake one: checked read, detector, and a value
 * only when both say so. A failed read yields NaN however recently a good
 * one was seen, and whatever its buffer held.
 */
template <class Bus>
Reading sample(Bus& bus, uint8_t addr, Detector& d, uint32_t nowMs, bool engineRunning) {
  Reading r;
  r.readOk  = i2creg::read16(bus, addr, kRegTemp, &r.reg);
  r.count   = countFromReg(r.reg);
  r.step    = update(d, r.readOk, r.count, nowMs, engineRunning);
  r.celsius = r.step.valid ? celsiusFromReg(r.reg) : NAN;
  return r;
}

/**
 * THE path TempSense::poll() takes since 0.34.0: the same checked read and
 * detector, with the median filter between them. A good count is judged
 * against the window (glitch or not) and then joins it; a failed read joins
 * nothing. The published value is the window's median, and only while the
 * detector says the sensor is live. The 0.33.0 overload above is the same
 * path without the filter; its vectors still pin the detector on its own.
 */
template <class Bus>
Reading sample(Bus& bus, uint8_t addr, Detector& d, Filter& f, uint32_t nowMs, bool engineRunning) {
  Reading r;
  r.readOk = i2creg::read16(bus, addr, kRegTemp, &r.reg);
  r.count  = countFromReg(r.reg);
  expire(f, nowMs);
  if (r.readOk) {
    r.glitch = isGlitch(f, r.count);
    push(f, r.count, nowMs);
  }
  r.step = update(d, r.readOk, r.count, nowMs, engineRunning, r.glitch);
  int16_t m = 0;
  r.celsius = (r.step.valid && median(f, &m)) ? celsiusFromCount(m) : NAN;
  return r;
}

constexpr uint8_t kRegConf = 0x01;   // P3T1755 Conf register pointer

/** One Conf read-back: what the bus said and what to do about it. */
struct ConfCheck {
  bool    readOk  = false;   // the byte arrived; false = counted by the caller, decides nothing
  uint8_t conf    = 0;       // meaningful only if readOk
  bool    ok      = true;    // p3t1755::configOk(conf, expected)
  bool    tripped = false;   // a NEW stuck latch (tripConf), reason Conf
  bool    reinit  = false;   // re-initialise the part now (write 0x28, wait a conversion)
};

/**
 * THE Conf read-back TempSense::poll() runs every kConfCheckMs, templated over
 * the bus like sample(). A failed read decides nothing. A Conf with SD = 1, or
 * not what was last written, holds the reading stuck at once and asks for a
 * re-init; the moved reads that end it must come after.
 */
template <class Bus>
ConfCheck checkConf(Bus& bus, uint8_t addr, uint8_t expected, Detector& d, uint32_t nowMs) {
  ConfCheck c;
  c.readOk = i2creg::read8(bus, addr, kRegConf, &c.conf);
  if (!c.readOk) return c;
  c.ok = p3t1755::configOk(c.conf, expected);
  if (c.ok) return c;
  c.tripped = tripConf(d, nowMs);
  c.reinit  = true;
  return c;
}

}  // namespace tempstuck
