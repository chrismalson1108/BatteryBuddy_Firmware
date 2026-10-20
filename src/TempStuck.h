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
  // For the console only; nothing decides on these.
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
}

inline Step update(Detector& d, bool readOk, int16_t count, uint32_t nowMs, bool engineRunning) {
  Step s;
  if (!readOk) return s;   // valid = false

  if (!d.have) {
    startRun(d, count, nowMs);
    s.valid = true;
    return s;
  }

  uint32_t dt = nowMs - d.lastOkMs;   // wrap-safe for any gap under 49 days
  if (dt > kMaxCreditGapMs) dt = kMaxCreditGapMs;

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
  uint8_t  pad;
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

/** What to keep. Nothing worth keeping before the first good reading. */
inline Saved save(const Detector& d) {
  Saved v;
  v.magic       = d.have ? kSavedMagic : 0u;
  v.count       = d.count;
  v.stuck       = d.stuck ? 1 : 0;
  v.pad         = 0;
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
  if (v.stuck > 1 || v.count < -2048 || v.count > 2047) return false;   // 12-bit count
  if (v.runEngineMs > v.runMs) return false;
  d = Detector();
  d.have         = true;
  d.count        = v.count;
  d.lastOkMs     = nowMs;
  d.runMs        = v.runMs;
  d.runEngineMs  = v.runEngineMs;
  d.stuck        = v.stuck != 0;
  d.longestRunMs = v.runMs;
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

constexpr uint8_t kRegTemp = 0x00;   // P3T1755 Temp register pointer

/** One poll's worth: what the bus said, and what may be published. */
struct Reading {
  bool     readOk  = false;   // both bytes arrived
  uint16_t reg     = 0;       // the Temp register - meaningful only if readOk
  int16_t  count   = 0;       // its 12-bit count
  float    celsius = NAN;     // PUBLISHABLE value: NaN unless readOk and live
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

}  // namespace tempstuck
