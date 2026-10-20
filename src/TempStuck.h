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
// LATCHED UNTIL THE VALUE MOVES. Once stuck, every reading stays invalid until
// one differs by at least one LSB from the stuck value; then it is live again
// at once (a re-initialised part converting again changes within a conversion
// or two). While stuck, the caller is asked to re-initialise the part on the
// trip and every kReinitRetryMs after.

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
  bool     stuck         = false;   // latched until `count` changes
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
inline Step update(Detector& d, bool readOk, int16_t count, uint32_t nowMs, bool engineRunning) {
  Step s;
  if (!readOk) return s;   // valid = false

  if (!d.have || count != d.count) {
    if (d.stuck) { s.event = Event::Recovered; ++d.recoveries; }
    d.have          = true;
    d.count         = count;
    d.lastOkMs      = nowMs;
    d.runMs         = 0;
    d.runEngineMs   = 0;
    d.stuck         = false;
    d.sinceReinitMs = 0;
    s.valid = true;
    return s;
  }

  uint32_t dt = nowMs - d.lastOkMs;   // wrap-safe for any gap under 49 days
  if (dt > kMaxCreditGapMs) dt = kMaxCreditGapMs;
  d.lastOkMs = nowMs;
  d.runMs = satAdd(d.runMs, dt);
  if (engineRunning) d.runEngineMs = satAdd(d.runEngineMs, dt);
  if (d.runMs > d.longestRunMs) d.longestRunMs = d.runMs;

  if (!d.stuck) {
    if (d.runMs > kAnyStuckMs || d.runEngineMs > kEngineStuckMs) {
      d.stuck = true;
      ++d.trips;
      d.sinceReinitMs = 0;
      s.event  = Event::Tripped;
      s.reinit = true;
    }
  } else {
    d.sinceReinitMs = satAdd(d.sinceReinitMs, dt);
    if (d.sinceReinitMs >= kReinitRetryMs) {
      d.sinceReinitMs = 0;
      s.reinit = true;
    }
  }
  s.valid = !d.stuck;
  return s;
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
