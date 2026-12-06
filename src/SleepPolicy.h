// SleepPolicy - the pure half of the light-sleep backbone (SleepMode.h).
//
// Two decisions, and nothing else: may the board sleep right now, and what did
// the operator type. No Arduino, no ESP-IDF, so the host suite
// (test/sleepmode_vectors.cpp) can pin both, and the header compiles as gnu++11
// like every pure header (scripts/run_host_tests.sh, step 4).
//
// ⚠️ THIS IS A BENCH TOOL, NOT THE PARKED-CAR SLEEP. It exists so the hardware
// can be measured in its lowest-power state (docs/SLEEP_BACKBONE.md). Nothing
// here decides WHEN a parked car should sleep - that is the two-day FSM, and
// it is not built. A sleep blinds the board for its whole length: no crank is
// captured, no SOC counted, no log row written. So by default the guard refuses
// every state where any of those could matter.
//
// `force` WAIVES THE CAR-STATE CHECK AND THE FLASH HOLD, NOTHING ELSE. A bench
// board is not in a car: with no shunt its current channel can read hundreds of
// amps (CLAUDE.md, 0.38.0), which the classifier calls KeyOn, and with the ADC
// offline the classifier never leaves Unknown. Either would refuse the very
// measurement this exists for. The flash hold is derived from the same car
// state and only keeps log rows in RAM, which light sleep retains. An OTA, a
// BLE transfer and a crank capture in progress are still refused: those are
// using the link or about to write the flash, whatever the car is doing.

#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "CarState.h"

namespace sleepmode {

constexpr uint32_t kDefaultSeconds = 60;    // `sleep` with no number: the one-minute measurement
constexpr uint32_t kMinSeconds     = 5;     // shorter than the flush + link drop + wake costs
constexpr uint32_t kMaxSeconds     = 3600;  // an hour: long enough to see a drift, short enough to recover from
// Time for a console reply to leave over BLE before the radio stops. The reply
// is queued by dispatch() and pumped by Ble::poll() on later passes.
constexpr uint32_t kFlushMs        = 1500;

enum class Verdict : uint8_t {
  Ok,
  CarNotParked,   // key-on, cranking, charging, running, or the classifier has not decided yet
  Cranking,       // a crank capture is in progress
  Busy,           // an OTA or a BLE bulk transfer is using the link
  FlashHeld,      // the log is being held in RAM around a key-on or crank
};

inline const char* verdictText(Verdict v) {
  switch (v) {
    case Verdict::Ok:           return "ok";
    case Verdict::CarNotParked: return "the car is not parked (key-on, cranking, charging, running or unknown)";
    case Verdict::Cranking:     return "a crank is being captured";
    case Verdict::Busy:         return "an OTA or a BLE transfer is in progress";
    case Verdict::FlashHeld:    return "the log is held around a key-on or crank";
  }
  return "unknown";
}

/**
 * May the board sleep? Pure: the caller reads the car state, the sampler's
 * crank flag, the OTA and bulk-transfer flags and the flash hold, and passes
 * them in. Order matters only for which reason is printed. `force` waives the
 * car state and the flash hold (see the header comment), never the rest.
 */
inline Verdict decide(car::State st, bool cranking, bool otaBusy, bool bulkActive, bool flashHeld,
                      bool force) {
  if (otaBusy || bulkActive) return Verdict::Busy;
  if (cranking)              return Verdict::Cranking;   // the sampler is building a record
  if (force)                 return Verdict::Ok;
  if (flashHeld)             return Verdict::FlashHeld;
  if (st == car::State::Cranking) return Verdict::Cranking;
  // Parked, with or without a load: the two states the OCV windows and the
  // rest estimators run in. Everything else is the engine or the key.
  if (st == car::State::Resting || st == car::State::ParkedActive) return Verdict::Ok;
  return Verdict::CarNotParked;
}

/**
 * One seconds token, `n` characters long: a whole number in
 * [kMinSeconds, kMaxSeconds]. A sign, a fraction, a unit or anything else is
 * refused rather than guessed at.
 */
inline bool parseSecondsN(const char* s, size_t n, uint32_t* out) {
  if (s == nullptr || n == 0 || n > 5) return false;   // 99999 is already past kMaxSeconds
  uint32_t v = 0;
  for (size_t i = 0; i < n; ++i) {
    if (s[i] < '0' || s[i] > '9') return false;
    v = v * 10u + static_cast<uint32_t>(s[i] - '0');
  }
  if (v < kMinSeconds || v > kMaxSeconds) return false;
  *out = v;
  return true;
}

/** A whole argument that is only a number. Null or empty is the default. */
inline bool parseSeconds(const char* arg, uint32_t* out) {
  if (arg == nullptr || *arg == '\0') {
    *out = kDefaultSeconds;
    return true;
  }
  return parseSecondsN(arg, strlen(arg), out);
}

struct Request {
  uint32_t seconds;
  bool     force;
};

/**
 * The console's argument: up to one number and the word `force`, in either
 * order, separated by spaces: "", "90", "force", "force 90", "90 force". A
 * repeated or unknown token is refused, and *out is left untouched.
 */
inline bool parseArgs(const char* arg, Request* out) {
  Request r;
  r.seconds = kDefaultSeconds;
  r.force   = false;
  bool haveSeconds = false;
  const char* p = arg;
  if (p != nullptr) {
    while (*p != '\0') {
      while (*p == ' ' || *p == '\t') ++p;
      if (*p == '\0') break;
      const char* start = p;
      while (*p != '\0' && *p != ' ' && *p != '\t') ++p;
      const size_t n = static_cast<size_t>(p - start);
      if (n == 5 && strncmp(start, "force", 5) == 0) {
        if (r.force) return false;
        r.force = true;
        continue;
      }
      if (haveSeconds) return false;
      if (!parseSecondsN(start, n, &r.seconds)) return false;
      haveSeconds = true;
    }
  }
  *out = r;
  return true;
}

}  // namespace sleepmode
