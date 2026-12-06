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
// captured and no log row written, and the SOC counter does not see the sleep's
// current - it spans the gap with the current measured just after the wake
// (main.cpp's estimator dt). So by default the guard refuses every state where
// any of those could matter.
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
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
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

// ---- the step record: what `sleep last` replays ------------------------------
//
// Every step of a sleep is timed and kept in RAM, because the phone's link is
// down for most of them: the app's dev-mode monitor sees them only when it
// asks afterwards. `probe` marks the steps a real wake-probe-sleep cycle would
// also do (park the parts, rail off; rail on, ADC up, one settled voltage) -
// their sum is the on-time per probe. The BLE drop, the sampler stop/start and
// the temperature sensor's re-configure are this test's, not the probe's.
//
// ⚠️ THE FIRMWARE TIMES, IT DOES NOT MEASURE CURRENT. The currents come from
// the operator's meter, typed into `sleep calc`.

constexpr uint8_t kMaxSteps = 16;

struct Step {
  const char* name;    // a string literal
  uint32_t    us;      // how long the step took
  bool        ok;
  bool        probe;   // part of a real wake-probe-sleep cycle
  float       volts;   // the probe's reading on the step that took it, else NAN
};

/** The on-time of one wake-probe-sleep cycle: the probe steps, summed. */
inline uint32_t probeMicros(const Step* s, size_t n) {
  uint64_t sum = 0;
  for (size_t i = 0; i < n; ++i)
    if (s[i].probe) sum += s[i].us;
  return sum > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(sum);
}

// ---- after the wake: the safety net ---------------------------------------------
//
// ⚠️ NO BLE LINK SURVIVES LIGHT SLEEP. The radio is powered down in it, which is
// why the link is dropped first. Espressif's sleep-mode guide says to disable
// Bluetooth (esp_bluedroid_disable, esp_bt_controller_disable) before light
// sleep; this test does not, because the Arduino BLE library does not rebuild
// its GATT server cleanly after a disable. So the controller stays initialised
// through the sleep - an UNSUPPORTED combination - and whether it restarts
// advertising after the wake without a reboot is untested on this board. Its
// low-power clock is the main crystal (CONFIG_BTDM_CTRL_LPCLK_SEL_MAIN_XTAL in
// this core's sdkconfig), which stops in light sleep; sources in
// docs/SLEEP_BACKBONE.md. If advertising does not restart, the phone can never ask for
// `sleep last`. So once a test completes, a board that no app connects to
// within kHealAfterS restarts itself: BLE comes up as at any boot, and the
// report, kept in RTC memory (SleepMode.cpp), survives the restart. Forum
// reports with this exact setup (Arduino BLE, manual light sleep) say BLE often
// does not reconnect after the wake, so the restart is the EXPECTED path, and
// 90 s keeps the wait short: an app that is trying reconnects within seconds.
constexpr uint32_t kHealAfterS = 90;

enum class Heal : uint8_t { Wait, Cancel, Restart };

/** One poll of the armed safety net. Wrap-safe on millis(). */
inline Heal healStep(bool appConnected, uint32_t nowMs, uint32_t dueMs) {
  if (appConnected) return Heal::Cancel;
  if (static_cast<int32_t>(nowMs - dueMs) >= 0) return Heal::Restart;
  return Heal::Wait;
}

// What happened after the wake, kept in the report.
enum class After : uint8_t {
  Pending     = 0,   // no app has connected yet
  AppBack     = 1,   // an app connected with no reboot: BLE restarted after the wake on its own
  HealRestart = 2,   // none did within kHealAfterS; the board restarted itself
};

// The report in RTC memory: random after a power-on, so it is shown after a
// restart only if the magic, this image's id (the step names are pointers into
// its flash) and the CRC all match, and the step count is possible.
constexpr uint32_t kSavedMagic = 0x534C5031u;   // "SLP1"

inline bool restorable(uint32_t magic, uint32_t image, uint32_t wantImage, uint32_t crc, uint32_t wantCrc,
                       uint8_t nSteps) {
  return magic == kSavedMagic && image == wantImage && crc == wantCrc && nSteps > 0 && nSteps <= kMaxSteps;
}

// The probe averages over the app's live-view window, as Telemetry does
// (BLE.streamRateMs(), 500 ms by default). The app may set that to anything up
// to 65 s, and the probe time IS the on-time this test reports, so the window
// is clamped to a sane range; 0 (streaming stopped) means the default.
constexpr uint32_t kProbeWindowDefaultMs = 500;
constexpr uint32_t kProbeWindowMinMs     = 100;
constexpr uint32_t kProbeWindowMaxMs     = 2000;

inline uint32_t probeWindowMs(uint32_t streamMs) {
  if (streamMs == 0) return kProbeWindowDefaultMs;
  if (streamMs < kProbeWindowMinMs) return kProbeWindowMinMs;
  if (streamMs > kProbeWindowMaxMs) return kProbeWindowMaxMs;
  return streamMs;
}

/** How many steps failed: the count on the `>>> TEST COMPLETED` line. */
inline uint8_t failedSteps(const Step* s, size_t n) {
  uint8_t bad = 0;
  for (size_t i = 0; i < n; ++i)
    if (!s[i].ok && bad < 0xFF) ++bad;
  return bad;
}

/**
 * If `arg` starts with the word `word` (then a space or the end), the rest of
 * the line after it with leading spaces skipped; otherwise nullptr. So
 * subcommand("calc 45 0.9", "calc") is "45 0.9" and subcommand("calcx", "calc")
 * is nullptr.
 */
inline const char* subcommand(const char* arg, const char* word) {
  if (arg == nullptr) return nullptr;
  const size_t n = strlen(word);
  if (strncmp(arg, word, n) != 0) return nullptr;
  const char* p = arg + n;
  if (*p != '\0' && *p != ' ' && *p != '\t') return nullptr;
  while (*p == ' ' || *p == '\t') ++p;
  return p;
}

// One whitespace-delimited token from *p into out (at most cap - 1 chars).
// Advances *p. 0 when there is none; SIZE_MAX when it does not fit.
inline size_t nextToken(const char** p, char* out, size_t cap) {
  const char* s = *p;
  while (*s == ' ' || *s == '\t') ++s;
  size_t n = 0;
  while (s[n] != '\0' && s[n] != ' ' && s[n] != '\t') ++n;
  *p = s + n;
  if (n == 0) return 0;
  if (n >= cap) return static_cast<size_t>(-1);
  memcpy(out, s, n);
  out[n] = '\0';
  return n;
}

// A plain decimal number, the whole token: "45", "0.9", ".5". No sign, no
// exponent, no unit - a meter reading typed by hand, refused if it is anything else.
inline bool parseMa(const char* tok, double* out) {
  size_t digits = 0, dots = 0;
  for (const char* c = tok; *c != '\0'; ++c) {
    if (*c >= '0' && *c <= '9') ++digits;
    else if (*c == '.') ++dots;
    else return false;
  }
  if (digits == 0 || dots > 1) return false;
  *out = strtod(tok, nullptr);
  return true;
}

// One wake a minute: the trade-off chosen on 2026-12-05 (a 5 s window per
// minute, against 1.6 % on-time at 5 minutes, for a more responsive board).
// `sleep calc ... 300` gives the 5-minute figure.
constexpr uint32_t kDefaultPeriodS = 60;
constexpr uint32_t kMinPeriodS     = 10;
constexpr uint32_t kMaxPeriodS     = 86400;   // one a day
constexpr double   kMaxAwakeMa     = 5000.0;  // a typing error, not a board

// The BLE window each wake of the real cycle holds open so a phone can find
// and connect to the board: 5 s ("1 s is not enough time for a phone to
// connect", 2026-12-05). PLANNED, NOT MEASURED: this test drops the link
// before it sleeps and runs no window. The on-time per wake is the measured
// probe plus this window.
constexpr uint32_t kDefaultWindowMs = 5000;
constexpr uint32_t kMaxWindowMs     = 60000;

/** The on-time of one wake: the measured probe cycle plus the BLE window. Saturates. */
inline uint32_t onTimeMicros(uint32_t probeUs, uint32_t windowMs) {
  const uint64_t us = static_cast<uint64_t>(probeUs) + static_cast<uint64_t>(windowMs) * 1000u;
  return us > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(us);
}

/**
 * `sleep calc <awake_mA> <sleep_mA> [period_s] [window_s]`, the part after
 * "calc". The sleep current may not exceed the awake one (a swapped pair is a
 * typing error). The period defaults to 60 s and must be a whole number; the
 * BLE window defaults to 5 s, may be a decimal from 0 to 60 s, and can be
 * given only after a period. *outs untouched on refusal.
 */
inline bool parseCalc(const char* rest, double* awakeMa, double* sleepMa, uint32_t* periodS,
                      uint32_t* windowMs) {
  if (rest == nullptr) return false;
  char tok[24];
  const char* p = rest;
  double a = 0, s = 0;
  uint32_t per = kDefaultPeriodS;
  uint32_t win = kDefaultWindowMs;
  size_t n = nextToken(&p, tok, sizeof tok);
  if (n == 0 || n == static_cast<size_t>(-1) || !parseMa(tok, &a)) return false;
  n = nextToken(&p, tok, sizeof tok);
  if (n == 0 || n == static_cast<size_t>(-1) || !parseMa(tok, &s)) return false;
  n = nextToken(&p, tok, sizeof tok);
  if (n == static_cast<size_t>(-1)) return false;
  if (n > 0) {
    if (n > 5) return false;
    uint32_t v = 0;
    for (size_t i = 0; i < n; ++i) {
      if (tok[i] < '0' || tok[i] > '9') return false;
      v = v * 10u + static_cast<uint32_t>(tok[i] - '0');
    }
    if (v < kMinPeriodS || v > kMaxPeriodS) return false;
    per = v;
    n = nextToken(&p, tok, sizeof tok);
    if (n == static_cast<size_t>(-1)) return false;
    if (n > 0) {
      double w = 0;
      if (!parseMa(tok, &w) || w > kMaxWindowMs / 1000.0) return false;
      win = static_cast<uint32_t>(w * 1000.0 + 0.5);
      if (nextToken(&p, tok, sizeof tok) != 0) return false;   // nothing after the window
    }
  }
  if (!(a > 0.0) || a > kMaxAwakeMa || !(s >= 0.0) || s > a) return false;
  *awakeMa  = a;
  *sleepMa  = s;
  *periodS  = per;
  *windowMs = win;
  return true;
}

struct Projection {
  double awakePct;        // % of each period the board is awake
  double avgMa;           // average current over a period, sleeping and probing
  double ahDayAlwaysOn;   // never sleeping: the awake current all day
  double ahDaySleeping;   // sleeping, with one probe per period
  double pctOfAlwaysOn;   // ahDaySleeping as a % of ahDayAlwaysOn
};

/**
 * The charge arithmetic behind the bullet. Awake current for awakeS of every
 * periodS, the sleep current for the rest:
 *   avg = (I_awake * t_awake + I_sleep * (T - t_awake)) / T
 *   Ah/day = avg [mA] * 24 h / 1000
 * The awake (BLE on) current is applied to the whole on-time. That fits the
 * BLE window; for the probe, whose radio is off, it overstates, so the result
 * is conservative.
 */
inline bool project(double awakeMa, double sleepMa, double awakeS, double periodS, Projection* out) {
  if (!(awakeMa > 0.0) || !(sleepMa >= 0.0) || !(awakeS > 0.0) || !(periodS > awakeS)) return false;
  Projection p;
  p.awakePct      = 100.0 * awakeS / periodS;
  p.avgMa         = (awakeMa * awakeS + sleepMa * (periodS - awakeS)) / periodS;
  p.ahDayAlwaysOn = awakeMa * 24.0 / 1000.0;
  p.ahDaySleeping = p.avgMa * 24.0 / 1000.0;
  p.pctOfAlwaysOn = 100.0 * p.avgMa / awakeMa;
  *out = p;
  return true;
}

/**
 * The one-line summary for the report, into buf. onS is the on-time per wake:
 * a second or more prints as "5.5 s", less as "25 ms". Returns snprintf's count.
 */
inline int formatBullet(char* buf, size_t n, double sleepMa, const Projection& p, uint32_t periodS,
                        double onS) {
  char every[16];
  if (periodS % 60u == 0) snprintf(every, sizeof every, "%u min", static_cast<unsigned>(periodS / 60u));
  else                    snprintf(every, sizeof every, "%u s", static_cast<unsigned>(periodS));
  char on[16];
  if (onS >= 1.0) snprintf(on, sizeof on, "%.1f s", onS);
  else            snprintf(on, sizeof on, "%.0f ms", onS * 1000.0);
  return snprintf(buf, n,
                  "Sleep mode draws %.2f mA idle; waking for %s every %s it uses %.1f %% of the always-on "
                  "charge (%.3f vs %.3f Ah/day)",
                  sleepMa, on, every, p.pctOfAlwaysOn, p.ahDaySleeping, p.ahDayAlwaysOn);
}

}  // namespace sleepmode
