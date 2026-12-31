// SleepPolicy - the pure half of the deep-sleep backbone (SleepMode.h).
//
// May the board sleep right now, what did the operator type, and the
// arithmetic of the report. No Arduino, no ESP-IDF, so the host suite
// (test/sleepmode_vectors.cpp) can pin all of it, and the header compiles as
// gnu++11 like every pure header (scripts/run_host_tests.sh, step 4).
//
// ⚠️ THIS SAYS WHETHER A SLEEP IS SAFE NOW, NOT WHEN A PARKED CAR SHOULD SLEEP.
// The rest of it serves the `sleep` bench test, which measures the hardware in
// its lowest-power state (docs/SLEEP_BACKBONE.md). WHEN is SleepCycle.h's
// (0.48.0), and it asks decide() below before every sleep.
// A sleep blinds the board for its whole length: no crank is
// captured and no log row written, and the SOC counter does not see the sleep's
// current. So by default the guard refuses every state where any of those
// could matter.
//
// ⚠️ A DEEP SLEEP IS A REBOOT. The wake is a boot: RAM is gone, setup() runs,
// and only RTC slow memory (RTC SRAM) carries anything across - the report and
// the probe readings (SleepMode.cpp). What the firmware holds only in RAM is
// lost exactly as the app's Reboot command loses it: log rows held around a
// key-on, the coulomb count since its last NVS save, the OCV rest windows.
//
// `force` WAIVES THE CAR-STATE CHECK AND THE FLASH HOLD, NOTHING ELSE. A bench
// board is not in a car: with no shunt its current channel can read hundreds of
// amps (CLAUDE.md, 0.38.0), which the classifier calls KeyOn, and with the ADC
// offline the classifier never leaves Unknown. Either would refuse the very
// measurement this exists for. The flash hold is derived from the same car
// state; it keeps a few seconds of log rows in RAM, which the reboot loses (on
// a bench, nothing). An OTA, a BLE transfer, a crank capture in progress and an
// OTA image not yet confirmed are still refused, whatever the car is doing.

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
  OtaUnconfirmed, // this image came by OTA and has not confirmed itself; the wake is a boot
};

inline const char* verdictText(Verdict v) {
  switch (v) {
    case Verdict::Ok:             return "ok";
    case Verdict::CarNotParked:   return "the car is not parked (key-on, cranking, charging, running or unknown)";
    case Verdict::Cranking:       return "a crank is being captured";
    case Verdict::Busy:           return "an OTA or a BLE transfer is in progress";
    case Verdict::FlashHeld:      return "the log is held around a key-on or crank";
    case Verdict::OtaUnconfirmed: return "this OTA image has not confirmed itself yet (90 s of healthy running); "
                                         "a deep-sleep wake is a boot, and its third unconfirmed boot rolls back";
  }
  return "unknown";
}

/**
 * May the board sleep? Pure: the caller reads the car state, the sampler's
 * crank flag, the OTA and bulk-transfer flags, the flash hold and whether the
 * running image is still unconfirmed (ota::confirmPending), and passes them
 * in. Order matters only for which reason is printed. `force` waives the car
 * state and the flash hold (see the header comment), never the rest.
 */
inline Verdict decide(car::State st, bool cranking, bool otaBusy, bool bulkActive, bool flashHeld,
                      bool force, bool otaUnconfirmed) {
  if (otaBusy || bulkActive) return Verdict::Busy;
  // ⚠️ BEFORE `force`. Ota.cpp counts every boot of an OTA image until it has
  // run 90 s healthy, and reverts on the third (OtaPolicy.h). Each deep-sleep
  // wake is one of those boots: two quick tests after an OTA would roll the
  // board back to the old image. A USB flash never arms the counter.
  if (otaUnconfirmed)        return Verdict::OtaUnconfirmed;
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
// Every step of a sleep is timed and kept in RTC SRAM, because the phone's link
// is down for most of them and the wake is a reboot: the app's dev-mode monitor
// sees them only when it asks afterwards. `probe` marks the steps a real
// wake-probe-sleep cycle would also do (park the parts, rail off; the boot,
// rail on, sensors up, one settled voltage) - their sum is the on-time per
// probe. The BLE drop and the sampler stop are this test's, not the probe's.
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

// ---- the wake is a boot ----------------------------------------------------------
//
// No BLE link survives any sleep (Espressif's sleep-mode guide), and a deep
// sleep powers the radio, the CPUs and the RAM down: the wake runs the ROM,
// the bootloader and setup() like a power-on, so BLE advertises again exactly
// as after any reboot and the app reconnects to it as it does after one.
//
// The boot is part of the on-time, and the firmware measures all of it. The
// RTC slow clock keeps counting through deep sleep and is not reset by the
// wake: the tick the timer fired at is known from the tick the sleep started at
// and the programmed length (SleepMode.cpp), so the ticks since the wake - in
// any of setup() - cover the ROM and the bootloader as well, which no clock
// inside the app can see. esp_timer starts at 0 as the app starts, so the
// split is:
//   ROM + bootloader + image load = (since the wake) - (esp_timer now)
inline uint32_t beforeAppUs(uint64_t sinceWakeUs, uint64_t appUs) {
  if (sinceWakeUs <= appUs) return 0;   // the two clocks disagree; never a negative phase
  const uint64_t d = sinceWakeUs - appUs;
  return d > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(d);
}

// The report in RTC SRAM: random after a power-on, so it is believed after a
// reboot only if the magic, this image's id (the step names are pointers into
// its flash) and the CRC all match, and the step count is possible.
constexpr uint32_t kSavedMagic = 0x534C5032u;   // "SLP2": the deep-sleep layout (SLP1 was light sleep's)

inline bool restorable(uint32_t magic, uint32_t image, uint32_t wantImage, uint32_t crc, uint32_t wantCrc,
                       uint8_t nSteps) {
  return magic == kSavedMagic && image == wantImage && crc == wantCrc && nSteps > 0 && nSteps <= kMaxSteps;
}

// ---- the probe readings, in RTC SRAM ---------------------------------------------
//
// Each wake's probe reading goes into RTC SRAM, the one memory a deep sleep
// keeps: no flash write per wake (the flash has a write budget and a write
// costs on-time), and a reading is still there after the next sleep. It is lost
// at power-off. A ring of the last kProbeRing, oldest overwritten; `total`
// numbers the tests since power-on, so a test that never woke still used its
// number. Plain old data, copied to RTC memory as bytes with a CRC.
constexpr uint8_t kProbeRing = 16;

struct ProbeEntry {
  uint16_t number;   // the sleep test it came from
  uint16_t frames;   // conversions in the mean
  uint32_t rtcS;     // when, by the RTC: seconds since power-on (internal RC, +/-5 %)
  float    volts;
  float    amps;
};

struct ProbeRing {
  uint16_t   total;   // tests numbered since power-on
  uint8_t    head;    // the next slot written
  uint8_t    count;   // entries held, at most kProbeRing
  ProbeEntry e[kProbeRing];
};

inline bool ringSane(const ProbeRing& r) { return r.head < kProbeRing && r.count <= kProbeRing; }

inline void ringPush(ProbeRing& r, const ProbeEntry& x) {
  r.e[r.head] = x;
  r.head = static_cast<uint8_t>((r.head + 1u) % kProbeRing);
  if (r.count < kProbeRing) ++r.count;
}

/** Entry i of those held, 0 the oldest. i must be < count. */
inline const ProbeEntry& ringAt(const ProbeRing& r, uint8_t i) {
  return r.e[(r.head + kProbeRing - r.count + i) % kProbeRing];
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

// ---- the probe's current, at the board's temperature NOW (0.50.0, review) -------------
//
// AdcSense.configure() runs before this boot has a temperature, so the probe's
// conversions use the STORED zero with no temperature correction. With a tempco
// in use (733a: 11 mA/degC) and the board 40 degC from the zero's stamp, that
// is 0.44 A of offset against the 0.5 A that ends a sleep: every wake a full
// one, and an hour awake for every minute asleep. So after the probe window -
// the sensor has had all of it to finish a conversion - SleepMode has TempSense
// publish its value early (TempSense::pollNow, twice: the median needs two reads
// that agree, which is also what keeps one rubbish transfer out), corrects the
// zero from that published value as loop() does, and moves the mean by the
// difference between the two zeros. One reader, one value: no consumer reads
// the sensor itself (test/mainwiring_vectors.cpp).
/**
 * What to ADD to a mean taken with zero `usedZero` to get the mean it would have
 * been with zero `nowZero`: amps = (raw - zero) x scale, so the difference is
 * (usedZero - nowZero) x scale. The scale is signed (negative on this board).
 */
inline float zeroShiftAmps(int32_t usedZero, int32_t nowZero, float ampsPerCount) {
  return static_cast<float>(static_cast<double>(usedZero) - static_cast<double>(nowZero)) * ampsPerCount;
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

// A wake of the real cycle is on for 5 s IN ALL (decided 2026-12-28): the
// restart, the voltage probe and going back down included. BLE advertises from
// early in the restart to the end of it, so a phone gets what the restart leaves.
// kMinAdvMs is the least it may get: if the restart ever took most of the 5 s the
// wake runs a little over, because a board no phone can reach would be worse ("1 s
// is not enough time for a phone to connect", 2026-12-05). The bench test drops the
// link before it sleeps and runs no window, so its 5 s is planned, not measured.
constexpr uint32_t kDefaultWindowMs = 5000;
constexpr uint32_t kMaxWindowMs     = 60000;
constexpr uint32_t kMinAdvMs        = 2000;

/**
 * The on-time of one wake: the whole window, or the measured probe cycle plus
 * kMinAdvMs where that is longer (never too low: advertising really starts before the
 * probe does). A window of 0 is a wake with no BLE at all, the probe cycle alone.
 * Saturates.
 */
inline uint32_t onTimeMicros(uint32_t probeUs, uint32_t windowMs) {
  if (windowMs == 0) return probeUs;
  const uint64_t window = static_cast<uint64_t>(windowMs) * 1000u;
  const uint64_t least  = static_cast<uint64_t>(probeUs) + static_cast<uint64_t>(kMinAdvMs) * 1000u;
  const uint64_t us = window > least ? window : least;
  return us > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(us);
}

/**
 * `sleep calc <awake_mA> <sleep_mA> [period_s] [window_s]`, the part after
 * "calc". The sleep current may not exceed the awake one (a swapped pair is a
 * typing error). The period defaults to 60 s and must be a whole number; the
 * window (the time on per wake) defaults to 5 s, may be a decimal from 0 to 60 s,
 * and can be given only after a period. *outs untouched on refusal.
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
 * advertising part; for the rest it may overstate, so the result is conservative.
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
