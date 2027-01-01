// Sleep cycle: the automatic deep-sleep states of a long-parked board (0.48.0).
// When it sleeps, what each timed wake decides, when a wake becomes a full one.
// docs/SLEEP_BACKBONE.md; the phone's side is docs/APP_SLEEP_INTEGRATION.md.
//
// PURE, NO ARDUINO, gnu++11: test/sleepcycle_vectors.cpp drives it on a host.
// SleepAuto.cpp is the glue; SleepMode.cpp does the sleeping.
//
// THE RULES (decided 2026-12-28), ON BY DEFAULT
//   First sleep   after afterH = 48 h with no phone connected and no change in the
//                 car's state: Resting throughout.
//   After a wake  back to sleep after kCalmS = 1 h of the same. A phone or a door
//                 starts the hour again, not the 48 h.
//   Car used      the key on, a start, the engine or a charger brings the 48 h back
//                 (inUse).
//   Voltage       a change of deltaMv = 10 mV or more since the last wake, up or
//                 down, ends the sleep.
//
// THE STATES
//   Awake   the board as it always was.
//   Armed   awake again after a sleep, so the hour is enough. Using the car disarms it.
//   Window  a timed wake whose probe found nothing: on for windowS IN ALL, the
//           restart included, advertising fast so a phone can connect. Then back
//           to deep sleep.
//   (deep sleep itself runs no code)
//
// ⚠️ EVERY WAKE IS TIMED. THERE IS NO INTERRUPT WAKE ON THIS BOARD. In deep
// sleep the radio is off, so a phone cannot wake it, and the battery voltage
// reaches only the ADS131M02, which is unpowered. "Wake on phone" and "wake on
// voltage change" are both: wake every periodS, compare the voltage with the
// last wake's, advertise until windowS is up. So a change is seen up to periodS
// late, and an engine started with no earlier change IS NOT CAPTURED if the board
// was asleep at that moment.

#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "CarState.h"
#include "SleepPolicy.h"   // kMinAdvMs

namespace sleepcycle {

// ⚠️ ON BY DEFAULT, SO A MERGE TO main PUTS IT ON EVERY BOARD THAT TAKES THE UPDATE,
// and the boards in cars cannot be re-flashed. None of this has run on a board yet:
// do SLEEP_BACKBONE.md section 2 on a bench board before merging. `sleep auto off` or
// the app (0x1D) turns it off.
constexpr bool kEnabledByDefault = true;

struct Config {
  bool     enabled = kEnabledByDefault;
  uint16_t afterH  = 48;    // hours with no phone and no change in the car, before the first sleep
  uint16_t periodS = 60;    // one wake per period
  uint8_t  windowS = 5;     // time on per wake: restart, probe and advertising together
  uint8_t  deltaMv = 10;    // a change this big since the last wake, up or down, ends the sleep
};

constexpr uint16_t kMinAfterH = 1,   kMaxAfterH = 720;
// 10 minutes is the longest anyone should have to stand beside a silent car.
constexpr uint16_t kMinPeriodS = 20, kMaxPeriodS = 600;
constexpr uint8_t  kMinWindowS = 3,  kMaxWindowS = 30;
constexpr uint8_t  kMinDeltaMv = 5,  kMaxDeltaMv = 200;
constexpr uint16_t kMinAsleepS = 10;   // of every period, at least this much asleep

inline bool valid(const Config& c) {
  return c.afterH >= kMinAfterH && c.afterH <= kMaxAfterH && c.periodS >= kMinPeriodS && c.periodS <= kMaxPeriodS &&
         c.windowS >= kMinWindowS && c.windowS <= kMaxWindowS && c.deltaMv >= kMinDeltaMv &&
         c.deltaMv <= kMaxDeltaMv && c.periodS >= c.windowS + kMinAsleepS;
}

/** A stored configuration: anything out of range gives the defaults, and OFF. */
inline Config loadConfig(uint8_t en, uint16_t afterH, uint16_t periodS, uint8_t windowS, uint8_t deltaMv) {
  Config c;
  c.enabled = en == 1;   // only exactly 1: a corrupted byte must not put a board to sleep
  c.afterH = afterH; c.periodS = periodS; c.windowS = windowS; c.deltaMv = deltaMv;
  if (valid(c)) return c;
  Config d;
  d.enabled = false;
  return d;
}

/**
 * SetSleepConfig 0x1D's argument, 7 bytes little-endian: u8 enable (0/1),
 * u16 afterH, u16 periodS, u8 windowS, u8 deltaMv. Refused whole - never
 * clamped - if the length or any field is wrong; *out untouched then.
 */
constexpr size_t kConfigArgBytes = 7;
inline bool parseConfig(const uint8_t* a, size_t n, Config* out) {
  if (a == nullptr || n != kConfigArgBytes || a[0] > 1) return false;
  Config c;
  c.enabled = a[0] == 1;
  c.afterH  = static_cast<uint16_t>(a[1] | (a[2] << 8));
  c.periodS = static_cast<uint16_t>(a[3] | (a[4] << 8));
  c.windowS = a[5];
  c.deltaMv = a[6];
  if (!valid(c)) return false;
  *out = c;
  return true;
}

/** Why the last sleep ended. On the wire (CHR_SLEEP byte 3): append only. */
enum class Wake : uint8_t {
  None = 0,        // still cycling, or never slept
  Phone,           // a phone connected in the window
  Voltage,         // moved by deltaMv or more since the last wake
  Current,         // a load of 0.5 A or more
  Charging,        // 13.2 V or more
  NoReading,       // the ADC gave nothing usable: stay up rather than sleep blind
  CarState,        // the classifier left Resting during the window
  Console,         // somebody typed, on USB or from the app
  Advertiser,      // BLE never started advertising: a board nobody can find must not sleep
  Reset,           // the board reset in the sleep, not by the timer (a brownout, a crash)
  Blocked,         // the sleep was refused at the window's end (an OTA, a transfer)
};
inline const char* wakeName(Wake w) {
  switch (w) {
    case Wake::None:       return "none";
    case Wake::Phone:      return "a phone connected";
    case Wake::Voltage:    return "the battery voltage changed";
    case Wake::Current:    return "a load came on";
    case Wake::Charging:   return "charging voltage";
    case Wake::NoReading:  return "no usable reading";
    case Wake::CarState:   return "the car stopped resting";
    case Wake::Console:    return "the console was used";
    case Wake::Advertiser: return "advertising did not start";
    case Wake::Reset:      return "a reset that was not the timer";
    case Wake::Blocked:    return "the sleep was refused";
  }
  return "?";
}

/**
 * Did the car do something the board should be awake for? These readings are
 * from this wake's probe (the mean over the live-view window). `forced` is a
 * bench cycle: no battery and maybe no shunt, so the absolute tests are waived
 * and only the change test runs.
 */
struct Probe { float volts = NAN, amps = NAN; };
inline Wake judgeProbe(const Probe& p, bool haveRef, float refV, const Config& c, bool forced) {
  const car::Thresholds th;
  if (!forced) {
    if (!isfinite(p.volts) || p.volts < 1.0f)                  return Wake::NoReading;
    if (p.volts >= th.chargingVolts)                           return Wake::Charging;
    if (isfinite(p.amps) && fabsf(p.amps) >= th.restingAmps)   return Wake::Current;
  }
  // A tenth of a millivolt of slack: 12.620 - 12.600 is 19.9995 mV in floats.
  if (haveRef && isfinite(refV) && isfinite(p.volts) &&
      fabsf(p.volts - refV) * 1000.0f >= static_cast<float>(c.deltaMv) - 0.1f)
    return Wake::Voltage;
  return Wake::None;
}

// ---- the window ------------------------------------------------------------------
//
// ⚠️ TIMED FROM THE MOMENT THE TIMER FIRED, NOT FROM WHEN ADVERTISING STARTED: windowS
// is the whole time on - ROM, restart, probe, advertising and going back down - because
// that is what the battery pays for. Only a wake reason makes it longer, or a restart so
// slow that advertising would get less than sleepmode::kMinAdvMs.
constexpr uint32_t kAdvStartTimeoutMs = 10000;   // no advertising by then: stay awake
constexpr uint32_t kBlockedTimeoutMs  = 60000;   // refused for this long after the window: stay awake

struct WindowInputs {
  uint32_t   onMs         = 0;    // since the timer fired
  uint32_t   downMs       = 0;    // what going down will take (goingDownMs)
  bool       advRunning   = false;
  uint32_t   advForMs     = 0;    // how long advertising has been confirmed running
  bool       connected    = false;
  bool       linked       = false;   // a phone connected at any time this boot, even if gone again
  bool       console      = false;
  car::State st           = car::State::Unknown;
  bool       maySleep     = false;   // SleepPolicy's verdict: no OTA, transfer, crank or flash hold
};
enum class Step : uint8_t { Stay, Sleep, Wake };
struct WindowStep { Step step; Wake why; };

inline WindowStep windowStep(const WindowInputs& in, const Config& c, bool forced) {
  if (in.connected || in.linked) return { Step::Wake, Wake::Phone };
  if (in.console)                return { Step::Wake, Wake::Console };
  if (!forced && in.st != car::State::Unknown && in.st != car::State::Resting)
    return { Step::Wake, Wake::CarState };
  if (!in.advRunning) {
    return in.onMs >= kAdvStartTimeoutMs ? WindowStep{ Step::Wake, Wake::Advertiser }
                                         : WindowStep{ Step::Stay, Wake::None };
  }
  const uint32_t windowMs = c.windowS * 1000u;
  if (in.onMs + in.downMs < windowMs || in.advForMs < sleepmode::kMinAdvMs) return { Step::Stay, Wake::None };
  if (in.maySleep) return { Step::Sleep, Wake::None };
  return in.onMs >= windowMs + kBlockedTimeoutMs ? WindowStep{ Step::Wake, Wake::Blocked }
                                                 : WindowStep{ Step::Stay, Wake::None };
}

/**
 * What going down took on the previous wake: its whole time on, by the RTC, less the
 * time on when it decided to sleep. 0 when there was none. Bounded, so one slow
 * shutdown cannot cut the next window short by more than half a second.
 */
constexpr uint32_t kMaxDownMs = 500;
inline uint32_t goingDownMs(uint32_t wholeOnMs, uint32_t decidedMs) {
  if (decidedMs == 0 || wholeOnMs <= decidedMs) return 0;
  const uint32_t d = wholeOnMs - decidedMs;
  return d > kMaxDownMs ? kMaxDownMs : d;
}

/** Seconds to sleep so wakes come once per period: the period less this wake's time on. */
constexpr uint32_t kMinSleepS = 5;
inline uint32_t sleepSeconds(const Config& c, uint32_t upMs) {
  const uint32_t up = (upMs + 500u) / 1000u;
  return c.periodS > up + kMinSleepS ? c.periodS - up : kMinSleepS;
}

// ---- going to sleep ------------------------------------------------------------------
constexpr uint32_t kCalmS = 3600;   // Resting, and no phone, this long before any automatic sleep
// ⚠️ THE QUIET HOUR ENDS FIVE MINUTES BEFORE THE 65-MINUTE RESTING READING (sixth review).
// OcvWindows.h averages the resting voltage over 5-25, 25-45 and 45-65 minutes of a rest,
// in RAM. A door or a voltage step ends a sleep AND begins the rest again, so one hour
// later the third window was a quarter short, the board went down, and every wake after
// it booted with empty windows: that rest never got its 65-minute reading, and the next
// one was the 12-hour reading, eleven hours on. So while the REST is younger than this,
// the quiet time asked for is this instead of the hour - at most seven minutes more, and
// only after a wake that began the rest again. 67 min: the windows' 65, and two for a dip
// RestDespike.h is still holding and for the loop to publish. A rest clock that is not
// known asks for nothing (kRestNotKnown), and a rest that never starts cannot hold the
// board up either: it sleeps once the quiet itself has lasted this long.
constexpr uint32_t kOcvLandsS = 67u * 60u;
constexpr uint32_t kRestNotKnown = 0xFFFFFFFFu;
inline uint32_t calmNeedS(uint32_t restedS) { return restedS < kOcvLandsS ? kOcvLandsS : kCalmS; }

/** Why an automatic sleep is not happening. On the wire (CHR_SLEEP byte 22): append only. */
enum class Hold : uint8_t {
  None = 0, Off, NotParked, NotMeasuring, Phone, Calm, Waiting, Advertiser, Busy,
};
inline const char* holdName(Hold h) {
  switch (h) {
    case Hold::None:         return "nothing - about to sleep";
    case Hold::Off:          return "automatic sleep is off";
    case Hold::NotParked:    return "the car is not resting";
    case Hold::NotMeasuring: return "the ADC is not measuring";
    case Hold::Phone:        return "a phone is connected";
    case Hold::Calm:         return "waiting for a quiet hour (or a 65-minute resting reading in progress)";
    case Hold::Waiting:      return "not enough hours without a phone or a change in the car";
    case Hold::Advertiser:   return "an advertising start failed since the last drive";
    case Hold::Busy:         return "an update, a transfer or a held log";
  }
  return "?";
}

struct EntryInputs {
  car::State st         = car::State::Unknown;
  bool       connected  = false;
  bool       measuring  = false;   // park::measuringOf
  bool       advFault   = false;
  bool       maySleep   = false;
  bool       armed      = false;
  uint32_t   idleS      = 0;       // no phone and no change in the car (Idle below)
  uint32_t   calmS      = 0;       // Resting without a break
  uint32_t   sinceLinkS = 0;       // since the last connect, disconnect or boot
  uint32_t   restedS    = kRestNotKnown;   // the rest clock the OCV windows run on, carried rest included (calmNeedS)
};
constexpr uint32_t kNotScheduled = 0xFFFFFFFFu;
struct Entry {
  Hold     hold;
  uint32_t inS;    // seconds until it sleeps if nothing changes; kNotScheduled if only an event can release it
};

inline Entry entry(const EntryInputs& in, const Config& c) {
  if (!c.enabled)                          return { Hold::Off, kNotScheduled };
  if (in.st != car::State::Resting)        return { Hold::NotParked, kNotScheduled };
  if (in.connected)                        return { Hold::Phone, kNotScheduled };
  if (!in.measuring)                       return { Hold::NotMeasuring, kNotScheduled };
  if (in.advFault)                         return { Hold::Advertiser, kNotScheduled };
  const uint32_t quiet = in.calmS < in.sinceLinkS ? in.calmS : in.sinceLinkS;
  const uint32_t calmNeed = calmNeedS(in.restedS);   // the hour, or a young rest's 65-minute reading
  const uint32_t calmLeft = quiet >= calmNeed ? 0u : calmNeed - quiet;
  const uint32_t need = c.afterH * 3600u;
  const uint32_t parkLeft = (in.armed || in.idleS >= need) ? 0u : need - in.idleS;
  const uint32_t left = calmLeft > parkLeft ? calmLeft : parkLeft;
  if (left)        return { parkLeft > calmLeft ? Hold::Waiting : Hold::Calm, left };
  if (!in.maySleep) return { Hold::Busy, kNotScheduled };
  return { Hold::None, 0u };
}

/**
 * What a connected phone is told (CHR_SLEEP bytes 10-13 and 22): the answer as if
 * it disconnected now. Whoever reads the characteristic is connected, so entry()
 * itself could only ever say "a phone is connected".
 */
inline Entry entryAfterPhone(EntryInputs in, const Config& c) {
  if (in.connected) {
    in.connected  = false;
    in.sinceLinkS = 0;
    in.idleS      = 0;   // before the first sleep a connection starts the 48 h again (Idle::update)
  }
  return entry(in, c);
}

/**
 * The car is being used, which brings the 48 h back. A door or a light is not use: it
 * reads as ParkedActive, 0.5 A to under 2 A.
 * ⚠️ VOLTAGE AND CURRENT ARE ALL THE BOARD SEES (CarState.h): a door whose lights draw
 * 2 A or more reads as KeyOn, and brings the 48 h back too.
 */
inline bool inUse(car::State st) {
  return st == car::State::KeyOn || st == car::State::Cranking || st == car::State::Charging ||
         st == car::State::RunningNotCharging;
}

/**
 * The two clocks, and which one applies.
 *   idle   for the first sleep: seconds with no phone and no change in the car's
 *          state. Kept in NVS (hourly, and once when it goes back to zero), so a
 *          board that resets still gets there; a reset loses up to an hour and
 *          never adds one.
 *   calm   for the hour after a wake: Resting without a break. RAM only, so every
 *          boot starts it again.
 *   armed  awake again after a sleep, so the hour is enough. Using the car ends it.
 */
constexpr uint32_t kSaveEveryS = 3600;
class Idle {
 public:
  void restore(uint32_t s) { idle_ = saved_ = s; frac_ = 0.0f; calm_ = 0.0f; }
  /** Back to zero without touching what NVS is known to hold, so the zero is still due a save. */
  void zero() { idle_ = 0; frac_ = 0.0f; }
  /** The clock went back to zero and NVS still holds the old figure. */
  bool zeroPending() const { return idle_ < saved_; }
  void credit(uint32_t s)  { idle_ = idle_ > UINT32_MAX - s ? UINT32_MAX : idle_ + s; }
  void arm(bool on) { armed_ = on; }
  void update(car::State st, bool connected, float dtS) {
    const bool dt = isfinite(dtS) && dtS > 0.0f;
    const bool resting = st == car::State::Resting;
    if (!resting) calm_ = 0.0f;
    else if (dt && calm_ < 1e6f) calm_ += dtS;
    if (inUse(st)) armed_ = false;
    // Unknown is "no reading", not a change in the car: it neither counts nor resets.
    if (connected || (!resting && st != car::State::Unknown)) { idle_ = 0; frac_ = 0.0f; return; }
    if (dt && resting) {
      frac_ += dtS;
      const uint32_t whole = static_cast<uint32_t>(frac_);
      frac_ -= static_cast<float>(whole);
      credit(whole);
    }
  }
  uint32_t idleS() const { return idle_; }
  uint32_t calmS() const { return static_cast<uint32_t>(calm_); }
  bool     armed() const { return armed_; }
  uint32_t savedS() const { return saved_; }
  bool saveDue() const { return idle_ < saved_ || idle_ - saved_ >= kSaveEveryS; }
  void markSaved() { saved_ = idle_; }
 private:
  uint32_t idle_ = 0, saved_ = 0;
  float    frac_ = 0.0f, calm_ = 0.0f;
  bool     armed_ = false;
};

/**
 * The idle clock at boot: what NVS holds, or zero.
 *
 * ⚠️ "A RESET LOSES UP TO AN HOUR AND NEVER ADDS ONE" WAS NOT TRUE (fourth review,
 * 0.50.0). The key or a start puts the clock back to zero, and that zero is
 * written to NVS only once the flash is no longer held - and it is held from the
 * first key-on pass through the crank. A weak battery that browns the board out
 * ON THAT CRANK left NVS saying "72 h with nothing happening": the board came
 * back, waited its one quiet hour, and went to sleep; the jump start two hours
 * later fell between two timed wakes and was never recorded.
 *   `powerLost`    the boot is a power-on, a brownout or the reset pin: the
 *                  board lost its supply, which is the car's state changing;
 *   `zeroPending`  RTC memory says the clock was back at zero and NVS had not
 *                  been told (it survives a crash and a watchdog reset).
 */
inline uint32_t idleAtBoot(uint32_t savedS, bool powerLost, bool zeroPending) {
  return (powerLost || zeroPending) ? 0u : savedS;
}
constexpr uint32_t kIdleZeroMark = 0x49445A31u;   // "IDZ1" in RTC memory: the zero is not in NVS yet

// ---- what RTC SRAM carries from sleep to sleep -----------------------------------------
//
// Plain data with no initialisers (the wake is a boot: a constructor would wipe
// it), copied as bytes with a CRC. Lost at power-off, which ends the cycle.
struct Carry {
  uint32_t magic;
  uint8_t  active;     // 1: the board went into deep sleep as part of a cycle
  uint8_t  forced;     // a bench cycle
  uint8_t  haveRef;
  uint8_t  pad;
  float    refV;       // the last wake's voltage
  uint32_t wakes;      // timed wakes since the cycle began
  uint32_t elapsedMs;  // under one second, carried between wakes
  uint32_t elapsedS;   // since the cycle began, asleep and awake
  uint32_t sleptS;     // of it, asleep
  uint32_t sleptMs;    // under one second
  uint32_t restedS;    // Resting before the cycle began
  uint32_t idleS;      // Idle::idleS() when it began
  uint32_t parkS;      // park::Tracker::quietSeconds() when it began
  uint32_t decidedMs;  // this wake's time on when it decided to sleep; 0: the cycle's first sleep
  uint32_t downMs;     // goingDownMs of the wake before
  uint32_t onMs;       // the whole time on of the wake before, by the RTC; 0: none yet
  // 0.50.0 (review): the state of charge the board went down with - carrySoc() below.
  float    soc;        // percent
  float    socRefAs;   // the count's refused amp-seconds and seconds since its anchor (Soc.h)
  float    socRefS;
  uint32_t socEpoch;   // the anchor's wall clock; 0: the clock was not trusted to stamp it
  uint32_t socSleptS;  // seconds asleep, in this cycle AND the ones before it, since `soc` was last anchored
  uint8_t  socKind;    // soc::AnchorKind
  uint8_t  haveSoc;    // 1: the count was anchored
  uint8_t  havePark;   // 1: a park was open, and the four sums below are its (carryPark)
  uint8_t  pad2;
  float    parkAs, parkRestAs;          // amp-seconds since the engine stopped; of them, at rest
  float    parkSumS, parkRestSumS;      // ...over this many seconds the board was awake to measure
  uint32_t crc;        // over everything before it
};
constexpr uint32_t kCarryMagic = 0x53435932u;   // "SCY2": SCY1 had no state of charge

inline void addMs(uint32_t* s, uint32_t* ms, uint32_t add) {
  const uint64_t t = static_cast<uint64_t>(*ms) + add;
  *s += static_cast<uint32_t>(t / 1000u);
  *ms = static_cast<uint32_t>(t % 1000u);
}
inline bool carrySane(const Carry& c, uint32_t wantCrc) {
  return c.magic == kCarryMagic && c.crc == wantCrc && c.active == 1 && c.forced <= 1 && c.haveRef <= 1 &&
         c.elapsedMs < 1000u && c.sleptMs < 1000u && c.haveSoc <= 1 && c.havePark <= 1;
}

// ---- the park's sums, through the cycle (0.50.0, third review) ---------------------------
//
// soc::Tracker's park sums (RawState bytes 104-115: what flowed since the engine
// stopped, and at rest, with the seconds each covers) live in RAM, and the first
// classification of every boot starts them from zero. A timed wake is a boot. So
// a phone that woke a board six days into a park read "parked 5 s", and the mean
// of those five seconds - taken while the car's modules woke for the owner - as
// the parked draw. A reboot used to announce itself through the restart count;
// a cycle's wakes do not (the count rises once per cycle, on purpose).
// The sums go down with the board and come back at each wake of the cycle, so
// they stay the whole park's. Time asleep adds nothing to them: nothing was
// measured in it. A wake by the key or a start ends the park as it always did.
struct ParkNote {
  bool  open;
  float as, restAs;
  float seconds, restSeconds;
};
inline ParkNote noPark() {
  ParkNote p;
  p.open = false; p.as = 0.0f; p.restAs = 0.0f; p.seconds = 0.0f; p.restSeconds = 0.0f;
  return p;
}
inline bool parkNoteOk(const ParkNote& p) {
  return p.open && isfinite(p.as) && isfinite(p.restAs) && isfinite(p.seconds) && isfinite(p.restSeconds) &&
         p.seconds >= 0.0f && p.restSeconds >= 0.0f && p.restSeconds <= p.seconds;
}
/** As the board goes down, every time: the park as it stands now. */
inline void carryPark(Carry* c, const ParkNote& p) {
  c->havePark = parkNoteOk(p) ? 1 : 0;
  c->parkAs = c->havePark ? p.as : 0.0f;
  c->parkRestAs = c->havePark ? p.restAs : 0.0f;
  c->parkSumS = c->havePark ? p.seconds : 0.0f;
  c->parkRestSumS = c->havePark ? p.restSeconds : 0.0f;
}
/** At the boot after: the park to go on with, if one was carried and it is sane. */
inline bool carriedPark(const Carry& c, ParkNote* out) {
  ParkNote p;
  p.open = c.havePark == 1; p.as = c.parkAs; p.restAs = c.parkRestAs; p.seconds = c.parkSumS; p.restSeconds = c.parkRestSumS;
  if (!parkNoteOk(p)) return false;
  if (out) *out = p;
  return true;
}

// ---- the state of charge, through the cycle (0.50.0, review) ----------------------------
//
// THE FAULT: a sleep that the car's use ended left the board with no state of
// charge for the whole drive after it. The NVS snapshot was as old as the sleep
// (SocStore saves nothing in a timed wake, on purpose: 14 entries a minute), so
// past 12 h it was refused as stale; the anchor each timed wake takes from the
// rested voltage lived in RAM and died with the wake; and a wake by a door, the
// key or a charger drops the carried rest, so no new anchor could be taken
// until the car had rested again. On 0.47.0 the same car showed a continuous
// figure. The owner coming back to the car is exactly the case that broke.
//
// THE FIX: the count goes down with the board, in the RTC memory the cycle
// already keeps, and comes back at the next boot of the cycle.
//   - the cycle's first sleep carries the count as it stood (anchored or not);
//   - each timed wake that RE-ANCHORED (the rest carried is past 12 h, so the
//     wake's rested voltage is a 12-hour reading: OcvWindows.h TrueRested)
//     replaces it. A wake that did not - no temperature in its few seconds -
//     leaves the older figure, and its age keeps growing;
//   - at the next boot it is resumed with soc::Tracker::restoreSoc, so the wire
//     reports it as RESTORED, which it is: this boot did not take the anchor.
//
// ⚠️ WHAT AGES IT IS TIME ASLEEP, ADDED UP ACROSS CYCLES (socSleptS). Nothing is
// counted while the board sleeps, so past kSocMaxAgeS of sleep since its anchor
// the figure is refused, as SocStore refuses its own snapshot. The time must
// carry over a full wake: a board woken by a phone every evening that cannot
// re-anchor (a stuck temperature sensor) would otherwise start each cycle at age
// 0 and show last week's figure for ever - SocStore saves the resumed figure as
// fresh at every full wake. Time awake does not age it: the board counts then.
// It is the figure's own property, so soc::Tracker holds it while the board is up
// (uncountedS) and SocStore saves it with the snapshot (key `unc`): an ordinary
// restart between two cycles keeps it, and a figure refused here is refused there
// as well (socstore::tooStaleToRestore; fifth review). What is still forgiven:
// the sleep since SocStore's last save, when the board restarts before it saves
// again (a crash inside a timed wake, a start that browns it out) - and only
// when that sleep and the saved tally together are within the 12 h.
constexpr uint32_t kSocMaxAgeS = 12u * 3600u;   // socstore::kMaxRestoreAgeS (SleepAuto.cpp asserts they agree)

/** The count as main.cpp reports it each pass (soc::Tracker). */
struct SocNote {
  bool     anchored;
  bool     restored;    // resumed at this boot, not anchored in it
  float    soc;         // percent
  uint8_t  kind;        // soc::AnchorKind
  uint32_t epoch;       // the anchor's wall clock, 0: not stamped
  float    refusedAs, refusedS;
  uint32_t uncountedS;  // a resumed figure: seconds asleep since its anchor (carriedSoc gives it; soc::Tracker keeps it)
};
inline SocNote noSoc() {
  SocNote n;
  n.anchored = false; n.restored = false; n.soc = NAN; n.kind = 0; n.epoch = 0; n.refusedAs = 0.0f; n.refusedS = 0.0f;
  n.uncountedS = 0;
  return n;
}
inline bool socNoteOk(const SocNote& n) {
  return n.anchored && isfinite(n.soc) && n.soc >= 0.0f && n.soc <= 100.0f && n.kind <= 2 &&
         isfinite(n.refusedAs) && isfinite(n.refusedS) && n.refusedS >= 0.0f;
}

/**
 * As the board goes down. `first`: the cycle's first sleep, which carries the count
 * as it stands. After that only a count anchored in THIS wake replaces what is
 * carried; a resumed one is the carried figure itself, so it stays as it was,
 * with the time asleep it had. `n.uncountedS` is that time for a figure resumed
 * before this cycle began (soc::Tracker keeps it across the full wake, SocStore
 * through a restart); a figure anchored this boot starts at 0.
 */
inline void carrySoc(Carry* c, const SocNote& n, bool first) {
  if (!first && (n.restored || !socNoteOk(n))) return;
  c->haveSoc = socNoteOk(n) ? 1 : 0;
  c->soc = c->haveSoc ? n.soc : 0.0f;
  c->socKind = c->haveSoc ? n.kind : 0;
  c->socEpoch = c->haveSoc ? n.epoch : 0u;
  c->socRefAs = c->haveSoc ? n.refusedAs : 0.0f;
  c->socRefS = c->haveSoc ? n.refusedS : 0.0f;
  c->socSleptS = (c->haveSoc && n.restored) ? n.uncountedS : 0u;
}

/** A sleep has ended: `sleptS` more seconds in which nothing was counted. */
inline void socSlept(Carry* c, uint32_t sleptS) {
  if (c->haveSoc != 1) return;
  c->socSleptS = c->socSleptS > UINT32_MAX - sleptS ? UINT32_MAX : c->socSleptS + sleptS;
}

/**
 * At the boot after: may the carried count be resumed? `sinceS` is sleep the
 * caller knows of that socSleptS does not hold yet (the one just ended, at most a
 * period: socSlept() adds the real figure later in the boot).
 */
inline bool carriedSoc(const Carry& c, uint32_t sinceS, SocNote* out) {
  if (c.haveSoc != 1 || !isfinite(c.soc) || c.soc < 0.0f || c.soc > 100.0f || c.socKind > 2) return false;
  if (c.socSleptS > kSocMaxAgeS || sinceS > kSocMaxAgeS - c.socSleptS) return false;
  if (out) {
    out->anchored = true; out->restored = true; out->soc = c.soc; out->kind = c.socKind; out->epoch = c.socEpoch;
    out->refusedAs = isfinite(c.socRefAs) ? c.socRefAs : 0.0f;
    out->refusedS = (isfinite(c.socRefS) && c.socRefS >= 0.0f) ? c.socRefS : 0.0f;
    out->uncountedS = c.socSleptS + sinceS;
  }
  return true;
}

// ---- the advertisement -------------------------------------------------------------------
//
// Manufacturer data in the SCAN RESPONSE, only during a timed wake: an awake board
// advertises exactly what 0.47.0 did. Company 0xFFFF is the Bluetooth SIG's "no
// company" value, so the marker byte says it is ours.
// [FF FF][B5][version][flags][period u16][window].
constexpr size_t  kAdvBytes   = 8;
constexpr uint8_t kAdvMarker  = 0xB5;
constexpr uint8_t kAdvVersion = 1;
constexpr uint8_t kAdvAutoOn   = 1 << 0;   // clear only when SleepNow started a sleep with automatic sleep off
constexpr uint8_t kAdvSleeping = 1 << 1;   // asleep: this is a timed wake, over within window seconds
inline void packAdv(uint8_t* b, bool autoOn, const Config& c) {
  b[0] = b[1] = 0xFF;
  b[2] = kAdvMarker;
  b[3] = kAdvVersion;
  b[4] = static_cast<uint8_t>((autoOn ? kAdvAutoOn : 0) | kAdvSleeping);
  b[5] = static_cast<uint8_t>(c.periodS & 0xFF);
  b[6] = static_cast<uint8_t>(c.periodS >> 8);
  b[7] = c.windowS;
}

/** A whole number of up to 5 digits and nothing else, for the console. */
inline bool parseCount(const char* s, uint32_t* out) {
  if (s == nullptr || *s == '\0') return false;
  uint32_t v = 0;
  size_t n = 0;
  for (; s[n] != '\0'; ++n) {
    if (n >= 5 || s[n] < '0' || s[n] > '9') return false;
    v = v * 10u + static_cast<uint32_t>(s[n] - '0');
  }
  *out = v;
  return true;
}

/** CHR_SLEEP byte 1. */
enum class State : uint8_t { Awake = 0, Window = 1, Armed = 2 };

}  // namespace sleepcycle
