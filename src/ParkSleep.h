// Park sleep: how much of the radio, the LED and (opt-in, unproven) the ADC a
// long-parked board may turn down, and what wakes it. docs/PLAN_PARK_SLEEP.md.
//
// PURE, NO ARDUINO, gnu++11, so test/parksleep_vectors.cpp can drive whole
// multi-week parks on a host. main.cpp feeds it once per loop pass; Ble.cpp maps
// its answer onto the advertiser; StatusLed turns the steady green off.
//
// THE THREE TIERS (park::Tier):
//   Awake   today's behaviour, exactly. Every state that is not parked is Awake.
//   Light   >= lightDays (3) of Resting/ParkedActive with no crank and no charge:
//           Resting advertises at 5.0-6.0 s instead of 2.0-2.5 s, the steady
//           green LED goes dark. Nothing measured changes.
//   Silent  >= silentDays (7), Resting, and NOTHING TO REPORT (no decline since
//           the Light snapshot, not low, no fault, no Rin alarm, ADC measuring,
//           no phone link for 15 min): BLE ADVERTISING STOPS ENTIRELY.
//
// ⚠️ "BLE OFF" IS A PROPERTY OF THE RADIO ONLY, NEVER OF THE MCU OR THE ADC, AND
// THAT IS THE ONLY THING THAT MAKES IT SAFE. Ble.cpp's own rule is "slowly,
// never off": the board has no second radio, no button on a GPIO, and the two
// pins that could have woken it (P3T1755 ALERT, MAX40056 COP) are unconnected
// (docs/HARDWARE_FINDINGS.md). The wake path here is therefore NOT new hardware:
// it is the car::Classifier, which runs on every continuous ADC conversion and
// already drives applyAdvertisingRate() on every state edge. So in Silent the
// MCU never sleeps and the ADC is never duty-cycled (duty() below returns
// continuous for Silent even with the opt-in on), and the first sample that sees
// a door-open load (>= 0.5 A, ParkedActive), a key (KeyOn), a crank or a charge
// puts this back to Awake/Light IN THE SAME PASS, and the advertiser restarts
// before loop() returns. An ADC that is offline, stalled or not converting is
// `measuring == false`, which refuses Silent: a board that cannot see the car
// must not stop being reachable. Silent also requires a finite rest-voltage SOC,
// because the decline check below is what can bring it back.
//
// ⚠️ SLEEP NEVER SUPPRESSES AN ALERT. A fault, a latched Rin jump, an SOC drop of
// declinePct since the Light snapshot, or a rest-voltage SOC under lowSocPct
// sets watch(): Silent is refused, and a Resting board in Light advertises at
// the ParkedActive rate (500-750 ms) instead of stretching - that is exactly when
// the phone needs to find it. With no WiFi (BB_WIFI=0) and no other radio,
// advertising IS the alert path; a silent board can tell nobody anything, which
// is why "nothing to report" is a condition of Silent rather than a side effect.

#pragma once
#include <math.h>
#include <stdint.h>
#include "CarState.h"

namespace park {

enum class Tier : uint8_t { Awake = 0, Light = 1, Silent = 2 };

inline const char* tierName(Tier t) {
  switch (t) {
    case Tier::Light:  return "light";
    case Tier::Silent: return "silent";
    default:           return "awake";
  }
}

/* ------------------------------------------------------------------ *
 * Advertising intervals, in the BLE spec's 0.625 ms units. The first three are
 * Ble.cpp's table before this change, moved here so it is pinned.
 * maxU == 0 means "not advertising" (Silent only).
 * ------------------------------------------------------------------ */
struct Adv {
  uint16_t minU, maxU;
  bool off() const { return maxU == 0; }
};
inline bool operator==(const Adv& a, const Adv& b) { return a.minU == b.minU && a.maxU == b.maxU; }
inline bool operator!=(const Adv& a, const Adv& b) { return !(a == b); }

constexpr uint16_t kAdvFastMin   = 160,  kAdvFastMax   = 240;    // 100-150 ms: someone is at the car
constexpr uint16_t kAdvMediumMin = 800,  kAdvMediumMax = 1200;   // 500-750 ms: ParkedActive, or watch
constexpr uint16_t kAdvSlowMin   = 3200, kAdvSlowMax   = 4000;   // 2.0-2.5 s: Resting, today
/**
 * 5.0-6.0 s in Light. The spec allows up to 10.24 s (16384 units); 6 s keeps a
 * phone's foreground scan to one or two advertising events (~6-12 s) when
 * somebody finally opens the app beside the car. Using the advertiser's own
 * per-event cost from Ble.cpp (130 mA for ~1.5 ms; 4.5 ms if its "100 ms ->
 * 4.5 % duty" line is taken instead), 2.25 s mean costs 0.087-0.26 mA and 5.5 s
 * mean 0.035-0.11 mA: Light saves 0.05-0.15 mA on the radio. Small; the LED is
 * the bigger Light saving (docs/PLAN_PARK_SLEEP.md section 3).
 */
constexpr uint16_t kAdvLightMin  = 8000, kAdvLightMax  = 9600;
static_assert(kAdvLightMax <= 16384, "BLE advertising interval ceiling is 10.24 s");

inline Adv advFast()   { return Adv{kAdvFastMin,   kAdvFastMax}; }
inline Adv advMedium() { return Adv{kAdvMediumMin, kAdvMediumMax}; }
inline Adv advSlow()   { return Adv{kAdvSlowMin,   kAdvSlowMax}; }
inline Adv advLight()  { return Adv{kAdvLightMin,  kAdvLightMax}; }
inline Adv advOff()    { return Adv{0, 0}; }

/**
 * The advertising interval for a car state, a park tier and the watch flag.
 *
 * ⚠️ EVERY NON-PARKED STATE IS FAST WHATEVER THE TIER SAYS. Tracker::update()
 * already returns Awake for them, but this does not rely on it: a caller that
 * passed a stale Silent with State::KeyOn still gets 100-150 ms. With Tier::Awake
 * this is Ble.cpp's table before 0.47.0, cell for cell (pinned).
 */
inline Adv advFor(car::State st, Tier tier, bool watch) {
  switch (st) {
    case car::State::Charging:
    case car::State::Cranking:
    case car::State::KeyOn:
    case car::State::RunningNotCharging:
      return advFast();
    case car::State::ParkedActive:
      return advMedium();
    case car::State::Resting:
      if (tier == Tier::Awake) return advSlow();
      if (watch)               return advMedium();   // something to report: be easy to find
      return tier == Tier::Silent ? advOff() : advLight();
    default:                                          // Unknown: boot, never silent
      return advSlow();
  }
}

/**
 * The ADC duty for a state and tier.
 *
 * ⚠️ WITH adcDutyOptIn FALSE (THE DEFAULT) THIS IS car::dutyFor(), WHICH IS
 * CONTINUOUS IN EVERY STATE - the 2026-09-25 decision is untouched. The opt-in
 * applies car::dutyForWhenProven() ONLY in Light: never Awake, never Silent,
 * because Silent's only wake path is the classifier seeing every conversion.
 *
 * ⚠️⚠️ DO NOT TURN adcDutyOptIn ON IN A CAR UNTIL CHRIS HAS SOAKED IT ON A BENCH
 * BOARD. STANDBY/WAKEUP made a real ADS131M02 come back converting ALL-ZERO
 * counts with a passing CRC (src/CarState.h above dutyFor(), docs/
 * HARDWARE_FINDINGS.md "STANDBY duty-cycling is disabled"); AdcSense's zero-frame
 * watchdog is the net, not the fix. Before this flag is ever set: many real
 * park/wake cycles, each confirming wake() restored REAL readings (not zeros,
 * not a re-init by the watchdog). No host test can show that. It is
 * console-only (USB), refused over the remote console (RemoteConsole.h).
 */
inline car::Duty duty(car::State st, Tier tier, bool adcDutyOptIn) {
  if (adcDutyOptIn && tier == Tier::Light) return car::dutyForWhenProven(st);
  return car::dutyFor(st);
}

/* ------------------------------------------------------------------ *
 * Configuration (NVS "bbpark", console `park ...`, also over the app's remote
 * console 0x19 except `park adcduty`).
 * ------------------------------------------------------------------ */
struct Config {
  bool     enabled       = true;    // false: Awake for ever, today's board
  uint16_t lightDays     = 3;       // CHRIS TO CONFIRM
  bool     silentEnabled = true;    // CHRIS TO CONFIRM (he asked for it; see the plan)
  uint16_t silentDays    = 7;       // CHRIS TO CONFIRM
  uint8_t  declinePct    = 5;       // SOC points lost since the Light snapshot
  uint8_t  lowSocPct     = 50;      // rest-voltage SOC under this is always watch
  bool     adcDutyOptIn  = false;   // ⚠️ see duty(): unproven on hardware
};

constexpr uint16_t kMinDays = 1, kMaxDays = 120;
constexpr uint8_t  kMinDeclinePct = 2, kMaxDeclinePct = 50;
constexpr uint8_t  kMaxLowSocPct = 90;

/** Bring a stored or typed configuration into range: days 1..120, silent >= light, decline 2..50, low <= 90. */
inline Config sanitize(Config c) {
  if (c.lightDays < kMinDays) c.lightDays = kMinDays;
  if (c.lightDays > kMaxDays) c.lightDays = kMaxDays;
  if (c.silentDays < c.lightDays) c.silentDays = c.lightDays;
  if (c.silentDays > kMaxDays) c.silentDays = kMaxDays;
  if (c.declinePct < kMinDeclinePct) c.declinePct = kMinDeclinePct;
  if (c.declinePct > kMaxDeclinePct) c.declinePct = kMaxDeclinePct;
  if (c.lowSocPct > kMaxLowSocPct) c.lowSocPct = kMaxLowSocPct;
  return c;
}

/**
 * A phone link (connect or disconnect), a boot, or any time out of Resting (a
 * key, a door, a load) this recent keeps the board advertising: 15 minutes for
 * somebody who just used the car or the app to come back to it.
 */
constexpr uint32_t kLinkGraceS = 900;
/** The no-drive counter is written to NVS at most this often while it only grows. */
constexpr uint32_t kSaveEveryS = 3600;

/** Why the board is not Silent (the console prints it). */
enum class Hold : uint8_t {
  None = 0, Disabled, NotParked, TooSoon, SilentOff, NotResting, Link, Recent, NotMeasuring, Alert,
  Declined, LowSoc, NoSoc,
};
inline const char* holdName(Hold h) {
  switch (h) {
    case Hold::None:         return "none (silent)";
    case Hold::Disabled:     return "park sleep off";
    case Hold::NotParked:    return "car not parked";
    case Hold::TooSoon:      return "not parked long enough";
    case Hold::SilentOff:    return "silent tier off";
    case Hold::NotResting:   return "a load is on (parked-active)";
    case Hold::Link:         return "phone link or boot in the last 15 min";
    case Hold::Recent:       return "out of Resting in the last 15 min";
    case Hold::NotMeasuring: return "ADC not measuring";
    case Hold::Alert:        return "fault or alarm raised";
    case Hold::Declined:     return "SOC declined since the snapshot";
    case Hold::LowSoc:       return "SOC low";
    default:                 return "no rest-voltage SOC";
  }
}

/** One loop pass's view of the board. */
struct Inputs {
  car::State st        = car::State::Unknown;
  float      dtS       = 0.0f;
  bool       connected = false;
  uint32_t   sinceLinkS = 0;      // since boot or the last connect/disconnect
  bool       measuring = false;   // ADC online, sampler running, conversions arriving
  bool       alert     = false;   // Fault.any(), the Rin jump latch
  float      voltSoc   = NAN;     // est::socFromOcv(rest volts, chem, temp); NaN = unknown
  float      countSoc  = NAN;     // the coulomb SOC when anchored; NaN otherwise
};

inline bool isDrive(car::State s) {
  return s == car::State::Cranking || s == car::State::Charging || s == car::State::RunningNotCharging;
}
inline bool isParked(car::State s) {
  return s == car::State::Resting || s == car::State::ParkedActive;
}

/**
 * The no-drive clock, the tier-entry snapshot and the decline latch.
 *
 * ⚠️ THE DECLINE SIGNAL IS THE REST VOLTAGE FIRST. After days of rest the
 * terminal voltage is the OCV, and est::socFromOcv turns it into SOC without the
 * current channel - whose zero on an installed car can be +/-200 mA off and
 * integrate to ~8 % a day (CLAUDE.md). The coulomb SOC is checked too, but only
 * when anchored, and it can only ADD a decline (a false one keeps the board
 * advertising, the safe direction). Both latch until the next drive: SOC does
 * not come back on its own while parked, and a latch cannot flap at the
 * threshold on a cold night.
 */
class Tracker {
 public:
  void restore(uint32_t quietS, float snapVolt, float snapCount) {
    quiet_s_ = quietS; frac_ = 0.0f;
    snap_v_ = snapVolt; snap_c_ = snapCount;
    saved_quiet_s_ = quietS;
    declined_ = low_ = false;
  }

  Tier update(const Config& cfgIn, const Inputs& in) {
    const Config cfg = sanitize(cfgIn);
    if (isDrive(in.st)) {
      // A crank, a charge or a run: the car has been used. Everything resets
      // and is persisted at once (the glue waits only for the flash hold).
      if (quiet_s_ != 0 || isfinite(snap_v_) || isfinite(snap_c_) || declined_ || low_) force_save_ = true;
      quiet_s_ = 0; frac_ = 0.0f;
      snap_v_ = snap_c_ = NAN;
      declined_ = low_ = false;
    }
    // Seconds of uninterrupted Resting: any other state (a key, a door) restarts it.
    if (in.st != car::State::Resting) calm_s_ = 0.0f;
    else if (in.dtS > 0.0f && isfinite(in.dtS) && calm_s_ < 1e6f) calm_s_ += in.dtS;
    if (!isDrive(in.st) && isParked(in.st) && in.dtS > 0.0f && isfinite(in.dtS)) {
      frac_ += in.dtS;
      if (frac_ >= 1.0f) {
        const uint32_t whole = (uint32_t)frac_;
        frac_ -= (float)whole;
        quiet_s_ = (quiet_s_ > UINT32_MAX - whole) ? UINT32_MAX : quiet_s_ + whole;
      }
    }

    const bool pastLight = quiet_s_ >= (uint32_t)cfg.lightDays * 86400u;
    if (pastLight) {
      // The tier-entry snapshot: the first finite value once Light is reached.
      if (!isfinite(snap_v_) && isfinite(in.voltSoc))  { snap_v_ = in.voltSoc;  force_save_ = true; }
      if (!isfinite(snap_c_) && isfinite(in.countSoc)) { snap_c_ = in.countSoc; force_save_ = true; }
      const float dv = (isfinite(snap_v_) && isfinite(in.voltSoc))  ? snap_v_ - in.voltSoc  : 0.0f;
      const float dc = (isfinite(snap_c_) && isfinite(in.countSoc)) ? snap_c_ - in.countSoc : 0.0f;
      drop_ = dv > dc ? dv : dc;
      if (drop_ >= (float)cfg.declinePct) declined_ = true;
      float lowest = NAN;
      if (isfinite(in.voltSoc)) lowest = in.voltSoc;
      if (isfinite(in.countSoc) && (!isfinite(lowest) || in.countSoc < lowest)) lowest = in.countSoc;
      if (isfinite(lowest) && lowest < (float)cfg.lowSocPct) low_ = true;
    } else {
      drop_ = 0.0f;
    }

    alert_ = in.alert;
    watch_ = pastLight && (declined_ || low_ || alert_);

    if (!cfg.enabled)                               { hold_ = Hold::Disabled;     tier_ = Tier::Awake; }
    else if (!isParked(in.st))                      { hold_ = Hold::NotParked;    tier_ = Tier::Awake; }
    else if (!pastLight)                            { hold_ = Hold::TooSoon;      tier_ = Tier::Awake; }
    else {
      tier_ = Tier::Light;
      if (!cfg.silentEnabled)                                          hold_ = Hold::SilentOff;
      else if (quiet_s_ < (uint32_t)cfg.silentDays * 86400u)           hold_ = Hold::TooSoon;
      else if (in.st != car::State::Resting)                           hold_ = Hold::NotResting;
      else if (in.connected || in.sinceLinkS < kLinkGraceS)            hold_ = Hold::Link;
      else if (calm_s_ < (float)kLinkGraceS)                           hold_ = Hold::Recent;
      else if (!in.measuring)                                          hold_ = Hold::NotMeasuring;
      else if (alert_)                                                 hold_ = Hold::Alert;
      else if (declined_)                                              hold_ = Hold::Declined;
      else if (low_)                                                   hold_ = Hold::LowSoc;
      else if (!isfinite(in.voltSoc) || !isfinite(snap_v_))            hold_ = Hold::NoSoc;
      else                                                           { hold_ = Hold::None; tier_ = Tier::Silent; }
    }
    return tier_;
  }

  Tier     tier() const         { return tier_; }
  /** Something to report while parked long: Silent refused, Resting advertises at the medium rate. */
  bool     watch() const        { return watch_; }
  Hold     hold() const         { return hold_; }
  bool     declined() const     { return declined_; }
  bool     low() const          { return low_; }
  float    dropPct() const      { return drop_; }
  uint32_t quietSeconds() const { return quiet_s_; }
  float    snapVolt() const     { return snap_v_; }
  float    snapCount() const    { return snap_c_; }

  /** Should the glue write the counter and snapshot to NVS now? */
  bool saveDue() const {
    return force_save_ || (quiet_s_ >= saved_quiet_s_ + kSaveEveryS) || quiet_s_ < saved_quiet_s_;
  }
  void markSaved() { force_save_ = false; saved_quiet_s_ = quiet_s_; }
  /** `park reset`: start the no-drive clock again, as a drive would. */
  void resetClock() {
    quiet_s_ = 0; frac_ = 0.0f; snap_v_ = snap_c_ = NAN; declined_ = low_ = false; force_save_ = true;
  }

 private:
  uint32_t quiet_s_ = 0;
  float    frac_ = 0.0f;
  float    snap_v_ = NAN, snap_c_ = NAN;
  float    drop_ = 0.0f;
  float    calm_s_ = 0.0f;
  bool     declined_ = false, low_ = false, alert_ = false, watch_ = false;
  bool     force_save_ = false;
  uint32_t saved_quiet_s_ = 0;
  Tier     tier_ = Tier::Awake;
  Hold     hold_ = Hold::TooSoon;
};

/** Snapshot SOC to NVS: tenths of a percent, 0xFFFF = none. */
inline uint16_t encodeSnap(float pct) {
  if (!isfinite(pct)) return 0xFFFFu;
  const float c = pct < 0.0f ? 0.0f : (pct > 100.0f ? 100.0f : pct);
  return (uint16_t)lroundf(c * 10.0f);
}
inline float decodeSnap(uint16_t v) { return v > 1000u ? NAN : (float)v / 10.0f; }

}  // namespace park
