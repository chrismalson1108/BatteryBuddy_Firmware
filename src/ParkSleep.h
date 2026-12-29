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

/* ------------------------------------------------------------------ *
 * THE FAILSAFES (0.47.0 review, Chris 2026-12-28: "a board must never end up
 * permanently invisible" - there is no re-flash path for the boards in cars).
 *
 * 1. BEACON. Silent is never total: every kBeaconPeriodS it advertises for
 *    kBeaconWindowS at the medium rate (500-750 ms, ~40-60 events), so a phone
 *    that is scanning finds it within about a second of the window opening.
 *    Cost: the medium rate draws 0.31-0.94 mA on the 3.3 V rail by Ble.cpp's own
 *    per-event model (plan section 3); for 30 s in 1800 s that averages
 *    0.005-0.016 mA, which keeps ~94 % of Silent's 0.087-0.26 mA saving.
 *    Somebody who opens the app beside a silent car waits at most 30 minutes
 *    without touching it - or opens a door.
 * 2. HARD CAP. Silent ends for good (Light, 5-6 s) once the park has lasted
 *    silentDays + kSilentMaxDays (7 + 14 = 21 days by default), until the next
 *    drive. Measured on the persisted no-drive clock, so a reboot cannot extend
 *    it. Fourteen days of Silent saves at most 0.03-0.09 Ah; past three weeks a
 *    car is more likely to be checked than driven, and being findable is worth
 *    more than 0.1-0.26 mA.
 * 3. ADVERTISER FAULT. Any start that failed or timed out since the last drive
 *    (AdvGate::everFailed) refuses Silent until the next drive: a board whose
 *    radio has misbehaved once does not get to switch it off again.
 * 4. REBOOT INTO ADVERTISING. A boot counts as a link (kLinkGraceS) and resets
 *    the calm clock, so every boot advertises for at least 15 minutes, whatever
 *    NVS says. AdvGate reboots the board as the last resort when starts keep
 *    failing (kRebootAfterFails).
 * ------------------------------------------------------------------ */
constexpr uint32_t kBeaconPeriodS = 1800;
constexpr uint32_t kBeaconWindowS = 30;
constexpr uint32_t kSilentMaxDays = 14;

/** Why the board is not Silent (the console prints it). */
enum class Hold : uint8_t {
  None = 0, Disabled, NotParked, TooSoon, SilentOff, NotResting, Link, Recent, NotMeasuring, Alert,
  Declined, LowSoc, NoSoc, Capped, AdvFault,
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
    case Hold::Capped:       return "silent for its maximum - Light until the next drive";
    case Hold::AdvFault:     return "an advertising start failed since the last drive";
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
  bool       advFault  = false;   // AdvGate::everFailed(): a start failed or timed out
};

/**
 * Is the board seeing the car? A conversion this pass, above 1 V (the all-zero
 * STANDBY failure reads 0 V and a disconnected divider near 0), the ADC online
 * and the sampler running. False refuses Silent: a board that cannot see the
 * car must not stop being reachable.
 */
inline bool measuringOf(bool haveReading, float volts, bool adcOnline, bool samplerRunning) {
  return haveReading && isfinite(volts) && volts > 1.0f && adcOnline && samplerRunning;
}
/** Any raised fault (ADC, temperature, BLE, current sign) or the latched Rin jump. */
inline bool alertOf(bool faultAny, bool rinJumped) { return faultAny || rinJumped; }
/** Seconds between two millis() stamps, correct across the 49.7-day wrap. */
inline float elapsedS(uint32_t nowMs, uint32_t thenMs) { return (float)(uint32_t)(nowMs - thenMs) / 1000.0f; }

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
    calm_s_ = silent_s_ = 0.0f;        // a boot is never calm: every boot advertises first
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
      adv_fault_ = false;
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
    if (in.advFault) adv_fault_ = true;           // latched until the next drive
    watch_ = pastLight && (declined_ || low_ || alert_);
    const bool capped = quiet_s_ >= ((uint32_t)cfg.silentDays + kSilentMaxDays) * 86400u;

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
      else if (capped)                                                 hold_ = Hold::Capped;
      else if (adv_fault_)                                             hold_ = Hold::AdvFault;
      else                                                           { hold_ = Hold::None; tier_ = Tier::Silent; }
    }
    // The beacon clock runs only while Silent, from the moment it was entered.
    if (tier_ == Tier::Silent) {
      if (in.dtS > 0.0f && isfinite(in.dtS)) silent_s_ += in.dtS;
      if (silent_s_ >= (float)kBeaconPeriodS) silent_s_ -= (float)kBeaconPeriodS;
      beacon_ = silent_s_ < (float)kBeaconWindowS;
    } else {
      silent_s_ = 0.0f;
      beacon_ = false;
    }
    return tier_;
  }

  /**
   * Parked time that passed while the board was in deep sleep (0.48.0,
   * SleepCycle.h). Added to the clock only, NOT to what NVS is known to hold, so
   * the hourly save still comes due.
   */
  void credit(uint32_t s) { quiet_s_ = quiet_s_ > UINT32_MAX - s ? UINT32_MAX : quiet_s_ + s; }

  Tier     tier() const         { return tier_; }
  /** Something to report while parked long: Silent refused, Resting advertises at the medium rate. */
  bool     watch() const        { return watch_; }
  /** Silent's failsafe window: advertise at the medium rate now (pass watch() || beacon() to BLE). */
  bool     beacon() const       { return beacon_; }
  bool     advFault() const     { return adv_fault_; }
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
    quiet_s_ = 0; frac_ = 0.0f; snap_v_ = snap_c_ = NAN; declined_ = low_ = false; adv_fault_ = false; force_save_ = true;
  }

 private:
  uint32_t quiet_s_ = 0;
  float    frac_ = 0.0f;
  float    snap_v_ = NAN, snap_c_ = NAN;
  float    drop_ = 0.0f;
  float    calm_s_ = 0.0f;
  float    silent_s_ = 0.0f;
  bool     beacon_ = false, adv_fault_ = false;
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

/**
 * What NVS held, each field with whether its key existed. ParkStore reads the
 * keys into this; loadConfig() decides. Missing keys take the defaults, any
 * value at all is brought into range, so a missing, half-written or corrupted
 * namespace can never make an invalid configuration.
 */
struct StoredConfig {
  bool hasEn = false, hasLd = false, hasSe = false, hasSd = false, hasDp = false, hasLp = false, hasAd = false;
  uint8_t en = 1, se = 1, dp = 5, lp = 50, ad = 0;
  uint16_t ld = 3, sd = 7;
};
inline Config loadConfig(const StoredConfig& s) {
  Config c;
  if (s.hasEn) c.enabled       = s.en != 0;
  if (s.hasLd) c.lightDays     = s.ld;
  if (s.hasSe) c.silentEnabled = s.se != 0;
  if (s.hasSd) c.silentDays    = s.sd;
  if (s.hasDp) c.declinePct    = s.dp;
  if (s.hasLp) c.lowSocPct     = s.lp;
  // ⚠️ ONLY EXACTLY 1 TURNS THE UNPROVEN OPT-IN ON. A corrupted byte must
  // fail to the safe side here, unlike `en`, whose safe side is "on".
  if (s.hasAd) c.adcDutyOptIn  = s.ad == 1;
  return sanitize(c);
}

/* ------------------------------------------------------------------ *
 * The advertiser, as a pure state machine (0.47.0 review).
 *
 * ⚠️ BLEAdvertising::start() RETURNS void AND SWALLOWS EVERY ERROR (it logs and
 * returns), and the controller reports the real outcome later, asynchronously,
 * as ESP_GAP_BLE_ADV_START_COMPLETE_EVT. So "I called start()" is not "it is
 * advertising". Ble.cpp counts the GAP completion events on the host task and
 * feeds them in here on loopTask; this decides, once per pass, whether to stop
 * and/or start, and never believes the radio is up without the controller
 * saying so:
 *   - a start with no completion within kStartTimeoutMs is a failure;
 *   - a failure retries after 1, 2, 4 ... 32 s (kRetryMaxMs);
 *   - kRebootAfterFails failures in a row, with the board up kRebootMinUptimeMs,
 *     asks Ble.cpp to reboot - every boot advertises (the last resort, because
 *     a board that cannot advertise is unreachable and there is no re-flash);
 *   - a start that completes while a phone is connected (the race between
 *     loopTask and the connect callback) is stopped: one session at a time.
 * Ble.cpp calls step() on EVERY loop pass, so whatever happened, the next
 * pass converges on `want` - nothing waits for a state edge.
 * ------------------------------------------------------------------ */
constexpr uint32_t kStartTimeoutMs    = 2000;
constexpr uint32_t kRetryMaxMs        = 32000;
constexpr uint8_t  kRebootAfterFails  = 8;          // ~1+2+4+8+16+32+32 s = ~95 s of failing, plus timeouts
constexpr uint32_t kRebootMinUptimeMs = 600000;     // never reboot-loop faster than every 10 minutes
/** While the controller is not KNOWN idle and nothing should advertise, re-send a stop this often. */
constexpr uint32_t kStopRepeatMs      = 10000;

class AdvGate {
 public:
  static constexpr uint8_t kStop = 1, kStart = 2;   // step()'s bits; both = stop, then start

  /** The interval to run now; uint8 of kStop|kStart for Ble.cpp to execute, in that order. */
  uint8_t step(Adv want, bool connected, uint32_t nowMs) {
    uint8_t act = 0;
    if (connected) {
      // The controller stops advertising for a connection. A start that was in
      // flight and completed after the connect is advertising beside a live
      // session: stop it. Nothing starts while connected.
      if (running_) { act |= kStop; running_ = false; }
      pending_ = false;
      return act;
    }
    if (pending_ && (uint32_t)(nowMs - issued_ms_) >= kStartTimeoutMs) {
      pending_ = false;
      fail(nowMs);
    }
    // ⚠️ "NOT RUNNING" IS NOT "KNOWN IDLE". A start whose completion was lost or
    // timed out may have started the radio anyway (found by the fuzz in
    // test/parksleep_vectors.cpp): only a STOP_COMPLETE proves the controller
    // idle, so every change of interval, and every pass that wants nothing
    // while that proof is missing, sends a stop.
    if (want != applied_) {
      if (running_ || pending_ || !idle_known_) { act |= kStop; stop_ms_ = nowMs; }
      running_ = pending_ = false;
      applied_ = want;
      next_try_ms_ = nowMs;          // a new interval is tried at once, failures or not
    }
    if (applied_.off()) {
      if (running_) { act |= kStop; running_ = false; stop_ms_ = nowMs; }   // a late start completed
      else if (!idle_known_ && !(act & kStop) && (uint32_t)(nowMs - stop_ms_) >= kStopRepeatMs) {
        act |= kStop; stop_ms_ = nowMs;
      }
      return act;
    }
    if (!running_ && !pending_ && (int32_t)(nowMs - next_try_ms_) >= 0) {
      // After a failure the controller's state is not known: stop first (a stop
      // when idle only completes with an error status, which changes nothing).
      if (fails_ > 0 || !idle_known_) act |= kStop;
      act |= kStart;
      pending_ = true;
      idle_known_ = false;
      issued_ms_ = nowMs;
      ++starts_;
    }
    return act;
  }
  /** ESP_GAP_BLE_ADV_START_COMPLETE_EVT. */
  void onStartComplete(bool ok, uint32_t nowMs) {
    pending_ = false;
    idle_known_ = false;
    if (ok) { running_ = true; fails_ = 0; }
    else    { running_ = false; fail(nowMs); }
  }
  /** ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT, or a connect (the controller stopped it). */
  void onStopped() { running_ = false; idle_known_ = true; }
  /** A disconnect: the controller is not advertising; the next step() starts. */
  void onDisconnect(uint32_t nowMs) { running_ = pending_ = false; next_try_ms_ = nowMs; }

  bool     running() const     { return running_; }
  bool     pending() const     { return pending_; }
  Adv      applied() const     { return applied_; }
  uint8_t  failStreak() const  { return fails_; }
  uint32_t failures() const    { return total_fails_; }
  uint32_t starts() const      { return starts_; }
  /** Any start failed or timed out since clearEverFailed() (a drive). park::Inputs.advFault. */
  bool     everFailed() const  { return ever_failed_; }
  void     clearEverFailed()   { ever_failed_ = false; }
  /** The last resort: starts keep failing and the board has been up long enough not to loop. */
  bool shouldReboot(uint32_t uptimeMs) const {
    return fails_ >= kRebootAfterFails && uptimeMs >= kRebootMinUptimeMs && !applied_.off();
  }

 private:
  void fail(uint32_t nowMs) {
    if (fails_ < 255) ++fails_;
    ++total_fails_;
    ever_failed_ = true;
    const uint8_t sh = fails_ > 6 ? 5 : (uint8_t)(fails_ - 1);
    uint32_t backoff = 1000u << sh;
    if (backoff > kRetryMaxMs) backoff = kRetryMaxMs;
    next_try_ms_ = nowMs + backoff;
  }
  Adv      applied_ = { 0xFFFF, 0xFFFF };   // nothing yet: the first step() applies want
  bool     running_ = false, pending_ = false, ever_failed_ = false;
  bool     idle_known_ = true;                // a STOP_COMPLETE (or boot) since the last start
  uint32_t stop_ms_ = 0;
  uint8_t  fails_ = 0;
  uint32_t total_fails_ = 0, starts_ = 0;
  uint32_t issued_ms_ = 0, next_try_ms_ = 0;
};

}  // namespace park
