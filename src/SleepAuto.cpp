// SleepAuto - see SleepAuto.h.

#include "SleepAuto.h"

#include <Arduino.h>
#include <Ble.h>
#include <Log.h>
#include <Preferences.h>
#include <esp_system.h>
#include <string.h>
#include <strings.h>

#include "../lib/Ble/src/BleWire.h"
#include "AdcSense.h"
#include "Console.h"
#include "Crc32.h"
#include "Live.h"
#include "ParkStore.h"
#include "Sampler.h"
#include "SleepMode.h"
#include "SocStore.h"
#include "Store.h"

using namespace sleepcycle;

// The carried state of charge is refused at the age SocStore refuses its own snapshot.
static_assert(sleepcycle::kSocMaxAgeS == static_cast<uint32_t>(socstore::kMaxRestoreAgeS),
              "SleepCycle.h kSocMaxAgeS must be socstore::kMaxRestoreAgeS");

SleepAutoClass SleepAuto;

namespace {
constexpr const char* kNs     = "bbsleep";
constexpr const char* kEn     = "en";    // u8 automatic sleep on
constexpr const char* kAfter  = "ah";    // u16 hours
constexpr const char* kPeriod = "ps";    // u16 seconds
constexpr const char* kWindow = "ws";    // u8 seconds
constexpr const char* kDelta  = "dm";    // u8 millivolts
constexpr const char* kIdle   = "id";    // u32 idle seconds, hourly
Preferences prefs;

// ⚠️ A POD, NEVER INITIALISED: the wake is a boot, and a constructor would wipe
// it before load() read it. Random after a power-on, hence the magic and CRC.
RTC_NOINIT_ATTR Carry g_carry;
// kIdleZeroMark while the idle clock has gone back to zero and NVS has not been told
// (SleepCycle.h, idleAtBoot). One word: anything else, power-on noise included, means no.
RTC_NOINIT_ATTR uint32_t g_idle_zero;

uint32_t carryCrc(const Carry& c) {
  return ota::crc32Update(0, reinterpret_cast<const uint8_t*>(&c), offsetof(Carry, crc));
}

// Written on the BLE task, taken on loopTask.
portMUX_TYPE  g_mux = portMUX_INITIALIZER_UNLOCKED;
Config        g_queued_cfg;
bool          g_cfg_queued = false;
bool          g_now_queued = false;

car::State carState() { return static_cast<car::State>(live::get().carState); }
bool is(const char* a, const char* b) { return a && strcasecmp(a, b) == 0; }
}  // namespace

// ---------------------------------------------------------------------------
//  boot
// ---------------------------------------------------------------------------

void SleepAutoClass::load() {
  nvs_open_ = prefs.begin(kNs, false);
  // isKey() first: an absent key logs a Preferences error (SocStore.cpp does the same).
  if (nvs_open_ && prefs.isKey(kEn)) {
    cfg_ = loadConfig(prefs.getUChar(kEn, 0), prefs.isKey(kAfter) ? prefs.getUShort(kAfter, 0) : 0,
                      prefs.isKey(kPeriod) ? prefs.getUShort(kPeriod, 0) : 0,
                      prefs.isKey(kWindow) ? prefs.getUChar(kWindow, 0) : 0,
                      prefs.isKey(kDelta) ? prefs.getUChar(kDelta, 0) : 0);
  }
  {
    const uint32_t savedIdle = (nvs_open_ && prefs.isKey(kIdle)) ? prefs.getUInt(kIdle, 0) : 0u;
    const esp_reset_reason_t why = esp_reset_reason();
    const bool powerLost = why == ESP_RST_POWERON || why == ESP_RST_BROWNOUT || why == ESP_RST_EXT;
    idle_.restore(savedIdle);
    // A start that browned the board out never got its zero into NVS: the flash is held through
    // the crank. zero() leaves the saved figure, so the zero is written as soon as it may be.
    if (idleAtBoot(savedIdle, powerLost, g_idle_zero == kIdleZeroMark) == 0u) idle_.zero();
  }

  Carry c;
  memcpy(&c, &g_carry, sizeof c);
  // ⚠️ SPENT AT ONCE. If this boot dies - a crank's brownout, a crash - the next
  // one is an ordinary boot that stays awake, never another cycle.
  g_carry.magic = 0;
  if (carrySane(c, carryCrc(c))) {
    if (esp_reset_reason() == ESP_RST_DEEPSLEEP) {
      carry_ = c;
      in_window_ = true;
    } else {
      last_wake_ = Wake::Reset;
    }
  }
  pushAdvert();
  if (in_window_)
    LOG.field("sleep cycle", "timed wake", carry_.wakes + 1u, "- on for", cfg_.windowS, "s in all unless something wakes it");
  else
    LOG.field("sleep cycle", cfg_.enabled ? "on" : "off", "- after", cfg_.afterH,
              "h with no phone and no change in the car, a wake every", cfg_.periodS, "s; so far", idle_.idleS() / 3600u, "h",
              last_wake_ == Wake::Reset ? "- the last cycle ended in a reset" : "");
}

void SleepAutoClass::probed() {
  if (!in_window_) return;
  if (!SleepMode.wokeThisBoot()) {   // the step report was lost: no probe to judge
    fullWake(Wake::Reset);
    return;
  }
  const uint32_t sleptMs = SleepMode.lastSleptMs();
  addMs(&carry_.elapsedS, &carry_.elapsedMs, sleptMs);
  addMs(&carry_.sleptS, &carry_.sleptMs, sleptMs);
  socSlept(&carry_, (sleptMs + 500u) / 1000u);   // nothing was counted in it: the carried figure is that much older
  ++carry_.wakes;
  if (carry_.decidedMs) {   // the wake before was a window too: how long it really took
    carry_.onMs   = SleepMode.lastOnMs();
    carry_.downMs = goingDownMs(carry_.onMs, carry_.decidedMs);
  }

  // The car was parked while the board slept: the clocks NVS holds are behind by that much.
  const uint32_t idle = carry_.idleS + carry_.elapsedS;
  if (idle > idle_.idleS()) idle_.credit(idle - idle_.idleS());
  const uint32_t park = carry_.parkS + carry_.elapsedS;
  park::Tracker& t = parkstore::tracker();
  if (park > t.quietSeconds()) t.credit(park - t.quietSeconds());

  Probe p;
  p.volts = SleepMode.lastVolts();
  p.amps  = SleepMode.lastAmps();
  const Wake w = judgeProbe(p, carry_.haveRef != 0, carry_.refV, cfg_, carry_.forced != 0);
  if (w != Wake::None) {
    LOG("Sleep:", p.volts, "V,", p.amps, "A; last wake", carry_.haveRef ? carry_.refV : NAN, "V");
    fullWake(w);
    return;
  }
  if (isfinite(p.volts)) {
    carry_.refV = p.volts;
    carry_.haveRef = 1;
  }
  rest_carry_s_ = carry_.restedS + carry_.elapsedS;
}

bool SleepAutoClass::takeCarriedSoc(SocNote* out) {
  // Only on a cycle's wake (load() took the carry), and once. The sleep that has
  // just ended is not in elapsedS yet - probed() adds it later in setup() - so
  // it is allowed for as a whole period.
  if (!in_window_ || soc_taken_ || out == nullptr) return false;
  soc_taken_ = true;
  // out->uncountedS, the figure's time asleep, goes to the tracker with the figure
  // (main.cpp, restoreUncounted): it comes back in noteSoc() for the next cycle's
  // first sleep, and SocStore saves it, so a restart in between does not lose it.
  if (!carriedSoc(carry_, cfg_.periodS, out)) return false;
  return true;
}

bool SleepAutoClass::takeCarriedPark(ParkNote* out) {
  if (!in_window_ || park_taken_ || out == nullptr) return false;
  park_taken_ = true;
  return carriedPark(carry_, out);
}

uint32_t SleepAutoClass::takeRestCarryMs() {
  if (rest_carry_s_ == 0) return 0;
  rest_taken_ = true;
  // millis() arithmetic wraps at 49.7 days; 40 is long past every rest window.
  constexpr uint32_t kMaxS = 40u * 86400u;
  const uint32_t s = rest_carry_s_ > kMaxS ? kMaxS : rest_carry_s_;
  rest_carry_s_ = 0;
  return s * 1000u;
}

// ---------------------------------------------------------------------------
//  every pass
// ---------------------------------------------------------------------------

EntryInputs SleepAutoClass::entryInputs(car::State st) const {
  EntryInputs in;
  in.st         = st;
  in.connected  = BLE.isConnected();
  in.measuring  = measuring_;
  in.advFault   = BLE.advertiserFaulted();
  in.maySleep   = SleepMode.ready(false);
  in.armed      = idle_.armed();
  in.idleS      = idle_.idleS();
  in.calmS      = idle_.calmS();
  in.sinceLinkS = BLE.secondsSinceLink();
  // The rest the OCV windows are timing (main.cpp's, carried rest included): a young one is
  // minutes from its 65-minute reading, and the sleep waits for it (SleepCycle.h, calmNeedS).
  in.restedS    = live::raw().resting ? live::raw().restedS : 0u;
  return in;
}

void SleepAutoClass::poll() {
  const uint32_t now = millis();
  const float dt = last_ms_ ? (now - last_ms_) / 1000.0f : 0.0f;
  last_ms_ = now;
  const car::State st = carState();

  Config q;
  bool haveCfg, haveNow;
  portENTER_CRITICAL(&g_mux);
  q = g_queued_cfg;
  haveCfg = g_cfg_queued;
  haveNow = g_now_queued;
  g_cfg_queued = g_now_queued = false;
  portEXIT_CRITICAL(&g_mux);
  if (haveCfg) setConfig(q);
  if (haveNow) requestNow(false);

  if (nvs_open_ && idle_.saveDue() && !Store.flashHeld()) {
    prefs.putUInt(kIdle, idle_.idleS());
    idle_.markSaved();
    g_idle_zero = 0;
  }

  if (in_window_) {
    // Counted from the controller's own event, part-way through setup(): a phone could connect then.
    const uint32_t advFor = BLE.advertisingForMs();
    if (advFor && !adv_seen_) { adv_seen_ = true; adv_ms_ = now - advFor; }
    WindowInputs in;
    in.onMs         = SleepMode.onMs();
    in.downMs       = carry_.downMs;
    in.advRunning   = adv_seen_;
    in.advForMs     = adv_seen_ ? now - adv_ms_ : 0u;
    in.connected    = BLE.isConnected();
    in.linked       = BLE.linkedThisBoot();
    in.console      = Console.used();
    in.st           = st;
    in.maySleep     = SleepMode.ready(carry_.forced != 0);
    const WindowStep s = windowStep(in, cfg_, carry_.forced != 0);
    if (s.step == Step::Wake) fullWake(s.why);
    if (s.step == Step::Sleep) {
      carry_.decidedMs = in.onMs;
      if (BLE.lastCall()) fullWake(Wake::Phone);
      else                goSleep();
    }
    return;
  }

  const Aggregates a = Sampler.snapshot();
  measuring_ = park::measuringOf(isfinite(a.volts), a.volts, AdcSense.isOnline(), Sampler.running());
  idle_.update(st, BLE.isConnected(), dt);
  // Back at zero, and NVS still holds the old figure (the flash is held around a crank):
  // RTC memory keeps the zero through the reset a weak battery causes on that crank.
  if (idle_.zeroPending()) g_idle_zero = kIdleZeroMark;
  if (st != car::State::Resting && st != car::State::Unknown) rest_carry_s_ = 0;

  if (now_pending_ && static_cast<int32_t>(now - now_due_ms_) >= 0) {
    now_pending_ = false;
    if (SleepMode.ready(now_force_)) startCycle(now_force_, true);
    else LOG("Sleep: not now -", SleepMode.refusal(now_force_));
    return;
  }
  const EntryInputs in = entryInputs(st);
  entry_ = entry(in, cfg_);
  told_  = entryAfterPhone(in, cfg_);
  if (entry_.hold == Hold::None) startCycle(false, false);
}

// ---------------------------------------------------------------------------
//  into and out of the cycle
// ---------------------------------------------------------------------------

void SleepAutoClass::startCycle(bool force, bool asked) {
  // Asked for, it drops the phone that asked. On its own, a phone arriving now wins.
  if (!asked && BLE.lastCall()) return;
  socstore::countSleep();
  memset(&carry_, 0, sizeof carry_);
  carry_.forced  = force ? 1 : 0;
  carry_.idleS   = idle_.idleS();
  carry_.parkS   = parkstore::tracker().quietSeconds();
  carry_.restedS = live::raw().resting ? live::raw().restedS : 0u;
  LOG("Sleep: going to sleep, a wake every", cfg_.periodS, "s", force ? "(forced: a bench cycle)" : "");
  goSleep();
}

void SleepAutoClass::goSleep() {
  // The cycle's first sleep is a whole period; after that the time on comes off it.
  const bool first = carry_.decidedMs == 0;
  const uint32_t on = first ? 0u : carry_.decidedMs + carry_.downMs;
  addMs(&carry_.elapsedS, &carry_.elapsedMs, on);
  // The state of charge goes down with the board (SleepCycle.h): SocStore saves
  // nothing in a timed wake, so this is the only place a wake's anchor survives.
  carrySoc(&carry_, soc_, first);
  carryPark(&carry_, park_);   // the park's sums too: they are the whole park's, not this wake's
  carry_.magic  = kCarryMagic;
  carry_.active = 1;
  carry_.crc    = carryCrc(carry_);
  memcpy(&g_carry, &carry_, sizeof carry_);
  SleepMode.sleepForCycle(sleepSeconds(cfg_, on), carry_.forced != 0);   // does not return
}

void SleepAutoClass::fullWake(Wake why) {
  in_window_ = false;
  last_wake_ = why;
  idle_.arm(cfg_.enabled && why != Wake::Reset);   // an hour of quiet is enough now, until the car is used
  // Only a wake that says nothing happened to the car keeps the rest going.
  if (why != Wake::Phone && why != Wake::Console && why != Wake::Advertiser && why != Wake::Blocked) rest_carry_s_ = 0;
  pushAdvert();
  LOG("Sleep: awake -", wakeName(why), "- after", carry_.sleptS, "s asleep in", carry_.wakes, "wakes");
}

void SleepAutoClass::pushAdvert() {
  uint8_t b[kAdvBytes];
  packAdv(b, cfg_.enabled, cfg_);
  BLE.setSleepAdvert(in_window_, in_window_ ? b : nullptr, in_window_ ? sizeof b : 0);
}

// ---------------------------------------------------------------------------
//  settings and commands
// ---------------------------------------------------------------------------

bool SleepAutoClass::queueConfig(const uint8_t* arg, size_t n) {
  Config c;
  if (!parseConfig(arg, n, &c)) return false;
  portENTER_CRITICAL(&g_mux);
  g_queued_cfg = c;
  g_cfg_queued = true;
  portEXIT_CRITICAL(&g_mux);
  return true;
}

void SleepAutoClass::queueNow() {
  portENTER_CRITICAL(&g_mux);
  g_now_queued = true;
  portEXIT_CRITICAL(&g_mux);
}

void SleepAutoClass::setConfig(const Config& c) {
  if (cfg_.enabled && !c.enabled) idle_.arm(false);
  cfg_ = c;
  bool ok = nvs_open_;
  if (nvs_open_) {
    // `en` LAST: a write cut part-way must not enable a half-written set.
    ok &= prefs.putUShort(kAfter, c.afterH) > 0;
    ok &= prefs.putUShort(kPeriod, c.periodS) > 0;
    ok &= prefs.putUChar(kWindow, c.windowS) > 0;
    ok &= prefs.putUChar(kDelta, c.deltaMv) > 0;
    ok &= prefs.putUChar(kEn, c.enabled ? 1 : 0) > 0;
  }
  pushAdvert();
  LOG("Sleep: automatic", c.enabled ? "ON" : "OFF", "- after", c.afterH, "h, every", c.periodS, "s, on for",
      c.windowS, "s, change", c.deltaMv, "mV", ok ? "(saved)" : "(NOT SAVED: NVS)");
}

void SleepAutoClass::requestNow(bool force) {
  if (!SleepMode.ready(force)) {
    LOG("Sleep: refused -", SleepMode.refusal(force));
    if (!force) LOG("Sleep: on a bench board, `sleep auto now force` waives the car state");
    return;
  }
  now_pending_ = true;
  now_force_   = force;
  now_due_ms_  = millis() + sleepmode::kFlushMs;   // the reply leaves over BLE first
  LOG("Sleep: starting in", sleepmode::kFlushMs, "ms. Disconnect the phone and keep it from reconnecting:",
      "a connection wakes the board for good");
}

void SleepAutoClass::printStatus() const {
  LOG("automatic sleep", cfg_.enabled ? "ON" : "OFF",
      idle_.armed() ? "- woken from a sleep: sleeps again after a quiet hour, until the car is used" : "");
  LOG("  first sleep after", cfg_.afterH, "h with no phone and no change in the car; then every", cfg_.periodS,
      "s it is on for", cfg_.windowS, "s in all");
  LOG("  wakes on a voltage change of", cfg_.deltaMv, "mV or more, up or down");
  LOG("  no phone and no change in the car:", idle_.idleS() / 60u, "min; resting", idle_.calmS() / 60u, "min");
  LOG("  waiting on:", holdName(entry_.hold));
  if (entry_.inS != kNotScheduled) LOG("  sleeps in", entry_.inS, "s if nothing changes");
  LOG("  last wake:", wakeName(last_wake_), "- slept", carry_.sleptS, "s in", carry_.wakes, "wakes");
  if (carry_.onMs) LOG("  time on per wake, measured on the last whole one:", carry_.onMs / 1000.0f, "s");
}

void SleepAutoClass::console(const char* arg) {
  if (!arg || !*arg) { printStatus(); return; }
  char buf[32];
  strncpy(buf, arg, sizeof buf - 1);
  buf[sizeof buf - 1] = '\0';
  char* val = strchr(buf, ' ');
  if (val) { *val++ = '\0'; while (*val == ' ') ++val; }

  if (is(buf, "now") && (!val || !*val || is(val, "force"))) { requestNow(is(val, "force")); return; }
  Config c = cfg_;
  uint32_t n = 0;
  bool ok = false;
  if ((is(buf, "on") || is(buf, "off")) && !val) { c.enabled = is(buf, "on"); ok = true; }
  else if (val && parseCount(val, &n)) {
    ok = true;
    if (is(buf, "after") && n <= kMaxAfterH)        c.afterH  = static_cast<uint16_t>(n);
    else if (is(buf, "every") && n <= kMaxPeriodS)  c.periodS = static_cast<uint16_t>(n);
    else if (is(buf, "window") && n <= kMaxWindowS) c.windowS = static_cast<uint8_t>(n);
    else if (is(buf, "change") && n <= kMaxDeltaMv) c.deltaMv = static_cast<uint8_t>(n);
    else ok = false;
  }
  if (ok && valid(c)) { setConfig(c); return; }
  LOG("usage: sleep auto                status");
  LOG("       sleep auto on | off       automatic sleep");
  LOG("       sleep auto now [force]    start sleeping now; force = bench board");
  LOG("       sleep auto after <h>      quiet hours before the first sleep (1..720)");
  LOG("       sleep auto every <s>      one wake per this long (20..600, at least the window + 10)");
  LOG("       sleep auto window <s>     time on per wake, restart included (3..30)");
  LOG("       sleep auto change <mV>    a voltage change that wakes it (5..200)");
}

void SleepAutoClass::pack(uint8_t* b) const {
  wire::SleepStateInputs in = {};
  in.state  = static_cast<uint8_t>(in_window_ ? State::Window : idle_.armed() ? State::Armed : State::Awake);
  in.autoOn = cfg_.enabled;
  in.forced = carry_.forced != 0;
  in.lastWake = static_cast<uint8_t>(last_wake_);
  in.afterH = cfg_.afterH;
  in.periodS = cfg_.periodS;
  in.windowS = cfg_.windowS;
  in.deltaMv = cfg_.deltaMv;
  in.sleepsInS = in_window_ ? kNotScheduled : told_.inS;
  in.sleptS = carry_.sleptS;
  in.wakes  = carry_.wakes;
  in.hold   = static_cast<uint8_t>(in_window_ ? Hold::None : told_.hold);
  wire::packSleepState(in, b);
}
