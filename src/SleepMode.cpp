// SleepMode.cpp - the deep-sleep sequence, every step printed and timed. The
// decisions and arithmetic are in SleepPolicy.h; the header says what the
// sequence does, and in what order.

#include "SleepMode.h"

#include <SPI.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <esp_ota_ops.h>
#include <esp_private/esp_clk.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <soc/rtc.h>
#include <string.h>
#include <type_traits>
#include <Ble.h>
#include <Log.h>

#include "AdcSense.h"
#include "Crc32.h"
#include "Live.h"
#include "Ota.h"
#include "Sampler.h"
#include "Store.h"
#include "TempSense.h"

SleepModeClass SleepMode;

namespace {
inline int64_t nowUs() { return esp_timer_get_time(); }
// Frames thrown away after the ADC's RESET before the probe's reading, as
// AdcSense::wake() does: the digital filter refills before a reading is valid.
constexpr uint8_t kSettleFrames = 4;

// ⚠️ RTC SRAM HOLDS BYTES, NEVER A SleepReport GLOBAL. SleepReport has member
// initialisers, so a global of it is constructed at every boot - and the wake
// IS a boot - which would wipe the report before restore() could read it. A
// POD header and a word array are not constructed. RTC slow memory stays
// powered through deep sleep (esp_sleep keeps it on while anything is linked
// into it) and survives a software restart, a panic and a watchdog reset; it
// is random after a power-on, hence the magic, the image id and the CRC
// (sleepmode::restorable).
struct SavedHead {
  uint32_t magic;
  uint32_t image;      // this image's id: the step names point into its flash
  uint32_t crc;        // over the body
};
static_assert(std::is_trivially_copyable<SleepReport>::value, "the report is copied to RTC SRAM as bytes");
RTC_NOINIT_ATTR SavedHead g_savedHead;
RTC_NOINIT_ATTR uint32_t  g_savedBody[(sizeof(SleepReport) + 3) / 4];

// The probe readings, the same way. No pointers in them, so no image id: a
// reflash that keeps power keeps them.
struct RingHead {
  uint32_t magic;
  uint32_t crc;
};
constexpr uint32_t kRingMagic = 0x50524231u;   // "PRB1"
static_assert(std::is_trivially_copyable<sleepmode::ProbeRing>::value, "the readings are copied to RTC SRAM as bytes");
RTC_NOINIT_ATTR RingHead g_ringHead;
RTC_NOINIT_ATTR uint32_t g_ringBody[(sizeof(sleepmode::ProbeRing) + 3) / 4];

uint32_t g_image = 0;

/** First 4 bytes of this image's app_elf_sha256, as Ota.cpp tells builds apart. */
uint32_t imageId() {
  const esp_app_desc_t* d = esp_ota_get_app_description();
  if (d == nullptr) return 0;
  return (static_cast<uint32_t>(d->app_elf_sha256[0]) << 24) | (static_cast<uint32_t>(d->app_elf_sha256[1]) << 16) |
         (static_cast<uint32_t>(d->app_elf_sha256[2]) << 8) | static_cast<uint32_t>(d->app_elf_sha256[3]);
}

uint32_t crcOf(const uint32_t* body, size_t bytes) {
  return ota::crc32Update(0, reinterpret_cast<const uint8_t*>(body), bytes);
}

const char* resetText(int r) {
  switch (r) {
    case ESP_RST_DEEPSLEEP: return "the deep-sleep wake";
    case ESP_RST_POWERON:   return "a power-on";
    case ESP_RST_EXT:       return "the reset pin";
    case ESP_RST_SW:        return "a software restart";
    case ESP_RST_PANIC:     return "a panic (crash)";
    case ESP_RST_INT_WDT:   return "the interrupt watchdog";
    case ESP_RST_TASK_WDT:  return "the task watchdog";
    case ESP_RST_WDT:       return "a watchdog";
    case ESP_RST_BROWNOUT:  return "a brownout";
    default:                return "a reset";
  }
}

const char* causeText(int c) {
  return c == static_cast<int>(ESP_SLEEP_WAKEUP_TIMER) ? "the timer" : "NOT the timer";
}

uint32_t clampU32(uint64_t v) { return v > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(v); }
}  // namespace

// ---------------------------------------------------------------------------
//  boot: wake() before the rail, begin() after the sensors
// ---------------------------------------------------------------------------

bool SleepModeClass::wake(uint8_t ldoPin) {
  // Stamped first: the boot's split is measured to this point.
  wakeTick_    = rtc_time_get();
  wakeUs_      = nowUs();
  wakeChecked_ = true;
  // ⚠️ THE HOLD OUTLIVES THE WAKE. gpio_hold_en() on an RTC pad (GPIO27 is
  // one) keeps it through deep sleep AND after the wake, until gpio_hold_dis()
  // (driver/gpio.h). While it is held, setup()'s digitalWrite(HIGH) does
  // nothing and the analog rail stays off - a board reading 0 V and 0 A for
  // ever. Released on EVERY boot: harmless when nothing is held. Driven low
  // first, because a released pad otherwise takes its default mode.
  pinMode(ldoPin, OUTPUT);
  digitalWrite(ldoPin, LOW);
  gpio_hold_dis(static_cast<gpio_num_t>(ldoPin));

  g_image      = imageId();
  restoredWhy_ = static_cast<int>(esp_reset_reason());
  restore();
  ringLoad();
  // A report that went to sleep and recorded no wake, on a boot the deep sleep
  // caused: this is its wake. Anything else that reset the board during the
  // sleep (a brownout, the reset pin) is not - `sleep last` says so.
  waking_ = restored_ && !last_.valid && last_.sleepIdx != 0xFF && last_.sleepIdx == last_.nSteps &&
            restoredWhy_ == static_cast<int>(ESP_RST_DEEPSLEEP);
  return waking_;
}

void SleepModeClass::begin(const SleepPins& pins) {
  pins_ = pins;
  if (!wakeChecked_) {
    // Never drive EN from here: the rail is already on and the sensors use it.
    LOG.field("sleep test", "UNAVAILABLE - SleepMode.wake() did not run before the analog rail (main.cpp)");
    return;
  }
  begun_ = true;
  char v[120];
  if (waking_) {
    recordWake();
    snprintf(v, sizeof v, "woke from sleep #%u (%lu s of deep sleep) - its report prints after the boot summary",
             static_cast<unsigned>(last_.number), static_cast<unsigned long>(last_.askedS));
    LOG.field("sleep test", v);
  } else if (restored_) {
    snprintf(v, sizeof v, "sleep #%u's report kept in RTC SRAM through %s - `sleep last`",
             static_cast<unsigned>(last_.number), resetText(restoredWhy_));
    LOG.field("sleep test", v);
  }
}

void SleepModeClass::recordWake() {
  const int64_t  usSensors = nowUs();
  const uint32_t cal       = esp_clk_slowclk_cal_get();
  last_.cause    = static_cast<int>(esp_sleep_get_wakeup_cause());
  last_.resetWhy = restoredWhy_;

  // The tick the timer fired at, as esp_deep_sleep_start() set it: from the
  // tick the sleep started at, plus the length in the same period it used
  // (esp_clk_slowclk_cal_get(), saved with it). It read its own start tick
  // microseconds after ours and takes ~0.35 ms of entry overhead off the
  // length, so this is right to within a millisecond. The ticks since then are
  // converted with THIS boot's calibration: over a boot that is ~1 % at worst.
  const uint64_t wakeAt =
      last_.sleepTick + rtc_time_us_to_slowclk(static_cast<uint64_t>(last_.askedS) * 1000000ULL, last_.calPeriod);
  const bool clockOk = last_.calPeriod != 0 && wakeTick_ >= wakeAt;
  const uint64_t sinceWake = clockOk ? rtc_time_slowclk_to_us(wakeTick_ - wakeAt, cal) : 0;
  const uint64_t sleptUs   = rtc_time_slowclk_to_us(wakeAt - last_.sleepTick, cal);
  last_.sleptMs = clampU32(sleptUs / 1000u);

  record("deep sleep, timer wake (by the RTC)", clampU32(sleptUs),
         last_.cause == static_cast<int>(ESP_SLEEP_WAKEUP_TIMER), false);
  // The boot, split where the app's own clock (esp_timer) starts.
  const uint32_t preAppUs = sleepmode::beforeAppUs(sinceWake, static_cast<uint64_t>(wakeUs_));
  preAppMs_ = preAppUs / 1000u;
  record("boot: ROM + bootloader + image load", preAppUs,
         clockOk && sinceWake > static_cast<uint64_t>(wakeUs_), true);
  record("boot: app start -> sensors (setup so far)", clampU32(static_cast<uint64_t>(wakeUs_)), true, true);
  record("rail on + P3T1755 + ADC configure (setup)", clampU32(static_cast<uint64_t>(usSensors - wakeUs_)),
         AdcSense.isOnline(), true);

  // The probe, averaged EXACTLY as the app's live view is: Telemetry sends the
  // mean of every good conversion since its last push (Sampler::intervalMean),
  // every BLE.streamRateMs() - 500 ms, about 1950 conversions, by default. The
  // sampler's rule per conversion is copied too: AdcSense.volts()/amps() of a
  // good frame, skipped if either is not finite. The only difference is the
  // four frames dropped first, because the part has just been RESET and its
  // filter is refilling. Read straight from the ADC: Sampler.begin() has not
  // run yet, so nothing else is on the bus (main.cpp calls begin() before it).
  int64_t t = nowUs();
  float volts = NAN, amps = NAN;
  uint32_t frames = 0;
  const uint32_t windowMs = sleepmode::probeWindowMs(BLE.streamRateMs());
  if (AdcSense.isOnline()) {
    for (uint8_t i = 0; i < kSettleFrames; ++i) AdcSense.sample();
    double sv = 0.0, si = 0.0;
    const int64_t until = nowUs() + static_cast<int64_t>(windowMs) * 1000;
    while (nowUs() < until) {
      if (!AdcSense.sample()) continue;   // waits for DRDY, bounded by its own timeout
      const float v = AdcSense.volts(), a = AdcSense.amps();
      if (!isfinite(v) || !isfinite(a)) continue;
      sv += v;
      si += a;
      ++frames;
    }
    if (frames) {
      volts = static_cast<float>(sv / frames);
      amps  = static_cast<float>(si / frames);
      // ⚠️ THOSE CONVERSIONS USED THE STORED ZERO, UNCORRECTED (SleepPolicy.h,
      // zeroShiftAmps): this boot had no temperature when the ADC was configured.
      // TempSense publishes one now - two polls, because its median wants two
      // reads that agree - and the mean moves to the zero that belongs to it.
      // That zero stays in force, so the window's first classifier passes are
      // judged on it too. No temperature (a failed or disagreeing read, a stuck
      // sensor) or no tempco in use: the zero is held as it was and nothing moves.
      const int32_t zeroUsed = AdcSense.effectiveZeroCounts();
      TempSense.pollNow();
      TempSense.pollNow();
      AdcSense.refreshZeroForTemperature(TempSense.cachedCelsius());
      amps += sleepmode::zeroShiftAmps(zeroUsed, AdcSense.effectiveZeroCounts(), AdcSense.ampsPerCount());
    }
  }
  last_.volts    = volts;
  last_.amps     = amps;
  last_.frames   = frames;
  last_.windowMs = windowMs;
  step("probe: live-view mean (4 frames dropped)", t, isfinite(volts), true, false, volts);

  // The reading goes to RTC SRAM, which the next deep sleep keeps.
  sleepmode::ProbeEntry e{};
  e.number = last_.number;
  e.frames = frames > 0xFFFFu ? 0xFFFFu : static_cast<uint16_t>(frames);
  e.rtcS   = clampU32(rtc_time_slowclk_to_us(rtc_time_get(), cal) / 1000000ULL);
  e.volts  = volts;
  e.amps   = amps;
  sleepmode::ringPush(ring_, e);
  ringSave();

  last_.valid = true;
  save();
  waking_    = false;
  woke_      = true;
  printWake_ = !last_.cycle;   // a test's: after the boot report, from poll(). `sleep last` shows either
}

// ---------------------------------------------------------------------------
//  RTC SRAM
// ---------------------------------------------------------------------------

void SleepModeClass::save() {
  memcpy(g_savedBody, static_cast<const void*>(&last_), sizeof last_);
  g_savedHead.image = g_image;
  g_savedHead.crc   = crcOf(g_savedBody, sizeof(SleepReport));
  g_savedHead.magic = sleepmode::kSavedMagic;   // last: a reset inside save() fails the CRC instead
}

void SleepModeClass::restore() {
  const SavedHead h = g_savedHead;
  SleepReport r;
  memcpy(static_cast<void*>(&r), g_savedBody, sizeof r);
  if (!sleepmode::restorable(h.magic, h.image, g_image, h.crc, crcOf(g_savedBody, sizeof(SleepReport)), r.nSteps))
    return;
  for (uint8_t i = 0; i < r.nSteps; ++i)
    if (r.steps[i].name == nullptr) return;
  if (r.sleepIdx != 0xFF && r.sleepIdx > r.nSteps) r.sleepIdx = 0xFF;   // == nSteps: asleep, no wake recorded
  last_     = r;
  restored_ = true;
}

void SleepModeClass::ringSave() {
  memcpy(g_ringBody, static_cast<const void*>(&ring_), sizeof ring_);
  g_ringHead.crc   = crcOf(g_ringBody, sizeof(sleepmode::ProbeRing));
  g_ringHead.magic = kRingMagic;   // last, as save()
}

void SleepModeClass::ringLoad() {
  sleepmode::ProbeRing r;
  memcpy(static_cast<void*>(&r), g_ringBody, sizeof r);
  if (g_ringHead.magic == kRingMagic && g_ringHead.crc == crcOf(g_ringBody, sizeof(sleepmode::ProbeRing)) &&
      sleepmode::ringSane(r)) {
    ring_ = r;
    return;
  }
  ring_ = sleepmode::ProbeRing();   // a power-on: empty, and numbering starts at 1
  ringSave();
}

// ---------------------------------------------------------------------------
//  the command
// ---------------------------------------------------------------------------

sleepmode::Verdict SleepModeClass::verdict(bool force) {
  return sleepmode::decide(static_cast<car::State>(live::get().carState),
                           Sampler.snapshot().cranking,
                           ota::busy(),
                           BLE.bulkActive(),
                           Store.flashHeld(),
                           force,
                           ota::confirmPending());
}

void SleepModeClass::refused(const char* what, sleepmode::Verdict v) {
  LOG("sleep:", what, "-", sleepmode::verdictText(v), "- car state",
      car::name(static_cast<car::State>(live::get().carState)));
  if (v == sleepmode::Verdict::CarNotParked || v == sleepmode::Verdict::FlashHeld)
    LOG("sleep: on a bench board, `sleep force` waives the car state (never a transfer or a crank)");
  if (v == sleepmode::Verdict::OtaUnconfirmed)
    LOG("sleep: wait until the image confirms itself (\"OTA: image confirmed healthy\", ~90 s after the boot)");
}

bool SleepModeClass::request(uint32_t seconds, bool force) {
  if (!begun_) {
    LOG("sleep: not available - SleepMode.begin() has not run");
    return false;
  }
  if (pending_) {
    LOG("sleep: one is already queued");
    return false;
  }
  const sleepmode::Verdict v = verdict(force);
  if (v != sleepmode::Verdict::Ok) {
    refused("refused", v);
    return false;
  }
  pending_   = true;
  seconds_   = seconds;
  force_     = force;
  requestUs_ = nowUs();
  dueMs_     = millis() + sleepmode::kFlushMs;
  // The plan, while the phone can still hear it.
  char line[120];
  snprintf(line, sizeof line, "sleep: >>> TEST QUEUED - %lu s of DEEP sleep%s - starts in %lu ms. Steps:",
           static_cast<unsigned long>(seconds), force ? " (FORCED)" : "",
           static_cast<unsigned long>(sleepmode::kFlushMs));
  LOG(line);
  LOG("sleep:   drop BLE > stop sampler > ADC STANDBY (SPI) > P3T1755 SD=1 (I2C) > pins parked, LED off");
  LOG("sleep:   > LDO EN low + held, rail OFF > deep sleep", seconds, "s > the wake is a REBOOT");
  LOG("sleep:   > EN released, rail on > sensors > probe -> RTC SRAM > advertising, as any boot");
  LOG("sleep: this monitor goes quiet when the link drops. About", seconds, "s later the board reboots and",
      "advertises: reconnect and send `sleep last` for every step, SLEEPING/AWAKE and TEST COMPLETED.");
  return true;
}

void SleepModeClass::poll() {
  if (printWake_) {
    // The wake's half, once, after the boot report: USB serial sees it live,
    // the app with `sleep last` once it has reconnected.
    printWake_ = false;
    printAwake();
    printSteps(last_.sleepIdx, last_.nSteps);
    printSummary();
    printCompletion();
    printRing();
    LOG("sleep: the app reconnects as after any reboot - `sleep last` there shows the whole test");
  }
  if (!pending_) return;
  // Wrap-safe: millis() wraps at 49.7 days, and a plain >= would fire early once.
  if (static_cast<int32_t>(millis() - dueMs_) < 0) return;
  pending_ = false;
  const sleepmode::Verdict v = verdict(force_);
  if (v != sleepmode::Verdict::Ok) {
    refused("cancelled at the last moment", v);
    return;
  }
  enter(seconds_, false);
}

uint32_t SleepModeClass::onMs() const {
  return woke_ ? preAppMs_ + clampU32(static_cast<uint64_t>(nowUs()) / 1000u) : 0u;
}

void SleepModeClass::sleepForCycle(uint32_t seconds, bool forced) {
  force_     = forced;
  requestUs_ = nowUs();
  enter(seconds, true);
}

// ---------------------------------------------------------------------------
//  the step record
// ---------------------------------------------------------------------------

void SleepModeClass::record(const char* name, uint32_t us, bool ok, bool probe, float volts) {
  if (last_.nSteps >= sleepmode::kMaxSteps) return;
  sleepmode::Step& s = last_.steps[last_.nSteps];
  s.name  = name;
  s.us    = us;
  s.ok    = ok;
  s.probe = probe;
  s.volts = volts;
  ++last_.nSteps;
  save();
}

void SleepModeClass::step(const char* name, int64_t t0Us, bool ok, bool probe, bool printNow, float volts) {
  const int64_t d = nowUs() - t0Us;   // taken before record(): never time the save
  record(name, d < 0 ? 0u : clampU32(static_cast<uint64_t>(d)), ok, probe, volts);
  if (printNow && last_.nSteps > 0) printStep(static_cast<uint8_t>(last_.nSteps - 1));
}

void SleepModeClass::printStep(uint8_t i) const {
  const sleepmode::Step& s = last_.steps[i];
  char line[128];
  int n = snprintf(line, sizeof line, "sleep: %c%2u %-44s %-6s %11.3f ms", s.probe ? '*' : ' ',
                   static_cast<unsigned>(i + 1), s.name, s.ok ? "ok" : "FAILED", s.us / 1000.0);
  if (isfinite(s.volts) && n > 0 && static_cast<size_t>(n) < sizeof line)
    snprintf(line + n, sizeof line - n, "  %.3f V", s.volts);
  LOG(line);
}

void SleepModeClass::printSteps(uint8_t from, uint8_t to) const {
  for (uint8_t i = from; i < to && i < last_.nSteps; ++i) printStep(i);
}

void SleepModeClass::printSummary() const {
  const uint32_t probeUs = sleepmode::probeMicros(last_.steps, last_.nSteps);
  char line[200];
  snprintf(line, sizeof line,
           "sleep: slept %lu ms by the RTC for %lu s asked; woken by %s (cause %d); the wake booted as %s (reset reason %d)",
           static_cast<unsigned long>(last_.sleptMs), static_cast<unsigned long>(last_.askedS),
           causeText(last_.cause), last_.cause, resetText(last_.resetWhy), last_.resetWhy);
  LOG(line);
  snprintf(line, sizeof line,
           "sleep: probe reading = mean of %lu conversions over %lu ms, as the app's live view: %.3f V, %.3f A",
           static_cast<unsigned long>(last_.frames), static_cast<unsigned long>(last_.windowMs),
           last_.volts, last_.amps);
  LOG(line);
  // The on-time a real wake would cost with this firmware: 5 s in all, unless the
  // * steps leave advertising less than its minimum (sleepmode::onTimeMicros).
  const uint32_t onUs = sleepmode::onTimeMicros(probeUs, sleepmode::kDefaultWindowMs);
  snprintf(line, sizeof line,
           "sleep: >>> ON-TIME per wake = %.3f s in all, planned  (%.3f ms measured: the * steps, boot included)",
           onUs / 1e6, probeUs / 1000.0);
  LOG(line);
  snprintf(line, sizeof line,
           "sleep: on %.2f %% of the time waking every 60 s; %.2f %% every 300 s",
           100.0 * (onUs / 1e6) / 60.0, 100.0 * (onUs / 1e6) / 300.0);
  LOG(line);
  LOG("sleep: `sleep calc <awake_mA> <sleep_mA>` turns your two meter readings into Ah/day and the bullet");
}

void SleepModeClass::printRing() const {
  if (ring_.count == 0) {
    LOG("sleep: RTC SRAM holds no probe readings yet");
    return;
  }
  LOG("sleep: probe readings in RTC SRAM (kept through deep sleep and restarts, lost with power) -",
      ring_.count, "of the last", sleepmode::kProbeRing);
  for (uint8_t i = 0; i < ring_.count; ++i) {
    const sleepmode::ProbeEntry& e = sleepmode::ringAt(ring_, i);
    char line[112];
    snprintf(line, sizeof line, "sleep:   #%-4u  t+%7lu s  %8.3f V  %9.3f A  %5u conversions",
             static_cast<unsigned>(e.number), static_cast<unsigned long>(e.rtcS), e.volts, e.amps,
             static_cast<unsigned>(e.frames));
    LOG(line);
  }
}

void SleepModeClass::printSleeping() const {
  LOG("sleep: >>> SLEEPING for", last_.askedS, "s - DEEP sleep: analog rail OFF, CPU, RAM and BLE off;",
      "the wake is a reboot, and serial is silent until it");
}

void SleepModeClass::printAwake() const {
  char line[160];
  snprintf(line, sizeof line, "sleep: >>> AWAKE after %lu ms by the RTC - woken by %s (cause %d), booted as %s",
           static_cast<unsigned long>(last_.sleptMs), causeText(last_.cause), last_.cause,
           resetText(last_.resetWhy));
  LOG(line);
}

void SleepModeClass::printCompletion() const {
  const uint8_t bad = sleepmode::failedSteps(last_.steps, last_.nSteps);
  if (bad == 0)
    LOG("sleep: >>> TEST COMPLETED - sleep #", last_.number, "- all", last_.nSteps, "steps ok");
  else
    LOG("sleep: >>> TEST COMPLETED - sleep #", last_.number, "-", bad, "of", last_.nSteps,
        "steps FAILED (the lines marked FAILED)");
}

void SleepModeClass::printLast() const {
  if (last_.nSteps == 0) {
    LOG("sleep last: no sleep test to show - `sleep force` runs one (RTC SRAM keeps it through the wake, not a power cut)");
    printRing();
    return;
  }
  if (restored_)
    LOG("sleep last: (kept in RTC SRAM through", resetText(restoredWhy_), "- reset reason", restoredWhy_, ")");
  char head[160];
  snprintf(head, sizeof head, "sleep last: >>> TEST STARTED - sleep #%u, %lu s asked%s - * = part of a real wake-probe-sleep cycle",
           static_cast<unsigned>(last_.number), static_cast<unsigned long>(last_.askedS),
           last_.forced ? " (forced)" : "");
  LOG(head);
  const bool slept = last_.sleepIdx != 0xFF && last_.sleepIdx <= last_.nSteps;
  if (slept) {
    printSteps(0, last_.sleepIdx);
    printSleeping();
    if (last_.sleepIdx < last_.nSteps) {
      printAwake();
      printSteps(last_.sleepIdx, last_.nSteps);
    }
  } else {
    printSteps(0, last_.nSteps);
  }
  if (last_.valid) {
    printSummary();
    printCompletion();
  } else if (slept && last_.sleepIdx == last_.nSteps) {
    LOG("sleep: >>> TEST DID NOT FINISH - the board went to sleep and booted again as", resetText(restoredWhy_),
        "- not the timer's wake, so nothing after the sleep was measured");
  } else {
    LOG("sleep: >>> TEST DID NOT FINISH - the board reset after step", last_.nSteps, "as", resetText(restoredWhy_));
  }
  printRing();
}

void SleepModeClass::calc(double awakeMa, double sleepMa, uint32_t periodS, uint32_t windowMs) const {
  if (!last_.valid) {
    LOG("sleep calc: needs a completed sleep test for the on-time - run `sleep force`, then this");
    return;
  }
  const uint32_t probeUs = sleepmode::probeMicros(last_.steps, last_.nSteps);
  const uint32_t onUs    = sleepmode::onTimeMicros(probeUs, windowMs);
  sleepmode::Projection p;
  if (!sleepmode::project(awakeMa, sleepMa, onUs / 1e6, static_cast<double>(periodS), &p)) {
    LOG("sleep calc: cannot project - the period must be longer than the on-time's", onUs / 1e6, "s");
    return;
  }
  char line[200];
  snprintf(line, sizeof line,
           "sleep calc: on-time per wake %.3f s in all, planned (%.3f ms of it measured: boot and probe, sleep #%u)",
           onUs / 1e6, probeUs / 1000.0, static_cast<unsigned>(last_.number));
  LOG(line);
  snprintf(line, sizeof line, "sleep calc: one wake every %lu s = awake %.3f %% of the time",
           static_cast<unsigned long>(periodS), p.awakePct);
  LOG(line);
  snprintf(line, sizeof line, "sleep calc: always on  %.3f mA -> %.4f Ah/day", awakeMa, p.ahDayAlwaysOn);
  LOG(line);
  snprintf(line, sizeof line,
           "sleep calc: sleeping   %.3f mA + wakes -> %.4f mA average -> %.4f Ah/day (%.1f %% of always-on, %.1f %% saved)",
           sleepMa, p.avgMa, p.ahDaySleeping, p.pctOfAlwaysOn, 100.0 - p.pctOfAlwaysOn);
  LOG(line);
  sleepmode::formatBullet(line, sizeof line, sleepMa, p, periodS, onUs / 1e6);
  LOG("sleep calc: bullet ->", line);
}

// ---------------------------------------------------------------------------
//  the sequence, down to the sleep. The wake is a boot: recordWake().
// ---------------------------------------------------------------------------

void SleepModeClass::enter(uint32_t seconds, bool cycle) {
  last_        = SleepReport();
  ring_.total  = static_cast<uint16_t>(ring_.total + 1u);   // used even if this test never wakes
  last_.number = ring_.total;
  last_.askedS = seconds;
  last_.forced = force_;
  last_.cycle  = cycle;
  restored_    = false;
  ringSave();
  save();   // the previous report gives way now, not at the first step
  const bool wasSampling = Sampler.running();
  int64_t t;

  char head[160];
  snprintf(head, sizeof head,
           "sleep: >>> TEST STARTED - sleep #%u since power-on, %lu s of deep sleep asked%s - each step prints as it happens"
           " (* = part of a real probe cycle)",
           static_cast<unsigned>(last_.number), static_cast<unsigned long>(seconds), force_ ? " (forced)" : "");
  if (cycle) LOG("Sleep: >>> SLEEPING for", seconds, "s - `sleep last` after a wake shows the steps");
  else       LOG(head);
  if (!cycle) step("reply sent to the phone (flush wait)", requestUs_, true, false, true);

  // 1. The phone. No BLE link survives a sleep, so end it cleanly - the app
  //    sees a disconnect - rather than let the supervision timer end it.
  t = nowUs();
  BLE.dropLinkForSleep();
  for (uint8_t i = 0; i < 100 && BLE.isConnected(); ++i) delay(10);   // up to 1 s: a few connection intervals
  step("BLE link dropped, advertising stopped", t, !BLE.isConnected(), false, !cycle);

  t = nowUs();
  if (wasSampling) Sampler.stop();
  step(wasSampling ? "sampler stopped" : "sampler (was not running)", t, !Sampler.running(), false, !cycle);

  // ---- TIMED: the probe's going-down half. Printed together after the last
  // of them, because a print between two steps adds its UART time to the next.
  const uint8_t firstDown = last_.nSteps;

  // 2. The ICs, over their own buses, while they still have power.
  t = nowUs();
  const bool adcStandby = AdcSense.standby();
  step("ADC STANDBY over SPI", t, adcStandby, true, false);
  t = nowUs();
  const bool tempShut = TempSense.shutdown();
  step("P3T1755 shutdown over I2C (SD=1)", t, tempShut, true, false);

  // 3. The buses, released. An output held high into an unpowered part leaks
  //    through its input clamps, so the driven lines go LOW. The ADC's own
  //    outputs (MISO, DRDY) are pulled down: 0 V against an unpowered part is
  //    no current. CS and the I2C lines float on their board pull-ups - if
  //    those are on the always-on 3V3 rather than U4's output, they feed the
  //    unpowered parts through their clamps, and no firmware choice avoids it
  //    (SLEEP_BACKBONE.md). The LED anodes go low: LED off.
  //    ⚠️ THESE ARE DIGITAL PADS, AND DEEP SLEEP DOES NOT HOLD THEM (driver/gpio.h:
  //    only gpio_deep_sleep_hold_en() would, and nothing here proves it safe to
  //    use). In the sleep they take whatever the powered-down chip gives them,
  //    so this parking covers the milliseconds before it. Only GPIO27, an RTC
  //    pad, is held.
  t = nowUs();
  SPI.end();
  Wire.end();
  ledcDetachPin(pins_.adcClkin);
  pinMode(pins_.adcMosi,  OUTPUT); digitalWrite(pins_.adcMosi,  LOW);
  pinMode(pins_.adcSclk,  OUTPUT); digitalWrite(pins_.adcSclk,  LOW);
  pinMode(pins_.adcClkin, OUTPUT); digitalWrite(pins_.adcClkin, LOW);
  pinMode(pins_.adcMiso,  INPUT_PULLDOWN);
  pinMode(pins_.adcReady, INPUT_PULLDOWN);
  pinMode(pins_.adcCs,    INPUT);
  pinMode(pins_.tempSda,  INPUT);
  pinMode(pins_.tempScl,  INPUT);
  pinMode(pins_.ledR, OUTPUT); digitalWrite(pins_.ledR, LOW);
  pinMode(pins_.ledG, OUTPUT); digitalWrite(pins_.ledG, LOW);
  pinMode(pins_.ledB, OUTPUT); digitalWrite(pins_.ledB, LOW);
  step("pins parked, SPI/I2C released, LED dark", t, true, true, false);

  if (!cycle) printSteps(firstDown, last_.nSteps);

  // 4. The rail. Last, so the parts are asleep before they lose power. HELD:
  //    the digital output stops driving when the chip powers down, and R25
  //    alone would then decide EN. Released by wake() at the boot.
  t = nowUs();
  digitalWrite(pins_.analogLdoEn, LOW);
  const esp_err_t held = gpio_hold_en(static_cast<gpio_num_t>(pins_.analogLdoEn));
  step("analog LDO EN low + held (GPIO27): rail OFF", t,
       digitalRead(pins_.analogLdoEn) == LOW && held == ESP_OK, true, !cycle);

  // 5. Sleep. The UART is drained first: what is left in it when the clocks
  //    stop is lost. The tick and the period are saved last, so the wake can
  //    find the tick the timer fires at (recordWake()).
  last_.sleepIdx = last_.nSteps;
  if (!cycle) printSleeping();
  // ⚠️ NO TIMER, NO SLEEP. Without a wake source the board would never come back.
  if (esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(seconds) * 1000000ULL) != ESP_OK) {
    LOG("sleep: the wake timer was REFUSED - restarting instead of sleeping");
    Serial.flush();
    esp_restart();
  }
  Serial.flush();
  last_.calPeriod = esp_clk_slowclk_cal_get();
  last_.onMs      = onMs();
  last_.sleepTick = rtc_time_get();
  save();
  esp_deep_sleep_start();   // does not return: the wake is a boot, and setup() takes it from there
}
