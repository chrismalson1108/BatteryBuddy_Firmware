// SleepMode.cpp - the light-sleep sequence, every step printed and timed. The
// decisions and arithmetic are in SleepPolicy.h; the header says what the
// sequence does, and in what order.

#include "SleepMode.h"

#include <SPI.h>
#include <Wire.h>
#include <esp_ota_ops.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <string.h>
#include <type_traits>
#include <Ble.h>
#include <Log.h>

#include "AdcSense.h"
#include "CrashReport.h"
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

// ⚠️ THE REPORT IS KEPT IN RTC MEMORY AS BYTES, NEVER AS A SleepReport GLOBAL.
// SleepReport has member initialisers, so a global of it is constructed at every
// boot - which would wipe the report before restore() could read it. A POD
// header and a word array are not constructed. RTC slow memory survives a
// software restart, a panic and a watchdog reset, not a power-on; it is random
// after one, hence the magic, the image id and the CRC (sleepmode::restorable).
struct SavedHead {
  uint32_t magic;
  uint32_t image;      // this image's id: the step names point into its flash
  uint32_t crc;        // over the body, then `count`
  uint16_t count;      // sleeps this boot when saved
  uint16_t reserved;
};
static_assert(std::is_trivially_copyable<SleepReport>::value, "the report is copied to RTC memory as bytes");
RTC_NOINIT_ATTR SavedHead g_savedHead;
RTC_NOINIT_ATTR uint32_t  g_savedBody[(sizeof(SleepReport) + 3) / 4];
uint32_t g_image = 0;

/** First 4 bytes of this image's app_elf_sha256, as Ota.cpp tells builds apart. */
uint32_t imageId() {
  const esp_app_desc_t* d = esp_ota_get_app_description();
  if (d == nullptr) return 0;
  return (static_cast<uint32_t>(d->app_elf_sha256[0]) << 24) | (static_cast<uint32_t>(d->app_elf_sha256[1]) << 16) |
         (static_cast<uint32_t>(d->app_elf_sha256[2]) << 8) | static_cast<uint32_t>(d->app_elf_sha256[3]);
}

uint32_t savedCrc(uint16_t count) {
  const uint32_t c = ota::crc32Update(0, reinterpret_cast<const uint8_t*>(g_savedBody), sizeof(SleepReport));
  const uint8_t n[2] = {static_cast<uint8_t>(count & 0xFF), static_cast<uint8_t>(count >> 8)};
  return ota::crc32Update(c, n, sizeof n);
}

const char* resetText(int r) {
  switch (r) {
    case ESP_RST_SW:       return "a software restart";
    case ESP_RST_PANIC:    return "a panic (crash)";
    case ESP_RST_INT_WDT:  return "the interrupt watchdog";
    case ESP_RST_TASK_WDT: return "the task watchdog";
    case ESP_RST_WDT:      return "a watchdog";
    case ESP_RST_BROWNOUT: return "a brownout";
    default:               return "a reset";
  }
}
}  // namespace

void SleepModeClass::begin(const SleepPins& pins) {
  pins_   = pins;
  g_image = imageId();
  begun_  = true;
  restore();
}

void SleepModeClass::save() {
  memcpy(g_savedBody, static_cast<const void*>(&last_), sizeof last_);
  g_savedHead.count    = count_;
  g_savedHead.reserved = 0;
  g_savedHead.image    = g_image;
  g_savedHead.crc      = savedCrc(count_);
  g_savedHead.magic    = sleepmode::kSavedMagic;   // last: a reset inside save() fails the CRC instead
}

void SleepModeClass::restore() {
  const SavedHead h = g_savedHead;
  SleepReport r;
  memcpy(static_cast<void*>(&r), g_savedBody, sizeof r);
  if (!sleepmode::restorable(h.magic, h.image, g_image, h.crc, savedCrc(h.count), r.nSteps)) return;
  for (uint8_t i = 0; i < r.nSteps; ++i)
    if (r.steps[i].name == nullptr) return;
  if (r.sleepIdx != 0xFF && r.sleepIdx > r.nSteps) r.sleepIdx = 0xFF;   // == nSteps: reset during the sleep
  last_        = r;          // count_ stays 0: the next test is sleep #1 of THIS boot
  restored_    = true;
  restoredWhy_ = static_cast<int>(esp_reset_reason());
  char v[96];
  snprintf(v, sizeof v, "sleep #%u's report kept through %s - `sleep last`",
           static_cast<unsigned>(last_.number), resetText(restoredWhy_));
  LOG.field("sleep test", v);
}

sleepmode::Verdict SleepModeClass::verdict(bool force) {
  return sleepmode::decide(static_cast<car::State>(live::get().carState),
                           Sampler.snapshot().cranking,
                           ota::busy(),
                           BLE.bulkActive(),
                           Store.flashHeld(),
                           force);
}

void SleepModeClass::refused(const char* what, sleepmode::Verdict v) {
  LOG("sleep:", what, "-", sleepmode::verdictText(v), "- car state",
      car::name(static_cast<car::State>(live::get().carState)));
  if (v == sleepmode::Verdict::CarNotParked || v == sleepmode::Verdict::FlashHeld)
    LOG("sleep: on a bench board, `sleep force` waives the car state (never a transfer or a crank)");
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
  healArmed_ = false;   // the new test re-arms it when it completes
  seconds_   = seconds;
  force_     = force;
  requestUs_ = nowUs();
  dueMs_     = millis() + sleepmode::kFlushMs;
  // The plan, while the phone can still hear it.
  char line[120];
  snprintf(line, sizeof line, "sleep: >>> TEST QUEUED - %lu s of light sleep%s - starts in %lu ms. Steps:",
           static_cast<unsigned long>(seconds), force ? " (FORCED)" : "",
           static_cast<unsigned long>(sleepmode::kFlushMs));
  LOG(line);
  LOG("sleep:   drop BLE > stop sampler > ADC STANDBY (SPI) > P3T1755 SD=1 (I2C) > pins parked, LED off");
  LOG("sleep:   > LDO EN low, rail OFF > light sleep", seconds, "s > LDO EN high > ADC RESET (SPI) > probe");
  LOG("sleep:   > LED back > P3T1755 resume (I2C) > sampler > advertising");
  LOG("sleep: this monitor goes quiet when the link drops. About", seconds, "s later the board advertises again:",
      "reconnect and send `sleep last` for every step, SLEEPING/AWAKE and TEST COMPLETED.");
  LOG("sleep: if the app cannot reconnect, wait: the board restarts itself", sleepmode::kHealAfterS,
      "s after the wake, and `sleep last` still has the report.");
  return true;
}

void SleepModeClass::poll() {
  // The safety net (SleepPolicy.h): after a test, an app connecting proves BLE
  // came back; none within kHealAfterS and the board restarts to bring it back.
  if (healArmed_) {
    // Only a connection made after the link was seen down counts: a "connected"
    // flag left stale from before the sleep proves nothing about BLE now.
    const bool up = BLE.isConnected();
    if (!up) healSawDown_ = true;
    switch (sleepmode::healStep(up && healSawDown_, millis(), healDueMs_)) {
      case sleepmode::Heal::Cancel:
        healArmed_  = false;
        last_.after = static_cast<uint8_t>(sleepmode::After::AppBack);
        save();
        LOG("sleep: an app reconnected after the wake - BLE restarted with no reboot",
            "(no link survives light sleep: it was dropped for the sleep)");
        break;
      case sleepmode::Heal::Restart:
        healArmed_  = false;
        last_.after = static_cast<uint8_t>(sleepmode::After::HealRestart);
        save();
        LOG("sleep: no app connected within", sleepmode::kHealAfterS, "s of the wake - restarting so BLE comes",
            "back. `sleep last` still has the report.");
        Serial.flush();
        esp_restart();
        break;
      case sleepmode::Heal::Wait:
        break;
    }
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
  enter(seconds_);
}

// ---------------------------------------------------------------------------
//  the step record
// ---------------------------------------------------------------------------

void SleepModeClass::step(const char* name, int64_t t0Us, bool ok, bool probe, bool printNow, float volts) {
  if (last_.nSteps >= sleepmode::kMaxSteps) return;
  const int64_t d = nowUs() - t0Us;
  sleepmode::Step& s = last_.steps[last_.nSteps];
  s.name  = name;
  s.us    = d < 0 ? 0u : (d > 0xFFFFFFFFll ? 0xFFFFFFFFu : static_cast<uint32_t>(d));
  s.ok    = ok;
  s.probe = probe;
  s.volts = volts;
  ++last_.nSteps;
  save();   // after the duration was taken: never inside a timed step
  if (printNow) printStep(static_cast<uint8_t>(last_.nSteps - 1));
}

void SleepModeClass::printStep(uint8_t i) const {
  const sleepmode::Step& s = last_.steps[i];
  char line[128];
  int n = snprintf(line, sizeof line, "sleep: %c%2u %-42s %-6s %11.3f ms", s.probe ? '*' : ' ',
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
  char line[160];
  snprintf(line, sizeof line,
           "sleep: slept %lu ms by millis() for %lu s asked; wake cause %d (%s); light-sleep return %d",
           static_cast<unsigned long>(last_.sleptMs), static_cast<unsigned long>(last_.askedS), last_.cause,
           last_.cause == static_cast<int>(ESP_SLEEP_WAKEUP_TIMER) ? "the timer" : "NOT the timer", last_.err);
  LOG(line);
  snprintf(line, sizeof line,
           "sleep: probe reading = mean of %lu conversions over %lu ms, as the app's live view: %.3f V, %.3f A",
           static_cast<unsigned long>(last_.frames), static_cast<unsigned long>(last_.windowMs),
           last_.volts, last_.amps);
  LOG(line);
  // The on-time a real wake would cost: the probe, timed above, plus the BLE
  // window a phone needs to connect, which this test does not run.
  const uint32_t onUs = sleepmode::onTimeMicros(probeUs, sleepmode::kDefaultWindowMs);
  snprintf(line, sizeof line,
           "sleep: >>> ON-TIME per wake = %.3f s  (probe %.3f ms, measured: the * steps; + BLE window %.1f s, planned)",
           onUs / 1e6, probeUs / 1000.0, sleepmode::kDefaultWindowMs / 1000.0);
  LOG(line);
  snprintf(line, sizeof line,
           "sleep: on %.2f %% of the time waking every 60 s; %.2f %% every 300 s",
           100.0 * (onUs / 1e6) / 60.0, 100.0 * (onUs / 1e6) / 300.0);
  LOG(line);
  LOG("sleep: `sleep calc <awake_mA> <sleep_mA>` turns your two meter readings into Ah/day and the bullet");
}

void SleepModeClass::printSleeping() const {
  LOG("sleep: >>> SLEEPING for", last_.askedS, "s - analog rail OFF, BLE off; serial is silent until the wake");
}

void SleepModeClass::printAwake() const {
  char line[120];
  snprintf(line, sizeof line, "sleep: >>> AWAKE after %lu ms by millis() - %s (wake cause %d)",
           static_cast<unsigned long>(last_.sleptMs),
           last_.cause == static_cast<int>(ESP_SLEEP_WAKEUP_TIMER) ? "woken by the timer" : "NOT woken by the timer",
           last_.cause);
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

void SleepModeClass::printAfter() const {
  switch (static_cast<sleepmode::After>(last_.after)) {
    case sleepmode::After::AppBack:
      LOG("sleep: after the wake an app reconnected with no reboot - BLE restarted advertising on its own",
          "(the link itself was dropped for the sleep)");
      break;
    case sleepmode::After::HealRestart:
      LOG("sleep: after the wake no app connected within", sleepmode::kHealAfterS,
          "s, so the board restarted itself - BLE may not restart after light sleep without a reboot (or no app tried)");
      break;
    default:
      LOG("sleep: no app has connected since the wake; if none does, the board restarts itself",
          sleepmode::kHealAfterS, "s after it");
      break;
  }
}

void SleepModeClass::printLast() const {
  if (last_.nSteps == 0) {
    LOG("sleep last: no sleep test to show - `sleep force` runs one (kept through a restart, not a power cut)");
    return;
  }
  if (restored_)
    LOG("sleep last: (this report was kept through", resetText(restoredWhy_), "- reset reason", restoredWhy_, ")");
  char head[160];
  snprintf(head, sizeof head, "sleep last: >>> TEST STARTED - sleep #%u, %lu s asked%s - * = part of a real wake-probe-sleep cycle",
           static_cast<unsigned>(last_.number), static_cast<unsigned long>(last_.askedS),
           last_.forced ? " (forced)" : "");
  LOG(head);
  // sleepIdx == nSteps: it went to sleep and the wake was never recorded.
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
    printAfter();
  } else if (last_.aborted) {
    LOG("sleep: >>> TEST ABORTED - the ADC did not answer after the wake (twice); the board restarted");
  } else {
    char line[160];
    snprintf(line, sizeof line, "sleep: >>> TEST DID NOT FINISH - the board reset %s step %u (%s)",
             slept && last_.sleepIdx == last_.nSteps ? "during the light sleep, after" : "after",
             static_cast<unsigned>(last_.nSteps), restored_ ? resetText(restoredWhy_) : "cause unknown");
    LOG(line);
  }
}

void SleepModeClass::calc(double awakeMa, double sleepMa, uint32_t periodS, uint32_t windowMs) const {
  if (!last_.valid) {
    LOG("sleep calc: needs a completed sleep test for the probe time - run `sleep force`, then this");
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
           "sleep calc: on-time per wake %.3f s = probe %.3f ms (measured, sleep #%u) + BLE window %.3f s (planned)",
           onUs / 1e6, probeUs / 1000.0, static_cast<unsigned>(last_.number), windowMs / 1000.0);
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
//  the sequence
// ---------------------------------------------------------------------------

void SleepModeClass::enter(uint32_t seconds) {
  last_        = SleepReport();
  last_.number = ++count_;
  last_.askedS = seconds;
  last_.forced = force_;
  restored_    = false;
  healArmed_   = false;
  save();   // the previous report gives way now, not at the first step
  const bool wasSampling = Sampler.running();
  int64_t t;

  char head[160];
  snprintf(head, sizeof head,
           "sleep: >>> TEST STARTED - sleep #%u this boot, %lu s asked%s - each step prints as it happens"
           " (* = part of a real probe cycle)",
           static_cast<unsigned>(count_), static_cast<unsigned long>(seconds), force_ ? " (forced)" : "");
  LOG(head);
  step("reply sent to the phone (flush wait)", requestUs_, true, false, true);

  // 1. The phone. No BLE link survives light sleep - the radio is powered
  //    down - so end it cleanly rather than let the supervision timer end it.
  t = nowUs();
  BLE.dropLinkForSleep();
  for (uint8_t i = 0; i < 100 && BLE.isConnected(); ++i) delay(10);   // up to 1 s: a few connection intervals
  step("BLE link dropped, advertising stopped", t, !BLE.isConnected(), false, true);

  t = nowUs();
  if (wasSampling) Sampler.stop();
  step(wasSampling ? "sampler stopped" : "sampler (was not running)", t, !Sampler.running(), false, true);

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
  //    no current, and DRDY's interrupt does not see a floating line. CS and
  //    the I2C lines float on their board pull-ups - if those pull-ups are on
  //    the always-on 3V3 rather than U4's output, they feed the unpowered parts
  //    through their clamps, and no firmware choice avoids it (SLEEP_BACKBONE.md).
  //    The LED anodes go low: LED off. Their levels are saved and put back on
  //    wake: LEDInterface does not re-send an unchanged colour, so a solid LED
  //    would otherwise stay dark after the wake and look like a board that
  //    never woke. (OUTPUT includes the input buffer on this core, so
  //    digitalRead returns the driven level; ezLED drives them digitally.)
  t = nowUs();
  const int ledLevel[3] = {digitalRead(pins_.ledR), digitalRead(pins_.ledG), digitalRead(pins_.ledB)};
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

  printSteps(firstDown, last_.nSteps);

  // 4. The rail. Last, so the parts are asleep before they lose power.
  //    Printed at once: what follows it is the sleep, not a timed step.
  t = nowUs();
  digitalWrite(pins_.analogLdoEn, LOW);
  step("analog LDO EN low (GPIO27): rail OFF", t, digitalRead(pins_.analogLdoEn) == LOW, true, true);

  // 5. Sleep. The loop watchdog is paused for the whole of it and for the
  //    restore below, as Console does for a long command; it is re-armed and
  //    fed once the parts are back. The UART is drained first: anything left
  //    in it when the clocks stop comes out garbled or not at all.
  last_.sleepIdx = last_.nSteps;
  printSleeping();
  Serial.flush();
  t = nowUs();
  const uint32_t t0ms = millis();
  disableLoopWDT();
  esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(seconds) * 1000000ULL);
  const esp_err_t err = esp_light_sleep_start();
  last_.sleptMs = millis() - t0ms;
  crash::loopFed();   // the loop's stamp is a minute old: a panic now must not read as a starved loop
  last_.err     = static_cast<int>(err);
  last_.cause   = static_cast<int>(esp_sleep_get_wakeup_cause());
  step("light sleep, timer wake", t,
       err == ESP_OK && last_.cause == static_cast<int>(ESP_SLEEP_WAKEUP_TIMER), false, false);
  printAwake();
  printStep(last_.sleepIdx);

  // ---- TIMED: the probe's waking half - the rail, the ADC, the reading. The
  // temperature sensor comes after it: its configure() prints a status block.
  const uint8_t firstUp = last_.nSteps;
  t = nowUs();
  pinMode(pins_.analogLdoEn, OUTPUT);
  digitalWrite(pins_.analogLdoEn, HIGH);
  delay(10);   // the same settling margin setup() allows the rail
  step("analog LDO EN high + 10 ms settle", t, true, true, false);

  // configure() RESETs the part and marks it awake (AdcSense.cpp, 0.47.0).
  t = nowUs();
  bool adcUp = AdcSense.reinit();
  if (!adcUp && wasSampling) {
    delay(50);   // one more try: the rail may have been slow
    adcUp = AdcSense.reinit();
  }
  step("ADC RESET + configure over SPI", t, adcUp, true, false);

  // The probe, averaged EXACTLY as the app's live view is: Telemetry sends the
  // mean of every good conversion since its last push (Sampler::intervalMean),
  // every BLE.streamRateMs() - 500 ms, about 1950 conversions, by default. The
  // sampler's rule per conversion is copied too: AdcSense.volts()/amps() of a
  // good frame, skipped if either is not finite. The only difference is the
  // four frames dropped first, because the part has just been RESET and its
  // filter is refilling - the live view never sees a RESET. So a probe reads
  // the same number the app would show, at the same noise.
  t = nowUs();
  float volts = NAN, amps = NAN;
  uint32_t frames = 0;
  const uint32_t windowMs = sleepmode::probeWindowMs(BLE.streamRateMs());
  if (adcUp) {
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
    }
  }
  last_.volts    = volts;
  last_.amps     = amps;
  last_.frames   = frames;
  last_.windowMs = windowMs;
  step("probe: live-view mean (4 frames dropped)", t, isfinite(volts), true, false, volts);

  printSteps(firstUp, last_.nSteps);

  if (wasSampling && !adcUp) {
    // It answered before the sleep and not after. Carrying on would leave a
    // board that silently measures nothing; a restart brings everything up
    // the way a boot does, and the boot report says why it happened. The
    // report survives it in RTC memory: `sleep last` shows TEST ABORTED.
    last_.aborted = true;
    save();
    LOG("sleep: >>> TEST ABORTED - the ADC did not answer after the wake (twice);",
        "restarting so the board measures again");
    Serial.flush();
    esp_restart();
  }

  // 6. The rest of the board, printed as it happens.
  t = nowUs();
  digitalWrite(pins_.ledR, ledLevel[0]);
  digitalWrite(pins_.ledG, ledLevel[1]);
  digitalWrite(pins_.ledB, ledLevel[2]);
  step("LED restored", t, true, false, true);

  // resume(), NOT configure(): configure() is the boot path, and after
  // shutdown() its Conf check latched the sensor STUCK on every wake (TempSense.cpp).
  t = nowUs();
  const bool tempBack = TempSense.resume(pins_.tempSda, pins_.tempScl, pins_.i2cHz);
  step("P3T1755 resume over I2C (SD=0, Conf re-synced)", t, tempBack, false, true);

  t = nowUs();
  if (wasSampling) Sampler.start();
  step(wasSampling ? "sampler restarted" : "sampler (left stopped)", t,
       wasSampling ? Sampler.running() : true, false, true);

  enableLoopWDT();
  crash::loopFed();
  last_.valid = true;
  last_.after = static_cast<uint8_t>(sleepmode::After::Pending);
  save();
  // The safety net (poll()): a fresh app connection cancels it; none within
  // kHealAfterS and the board restarts so BLE comes back.
  healDueMs_   = millis() + sleepmode::kHealAfterS * 1000u;
  healSawDown_ = !BLE.isConnected();
  healArmed_   = true;
  printSummary();
  printCompletion();
  LOG("sleep: advertising restarts on the next loop pass - reconnect the app and send `sleep last` to see this there");
  LOG("sleep: if no app connects within", sleepmode::kHealAfterS,
      "s the board restarts itself to bring BLE back; the report survives it");
}
