// SleepMode.cpp - the light-sleep sequence. The decisions are in SleepPolicy.h;
// the header says what the sequence does, and in what order.

#include "SleepMode.h"

#include <SPI.h>
#include <Wire.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <Ble.h>
#include <Log.h>

#include "AdcSense.h"
#include "CrashReport.h"
#include "Live.h"
#include "Ota.h"
#include "Sampler.h"
#include "Store.h"
#include "TempSense.h"

SleepModeClass SleepMode;

void SleepModeClass::begin(const SleepPins& pins) {
  pins_  = pins;
  begun_ = true;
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
  pending_ = true;
  seconds_ = seconds;
  force_   = force;
  dueMs_   = millis() + sleepmode::kFlushMs;
  LOG("sleep:", seconds, "s of light sleep in", sleepmode::kFlushMs, "ms", force ? "(FORCED)." : ".",
      "The BLE link will drop; the board wakes by its own timer.");
  return true;
}

void SleepModeClass::poll() {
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

void SleepModeClass::enter(uint32_t seconds) {
  const bool wasSampling = Sampler.running();
  Serial.flush();

  // 1. The phone. A BLE link cannot survive light sleep, so end it cleanly
  //    rather than let the supervision timer end it under us.
  BLE.dropLinkForSleep();
  for (uint8_t i = 0; i < 30 && BLE.isConnected(); ++i) delay(10);   // up to 300 ms

  // 2. The ICs, over their own buses, while they still have power.
  if (wasSampling) Sampler.stop();
  const bool adcStandby = AdcSense.standby();
  const bool tempShut   = TempSense.shutdown();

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

  // The BLE link is gone by now, so this line and the ones after it reach the
  // serial monitor only. The phone gets the `sleep` reply from the earlier
  // flush delay.
  LOG("sleep: ADC standby", adcStandby ? "ok" : "NOT confirmed",
      "- P3T1755 shutdown", tempShut ? "ok" : "NOT confirmed",
      "- analog rail OFF, light sleep for", seconds, "s");
  Serial.flush();

  // 4. The rail. Last, so the parts are asleep before they lose power.
  digitalWrite(pins_.analogLdoEn, LOW);

  // 5. Sleep. The loop watchdog is paused for the whole of it and for the
  //    restore below, as Console does for a long command; it is re-armed and
  //    fed once the parts are back.
  const uint32_t t0 = millis();
  disableLoopWDT();
  esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(seconds) * 1000000ULL);
  const esp_err_t err = esp_light_sleep_start();
  const uint32_t slept = millis() - t0;
  const esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();

  // 6. Wake. The rail first, then the parts get their configuration back.
  pinMode(pins_.analogLdoEn, OUTPUT);
  digitalWrite(pins_.analogLdoEn, HIGH);
  delay(10);   // the same settling margin setup() allows the rail
  digitalWrite(pins_.ledR, ledLevel[0]);
  digitalWrite(pins_.ledG, ledLevel[1]);
  digitalWrite(pins_.ledB, ledLevel[2]);
  const bool tempBack = TempSense.configure(pins_.tempSda, pins_.tempScl, pins_.tempAddr, pins_.i2cHz);
  // configure() RESETs the part and marks it awake (AdcSense.cpp, 0.47.0).
  if (!AdcSense.reinit() && wasSampling) {
    delay(50);   // one more try: the rail may have been slow
    AdcSense.reinit();
  }
  if (wasSampling && !AdcSense.isOnline()) {
    // It answered before the sleep and not after. Carrying on would leave a
    // board that silently measures nothing; a restart brings everything up
    // the way a boot does, and the boot report says why it happened.
    LOG("sleep: the ADC did not answer after the wake (twice) - restarting so the board measures again");
    Serial.flush();
    esp_restart();
  }
  if (wasSampling) Sampler.start();
  enableLoopWDT();
  crash::loopFed();

  LOG("sleep: woke after", slept, "ms, asked", seconds * 1000u, "ms; esp_err",
      static_cast<int>(err), "wake cause", static_cast<int>(cause),
      "(timer is", static_cast<int>(ESP_SLEEP_WAKEUP_TIMER), ")");
  LOG("sleep: ADC", AdcSense.isOnline() ? "answering" : "NOT answering",
      "- P3T1755", tempBack ? "configured" : "NOT configured",
      "- sampler", Sampler.running() ? "running" : "stopped");
}
