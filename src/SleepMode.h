// SleepMode - light sleep with the analog rail OFF, for measuring the board's
// quiescent current. The pure decisions are in SleepPolicy.h.
//
//   setup():  SleepMode.begin(kSleepPins);
//   console:  sleep [5..3600] [force] (also from the app's developer mode, via the
//                                      remote console - no new opcode)
//   loop():   SleepMode.poll();      (one call; does nothing unless a sleep is due)
//
// WHAT A SLEEP DOES, IN ORDER (SleepMode.cpp):
//   1. the phone's link is dropped and advertising stops; the console reply has
//      had kFlushMs to leave first;
//   2. the ADC goes to STANDBY and the P3T1755 to SHUTDOWN, over their own buses;
//   3. the SPI, I2C and LEDC pins are released, and the LED pins driven low;
//   4. U4's EN (GPIO27) goes low: the 3.3 V analog rail, the ADS131M02, the
//      P3T1755 and the MAX40056 lose power;
//   5. esp_light_sleep_start() with a timer wake of N seconds;
//   6. on wake: EN high, TempSense and AdcSense reconfigured (the parts lost
//      their registers with their power), the sampler restarted if it had been
//      running, and advertising restarts from Ble::poll().
//
// ⚠️ UNVERIFIED ON HARDWARE. This was written without a board. What only the
// bench can show: that advertising comes back after the wake; that millis()
// advances by the sleep (the clock the estimators use); and what the
// quiescent current is. docs/SLEEP_BACKBONE.md says how to measure it.

#pragma once
#include <Arduino.h>
#include <stdint.h>

#include "SleepPolicy.h"

// The pins the sleep must release and restore. main.cpp owns the pin map.
struct SleepPins {
  uint8_t analogLdoEn;      // GPIO27, U4 (TPS78433B) EN
  uint8_t ledR, ledG, ledB;
  uint8_t tempSda, tempScl; // P3T1755 I2C
  uint8_t tempAddr;
  uint32_t i2cHz;
  uint8_t adcMosi, adcMiso, adcSclk, adcCs, adcReady, adcClkin;
};

class SleepModeClass {
 public:
  // Stores the pins. Call once in setup(), after the sensors are configured.
  void begin(const SleepPins& pins);

  // Queue a sleep. Refused, with the reason printed, unless the car is parked
  // and no transfer, crank or flash hold is in progress. `force` waives the
  // car state and the flash hold for a bench board (SleepPolicy.h). Returns
  // false if refused.
  bool request(uint32_t seconds, bool force);

  bool pending() const { return pending_; }

  // Call from loop(). Runs a queued sleep once its flush delay has passed.
  // Re-checks the guard first, because the car may have started in the meantime.
  void poll();

 private:
  sleepmode::Verdict verdict(bool force);
  void refused(const char* what, sleepmode::Verdict v);
  void enter(uint32_t seconds);

  SleepPins pins_{};
  bool      begun_   = false;
  bool      pending_ = false;
  bool      force_   = false;
  uint32_t  seconds_ = 0;
  uint32_t  dueMs_   = 0;
};

extern SleepModeClass SleepMode;
