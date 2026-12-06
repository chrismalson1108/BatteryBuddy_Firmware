// SleepMode - light sleep with the analog rail OFF, for measuring the board's
// quiescent current. The pure decisions and arithmetic are in SleepPolicy.h.
//
//   setup():  SleepMode.begin(kSleepPins);
//   console:  sleep [5..3600] [force]      (also from the app's developer mode,
//             sleep last                    via the remote console - no new
//             sleep calc <awake_mA> <sleep_mA> [period_s]        opcode)
//   loop():   SleepMode.poll();            (does nothing unless a sleep is due)
//
// WHAT A SLEEP DOES, IN ORDER (SleepMode.cpp). Every step is printed and timed:
//   1. the reply leaves over BLE (kFlushMs), then the link is dropped and
//      advertising stops;
//   2. the sampler stops; the ADC goes to STANDBY (SPI) and the P3T1755 to
//      SHUTDOWN (I2C);
//   3. the SPI, I2C and LEDC pins are released, the LED goes dark;
//   4. U4's EN (GPIO27) goes low: the 3.3 V analog rail, the ADS131M02, the
//      P3T1755 and the MAX40056 lose power;
//   5. esp_light_sleep_start() with a timer wake of N seconds;
//   6. on wake: EN high, the ADC RESET and configured, then the probe - the
//      mean of every conversion over the app's live-view window (500 ms by
//      default, ~1950 conversions), exactly as Telemetry averages them - the
//      LED restored, the P3T1755 resumed (SD = 0; never configure(), the boot
//      path, whose Conf check would latch it STUCK), the sampler restarted;
//      advertising restarts from Ble::poll().
//
// DORMANT UNTIL COMMANDED: nothing calls request() but the `sleep` console
// command (USB or the app's remote console). There is no timer, no trigger and
// no automatic entry.
//
// The milestones print as `sleep: >>> ...` lines so they stand out from the
// steps: TEST QUEUED (the command's reply), TEST STARTED, SLEEPING for N s,
// AWAKE after N ms, then TEST COMPLETED with the count of failed steps, or
// TEST ABORTED if the ADC never came back and the board restarts.
//
// The phone's link is down from step 1 to after step 6, so the steps print
// live only on USB serial. Each step's result and duration is kept in RAM and
// `sleep last` replays them in the app, markers included. Steps 2-4 and the wake's rail, ADC and
// first voltage are the ones a real wake-probe-sleep cycle would do; their sum
// is the on-time per probe, which `sleep calc` turns into the report's numbers
// from the operator's meter readings. The firmware measures no current.
//
// ⚠️ UNVERIFIED ON HARDWARE. Written without a board. What only the bench can
// show: that advertising comes back after the wake; that millis() advances by
// the sleep; and the currents. docs/SLEEP_BACKBONE.md says how to measure them.
// Because the first is unknown, the report survives a restart (RTC memory) and
// a board no app reconnects to within 90 s of the wake restarts itself.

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

// The last sleep, step by step. Copied to RTC memory at every step, so a
// software restart, a panic or a watchdog reset keeps it; a power-on (the EN
// button, a power cut) does not. Must stay trivially copyable for that copy.
struct SleepReport {
  bool     valid    = false;  // the test reached TEST COMPLETED
  bool     aborted  = false;  // the ADC did not come back; the board restarted
  uint8_t  after    = 0;      // sleepmode::After: what happened after the wake
  uint16_t number   = 0;      // sleeps this boot
  uint32_t askedS   = 0;
  bool     forced   = false;
  uint32_t sleptMs  = 0;      // millis() across esp_light_sleep_start()
  int      cause    = 0;      // esp_sleep_get_wakeup_cause()
  int      err      = 0;      // esp_light_sleep_start()'s return
  // The probe's reading: the mean of every good conversion over the app's
  // live-view window, as Sampler::intervalMean gives Telemetry.
  float    volts    = NAN;
  float    amps     = NAN;
  uint32_t frames   = 0;      // conversions in the mean
  uint32_t windowMs = 0;      // the live-view window used (sleepmode::probeWindowMs)
  uint8_t  sleepIdx = 0xFF;   // the light-sleep step: `sleep last` puts the SLEEPING/AWAKE markers there
  uint8_t  nSteps   = 0;
  sleepmode::Step steps[sleepmode::kMaxSteps];
};

class SleepModeClass {
 public:
  // Stores the pins and takes back a report a restart left in RTC memory.
  // Call once in setup(), after the sensors are configured.
  void begin(const SleepPins& pins);

  // Queue a sleep. Refused, with the reason printed, unless the car is parked
  // and no transfer, crank or flash hold is in progress. `force` waives the
  // car state and the flash hold for a bench board (SleepPolicy.h). Returns
  // false if refused.
  bool request(uint32_t seconds, bool force);

  bool pending() const { return pending_; }

  // Call from loop(). Runs a queued sleep once its flush delay has passed.
  // Re-checks the guard first, because the car may have started in the meantime.
  // After a test, runs the safety net: no app within kHealAfterS of the wake
  // and the board restarts itself (SleepPolicy.h).
  void poll();

  // `sleep last`: every step of the last sleep, with its result and duration.
  void printLast() const;

  // `sleep calc`: the operator's meter readings and the on-time per wake (the
  // measured probe plus the planned BLE window), as the report's figures and
  // bullet. Needs one sleep this boot.
  void calc(double awakeMa, double sleepMa, uint32_t periodS, uint32_t windowMs) const;

 private:
  sleepmode::Verdict verdict(bool force);
  void refused(const char* what, sleepmode::Verdict v);
  void enter(uint32_t seconds);
  // Record one step: its duration from t0Us to now. Printed at once when
  // printNow, else later by printSteps() (inside a timed section a print
  // would add its own UART time to the step after it).
  void step(const char* name, int64_t t0Us, bool ok, bool probe, bool printNow, float volts = NAN);
  void printStep(uint8_t i) const;
  void printSteps(uint8_t from, uint8_t to) const;
  void printSummary() const;
  // The `>>>` markers: the same lines live and in `sleep last`.
  void printSleeping() const;
  void printAwake() const;
  void printCompletion() const;
  void printAfter() const;
  // The report in RTC memory (SleepMode.cpp): save() after every change,
  // restore() once in begin().
  void save();
  void restore();

  SleepPins   pins_{};
  bool        restored_      = false;   // last_ came from before a restart
  int         restoredWhy_   = 0;       // esp_reset_reason() of that restart
  bool        healArmed_     = false;   // a test completed and no app has connected since
  bool        healSawDown_   = false;   // the link has been seen down since it was armed
  uint32_t    healDueMs_     = 0;
  bool        begun_     = false;
  bool        pending_   = false;
  bool        force_     = false;
  uint32_t    seconds_   = 0;
  uint32_t    dueMs_     = 0;
  int64_t     requestUs_ = 0;
  uint16_t    count_     = 0;
  SleepReport last_;
};

extern SleepModeClass SleepMode;
