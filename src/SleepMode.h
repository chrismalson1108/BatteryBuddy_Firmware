// SleepMode - deep sleep with the analog rail OFF, for measuring the board's
// quiescent current and the on-time of one wake. The pure decisions and
// arithmetic are in SleepPolicy.h.
//
//   setup():  SleepMode.wake(PIN_ANALOG_LDO_EN);  FIRST in the Sensors section, before EN goes high
//             TempSense.configure(..., <wake()'s result>);  AdcSense.configure(...);
//             SleepMode.begin(kSleepPins);         after the sensors, BEFORE Sampler.begin()
//   console:  sleep [5..3600] [force]      (also from the app's developer mode,
//             sleep last                    via the remote console - no new
//             sleep calc <awake_mA> <sleep_mA> [period_s] [window_s]     opcode)
//   loop():   SleepMode.poll();            (does nothing unless a sleep is due or a wake's report is unprinted)
//
// WHAT A SLEEP DOES, IN ORDER (SleepMode.cpp). Every step is printed and timed:
//   1. the reply leaves over BLE (kFlushMs), then the link is dropped and
//      advertising stops;
//   2. the sampler stops; the ADC goes to STANDBY (SPI) and the P3T1755 to
//      SHUTDOWN (I2C);
//   3. the SPI, I2C and LEDC pins are released, the LED goes dark;
//   4. U4's EN (GPIO27) goes low and is HELD low (gpio_hold_en): the 3.3 V
//      analog rail, the ADS131M02, the P3T1755 and the MAX40056 lose power.
//      R25 pulls EN low as well; the hold makes it certain through the sleep;
//   5. esp_deep_sleep_start() with a timer wake of N seconds. The CPUs, the RAM
//      and the radio power down; only the RTC - its slow clock, its timer and
//      RTC SRAM - stays on;
//   6. THE WAKE IS A BOOT: ROM, bootloader, setup(). wake() releases the hold
//      before setup() drives EN high; the sensors configure as at any boot
//      (the P3T1755 told the SD = 1 is ours); begin() times the boot from the
//      RTC tick the timer fired at, takes the probe - the mean of every
//      conversion over the app's live-view window (500 ms by default), exactly
//      as Telemetry averages them - and writes it to RTC SRAM. BLE advertises
//      as after any reboot, and the app reconnects to it.
//
// TWO CALLERS: the `sleep` console command (USB or the app's remote console), a
// single measured sleep; and the automatic sleep cycle (SleepAuto.cpp, off by
// default), one sleep per period through sleepForCycle(). On a boot that is
// neither's wake, wake() and begin() only release a hold that is not there and
// read RTC SRAM.
//
// The milestones print as `sleep: >>> ...` lines: TEST QUEUED (the command's
// reply), TEST STARTED, SLEEPING for N s, then after the wake AWAKE, TEST
// COMPLETED with the count of failed steps. The phone's link is down from step
// 1 until it reconnects after the boot, so the steps print live only on USB
// serial (the wake's after the boot report). Every step's result and duration
// is kept in RTC SRAM and `sleep last` replays them in the app, markers
// included. The * steps - the parts down, the boot, the parts up, the reading -
// are what a real wake-probe-sleep cycle would do with this firmware; their sum
// is the on-time per probe, which `sleep calc` turns into the report's numbers
// from the operator's meter readings. The firmware measures no current.
//
// ⚠️ UNVERIFIED ON HARDWARE. Written without a board. What only the bench can
// show: that EN stays low through the sleep (the analog rail reads 0 V); the
// boot time; and the currents. docs/SLEEP_BACKBONE.md says how to measure them.

#pragma once
#include <Arduino.h>
#include <stdint.h>

#include "SleepPolicy.h"

// The pins the sleep must release. main.cpp owns the pin map.
struct SleepPins {
  uint8_t analogLdoEn;      // GPIO27, U4 (TPS78433B) EN
  uint8_t ledR, ledG, ledB;
  uint8_t tempSda, tempScl; // P3T1755 I2C
  uint8_t tempAddr;
  uint32_t i2cHz;
  uint8_t adcMosi, adcMiso, adcSclk, adcCs, adcReady, adcClkin;
};

// The last sleep, step by step. Copied to RTC SRAM at every step, so the wake
// (a boot), a software restart, a panic or a watchdog reset keeps it; a
// power-on (the EN button, a power cut) does not. Must stay trivially copyable.
struct SleepReport {
  bool     valid     = false;  // the wake was recorded: TEST COMPLETED
  bool     forced    = false;
  bool     cycle     = false;  // one sleep of the automatic cycle, not a `sleep` test
  uint16_t number    = 0;      // the test's number since power-on (the probe ring's total)
  uint32_t askedS    = 0;
  uint32_t onMs      = 0;      // onMs() as this sleep began: the whole time on of the wake before it
  uint32_t sleptMs   = 0;      // the sleep by the RTC: its start to the tick the timer fired at
  int      cause     = 0;      // esp_sleep_get_wakeup_cause() on the wake's boot
  int      resetWhy  = 0;      // esp_reset_reason() of that boot: ESP_RST_DEEPSLEEP
  uint64_t sleepTick = 0;      // rtc_time_get() just before esp_deep_sleep_start()
  uint32_t calPeriod = 0;      // esp_clk_slowclk_cal_get() then: the tick, in the timer's own unit
  // The probe's reading: the mean of every good conversion over the app's
  // live-view window, as Sampler::intervalMean gives Telemetry.
  float    volts     = NAN;
  float    amps      = NAN;
  uint32_t frames    = 0;      // conversions in the mean
  uint32_t windowMs  = 0;      // the live-view window used (sleepmode::probeWindowMs)
  uint8_t  sleepIdx  = 0xFF;   // the deep-sleep step: `sleep last` puts the SLEEPING/AWAKE markers there
  uint8_t  nSteps    = 0;
  sleepmode::Step steps[sleepmode::kMaxSteps];
};

class SleepModeClass {
 public:
  // FIRST in setup()'s Sensors section, BEFORE the analog rail is switched on.
  // Releases GPIO27's deep-sleep hold - without that, EN stays low and the
  // rail cannot come on - takes back what RTC SRAM kept, and returns true when
  // this boot is a sleep test's wake, for TempSense.configure()'s afterSleepTest.
  bool wake(uint8_t analogLdoEnPin);

  // After the sensors are configured, BEFORE Sampler.begin(): on a sleep test's
  // wake, times the boot and takes the probe reading straight from the ADC
  // (which only works while the sampler does not own it) into RTC SRAM.
  void begin(const SleepPins& pins);

  // Queue a sleep. Refused, with the reason printed, unless the car is parked
  // and no transfer, crank, flash hold or unconfirmed OTA image is in the way.
  // `force` waives the car state and the flash hold for a bench board
  // (SleepPolicy.h). Returns false if refused.
  bool request(uint32_t seconds, bool force);

  bool pending() const { return pending_; }

  // --- for the sleep cycle (SleepAuto.cpp, 0.48.0) ---
  // Would a sleep be allowed right now, and if not, why.
  bool ready(bool force) { return begun_ && !pending_ && verdict(force) == sleepmode::Verdict::Ok; }
  const char* refusal(bool force) { return begun_ ? sleepmode::verdictText(verdict(force)) : "not started"; }
  // Sleep now, as one sleep of a cycle: the same steps and record, one line
  // printed instead of the test's. Does not return. The caller has checked ready().
  void sleepForCycle(uint32_t seconds, bool forced);
  // This boot is a sleep's wake and its probe was recorded; the figures.
  bool     wokeThisBoot() const { return woke_; }
  uint32_t lastSleptMs() const { return last_.sleptMs; }
  // Time on since the timer fired, the ROM and the bootloader included (0 on a
  // boot that is no sleep's wake), and the same for the previous wake, whole.
  uint32_t onMs() const;
  uint32_t lastOnMs() const { return last_.onMs; }
  float    lastVolts() const { return last_.volts; }
  float    lastAmps() const { return last_.amps; }

  // Call from loop(). Prints a wake's report on the first pass after the boot;
  // runs a queued sleep once its flush delay has passed, re-checking the guard
  // first because the car may have started in the meantime.
  void poll();

  // `sleep last`: every step of the last sleep, its result and duration, and
  // the probe readings RTC SRAM holds.
  void printLast() const;

  // `sleep calc`: the operator's meter readings and the on-time per wake
  // (sleepmode::onTimeMicros), as the report's figures and bullet. Needs a
  // completed test since power-on.
  void calc(double awakeMa, double sleepMa, uint32_t periodS, uint32_t windowMs) const;

 private:
  sleepmode::Verdict verdict(bool force);
  void refused(const char* what, sleepmode::Verdict v);
  void enter(uint32_t seconds, bool cycle);   // does not return: the wake is a boot
  void recordWake();
  // Record one step: its duration from t0Us to now (step) or as given
  // (record). Printed at once when printNow, else later by printSteps()
  // (inside a timed section a print would add its UART time to the next step).
  void step(const char* name, int64_t t0Us, bool ok, bool probe, bool printNow, float volts = NAN);
  void record(const char* name, uint32_t us, bool ok, bool probe, float volts = NAN);
  void printStep(uint8_t i) const;
  void printSteps(uint8_t from, uint8_t to) const;
  void printSummary() const;
  void printRing() const;
  // The `>>>` markers: the same lines live and in `sleep last`.
  void printSleeping() const;
  void printAwake() const;
  void printCompletion() const;
  // RTC SRAM (SleepMode.cpp): save() after every change to the report,
  // ringSave() after every change to the readings; both read back in wake().
  void save();
  void restore();
  void ringSave();
  void ringLoad();

  SleepPins   pins_{};
  bool        wakeChecked_ = false;   // wake() has run this boot
  bool        waking_      = false;   // this boot is a sleep test's wake
  bool        printWake_   = false;   // its report is still to print (poll())
  bool        woke_        = false;   // recordWake() ran this boot
  uint64_t    wakeTick_    = 0;       // rtc_time_get() as wake() was entered
  int64_t     wakeUs_      = 0;       // esp_timer_get_time() then: microseconds since the app started
  uint32_t    preAppMs_    = 0;       // the timer firing to the app starting, by the RTC
  bool        restored_    = false;   // last_ came from before this boot
  int         restoredWhy_ = 0;       // esp_reset_reason() of this boot
  bool        begun_       = false;
  bool        pending_     = false;
  bool        force_       = false;
  uint32_t    seconds_     = 0;
  uint32_t    dueMs_       = 0;
  int64_t     requestUs_   = 0;
  SleepReport last_;
  sleepmode::ProbeRing ring_{};
};

extern SleepModeClass SleepMode;
