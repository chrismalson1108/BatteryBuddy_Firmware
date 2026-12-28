// SleepAuto - runs the sleep cycle (0.48.0). The decisions are SleepCycle.h's
// (pure, tested); SleepMode.cpp does the sleeping. This file holds what they
// need: the NVS settings ("bbsleep"), the state RTC SRAM carries from one deep
// sleep to the next, and the calls main.cpp, Ble.cpp and Console.cpp make.
// docs/SLEEP_BACKBONE.md; docs/APP_SLEEP_INTEGRATION.md for the phone.
//
// loopTask only, except queueConfig()/queueNow(), which the BLE task calls.

#pragma once
#include <stddef.h>
#include <stdint.h>

#include "SleepCycle.h"

class SleepAutoClass {
 public:
  // setup(), BEFORE socstore::begin() and BLE.begin(): settings, and whether
  // this boot is a cycle's timed wake.
  void load();
  // setup(), right after SleepMode.begin(): judges the wake's probe reading and
  // credits the time asleep to the idle and park clocks.
  void probed();
  // loop(), after SleepMode.poll().
  void poll();

  // A timed wake that has not become a full one: the green LED stays dark (a
  // fault still shows), SocStore saves nothing and the boot is not counted.
  bool inWindow() const { return in_window_; }

  // Resting time from before this boot, for main.cpp's rest clock: the car
  // rested through the sleep. Taken once; 0 when there is none, or when the
  // wake says the car did something.
  uint32_t takeRestCarryMs();
  bool restCarried() const { return rest_taken_; }

  // The app, on the BLE task: validated here, applied by poll().
  bool queueConfig(const uint8_t* arg, size_t n);
  void queueNow();

  // CHR_SLEEP's frame (wire::SIZE_SLEEP_STATE bytes).
  void pack(uint8_t* b) const;

  // `sleep auto ...`
  void console(const char* arg);

 private:
  void setConfig(const sleepcycle::Config& c);
  void requestNow(bool force);
  void startCycle(bool force, bool asked);
  void goSleep();   // does not return
  void fullWake(sleepcycle::Wake why);
  void pushAdvert();
  void printStatus() const;
  sleepcycle::EntryInputs entryInputs(car::State st) const;

  sleepcycle::Config cfg_;
  sleepcycle::Idle   idle_;
  sleepcycle::Carry  carry_{};
  sleepcycle::Wake   last_wake_ = sleepcycle::Wake::None;
  sleepcycle::Entry  entry_{sleepcycle::Hold::Off, sleepcycle::kNotScheduled};
  sleepcycle::Entry  told_{sleepcycle::Hold::Off, sleepcycle::kNotScheduled};   // entryAfterPhone()
  bool     nvs_open_    = false;
  bool     in_window_   = false;
  bool     armed_       = false;
  bool     rest_taken_  = false;
  bool     measuring_   = false;
  uint32_t rest_carry_s_ = 0;
  uint32_t last_ms_     = 0;
  uint32_t adv_ms_      = 0;   // millis() when advertising started
  bool     adv_seen_    = false;
  bool     now_pending_ = false, now_force_ = false;
  uint32_t now_due_ms_  = 0;
};

extern SleepAutoClass SleepAuto;
