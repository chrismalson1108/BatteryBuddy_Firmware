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

  // 0.50.0 (review): the state of charge goes down with the board and comes back
  // at the cycle's next boot (SleepCycle.h, carrySoc). noteSoc(): main.cpp, every
  // pass, what the count is now. takeCarriedSoc(): setup(), after socstore::applyTo
  // and before anything publishes the count; true once, when this boot is a
  // cycle's wake and the carried figure may be resumed.
  // n.uncountedS is the tracker's own tally (soc::Tracker::uncountedS): a figure still
  // resumed keeps the time asleep it came back with, one anchored this boot has none.
  // ⚠️ NOT KEPT HERE ANY MORE (fifth review): in this object's RAM an ordinary restart
  // between two cycles lost it, and the figure came back from NVS as if it had never slept.
  void noteSoc(const sleepcycle::SocNote& n) { soc_ = n; }
  bool takeCarriedSoc(sleepcycle::SocNote* out);
  // The park's sums the same way (SleepCycle.h, carryPark): notePark() every pass,
  // takeCarriedPark() in setup(), true once on a cycle's wake that carried a park.
  void notePark(const sleepcycle::ParkNote& p) { park_ = p; }
  bool takeCarriedPark(sleepcycle::ParkNote* out);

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
  sleepcycle::SocNote soc_ = sleepcycle::noSoc();   // the count now (noteSoc)
  bool     soc_taken_   = false;
  sleepcycle::ParkNote park_ = sleepcycle::noPark();   // the park now (notePark)
  bool     park_taken_  = false;
  sleepcycle::Wake   last_wake_ = sleepcycle::Wake::None;
  sleepcycle::Entry  entry_{sleepcycle::Hold::Off, sleepcycle::kNotScheduled};
  sleepcycle::Entry  told_{sleepcycle::Hold::Off, sleepcycle::kNotScheduled};   // entryAfterPhone()
  bool     nvs_open_    = false;
  bool     in_window_   = false;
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
