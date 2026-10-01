// Fault.h - one shared "is anything wrong?" flag for the whole system.
//
// Each module that can fail owns one FaultId and reports its own state from its
// own .cpp, e.g.:
//
//   Fault.set(FaultId::TempSense, !sensorResponding);
//
// main's status-LED policy turns the LED red whenever Fault.any() is true, so a
// module never has to know about the LED - it just says whether it's healthy.
// set() is a plain flag write (no bus traffic) and safe to call every loop.

#pragma once
#include <Arduino.h>

// One bit each. Add an entry when a new module can fault; keep Count last.
enum class FaultId : uint8_t {
  TempSense,   // P3T1755 not responding on I2C
  Ble,         // BLE stack failed to start
  Adc,         // ADS131M02: set by AdcSense (begin() and every poll()) while the part
               // is not answering, and while a polled frame is rejected or stale; it
               // clears itself the moment good frames return. Not latched.
  Count
};

class FaultRegistry {
 public:
  void set(FaultId id, bool active);          // raise (active) / clear one bit; logs the edge
  bool raised(FaultId id) const;
  bool any() const { return bits_ != 0; }     // true if any module has a fault up
  uint16_t mask() const { return bits_; }     // bit per FaultId, for logging

 private:
  uint16_t bits_ = 0;
};

extern FaultRegistry Fault;   // the one shared instance
