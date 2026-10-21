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
#include <atomic>

// One bit each. Add an entry when a new module can fault; keep Count last.
enum class FaultId : uint8_t {
  TempSense,   // P3T1755: no reading (address or data phase failed), or its
               // reading held stuck by TempStuck.h (0.33.0)
  Ble,         // BLE stack failed to start
  Adc,         // ADS131M02: written from `online_` by AdcSense::configure() (boot, and
               // the sampler-task zero-frame reinit). poll() also raises it for a
               // rejected or stale frame and clears it once good frames return, but
               // poll() runs only while the Sampler is stopped (main.cpp). The sampler
               // path (sampleNoWait) never raises it for CRC-rejected or all-zero
               // frames, and if a reinit leaves the part offline nothing clears it.
  CurrentSign, // 0.34.0 (B4.7): three crank records in a row rejected as current INTO the
               // battery at more than 300 A (CrankGate.h SignWatch) - "current sign
               // reversed?". Latched; cleared by the next record the crank gate keeps.
  Count
};

class FaultRegistry {
 public:
  void set(FaultId id, bool active);          // raise (active) / clear one bit; logs the edge
  bool raised(FaultId id) const;
  bool any() const { return bits_.load() != 0; }   // true if any module has a fault up
  uint16_t mask() const { return static_cast<uint16_t>(bits_.load()); }   // bit per FaultId, for logging

 private:
  // Atomic since 0.34.0 (B4.7 review round 2): CurrentSign is set from the sampler task, the others from
  // loopTask, so a plain read-modify-write could drop a bit when two edges land at once on two cores.
  // 32-bit so the ESP32's native compare-and-swap word is used; mask() still reports the low 16.
  std::atomic<uint32_t> bits_{0};
};

extern FaultRegistry Fault;   // the one shared instance

const char *faultName(FaultId id);   // "temperature sensor", "bluetooth", "ADC" - for the console
