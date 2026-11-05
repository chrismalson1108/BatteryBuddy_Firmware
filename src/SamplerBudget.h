// SamplerBudget - how long the sampler may hold core 1 without blocking (0.45.3, stage C).
//
// ⚠️ WHY THIS EXISTS. samplerTask runs at priority 5 on core 1; loopTask - which
// runs setup() and then loop() - is priority 1 on the same core. ulTaskNotifyTake
// returns AT ONCE when a conversion is already waiting, so a pass that takes as
// long as the conversion period never blocks, and loopTask never runs again.
// That is the most likely reason 0.44.0 (OSR 512, 128 us per conversion) never
// reached loop() on board 1c8f5733cfae: Bluetooth (core 0) answered, STATUS
// stayed at its BLE.begin value (uptime 4.9 s) on every boot, the LED stayed
// dark, and no watchdog was armed yet to say so. NOT MEASURED - which is why
// PassStats exists.
//
// THE BOUND. When the task has gone kMaxBusyUs without once blocking, it gives
// core 1 away for kYieldTicks. The conversions it misses show up as a long gap,
// which lostConversions() already counts (and SAMPLES_LOST flags inside a
// crank), so a starved sampler costs measured, flagged data instead of a dead
// board. A sampler that keeps up blocks every pass and never yields.
//
// Pure: no Arduino, no FreeRTOS. test/samplerbudget_vectors.cpp pins it.

#pragma once
#include <stdint.h>

namespace sbudget {

// A wait shorter than this returned a notification that was already pending:
// the task did not block. Taking a pending notification costs a few us; a real
// block lasts until the next DRDY edge.
constexpr uint32_t kBlockedUs = 20;
// Longest run on core 1 without blocking: 2 ms, ~15 conversions at OSR 512.
// Long enough that a crank's tight stretch is not cut into, short enough that
// loopTask's 10 s watchdog and its 20 ms cadence are never threatened.
constexpr uint32_t kMaxBusyUs = 2000;
// The yield. The FreeRTOS tick is 1 kHz (CONFIG_FREERTOS_HZ), and vTaskDelay(1)
// can return at the very next tick edge, so 2 ticks guarantees at least 1 ms.
constexpr uint32_t kYieldTicks = 2;

inline bool blocked(uint32_t waitUs) { return waitUs >= kBlockedUs; }

inline bool overBudget(uint32_t nowUs, uint32_t lastBlockUs) {
  return (uint32_t)(nowUs - lastBlockUs) >= kMaxBusyUs;
}

// What one pass cost, for the console's `sampler` and for deciding whether OSR
// 512 fits at all. A pass runs from the wake to the top of the next iteration,
// so a finishCrank (a 32.9 KB LittleFS write) is in maxUs - read it with that in mind.
struct PassStats {
  uint32_t passes = 0;      // passes measured
  uint32_t unblocked = 0;   // of them, woken by an already-pending conversion
  uint32_t yields = 0;      // times the bound gave core 1 away
  uint32_t maxUs = 0;
  uint64_t sumUs = 0;

  void add(uint32_t us, bool didBlock) {
    ++passes;
    if (!didBlock) ++unblocked;
    if (us > maxUs) maxUs = us;
    sumUs += us;
  }
  uint32_t meanUs() const { return passes ? (uint32_t)(sumUs / passes) : 0; }
};

}  // namespace sbudget
