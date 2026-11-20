// Host overlay for src/Clock.h: the four calls Store makes, on a clock the
// harness sets (shim::setEpoch).
#pragma once
#include <cstdint>
namespace clk {
void begin();
uint32_t epochNow();
bool synced();
void saveFloor(uint32_t epoch);
bool syncFromPhone(uint32_t phoneEpoch);
bool rtcSetByPhone();   // shim::setRtcSetByPhone; true by default so older scenarios write at once
}  // namespace clk
