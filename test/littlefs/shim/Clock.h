// Host overlay for src/Clock.h: the calls Store makes, on a clock the
// harness sets (shim::setEpoch).
#pragma once
#include <cstdint>
namespace clk {
void begin();
uint32_t epochNow();
bool synced();
void saveFloor(uint32_t epoch);
uint32_t floorBehindS();
void syncFromPhone(uint32_t phoneEpoch);
}  // namespace clk
