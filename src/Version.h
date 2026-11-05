// The firmware version, in exactly one place.
//
// ⚠️ IT WAS THREE MAGIC NUMBERS INSIDE packDeviceInfo - `put_u8(b, 2, 0);
// put_u8(b, 3, 3); put_u8(b, 4, 0);` with a trailing comment saying "firmware
// 0.3.0". Nothing referenced them, nothing incremented them, and the app
// faithfully displayed 0.3.0 for every build ever flashed. A version that never
// changes is worse than no version: it actively asserts that two different
// binaries are the same one, which is precisely the question you are asking
// when a board behaves unexpectedly in a car park.
//
// Bump MINOR for a behaviour change the app can observe, PATCH for a fix.
// Bump BLE contract version separately - they are different promises.

#pragma once
#include <stdint.h>

namespace fwver {

constexpr uint8_t kMajor = 0;
constexpr uint8_t kMinor = 44;
constexpr uint8_t kPatch = 2;   // TEST BUILD: 0.44.0 with PR #45 reverted (OSR 1024) and BB_WIFI=0. Not for main: a merge publishes.

/** Compile date, so a flashed board can be told apart from its own source. */
constexpr const char* kBuildDate = __DATE__ " " __TIME__;

inline uint32_t packed() {
  return ((uint32_t)kMajor << 16) | ((uint32_t)kMinor << 8) | kPatch;
}

}  // namespace fwver
