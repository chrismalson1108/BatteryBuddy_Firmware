// How a measurement becomes a LogSample field. Pure, so test/logcodec_vectors.cpp
// pins every edge on the host:
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/logcodec_vectors.cpp -o /tmp/lc && /tmp/lc
//
// Store::poll used to do this inline with a cast, and a cast truncates toward
// zero. See each function for what that cost.

#pragma once
#include <stdint.h>
#include <math.h>
#include "LogSample.h"

namespace logcodec {

/**
 * Centi-degrees C, or kLogTempNone when there is no reading.
 *
 * ⚠️ 0 USED TO MEAN BOTH "0.00 C" AND "NO SENSOR" (cross:X-07, W2-091). A
 * P3T1755 that never answered logged a row that read exactly freezing, and the
 * phone drew it. The sentinel is the one telemetry already uses, so the app
 * decodes it as null in both places. Firmware 0.22-0.27 wrote 0, and those rows
 * cannot be told apart after the fact - the contract says so.
 */
inline int16_t encodeCentiC(float celsius) {
  if (!isfinite(celsius)) return kLogTempNone;
  const float c = celsius * 100.0f;
  if (c <= -32767.0f) return -32767;        // keep the sentinel for "no sensor" only
  if (c >= 32767.0f)  return 32767;
  return (int16_t)lroundf(c);
}

}  // namespace logcodec
