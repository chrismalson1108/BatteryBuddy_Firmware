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
 * Deci-amps (100 mA per LSB), rounded to NEAREST; 0 for a non-finite input.
 *
 * ⚠️ IT WAS A CAST, AND A CAST TRUNCATES TOWARD ZERO (W1-111, D7). Every sample
 * in -0.099..+0.099 A became 0, and the forensics measured the toward-zero bias
 * across six thousand parked rows. Rounding narrows the dead band to +/-0.05 A
 * and removes the bias; the field stays deci-amps because moving to centi-amps
 * is a contract change plus an on-flash ring migration on the path D4 already
 * calls fragile, and it buys the parked-draw feature nothing: parasitic.ts
 * refuses samples.amps and uses the board's signed accumulators, and telemetry,
 * the coulomb counter and `zero` run at full resolution. Still a chart sample,
 * never an offset source.
 */
inline int16_t encodeDeciAmps(float amps) {
  if (!isfinite(amps)) return 0;
  const float da = amps * 10.0f;
  if (da <= -32768.0f) return -32768;
  if (da >=  32767.0f) return  32767;
  return (int16_t)lroundf(da);
}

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

/**
 * State of charge in tenths of a percent, or 0xFFFF ("not computed") unless
 * the estimator is anchored to a real rest and the number is finite.
 *
 * Clamped to 0..1000, rounded to nearest, so no finite input reaches the
 * sentinel. The app decodes soc / 1000 as a fraction (contract.ts LOG_SAMPLE).
 * ⚠️ IT WAS INLINE IN Store::buildRow AND RAN IN NO TEST: the golden
 * logSamplesSoc rows in test/wire_vectors.cpp are now built through here.
 */
inline uint16_t encodeSocPermille(bool anchored, float pct) {
  if (!anchored || !isfinite(pct)) return 0xFFFF;
  return (uint16_t)lroundf(fmaxf(0.0f, fminf(100.0f, pct)) * 10.0f);
}

}  // namespace logcodec
