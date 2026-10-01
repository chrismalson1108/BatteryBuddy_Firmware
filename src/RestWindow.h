// The crank baseline, kept free of Arduino so test/restwindow_vectors.cpp can
// exercise it on the host:
//   c++ -std=c++17 -O1 -Wall -o /tmp/rw test/restwindow_vectors.cpp && /tmp/rw
//
// Same reason CrankSlots.h is pure. The numbers this file produces go straight
// into dV/dI and therefore into state of health, so they are asserted against
// real recorded cranks rather than reasoned about.

#pragma once
#include <stdint.h>
#include <math.h>

struct WaveformPoint {
  uint16_t v_mv;    // millivolts at the battery
  int16_t  i_da;    // deci-amps, signed; + = into the battery
};

/**
 * The rest voltage a crank record should be measured against, taken from the
 * pre-trigger history rather than from a filter.
 *
 * WARNING: v_rest USED TO BE g_v_rest, A 3.01 s EMA, AND THE FIELD'S OWN
 * COMMENT CALLED IT "V immediately before the dip". It is not. Luke measured
 * the consequence on 2026-09-29: four cranks, four different baselines spanning
 * 340 mV. Two of them were SIX SECONDS apart - the battery cannot change in six
 * seconds - and the second published 12.534 V where the pre-trigger history
 * says the terminal was actually at 12.425 V, because the EMA was still
 * decaying from the first crank. 109 mV of pure filter lag, straight into
 * dV/dI and therefore into state of health.
 *
 * WARNING: AND IT DELIBERATELY DOES NOT REACH FOR THE WHOLE PRE-WINDOW. The
 * 250 ms before a crank is not rest - the fuel pump primes, the ECU wakes, the
 * dash lights, and the measured voltage drifts about 650 mV across it. Only the
 * EARLIEST quarter is far enough from the event to be quiet. Measured over
 * Luke's four cranks the earliest quarter lands within 17 mV of the EMA on the
 * three clean starts and corrects the re-crank by the full 109 mV.
 *
 * A MEAN, NOT A MEDIAN, on purpose: this runs on the sampler task at trigger
 * time and a median of ~244 points needs a sort. The load gate below is what
 * catches a window a mean would misreport.
 *
 * `outAmps` receives the mean current over the same window, which is the input
 * to that gate - a window carrying real load is not a rest however long the car
 * has been sitting. Returns NAN when there is too little history to judge, and
 * the caller keeps the filter value.
 */
inline float restFromPreWindow(const WaveformPoint *w, uint16_t n, float *outAmps) {
  if (outAmps) *outAmps = NAN;
  if (!w || n < 64) return NAN;          // too little history to be quiet
  const uint16_t take = (uint16_t)(n / 4);
  if (take == 0) return NAN;
  float sv = 0.0f, si = 0.0f;
  for (uint16_t k = 0; k < take; ++k) {
    sv += (float)w[k].v_mv / 1000.0f;
    si += (float)w[k].i_da / 10.0f;
  }
  if (outAmps) *outAmps = si / (float)take;
  return sv / (float)take;
}

/**
 * Above this the pre-trigger window was carrying load, so whatever voltage it
 * held is a loaded terminal voltage and not a rest.
 *
 * Measured on Luke's four cranks: the three clean starts sat at 0.2, 0.2 and
 * 1.5 A over the quiet window; the re-crank six seconds after a failed attempt
 * sat at 12.6 A. 5 A is nowhere near either edge, which is the same way
 * kMinCrankAmps was chosen.
 */
constexpr float kMaxRestAmps = 5.0f;


/**
 * Whether the pre-trigger window was carrying load - finishCrank's second
 * REST_UNCERTAIN test, given the mean current restFromPreWindow reported.
 *
 * Either sign: a charge into the battery is no more a rest than a draw out of
 * it. NAN (too little history) is NOT loaded - there is no evidence either
 * way, and the settle-timer test still covers that crank.
 */
inline bool restWindowLoaded(float meanAmps) {
  return isfinite(meanAmps) && fabsf(meanAmps) > kMaxRestAmps;
}
