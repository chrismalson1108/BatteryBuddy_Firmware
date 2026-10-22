// Measurements derived from a finished crank's waveform, kept free of Arduino
// so test/crankanalysis_vectors.cpp can check them against waveforms whose
// answer is known:
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/crankanalysis_vectors.cpp -o /tmp/ca && /tmp/ca

#pragma once
#include <stdint.h>
#include <math.h>
#include "CrankRecord.h"

namespace crank {

// The plateau window, from the trigger on the record's own axis. 150 ms is well
// past the inrush (over in ~16 ms) and the ramp onto the plateau. A crank that
// catches inside the window contributes only the points before it did, and a
// window left with too few of them is refused rather than shortened.
constexpr uint32_t kPlateauFromUs   = 150000;
constexpr uint32_t kPlateauToUs     = 400000;
// The same 50 A that says "only a starter draws this" in CrankGate.h.
constexpr int16_t  kPlateauMinDrawDa = -500;   // deci-amps: a draw of more than 50 A
// Fewer points than this is a glimpse of a plateau, not a measurement of one.
constexpr uint16_t kPlateauMinPoints = 50;

/* ---- the pre-trigger scan and its clip test (0.34.0, plan B4.7 SOH-2) ----------------------------------- */

// The ADC's clip, in counts of its signed 24-bit output (moved here from Sampler.cpp so the host can see
// it): a reading at or past +/-8,380,000 of 8,388,608 is pinned at the rail.
constexpr int32_t kAdcClipCounts = 8380000;
constexpr int32_t kAdcFullCounts = 8388608;
/**
 * The pre-trigger clip threshold as a fraction of full scale: 0.98 x the clip. The pre-trigger history is
 * stored as buckets (deci-amps, the current of each bucket's voltage minimum), not raw counts, so the clip
 * has to be judged in amps there. 0.98 covers the offset and the 0.1 A quantisation of the stored points:
 * 1,174.8 A at 100 uOhm. The largest real pre-trigger draw on record is 902.2 A (733a #11), and 0 of the
 * 89 real 733a starts reach the threshold.
 */
constexpr float kPreClipFrac = 0.98f * (float)kAdcClipCounts / (float)kAdcFullCounts;

/**
 * Fold the pre-trigger history (the first `pre` points of `w`, seeded from the pre-ring) into the record's
 * extremes, exactly as the sampler did inline, and flag a clipped current.
 *
 * ⚠️ THE PEAK CURRENT COMES BEFORE THE TRIGGER, SO THE CLIP TEST MUST LOOK THERE TOO. On 91 of the 92 real starts
 * on record (733a 89, 7402 3) t_ipeak_ms is negative - the peak draw is in the pre-trigger history (the
 * detector fires ~80 ms into the fall); the 92nd (733a #16, 0.28/0.29) reads 0, and the sampler's
 * g_clipped_this_crank was reset AT the trigger, after this scan - so a genuinely clipped inrush was never
 * flagged CURRENT_CLIPPED. The caller now clears the flag BEFORE calling this; this only ever sets it.
 *
 * Point k is at (k - pre) x bucketUs microseconds from the trigger; times are multiplied before they are
 * divided (a 256 us bucket in whole milliseconds is 0).
 */
inline void scanPreTrigger(const WaveformPoint *w, uint16_t pre, uint32_t bucketUs, float clipAmps,
                           CrankMeta *m, bool *clipped) {
  for (uint16_t k = 0; k < pre; ++k) {
    const float pv = w[k].v_mv / 1000.0f;
    const float pa = w[k].i_da / 10.0f;
    const int32_t pt = (int32_t)(((int64_t)k - (int64_t)pre) * (int64_t)bucketUs / 1000);
    if (pv < m->v_min) { m->v_min = pv; m->i_at_vmin = pa; m->t_vmin_ms = pt; }
    if (pv > m->v_max)  m->v_max = pv;
    if (pa < m->i_peak) { m->i_peak = pa; m->t_ipeak_ms = pt; }
    if (pa > m->i_max)   m->i_max = pa;
    if (fabsf(pa) >= clipAmps) *clipped = true;
  }
}

/**
 * The battery's resistance from the starter's steady PLATEAU, as a second and
 * separately labelled figure beside r_int's inrush dV/dI.
 *
 * Mean volts and mean amps over the points 150-400 ms after the trigger that
 * are DRAWING more than 50 A, then r = (vRest - meanV) / |meanI|. Integer sums
 * of the stored millivolts and deci-amps, so the mean has no rounding in it.
 *
 * ⚠️ WHY IT EXISTS AND WHY IT IS NOT r_int. r_int is the dip: one conversion,
 * the instant of peak inrush, the figure the app's baseline is built from.
 * The plateau averages hundreds of conversions of a nearly steady load, so it
 * is much less sensitive to a single sample - but it measures a different
 * thing (the starter is turning, the battery is polarising), so it is reported
 * BESIDE r_int for the report and does NOT feed state of health. Moving SOH
 * onto it is a decision for Chris, not a side effect of this function.
 *
 * ⚠️ DRAW ONLY, NOT |I| > 50 A. After the engine catches, the alternator
 * pushes tens of amps INTO the battery with the terminal at 14 V. A magnitude
 * test admits those points and averages the starter's draw with the
 * alternator's charge - a number that is neither, and looks like a perfectly
 * ordinary resistance. Only points whose current is a real discharge belong to
 * the plateau.
 *
 * ⚠️ A BUCKET'S VOLTAGE IS ITS MINIMUM, SO A COMPRESSED RECORD READS SLIGHTLY
 * HIGH. Up to 2.097 s every point in the window is one conversion and the mean
 * is exact. A crank that runs longer compresses the WHOLE record, the window
 * included, so its plateau points become min-of-2 (then min-of-4) buckets: the
 * mean voltage is biased low by the plateau's sample-to-sample noise and
 * r_plateau is biased slightly high. Small against the dip, and this figure
 * does not reach SOH - but it is not exact on a long crank.
 *
 * Refuses - returns false, *rOut = NAN, *nUsed = 0 - rather than publish a
 * number it cannot stand behind: no waveform, no time axis (bucketUs 0, a
 * migrated record), a pre-trigger count past the end, a non-finite rest, fewer
 * than kPlateauMinPoints qualifying points (a crank shorter than 150 ms, or
 * one that caught almost at once), or a plateau voltage at or above rest,
 * which is not a resistance of anything.
 */
/**
 * r_int: the dip's dV/dI, (vRest - vMin) / |iAtVmin - preAmps|, or NAN.
 *
 * ⚠️ dI IS MEASURED FROM THE PRE-CRANK CURRENT, NOT FROM ZERO (audit item 12,
 * 2026-10-09). vRest is the mean terminal voltage over the pre-trigger window
 * while the car was already drawing preAmps (key-on modules, a fuel pump
 * priming - typically -0.5 to -3 A), so it is the voltage AT that current,
 * not an open-circuit voltage. The step the dip measures is therefore from
 * preAmps to iAtVmin; dividing by |iAtVmin| alone credited the battery with
 * the pre-existing draw it had already dropped voltage for, and read r_int
 * about 0.25-1 % LOW. The fix belongs here, in dI - NOT in swapping vRest for
 * a "truer" OCV, which would fold relaxation and surface charge into the
 * resistance.
 *
 * preAmps NaN (no pre-trigger window: the record fell back to the filter's
 * rest) keeps the old zero reference, since there is nothing to subtract.
 * Refuses a step under 1 A or a non-positive dip, as finishCrank always has.
 */
inline float dipResistance(float vRest, float vMin, float iAtVmin, float preAmps) {
  const float dv = vRest - vMin;
  const float di = fabsf(iAtVmin - (isfinite(preAmps) ? preAmps : 0.0f));
  return (di > 1.0f && dv > 0.0f) ? (dv / di) : NAN;
}

inline bool plateauResistance(const WaveformPoint *w, uint16_t n, uint16_t prePoints,
                              uint32_t bucketUs, float vRest,
                              float *rOut, uint16_t *nUsed) {
  if (rOut)  *rOut  = NAN;
  if (nUsed) *nUsed = 0;
  if (!w || bucketUs == 0 || prePoints >= n || !isfinite(vRest)) return false;

  // Point i sits at (i - prePoints) * bucketUs from the trigger, so the window
  // is a contiguous run of indices - no need to visit the other 8000 points.
  const uint32_t kFirst = (kPlateauFromUs + bucketUs - 1) / bucketUs;   // ceil
  const uint32_t kLast  = kPlateauToUs / bucketUs;                      // floor
  const uint32_t first  = (uint32_t)prePoints + kFirst;
  uint32_t last         = (uint32_t)prePoints + kLast;
  if (last >= n) last = (uint32_t)n - 1;
  if (first > last) return false;

  uint32_t sumMv = 0;    // <= 65535 x 8192, fits
  int32_t  sumDa = 0;    // >= -32768 x 8192, fits
  uint16_t used  = 0;
  for (uint32_t i = first; i <= last; ++i) {
    if (w[i].i_da >= kPlateauMinDrawDa) continue;   // not a starter-sized draw
    sumMv += w[i].v_mv;
    sumDa += w[i].i_da;
    ++used;
  }
  if (used < kPlateauMinPoints) return false;

  const float meanV = (float)sumMv / (float)used / 1000.0f;
  const float meanI = (float)sumDa / (float)used / 10.0f;   // negative: a draw
  const float r = (vRest - meanV) / fabsf(meanI);
  if (!isfinite(r) || !(r > 0.0f)) return false;
  if (rOut)  *rOut  = r;
  if (nUsed) *nUsed = used;
  return true;
}

}  // namespace crank
