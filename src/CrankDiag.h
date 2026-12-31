// CrankDiag - what a start's waveform says about the starter and the engine
// (0.50.0, on Luke's request). docs/DIAGNOSTICS.md.
//
// PURE, NO ARDUINO, gnu++11: test/crankdiag_vectors.cpp runs it on the five real
// stored waveforms in test/fixtures and on faults injected into them.
//
// WHAT IT READS OFF ONE RECORD
//   Starter circuit  how many times it closed. A closure after a pause of more
//                    than kRestrikeGapMs is another turn of the key (an ATTEMPT);
//                    one after a shorter collapse is the circuit opening and
//                    closing by itself (a RESTRIKE): a chattering or arcing
//                    solenoid, or a battery too weak to hold it in.
//   Commutator       sharp notches in the cranking current, each over within
//                    kNotchMaxMs: brushes losing a segment (DROPOUTS).
//   Cranking speed   the time between compression strokes, which show as the
//                    slow rise and fall of the current.
//   Compression      each stroke's swing against the others. One low swing every
//                    N strokes is one weak cylinder of N.
//
// ⚠️ EVERY THRESHOLD HERE WAS SET FROM FOUR HEALTHY STARTS ON TWO CARS AND NO
// FAULTY ONE (733a #1 and #75, 7402 #4 and #9). On those: one closure each; the
// cranking current never under 0.6 of its own level before release; no sample
// under 0.75 of its 20 ms surroundings; 2 to 4 strokes. The fault shapes are from
// the workshop literature (PicoScope's guided tests), not from a board. They are
// PROVISIONAL until a faulty start has been recorded.
//
// ⚠️ A NORMAL START IS TOO SHORT TO JUDGE COMPRESSION. It has 2 to 4 strokes, the
// first one pushed from standstill and the last one helped by cylinders firing.
// Balance is judged only with kMinStrokes or more, the first and last left out.
// That takes a long crank: a hard start, or cranking with the accelerator held
// down (most injected engines cut the fuel then).
//
// ⚠️ DROPOUTS NEED ONE CONVERSION PER POINT. A record over 2.097 s halves its
// resolution, and each wider point keeps the conversion with the LOWEST voltage,
// which is never the one where the current fell away. Then `resolved` is false
// and `dropouts` is 0, meaning "not looked for".

#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "RestWindow.h"   // WaveformPoint

namespace crankdiag {

constexpr uint8_t kRev = 1;   // of what the eight bytes kept in the crank record mean

// ---- levels, as fractions of the start's own cranking level ---------------------------
constexpr int32_t kMinInrushDa   = 1500;    // 150 A: less is not a starter (CrankGate's kMinCrankAmps is 50 A)
constexpr float   kOnFrac        = 0.60f;   // back at this much of the cranking level: the circuit is closed
constexpr float   kOffFrac       = 0.25f;   // under this, for kOffMinMs: it is open
constexpr int32_t kOffFloorDa    = 300;     // ...and never judged open above 30 A: the ignition and pump draw that much
constexpr float   kNotchFrac     = 0.60f;   // a sample under this much of its surroundings starts a notch
constexpr float   kNotchEndFrac  = 0.80f;   // ...and back over this ends it
constexpr float   kStrokeHystFrac = 0.08f;  // a rise or fall counts as a stroke past this much of the level
constexpr int32_t kStrokeHystFloorDa = 100; // ...and never under 10 A

// ---- times ---------------------------------------------------------------------------
constexpr uint32_t kRefFromMs     = 100;    // the cranking level: the mean from here...
constexpr uint32_t kRefToMs       = 400;    // ...to here after the biggest inrush
constexpr float    kRefFallback   = 0.30f;  // of the inrush, when the crank is too short for that
constexpr uint32_t kOffMinMs      = 2;
constexpr uint32_t kRestrikeGapMs = 300;    // a longer pause than this is another turn of the key
constexpr uint32_t kNotchAroundMs = 10;     // "surroundings": this much each side
constexpr uint32_t kNotchMaxMs    = 5;      // a notch longer than this is not a dropout
constexpr uint32_t kNotchSkipMs   = 20;     // the rise of an inrush is not a notch
constexpr uint32_t kSmoothMs      = 5;      // strokes are found on a 5 ms moving average

// ---- verdicts ------------------------------------------------------------------------
constexpr uint8_t kMinDropouts  = 3;        // fewer are not called a fault
constexpr uint8_t kMinStrokes   = 8;        // to judge balance: six strokes once the first and last are left out
constexpr uint8_t kUnevenPct    = 75;       // the weakest stroke at or under this much of the median
constexpr uint8_t kWeakPct      = 80;       // a stroke under this is "weak" when looking for a repeat
constexpr uint8_t kMaxStrokes   = 32;       // kept for the arithmetic; more are counted, not kept
constexpr uint8_t kBars         = 12;       // strokes whose swing goes on the wire

constexpr uint8_t kFlagRestrike    = 1 << 0;   // the starter circuit opened and closed again
constexpr uint8_t kFlagDropouts    = 1 << 1;   // kMinDropouts or more notches
constexpr uint8_t kFlagUneven      = 1 << 2;   // compression: one or more strokes weak
constexpr uint8_t kFlagFewStrokes  = 1 << 3;   // too few strokes: balance NOT judged
constexpr uint8_t kFlagNotResolved = 1 << 4;   // the record is too coarse: dropouts NOT looked for

struct Result {
  bool     valid;          // a starter's inrush was found
  uint8_t  flags;
  uint8_t  attempts;       // turns of the key in the record
  uint8_t  restrikes;
  uint8_t  dropouts;
  bool     resolved;       // dropouts were looked for
  float    inrushA;        // the biggest inrush, amps drawn
  float    levelA;         // the cranking level the fractions above are of
  int32_t  inrushMs;       // from the trigger
  int32_t  releaseMs;      // the starter let go; INT32_MIN: not within the record
  uint8_t  strokes;
  float    strokeMs;       // median time between strokes; 0: fewer than two
  uint8_t  judged;         // strokes compared for balance
  uint8_t  weakestPct;     // 0: not judged
  uint8_t  weakStride;     // strokes from one weak one to the next; 0: no repeat
  uint8_t  barCount;
  uint8_t  bars[kBars];    // each stroke's swing, % of the median, 255 = that or more
  int32_t  barMs[kBars];   // where each stroke peaks, ms from the trigger (for a plot)
};

inline Result none() {
  Result r;
  memset(&r, 0, sizeof r);
  r.releaseMs = INT32_MIN;
  return r;
}

namespace detail {
inline int32_t mag(const WaveformPoint& p) { return p.i_da < 0 ? -static_cast<int32_t>(p.i_da) : 0; }   // deci-amps drawn
inline uint16_t samplesIn(uint32_t ms, uint32_t bucketUs) {
  const uint32_t n = (ms * 1000u + bucketUs / 2u) / bucketUs;
  return static_cast<uint16_t>(n < 1u ? 1u : (n > 60000u ? 60000u : n));
}
inline int32_t msOf(int32_t k, uint16_t pre, uint32_t bucketUs) {
  return static_cast<int32_t>((static_cast<int64_t>(k) - pre) * static_cast<int64_t>(bucketUs) / 1000);
}
inline uint8_t pct(float ratio) {
  const float p = ratio * 100.0f + 0.5f;
  return static_cast<uint8_t>(p < 0.0f ? 0.0f : (p > 255.0f ? 255.0f : p));
}
/** Median of up to kMaxStrokes floats; `v` is sorted in place. */
inline float median(float* v, uint8_t n) {
  for (uint8_t i = 1; i < n; ++i) {
    const float x = v[i];
    int8_t j = static_cast<int8_t>(i) - 1;
    while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; --j; }
    v[j + 1] = x;
  }
  return n == 0 ? 0.0f : ((n & 1) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]));
}
}  // namespace detail

/**
 * The arithmetic's scratch space, 896 bytes. The sampler task finishes a crank on
 * a 4 KB stack, so the board hands in a static one; a host can use the overload
 * below, which keeps it on its own stack.
 */
struct Work {
  uint16_t peakK[kMaxStrokes];
  float    peakV[kMaxStrokes], valleyBefore[kMaxStrokes], valleyAfter[kMaxStrokes];
  float    a[kMaxStrokes], b[kMaxStrokes];
};

/**
 * Analyse one record into `*out`. `w` is the stored waveform, `pre` the points
 * before the trigger, `bucketUs` the width of a point.
 *
 * ⚠️ INTO THE CALLER'S Result, NOT RETURNED BY VALUE, FOR THE BOARD. finishCrank()
 * calls this and then Store.saveCrank(), the deepest point of the sampler task's
 * 4 KB stack. A Result returned by value lives in finishCrank's frame for the whole
 * of that save: about a hundred bytes less headroom on a path that 0.30.2 already
 * had to take a buffer off. The sampler hands in a static one.
 */
inline void analyseInto(const WaveformPoint* w, uint16_t n, uint16_t pre, uint32_t bucketUs, Work* work, Result* out);

/** The same, returned by value: for a host, and anywhere the stack is not short. */
inline Result analyse(const WaveformPoint* w, uint16_t n, uint16_t pre, uint32_t bucketUs, Work* work) {
  Result r;
  analyseInto(w, n, pre, bucketUs, work, &r);
  return r;
}

inline void analyseInto(const WaveformPoint* w, uint16_t n, uint16_t pre, uint32_t bucketUs, Work* work, Result* out) {
  using namespace detail;
  Result& r = *out;
  r = none();
  if (w == nullptr || work == nullptr || n < 16 || bucketUs == 0) return;
  uint16_t* const peakK = work->peakK;
  float* const peakV = work->peakV;
  float* const valleyBefore = work->valleyBefore;
  float* const valleyAfter = work->valleyAfter;

  // ---- the biggest inrush, and the cranking level after it ---------------------------
  int32_t peak = 0;
  uint16_t kPeak = 0;
  for (uint16_t k = 0; k < n; ++k) {
    const int32_t m = mag(w[k]);
    if (m > peak) { peak = m; kPeak = k; }
  }
  if (peak < kMinInrushDa) return;
  {
    const uint32_t a = kPeak + samplesIn(kRefFromMs, bucketUs), b = kPeak + samplesIn(kRefToMs, bucketUs);
    int64_t sum = 0;
    uint32_t cnt = 0;
    for (uint32_t k = a; k < b && k < n; ++k) {
      const int32_t m = mag(w[k]);
      if (m * 10 > peak) { sum += m; ++cnt; }        // points where it was cranking at all
    }
    r.levelA = cnt >= 50u ? static_cast<float>(sum) / cnt / 10.0f : kRefFallback * peak / 10.0f;
  }
  const float level = r.levelA * 10.0f;               // deci-amps
  if (!(level > 300.0f)) return;
  r.valid = true;
  r.inrushA = peak / 10.0f;
  r.inrushMs = msOf(kPeak, pre, bucketUs);
  r.resolved = bucketUs <= 256u;

  const float onDa = kOnFrac * level;
  float offDa = kOffFrac * level;
  if (offDa < static_cast<float>(kOffFloorDa)) offDa = static_cast<float>(kOffFloorDa);
  const uint16_t offMin = samplesIn(kOffMinMs, bucketUs);

  // ---- the times the circuit was closed ------------------------------------------------
  // The longest of them is where the strokes are looked for.
  uint16_t bestA = 0, bestB = 0;
  {
    bool on = false;
    uint16_t segA = 0, lowRun = 0, lastOff = 0;
    bool anyOff = false;
    for (uint16_t k = 0; k < n; ++k) {
      const float m = static_cast<float>(mag(w[k]));
      if (!on) {
        if (m >= onDa) {
          on = true;
          segA = k;
          lowRun = 0;
          if (!anyOff) {
            r.attempts = 1;
          } else if (static_cast<uint32_t>(k - lastOff) * bucketUs <= kRestrikeGapMs * 1000u) {
            if (r.restrikes < 255) ++r.restrikes;
          } else if (r.attempts < 255) {
            ++r.attempts;
          }
        }
      } else if (m < offDa) {
        if (++lowRun >= offMin) {
          const uint16_t end = static_cast<uint16_t>(k + 1 - lowRun);
          on = false;
          anyOff = true;
          lastOff = end;
          if (end - segA > bestB - bestA) { bestA = segA; bestB = end; }
          r.releaseMs = msOf(end, pre, bucketUs);
        }
      } else {
        lowRun = 0;
      }
    }
    if (on) {                                          // still cranking when the record ended
      if (n - segA > bestB - bestA) { bestA = segA; bestB = n; }
      r.releaseMs = INT32_MIN;
    }
  }
  if (r.restrikes) r.flags |= kFlagRestrike;

  // ---- notches: a sample well under its own surroundings, and back within kNotchMaxMs ----
  if (r.resolved && bestB > bestA) {
    const uint16_t h = samplesIn(kNotchAroundMs, bucketUs), skip = samplesIn(kNotchSkipMs, bucketUs);
    const uint16_t maxLen = samplesIn(kNotchMaxMs, bucketUs);
    const int32_t a = bestA, b = bestB;
    int64_t sum = 0;
    int32_t lo = a, hi = a;                           // the window is [lo, hi)
    bool in = false;
    uint16_t len = 0;
    for (int32_t k = a + skip; k < b; ++k) {
      const int32_t wantLo = k - h < a ? a : k - h, wantHi = k + h + 1 > b ? b : k + h + 1;
      while (hi < wantHi) sum += mag(w[hi++]);
      while (lo < wantLo) sum -= mag(w[lo++]);
      const float around = static_cast<float>(sum) / (hi - lo);
      const float m = static_cast<float>(mag(w[k]));
      if (!in) {
        if (m < kNotchFrac * around && around >= onDa * 0.5f) { in = true; len = 1; }
      } else if (m >= kNotchEndFrac * around) {
        if (len <= maxLen && r.dropouts < 255) ++r.dropouts;
        in = false;
      } else if (len < 0xFFFF) {
        ++len;
      }
    }
  }
  if (!r.resolved) r.flags |= kFlagNotResolved;
  if (r.dropouts >= kMinDropouts) r.flags |= kFlagDropouts;

  // ---- strokes: the peaks and valleys of a 5 ms average, past a hysteresis ---------------
  uint8_t  np = 0;
  uint16_t total = 0;
  if (bestB > bestA) {
    const uint16_t sw = samplesIn(kSmoothMs, bucketUs);
    float hyst = kStrokeHystFrac * level;
    if (hyst < static_cast<float>(kStrokeHystFloorDa)) hyst = static_cast<float>(kStrokeHystFloorDa);
    int64_t sum = 0;
    bool up = true, first = true;                     // the first peak is the inrush itself
    float best = -1.0f, lastValley = 0.0f;
    uint16_t bestK = bestA;
    for (uint16_t k = bestA; k < bestB; ++k) {
      sum += mag(w[k]);
      if (k >= bestA + sw) sum -= mag(w[k - sw]);
      const uint16_t have = static_cast<uint16_t>(k - bestA + 1 < sw ? k - bestA + 1 : sw);
      const float s = static_cast<float>(sum) / have;
      // The average lags by half its width: a peak found at k happened sw / 2 earlier.
      const uint16_t at = static_cast<uint16_t>(k >= bestA + sw / 2 ? k - sw / 2 : bestA);
      if (up) {
        if (s > best) { best = s; bestK = at; }
        else if (s < best - hyst) {
          if (first) {
            first = false;
          } else {
            if (np < kMaxStrokes) { peakK[np] = bestK; peakV[np] = best; valleyBefore[np] = lastValley; valleyAfter[np] = -1.0f; ++np; }
            ++total;
          }
          up = false;
          best = s;
          bestK = at;
        }
      } else {
        if (s < best) { best = s; bestK = at; }
        else if (s > best + hyst) {
          lastValley = best;
          if (np > 0 && valleyAfter[np - 1] < 0.0f && total == np) valleyAfter[np - 1] = best;
          up = true;
          best = s;
          bestK = at;
        }
      }
    }
  }
  r.strokes = static_cast<uint8_t>(total > 255 ? 255 : total);
  if (np >= 2) {
    float* const per = work->a;
    for (uint8_t j = 0; j + 1 < np; ++j) per[j] = static_cast<float>(peakK[j + 1] - peakK[j]) * bucketUs / 1000.0f;
    r.strokeMs = median(per, static_cast<uint8_t>(np - 1));
  }

  // ---- balance: each stroke's swing against the median --------------------------------
  if (np > 0) {
    float* const swing = work->a;
    float* const sorted = work->b;
    for (uint8_t j = 0; j < np; ++j) {
      const float base = valleyAfter[j] >= 0.0f ? 0.5f * (valleyBefore[j] + valleyAfter[j]) : valleyBefore[j];
      swing[j] = peakV[j] - base;
      if (swing[j] < 0.0f) swing[j] = 0.0f;
    }
    const bool judge = np >= kMinStrokes;
    const uint8_t j0 = judge ? 1 : 0, j1 = judge ? static_cast<uint8_t>(np - 1) : np;   // [j0, j1)
    uint8_t ns = 0;
    for (uint8_t j = j0; j < j1; ++j) sorted[ns++] = swing[j];
    const float med = median(sorted, ns);
    if (med > 0.0f) {
      r.barCount = np < kBars ? np : kBars;
      for (uint8_t j = 0; j < r.barCount; ++j) {
        r.bars[j] = pct(swing[j] / med);
        r.barMs[j] = msOf(peakK[j], pre, bucketUs);
      }
      if (judge) {
        r.judged = static_cast<uint8_t>(j1 - j0);
        float weakest = 1e9f;
        for (uint8_t j = j0; j < j1; ++j) if (swing[j] / med < weakest) weakest = swing[j] / med;
        r.weakestPct = pct(weakest);
        if (r.weakestPct == 0) r.weakestPct = 1;      // 0 is "not judged"
        if (r.weakestPct <= kUnevenPct) r.flags |= kFlagUneven;
        // One weak cylinder of N shows as every Nth stroke weak, and no other.
        for (uint8_t stride = 2; stride <= 12 && r.weakStride == 0; ++stride) {
          for (uint8_t phase = 0; phase < stride && r.weakStride == 0; ++phase) {
            uint8_t weakAt = 0, strongAt = 0, weakOff = 0;
            for (uint8_t j = j0; j < j1; ++j) {
              const bool weak = swing[j] / med * 100.0f < static_cast<float>(kWeakPct);
              if (j % stride == phase) { if (weak) ++weakAt; else ++strongAt; }
              else if (weak) ++weakOff;
            }
            if (weakAt >= 2 && strongAt == 0 && weakOff == 0) r.weakStride = stride;
          }
        }
      }
    }
  }
  if (r.judged == 0) r.flags |= kFlagFewStrokes;
}

inline Result analyse(const WaveformPoint* w, uint16_t n, uint16_t pre, uint32_t bucketUs) {
  Work work;
  return analyse(w, n, pre, bucketUs, &work);
}

/** Strokes a minute. Engine speed is this x 2 / cylinders: the board does not know the cylinders. */
inline float strokesPerMinute(const Result& r) { return r.strokeMs > 0.0f ? 60000.0f / r.strokeMs : 0.0f; }

// ---- the eight spare bytes of the crank record (CrankMeta::reserved) ---------------------
//   0     bits 0-3 kRev (0: nothing recorded), bits 4-7 the flags' low four
//   1     attempts (high nibble), restrikes (low nibble), each capped at 15
//   2     dropouts, capped at 255
//   3     strokes
//   4-5   time between strokes, 0.1 ms, little-endian; 0: fewer than two
//   6     the weakest stroke, % of the median; 0: not judged
//   7     weak stride (low nibble), bit 4 dropouts NOT looked for
constexpr size_t kStoredBytes = 8;
inline void store(const Result& r, uint8_t* b) {
  memset(b, 0, kStoredBytes);
  if (!r.valid) return;
  b[0] = static_cast<uint8_t>(kRev | ((r.flags & 0x0F) << 4));
  b[1] = static_cast<uint8_t>(((r.attempts > 15 ? 15 : r.attempts) << 4) | (r.restrikes > 15 ? 15 : r.restrikes));
  b[2] = r.dropouts;
  b[3] = r.strokes;
  const float t = r.strokeMs * 10.0f + 0.5f;
  const uint16_t t16 = static_cast<uint16_t>(t < 0.0f ? 0.0f : (t > 65535.0f ? 65535.0f : t));
  b[4] = static_cast<uint8_t>(t16 & 0xFF);
  b[5] = static_cast<uint8_t>(t16 >> 8);
  b[6] = r.weakestPct;
  b[7] = static_cast<uint8_t>((r.weakStride > 15 ? 15 : r.weakStride) | (r.resolved ? 0 : 0x10));
}
/** What a stored record says. Bars and places are not kept: barCount is 0. */
inline Result load(const uint8_t* b) {
  Result r = none();
  if ((b[0] & 0x0F) != kRev) return r;
  r.valid = true;
  r.flags = static_cast<uint8_t>(b[0] >> 4);
  r.attempts = static_cast<uint8_t>(b[1] >> 4);
  r.restrikes = static_cast<uint8_t>(b[1] & 0x0F);
  r.dropouts = b[2];
  r.strokes = b[3];
  r.strokeMs = static_cast<float>(b[4] | (b[5] << 8)) / 10.0f;
  r.weakestPct = b[6];
  r.weakStride = static_cast<uint8_t>(b[7] & 0x0F);
  r.resolved = (b[7] & 0x10) == 0;
  if (!r.resolved) r.flags |= kFlagNotResolved;
  if (r.weakestPct == 0) r.flags |= kFlagFewStrokes;
  return r;
}

}  // namespace crankdiag
