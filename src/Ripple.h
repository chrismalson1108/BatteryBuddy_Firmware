// Ripple - how much the voltage and the current move inside 16 ms, at the full
// conversion rate (0.50.0). docs/DIAGNOSTICS.md.
//
// PURE, NO ARDUINO, gnu++11: test/chargediag_vectors.cpp.
//
// The sampler folds every conversion in; every 64 of them (16.4 ms) close a
// window whose peak-to-peak goes into a small histogram. loopTask takes the
// histogram each pass (Sampler.rippleTake) and ChargeDiag keeps a drive's worth.
//
// ⚠️ JUDGE THE MEDIAN OF MANY WINDOWS, NEVER ONE. On the four real healthy starts
// in test/fixtures the half second of charging after the engine caught has a
// MEDIAN of 84-161 mV, and single windows of up to 239 mV. A 250 mV limit on one
// window would fire on a healthy car.
//
// ⚠️ IT READS LOW AT HIGH ENGINE SPEED. The ADC's own filter (sinc3, 1024x) is
// 3 dB down near 1 kHz and has nulls at 3906 Hz. A healthy alternator's ripple
// is six pulses per electrical turn - about 1 kHz at idle and several kHz when
// revved - so it is attenuated, and folded back by the sampling. A failed diode
// puts ripple at the electrical frequency itself, a sixth of that, which this
// reads well. Reasoned from the datasheet, not measured.

#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace ripple {

constexpr uint16_t kWindow  = 64;       // conversions: 16.4 ms at 256 us
constexpr uint8_t  kBins    = 32;
constexpr float    kVoltBin = 0.020f;   // volts per bin: the last bin is 620 mV and over
constexpr float    kAmpBin  = 2.0f;     // amps per bin: the last bin is 62 A and over

/** Windows closed since the last take. */
struct Stats {
  uint16_t n;
  float    sumV;          // of the windows' mean voltages
  uint8_t  v[kBins];      // peak-to-peak volts, counted per bin; a bin stops at 255
  uint8_t  a[kBins];      // peak-to-peak amps
};
inline Stats none() {
  Stats s;
  memset(&s, 0, sizeof s);
  return s;
}

inline uint8_t binOf(float x, float width) {
  if (!(x > 0.0f)) return 0;
  const float b = x / width;
  return b >= static_cast<float>(kBins - 1) ? static_cast<uint8_t>(kBins - 1) : static_cast<uint8_t>(b);
}
inline void fold(Stats* s, float ppV, float ppA, float meanV) {
  if (!isfinite(ppV) || !isfinite(ppA) || !isfinite(meanV)) return;
  if (s->n < 0xFFFF) ++s->n;
  s->sumV += meanV;
  uint8_t* const v = &s->v[binOf(ppV, kVoltBin)];
  uint8_t* const a = &s->a[binOf(ppA, kAmpBin)];
  if (*v < 255) ++*v;
  if (*a < 255) ++*a;
}

/** The sampler's half: one conversion at a time. */
class Windower {
 public:
  void reset() { n_ = 0; }
  /** Returns true when this conversion closed a window; ppV(), ppA() and meanV() are then its figures. */
  bool add(float v, float a) {
    if (n_ == 0) { vMin_ = vMax_ = v; aMin_ = aMax_ = a; vSum_ = 0.0f; }
    if (v < vMin_) vMin_ = v;
    if (v > vMax_) vMax_ = v;
    if (a < aMin_) aMin_ = a;
    if (a > aMax_) aMax_ = a;
    vSum_ += v;
    if (++n_ < kWindow) return false;
    n_ = 0;
    return true;
  }
  float ppV() const { return vMax_ - vMin_; }
  float ppA() const { return aMax_ - aMin_; }
  float meanV() const { return vSum_ / kWindow; }

 private:
  uint16_t n_ = 0;
  float vMin_ = 0.0f, vMax_ = 0.0f, aMin_ = 0.0f, aMax_ = 0.0f, vSum_ = 0.0f;
};

/** A drive's worth of one histogram. */
struct Hist {
  uint32_t n;
  uint32_t bin[kBins];
};
inline void clear(Hist* h) { memset(h, 0, sizeof *h); }
inline void add(Hist* h, const uint8_t* bins) {
  for (uint8_t j = 0; j < kBins; ++j) { h->bin[j] += bins[j]; h->n += bins[j]; }
}
/**
 * The median, placed inside its bin by the share of the bin below it. NaN with
 * fewer than `minN` windows. A median in the last bin is reported as that bin's
 * lower edge: "this much or more".
 */
inline float median(const Hist& h, float width, uint32_t minN) {
  if (h.n == 0 || h.n < minN) return NAN;
  const float half = 0.5f * static_cast<float>(h.n);
  float below = 0.0f;
  for (uint8_t j = 0; j < kBins; ++j) {
    const float c = static_cast<float>(h.bin[j]);
    if (below + c >= half && c > 0.0f) {
      if (j == kBins - 1) return width * j;
      return width * (j + (half - below) / c);
    }
    below += c;
  }
  return width * (kBins - 1);
}

}  // namespace ripple
