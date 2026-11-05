// The rest-curve dip filter (src/RestDespike.h) and its place in front of the
// OCV windows (src/OcvWindows.h), on synthetic curves with known answers.
//
//   c++ -std=c++17 -O1 -Wall -Wextra -I src -o /tmp/rd test/restdespike_vectors.cpp && /tmp/rd
//
// The real-data side - what it removed from the seven 12-hour rests on Supabase,
// and what that did to the estimates - is docs/OCV_DESPIKE_2026-10-27.md.

#include "../src/OcvWindows.h"
#include <cmath>
#include <cstdio>
#include <vector>

static int fails = 0;
static void ok(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-84s %s\n", what, got ? "ok" : "FAIL");
}
static void near(const char* what, double got, double want, double tol) {
  const bool good = std::isfinite(got) && std::fabs(got - want) <= tol;
  if (!good) fails++;
  std::printf("%-62s got %10.5f want %10.5f  %s\n", what, got, want, good ? "ok" : "FAIL");
}

// A relaxation after a load comes off: rising toward 12.65 V, 60 mV to go at t = 0,
// a 20-minute time constant - steeper than any of 733a's real rests.
static double clean(double minutes) { return 12.65 - 0.060 * std::exp(-minutes / 20.0); }

struct Out { uint32_t tMs; double mean, measured; bool replaced; };

// One bin per 10 s from `fromMin` to `toMin`, `perBin` identical samples each, through
// the filter; `mod` may change a bin's value. Returns what came out, in order.
template <class Mod>
static std::vector<Out> run(despike::Filter& f, double fromMin, double toMin, uint32_t perBin, Mod mod,
                            double (*curve)(double) = clean) {
  std::vector<Out> out;
  for (uint32_t t = (uint32_t)(fromMin * 60000); t < (uint32_t)(toMin * 60000); t += despike::kBinMs) {
    despike::Bin b;
    b.tMs = t;
    b.n = perBin;
    b.sum = mod(t, curve(t / 60000.0)) * perBin;
    f.push(b, [&](const despike::Bin& o, double measured) { out.push_back({o.tMs, o.mean(), measured / o.n, o.sum != measured}); });
  }
  return out;
}
static double ident(uint32_t, double v) { return v; }
static const Out* at(const std::vector<Out>& o, double minutes) {
  for (const Out& x : o) if (x.tMs == (uint32_t)(minutes * 60000)) return &x;
  return nullptr;
}

int main() {
  std::puts("-- a clean curve passes untouched ----------------------------------------------------");
  {
    despike::Filter f;
    const auto o = run(f, 5, 65, 400, ident);
    bool same = true;
    for (const Out& x : o) same = same && !x.replaced;
    ok("5-65 min of a 20-minute relaxation, 10 s bins: nothing replaced", f.removedBins() == 0 && same);
    ok("...every bin but the last few released (the filter holds at most 3)", o.size() >= 360 - 3);
  }
  {
    // The fastest real curve the windows can see: 100 mV to go, tau 5 min, starting at the
    // 5-minute settle - 1.2 mV per 10 s and bending hard. A straight line through the last
    // minute still lands within the threshold.
    despike::Filter f;
    run(f, 5, 65, 400, ident, [](double m) { return 12.65 - 0.100 * std::exp(-m / 5.0); });
    ok("a 5-minute time constant from the settle (1.2 mV per bin, bending): nothing replaced", f.removedBins() == 0);
    despike::Filter g;
    run(g, 5, 65, 400, ident, [](double m) { return 12.70 - 0.0002 * m * 6.0; });
    ok("a 1.2 mV/min linear fall: nothing replaced", g.removedBins() == 0);
  }

  std::puts("\n-- a dip-shaped spike is removed and the curve drawn across it -----------------------");
  {
    // The shape on 733a: one 10 s sample 8 mV low that comes straight back.
    despike::Filter f;
    const auto o = run(f, 5, 65, 400, [](uint32_t t, double v) { return t == 30u * 60000u ? v - 0.008 : v; });
    const Out* d = at(o, 30.0);
    ok("one bin 8 mV low at 30 min: exactly one bin replaced", f.removedBins() == 1 && f.removedSamples() == 400);
    ok("...it is reported with its measured value", d && std::fabs(d->measured - (clean(30.0) - 0.008)) < 1e-6);
    near("...and replaced by the curve's own value (to 0.05 mV)", d ? d->mean : NAN, clean(30.0), 0.00005);
    bool rest = true;
    for (const Out& x : o) if (x.tMs != 30u * 60000u) rest = rest && !x.replaced;
    ok("...every other bin untouched", rest);
  }
  {
    despike::Filter f;
    const auto o = run(f, 5, 65, 400, [](uint32_t t, double v) {
      return (t >= 40u * 60000u && t < 40u * 60000u + 3u * despike::kBinMs) ? v - 0.010 : v; });
    ok("a 10 mV dip lasting 30 s (kMaxRunBins bins): three bins replaced", f.removedBins() == 3);
    near("...the middle one lands on the curve (to 0.05 mV)", at(o, 40.0 + 10.0 / 60.0)->mean, clean(40.0 + 10.0 / 60.0), 0.00005);
  }
  {
    despike::Filter f;
    const auto o = run(f, 5, 65, 400, [](uint32_t t, double v) { return t == 50u * 60000u ? v + 0.008 : v; });
    ok("a spike 8 mV HIGH that returns: replaced too (the test is symmetric)", f.removedBins() == 1);
    near("...onto the curve", at(o, 50.0)->mean, clean(50.0), 0.00005);
  }
  {
    // A dip at 64:50 is still held when the next horizon starts; it resolves one bin later.
    despike::Filter f;
    run(f, 5, 15, 400, [](uint32_t t, double v) { return t == 10u * 60000u ? v - 0.008 : v; });
    ok("a held dip is released once the curve returns (nothing left pending)", f.pending() == 0 && f.removedBins() == 1);
  }

  std::puts("\n-- real features of the same size that are NOT dip-shaped are kept ------------------");
  {
    despike::Filter f;
    const auto o = run(f, 5, 65, 400, [](uint32_t t, double v) { return t >= 30u * 60000u ? v - 0.008 : v; });
    ok("an 8 mV step that stays (a load that stays on, a real change): nothing replaced", f.removedBins() == 0);
    ok("...and the bins after it are the measured ones", std::fabs(at(o, 31.0)->mean - (clean(31.0) - 0.008)) < 1e-6);
  }
  {
    despike::Filter f;
    run(f, 5, 65, 400, [](uint32_t t, double v) {
      return (t >= 40u * 60000u && t < 40u * 60000u + 4u * despike::kBinMs) ? v - 0.010 : v; });
    ok("a 10 mV dip lasting 40 s (one bin past kMaxRunBins): kept as measured", f.removedBins() == 0);
  }
  {
    despike::Filter f;
    run(f, 5, 65, 400, [](uint32_t t, double v) { return t == 30u * 60000u ? v - 0.004 : v; });
    ok("a 4 mV dip (under 0.04 % of 12.6 V = 5.0 mV): kept", f.removedBins() == 0);
  }
  {
    // A knee: the curve flat, then relaxing at 1 mV per bin - 8 mV off the old trend after 80 s,
    // but it never comes back, and the trend follows it bin by bin.
    despike::Filter f;
    run(f, 5, 65, 400, [](uint32_t t, double) {
      const double m = t / 60000.0;
      return m < 30.0 ? 12.60 : 12.60 - 0.001 * (m - 30.0) * 6.0; });
    ok("a knee into a 1 mV-per-bin fall (8 mV off the old trend in 80 s): nothing replaced", f.removedBins() == 0);
  }

  std::puts("\n-- through the windows ----------------------------------------------------------------");
  // The board's stream: 40 samples per 10 s bin, 5-66 min.
  auto feed = [](ocvw::Windows& w, double dipMin, double dipV) {
    for (uint32_t ms = 0; ms <= 66u * 60000u; ms += 250) {
      double v = clean(ms / 60000.0);
      if (dipMin > 0 && ms >= (uint32_t)(dipMin * 60000) && ms < (uint32_t)(dipMin * 60000) + despike::kBinMs) v += dipV;
      w.add(ms, (float)v);
    }
  };
  {
    ocvw::Windows c, d, raw;
    feed(c, 0, 0);
    feed(d, 35.0, -0.020);
    raw.setDespike(false);
    feed(raw, 35.0, -0.020);
    ok("a 20 mV, 10 s dip in window 1: one bin (40 samples) replaced", d.despikedBins() == 1 && d.despikedSamples() == 40);
    near("...window 1 with the filter = the clean curve's (to 0.01 mV)", d.windowMean(0, 1), c.windowMean(0, 1), 0.00001);
    near("...without it, window 1 is 0.17 mV low (20 mV x 40/4800)", raw.windowMean(0, 1), c.windowMean(0, 1) - 0.020 * 40 / 4800, 0.00001);
    ok("...windows 0 and 2 identical either way", d.windowMean(0, 0) == raw.windowMean(0, 0) && d.windowMean(0, 2) == raw.windowMean(0, 2));
    const ocvw::Result rc = c.evaluate(NAN), rd = d.evaluate(NAN);
    ok("...the clean and despiked curves give the same method", rc.method == rd.method && rc.method == ocvw::Method::Extrapolated);
    near("...and the same fit (to 0.01 mV)", rd.volts, rc.volts, 0.00001);
  }
  {
    // 7402's two-level noise (12.136 / 12.163 alternating) - the filter would pick the high
    // level. Past kMaxReplacedPct the windows use what was measured.
    ocvw::Windows w, raw;
    raw.setDespike(false);
    for (uint32_t ms = 0; ms <= 66u * 60000u; ms += 10000) {
      const float v = (ms / 10000u) % 2 ? 12.136f : 12.163f;
      for (int k = 0; k < 10; k++) { w.add(ms + k * 1000u, v); raw.add(ms + k * 1000u, v); }
    }
    ok("two-level noise: the filter replaces bins...", w.despikedBins() > 100);
    ok("...more than kMaxReplacedPct of window 1", w.replaced(0, 1) * 100u > w.samples(0, 1) * despike::kMaxReplacedPct);
    near("...so window 1 is the measured mean, not the high level", w.windowMean(0, 1), raw.windowMean(0, 1), 0.000001);
    near("...(which sits between the two levels)", w.windowMean(0, 1), 12.1495, 0.0005);
  }
  {
    // A dip in the last bin of window 2: the result waits for the curve to come back.
    ocvw::Windows w;
    for (uint32_t ms = 0; ms < 65u * 60000u; ms += 250)
      w.add(ms, (float)(clean(ms / 60000.0) - (ms >= 64u * 60000u + 50000u ? 0.010 : 0.0)));
    w.add(65u * 60000u, (float)clean(65.0));
    ok("dip in 64:50-65:00: at 65:00 the windows are not complete (the bin is held)", !w.windowsComplete());
    w.add(65u * 60000u + despike::kBinMs, (float)clean(65.0));
    ok("...at 65:10 the curve has returned, the bin is replaced, the windows complete", w.windowsComplete() && w.despikedBins() == 1);
  }
  {
    ocvw::Windows w;
    w.add(10u * 60000u, 12.6f);
    w.add(20u * 60000u, 12.6f);
    w.add(15u * 60000u, 12.6f);     // backwards
    w.add(30u * 60000u, 12.6f);
    ok("a clock that goes backwards is survived (no replacement, no crash)", w.despikedBins() == 0);
  }

  std::printf("\n%s  (%d failures)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
