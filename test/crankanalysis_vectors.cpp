// The plateau resistance finishCrank stores in CrankMeta.r_plateau, on
// synthetic waveforms whose answer is known by construction.
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/crankanalysis_vectors.cpp -o /tmp/ca && /tmp/ca
//
// Shape of every waveform here, on the record's own axis (point i is at
// (i - pre) x bucket from the trigger): rest 12.69 V / -0.2 A before the
// trigger, an inrush to 8.25 V / -887 A around 4 ms, a ramp, then the starter's
// plateau at 11.15 V / -191 A. So the answer is (12.69 - 11.15) / 191 =
// 8.0628 mOhm whenever the analysis reads the plateau and nothing else.
#include "../src/CrankAnalysis.h"
#include <cstdio>
#include <cmath>
#include <vector>

static int fails = 0;
static void near(const char* what, double got, double want, double tol) {
  const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%-62s got %9.4f want %9.4f %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static void yes(const char* what, bool got, bool want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-62s got %-9s want %-9s %s\n", what, got ? "true" : "false",
              want ? "true" : "false", ok ? "ok" : "FAIL");
}

static WaveformPoint pt(double v, double a) {
  WaveformPoint p;
  p.v_mv = (uint16_t)std::lround(v * 1000.0);
  p.i_da = (int16_t)std::lround(a * 10.0);
  return p;
}

// A crank recorded at `bucketUs` per point with `pre` points of history,
// `lenMs` long after the trigger. If catchMs > 0 the engine catches then:
// from that moment the alternator charges at +80 A and the terminal sits at
// 14.0 V, which is what a real record looks like after t_catch.
static std::vector<WaveformPoint> synth(uint32_t bucketUs, uint16_t pre,
                                        double lenMs, double catchMs = 0.0,
                                        double plateauV = 11.15) {
  std::vector<WaveformPoint> w;
  const long n = pre + (long)(lenMs * 1000.0 / bucketUs);
  for (long i = 0; i < n && i < kWaveformPoints; ++i) {
    const double t = (double)(i - pre) * bucketUs / 1000.0;   // ms from trigger
    if (t < 0.0)                         w.push_back(pt(12.69, -0.2));
    else if (catchMs > 0.0 && t >= catchMs) w.push_back(pt(14.0, 80.0));
    else if (t < 4.0)                    w.push_back(pt(12.69 - (12.69 - 8.25) * t / 4.0, -887.0 * t / 4.0));
    else if (t < 100.0) {                // inrush decaying onto the plateau
      const double f = (t - 4.0) / 96.0;
      w.push_back(pt(8.25 + (plateauV - 8.25) * f, -887.0 + (887.0 - 191.0) * f));
    } else                               w.push_back(pt(plateauV, -191.0));
  }
  return w;
}

int main() {
  float r = NAN;
  uint16_t used = 0;

  std::printf("--- a full-rate record: 8192 points at 256 us, 977 before the trigger ---\n");
  {
    const auto w = synth(256, 977, 1848.0, 0.0);
    yes("8192 points", w.size() == 8192, true);
    yes("computable", crank::plateauResistance(w.data(), (uint16_t)w.size(), 977, 256,
                                               12.69f, &r, &used), true);
    near("r_plateau, mOhm = (12.69 - 11.15) / 191", r * 1000.0, 8.0628, 0.05);
    // 150 ms .. 400 ms on a 256 us axis: k = 586 .. 1562 after the trigger.
    near("points used: every one in [150, 400] ms", used, 977, 0.0);
  }

  std::printf("\n--- the same crank after one compression: 512 us, 488 before ---\n");
  {
    const auto w = synth(512, 488, 1800.0, 0.0);
    yes("computable", crank::plateauResistance(w.data(), (uint16_t)w.size(), 488, 512,
                                               12.69f, &r, &used), true);
    near("r_plateau, mOhm - the axis is the record's own", r * 1000.0, 8.0628, 0.05);
    near("points used: 293 .. 781 after the trigger", used, 489, 0.0);
  }

  std::printf("\n--- the engine catches inside the window ---\n");
  {
    // ⚠️ THE CASE THE |I| > 50 A RULE GOT WRONG. Once the engine is running the
    // alternator pushes 80 A INTO the battery, which also passes |I| > 50 - so a
    // magnitude test averaged the starter's draw with the alternator's charge
    // and the terminal at 14.0 V with the terminal at 11.15 V. Only the DRAW is
    // the plateau. Mutation: change the draw test to fabs() and this fails.
    const auto w = synth(256, 977, 1848.0, 300.0);
    yes("computable from the 150-300 ms that WAS a draw",
        crank::plateauResistance(w.data(), (uint16_t)w.size(), 977, 256, 12.69f, &r, &used), true);
    near("r_plateau, mOhm - unchanged by the charge that followed", r * 1000.0, 8.0628, 0.05);
    near("points used: only those before the catch", used, 586, 0.0);
  }

  std::printf("\n--- it refuses rather than guessing ---\n");
  {
    const auto w = synth(256, 977, 120.0, 0.0);
    r = 1.0f; used = 7;
    yes("a 120 ms crank never reaches 150 ms -> not computable",
        crank::plateauResistance(w.data(), (uint16_t)w.size(), 977, 256, 12.69f, &r, &used), false);
    yes("  and it says NAN, not the last value", std::isnan(r), true);
    near("  and it used no points", used, 0, 0.0);
  }
  {
    // Catches at 160 ms: 150-160 ms is 39 points of draw, under the 50 needed.
    const auto w = synth(256, 977, 1848.0, 160.0);
    yes("39 points of plateau -> not computable",
        crank::plateauResistance(w.data(), (uint16_t)w.size(), 977, 256, 12.69f, &r, &used), false);
  }
  {
    const auto w = synth(256, 977, 1848.0, 0.0, 12.80);
    yes("a plateau ABOVE rest is not a resistance -> refused",
        crank::plateauResistance(w.data(), (uint16_t)w.size(), 977, 256, 12.69f, &r, &used), false);
  }
  {
    const auto w = synth(256, 977, 1848.0, 0.0);
    yes("rest NaN -> refused",
        crank::plateauResistance(w.data(), (uint16_t)w.size(), 977, 256, NAN, &r, &used), false);
    yes("bucket 0 (a migrated record with no axis) -> refused",
        crank::plateauResistance(w.data(), (uint16_t)w.size(), 977, 0, 12.69f, &r, &used), false);
    yes("pre_points past the end -> refused",
        crank::plateauResistance(w.data(), 900, 977, 256, 12.69f, &r, &used), false);
    yes("no waveform -> refused",
        crank::plateauResistance(nullptr, 8192, 977, 256, 12.69f, &r, &used), false);
    yes("null outputs are allowed",
        crank::plateauResistance(w.data(), (uint16_t)w.size(), 977, 256, 12.69f, nullptr, nullptr), true);
  }

  std::printf("\n-- dipResistance: dI from the pre-crank current (audit item 12) --\n");
  {
    // 12.69 V at -2 A before the trigger, 8.25 V at -887 A at the trough:
    // the step is 885 A, so 4.44 / 885 = 5.0169 mOhm, not 4.44 / 887.
    near("r_int subtracts the pre-crank draw (mOhm)",
         crank::dipResistance(12.69f, 8.25f, -887.0f, -2.0f) * 1000.0, 4.44 / 885.0 * 1000.0, 1e-4);
    near("no pre-window (NaN) keeps the zero reference (mOhm)",
         crank::dipResistance(12.69f, 8.25f, -887.0f, NAN) * 1000.0, 4.44 / 887.0 * 1000.0, 1e-4);
    near("a pre-crank CHARGE (maintainer) widens the step (mOhm)",
         crank::dipResistance(12.69f, 8.25f, -887.0f, 1.5f) * 1000.0, 4.44 / 888.5 * 1000.0, 1e-4);
    yes("a step under 1 A is refused",
        std::isnan(crank::dipResistance(12.69f, 12.0f, -2.5f, -2.0f)), true);
    yes("a dip at or above rest is refused",
        std::isnan(crank::dipResistance(12.0f, 12.0f, -300.0f, -1.0f)), true);
  }

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
