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
#include "shared_vectors.h"
#include "shared_util.h"
#include <cstdio>
#include <cmath>
#include <string>
#include <vector>

// The app repo's crankRVectors.json (plan B2.4), checked by hash before use; scripts/check_shared_vectors.py
// --app <app checkout> compares this hash with the app file.
static const char* kSharedSha = "b4c44614fae9c2499b1263d002f7e8159564dc726970572205f939eb222fa9da";  // shared: crankRVectors.json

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


  std::printf("\n-- SHARED VECTORS: real 733a crank records (app crankRVectors.json) --\n");
  // IN-SAMPLE REGRESSION PINS on one car, not accuracy evidence: that the board's arithmetic here and the app's
  // sohEstimation.internalResistance (dV/|I| from zero; app __tests__/sharedVectors.test.ts) agree on real
  // records, and that the stored r_int is exactly what these functions give.
  {
    yes("crankRVectors: the canonical text hashes to kSharedSha",
        sharedv::sha256Hex(shared::kCanon_crankRVectors) == kSharedSha, true);
    int nDip = 0, nPre = 0, badDip = 0, badStored = 0, badPre = 0;
    double worstRel = 0.0, worstStoredUohm = 0.0, worstPreUohm = 0.0, worstTerm = 0.0;
    struct P { long long seq, vr, vm, ima, rint, pre, take, sv, si; };
    std::vector<P> pres;
    std::vector<WaveformPoint> post;
    long long postSeq = -1, single = -1, pairA = -1, pairB = -1;
    for (const std::string& ln : sharedv::lines(shared::kCanon_crankRVectors)) {
      const auto f = sharedv::split(ln, ',');
      if (f[0] == "C") {
        // #1-60: before 0.31 the board divided by |iAtVmin| from zero, as the app does.
        ++nDip;
        const double vr = sharedv::num(f[2]) / 1e6, vm = sharedv::num(f[3]) / 1e6, ia = sharedv::num(f[4]) / 1000.0;
        const double app = (vr - vm) / -ia;                               // internalResistance
        const float fw = crank::dipResistance((float)vr, (float)vm, (float)ia, NAN);
        const double rel = std::fabs(fw / app - 1.0);
        if (rel > worstRel) worstRel = rel;
        if (!(rel <= 1e-4)) { ++badDip; std::printf("   #%s: firmware %.9f app %.9f\n", f[1].c_str(), fw, app); }
        bool has = false;
        const long long rint = sharedv::num(f[5], &has);
        if (has) {
          const double d = std::fabs(rint - fw * 1e6);
          if (d > worstStoredUohm) worstStoredUohm = d;
          if (!(d <= 1.0)) { ++badStored; std::printf("   #%s: stored %lld uOhm, dipResistance %.3f\n", f[1].c_str(), rint, fw * 1e6); }
        }
      } else if (f[0] == "P") {
        pres.push_back({sharedv::num(f[1]), sharedv::num(f[2]), sharedv::num(f[3]), sharedv::num(f[4]), sharedv::num(f[5]),
                        sharedv::num(f[6]), sharedv::num(f[7]), sharedv::num(f[8]), sharedv::num(f[9])});
      } else if (f[0] == "W") {
        postSeq = sharedv::num(f[1]);
        const auto vs = sharedv::split(f[3], ';'), is = sharedv::split(f[4], ';');
        for (size_t k = 0; k < vs.size(); ++k) {
          WaveformPoint p;
          p.v_mv = (uint16_t)sharedv::num(vs[k]);
          p.i_da = (int16_t)sharedv::num(is[k]);
          post.push_back(p);
        }
      } else if (f[0] == "N") {
        single = sharedv::num(f[1]); pairA = sharedv::num(f[2]); pairB = sharedv::num(f[3]);
      }
    }
    for (const P& p : pres) {
      // 0.31.x: dI from the pre-crank current = the mean of the earliest quarter of the pre-trigger window.
      ++nPre;
      const double vr = p.vr / 1e6, vm = p.vm / 1e6, ia = p.ima / 1000.0;
      const float preA = (float)((double)p.si / (double)p.take / 10.0);
      const float fw = crank::dipResistance((float)vr, (float)vm, (float)ia, preA);
      const double d = std::fabs(p.rint - fw * 1e6);
      if (d > worstPreUohm) worstPreUohm = d;
      if (!(d <= 1.0)) { ++badPre; std::printf("   #%lld: stored %lld uOhm, dipResistance(pre %.3f A) %.3f\n", p.seq, p.rint, preA, fw * 1e6); }
      // The app's R (from zero) differs from the board's by exactly the pre-current term.
      const double app = (vr - vm) / -ia;
      const double term = std::fabs(ia) / std::fabs(ia - preA) - 1.0;
      const double stored = p.rint / 1e6 / app - 1.0;
      if (std::fabs(stored - term) > worstTerm) worstTerm = std::fabs(stored - term);
    }
    near("#1-60 rows", nDip, 60, 0.0);
    near("#1-60: dipResistance vs the app's dV/|I|, worst relative difference (limit 1e-4)", worstRel, 0.0, 1e-4);
    near("#1-60: rows over 0.01 %", badDip, 0, 0.0);
    near("#1-60: stored r_int vs dipResistance, worst |uOhm| (limit one wire quantum)", worstStoredUohm, 0.5, 0.5);
    near("#1-60: rows over 1 uOhm", badStored, 0, 0.0);
    near("0.31.x rows (capture revision 3, measured r_int)", nPre, 29, 0.0);
    near("0.31.x: stored r_int vs dipResistance(pre-crank current), worst |uOhm|", worstPreUohm, 0.5, 0.5);
    near("0.31.x: rows over 1 uOhm", badPre, 0, 0.0);
    near("0.31.x: (stored / app - 1) minus the pre-current term, worst (limit 0.05 %)", worstTerm, 0.0, 5e-4);

    // #61, end to end on its 976 stored pre-trigger points: restFromPreWindow then dipResistance.
    yes("named: #40, the pair #43/#44, and #61", single == 40 && pairA == 43 && pairB == 44 && postSeq == 61, true);
    near("#61: 976 pre-trigger points", (double)post.size(), 976, 0.0);
    float amps = NAN;
    const float vRest = restFromPreWindow(post.data(), (uint16_t)post.size(), &amps);
    const P* p61 = nullptr;
    for (const P& p : pres) if (p.seq == 61) p61 = &p;
    yes("#61 is among the 0.31.x rows", p61 != nullptr, true);
    if (p61) {
      near("#61: restFromPreWindow's current = the quarter's mean (A)", amps, p61->si / (double)p61->take / 10.0, 1e-4);
      // The board summed in float on the board; the stored v_rest is its float. Same points, same order.
      std::printf("   #61: restFromPreWindow %.6f V, stored v_rest %.6f V\n", vRest, p61->vr / 1e6);
      // In-sample: on this host the float sum reproduces the board's stored v_rest to its printed microvolt.
      near("#61: restFromPreWindow's voltage IS the stored v_rest (V, within 1 uV)", vRest, p61->vr / 1e6, 1e-6);
      const float r = crank::dipResistance((float)(p61->vr / 1e6), (float)(p61->vm / 1e6), (float)(p61->ima / 1000.0), amps);
      near("#61: dipResistance(stored rest, pre-crank current) vs stored r_int (uOhm)", r * 1e6, (double)p61->rint, 1.0);
      near("#61: ...which is not the app's zero-referenced R: the term is 0.20 %",
           (double)p61->rint / 1e6 / (((p61->vr - p61->vm) / 1e6) / (-p61->ima / 1000.0)) - 1.0, 0.00195, 0.0002);
    }
  }

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
