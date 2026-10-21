// The firmware's guard constants, pinned in the direction that matters (plan B2.4; the app's mirror is
// __tests__/guardRatchet.test.ts with __tests__/fixtures/guardRatchet.lock.json, B0.1).
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/guardratchet_vectors.cpp -o /tmp/gr && /tmp/gr
//
// ⚠️ A RATCHET, NOT A SNAPSHOT. Each constant fails the suite when it moves in its LOOSENING direction (the
// one that lets more readings through), passes and says "tighter" when it moves the other way, and the
// any-change entries fail on any move. A loosening is a decision for Chris with its own reason written next to
// the constant; it is never made by editing this table.
//
// ⚠️ THE APP AND THE FIRMWARE MUST NOT DRIFT APART. The last field names the app lock entry that mirrors the
// constant ("" = firmware only). scripts/check_shared_vectors.py --app <app checkout> reads this table and the
// app's lock file and fails when a mirrored pair differs. Suffixes: "*k" means app value x k = firmware value;
// "#i" means the i-th distinct window bound of the app's [[5,25],[25,45],[45,65]] minutes.
//
// The real-data side of the same guards is test/ocvwindows_vectors.cpp (the 96 stretches) and
// test/crankanalysis_vectors.cpp (the crank records), both on the app's shared vectors.

#include "../src/OcvWindows.h"
#include "../src/CrankGate.h"
#include "../src/Estimate.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <type_traits>

static int fails = 0;

/** A compiled constant with its type kept: an integer is compared exactly, a float at float precision, a
 *  double at double precision. (Before B2.4 review fixes everything went through float, whose spacing at
 *  43,200,000 is 4, so a 1-3 ms move of kTrueRestMs passed an any-change pin.) */
struct Val {
  enum Kind { Int, F32, F64 } kind;
  long long i; double d;
  template <class T, typename std::enable_if<std::is_integral<T>::value, int>::type = 0>
  Val(T x) : kind(Int), i((long long)x), d((double)x) {}
  Val(float x) : kind(F32), i(0), d((double)x) {}
  Val(double x) : kind(F64), i(0), d(x) {}
};

struct Pin {
  const char* id;
  double pinned;          // the value when this table was written (0.34.0, B2.4)
  const char* looserIs;   // "lower", "higher" or "any-change"
  Val actual;             // the constant as compiled, with its type
  const char* appLock;    // the app lock entry that mirrors it, or ""
};

static void check(const Pin& p) {
  // Compared at the constant's own precision: 0.004f is not the double 0.004, and an integer is exact.
  int cmp = 0;   // sign of (actual - pinned)
  if (p.actual.kind == Val::Int) {
    const long long q = (long long)p.pinned;
    if ((double)q != p.pinned) { fails++; std::printf("%-34s FAIL: an integer constant pinned to a non-integer %g\n", p.id, p.pinned); return; }
    cmp = p.actual.i < q ? -1 : p.actual.i > q ? 1 : 0;
  } else if (p.actual.kind == Val::F32) {
    const float a = (float)p.actual.d, q = (float)p.pinned;
    cmp = a < q ? -1 : a > q ? 1 : 0;
  } else {
    cmp = p.actual.d < p.pinned ? -1 : p.actual.d > p.pinned ? 1 : 0;
  }
  const bool same = cmp == 0;
  bool looser = false;
  if (std::strcmp(p.looserIs, "lower") == 0) looser = cmp < 0;
  else if (std::strcmp(p.looserIs, "higher") == 0) looser = cmp > 0;
  else looser = !same;
  if (looser) fails++;
  std::printf("%-34s pinned %-10.10g now %-10.10g looser is %-10s %s\n", p.id, p.pinned, p.actual.d, p.looserIs,
              looser ? "FAIL: LOOSENED" : same ? "ok" : "ok (tighter: update the pin in its own commit)");
}

int main() {
  std::puts("-- OcvWindows.h: the CDR window guard ----------------------------------------------");
  const Pin pins[] = {
    {"ocvw.kMinFirstStepV",        0.004,     "lower",      ocvw::kMinFirstStepV,       "cdr.minFirstStepV"},
    {"ocvw.kMaxDecayRatio",        0.70,      "higher",     ocvw::kMaxDecayRatio,       "cdr.maxDecayRatio"},
    {"ocvw.kSettledGrowthV",       0.0005,    "higher",     ocvw::kSettledGrowthV,      "cdr.settledGrowthV"},
    {"ocvw.kMinSamplesPerWindow",  60,        "lower",      ocvw::kMinSamplesPerWindow, ""},
    {"ocvw.kSettleMs",             300000,    "any-change", ocvw::kSettleMs,            "cdr.windowsMin#0"},
    {"ocvw.kW0EndMs",              1500000,   "any-change", ocvw::kW0EndMs,             "cdr.windowsMin#1"},
    {"ocvw.kW1EndMs",              2700000,   "any-change", ocvw::kW1EndMs,             "cdr.windowsMin#2"},
    {"ocvw.kW2EndMs",              3900000,   "any-change", ocvw::kW2EndMs,             "cdr.windowsMin#3"},
    {"ocvw.kTrueRestMs",           43200000,  "any-change", ocvw::kTrueRestMs,          "rest.trueRestS*1000"},
    {"crank.kMinCrankAmps",        50.0,      "lower",      crank::kMinCrankAmps,       "crank.minAmps"},
    {"crank.kMaxCrankRestV",       13.0,      "higher",     crank::kMaxCrankRestV,      "crank.maxRestV"},
    {"crank.kMinCrankVminV",       4.0,       "lower",      crank::kMinCrankVminV,      "crank.minVminV"},
    {"est.kSohMinRestV",           11.0,      "lower",      est::kSohMinRestV,          "soh.minRestV"},
    {"est.kSohMinSocPct",          70.0,      "lower",      est::kSohMinSocPct,         "soh.minSocForSoh*100"},
    {"est.kSohReplaceBelow",       0.65,      "lower",      est::kSohReplaceBelow,      ""},
  };
  // est.kSohReplaceBelow is mirrored by the app's SOH_REPLACE_BELOW (src/domain/sohEstimation.ts), which is
  // not in the app's guard lock, so the cross-repo check cannot compare it; lowering it lets a weaker battery
  // through without the replace advice.
  const int kPinRows = 15;   // check_shared_vectors.py counts the rows it parsed against this too
  if ((int)(sizeof pins / sizeof pins[0]) != kPinRows) { fails++; std::printf("FAIL: pins[] has %d rows, kPinRows says %d\n", (int)(sizeof pins / sizeof pins[0]), kPinRows); }
  for (const Pin& p : pins) {
    if (std::strcmp(p.id, "crank.kMinCrankAmps") == 0) std::puts("\n-- CrankGate.h: is this a crank at all --------------------------------------------");
    if (std::strcmp(p.id, "est.kSohMinRestV") == 0) std::puts("\n-- Estimate.h: the SOH gate -------------------------------------------------------");
    check(p);
  }

  // kSohRejectCflags: a MASK, so the ratchet is "every pinned bit still set". More bits refuse more cranks
  // (tighter); a cleared bit lets a clipped, uncertain, failed or holed crank into the health figure.
  const uint16_t required = (1u << 0) | (1u << 3) | (1u << 4) | (1u << 6);   // clipped | rest-uncertain | no-start | samples-lost
  const bool allSet = (est::kSohRejectCflags & required) == required;
  if (!allSet) fails++;
  std::printf("%-34s pinned 0x%04x now 0x%04x  every pinned bit set: %s\n", "est.kSohRejectCflags", required,
              (unsigned)est::kSohRejectCflags, allSet ? (est::kSohRejectCflags == required ? "ok" : "ok (tighter)") : "FAIL: LOOSENED");

  // The plausibility band inside est::ocvExtrapolate is two literals, so it is pinned by probe: a clean
  // geometric relaxation whose asymptote is just inside the band comes back as that asymptote, and one just
  // outside comes back as V2 (the fallback). Widening the band turns the outside probes into fits.
  std::puts("\n-- Estimate.h: the 10.5-13.5 V band of ocvExtrapolate (probed) -----------------------");
  auto geo = [](double vinf, double a, double k, float* v) { v[0] = (float)(vinf - a); v[1] = (float)(vinf - a * k); v[2] = (float)(vinf - a * k * k); };
  struct Probe { const char* what; double vinf; double a; bool fits; };
  const Probe probes[] = {
    {"asymptote 13.45 V (inside) is a fit",          13.45,  0.30, true},
    {"asymptote 13.55 V (outside) falls back to V2", 13.55,  0.30, false},
    {"asymptote 10.55 V (inside) is a fit",          10.55, -0.30, true},
    {"asymptote 10.45 V (outside) falls back to V2", 10.45, -0.30, false},
  };
  for (const Probe& pr : probes) {
    float v[3];
    geo(pr.vinf, pr.a, 0.5, v);
    const float e = est::ocvExtrapolate(v[0], v[1], v[2]);
    const bool fit = std::fabs(e - (float)pr.vinf) < 0.01f;
    const bool fellBack = e == v[2];
    const bool ok = pr.fits ? fit : fellBack;
    if (!ok) fails++;
    std::printf("%-48s got %.4f  %s\n", pr.what, e, ok ? "ok" : "FAIL");
  }

  // The 1e-4 V denominator floor inside est::ocvExtrapolate (a literal): below it the fit is V2, above it the
  // formula. LOWERING it lets the formula divide by smaller second differences (looser), so the probe just
  // below the floor must still fall back. d1 = +8 mV and d2 = d1 +/- den give formula values 0.5-0.8 V from V2,
  // all inside the 10.5-13.5 V band (checked below, so a fallback probe cannot pass by the band), so only the
  // floor decides. (A probe pins the location both ways, like the band
  // probes above: raising the floor past 1.2e-4 fails the "above" probe too and needs its own commit.)
  std::puts("\n-- Estimate.h: the 1e-4 V denominator floor of ocvExtrapolate (probed) ---------------");
  {
    struct Den { const char* what; float d2; bool formula; };
    const Den dens[] = {
      {"|den| 1.2e-4 V (rising, den > 0) uses the formula", 0.00812f, true},
      {"|den| 1.2e-4 V (rising, den < 0) uses the formula", 0.00788f, true},
      {"|den| 0.8e-4 V (rising, den > 0) falls back to V2", 0.00808f, false},
      {"|den| 0.8e-4 V (rising, den < 0) falls back to V2", 0.00792f, false},
    };
    for (const Den& dd : dens) {
      const float v0 = 12.47f, v1 = v0 + 0.008f, v2 = v1 + dd.d2;
      const float den = v0 - 2.0f * v1 + v2;
      const float e = est::ocvExtrapolate(v0, v1, v2);
      const double formula = ((double)v0 * v2 - (double)v1 * v1) / ((double)v0 - 2.0 * v1 + v2);
      const bool sane = (dd.formula ? std::fabs(den) > 1.1e-4f && std::fabs(den) < 1.3e-4f
                                    : std::fabs(den) > 0.7e-4f && std::fabs(den) < 0.9e-4f)
                        && formula > 10.6 && formula < 13.4;
      const bool ok = sane && (dd.formula ? (e != v2 && e >= 10.5f && e <= 13.5f) : e == v2);
      if (!ok) fails++;
      std::printf("%-52s den %+.3e  got %.4f (V2 %.4f)  %s\n", dd.what, den, e, v2, ok ? "ok" : "FAIL");
    }
  }

  // evaluate()'s own 10-14 V band (two literals in OcvWindows.h). ocvExtrapolate falls back to V2 outside
  // 10.5-13.5 V, so a clean relaxation whose V2 sits just outside 10-14 V reaches this band with e = V2, and the
  // band is all that stops it: WIDENING it (looser) publishes these as Extrapolated. Pinned on the outside
  // only, 5 mV past each edge.
  std::puts("\n-- OcvWindows.h: evaluate()'s 10-14 V band (probed) -----------------------------------");
  {
    struct Band { const char* what; float v0, v1, v2; };
    const Band bands[] = {
      {"rising relaxation, V2 9.995 V (below 10 V): None",  9.965f,  9.985f,  9.995f},
      {"falling relaxation, V2 14.005 V (above 14 V): None", 14.035f, 14.015f, 14.005f},
    };
    for (const Band& b : bands) {
      ocvw::Windows w;
      for (uint32_t t = 0; t <= 3960; t += 10) {
        const uint32_t ms = t * 1000u;
        w.add(ms, ms < ocvw::kW0EndMs ? b.v0 : ms < ocvw::kW1EndMs ? b.v1 : b.v2);
      }
      const ocvw::Result r = w.evaluate(b.v2);
      const bool ok = r.method == ocvw::Method::None && r.v2 == b.v2 && ocvw::Windows::looksLikeRelaxation(b.v0, b.v1, b.v2, b.v2);
      if (!ok) fails++;
      std::printf("%-52s method %d  %s\n", b.what, (int)r.method, ok ? "ok" : "FAIL");
    }
  }

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all pins hold", fails);
  return fails ? 1 : 0;
}
