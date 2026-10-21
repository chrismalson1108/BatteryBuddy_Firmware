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

static int fails = 0;

struct Pin {
  const char* id;
  double pinned;          // the value when this table was written (0.34.0, B2.4)
  const char* looserIs;   // "lower", "higher" or "any-change"
  double actual;          // the constant as compiled
  const char* appLock;    // the app lock entry that mirrors it, or ""
};

static void check(const Pin& p) {
  // Compared at the constants' own precision: 0.004f is not the double 0.004, and every value here is a float
  // or an integer that a float holds exactly.
  const float a = (float)p.actual, q = (float)p.pinned;
  const bool same = a == q;
  bool looser = false;
  if (std::strcmp(p.looserIs, "lower") == 0) looser = a < q;
  else if (std::strcmp(p.looserIs, "higher") == 0) looser = a > q;
  else looser = !same;
  if (looser) fails++;
  std::printf("%-34s pinned %-10g now %-10g looser is %-10s %s\n", p.id, p.pinned, p.actual, p.looserIs,
              looser ? "FAIL: LOOSENED" : same ? "ok" : "ok (tighter: update the pin in its own commit)");
}

int main() {
  std::puts("-- OcvWindows.h: the CDR window guard ----------------------------------------------");
  const Pin pins[] = {
    {"ocvw.kMinFirstStepV",        0.004,     "lower",      (double)ocvw::kMinFirstStepV,       "cdr.minFirstStepV"},
    {"ocvw.kMaxDecayRatio",        0.70,      "higher",     (double)ocvw::kMaxDecayRatio,       "cdr.maxDecayRatio"},
    {"ocvw.kSettledGrowthV",       0.0005,    "higher",     (double)ocvw::kSettledGrowthV,      "cdr.settledGrowthV"},
    {"ocvw.kMinSamplesPerWindow",  60,        "lower",      (double)ocvw::kMinSamplesPerWindow, ""},
    {"ocvw.kSettleMs",             300000,    "any-change", (double)ocvw::kSettleMs,            "cdr.windowsMin#0"},
    {"ocvw.kW0EndMs",              1500000,   "any-change", (double)ocvw::kW0EndMs,             "cdr.windowsMin#1"},
    {"ocvw.kW1EndMs",              2700000,   "any-change", (double)ocvw::kW1EndMs,             "cdr.windowsMin#2"},
    {"ocvw.kW2EndMs",              3900000,   "any-change", (double)ocvw::kW2EndMs,             "cdr.windowsMin#3"},
    {"ocvw.kTrueRestMs",           43200000,  "any-change", (double)ocvw::kTrueRestMs,          "rest.trueRestS*1000"},
    {"crank.kMinCrankAmps",        50.0,      "lower",      (double)crank::kMinCrankAmps,       "crank.minAmps"},
    {"crank.kMaxCrankRestV",       13.0,      "higher",     (double)crank::kMaxCrankRestV,      "crank.maxRestV"},
    {"crank.kMinCrankVminV",       4.0,       "lower",      (double)crank::kMinCrankVminV,      "crank.minVminV"},
    {"est.kSohMinRestV",           11.0,      "lower",      (double)est::kSohMinRestV,          "soh.minRestV"},
    {"est.kSohMinSocPct",          70.0,      "lower",      (double)est::kSohMinSocPct,         "soh.minSocForSoh*100"},
  };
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

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all pins hold", fails);
  return fails ? 1 : 0;
}
