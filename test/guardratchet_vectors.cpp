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
#include "../src/CalibPolicy.h"
#include "../src/CurrentGuard.h"   // B4.7: the plausibility guard on the integrator
#include "../src/CrankAnalysis.h"  // B4.7: the pre-trigger clip fraction
#include "../src/CrankRecord.h"    // B4.7: the REST_8H stamp and its engine clock
#include "../src/ClockMath.h"      // B5.2: the plausible-epoch floor and ceiling the OCV restore refuses outside
#include "../src/OcvSnapshot.h"    // B5.2: the volts band a restored OCV reading must sit in
#include "../src/TempStuck.h"      // B5.2: the temperature age past which a zero is refused unless forced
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
    // 0.41.0: the dip filter (RestDespike.h) and the 12-hour projection (OcvWindows.h).
    {"despike.kBinMs",             10000,     "any-change", despike::kBinMs,            ""},
    {"despike.kDipFrac",           0.0004,    "any-change", despike::kDipFrac,          ""},
    {"despike.kTrendBins",         6,         "any-change", despike::kTrendBins,        ""},
    {"despike.kMaxRunBins",        3,         "higher",     despike::kMaxRunBins,       ""},
    {"despike.kMaxReplacedPct",    10,        "higher",     despike::kMaxReplacedPct,   ""},
    {"ocvw.kMaxProjRatio",         1.02,      "higher",     ocvw::kMaxProjRatio,        ""},
    {"ocvw.kProjFloorV",           0.002,     "lower",      ocvw::kProjFloorV,          ""},
    {"ocvw.kHorizons",             6,         "any-change", ocvw::kHorizons,            ""},
    {"crank.kMinCrankAmps",        50.0,      "lower",      crank::kMinCrankAmps,       "crank.minAmps"},
    {"crank.kMaxCrankRestV",       13.0,      "higher",     crank::kMaxCrankRestV,      "crank.maxRestV"},
    {"crank.kMinCrankVminV",       4.0,       "lower",      crank::kMinCrankVminV,      "crank.minVminV"},
    {"est.kSohMinRestV",           11.0,      "lower",      est::kSohMinRestV,          "soh.minRestV"},
    {"est.kSohMinSocPct",          70.0,      "lower",      est::kSohMinSocPct,         "soh.minSocForSoh*100"},
    {"est.kSohReplaceBelow",       0.65,      "lower",      est::kSohReplaceBelow,      ""},
    {"calpol.kMinItcSpanC",        10.0,      "lower",      calpol::kMinItcSpanC,       ""},
    {"calpol.kMaxSelfCurrentA",    0.2,       "higher",     calpol::kMaxSelfCurrentA,   ""},
    {"calpol.kMinStampEpoch",      1577836800, "lower",     calpol::kMinStampEpoch,     ""},
    {"iguard.kRailFrac",           0.95,      "higher",     iguard::kRailFrac,          "soc.guard.railFrac"},
    {"iguard.kRFloorOhm",          0.001,     "lower",      iguard::kRFloorOhm,         "soc.guard.rFloorOhm"},
    {"iguard.kOcvFloorV",          11.6,      "lower",      iguard::kOcvFloorV,         "soc.guard.ocvFloorV"},
    {"iguard.kOcvCeilV",           13.1,      "higher",     iguard::kOcvCeilV,          "soc.guard.ocvCeilV"},
    {"iguard.kNoiseA",             5.0,       "higher",     iguard::kNoiseA,            "soc.guard.noiseA"},
    {"iguard.kBlankConversions",   8,         "lower",      iguard::kBlankConversions,  ""},
    {"iguard.kRefusedFlagS",       1.0,       "higher",     iguard::kRefusedFlagS,      ""},
    {"crank.kPreClipFrac",         0.97899437,"higher",     crank::kPreClipFrac,        ""},
    {"crank.kSignFaultRun",        3,         "higher",     crank::kSignFaultRun,       ""},
    {"crank.kSignFaultAmps",       300.0,     "higher",     crank::kSignFaultAmps,      ""},
    {"crank.kRest8hS",             28800,     "lower",      crank::kRest8hS,            ""},
    {"crank.kKeyOnS",              120,       "higher",     crank::kKeyOnS,             ""},
    {"crank.kPersistLagS",         720,       "lower",      crank::kPersistLagS,        ""},
    {"crank.kEngineEvidenceAmps",  5.0,       "higher",     crank::kEngineEvidenceAmps, ""},
    {"crank.kCaptureRev",          4,         "any-change", kCaptureRev,                ""},
    {"clockmath.kEpochMin",        1577836800, "lower",     clockmath::kEpochMin,       ""},
    {"clockmath.kEpochMax",        4102444800, "higher",    clockmath::kEpochMax,       ""},
    {"ocvsnap.kMinVolts",          6.0,       "lower",      ocvsnap::kMinVolts,         ""},
    {"ocvsnap.kMaxVolts",          20.0,      "higher",     ocvsnap::kMaxVolts,         ""},
    {"tempstuck.kStampMaxAgeMs",   5000,      "higher",     tempstuck::kStampMaxAgeMs,  ""},
    // E45 F1: the 12-hour rest across a parked module wake (OcvWindows.h RestClock) and the SOH gate's counter.
    {"ocvw.kWakeMaxMs",            900000,    "higher",     ocvw::kWakeMaxMs,           ""},
    {"ocvw.kWakeMaxAh",            0.5,       "higher",     ocvw::kWakeMaxAh,           ""},
    {"ocvw.kWakeMaxMeanA",         2.0,       "higher",     ocvw::kWakeMaxMeanA,        ""},
    {"ocvw.kWakeMaxChargeA",       0.5,       "higher",     ocvw::kWakeMaxChargeA,      ""},
    {"ocvw.kRestMaxWakeAh",        1.0,       "higher",     ocvw::kRestMaxWakeAh,       ""},
    {"ocvw.kWakeCloseMs",          60000,     "lower",      ocvw::kWakeCloseMs,         ""},
    {"ocvw.kQuietAfterWakeMs",     7200000,   "lower",      ocvw::kQuietAfterWakeMs,    ""},
    {"est.kSohCounterMaxAgeS",     86400.0,   "higher",     est::kSohCounterMaxAgeS,    ""},
    {"est.kSohCounterDriftA",      0.2,       "lower",      est::kSohCounterDriftA,     ""},
    {"est.kSohLatchBeforeMs",      120000,    "higher",     est::kSohLatchBeforeMs,     ""},
    {"est.kSohLatchAfterMs",       1000,      "higher",     est::kSohLatchAfterMs,      ""},
  };
  // B3.6 (CalibPolicy.h): `zero measure` implies an itc only across >= 10 degC (a narrower span divides the
  // offset noise by less); `cal self` accepts at most 200 mA; calibratedAt is stamped only from 2020 on.
  // est.kSohReplaceBelow is mirrored by the app's SOH_REPLACE_BELOW (src/domain/sohEstimation.ts), which is
  // not in the app's guard lock, so the cross-repo check cannot compare it; lowering it lets a weaker battery
  // through without the replace advice.
  // B4.7: the current guard (each mirrored by the app's CURRENT_GUARD; a higher rail fraction, ceiling or noise
  // floor, or a lower 1 mOhm floor or 11.6 V floor, accepts more current the battery could not carry); fewer
  // blanked conversions integrate the filter settling; a longer refused allowance hides holes in the count;
  // a higher pre-trigger clip fraction flags fewer clipped inrushes; a longer or larger sign-fault run stays
  // silent longer; a shorter 8 h, a longer key-on window or a shorter persistence lag claims more rested
  // starts, and so does a higher engine-evidence current (more driving passes as rest). The capture revision may only move in the commit that changes what a crank record measures.
  // B5.2: a lower epoch floor or a higher ceiling lets the OCV restore republish a reading stamped by an unset
  // or corrupt clock (the floor also gates the phone's SetTime and every calibration stamp); a wider 6-20 V
  // band lets a corrupt snapshot's volts through as a reading (the CRC is the first fence, this the second); a
  // longer stamp age lets a zero (and a crank) carry a temperature that is no longer current, so the drift
  // correction runs from the wrong reference instead of the zero being refused.
  // E45 F1: a longer, heavier, higher-mean or charging wake, a larger total, or a shorter close (a flapping load
  // split into many short wakes) lets more load sit inside a "12-hour" rest; less quiet after the last wake reads
  // the terminal sooner after it. An older anchor or a smaller drift allowance lets the counter's charge admit more
  // starts at est::sohGate, and so does a wider latch window (a staler figure before the trigger, or one taken
  // later after it). Each is argued at the constant.
  const int kPinRows = 57;   // 38 + 8 in 0.41.0, + 11 in E45 F1; check_shared_vectors.py counts the rows it parsed against this too
  if ((int)(sizeof pins / sizeof pins[0]) != kPinRows) { fails++; std::printf("FAIL: pins[] has %d rows, kPinRows says %d\n", (int)(sizeof pins / sizeof pins[0]), kPinRows); }
  for (const Pin& p : pins) {
    if (std::strcmp(p.id, "crank.kMinCrankAmps") == 0) std::puts("\n-- CrankGate.h: is this a crank at all --------------------------------------------");
    if (std::strcmp(p.id, "est.kSohMinRestV") == 0) std::puts("\n-- Estimate.h: the SOH gate -------------------------------------------------------");
    if (std::strcmp(p.id, "calpol.kMinItcSpanC") == 0) std::puts("\n-- CalibPolicy.h: calibration provenance (B3.6) ----------------------------------");
    if (std::strcmp(p.id, "clockmath.kEpochMin") == 0) std::puts("\n-- ClockMath.h / OcvSnapshot.h / TempStuck.h: restore and zero refusals (B5.2) ---");
    check(p);
  }

  // kSohRejectCflags: a MASK, so the ratchet is "every pinned bit still set". More bits refuse more cranks
  // (tighter); a cleared bit lets a clipped, uncertain or failed crank into the health figure.
  // ⚠️ LOOSENED ON CHRIS'S DECISION, 2026-11-04, 0.44.0: samples-lost (1 << 6) is no longer pinned. He asked whether the
  // lost samples matter to R and said to omit the flag if they do not. Every real crank since capture rev 2 carries it,
  // so the gate refused them all and SOH and RIN_JUMP never ran; the evidence is at the constant.
  const uint16_t required = (1u << 0) | (1u << 3) | (1u << 4);   // clipped | rest-uncertain | no-start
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

  // evaluate()'s bands. Since B3.6 the 10.5-13.5 V band is applied to the RAW formula inside evaluate()
  // (est::ocvFormulaInBand), so ocvExtrapolate's V2 fallback can no longer be published as a fit; the 10-14 V
  // band (two literals in OcvWindows.h) stays as a second fence behind it. Every probe is a clean relaxation
  // (looksLikeRelaxation passes with e = V2, which is how the fallback used to get through) whose raw fit is
  // outside 10.5-13.5 V:
  //   - V2 just OUTSIDE 10-14 V (5 mV past each edge): refused by both bands;
  //   - V2 INSIDE 10-14 V (B2.4's two probes, B3.6's two examples): refused by the raw band alone. Before B3.6
  //     these were published as method 1 (Extrapolated) at V2: 10.2000, 13.8000, 10.6000 and 13.4500 V.
  //     Removing the raw check, or widening the raw band past these fits, fails here.
  std::puts("\n-- OcvWindows.h: evaluate() refuses a fit outside 10.5-13.5 V, wherever V2 is (probed) -");
  {
    struct Band { const char* what; float v0, v1, v2; double rawFit; };
    const Band bands[] = {
      {"rising, V2 9.995 V (below 10 V): None",                    9.965f,  9.985f,  9.995f,  10.005},
      {"falling, V2 14.005 V (above 14 V): None",                  14.035f, 14.015f, 14.005f, 13.995},
      {"B2.4 rising 10.17/10.19/10.20 (fit 10.21): None, was 1",   10.17f,  10.19f,  10.20f,  10.21},
      {"B2.4 falling 13.83/13.81/13.80 (fit 13.79): None, was 1",  13.83f,  13.81f,  13.80f,  13.79},
      {"falling 11.00/10.75/10.60 (fit 10.375): None, was 1",      11.00f,  10.75f,  10.60f,  10.375},
      {"rising 13.00/13.30/13.45 (fit 13.60): None, was 1",        13.00f,  13.30f,  13.45f,  13.60},
    };
    for (const Band& b : bands) {
      ocvw::Windows w;
      for (uint32_t t = 0; t <= 3960; t += 10) {
        const uint32_t ms = t * 1000u;
        w.add(ms, ms < ocvw::kW0EndMs ? b.v0 : ms < ocvw::kW1EndMs ? b.v1 : b.v2);
      }
      const ocvw::Result r = w.evaluate(b.v2);
      const float raw = est::ocvFormula(b.v0, b.v1, b.v2);
      const bool ok = r.method == ocvw::Method::None && !std::isfinite(r.extrapolated) && r.v2 == b.v2
                      && std::fabs(raw - b.rawFit) < 0.002 && !est::ocvFormulaInBand(raw)
                      && est::ocvExtrapolate(b.v0, b.v1, b.v2) == b.v2                 // the fallback that used to pass
                      && ocvw::Windows::looksLikeRelaxation(b.v0, b.v1, b.v2, b.v2);   // ...and the shape test with it
      if (!ok) fails++;
      std::printf("%-58s method %d  raw %.4f  %s\n", b.what, (int)r.method, raw, ok ? "ok" : "FAIL");
    }
    // The other side of the same probe: a clean relaxation whose raw fit is just INSIDE the band is still a fit,
    // so the check refuses only what is not one (13.45 and 10.55 V, the ocvExtrapolate probes' asymptotes).
    struct In { const char* what; double vinf, a; };
    const In ins[] = { {"rising to 13.45 V (inside): Extrapolated at the fit", 13.45, 0.30},
                       {"falling to 10.55 V (inside): Extrapolated at the fit", 10.55, -0.30} };
    for (const In& in : ins) {
      const float v0 = (float)(in.vinf - in.a), v1 = (float)(in.vinf - in.a * 0.5), v2 = (float)(in.vinf - in.a * 0.25);
      ocvw::Windows w;
      for (uint32_t t = 0; t <= 3960; t += 10) {
        const uint32_t ms = t * 1000u;
        w.add(ms, ms < ocvw::kW0EndMs ? v0 : ms < ocvw::kW1EndMs ? v1 : v2);
      }
      const ocvw::Result r = w.evaluate(v2);
      const bool ok = r.method == ocvw::Method::Extrapolated && std::fabs(r.volts - (float)in.vinf) < 0.01f;
      if (!ok) fails++;
      std::printf("%-58s method %d  %.4f  %s\n", in.what, (int)r.method, r.volts, ok ? "ok" : "FAIL");
    }
  }

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all pins hold", fails);
  return fails ? 1 : 0;
}
