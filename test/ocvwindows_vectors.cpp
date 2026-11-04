// The CDR's OCV method, against its own recovery curve.
//
//   c++ -std=c++17 -O1 -Wall -o /tmp/ocv test/ocvwindows_vectors.cpp && /tmp/ocv

#include "../src/OcvWindows.h"
#include "shared_vectors.h"
#include "shared_util.h"
#include <cstdio>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <algorithm>
#include <map>
#include <string>
#include <vector>

// The app repo's shared vectors (plan B2.4), checked by hash before use. scripts/check_shared_vectors.py
// --app <app checkout> compares each hash with the app file it names; editing a row on either side fails.
namespace stretch_ { static const char* kSharedSha = "e5663f8d4e176291e79d4321b5f665e309b2b1141fcc66b534f1ffa0883d9916"; }  // shared: ocvStretchVerdicts_733a.json
namespace windows_ { static const char* kSharedSha = "49932983d400e2d3ad1db2cafb09691792542cccaa55caf24a05e424d8a63582"; }  // shared: ocvWindowVectors.json

static int fails = 0;
static void near(const char* what, float got, float want, float tol) {
  const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%-58s got %9.4f  want %9.4f  %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static void isnan_(const char* what, float got) {
  const bool ok = !std::isfinite(got);
  if (!ok) fails++;
  std::printf("%-58s got %9.4f  want       nan  %s\n", what, got, ok ? "ok" : "FAIL");
}
static void eq(const char* what, int got, int want) {
  if (got != want) fails++;
  std::printf("%-58s got %9d  want %9d  %s\n", what, got, want, got == want ? "ok" : "FAIL");
}

/**
 * The CDR's recovery curve, as a relaxation toward a known asymptote.
 *
 * V(t) = Vinf - A*exp(-t/tau). Chosen so the shape matches the slide: rising
 * fast for the first few minutes, still visibly climbing at 90.
 */
static float recovery(float minutes, float vinf, float A, float tau) {
  return vinf - A * std::exp(-minutes / tau);
}

static void ok(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-56s %s\n", what, got ? "ok" : "FAIL");
}

static void feed(ocvw::Windows& w, float upToMinutes, float vinf, float A, float tau) {
  // One sample a second, which is far more than the window minimum and about
  // what a duty-cycled board contributes.
  for (uint32_t s = 0; s <= (uint32_t)(upToMinutes * 60.0f); s++) {
    w.add(s * 1000u, recovery(s / 60.0f, vinf, A, tau));
  }
}

/**
 * Three constant windows, `perWindow` samples each, then one sample past the
 * windows at `endMinutes`. The window MEANS are then exactly v0/v1/v2, which is
 * what lets a vector be stated in the same terms as the recorded ones.
 */
static void feedWindows(ocvw::Windows& w, float v0, float v1, float v2,
                        uint32_t perWindow, float endMinutes) {
  const uint32_t span = ocvw::kW0EndMs - ocvw::kSettleMs;      // 20 min each
  // In time order, as the board feeds them (0.41.0: the dip filter bins the
  // stream, so it must move forward). The same samples as before, window by window.
  const uint32_t start[3] = {ocvw::kSettleMs, ocvw::kW0EndMs, ocvw::kW1EndMs};
  const float v[3] = {v0, v1, v2};
  for (int k = 0; k < 3; k++)
    for (uint32_t i = 0; i < perWindow; i++)
      w.add(start[k] + (uint32_t)((uint64_t)span * i / perWindow), v[k]);
  w.add((uint32_t)(endMinutes * 60000.0f), v2);
}


/**
 * The board's 65-minute decision on three window means, walked in evaluate()'s own order IN FLOAT, only to
 * NAME the branch: evaluate() itself answers None / Extrapolated / SettledTerminal and the shared-vector
 * blocks below check that this walk and evaluate() agree on every input before comparing words with the app.
 */
static std::string fwWord(float v0, float v1, float v2) {
  const float d1 = v1 - v0, d2 = v2 - v1;
  if (std::fabs(d1) < ocvw::kMinFirstStepV && std::fabs(d2) < ocvw::kMinFirstStepV) {
    const bool same = (d1 == 0.0f) || (d2 == 0.0f) || ((d1 > 0.0f) == (d2 > 0.0f));
    if (same && std::fabs(d2) <= std::fabs(d1) + ocvw::kSettledGrowthV) return "settled";
    return same ? "refused:speeding-up" : "refused:turned";
  }
  const float e = est::ocvExtrapolate(v0, v1, v2);
  if (!(std::isfinite(e) && e > 10.0f && e < 14.0f)) return "refused:band";
  if (std::fabs(d1) < ocvw::kMinFirstStepV) return "refused:first-step";
  if ((d1 > 0.0f) != (d2 > 0.0f)) return "refused:turned";
  if (!(std::fabs(d2) / std::fabs(d1) < ocvw::kMaxDecayRatio)) return "refused:not-slowing";
  if (!((d1 > 0.0f) ? (e >= v2) : (e <= v2))) return "refused:wrong-side";
  // B3.6: the raw formula itself must be in the band - e may be ocvExtrapolate's V2 fallback. Checked last, so
  // every other refusal keeps its word (the shared files' words are unchanged by the fix).
  if (!est::ocvFormulaInBand(est::ocvFormula(v0, v1, v2))) return "refused:band";
  return "fitted";
}
static ocvw::Method methodFor(const std::string& word) {
  if (word == "fitted") return ocvw::Method::Extrapolated;
  if (word == "settled") return ocvw::Method::SettledTerminal;
  return ocvw::Method::None;
}
/** A window mean exactly as the app files define it: integer millivolts over n, one division, then the float. */
static float meanF(long long sumMv, long long n) { return (float)((double)sumMv / ((double)n * 1000.0)); }

/**
 * ⚠️ est::ocvExtrapolate IS FLOAT32, AND ON A NEARLY CONVERGED CURVE ITS WRONG-SIDE TEST IS DECIDED BY ROUNDING.
 * v0*v2 - v1*v1 is about 160 V^2 (float ulp 1.5e-5) over a denominator of a few mV, so the fit carries ~1 mV
 * of rounding - and whether the compiler fuses a multiply into the subtraction changes it. So each shared
 * triple is also judged under the three float32 orders a compiler may emit for the numerator (plain; fused
 * v0*v2 - (v1*v1); fused (v0*v2) - v1*v1), computed explicitly in double, where a product of two floats is
 * exact and one rounding to float reproduces the float operation. A triple is
 *   AGREE      every order gives the app's word - this build must give it too;
 *   DISAGREE   every order agrees, but not with the app (double) - this build must give the float word;
 *   UNDECIDABLE the orders disagree - float32 cannot decide it; this build's word is printed, not asserted.
 * The sets are platform-independent and are pinned here and in the app's jest suites (computed there in JS).
 * ⚠️ "UNDECIDABLE" IS A HOST-PORTABILITY STATEMENT, NOT A STATEMENT ABOUT THE BOARD. The board's compiler
 * picks ONE order, and it is order 2 (kBoardOrder below): the 0.34.0 ELF's ocvw::Windows::evaluate computes
 * the numerator as `mul.s f0,f2,f3` (v0*v2, rounded) then `msub.s f0,f1,f1` (minus v1*v1, fused), then a
 * correctly rounded software divide (__divsf3); the denominator's 2*v1 is exact, so fusing it changes nothing.
 * The board's own data says the same: its published 10-07 fit, 0x414bc305, is order 2 bit for bit (order 0
 * gives 0x414bc8a4, order 1 0x414bc4f6). Host builds compile order 0 (x86, no FMA) or order 1 (Apple clang),
 * so a HOST build can refuse a triple the board fits. The board's decisions are therefore modelled explicitly
 * (boardWord) and compared with the app on every shared triple; this host build's own word is checked only
 * against the float32 orders.
 */
static float rf(double x) { volatile float y = (float)x; return y; }
/** The raw formula under one order: NaN under the denominator floor (est::ocvFormula). */
static float rawModel(float v0, float v1, float v2, int mode) {
  const float den = rf(rf((double)v0 - 2.0 * (double)v1) + (double)v2);
  if (!std::isfinite(den) || std::fabs(den) < 1e-4f) return NAN;
  float num;
  if (mode == 0)      num = rf((double)rf((double)v0 * v2) - (double)rf((double)v1 * v1));
  else if (mode == 1) num = rf((double)v0 * v2 - (double)rf((double)v1 * v1));
  else                num = rf((double)rf((double)v0 * v2) - (double)v1 * v1);
  return rf((double)num / (double)den);
}
/** est::ocvExtrapolate under one order: the raw formula in 10.5-13.5 V, else V2. */
static float extModel(float v0, float v1, float v2, int mode) {
  const float e = rawModel(v0, v1, v2, mode);
  return est::ocvFormulaInBand(e) ? e : v2;
}
static std::string wordWith(float v0, float v1, float v2, float e, bool fit);
static std::string wordAt(float v0, float v1, float v2, int mode) {
  return wordWith(v0, v1, v2, extModel(v0, v1, v2, mode), est::ocvFormulaInBand(rawModel(v0, v1, v2, mode)));
}
static std::string wordWith(float v0, float v1, float v2, float e, bool fit) {
  const float d1 = v1 - v0, d2 = v2 - v1;
  if (std::fabs(d1) < ocvw::kMinFirstStepV && std::fabs(d2) < ocvw::kMinFirstStepV) return fwWord(v0, v1, v2);
  if (!(std::isfinite(e) && e > 10.0f && e < 14.0f)) return "refused:band";
  if (std::fabs(d1) < ocvw::kMinFirstStepV) return "refused:first-step";
  if ((d1 > 0.0f) != (d2 > 0.0f)) return "refused:turned";
  if (!(std::fabs(d2) / std::fabs(d1) < ocvw::kMaxDecayRatio)) return "refused:not-slowing";
  if (!((d1 > 0.0f) ? (e >= v2) : (e <= v2))) return "refused:wrong-side";
  if (!fit) return "refused:band";   // B3.6: e was the V2 fallback, not a fit
  return "fitted";
}
/** The order the board's compiler emits (xtensa-esp32 gcc, 0.34.0 ELF): fused (v0*v2) - v1*v1. */
static const int kBoardOrder = 2;
/** evaluate()'s decision as the BOARD makes it: the same walk, on the board's float32 ocvExtrapolate. */
static std::string boardWord(float v0, float v1, float v2) {
  return wordAt(v0, v1, v2, kBoardOrder);
}
static uint32_t bitsOf(float x) { uint32_t u; std::memcpy(&u, &x, 4); return u; }
enum class F32 { Agree, Disagree, Undecidable };
struct F32Judge { F32 kind; std::string word; bool hostIsAModel; };
static F32Judge judgeF32(float v0, float v1, float v2, const std::string& app) {
  const std::string w0 = wordAt(v0, v1, v2, 0);
  const std::string w1 = wordAt(v0, v1, v2, 1);
  const std::string w2 = wordAt(v0, v1, v2, 2);
  const float host = est::ocvExtrapolate(v0, v1, v2);
  const bool isModel = host == extModel(v0, v1, v2, 0) || host == extModel(v0, v1, v2, 1) || host == extModel(v0, v1, v2, 2);
  if (w0 != w1 || w0 != w2) return {F32::Undecidable, fwWord(v0, v1, v2), isModel};
  return {w0 == app ? F32::Agree : F32::Disagree, w0, isModel};
}

int main() {
  const float VINF = 12.3514f;     // the slide's true rested OCV

  std::printf("-- nothing is claimed before the windows close ------------------\n");
  {
    ocvw::Windows w;
    feed(w, 20.0f, VINF, 0.30f, 18.0f);
    const auto r = w.evaluate(12.28f);
    eq("at 20 min the method is None", (int)r.method, (int)ocvw::Method::None);
    isnan_("...and no voltage is offered", r.volts);
  }
  {
    // ⚠️ 64 MINUTES IS NOT 65. A partial third window fitted to this formula
    // can produce anything, including a negative denominator.
    ocvw::Windows w;
    feed(w, 64.0f, VINF, 0.30f, 18.0f);
    eq("at 64 min, still None", (int)w.evaluate(12.30f).method, (int)ocvw::Method::None);
  }

  std::printf("\n-- the extrapolation beats the instantaneous reading ------------\n");
  {
    ocvw::Windows w;
    feed(w, 65.5f, VINF, 0.30f, 18.0f);
    const auto r = w.evaluate(recovery(65.0f, VINF, 0.30f, 18.0f));
    eq("at 65 min the method is Extrapolated", (int)r.method, (int)ocvw::Method::Extrapolated);

    const float direct30 = recovery(30.0f, VINF, 0.30f, 18.0f);
    const float errDirect = std::fabs(VINF - direct30);
    const float errFit    = std::fabs(VINF - r.volts);
    std::printf("   V0=%.4f V1=%.4f V2=%.4f -> %.4f V\n", r.v0, r.v1, r.v2, r.volts);
    std::printf("   30-min instantaneous would be %.4f V (%.1f mV out)\n", direct30, errDirect * 1000);
    std::printf("   the fit is %.1f mV out\n", errFit * 1000);
    // ⚠️ DO NOT READ THAT SUB-MILLIVOLT FIGURE AS AN ACCURACY CLAIM. The curve
    // here is a single clean exponential, which is exactly the model the
    // formula assumes, so it fits almost perfectly. A real battery relaxes
    // with several time constants and the CDR measured 37 mV against a
    // 12-hour rest. What this asserts is the ORDERING - the fit beats the
    // instantaneous reading - not a number.
    // THE WHOLE POINT: the fit must be closer than what the firmware was doing.
    if (!(errFit < errDirect)) { fails++; std::printf("   FAIL: the fit is not better\n"); }
    else std::printf("   ok: the fit is %.1fx closer\n", errDirect / errFit);
  }

  std::printf("\n-- twelve hours is the truth, and the estimate is kept beside it -\n");
  {
    ocvw::Windows w;
    feed(w, 70.0f, VINF, 0.30f, 18.0f);
    // Jump the clock to 12 h; the windows are long closed.
    w.add(13u * 3600u * 1000u, VINF);
    const auto r = w.evaluate(VINF);
    eq("past 12 h the method is TrueRested", (int)r.method, (int)ocvw::Method::TrueRested);
    near("...and the voltage is the measured one", r.volts, VINF, 1e-4f);
    // ⚠️ BOTH ARE KEPT. This is what lets the 0.3% claim be checked against
    // real data instead of cited from the slide.
    if (!std::isfinite(r.extrapolated)) { fails++; std::printf("the earlier estimate was discarded  FAIL\n"); }
    else std::printf("%-58s got %9.4f  (error %.1f mV)  ok\n",
                     "...with the earlier estimate still attached", r.extrapolated,
                     std::fabs(VINF - r.extrapolated) * 1000);
  }

  std::printf("\n-- the guards --------------------------------------------------\n");
  {
    // A window that saw almost nothing is not an average. The board duty
    // cycles and can be busy; a handful of samples is noise.
    ocvw::Windows w;
    w.add(6u * 60u * 1000u, 12.26f);
    w.add(30u * 60u * 1000u, 12.29f);
    w.add(50u * 60u * 1000u, 12.31f);
    eq("three lone samples do not make three windows",
       (int)w.evaluate(12.31f).method, (int)ocvw::Method::None);
  }
  {
    // A perfectly flat curve sends the denominator to zero.
    ocvw::Windows w;
    feed(w, 66.0f, 12.60f, 0.0f, 18.0f);
    const auto r = w.evaluate(12.60f);
    near("a flat curve falls back to V2 rather than exploding", r.volts, 12.60f, 1e-3f);
  }
  {
    // The first five minutes are discarded - the surface charge is collapsing
    // fastest there and the curve is least like the model.
    ocvw::Windows w;
    for (uint32_t s = 0; s < 5u * 60u; s++) w.add(s * 1000u, 5.0f);   // absurd
    feed(w, 66.0f, VINF, 0.30f, 18.0f);
    const auto r = w.evaluate(12.31f);
    near("the settling window is excluded from V0", r.v0, recovery(15.0f, VINF, 0.30f, 18.0f), 0.02f);
  }
  {
    ocvw::Windows w;
    feed(w, 66.0f, VINF, 0.30f, 18.0f);
    w.reset();
    eq("reset clears it for the next rest", (int)w.evaluate(12.3f).method, (int)ocvw::Method::None);
  }

  std::printf("\n-- the guards nobody had pinned (W2-036) ----------------------------\n");
  // ⚠️ EACH OF THESE COULD BE DELETED OR LOOSENED WITHOUT A FAILURE before
  // 2026-10-01. The mutation each one catches is named.
  near("kMaxDecayRatio is 0.70 (was 0.90; a tightening, Chris's call)",
       ocvw::kMaxDecayRatio, 0.70f, 1e-6f);
  {
    // Mutation: delete the ratio check, or raise the cap. k = 0.95: the mutant
    // publishes 11.897 V, 360 mV below V2, extrapolated from an 18 mV step.
    ok("k = 0.95 is refused", !ocvw::Windows::looksLikeRelaxation(12.300f, 12.280f, 12.261f, 11.897f));
    // k = 0.8 was ACCEPTED under the 0.90 cap and published 12.197 V. The
    // remaining travel at k = 0.8 is 4x the last step; at 0.70 it is 2.33x.
    ok("k = 0.80 is refused under the 0.70 cap", !ocvw::Windows::looksLikeRelaxation(12.300f, 12.280f, 12.264f, 12.197f));
    // And the branch stays reachable: real measured k is 0.29-0.51.
    ok("k = 0.50 is accepted", ocvw::Windows::looksLikeRelaxation(12.300f, 12.280f, 12.270f, 12.260f));
    // The two synthetic cases from W2-006 ("reachable in principle, never
    // observed"): deep-discharge recovery at k 0.85 fitting 12.700 V -> 89.8 %
    // from windows that say 30.8 %, and k 0.89 fitting 13.109 V -> 100 %.
    ok("k = 0.85 (11.900/12.020/12.122 -> 12.700) is refused",
       !ocvw::Windows::looksLikeRelaxation(11.900f, 12.020f, 12.122f, 12.700f));
    ok("k = 0.89 (12.200/12.300/12.389 -> 13.109) is refused",
       !ocvw::Windows::looksLikeRelaxation(12.200f, 12.300f, 12.389f, 13.109f));
  }
  {
    // Mutation F10: `&&` -> `||` in the settled branch. d1 = +1 mV (under the
    // floor), d2 = +49 mV: not settled, and not a relaxation either (the first
    // step is noise), so nothing may be published.
    ocvw::Windows w;
    feedWindows(w, 12.300f, 12.301f, 12.350f, 120, 66.0f);
    eq("d1 under the floor with a 49 mV d2 is None (F10)", (int)w.evaluate(12.35f).method, (int)ocvw::Method::None);
  }
  {
    // Mutation F16: lower or delete kMinSamplesPerWindow. 59 samples in every
    // window at 66 minutes is one short of the minimum and must be None; 60 is
    // the boundary and is not.
    ocvw::Windows w59, w60;
    feedWindows(w59, 12.3151f, 12.2712f, 12.2550f, ocvw::kMinSamplesPerWindow - 1, 66.0f);
    feedWindows(w60, 12.3151f, 12.2712f, 12.2550f, ocvw::kMinSamplesPerWindow, 66.0f);
    eq("59 samples per window at 66 min is None (F16)", (int)w59.evaluate(12.255f).method, (int)ocvw::Method::None);
    eq("60 samples per window is the boundary and is accepted", (int)w60.evaluate(12.255f).method, (int)ocvw::Method::Extrapolated);
    // ⚠️ The two cases above are stated RELATIVE to the constant, so they catch
    // the check being deleted but not the constant being LOWERED - 60 -> 30 and
    // 60 -> 1 both pass them. One absolute pin closes that: 60 is one sample
    // every 20 s across a 20-minute window that should have seen thousands
    // (OcvWindows.h), the figure W2-036 named. Lowering it is a loosening and
    // needs a reason written here.
    eq("kMinSamplesPerWindow is 60 (absolute pin, W2-036)", (int)ocvw::kMinSamplesPerWindow, 60);
  }
  {
    // Mutation: delete the 10..14 V band. A textbook relaxation at 9 V is a
    // dead battery or a broken divider, never an OCV.
    ocvw::Windows w;
    feedWindows(w, 9.000f, 9.050f, 9.075f, 120, 66.0f);
    eq("a sub-10 V relaxation is None (band)", (int)w.evaluate(9.075f).method, (int)ocvw::Method::None);
  }

  std::printf("\n-- the windows latch after they close (W2-009) ---------------------\n");
  {
    // ⚠️ millis() WRAPS AT 49.7 DAYS and restedMs wraps with it, so on a bench
    // or float-maintained battery the windows re-accumulated a second lap and
    // the mixed means (12.525/12.50/12.49: k 0.4, fit 12.483) replaced a
    // MEASURED 12-hour reading of 12.45 V. Once the third window has closed,
    // nothing may be added to the windows and the rest clock may not go back.
    ocvw::Windows w;
    feedWindows(w, 12.60f, 12.55f, 12.53f, 120, 70.0f);          // lap 1, falling after a charge
    const ocvw::Result lap1 = w.evaluate(12.53f);
    eq("lap 1 at 70 min is Extrapolated", (int)lap1.method, (int)ocvw::Method::Extrapolated);
    w.add(13u * 3600u * 1000u, 12.45f);                          // 13 h: rested
    const ocvw::Result rested = w.evaluate(12.45f);
    eq("at 13 h the method is TrueRested", (int)rested.method, (int)ocvw::Method::TrueRested);
    near("...at the measured 12.45 V", rested.volts, 12.45f, 1e-4f);
    // Lap 2: the clock has wrapped; restedMs is small again and the terminal
    // sits flat at the true 12.45 V for another 66 minutes.
    feedWindows(w, 12.45f, 12.45f, 12.45f, 120, 66.0f);
    const ocvw::Result lap2 = w.evaluate(12.45f);
    eq("after the wrap the method is STILL TrueRested", (int)lap2.method, (int)ocvw::Method::TrueRested);
    near("...and the voltage is still the measured one", lap2.volts, 12.45f, 1e-4f);
    near("...the windows were not polluted: V0 is lap 1's", lap2.v0, 12.60f, 1e-4f);
    near("...V1 is lap 1's", lap2.v1, 12.55f, 1e-4f);
    near("...V2 is lap 1's", lap2.v2, 12.53f, 1e-4f);
    near("...and the lap-1 fit is still attached", lap2.extrapolated, lap1.volts, 1e-5f);
    ok("the rest clock did not go backwards", lap2.restedMs >= 13u * 3600u * 1000u);
  }
  {
    // The latch must not fire early: at 64 minutes the third window is still
    // open and samples must still land in it.
    ocvw::Windows w;
    feedWindows(w, 12.60f, 12.55f, 12.53f, 120, 64.0f);
    eq("at 64 min nothing is latched and nothing is claimed", (int)w.evaluate(12.53f).method, (int)ocvw::Method::None);
    // 0.41.0: a sample reaches the windows when its 10 s bin closes (RestDespike.h),
    // so each count below lands one sample later than it did, and lands all the same.
    eq("...window 2 holds its 120; the one at 64 min is in the open bin", (int)w.samples2(), 120);
    w.add(64u * 60u * 1000u + 30000u, 12.53f);
    eq("...the one at 64 min counts toward window 2 once 64.5 opens a bin", (int)w.samples2(), 121);
    w.add(65u * 60u * 1000u, 12.53f);                            // closes the windows
    eq("...and a sample at 64.5 min still counts toward window 2", (int)w.samples2(), 122);
    w.add(65u * 60u * 1000u + 1000u, 12.53f);
    eq("...and one at 65 min does not", (int)w.samples2(), 122);
    eq("65 min: Extrapolated", (int)w.evaluate(12.53f).method, (int)ocvw::Method::Extrapolated);
  }

  std::printf("\n-- the shape test, from two REAL rests on 2026-09-25/26 ------------\n");
  // Both of these came off the same battery a few hours apart. The formula
  // accepted both; only the first is a relaxation.
  {
    // 20:14. Falling and DECELERATING: -43.9 mV then -16.2 mV. A real curve.
    const bool good = ocvw::Windows::looksLikeRelaxation(
        12.3151f, 12.2712f, 12.2550f, 12.2455f);
    ok("a genuine decaying rest is accepted", good);

    // 22:45. Falling but ACCELERATING: -1.6 mV then -2.6 mV. By then the
    // battery had rested for hours and was merely being drained by the 80-170
    // mA parasitic load, so the second difference went negative and the fit
    // returned 12.187 V - ABOVE all three windows, which a falling curve
    // cannot do. It passed the old 10..14 V band and OVERWROTE the good one.
    const bool bad = ocvw::Windows::looksLikeRelaxation(
        12.1797f, 12.1781f, 12.1755f, 12.1871f);
    ok("the accelerating near-flat rest is REFUSED", !bad);

    // And what evaluate() does with it instead. RE-PINNED 2026-10-01: settled
    // branch refuses accelerating steps (X-10, 2026-10-01; was published as
    // Extrapolated 12.1755 vs 12-h truth 12.1319). Both steps are inside the
    // 4 mV floor, but -1.6 mV then -2.6 mV is a FALL THAT IS SPEEDING UP - a
    // battery still being drained, not one that has settled - and the value
    // the old settled branch published sat 43.6 mV above the same battery's
    // 12-hour reading the next day. The limit of a flat sequence is the
    // sequence; this sequence was not flat. So: None, and no voltage offered.
    ocvw::Windows w;
    for (int ms = 0; ms <= 66*60*1000; ms += 10*1000) {
      const float m = ms / 60000.0f;
      float v = 12.1797f;
      if (m >= 25 && m < 45) v = 12.1781f;
      else if (m >= 45)      v = 12.1755f;
      w.add((uint32_t)ms, v);
    }
    const ocvw::Result rr = w.evaluate(12.1755f);
    eq("the accelerating near-flat rest publishes NOTHING (was Extrapolated 12.1755)",
       (int)rr.method, (int)ocvw::Method::None);
    isnan_("...and no voltage is offered", rr.volts);
    near("...though the windows themselves are still reported (V2)", rr.v2, 12.1755f, 1e-4f);
  }
  {
    // A GENUINELY flat rest: -0.7 mV then -0.4 mV, same sign, decelerating.
    // This is what the settled branch exists for, and it says so by name:
    // SettledTerminal, a MEASURED terminal voltage at 65 minutes, not a solved
    // asymptote - the app qualifies it below a fit, never above.
    ocvw::Windows w;
    feedWindows(w, 12.1797f, 12.1790f, 12.1786f, 120, 66.0f);
    const ocvw::Result rr = w.evaluate(12.1786f);
    eq("a flat rest is labelled SettledTerminal", (int)rr.method, (int)ocvw::Method::SettledTerminal);
    ok("settled branch is labelled SettledTerminal, not Extrapolated",
       rr.method != ocvw::Method::Extrapolated);
    near("...and reports V2", rr.volts, 12.1786f, 1e-4f);
    eq("SettledTerminal is 3 on the wire", (int)ocvw::Method::SettledTerminal, 3);
  }
  {
    // The 20:14 rest fed through the windows end to end: a real decaying curve
    // must still come out as a FIT, with the fit's own value.
    ocvw::Windows w;
    feedWindows(w, 12.3151f, 12.2712f, 12.2550f, 120, 66.0f);
    const ocvw::Result rr = w.evaluate(12.2550f);
    eq("a genuine decaying rest is Extrapolated", (int)rr.method, (int)ocvw::Method::Extrapolated);
    near("...with the fit's value", rr.volts, est::ocvExtrapolate(12.3151f, 12.2712f, 12.2550f), 1e-3f);
    near("...which is below V2 on a falling curve", rr.volts, 12.2455f, 1e-3f);
  }
  {
    // ⚠️ THE LIVE BOARD'S ONLY ANCHOR, AND IT IS NOW REFUSED. 441d644f733a
    // anchored on 12.6335/12.6325/12.6295: -1.0 mV then -3.0 mV, under the
    // 4 mV floor so the old settled branch published 12.6295. The step
    // TRIPLED - the curve is accelerating away, which no relaxation does. A
    // board may now go longer without an anchor; that is the honest outcome.
    ocvw::Windows w;
    feedWindows(w, 12.6335f, 12.6325f, 12.6295f, 120, 66.0f);
    eq("the live board's accelerating 'settled' anchor is refused",
       (int)w.evaluate(12.6295f).method, (int)ocvw::Method::None);
  }
  {
    // The non-accelerating rule is |d2| <= |d1| + 0.5 mV, both under the floor.
    // Equal steps pass (a linear drift is at least not speeding up); a step
    // that grows by more than the half-millivolt allowance does not.
    ocvw::Windows a, b, c, d;
    feedWindows(a, 12.2000f, 12.1990f, 12.1980f, 120, 66.0f);     // -1.0, -1.0
    eq("equal sub-floor steps: SettledTerminal", (int)a.evaluate(12.198f).method, (int)ocvw::Method::SettledTerminal);
    feedWindows(b, 12.2000f, 12.1990f, 12.1976f, 120, 66.0f);     // -1.0, -1.4 (inside +0.5)
    eq("step grows by 0.4 mV: SettledTerminal", (int)b.evaluate(12.1976f).method, (int)ocvw::Method::SettledTerminal);
    feedWindows(c, 12.2000f, 12.1990f, 12.1970f, 120, 66.0f);     // -1.0, -2.0 (over +0.5)
    eq("step grows by 1.0 mV: None", (int)c.evaluate(12.197f).method, (int)ocvw::Method::None);
    feedWindows(d, 12.2000f, 12.1990f, 12.2000f, 120, 66.0f);     // -1.0, +1.0: a reversal
    eq("sub-floor steps of opposite sign: None", (int)d.evaluate(12.2f).method, (int)ocvw::Method::None);
    // A zero step is either sign - but the growth allowance still applies to
    // it: 0 then -0.3 mV is inside the half-millivolt, 0 then -1.0 mV is not.
    ocvw::Windows e, f;
    feedWindows(e, 12.2000f, 12.2000f, 12.1997f, 120, 66.0f);     // 0, -0.3
    eq("a zero first step counts as either sign: SettledTerminal", (int)e.evaluate(12.1997f).method, (int)ocvw::Method::SettledTerminal);
    feedWindows(f, 12.2000f, 12.2000f, 12.1990f, 120, 66.0f);     // 0, -1.0: grew by more than 0.5
    eq("...but a step growing from 0 to 1 mV is accelerating: None", (int)f.evaluate(12.199f).method, (int)ocvw::Method::None);
  }
  {
    // Direction must not matter: the CDR's own worked example RISES, because
    // it recovers after a discharge rather than settling after a charge.
    const bool rising = ocvw::Windows::looksLikeRelaxation(
        12.2620f, 12.2980f, 12.3085f, 12.3144f);
    ok("the CDR's own rising example is accepted", rising);
  }
  {
    // Noise that happens to be monotonic and decelerating must not qualify.
    const bool noise = ocvw::Windows::looksLikeRelaxation(
        12.2000f, 12.1995f, 12.1993f, 12.1991f);
    ok("sub-millivolt noise is refused", !noise);
    // A fit landing on the wrong side of V2 is refused whatever else holds.
    const bool wrongSide = ocvw::Windows::looksLikeRelaxation(
        12.3151f, 12.2712f, 12.2550f, 12.2600f);
    ok("a fit above V2 on a falling curve is refused", !wrongSide);
  }


  std::printf("\n-- SHARED VECTORS: the 96 real 733a stretches (app ocvStretchVerdicts_733a.json) --\n");
  // IN-SAMPLE REGRESSION PINS on one car, not accuracy evidence. The app's restReadings.boardVerdict must give
  // the same word on every row (app __tests__/ocvStretchVerdicts.test.ts); any disagreement is printed, never
  // absorbed into a tolerance.
  {
    const std::string got = sharedv::sha256Hex(shared::kCanon_ocvStretchVerdicts_733a);
    ok("ocvStretchVerdicts_733a: the canonical text hashes to kSharedSha", got == stretch_::kSharedSha);
    std::map<std::string, int> tally;
    std::map<std::string, int> boardTally;
    int rows = 0, mismatch = 0, methodDisagree = 0, llrDisagree = 0, robustDisagree = 0;
    int boardDisagree = 0, boardLlrDisagree = 0;
    std::vector<long long> undecidable;
    for (const std::string& ln : sharedv::lines(shared::kCanon_ocvStretchVerdicts_733a)) {
      const auto f = sharedv::split(ln, ',');
      if (f[0] != "S") continue;
      ++rows;
      const long long n[3] = {sharedv::num(f[3]), sharedv::num(f[4]), sharedv::num(f[5])};
      const float v0 = meanF(sharedv::num(f[6]), n[0]), v1 = meanF(sharedv::num(f[7]), n[1]), v2 = meanF(sharedv::num(f[8]), n[2]);
      const std::string app = f[9];
      // The real evaluate(): n identical samples per window make the board's mean exactly this float.
      ocvw::Windows w;
      feedWindows(w, v0, v1, v2, (uint32_t)n[0], 66.0f);
      const ocvw::Result r = w.evaluate(v2);
      const std::string fw = fwWord(r.v0, r.v1, r.v2);
      if (r.v0 != v0 || r.v1 != v1 || r.v2 != v2) { fails++; std::printf("   FAIL %s: windows not reproduced\n", f[1].c_str()); }
      if (r.method != methodFor(fw)) { ++methodDisagree; std::printf("   evaluate() and the walk disagree at %s\n", f[1].c_str()); }
      if (r.method == ocvw::Method::SettledTerminal && r.volts != v2) { fails++; std::printf("   FAIL settled is not V2 at %s\n", f[1].c_str()); }
      const F32Judge j = judgeF32(v0, v1, v2, app);
      if (!j.hostIsAModel) { fails++; std::printf("   FAIL %s: this build's ocvExtrapolate is none of the three float32 orders\n", f[1].c_str()); }
      const bool llr = ocvw::Windows::looksLikeRelaxation(v0, v1, v2, est::ocvExtrapolate(v0, v1, v2));
      // THE BOARD'S OWN DECISION (kBoardOrder), on every row, undecidable ones included: it must be the app's.
      const std::string bw = boardWord(v0, v1, v2);
      boardTally[bw]++;
      if (bw != app) { ++boardDisagree; std::printf("   BOARD/APP DISAGREEMENT at %s: board %s, app %s\n", f[1].c_str(), bw.c_str(), app.c_str()); }
      if (ocvw::Windows::looksLikeRelaxation(v0, v1, v2, extModel(v0, v1, v2, kBoardOrder)) != (app == "fitted")) {
        ++boardLlrDisagree; std::printf("   looksLikeRelaxation on the board's fit disagrees at %s\n", f[1].c_str());
      }
      if (j.kind == F32::Undecidable) {
        undecidable.push_back(sharedv::num(f[1]));
        std::printf("   UNDECIDABLE IN FLOAT32 at %s: app %s, board (order 2) %s, this host build %s (host word reported, not asserted)\n",
                    f[1].c_str(), app.c_str(), bw.c_str(), fw.c_str());
        continue;
      }
      if (j.kind == F32::Disagree) { ++robustDisagree; std::printf("   DISAGREEMENT at %s: app %s, firmware %s\n", f[1].c_str(), app.c_str(), j.word.c_str()); }
      if (fw != j.word) { ++mismatch; std::printf("   MISMATCH at %s: this build %s, float32 %s, app %s\n", f[1].c_str(), fw.c_str(), j.word.c_str(), app.c_str()); }
      if (llr != (app == "fitted")) { ++llrDisagree; std::printf("   looksLikeRelaxation disagrees at %s\n", f[1].c_str()); }
      tally[fw]++;
    }
    eq("96 rows", rows, 96);
    eq("rows where this build differs from what float32 must give", mismatch, 0);
    eq("robust app/firmware disagreements (every float32 order differs from the app)", robustDisagree, 0);
    eq("evaluate() vs the named walk disagreements", methodDisagree, 0);
    eq("looksLikeRelaxation(V0,V1,V2, ocvExtrapolate) accepts exactly the fitted ones (decidable rows)", llrDisagree, 0);
    // THE BOARD AGREES WITH THE APP ON ALL 96 (the plan's acceptance), on its own arithmetic (kBoardOrder, pinned
    // against its published 10-07 bit pattern in the next block).
    eq("BOARD (order 2) vs app disagreements, all 96 rows", boardDisagree, 0);
    eq("BOARD looksLikeRelaxation(V0,V1,V2, its own fit) = app fitted, all 96 rows", boardLlrDisagree, 0);
    eq("BOARD fitted (Extrapolated) - the app's 2", boardTally["fitted"], 2);
    eq("BOARD settled (SettledTerminal) - the app's 10", boardTally["settled"], 10);
    // HOST PORTABILITY (found by B2.4, 2026-10-20): ONE real triple the three float32 orders decide differently.
    // 10-02 04:50Z: d1 +17.76 mV, d2 +0.56 mV, so the exact asymptote is V2 + 0.018 mV - inside the ~1 mV
    // rounding of a float32 Aitken. Order 2 (the board) gives V2 + 0.391 mV and fits it, as the app does; order
    // 0 (V2 - 0.026 mV) and order 1 (V2 - 0.399 mV) refuse it as wrong-side, so x86 and Apple-clang HOST builds
    // refuse it. The board does not. This set says which rows a host build cannot stand in for the board on.
    ok("exactly one row undecidable across float32 orders: 1790916617 (10-02 04:50Z)", undecidable.size() == 1 && undecidable[0] == 1790916617LL);
    ok("...and the board's order fits it, as the app does", boardWord(meanF(1512855, 120), meanF(1514986, 120), meanF(1515053, 120)) == "fitted");
    // The tally below is THIS HOST BUILD's, over the 95 rows every order decides alike.
    eq("refused:not-slowing", tally["refused:not-slowing"], 61);
    eq("refused:first-step", tally["refused:first-step"], 12);
    eq("refused:speeding-up", tally["refused:speeding-up"], 8);
    eq("refused:turned", tally["refused:turned"], 3);
    eq("settled (SettledTerminal)", tally["settled"], 10);
    eq("fitted (Extrapolated), the one every order fits", tally["fitted"], 1);
  }

  std::printf("\n-- SHARED VECTORS: the board's 12 readings, 20 refused triples, the drain grid (app ocvWindowVectors.json) --\n");
  {
    const std::string got = sharedv::sha256Hex(shared::kCanon_ocvWindowVectors);
    ok("ocvWindowVectors: the canonical text hashes to kSharedSha", got == windows_::kSharedSha);
    int nb = 0, nr = 0, nd = 0, mismatch = 0, nFitted = 0;
    double vinf = 0, tauS = 0;
    struct D { long long amp, sign, slope, ma, ah; std::string word; };
    std::vector<D> grid;
    for (const std::string& ln : sharedv::lines(shared::kCanon_ocvWindowVectors)) {
      const auto f = sharedv::split(ln, ',');
      if (f[0] == "B") {
        // The board's OWN window means, as the float32 it computed: today's rule on them.
        ++nb;
        const float v0 = sharedv::f32(f[3]), v1 = sharedv::f32(f[4]), v2 = sharedv::f32(f[5]), pub = sharedv::f32(f[6]);
        ocvw::Windows w;
        feedWindows(w, v0, v1, v2, 120, 66.0f);
        const ocvw::Result r = w.evaluate(v2);
        const std::string fw = fwWord(v0, v1, v2);
        const F32Judge j = judgeF32(v0, v1, v2, f[8]);
        if (j.kind != F32::Agree || r.method != methodFor(fw) || fw != f[8]) {
          ++mismatch; std::printf("   MISMATCH board reading %s: firmware %s, app %s\n", f[1].c_str(), fw.c_str(), f[8].c_str());
        }
        if (f[2] == "3" && r.method == ocvw::Method::SettledTerminal && r.volts != pub) {
          fails++; std::printf("   FAIL %s: SettledTerminal is not the published V2\n", f[1].c_str());
        }
        if (boardWord(v0, v1, v2) != f[8]) { ++mismatch; std::printf("   MISMATCH board reading %s: board order %s, app %s\n", f[1].c_str(), boardWord(v0, v1, v2).c_str(), f[8].c_str()); }
        // (The 09-29 reading is also method 1, but under an older rule it published V2 itself; today's rule
        // refuses it, so only the 10-07 reading is a fit the board computed with ocvExtrapolate.)
        if (f[2] == "1" && f[8] == "fitted") {
          ++nFitted;
          // THE BOARD'S ARITHMETIC, PINNED BY ITS OWN OUTPUT. The 10-07 fit the board published (0x414bc305) is
          // order 2 - fused (v0*v2) - v1*v1 - bit for bit, and orders 0 and 1 are not. That is what licenses
          // modelling the board as kBoardOrder above; the 0.34.0 ELF's evaluate() disassembles to the same
          // mul.s / msub.s pair. This host build's own value is printed: it is whatever order the host compiled.
          const float b0 = extModel(v0, v1, v2, 0), b1 = extModel(v0, v1, v2, 1), b2 = extModel(v0, v1, v2, kBoardOrder);
          std::printf("   10-07 fitted reading: published 0x%08x; order 0 0x%08x, order 1 0x%08x, order 2 0x%08x; this host 0x%08x (%.3f mV from published)\n",
                      (unsigned)bitsOf(pub), (unsigned)bitsOf(b0), (unsigned)bitsOf(b1), (unsigned)bitsOf(b2),
                      (unsigned)bitsOf(est::ocvExtrapolate(v0, v1, v2)), std::fabs(est::ocvExtrapolate(v0, v1, v2) - pub) * 1000.0f);
          ok("the board's published 10-07 fit is order 2 bit for bit (0x414bc305)", bitsOf(b2) == bitsOf(pub) && bitsOf(pub) == 0x414bc305u);
          ok("...and neither order 0 (0x414bc8a4) nor order 1 (0x414bc4f6) reproduces it",
             bitsOf(b0) == 0x414bc8a4u && bitsOf(b1) == 0x414bc4f6u);
          if (r.method == ocvw::Method::Extrapolated && !(std::fabs(r.volts - pub) < 0.003f)) {
            fails++; std::printf("   FAIL: this host's fit is more than 3 mV from the published one\n");
          }
        }
      } else if (f[0] == "R") {
        ++nr;
        const float v0 = meanF(sharedv::num(f[5]), sharedv::num(f[2]));
        const float v1 = meanF(sharedv::num(f[6]), sharedv::num(f[3]));
        const float v2 = meanF(sharedv::num(f[7]), sharedv::num(f[4]));
        ocvw::Windows w;
        feedWindows(w, v0, v1, v2, (uint32_t)sharedv::num(f[2]), 66.0f);
        const ocvw::Result r = w.evaluate(v2);
        const std::string fw = fwWord(v0, v1, v2);
        const F32Judge j = judgeF32(v0, v1, v2, f[8]);
        if (j.kind != F32::Agree || r.method != ocvw::Method::None || fw != f[8] || boardWord(v0, v1, v2) != f[8]) {
          ++mismatch; std::printf("   MISMATCH refused %s: firmware %s, app %s\n", f[1].c_str(), fw.c_str(), f[8].c_str());
        }
      } else if (f[0] == "DP") {
        vinf = sharedv::num(f[1]) / 1e6; tauS = (double)sharedv::num(f[2]);
      } else if (f[0] == "D") {
        grid.push_back({sharedv::num(f[1]), sharedv::num(f[2]), sharedv::num(f[3]), sharedv::num(f[4]), sharedv::num(f[5]), f[6]});
      }
    }
    // The drain grid through the real accumulator: one float sample a second, as the board would see it.
    std::map<std::string, std::vector<std::pair<double, bool>>> groups;
    std::vector<std::string> drainUndecidable, drainDisagree, boardDrainDisagree, boardUndecidedFits, boardUndecidedRefusals;
    std::map<std::string, std::vector<std::pair<double, bool>>> boardGroups;
    std::map<std::string, std::vector<std::string>> boardGroupIds;
    for (const D& d : grid) {
      ++nd;
      ocvw::Windows w;
      for (uint32_t t = 0; t <= 3960; ++t) {
        const double v = vinf - (double)d.sign * (d.amp / 1000.0) * std::exp(-(double)t / tauS)
                       - (d.slope / 10.0 / 1000.0) * 100.0 * ((d.ma / 1000.0) * t / 3600.0) / (double)d.ah;
        w.add(t * 1000u, (float)v);
      }
      const ocvw::Result r = w.evaluate(NAN);
      const std::string fw = fwWord(r.v0, r.v1, r.v2);
      const F32Judge j = judgeF32(r.v0, r.v1, r.v2, d.word);
      char key[64];
      std::snprintf(key, sizeof key, "%lld/%lld/%lld", d.amp, d.sign, d.slope);
      char pt[96];
      std::snprintf(pt, sizeof pt, "%s/%lld/%lld", key, d.ma, d.ah);
      if (r.method != methodFor(fw) || !j.hostIsAModel) { ++mismatch; std::printf("   FAIL drain %s: evaluate() / model check\n", pt); }
      const std::string bw = boardWord(r.v0, r.v1, r.v2);
      if (bw != d.word) { boardDrainDisagree.push_back(pt); std::printf("   BOARD/APP DISAGREEMENT drain %s: board %s, app %s\n", pt, bw.c_str(), d.word.c_str()); }
      boardGroups[key].push_back({(double)d.ma / (double)d.ah, bw.compare(0, 7, "refused") == 0});
      boardGroupIds[key].push_back(pt);
      if (j.kind == F32::Undecidable) {
        drainUndecidable.push_back(pt);
        (bw == "fitted" ? boardUndecidedFits : boardUndecidedRefusals).push_back(pt + std::string(" ") + bw);
        std::printf("   UNDECIDABLE IN FLOAT32 drain %s: app %s, board (order 2) %s, this host build %s\n", pt, d.word.c_str(), bw.c_str(), fw.c_str());
        continue;
      }
      if (j.kind == F32::Disagree) {
        drainDisagree.push_back(pt);
        std::printf("   DISAGREEMENT drain %s: app %s, firmware %s\n", pt, d.word.c_str(), j.word.c_str());
      }
      if (fw != j.word) { ++mismatch; std::printf("   MISMATCH drain %s: this build %s, float32 %s\n", pt, fw.c_str(), j.word.c_str()); }
      groups[key].push_back({(double)d.ma / (double)d.ah, r.method == ocvw::Method::None});
    }
    std::vector<std::string> monotoneViolations;
    for (auto& g : groups) {
      std::stable_sort(g.second.begin(), g.second.end(), [](const std::pair<double, bool>& a, const std::pair<double, bool>& b) { return a.first < b.first; });
      bool refusedYet = false;
      for (const auto& p : g.second) {
        if (refusedYet && !p.second) monotoneViolations.push_back(g.first);
        refusedYet = refusedYet || p.second;
      }
    }
    for (const auto& v : monotoneViolations) std::printf("   PROPERTY VIOLATED (float32) in group %s\n", v.c_str());
    // The same property on the BOARD's decisions (every point, kBoardOrder).
    std::vector<std::string> boardViolations;
    for (auto& g : boardGroups) {
      std::vector<size_t> idx(g.second.size());
      for (size_t i = 0; i < idx.size(); ++i) idx[i] = i;
      std::stable_sort(idx.begin(), idx.end(), [&](size_t a, size_t b) { return g.second[a].first < g.second[b].first; });
      bool refusedYet = false;
      for (size_t i : idx) {
        if (refusedYet && !g.second[i].second) boardViolations.push_back(boardGroupIds[g.first][i]);
        refusedYet = refusedYet || g.second[i].second;
      }
    }
    for (const auto& v : boardViolations) std::printf("   PROPERTY VIOLATED (board order) at %s\n", v.c_str());
    eq("12 board readings", nb, 12);
    eq("20 refused real triples", nr, 20);
    eq("144 drain-grid points", nd, 144);
    eq("board readings and refused triples: all decidable, all agree (board order too); drain: this build = float32", mismatch, 0);
    eq("the 10-07 fitted reading was checked against the board's order", nFitted, 1);
    // FOUND BY B2.4: the synthetic drain grid puts fits within ~1 mV of V2 (k small at A = 0.03 V), where the
    // float32 fit cannot decide the wrong-side test. 8 points are undecidable; on 2 every float32 order refuses
    // what the double accepts; and in group A 30 mV rising 7.6 mV/% that makes the firmware refuse at
    // I/Ah 0.003 and fit again at 0.006 - the PROPERTY holds in the app (exact) and fails in float32.
    // Pinned as found (platform-independent sets), reported in the B2.4 notes, not loosened or hidden.
    eq("drain points undecidable in float32", (int)drainUndecidable.size(), 8);
    ok("drain points every float32 order refuses and the app fits: 30/1/76/300/100 and 30/1/105/300/50",
       drainDisagree.size() == 2 && drainDisagree[0] == "30/1/76/300/100" && drainDisagree[1] == "30/1/105/300/50");
    ok("PROPERTY in float32 (decidable points): violated once, in group 30/1/76 only",
       monotoneViolations.size() == 1 && monotoneViolations[0] == "30/1/76");
    // ON THE BOARD'S ORDER the 8 host-undecidable points are decided: 5 fitted (as the app) and 3 refused
    // wrong-side (fit 0.18-0.95 mV below V2 on a rising curve whose double fit is 0.0002-1.04 mV above it). With
    // the 2 every order refuses, the board refuses 5 synthetic drain points the app fits - all on the rising
    // A = 30 mV shape, all in the safe direction (refuse, never publish) - and the more-drain-only-refuses
    // property fails on the board in groups 30/1/76 and 30/1/105. SYNTHETIC: no real triple is involved (the 96
    // agree, above). Pinned as found; whether to compute the fit in a stable form is in the B2.4 notes.
    auto joined = [](const std::vector<std::string>& v) { std::string s; for (const auto& x : v) s += x + ";"; return s; };
    ok("BOARD on the 8 host-undecidable points: fits 5",
       joined(boardUndecidedFits) == "30/1/76/100/50 fitted;30/1/105/50/100 fitted;30/1/105/300/100 fitted;10/-1/76/300/50 fitted;10/-1/105/100/35 fitted;");
    ok("BOARD on the 8 host-undecidable points: refuses 3 as wrong-side",
       joined(boardUndecidedRefusals) == "30/1/76/300/35 refused:wrong-side;30/1/105/50/35 refused:wrong-side;30/1/105/300/35 refused:wrong-side;");
    ok("BOARD vs app on the drain grid: 5 refused where the app fits, nothing published that the app refuses",
       joined(boardDrainDisagree) == "30/1/76/300/35;30/1/76/300/100;30/1/105/50/35;30/1/105/300/35;30/1/105/300/50;");
    ok("PROPERTY on the board's order: violated at 30/1/76/300/50, 30/1/105/100/50, 30/1/105/100/35, 30/1/105/300/100",
       joined(boardViolations) == "30/1/105/100/50;30/1/105/100/35;30/1/105/300/100;30/1/76/300/50;");
  }

  std::printf("\n-- 0.41.0: the 12-hour projection from 2-10 h of rest ----------------\n");
  {
    ok("horizon 0 is the CDR's windows: settle 5 min, width 20 min",
       ocvw::horizonSettleMs(ocvw::kHorizonEndMs[0]) == ocvw::kSettleMs && ocvw::horizonWidthMs(ocvw::kHorizonEndMs[0]) == 20u * 60000u);
    ok("horizons 65 min, 2, 4, 6, 8, 10 h, in order",
       ocvw::kHorizonEndMs[1] == 7200000u && ocvw::kHorizonEndMs[2] == 14400000u && ocvw::kHorizonEndMs[3] == 21600000u
       && ocvw::kHorizonEndMs[4] == 28800000u && ocvw::kHorizonEndMs[5] == 36000000u);
    ok("Projected12h is 4 on the wire", (int)ocvw::Method::Projected12h == 4);
  }
  // A whole rest, one sample every 5 s, evaluated as main.cpp does: each new
  // (method, horizon) is one published reading.
  struct Pub { ocvw::Method m; uint8_t h; float v, u; uint32_t ms; };
  auto rest = [](double (*curve)(double), double hours, ocvw::Windows& w) {
    std::vector<Pub> pubs;
    ocvw::Method lm = ocvw::Method::None; uint8_t lh = 0;
    for (uint32_t ms = 0; ms <= (uint32_t)(hours * 3600000.0); ms += 5000) {
      const float v = (float)curve(ms / 3600000.0);
      w.add(ms, v);
      const ocvw::Result r = w.evaluate(v);
      if (r.method != ocvw::Method::None && (r.method != lm || r.horizon != lh)) {
        pubs.push_back({r.method, r.horizon, r.volts, r.uncertainty, ms});
        lm = r.method; lh = r.horizon;
      }
    }
    return pubs;
  };
  {
    // A single exponential (tau 3 h, 120 mV to go): the window means ARE geometric, so
    // every horizon must land on V(12 h) - to within the window-averaging of the transient.
    auto expo = [](double h) { return 12.55 + 0.120 * std::exp(-h / 3.0); };
    ocvw::Windows w;
    const auto pubs = rest(expo, 12.2, w);
    const float truth = (float)expo(12.0);
    int proj = 0; bool narrows = true, near12 = true, covers = true; float lastU = 1.0f;
    for (const Pub& p : pubs) {
      if (p.m != ocvw::Method::Projected12h) continue;
      ++proj;
      near12 = near12 && std::fabs(p.v - truth) < 0.0015f;
      covers = covers && std::fabs(p.v - truth) <= p.u;
      narrows = narrows && p.u < lastU && p.u >= ocvw::kProjFloorV;
      lastU = p.u;
      std::printf("   horizon %u (%5.2f h): %.4f V  +/- %.1f mV   error %+.2f mV\n", p.h, p.ms / 3600000.0, p.v, p.u * 1000, (p.v - truth) * 1000);
    }
    eq("exponential rest: a projection at each of the 5 horizons", proj, 5);
    ok("...each within 1.5 mV of V(12 h)", near12);
    ok("...each inside its own stated uncertainty", covers);
    ok("...and the uncertainty narrows horizon by horizon, never under the floor", narrows);
    ok("...ending with the measured 12-hour reading", !pubs.empty() && pubs.back().m == ocvw::Method::TrueRested);
    const ocvw::Result r12 = w.evaluate(truth);
    near("...which still carries the 65-minute windows (V0)", r12.v0, w.windowMean(0, 0), 1e-6f);
    eq("...and horizon 0", (int)r12.horizon, 0);
  }
  {
    // The parasitic drain alone: 2 mV/h, a straight line. k = 1, the k -> 1 end of the
    // model: the projection continues the line, exactly.
    auto drain = [](double h) { return 12.60 - 0.002 * h; };
    ocvw::Windows w;
    const auto pubs = rest(drain, 10.5, w);
    float last = NAN; int proj = 0;
    for (const Pub& p : pubs) if (p.m == ocvw::Method::Projected12h) { ++proj; last = p.v; }
    eq("a linear drain: projected at every horizon", proj, 5);
    near("...to the line's own value at 12 h", last, 12.60f - 0.024f, 0.0002f);
    ok("...and the 65-minute result before it is SettledTerminal (sub-floor, equal steps)",
       !pubs.empty() && pubs.front().m == ocvw::Method::SettledTerminal);
  }
  {
    // Steps that GROW (k 1.3): accelerating, not a relaxation. Never projected; what
    // the 65-minute rules say is left standing.
    auto accel = [](double h) { return 12.60 - 0.004 * std::exp(h / 3.8); };
    ocvw::Windows w;
    const auto pubs = rest(accel, 10.5, w);
    bool none = true;
    for (const Pub& p : pubs) none = none && p.m != ocvw::Method::Projected12h;
    ok("accelerating steps (k > 1): no projection at any horizon", none);
    float p, u;
    ok("...project() refuses horizon 5 itself", !w.project(5, &p, &u));
  }
  {
    // A curve that turns (falls, then rises): non-monotonic windows are refused.
    auto turn = [](double h) { return 12.60 + 0.010 * (h - 5.0) * (h - 5.0) / 25.0; };
    ocvw::Windows w;
    rest(turn, 10.5, w);
    float p, u;
    ok("a curve that turns inside the windows: refused", !w.project(5, &p, &u));
    ok("project(0, ...) is never a projection (horizon 0 is the CDR fit)", !w.project(0, &p, &u));
  }
  {
    // A projection is not offered before its third window has closed.
    auto expo = [](double h) { return 12.55 + 0.120 * std::exp(-h / 3.0); };
    ocvw::Windows w;
    for (uint32_t ms = 0; ms < 4u * 3600000u - 60000u; ms += 5000) w.add(ms, (float)expo(ms / 3600000.0));
    float p, u;
    ok("at 3 h 59 min the 4 h horizon is not complete", !w.horizonComplete(2) && !w.project(2, &p, &u));
    eq("...and evaluate() offers the 2 h one", (int)w.evaluate(NAN).horizon, 1);
  }

  std::printf("\n%s  (%d failure%s)\n", fails ? "FAILED" : "all vectors pass",
              fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
