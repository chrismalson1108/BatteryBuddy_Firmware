// The CDR's OCV method, against its own recovery curve.
//
//   c++ -std=c++17 -O1 -Wall -o /tmp/ocv test/ocvwindows_vectors.cpp && /tmp/ocv

#include "../src/OcvWindows.h"
#include <cstdio>
#include <cmath>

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
  for (uint32_t i = 0; i < perWindow; i++) {
    const uint32_t off = (uint32_t)((uint64_t)span * i / perWindow);
    w.add(ocvw::kSettleMs + off, v0);
    w.add(ocvw::kW0EndMs  + off, v1);
    w.add(ocvw::kW1EndMs  + off, v2);
  }
  w.add((uint32_t)(endMinutes * 60000.0f), v2);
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
    eq("...window 2 holds its 120 plus the one at 64 min", (int)w.samples2(), 121);
    w.add(64u * 60u * 1000u + 30000u, 12.53f);
    eq("...a sample at 64.5 min still counts toward window 2", (int)w.samples2(), 122);
    w.add(65u * 60u * 1000u, 12.53f);                            // closes the windows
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

  std::printf("\n%s  (%d failure%s)\n", fails ? "FAILED" : "all vectors pass",
              fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
