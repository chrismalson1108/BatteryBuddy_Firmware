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

    // And what evaluate() does with it instead: both steps are inside the
    // noise floor, so the battery is SETTLED and V2 is the answer. 12.1755,
    // not the impossible 12.1871 - and much closer to the 12.147 the terminal
    // actually read a few hours later.
    ocvw::Windows w;
    for (int ms = 0; ms <= 66*60*1000; ms += 10*1000) {
      const float m = ms / 60000.0f;
      float v = 12.1797f;
      if (m >= 25 && m < 45) v = 12.1781f;
      else if (m >= 45)      v = 12.1755f;
      w.add((uint32_t)ms, v);
    }
    const ocvw::Result rr = w.evaluate(12.1755f);
    near("a settled rest reports V2, not an impossible fit", rr.volts, 12.1755f, 1e-3f);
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
