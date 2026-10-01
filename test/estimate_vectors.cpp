// Runs the Critical Design Review's OWN worked examples through Estimate.h.
//
// Builds and runs on the host, so the maths is checkable without a board:
//   c++ -std=c++17 -O1 -Wall -o /tmp/estv test/estimate_vectors.cpp && /tmp/estv

#include "../src/Estimate.h"
#include <cstdio>
#include <cmath>
#include <initializer_list>

static int fails = 0;
static void near(const char* what, float got, float want, float tol) {
  const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%-52s got %10.4f  want %10.4f  %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static void isnanv(const char* what, float got) {
  const bool ok = !std::isfinite(got);
  if (!ok) fails++;
  std::printf("%-52s got %10.4f  want        nan  %s\n", what, got, ok ? "ok" : "FAIL");
}
static void boolv(const char* what, bool got, bool want) {
  if (got != want) fails++;
  std::printf("%-52s got %10s  want %10s  %s\n", what, got ? "true" : "false",
              want ? "true" : "false", got == want ? "ok" : "FAIL");
}

int main() {
  using namespace est;

  std::puts("-- CDR worked example: 600 CCA --");
  near("C_Ah = CCA/10", ahFromCca(600), 60.0f, 1e-3f);
  near("K_25 amp-seconds per 1% SOC", k25FromCca(600), 2160.0f, 1e-2f);

  std::puts("\n-- OCV extrapolation (CDR slide figures) --");
  // The slide's own run: predicted 12.3144 V against a true rested 12.3514 V,
  // an absolute error of 37.0 mV = 0.300%.
  const float v0 = 12.2620f, v1 = 12.2980f, v2 = 12.3085f;
  const float ocv = ocvExtrapolate(v0, v1, v2);
  near("V_OCV from V0/V1/V2", ocv, 12.3144f, 0.01f);
  near("error vs true rested 12.3514 V (mV)", std::fabs(ocv - 12.3514f) * 1000.0f, 37.0f, 12.0f);
  near("a flat curve returns V2, not a divide-by-zero",
       ocvExtrapolate(12.60f, 12.60f, 12.60f), 12.60f, 1e-4f);

  std::puts("\n-- OCV -> SOC --");
  // RE-PINNED 2026-10-01: curve changed to the fact-checked BCI table, D1
  // 2026-10-01 (cross:X-01). These three used to assert the CDR's 11.82-12.80 V
  // line through socFromOcv(); that line now lives in socFromOcvCdrLine()
  // below, where the same three assertions survive verbatim. The full BCI
  // table is pinned to the app's shared rows in test/ocvsoc_vectors.cpp.
  near("11.89 V is empty (BCI)",   socFromOcv(11.89f), 0.0f, 0.2f);
  near("12.65 V is full (BCI)",    socFromOcv(12.65f), 100.0f, 0.2f);
  near("12.24 V mid-scale (BCI)",  socFromOcv(12.24f), 50.0f, 1.0f);
  // The one-argument form is the Flooded table at 25 C, nothing more.
  near("socFromOcv(v) == socFromOcv(v, Flooded, 25 C)",
       socFromOcv(12.31f), socFromOcv(12.31f, 0, 25.0f), 1e-6f);

  std::puts("\n-- OCV -> SOC, the CDR line: SUPERSEDED, comparison only --");
  near("CDR line: 11.82 V is empty", socFromOcvCdrLine(11.82f), 0.0f, 0.2f);
  near("CDR line: 12.80 V is full",  socFromOcvCdrLine(12.80f), 100.0f, 0.2f);
  near("CDR line: 12.31 V mid-scale", socFromOcvCdrLine(12.31f), 50.0f, 1.0f);
  // Where the two curves disagree most: mid-scale the BCI table reads 12.31 V
  // as 58 %, the line as 50 %. The line was never sourced to a 12 V table.
  near("12.31 V on the BCI table is 58 %, not 50", socFromOcv(12.31f), 58.33f, 0.1f);

  std::puts("\n-- R0 temperature normalisation (CDR gains) --");
  near("-20 C gain", tempFactor(-20.0f), 1.55f, 1e-4f);
  near("  0 C gain", tempFactor(0.0f),   1.20f, 1e-4f);
  near(" 25 C gain", tempFactor(25.0f),  1.00f, 1e-4f);
  near(" 60 C gain", tempFactor(60.0f),  0.95f, 1e-4f);
  // A cold reading must normalise DOWNWARD or winter condemns a good battery.
  near("9 mOhm measured at -20 C -> 25 C",
       normaliseR0(0.009f, -20.0f) * 1000.0f, 5.806f, 0.01f);

  std::puts("\n-- SOH --");
  const float rNew600 = rNewFromCca(600.0f);
  near("R_new for 600 CCA (mOhm)", rNew600 * 1000.0f, 9.0f, 0.01f);
  near("a brand new battery reads 100%", sohFromR0(rNew600, rNew600), 100.0f, 1e-3f);
  near("CDR: SOH = 0 when R0 is twice R_new", sohFromR0(2.0f * rNew600, rNew600), 0.0f, 1e-3f);
  near("50% worn", sohFromR0(1.5f * rNew600, rNew600), 50.0f, 1e-3f);

  // The round trip that proves R_new is self-consistent with the firmware:
  // Sampler.cpp derives cca_est = (v_rest - 7.2) / r_int. Feed that CCA back
  // in and a new battery must come out at exactly 100% SOH.
  const float rInt = 0.009f, vRest = 12.6f;
  const float ccaEst = (vRest - 7.2f) / rInt;
  near("cca_est round trip -> SOH 100", sohFromR0(rInt, rNewFromCca(ccaEst)), 100.0f, 0.5f);

  std::puts("\n-- R0 smoothing --");
  near("first reading seeds itself", smoothR0(0.009f, NAN), 0.009f, 1e-6f);
  near("0.25 new + 0.75 last", smoothR0(0.012f, 0.008f), 0.009f, 1e-6f);

  std::puts("\n-- predictive start --");
  boolv("healthy battery at 25 C starts", willStart(12.6f, 0.009f, 25.0f, 300.0f, 9.6f), true);
  boolv("same battery at -20 C does not", willStart(12.6f, 0.009f, -20.0f, 300.0f, 9.6f), false);

  std::puts("\n-- end of life --");
  near("dR0 per day", dR0PerDay(0.0100f, 0.0090f, 30.0f * 86400.0f) * 1e6f, 33.333f, 0.01f);
  const float slope = dR0PerDay(0.0100f, 0.0090f, 30.0f * 86400.0f);
  near("days until SOH 0", daysToEol(0.0100f, rNew600, slope), 240.0f, 1.0f);
  isnanv("a battery that is not degrading has no ETA", daysToEol(0.0100f, rNew600, 0.0f));
  isnanv("an improving trend has no ETA", daysToEol(0.0100f, rNew600, -1e-6f));

  std::puts("\n-- R_new: the two methods, on the same battery --");
  // Not a matter of taste, and decidable without a reference battery: a battery
  // whose measured resistance is exactly what a healthy one of its rating
  // should show MUST read 100% SOH. That is the definition of the scale.
  //
  // The slide's 2160/CCA is unusable under EITHER reading of its units, which
  // is the strongest evidence it is the coulomb constant pasted by mistake:
  //   as ohms       -> 3.6 Ohm  for 600 CCA, ~400x too big  -> SOH ~ +200%
  //   as milliohms  -> 3.6 mOhm for 600 CCA, 2.5x too small -> SOH ~ -50%
  for (float cca : {400.0f, 600.0f, 800.0f}) {
    const float rHealthy = 5.4f / cca;                 // a genuinely new battery
    const float sohEndpoint = sohFromR0(rHealthy, rNewFromCca(cca, RNewMethod::CcaEndpoint));
    const float rSlideOhm   = rNewCdrSlide(cca);       // taken literally, in ohms
    const float rSlideMilli = rSlideOhm / 1000.0f;     // charitable reading
    const float sohSlideOhm   = 100.0f - ((rHealthy - rSlideOhm)   / rSlideOhm)   * 100.0f;
    const float sohSlideMilli = 100.0f - ((rHealthy - rSlideMilli) / rSlideMilli) * 100.0f;
    std::printf("  %4.0f CCA new battery:  endpoint %6.1f%%   slide-as-ohm %7.1f%%   slide-as-mOhm %7.1f%%\n",
                cca, sohEndpoint, sohSlideOhm, sohSlideMilli);
    if (std::fabs(sohEndpoint - 100.0f) > 0.5f) { fails++; std::puts("    FAIL: endpoint method"); }
    // Neither reading of the slide may land near the correct 100%.
    if (std::fabs(sohSlideOhm - 100.0f) < 25.0f || std::fabs(sohSlideMilli - 100.0f) < 25.0f) {
      fails++; std::puts("    FAIL: a slide reading came out plausible - re-examine the constant");
    }
  }
  std::puts("  -> endpoint is self-consistent; the slide constant is wrong under both unit readings.");

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
