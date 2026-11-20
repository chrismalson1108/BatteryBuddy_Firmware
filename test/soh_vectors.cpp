// State of health: one formula, one R_new, on both sides - and a gate that
// fails closed.
//   c++ -std=c++17 -O1 -Wall -o /tmp/sohv test/soh_vectors.cpp && /tmp/sohv
//
// ⚠️ 0.40.0 REDEFINED SOH (Chris, req #13, 2026-10-27): LINEAR in resistance,
// SOH = clamp(100 * (2 - R25 / R_new), 0, 100) - 100 % new, 0 % at twice R_new.
// Until 0.39 these rows were copied verbatim from the app's
// __tests__/fixtures/sohVectors.json (cross:X-02, D3: the ratio form
// R_new / R25). The app's fixture and sohEstimation.ts now hold these same
// linear rows (scripts/check_shared_vectors.py --app). R_new is the same 2.268/CCA
// rule of thumb on both sides, until a swapped battery learns its own.

#include "../src/Estimate.h"
#include <cstdio>
#include <cmath>
#include <string>

static int fails = 0;
static void near(const char* what, float got, float want, float tol) {
  const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%-62s got %9.4f  want %9.4f  %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static void isnanv(const char* what, float got) {
  const bool ok = !std::isfinite(got);
  if (!ok) fails++;
  std::printf("%-62s got %9.4f  want       nan  %s\n", what, got, ok ? "ok" : "FAIL");
}
static void okv(const char* what, bool ok) {
  if (!ok) fails++;
  std::printf("%-62s %s\n", what, ok ? "ok" : "FAIL");
}
static void gate(const char* what, est::SohGate got, est::SohGate want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-62s got %-9s want %-9s %s\n", what, est::sohGateName(got),
              est::sohGateName(want), ok ? "ok" : "FAIL");
}

// The rejecting crank flags, as CrankRecord.h numbers them. Estimate.h must not
// include Sampler.h (Arduino), so it carries its own copy and main.cpp
// static_asserts the two agree (B07).
static const uint16_t kCurrentClipped = 1u << 0, kRestUncertain = 1u << 3,
                      kNoStart = 1u << 4, kSamplesLost = 1u << 6;
static const uint16_t kTempValid = 1u << 2, kWaveformStored = 1u << 1;

/** Shorthand: soh in percent from a 25 C resistance in milliohms. */
static float sohPct(float r25mOhm, float cca) {
  return est::sohRatioPct(r25mOhm / 1000.0f, est::rNewRuleOfThumb(cca));
}

int main() {
  using namespace est;

  std::puts("-- the constants the app mirrors --");
  near("CCA derate 0.42", kCcaDerate, 0.42f, 1e-7f);
  near("replace below 0.65", kSohReplaceBelow, 0.65f, 1e-7f);
  near("R_new(600) = 2.268/600 = 3.780 mOhm", rNewRuleOfThumb(600.0f) * 1000.0f, 3.780f, 1e-3f);
  near("R_new(625) = 3.6288 mOhm", rNewRuleOfThumb(625.0f) * 1000.0f, 3.6288f, 1e-3f);
  near("...which is (12.6 - 7.2) * 0.42 / CCA", rNewRuleOfThumb(600.0f),
       (12.6f - 7.2f) * kCcaDerate / 600.0f, 1e-9f);
  isnanv("R_new of an uncommissioned (0 CCA) battery is NaN", rNewRuleOfThumb(0.0f));

  std::puts("\n-- the golden rows, linear form (r25 mOhm, cca -> %) --");
  // R_new(600) = 3.780 mOhm, R_new(625) = 3.6288 mOhm, R_new(500) = 4.536 mOhm.
  near("(3.78, 600) -> 100.0: R25 == R_new, a new battery", sohPct(3.78f, 600.0f), 100.0f, 0.05f);
  near("(3.6288, 625) -> 100.0: R25 == R_new", sohPct(3.6288f, 625.0f), 100.0f, 0.05f);
  near("(5.67, 600) -> 50.0: R25 == 1.5 R_new", sohPct(5.67f, 600.0f), 50.0f, 0.05f);
  near("(5.4432, 625) -> 50.0: R25 == 1.5 R_new", sohPct(5.4432f, 625.0f), 50.0f, 0.05f);
  near("(7.56, 600) -> 0.0: R25 == 2 R_new", sohPct(7.56f, 600.0f), 0.0f, 0.05f);
  near("(7.2576, 625) -> 0.0: R25 == 2 R_new", sohPct(7.2576f, 625.0f), 0.0f, 0.05f);
  near("(5.0, 600) -> 67.72", sohPct(5.0f, 600.0f), 67.72f, 0.05f);
  near("(5.163, 625) -> 57.72: Lukesmobile's live median (D3 said 70.3)", sohPct(5.163f, 625.0f), 57.72f, 0.05f);
  near("(4.9, 625) -> 64.97", sohPct(4.9f, 625.0f), 64.97f, 0.05f);
  near("(10, 500) -> 0: beyond 2 R_new is clamped, not negative", sohPct(10.0f, 500.0f), 0.0f, 1e-6f);
  near("(30, 600) -> 0: far beyond, still 0", sohPct(30.0f, 600.0f), 0.0f, 1e-6f);
  near("a battery better than new is clamped to 100", sohPct(2.0f, 600.0f), 100.0f, 1e-4f);
  {
    // Linear between the ends, and monotonic: 1 % of R_new is 1 point of SOH.
    const float rn = rNewRuleOfThumb(600.0f);
    float prev = 101.0f; bool mono = true, lin = true;
    for (int i = 0; i <= 120; i++) {
      const float k = 0.9f + i * 0.01f;            // R25 = 0.90 .. 2.10 R_new
      const float soh = sohRatioPct(k * rn, rn);
      if (!(soh <= prev)) mono = false;
      const float want = k <= 1.0f ? 100.0f : (k >= 2.0f ? 0.0f : 100.0f * (2.0f - k));
      if (std::fabs(soh - want) > 0.01f) lin = false;
      prev = soh;
    }
    near("0.90..2.10 R_new: non-increasing in R25 (1 = yes)", mono ? 1.0f : 0.0f, 1.0f, 0.0f);
    near("...and exactly 100 * (2 - k), clamped (1 = yes)", lin ? 1.0f : 0.0f, 1.0f, 0.0f);
    // The published form IS the CDR's sohFromR0 arithmetic, given the same R_new.
    near("sohRatioPct == sohFromR0 at 1.3 R_new", sohRatioPct(1.3f * rn, rn), sohFromR0(1.3f * rn, rn), 1e-3f);
  }
  isnanv("no resistance, no health", sohRatioPct(NAN, rNewRuleOfThumb(600.0f)));
  isnanv("zero resistance, no health", sohRatioPct(0.0f, rNewRuleOfThumb(600.0f)));
  isnanv("no R_new, no health", sohRatioPct(0.005f, NAN));

  std::puts("\n-- CDR formula, comparison only --");
  // ⚠️ THE DOCUMENTED DEFECT, PINNED SO IT IS NOT RE-ADOPTED. The CDR's
  // 100 - (R0 - R_new)/R_new * 100 against the 5.4/CCA endpoint saturates: a
  // 5.0 mOhm battery against a 9.0 mOhm R_new comes out at 144 % and clamps to
  // 100, so every real battery on the fleet read "new".
  near("soh_cdr(5.0 mOhm, 9.0 mOhm) = 100 (saturation)", sohFromR0(0.005f, 0.009f), 100.0f, 1e-4f);
  // The slide's "2160 / CCA" taken as 2.160/CCA ohms (unit bug fixed, see the
  // note in Estimate.h): 3.6 mOhm for 600 CCA. Kept for comparison on real
  // data; not the published R_new.
  near("rNewCdrSlide(600) = 2.160/600 = 3.6 mOhm", rNewCdrSlide(600.0f) * 1000.0f, 3.6f, 1e-4f);

  std::puts("\n-- the SOH gate fails CLOSED, first failing reason wins --");
  // A crank that passes everything: 5 mOhm, clean flags, 22 C, 12.60 V rest
  // (Flooded: 93 % at 22 C), 625 CCA.
  const float R = 0.005f, T = 22.0f, V = 12.60f, CCA = 625.0f;
  const uint16_t clean = kTempValid | kWaveformStored;
  gate("a clean crank is admitted", sohGate(R, clean, true, T, V, 0, CCA), SohGate::Ok);
  gate("NaN resistance", sohGate(NAN, clean, true, T, V, 0, CCA), SohGate::NoRint);
  gate("zero resistance", sohGate(0.0f, clean, true, T, V, 0, CCA), SohGate::NoRint);
  gate("negative resistance", sohGate(-0.001f, clean, true, T, V, 0, CCA), SohGate::NoRint);
  gate("REST_UNCERTAIN refuses", sohGate(R, clean | kRestUncertain, true, T, V, 0, CCA), SohGate::BadFlags);
  gate("NO_START refuses", sohGate(R, clean | kNoStart, true, T, V, 0, CCA), SohGate::BadFlags);
  gate("CURRENT_CLIPPED refuses", sohGate(R, clean | kCurrentClipped, true, T, V, 0, CCA), SohGate::BadFlags);
  // ⚠️ 0.44.0: ADMITTED, AS THE APP HAS SINCE JS BUILD 45 (Estimate.h has the evidence). Refusing it meant no real
  // crank ever reached SOH or the Rin baseline: every crank since capture rev 2 carries the flag.
  gate("SAMPLES_LOST alone is admitted", sohGate(R, clean | kSamplesLost, true, T, V, 0, CCA), SohGate::Ok);
  // Real records, Luke v2.2 (device 1c8f5733cfae), firmware 0.39.0, 625 CCA: what the gate does with them now.
  gate("real crank #10, flags 0x5446 (lost class 5) is admitted", sohGate(0.005203f, 0x5446, true, 50.44f, 12.648f, 0, 625.0f), SohGate::Ok);
  gate("real crank #8, flags 0x54C6 (lost class 5, rested 8 h) is admitted", sohGate(0.005519f, 0x54C6, true, 30.44f, 12.648f, 0, 625.0f), SohGate::Ok);
  gate("real crank #3, flags 0x544E: its REST_UNCERTAIN still refuses it", sohGate(0.006663f, 0x544E, true, 31.88f, 12.648f, 0, 625.0f), SohGate::BadFlags);
  gate("WAVEFORM_STORED alone is not a rejection", sohGate(R, kTempValid | kWaveformStored, true, T, V, 0, CCA), SohGate::Ok);
  near("kSohRejectCflags is exactly those three bits", kSohRejectCflags,
       kCurrentClipped | kRestUncertain | kNoStart, 0.0f);
  // ⚠️ NO TEMPERATURE IS A REFUSAL, NEVER 25 C. The old gate substituted 25 C
  // when the sensor was absent, so a cold crank normalised as if warm and the
  // resistance rise of a sound battery in January was published as wear.
  gate("no temperature refuses, even at a plausible value", sohGate(R, clean, false, T, V, 0, CCA), SohGate::NoTemp);
  gate("0 C is cold (boundary)", sohGate(R, clean, true, 0.0f, V, 0, CCA), SohGate::Cold);
  gate("-5 C is cold", sohGate(R, clean, true, -5.0f, V, 0, CCA), SohGate::Cold);
  gate("0.5 C is admitted", sohGate(R, clean, true, 0.5f, V, 0, CCA), SohGate::Ok);
  gate("rest below 11.0 V refuses", sohGate(R, clean, true, T, 10.9f, 0, CCA), SohGate::LowRest);
  // The 70 % SOC gate on the crank's OWN rest voltage and temperature, through
  // the same curve the app uses. These two are rows from ocvsoc_vectors.
  gate("12.43 V at 36.1 C is 70.9 % -> admitted", sohGate(R, clean, true, 36.1f, 12.43f, 0, CCA), SohGate::Ok);
  gate("12.40 V at 25 C is 69.0 % -> LowSoc", sohGate(R, clean, true, 25.0f, 12.40f, 0, CCA), SohGate::LowSoc);
  // 12.408 V IS the 70 % point and lands on either side of it in float, so the
  // boundary is pinned a tenth of a millivolt below: 69.99 % must be refused.
  gate("12.4079 V at 25 C is 69.99 % -> LowSoc (<= 70 refuses)", sohGate(R, clean, true, 25.0f, 12.4079f, 0, CCA), SohGate::LowSoc);
  gate("the gate uses the chemistry: 12.43 V is 54 % on AGM", sohGate(R, clean, true, 25.0f, 12.43f, 1, CCA), SohGate::LowSoc);
  gate("no CCA refuses", sohGate(R, clean, true, T, V, 0, 0.0f), SohGate::NoCca);
  // Ordering: with several faults the FIRST in the documented order is named,
  // so a console line says the thing to fix first.
  gate("NoRint before BadFlags", sohGate(NAN, kNoStart, false, -5.0f, 10.0f, 0, 0.0f), SohGate::NoRint);
  gate("BadFlags before NoTemp", sohGate(R, kNoStart, false, -5.0f, 10.0f, 0, 0.0f), SohGate::BadFlags);
  gate("NoTemp before Cold", sohGate(R, clean, false, -5.0f, 10.0f, 0, 0.0f), SohGate::NoTemp);
  gate("Cold before LowRest", sohGate(R, clean, true, -5.0f, 10.0f, 0, 0.0f), SohGate::Cold);
  gate("LowRest before LowSoc", sohGate(R, clean, true, T, 10.0f, 0, 0.0f), SohGate::LowRest);
  gate("LowSoc before NoCca", sohGate(R, clean, true, T, 12.0f, 0, 0.0f), SohGate::LowSoc);

  std::puts("\n-- E45 F1: the charge from the counter, when it can be trusted --");
  {
    // A counter anchored this boot by a 12-hour reading of THIS battery, 6.3 h before the start,
    // nothing charged since, nothing refused: cfae #49's night (11-20, replayed in the PR's study).
    const uint32_t inst = 1794855327u;   // cfae new battery, 2026-11-16 18:55:27Z
    auto good = [&]() { SohCounter c; c.anchored = true; c.anchor12h = true; c.anchorEpoch = inst + 3u * 86400u;
                        c.installedAt = inst; c.ageS = 6.3 * 3600.0; c.chargedSinceAnchor = false;
                        c.currentRefused = false; c.socPct = 96.6f; c.capacityAh = 50.0f; c.chem = 0; return c; };
    SohCounterWhy why;
    const float lb = sohCounterSocPct(good(), &why);
    // 0.2 A x 6.3 h / 50 Ah = 2.52 points off the count.
    near("lower bound = count - 0.2 A x age / capacity (96.6 - 2.52)", lb, 94.08f, 0.01f);
    okv("...used", why == SohCounterWhy::Used);
    struct Bad { const char* what; SohCounterWhy want; void (*spoil)(SohCounter&); };
    const Bad bad[] = {
      {"not anchored",                      SohCounterWhy::NotAnchored,  [](SohCounter& c) { c.anchored = false; }},
      {"a 65-minute (or restored) anchor",  SohCounterWhy::Not12h,       [](SohCounter& c) { c.anchor12h = false; }},
      {"an anchor with no wall clock",      SohCounterWhy::NoEpoch,      [](SohCounter& c) { c.anchorEpoch = 0u; }},
      {"an anchor before the install date", SohCounterWhy::OtherBattery, [](SohCounter& c) { c.anchorEpoch = c.installedAt - 1u; }},
      {"no install date commissioned",      SohCounterWhy::OtherBattery, [](SohCounter& c) { c.installedAt = 0u; }},
      {"an unknown age",                    SohCounterWhy::AgeUnknown,   [](SohCounter& c) { c.ageS = -1.0; }},
      {"an anchor 24 h + 1 s old",          SohCounterWhy::TooOld,       [](SohCounter& c) { c.ageS = 24.0 * 3600.0 + 1.0; }},
      {"charged since the anchor",          SohCounterWhy::Charged,      [](SohCounter& c) { c.chargedSinceAnchor = true; }},
      {"current refused since the anchor",  SohCounterWhy::Refused,      [](SohCounter& c) { c.currentRefused = true; }},
      {"no capacity",                       SohCounterWhy::NoCapacity,   [](SohCounter& c) { c.capacityAh = 0.0f; }},
      // Review R-F1, lead's decision: the counter path is Flooded only (the validated domain).
      {"an AGM battery (chemistry 1)",      SohCounterWhy::NotFlooded,   [](SohCounter& c) { c.chem = 1; }},
      {"an EFB battery (chemistry 2)",      SohCounterWhy::NotFlooded,   [](SohCounter& c) { c.chem = 2; }},
      {"a Gel battery (chemistry 3)",       SohCounterWhy::NotFlooded,   [](SohCounter& c) { c.chem = 3; }},
      {"an unknown chemistry byte",         SohCounterWhy::NotFlooded,   [](SohCounter& c) { c.chem = 7; }},
    };
    for (const Bad& b : bad) {
      SohCounter c = good(); b.spoil(c);
      const float v = sohCounterSocPct(c, &why);
      char w[96]; std::snprintf(w, sizeof w, "%s -> NaN, v_rest", b.what);
      okv(w, std::isnan(v) && why == b.want);
    }
    SohCounter edge = good(); edge.ageS = 24.0 * 3600.0;
    near("exactly 24 h: used, less 9.6 points (0.2 A x 24 h / 50 Ah)", sohCounterSocPct(edge), 96.6f - 9.6f, 0.01f);

    // The gate with the counter: only the charge test changes.
    // cfae #49 (11-20 14:39Z): v_rest 12.387 V at 14.69 C under key-on is 69.0 % - LowSoc in 0.46.0.
    gate("cfae #49 on v_rest: LowSoc (as 0.46.0)", sohGate(0.0047f, 17478u, true, 14.69f, 12.3866f, 0, 640.0f), SohGate::LowSoc);
    gate("cfae #49 with the counter's 94.1 % lower bound: admitted",
         sohGate(0.0047f, 17478u, true, 14.69f, 12.3866f, 0, 640.0f, lb), SohGate::Ok);
    gate("NaN counter = the v_rest gate exactly", sohGate(R, clean, true, 25.0f, 12.40f, 0, CCA, NAN), SohGate::LowSoc);
    gate("a counter at 70.0 % refuses (<= 70 refuses)", sohGate(R, clean, true, T, V, 0, CCA, 70.0f), SohGate::LowSoc);
    gate("a counter under 70 refuses a v_rest that passes (replaces)", sohGate(R, clean, true, T, V, 0, CCA, 65.0f), SohGate::LowSoc);
    gate("counter 95 %: NoRint still", sohGate(NAN, clean, true, T, V, 0, CCA, 95.0f), SohGate::NoRint);
    gate("counter 95 %: BadFlags (REST_UNCERTAIN) still", sohGate(R, clean | kRestUncertain, true, T, V, 0, CCA, 95.0f), SohGate::BadFlags);
    gate("counter 95 %: NoTemp still", sohGate(R, clean, false, T, V, 0, CCA, 95.0f), SohGate::NoTemp);
    gate("counter 95 %: Cold (0 C) still", sohGate(R, clean, true, 0.0f, V, 0, CCA, 95.0f), SohGate::Cold);
    gate("counter 95 %: LowRest (v_rest 10.9 V) still", sohGate(R, clean, true, T, 10.9f, 0, CCA, 95.0f), SohGate::LowRest);
    gate("counter 95 %: NoCca still", sohGate(R, clean, true, T, V, 0, 0.0f, 95.0f), SohGate::NoCca);
    // The Corolla AGM (ce4a) #9, flags 0x44C6 (no REST_UNCERTAIN): v_rest 12.2456 V at 29.13 C is 41.9 % on AGM.
    // Its counter would have read 71.8 % - but an AGM never gets the counter, so it stays LowSoc as in 0.46.0.
    { SohCounter c = good(); c.chem = 1; c.socPct = 74.5f;
      gate("ce4a #9 (AGM): no counter figure, LowSoc on v_rest as 0.46.0",
           sohGate(0.0052f, 0x44C6u, true, 29.13f, 12.2456f, 1, 680.0f, sohCounterSocPct(c)), SohGate::LowSoc); }
    // ce4a #15 (0x44CE) carries REST_UNCERTAIN: refused before any charge test, whatever the counter says.
    gate("ce4a #15, flags 0x44CE: BadFlags before the charge test", sohGate(0.0052f, 0x44CEu, true, 27.31f, 12.3196f, 1, 680.0f, 95.0f), SohGate::BadFlags);
  }

  std::puts("\n-- the names a console line prints --");
  const char* names[] = { "ok", "no-rint", "bad-flags", "no-temp", "cold", "low-rest", "low-soc", "no-cca" };
  const SohGate all[] = { SohGate::Ok, SohGate::NoRint, SohGate::BadFlags, SohGate::NoTemp,
                          SohGate::Cold, SohGate::LowRest, SohGate::LowSoc, SohGate::NoCca };
  for (int i = 0; i < 8; i++) {
    const bool ok = sohGateName(all[i]) && std::string(sohGateName(all[i])) == names[i];
    if (!ok) fails++;
    std::printf("%-62s %s\n", names[i], ok ? "ok" : "FAIL");
  }

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
