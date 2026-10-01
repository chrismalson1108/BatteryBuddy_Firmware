// State of health: one formula, one R_new, on both sides - and a gate that
// fails closed.
//   c++ -std=c++17 -O1 -Wall -o /tmp/sohv test/soh_vectors.cpp && /tmp/sohv
//
// ⚠️ THE GOLDEN ROWS ARE COPIED VERBATIM FROM THE APP'S FIXTURE
// BatteryBuddy/__tests__/fixtures/sohVectors.json (cross:X-02, D3,
// 2026-10-01). The board published the CDR's linear SOH against a 5.4/CCA
// endpoint while the phone published a resistance ratio against 2.268/CCA; a
// battery read 100 % on one and 72.8 % on the other. Both now use the ratio
// form against the same rule-of-thumb R_new and assert these rows.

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

  std::puts("\n-- the shared golden rows (r25 mOhm, cca -> %) --");
  near("(3.78, 600) -> 100.0: a new battery", sohPct(3.78f, 600.0f), 100.0f, 0.05f);
  near("(5.0, 600) -> 75.6", sohPct(5.0f, 600.0f), 75.6f, 0.05f);
  near("(7.56, 600) -> 50.0", sohPct(7.56f, 600.0f), 50.0f, 0.05f);
  near("(5.163, 625) -> 70.3: Lukesmobile's live median", sohPct(5.163f, 625.0f), 70.3f, 0.05f);
  near("(4.9, 625) -> 74.06", sohPct(4.9f, 625.0f), 74.06f, 0.05f);
  near("(3.6288, 625) -> 100.0", sohPct(3.6288f, 625.0f), 100.0f, 0.05f);
  near("(7.2576, 625) -> 50.0", sohPct(7.2576f, 625.0f), 50.0f, 0.05f);
  near("(10, 500) -> 45.36", sohPct(10.0f, 500.0f), 45.36f, 0.05f);
  near("a battery better than new is clamped to 100", sohPct(2.0f, 600.0f), 100.0f, 1e-4f);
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
  gate("SAMPLES_LOST refuses", sohGate(R, clean | kSamplesLost, true, T, V, 0, CCA), SohGate::BadFlags);
  gate("WAVEFORM_STORED alone is not a rejection", sohGate(R, kTempValid | kWaveformStored, true, T, V, 0, CCA), SohGate::Ok);
  near("kSohRejectCflags is exactly those four bits", kSohRejectCflags,
       kCurrentClipped | kRestUncertain | kNoStart | kSamplesLost, 0.0f);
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
