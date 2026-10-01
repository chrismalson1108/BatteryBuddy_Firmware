// The OCV -> SOC curve, pinned to the SAME golden rows the app pins.
//   c++ -std=c++17 -O1 -Wall -o /tmp/ocvsoc test/ocvsoc_vectors.cpp && /tmp/ocvsoc
//
// ⚠️ THESE ROWS ARE COPIED VERBATIM FROM THE APP'S FIXTURE
// BatteryBuddy/__tests__/fixtures/ocvSocVectors.json (cross:X-01, D1,
// 2026-10-01). The board and the phone used to hold two different curves - the
// firmware the CDR's 11.82-12.80 V line, the app an unsourced table with a
// tempco of the WRONG SIGN - so "Device SoC" and "App SoC" disagreed by 10-20
// points from the same anchor and nobody could say which was drift. Both now
// implement the fact-checked BCI table from docs/research/soc-soh-science.md
// with K_OCV = +0.0013 V/C, and both assert these rows to 0.1 %. Change a row
// here and the app's copy must change in the same PR, or the two drift again.

#include "../src/Estimate.h"
#include <cstdio>
#include <cmath>

static int fails = 0;
static void near(const char* what, float got, float want, float tol) {
  const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%-58s got %9.4f  want %9.4f  %s\n", what, got, want, ok ? "ok" : "FAIL");
}

struct Row { uint8_t chem; float volts; float tempC; float pct; const char* why; };

// Wire chemistry order: Flooded=0, AGM=1, EFB=2, Gel=3.
static const uint8_t kFlooded = 0, kAgm = 1, kEfb = 2, kGel = 3;

static const Row kRows[] = {
  // The BCI table itself, at 25 C.
  { kFlooded, 12.65f,   25.0f,   100.0f, "Flooded 12.65 V is full" },
  { kFlooded, 12.45f,   25.0f,    75.0f, "Flooded 12.45 V is 75 %" },
  { kFlooded, 12.24f,   25.0f,    50.0f, "Flooded 12.24 V is 50 %" },
  { kFlooded, 12.06f,   25.0f,    25.0f, "Flooded 12.06 V is 25 %" },
  { kFlooded, 11.89f,   25.0f,     0.0f, "Flooded 11.89 V is empty" },
  { kFlooded, 11.50f,   25.0f,     0.0f, "below the table clamps to 0" },
  { kFlooded, 12.90f,   25.0f,   100.0f, "above the table clamps to 100" },
  // Live rows from the fleet, read back out of estimator_state.
  { kFlooded, 12.6295f, 32.625f,  96.2f, "441d644f733a's only anchor (v25 12.6196)" },
  { kFlooded, 12.276f,  42.6f,    51.6f, "live 12.276 V at 42.6 C" },
  { kFlooded, 12.12f,   40.0f,    30.6f, "live 12.12 V at 40 C" },
  { kFlooded, 12.43f,   36.1f,    70.9f, "crank seq 9 still passes the 70 % gate" },
  { kFlooded, 12.40f,   25.0f,    69.0f, "12.40 V at 25 C fails the 70 % gate" },
  // ⚠️ THE SIGN PINS. K_OCV is POSITIVE: a warm battery reads HIGHER for the
  // same charge, so correcting to 25 C moves a hot reading DOWN and a cold one
  // UP. The app shipped -0.0022 V/C for weeks; these two rows are what catch
  // a sign error on either side.
  { kFlooded, 12.45f,   45.0f,    71.9f, "SIGN: 12.45 V at 45 C is below 75 %" },
  { kFlooded, 12.45f,  -10.0f,    80.7f, "SIGN: 12.45 V at -10 C is above 75 %" },
  // Other chemistries ([ROT] anchors, see the research doc).
  { kAgm,     12.70f,   25.0f,    85.7f, "AGM 12.70 V" },
  { kAgm,     12.85f,   25.0f,   100.0f, "AGM 12.85 V is full" },
  { kAgm,     11.80f,   25.0f,     0.0f, "AGM 11.80 V is empty" },
  { kEfb,     12.68f,   25.0f,   100.0f, "EFB 12.68 V is full" },
  { kEfb,     12.27f,   25.0f,    50.0f, "EFB 12.27 V is 50 %" },
  { kGel,     12.31f,   25.0f,    50.0f, "Gel 12.31 V is 50 %" },
  { kGel,     12.85f,   25.0f,   100.0f, "Gel 12.85 V is full" },
};

int main() {
  using namespace est;

  std::puts("-- the shared golden rows (0.1 %) --");
  for (const Row& r : kRows) near(r.why, socFromOcv(r.volts, r.chem, r.tempC), r.pct, 0.1f);

  std::puts("\n-- a missing temperature is 25 C, not a refusal and not 0 C --");
  near("12.45 V / NaN equals 12.45 V / 25 C", socFromOcv(12.45f, kFlooded, NAN),
       socFromOcv(12.45f, kFlooded, 25.0f), 1e-6f);

  std::puts("\n-- the constants the app mirrors --");
  near("K_OCV = +0.0013 V/C", kOcvTempcoVPerC, 0.0013f, 1e-7f);
  near("the 70 % SOH admission voltage, Flooded, 25 C", ocvFromSoc(70.0f, kFlooded, 25.0f), 12.408f, 1e-3f);
  // The table is stored in WIRE order. The research doc's enum is
  // {FLOODED, EFB, AGM, GEL}; the wire's is {Flooded, AGM, EFB, Gel}. Mapping
  // by position instead of by name would hand an AGM battery the EFB curve.
  near("kOcvTable[1] is AGM (12.85 V full)", kOcvTable[kAgm][4], 12.85f, 1e-6f);
  near("kOcvTable[2] is EFB (12.68 V full)", kOcvTable[kEfb][4], 12.68f, 1e-6f);
  near("kOcvTable[3] is Gel (11.77 V empty)", kOcvTable[kGel][0], 11.77f, 1e-6f);

  std::puts("\n-- ocvFromSoc is the exact inverse --");
  for (const Row& r : kRows) {
    if (r.pct <= 0.0f || r.pct >= 100.0f) continue;      // clamped rows have no inverse
    const float back = ocvFromSoc(socFromOcv(r.volts, r.chem, r.tempC), r.chem, r.tempC);
    near(r.why, back, r.volts, 5e-4f);
  }
  near("ocvFromSoc clamps below 0 %", ocvFromSoc(-5.0f, kFlooded, 25.0f), 11.89f, 1e-6f);
  near("ocvFromSoc clamps above 100 %", ocvFromSoc(120.0f, kFlooded, 25.0f), 12.65f, 1e-6f);
  near("ocvFromSoc applies the tempco the other way", ocvFromSoc(75.0f, kFlooded, 45.0f),
       12.45f + 0.0013f * 20.0f, 1e-5f);

  std::puts("\n-- an unknown chemistry byte --");
  // ⚠️ THE FIRMWARE FALLS BACK TO FLOODED; THE CALLER MUST LOG IT. The app
  // refuses outright (RangeError), and so would this, except that a board
  // whose byte is garbage still has to count coulombs between anchors. The
  // byte is written by the app and is always 0-3, so this is a defence, not a
  // path. isChemistry() is what the caller logs on.
  if (isChemistry(4)) { fails++; std::puts("isChemistry(4) must be false  FAIL"); }
  else std::puts("isChemistry(4) is false                                       ok");
  if (!isChemistry(3)) { fails++; std::puts("isChemistry(3) must be true  FAIL"); }
  else std::puts("isChemistry(3) is true                                        ok");
  near("chemistry 4 computes as Flooded", socFromOcv(12.45f, 4, 25.0f), 75.0f, 1e-4f);
  near("chemistry 255 computes as Flooded", socFromOcv(12.45f, 255, 25.0f), 75.0f, 1e-4f);

  std::puts("\n-- the superseded CDR line survives only as a comparison --");
  near("CDR line: 11.82 V is empty", socFromOcvCdrLine(11.82f), 0.0f, 0.2f);
  near("CDR line: 12.80 V is full", socFromOcvCdrLine(12.80f), 100.0f, 0.2f);
  // The gap the two curves opened on the live anchor, so nobody re-litigates
  // why Device SoC moved on 0.28: the CDR line said 82.6 %, the BCI table says
  // 96.2 % for the same 12.6295 V at 32.6 C.
  near("CDR line on the live anchor (uncorrected)", socFromOcvCdrLine(12.6295f), 82.6f, 0.1f);

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
