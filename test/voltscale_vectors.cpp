// Checks the voltage chain's compiled-in gain, and the v1 -> v2 calibration
// migration that had to come with it.
//
//   c++ -std=c++17 -O1 -Wall -o /tmp/vsv test/voltscale_vectors.cpp && /tmp/vsv
//
// WHY THIS TEST EXISTS. On 2026-09-25 the ADC's 0.549% PGA loading error moved
// out of each board's stored calibration and into kVoltageScale, because it is
// design and not tolerance - the same on every board built from this
// schematic. That is a strict improvement for a NEW board and a silent 1.1%
// error on an OLD one: a board calibrated before the change carries a stored
// trim of ~1.0055 that is now applied on top of the compiled-in correction.
//
// 1.1% at 12.6 V is 140 mV. The OCV-to-SOC curve spans 0.98 V end to end, so
// that is about fourteen points of state of charge, in the direction that
// reports a tired battery as healthy. Nothing about it looks wrong on screen.
//
// So the migration is not a tidy-up, it is the correctness half of the change,
// and these vectors pin it from both ends: the reading must be IDENTICAL
// across the update, and running the migration twice must be visibly wrong -
// which is what makes the immediate save() in migrateV1ToV2() load-bearing
// rather than an optimisation.

#include "../src/VoltScale.h"
#include <cstdio>
#include <cmath>

static int fails = 0;

static void near(const char* what, float got, float want, float tol) {
  const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%-56s got %10.5f  want %10.5f  %s\n", what, got, want, ok ? "ok" : "FAIL");
}

// What the ADC actually reports for a given battery voltage: the divider
// attenuates, then the PGA's finite input impedance loads the divider down.
static float countsFor(float vbat) {
  return vbat / kDividerRatio / kPgaLoadingTrim / kVoltsPerCount;
}

// v2 (today): the loading is in kVoltageScale.
static float readsV2(float counts, float gain) {
  return counts * kVoltsPerCount * kVoltageScale * gain;
}

// v1 (before the change): scale was the bare divider ratio.
static float readsV1(float counts, float gain) {
  return counts * kVoltsPerCount * kDividerRatio * gain;
}

int main() {
  const float kTrueV = 12.60f;
  const float c      = countsFor(kTrueV);

  std::printf("-- design constants ------------------------------------------------\n");
  near("divider ratio (R4 14.3k, R5 1.00k)", kDividerRatio,    15.3000f, 1e-3f);
  near("PGA loading trim",                   kPgaLoadingTrim,  1.005522f, 1e-5f);
  near("kVoltageScale = ratio * trim",       kVoltageScale,    15.38449f, 1e-3f);
  // The loading is 0.549% and not, say, 5% or 0.05%. A decimal slip here would
  // still "look like a small correction" in the source.
  near("loading error, percent",             (kPgaLoadingTrim - 1.0f) * 100.0f,
                                             0.5521f, 1e-3f);

  std::printf("\n-- an UNCALIBRATED board -------------------------------------------\n");
  // This is the whole point of compiling the loading in: out of the box, with
  // nobody having run `cal volts`, v2 is right and v1 was 69 mV low.
  near("v2 uncalibrated reads the true voltage", readsV2(c, 1.0f), kTrueV,  1e-3f);
  near("v1 uncalibrated read 0.549% low",        readsV1(c, 1.0f), 12.5308f, 1e-3f);
  near("...which is this many mV",  (kTrueV - readsV1(c, 1.0f)) * 1000.0f, 69.13f, 0.2f);

  std::printf("\n-- a CALIBRATED v1 board, across the update ------------------------\n");
  // `cal volts` on a good v1 board fitted out the loading, so its stored trim
  // is the trim itself. calibrateVolts() refuses past 1%, which 0.55% clears.
  const float v1_gain = kPgaLoadingTrim;
  near("v1 calibrated read correctly",  readsV1(c, v1_gain), kTrueV, 1e-3f);

  // THE BUG THE MIGRATION EXISTS TO PREVENT: keep that trim, and it is now
  // applied on top of a correction that is already in the scale.
  near("v1 trim left alone on v2 reads HIGH", readsV2(c, v1_gain), 12.66957f, 1e-3f);
  near("...error in mV",  (readsV2(c, v1_gain) - kTrueV) * 1000.0f, 69.57f, 0.5f);
  // 140 mV of span is ~14 points of SOC on a 0.98 V curve. Quote it, because
  // "1.1%" reads as negligible and "fourteen points of charge" does not.
  near("...as points of SOC on a 0.98 V curve",
       (readsV2(c, v1_gain) - readsV1(c, 1.0f)) / 0.98f * 100.0f, 14.15f, 0.2f);

  std::printf("\n-- the migration ---------------------------------------------------\n");
  const float v2_gain = v1_gain / kPgaLoadingTrim;          // migrateV1ToV2()
  near("migrated trim lands on unity",   v2_gain, 1.0f, 1e-5f);
  near("migrated board reads the same",  readsV2(c, v2_gain), readsV1(c, v1_gain), 1e-4f);
  near("...and that is the true voltage", readsV2(c, v2_gain), kTrueV, 1e-3f);

  // An UNcalibrated v1 board migrates too - its trim is 1.0, so it becomes
  // 1/1.0055 and it keeps reading exactly as low as it did before. The
  // migration must not silently "improve" a board nobody calibrated; that
  // would be a reading change attributed to a firmware update.
  const float v2_uncal = 1.0f / kPgaLoadingTrim;
  near("uncalibrated v1 keeps its old reading", readsV2(c, v2_uncal), readsV1(c, 1.0f), 1e-4f);

  std::printf("\n-- why migrateV1ToV2() must persist immediately ---------------------\n");
  // If the save fails and the migration re-runs, it divides an already-divided
  // trim. The error flips sign and the board reads low by the same 0.549%.
  const float twice = v2_gain / kPgaLoadingTrim;
  near("migrating twice reads LOW", readsV2(c, twice), 12.5308f, 1e-3f);
  near("...error in mV", (readsV2(c, twice) - kTrueV) * 1000.0f, -69.13f, 0.5f);

  std::printf("\n%s  (%d failure%s)\n", fails ? "FAILED" : "all vectors pass",
              fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
