// Checks the voltage chain's compiled-in gain, and the stored-trim migrations
// that have to come with every change to it.
//
//   c++ -std=c++17 -O1 -Wall -o /tmp/vsv test/voltscale_vectors.cpp && /tmp/vsv
//
// WHY THIS TEST EXISTS. kVoltageScale has now moved TWICE, and each move is a
// silent multi-percent error on every board already calibrated against the old
// one:
//
//   v1  15.30     bare divider ratio
//   v2  15.3845   + the ADC's 0.549% PGA loading, which is design and not
//                   tolerance, so it belongs in the constant and not in each
//                   board's stored trim
//   v3  15.0828   divider corrected from 14.3k to 14.0k - the part the
//                   production BOM actually ordered (VoltScale.h has the
//                   evidence; the 14.3k came from a stale schematic field
//                   naming a 1206 part when 0805 was fitted)
//
// v1->v2 was 1.1% at 12.6 V = 140 mV. v2->v3 is 2.00% = 250 mV, and the
// OCV-to-SOC curve spans 0.98 V end to end - so that one alone is a quarter of
// the whole state-of-charge range, in the direction that reports a tired
// battery as healthy. Nothing about it looks wrong on screen.
//
// So the migration is not a tidy-up, it is the correctness half of the change,
// and these vectors pin it from both ends: a CALIBRATED board's reading must be
// IDENTICAL across the update, an UNCALIBRATED one must improve by exactly the
// correction, and running a migration twice must be visibly wrong - which is
// what makes the immediate save() in migrateStoredTrim() load-bearing rather
// than an optimisation.

#include "../src/VoltScale.h"
#include <cstdio>
#include <cmath>

static int fails = 0;

static void near(const char* what, float got, float want, float tol) {
  const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%-58s got %10.5f  want %10.5f  %s\n", what, got, want, ok ? "ok" : "FAIL");
}

// What the ADC actually reports for a given battery voltage. This is PHYSICS
// and must not be written in terms of the constants under test: a mistake in
// kDividerRatio would otherwise cancel itself out here and every vector would
// pass against a board that reads wrong.
static const float kRealTop    = 14000.0f;   // R4 as fitted, LCSC C2692774
static const float kRealBottom = 1000.0f;    // R5 as fitted, LCSC C7603207
static float countsFor(float vbat) {
  const float ratio  = (kRealTop + kRealBottom) / kRealBottom;            // 15.000
  const float srcR   = (kRealTop * kRealBottom) / (kRealTop + kRealBottom) + 931.0f;
  const float loading = (337900.0f + srcR) / 337900.0f;
  return vbat / ratio / loading / kVoltsPerCount;
}

// What a board reads, at any given firmware's scale.
static float readsAt(float counts, float scale, float gain) {
  return counts * kVoltsPerCount * scale * gain;
}

int main() {
  const float kTrueV = 12.60f;
  const float c      = countsFor(kTrueV);

  std::printf("-- design constants ------------------------------------------------\n");
  near("divider ratio (R4 14.0k, R5 1.00k)", kDividerRatio,    15.0000f, 1e-3f);
  near("source impedance R4||R5 + R6",       kSourceOhms,      1864.33f, 0.1f);
  near("PGA loading trim",                   kPgaLoadingTrim,  1.005517f, 1e-5f);
  near("kVoltageScale = ratio * trim",       kVoltageScale,    15.08276f, 1e-3f);
  // The loading is 0.55% and not, say, 5% or 0.05%. A decimal slip here would
  // still "look like a small correction" in the source.
  near("loading error, percent",             (kPgaLoadingTrim - 1.0f) * 100.0f,
                                             0.5517f, 1e-3f);
  // The frozen historical scales must stay frozen. Re-deriving either from the
  // live constants is what would make a future divider correction silently
  // skip the migration and move every calibrated board.
  near("v1 scale is a frozen literal",       kVoltageScaleV1,  15.3000f, 1e-4f);
  near("v2 scale is a frozen literal",       kVoltageScaleV2,  15.3845f, 1e-4f);

  std::printf("\n-- an UNCALIBRATED board -------------------------------------------\n");
  // The whole point: out of the box, with nobody having run `cal volts`, v3 is
  // right and v2 read 2.00% high.
  near("v3 uncalibrated reads the true voltage", readsAt(c, kVoltageScale,   1.0f), kTrueV,   1e-3f);
  near("v2 uncalibrated read 2.00% HIGH",        readsAt(c, kVoltageScaleV2, 1.0f), 12.8520f, 2e-3f);
  near("...which is this many mV",
       (readsAt(c, kVoltageScaleV2, 1.0f) - kTrueV) * 1000.0f, 252.0f, 2.0f);
  // Direction matters more than magnitude here: high reads healthy.
  if (!(readsAt(c, kVoltageScaleV2, 1.0f) > kTrueV)) {
    fails++; std::printf("%-58s FAIL (v2 must read HIGH, not low)\n", "v2 error direction");
  } else {
    std::printf("%-58s ok\n", "v2 error direction is HIGH (reports tired as healthy)");
  }

  std::printf("\n-- a CALIBRATED board, v2 -> v3 -------------------------------------\n");
  // A board calibrated against a meter under v2 carries a trim that already
  // cancels the 2%: 15.0828/15.3845 = 0.98039.
  const float v2_gain = kVoltageScale / kVoltageScaleV2;
  near("v2 calibrated board reads true",   readsAt(c, kVoltageScaleV2, v2_gain), kTrueV, 1e-3f);
  const float v3_gain = v2_gain * (kVoltageScaleV2 / kVoltageScale);   // migrateStoredTrim
  near("migrated trim lands on unity",     v3_gain, 1.0f, 1e-5f);
  near("migrated board reads the same",
       readsAt(c, kVoltageScale, v3_gain), readsAt(c, kVoltageScaleV2, v2_gain), 1e-4f);
  near("...and that is the true voltage",  readsAt(c, kVoltageScale, v3_gain), kTrueV, 1e-3f);

  std::printf("\n-- a CALIBRATED board, v1 -> v3 in ONE step -------------------------\n");
  // A v1 board is taken straight to v3. Chaining it through v2 would divide by
  // a LIVE kPgaLoadingTrim that no longer holds the value the v1 trim was
  // fitted against - which is the bug the frozen literals exist to prevent.
  const float v1_gain = kVoltageScale / kVoltageScaleV1;
  near("v1 calibrated board reads true",   readsAt(c, kVoltageScaleV1, v1_gain), kTrueV, 1e-3f);
  const float v1to3 = v1_gain * (kVoltageScaleV1 / kVoltageScale);
  near("migrated trim lands on unity",     v1to3, 1.0f, 1e-5f);
  near("migrated board reads the same",
       readsAt(c, kVoltageScale, v1to3), readsAt(c, kVoltageScaleV1, v1_gain), 1e-4f);

  std::printf("\n-- an UNcalibrated board: what the OLD rule did -------------------\n");
  // ⚠️ RULE REVERSED BY DESIGN (WP fw:FW-12, finding W1-050). This section used
  // to be titled "an UNcalibrated board must NOT be 'improved' by migrating" and
  // argued that a reading which moves on an update nobody calibrated for is a
  // reading nobody can explain. The cost of that rule is this vector: a board
  // that was only ever ZEROED - so the v2 store holds the 1.0 default trim -
  // came out of the migration with 1.020005 and kept reading 2.00% HIGH, 250 mV
  // at 12.6 V, in the direction that calls a tired battery healthy. A known
  // wrong number is not made defensible by being stable. The arithmetic below
  // still holds and is kept as the record of what that rule produced; the next
  // section pins what migratedVoltTrim() does now, and Calib logs which branch
  // ran, so the change IS explained on the console of every board it touches.
  const float v3_uncal = 1.0f * (kVoltageScaleV2 / kVoltageScale);
  near("old rule: uncalibrated v2 kept its old (2% high) reading",
       readsAt(c, kVoltageScale, v3_uncal), readsAt(c, kVoltageScaleV2, 1.0f), 1e-4f);

  std::printf("\n-- migratedVoltTrim(): fitted trims move, the unfitted default does not\n");
  // The regression: a never-volts-calibrated v2 board (1.0 default, flag clear)
  // must come out at exactly 1.0 and read the true voltage - not 1.020005.
  near("v2, trim 1.0, not fitted -> 1.0 exactly",
       migratedVoltTrim(kCalibMagicV2, 1.0f, false), 1.0f, 0.0f);
  near("...and that board now reads the true voltage",
       readsAt(c, kVoltageScale, migratedVoltTrim(kCalibMagicV2, 1.0f, false)), kTrueV, 1e-3f);
  near("v1, trim 1.0, not fitted -> 1.0 exactly",
       migratedVoltTrim(kCalibMagicV1, 1.0f, false), 1.0f, 0.0f);
  // Every board calibrated before 0.28 has the flag CLEAR - setVoltGain() never
  // set it - so a trim that is not exactly the default must still be treated as
  // fitted and re-expressed, or genuinely calibrated boards drop 2% low.
  // Expected value written with kVoltageScale rather than the brief's rounded
  // 15.0828: the two differ by 2.6 ppm, which is above this 1e-6 tolerance.
  near("v2, trim 1.0055, flag clear -> still re-expressed",
       migratedVoltTrim(kCalibMagicV2, 1.0055f, false),
       1.0055f * (kVoltageScaleV2 / kVoltageScale), 1e-6f);
  // The flag wins over the 1.0 heuristic: a trim flagged as fitted moves even
  // when it happens to be exactly 1.0.
  near("v1, trim 1.0, FITTED -> 15.30 / kVoltageScale",
       migratedVoltTrim(kCalibMagicV1, 1.0f, true), kVoltageScaleV1 / kVoltageScale, 1e-6f);
  near("v2, trim 1.0, FITTED -> 15.3845 / kVoltageScale",
       migratedVoltTrim(kCalibMagicV2, 1.0f, true), kVoltageScaleV2 / kVoltageScale, 1e-6f);
  // A calibrated v2 board still reads identically across the update.
  near("v2 calibrated board reads the same after migratedVoltTrim",
       readsAt(c, kVoltageScale, migratedVoltTrim(kCalibMagicV2, v2_gain, false)),
       readsAt(c, kVoltageScaleV2, v2_gain), 1e-4f);
  // A magic that names no historical scale is not migrated at all.
  near("current magic: trim untouched",
       migratedVoltTrim(kCalibMagicV3, 1.0055f, true), 1.0055f, 0.0f);
  near("unknown magic: trim untouched",
       migratedVoltTrim(0x12345678u, 0.99f, false), 0.99f, 0.0f);
  near("magic values are the ones in NVS (v1)", (float)(kCalibMagicV1 - 0x42420000u), 1.0f, 0.0f);
  near("magic values are the ones in NVS (v2)", (float)(kCalibMagicV2 - 0x42420000u), 2.0f, 0.0f);
  near("magic values are the ones in NVS (v3)", (float)(kCalibMagicV3 - 0x42420000u), 3.0f, 0.0f);

  std::printf("\n-- repairedVoltTrim(): undo the bad migration already in NVS -------\n");
  // The v3 magic shipped in 0.14.0, so every board zeroed under 0.13 or older
  // and updated since ALREADY ran the old migration: its store holds
  // 1.0 * old/new under the CURRENT magic, where migratedVoltTrim() never
  // looks again. These are the exact values that migration wrote.
  const float bad_v2 = 1.0f * (kVoltageScaleV2 / kVoltageScale);   // 1.020005
  const float bad_v1 = 1.0f * (kVoltageScaleV1 / kVoltageScale);   // 1.014403
  near("migrated v2 default, flag clear -> 1.0",  repairedVoltTrim(bad_v2, false), 1.0f, 0.0f);
  near("migrated v1 default, flag clear -> 1.0",  repairedVoltTrim(bad_v1, false), 1.0f, 0.0f);
  near("...and that board reads the true voltage",
       readsAt(c, kVoltageScale, repairedVoltTrim(bad_v2, false)), kTrueV, 1e-3f);
  // Anything a human actually fitted is left alone: the flag, when set, wins.
  near("same value, FITTED -> untouched",          repairedVoltTrim(bad_v2, true), bad_v2, 0.0f);
  // A trim fitted under v3 is inside +/-1% (calibrateVolts refuses more since
  // 2026-09-24); a fitted v2 trim migrated lands near 1.0. Neither is near
  // 1.0144 or 1.0200, so the signature cannot catch a real calibration.
  near("fitted-looking 1.0055, flag clear -> untouched", repairedVoltTrim(1.0055f, false), 1.0055f, 0.0f);
  near("migrated FITTED v2 trim, flag clear -> untouched",
       repairedVoltTrim(migratedVoltTrim(kCalibMagicV2, v2_gain, false), false),
       migratedVoltTrim(kCalibMagicV2, v2_gain, false), 0.0f);
  near("1% high trim, flag clear -> untouched",    repairedVoltTrim(1.0100f, false), 1.0100f, 0.0f);
  near("1.0, flag clear -> untouched",             repairedVoltTrim(1.0f, false), 1.0f, 0.0f);
  // The chain: a v1 default that ran 8b9b1e8's v1 -> v2 migration (divide by
  // the 14.3k-era loading trim, a frozen literal here) sits under the v2 magic
  // as 0.994509 - not 1.0, so migratedVoltTrim re-expresses it - and only the
  // repair that Calib applies after migrating brings it back to 1.0.
  const float v1_to_v2_default = 1.0f / ((337900.0f + (934.6f + 931.0f)) / 337900.0f);
  near("v1 default chained through v2, then migrated + repaired -> 1.0",
       repairedVoltTrim(migratedVoltTrim(kCalibMagicV2, v1_to_v2_default, false), false),
       1.0f, 0.0f);
  // Idempotent: a repaired store does not match the signature again.
  near("repairing twice is still 1.0",
       repairedVoltTrim(repairedVoltTrim(bad_v2, false), false), 1.0f, 0.0f);

  std::printf("\n-- why migrateStoredTrim() must persist immediately -----------------\n");
  // If the save fails and the migration re-runs, it scales an already-scaled
  // trim. The error compounds in the opposite direction.
  const float twice = v3_gain * (kVoltageScaleV2 / kVoltageScale);
  near("migrating twice reads HIGH",  readsAt(c, kVoltageScale, twice), 12.8520f, 2e-3f);
  near("...error in mV", (readsAt(c, kVoltageScale, twice) - kTrueV) * 1000.0f, 252.0f, 2.0f);

  std::printf("\n%s  (%d failure%s)\n", fails ? "FAILED" : "all vectors pass",
              fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
