// VoltScale - the voltage chain's gain, as design constants rather than as a
// per-board calibration. Pure: no Arduino, so test/voltscale_vectors.cpp can
// build it on the host.
//
//   c++ -std=c++17 -O1 -Wall -o /tmp/vsv test/voltscale_vectors.cpp && /tmp/vsv
//
// WHY THIS FILE EXISTS, AND WHY IT IS THE ANSWER TO "MUST WE CALIBRATE EVERY
// BOARD". Sort the voltage chain's error by what actually varies:
//
//   divider ratio 15.30    DESIGN    identical on every board
//   PGA loading   -0.549%  PHYSICS   identical on every board - it falls out
//                                    of Zin and the source impedance, both set
//                                    by the schematic
//   R4, R5 tolerance       PARTS     ERA-8A and RNCF are precision thin film
//   ADC reference          PARTS     the largest genuinely per-unit term
//
// The DOMINANT term was the systematic one, and until 2026-09-25 it was being
// rediscovered on every board by `cal volts` and stored in NVS as though it
// were a property of that unit. It is not. Compiling it in means an
// uncalibrated board reads to within its parts tolerance instead of 0.55% low,
// and turns voltage calibration from a correction the board cannot work
// without into a CHECK against a meter.
//
// !! THE CURRENT ZERO IS NOT LIKE THIS AND CANNOT BE. An amplifier's input
// offset has no nominal value to compile in - the datasheet gives +/-20 uV as
// a bound, not a value, and the sign is per-part. That one is genuinely per
// board. See the note on CalibClass::complete().

#pragma once
#include <stdint.h>

// --- the ADC itself ---------------------------------------------------------
// ADS131M02: +/-1.2 V full scale at gain 1, 24-bit signed.
constexpr float kAdcFullScaleV = 1.2f;
constexpr float kVoltsPerCount = kAdcFullScaleV / 8388608.0f;   // 2^23

// --- the resistor divider, R4 / R5 -----------------------------------------
// !! R4 IS 14.0k. THIS COMMENT SAID 14.3k UNTIL 2026-09-25 AND WAS WRONG, so
// read the evidence before changing it back - the previous version asserted
// 14.3k just as forcefully and cited a lost evening.
//
// What settles it is the BOM THAT WENT TO THE FAB, not the schematic:
//   releases/v1.0-ordered-2026-09-13/kicad/production/BatteryBuddyV1_bom.csv
//   R4,0805,1,14k,C2692774
// LCSC C2692774 is PTFR0805B14K0N9 - 14.0k, 0.1%, 10 ppm, 0805.
//
// The 14.3k claim came from the schematic's *Description* field, which named
// ERA-8ARW1432V - a 1206 part, while the BOM ordered 0805. R5's old comment
// had the same tell (RNCF1206TKY1K00, also 1206, also ordered as 0805). Those
// Description fields are demonstrably stale across this schematic: R8 and R9
// both read "1 kOhms +/-0.01%" while being 100k and 15k. The Value field said
// 14k and was right.
//
// !! THE R6 ARGUMENT DOES NOT DISCRIMINATE and should not be re-used. 14.0k||1k
// = 933.3R and 14.3k||1k = 934.6R; 931R is the nearest E96 value to BOTH.
//
// The decisive physical check is a meter: measure R4, or compare a reading
// against a multimeter at the battery. 15.30 reads 2.00% HIGH - about 250 mV
// at 12.6 V, which is the whole span from 50% to 100% state of charge, in the
// direction that calls a tired battery healthy.
constexpr float kDividerTopOhms    = 14000.0f;   // R4, LCSC C2692774 (0805)
constexpr float kDividerBottomOhms = 1000.0f;    // R5, LCSC C7603207  (0805)
constexpr float kDividerRatio =
    (kDividerTopOhms + kDividerBottomOhms) / kDividerBottomOhms;   // 15.000

// --- the ADC's switched-capacitor input loading ----------------------------
// The ADS131M02's PGA is not an ideal input. Datasheet Equation 4 gives
// Zin = 330 kOhm x 4.096 MHz / fMOD at gains 1-4; with fCLKIN = 8.000 MHz,
// fMOD = 4.000 MHz, so Zin = 337.9 kOhm. The divider's differential source
// impedance is R4||R5 + R6 = 934.6 + 931 = 1865.6 Ohm, and it divides against
// that, so the reading is LOW by
//
//     1865.6 / (337900 + 1865.6) = 0.549%   (69 mV at 12.6 V)
//
// Against the spec MINIMUM Zin the same sum gives 0.60%, so the real figure is
// 0.55-0.60% and this correction is the optimistic end of it. It is a GAIN
// term and not an offset because R6 = 931R deliberately matches the divider's
// 934.6R and keeps both arms balanced.
//
// !! DERIVED FROM kDividerTopOhms, NOT TYPED IN. It was `934.6f + 931.0f`, a
// number computed by hand from the old 14.3k - so correcting the divider would
// have left this term quietly describing a resistor that is not fitted.
constexpr float kPgaInputOhms   = 337900.0f;
constexpr float kR6Ohms         = 931.0f;
constexpr float kDividerSourceOhms =                               // R4 || R5
    (kDividerTopOhms * kDividerBottomOhms) / (kDividerTopOhms + kDividerBottomOhms);
constexpr float kSourceOhms     = kDividerSourceOhms + kR6Ohms;    // 1864.3
constexpr float kPgaLoadingTrim =
    (kPgaInputOhms + kSourceOhms) / kPgaInputOhms;                 // 1.005517

// volts = counts * kVoltsPerCount * kVoltageScale * Calib.voltGain() + offset
constexpr float kVoltageScale = kDividerRatio * kPgaLoadingTrim;   // 15.0828

// --- what earlier firmware compiled, for the NVS migrations ----------------
// A stored `cal volts` trim was fitted against whatever kVoltageScale was at
// the time, so correcting the scale has to move the trim the other way or the
// total correction changes and every calibrated board jumps. Calib's v2->v3
// migration multiplies a FITTED trim by kVoltageScaleV2 / kVoltageScale - see
// migratedVoltTrim() below for why the unfitted 1.0 default is not moved.
//
// v1: the bare divider ratio, 15.30.  v2: 15.30 x the PGA trim computed from
// the 14.3k source impedance. Both are frozen historical values and must NOT
// be re-derived from the constants above - that is exactly what would make a
// future divider correction silently skip the migration.
constexpr float kVoltageScaleV1 = 15.30f;
constexpr float kVoltageScaleV2 = 15.3845f;

// --- Calib's NVS layout magics, which name the scale a stored trim was fitted
// against. Here rather than in Calib.cpp so the host can test the migration
// below; Calib.cpp takes its values from these and nowhere else. Prefixed
// because SocStore.cpp has its own kMagicV1 and this header is included almost
// everywhere through AdcSense.h.
constexpr uint32_t kCalibMagicV1 = 0x42420001;   // trim fitted against kVoltageScaleV1
constexpr uint32_t kCalibMagicV2 = 0x42420002;   // trim fitted against kVoltageScaleV2
constexpr uint32_t kCalibMagicV3 = 0x42420003;   // trim fitted against kVoltageScale

// The scale a stored trim was fitted against, by the magic it was stored
// under. 0 for a magic that names no historical scale - the caller must not
// migrate it.
inline float voltScaleForMagic(uint32_t magic) {
  return magic == kCalibMagicV1 ? kVoltageScaleV1
       : magic == kCalibMagicV2 ? kVoltageScaleV2
       : 0.0f;
}

// Re-express a stored `cal volts` trim against today's kVoltageScale.
//
// A FITTED trim absorbed whatever the old scale was wrong by, so it moves the
// other way by old/new and the board's total correction is bit-identical.
//
// !! AN UNFITTED TRIM IS NOT A CORRECTION AND MUST NOT BE RE-EXPRESSED AS ONE.
// save() writes every key together, so a board that was only ever ZEROED
// stores the 1.0 default under the old magic. Multiplying that by old/new
// "preserves" a correction nobody made: a v2 board came out at 1.020005 and
// read 2.00% HIGH for ever - 250 mV at 12.6 V, half the SOC curve, in the
// direction that calls a tired battery healthy. "No correction" against the
// new scale is still no correction, so it stays 1.0 and the board adopts the
// corrected scale.
//
// Why exactly 1.0f and the flag, and not the flag alone: `fitted` is Calib's
// voltsCalibrated, which setVoltGain() never set before 0.28, so it is false on
// EVERY board in the field, calibrated or not. Gating on it alone would skip
// the migration on genuinely calibrated boards and leave them 2% low. A fitted
// trim of exactly 1.0f is not a real outcome of a 64-frame average against a
// meter, and the default is written bit-exactly, so `== 1.0f` is a sound
// "never fitted" test. The flag, when set, wins.
inline float migratedVoltTrim(uint32_t fromMagic, float storedTrim, bool fitted) {
  const float was = voltScaleForMagic(fromMagic);
  if (was == 0.0f) return storedTrim;                 // nothing to migrate from
  if (!fitted && storedTrim == 1.0f) return 1.0f;     // never fitted: adopt the scale
  return storedTrim * (was / kVoltageScale);          // fitted: total unchanged
}

// Undo the migration above where it ALREADY ran the old way.
//
// !! migratedVoltTrim() ONLY HELPS A BOARD STILL ON AN OLD MAGIC. The v3 magic
// shipped in 0.14.0, so a board zeroed under 0.13 or older and updated since
// has already been through the old rule: its store holds 1.0 * old/new -
// 1.020005 from v2, 1.014403 from v1 - under the CURRENT magic, where nothing
// looks at it again, and it reads 2.00% / 1.44% high for ever.
//
// That value is a signature, not a guess. A trim fitted under v3 firmware is
// inside +/-1% (calibrateVolts() has refused anything larger since
// 2026-09-24, before v3 existed); a fitted v2 trim (~0.980) migrates to ~1.0.
// So nothing a person fitted can sit within 10 ppm of either ratio - only the
// migrated 1.0 default can. `fitted` (voltsCalibrated, set by setVoltGain()
// from 0.28) wins whenever it is set. The 10 ppm band absorbs any last-bit
// difference between the toolchain that ran the migration and this one.
inline float repairedVoltTrim(float storedTrim, bool fitted) {
  if (fitted) return storedTrim;
  const float r1 = 1.0f * (kVoltageScaleV1 / kVoltageScale);
  const float r2 = 1.0f * (kVoltageScaleV2 / kVoltageScale);
  const float tol = 1e-5f;
  const float d1 = storedTrim > r1 ? storedTrim - r1 : r1 - storedTrim;
  const float d2 = storedTrim > r2 ? storedTrim - r2 : r2 - storedTrim;
  return (d1 <= tol || d2 <= tol) ? 1.0f : storedTrim;
}
