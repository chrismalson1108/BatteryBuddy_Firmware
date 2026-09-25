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
// migration multiplies by kVoltageScaleV2 / kVoltageScale.
//
// v1: the bare divider ratio, 15.30.  v2: 15.30 x the PGA trim computed from
// the 14.3k source impedance. Both are frozen historical values and must NOT
// be re-derived from the constants above - that is exactly what would make a
// future divider correction silently skip the migration.
constexpr float kVoltageScaleV1 = 15.30f;
constexpr float kVoltageScaleV2 = 15.3845f;
