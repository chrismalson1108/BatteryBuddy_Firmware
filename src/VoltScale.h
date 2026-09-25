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
// !! R4 IS 14.3k, NOT THE 14k THE SCHEMATIC'S VALUE FIELD SAYS. This project
// has already lost an evening to that. R6 corroborates it: the divider's
// source impedance is 14.3k || 1k = 934.6R and R6 is 931R, the nearest E96
// value, so whoever chose R6 was matching 14.3k.
constexpr float kDividerTopOhms    = 14300.0f;   // R4, ERA-8ARW1432V
constexpr float kDividerBottomOhms = 1000.0f;    // R5, RNCF1206TKY1K00
constexpr float kDividerRatio =
    (kDividerTopOhms + kDividerBottomOhms) / kDividerBottomOhms;   // 15.30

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
constexpr float kPgaInputOhms   = 337900.0f;
constexpr float kSourceOhms     = 934.6f + 931.0f;
constexpr float kPgaLoadingTrim =
    (kPgaInputOhms + kSourceOhms) / kPgaInputOhms;                 // 1.005522

// volts = counts * kVoltsPerCount * kVoltageScale * Calib.voltGain() + offset
constexpr float kVoltageScale = kDividerRatio * kPgaLoadingTrim;   // 15.384
