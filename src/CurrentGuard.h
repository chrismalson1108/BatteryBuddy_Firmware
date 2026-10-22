// Is this current a measurement the coulomb counter may integrate? (0.34.0, plan B4.7, SOC-2)
//
// PURE, NO ARDUINO, so test/currentguard_vectors.cpp can drive it with the real crank waveforms and the
// 2026-10-18 ground test:
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/currentguard_vectors.cpp -o /tmp/cgd && /tmp/cgd
//
// ⚠️ NOTHING GUARDED THE INTEGRATOR. On 2026-10-18 the board's ground was moved to the battery negative for a
// test and the current front end sat at its +1,200 A rail for 21-24 s with the battery at rest. The sampler
// integrated every one of those conversions into the state of charge: +11.9 points of charge that never
// flowed, still in every `soc` value until the next anchor (dataset fault 2). A rail is a bound, not a
// measurement, and a battery cannot take 1,200 A of charge at 11.5 V.
//
// ⚠️ AN EXCLUSION, NOT A CORRECTION. A refused conversion is left out of the SOC counter's amp-seconds AND its
// seconds (Sampler.cpp g_soc_refused_*), so main.cpp neither counts it nor fills its time with the accepted
// mean. g_net_as (the console/telemetry cumulative figure) and every logged value are unchanged: the row is
// never rewritten.
//
// The app applies the identical rules to logged rows (src/domain/plausibility.ts currentVerdict). The
// constants are on the wire contract's shared vector list: firmware_vectors.json `currentGuard` holds them
// as float32, and both repos assert the identical literal (test/wire_vectors.cpp kCurrentGuard).
#pragma once
#include <stdint.h>
#include <math.h>

namespace iguard {

/**
 * The constants, each with where it comes from (plan B4.7 "Derivation", amendment C32).
 *
 * kRailFrac 0.95. The ADC clips at 8,380,000 of 8,388,608 counts (0.99897 of full scale, Sampler's
 * kAdcClipCounts); 0.95 sits under the clip and above every real crank (largest stored 733a draw 902.2 A,
 * #11, = 75 % of 1,200 A).
 *
 * kRFloorOhm 1 mOhm. Half the lowest internal resistance of any 12 V starter battery: 2.268 / CCA is
 * 2.27 mOhm at 1000 CCA and 1.9 at 1200. A real discharge of I amps through the battery drops the terminal
 * at least I x 1 mOhm below the rest voltage; a real charge of I amps lifts it at least I x 1 mOhm above.
 *
 * kOcvFloorV 11.6 V. Below the lowest 0 % open-circuit voltage in any table the app carries (Gel 11.77 V).
 * A charge current can only flow into a battery whose terminal is above its OCV, so at 11.6 V and below
 * the only acceptable charge reading is noise.
 *
 * kOcvCeilV 13.1 V. Above a surface-charged rest. CITED (C32): the highest quiet terminal voltage after a
 * drive (|I| < 0.5 A, under 13.2 V, within 12 h of an engine row) is 12.986 V on 733a (28 s after the
 * engine stopped) and 12.859 V on the Falcon 7402 (analysis2 dataset clean CSVs; an in-sample figure from
 * two flooded 640 CCA batteries). test/currentguard_vectors.cpp pins the guard at that observed maximum.
 *
 * kNoiseA 5 A. Below this a positive reading is never refused. ⚠️ CORRECTED ARITHMETIC (C32): the plan
 * said "more than 8 times the worst unzeroed offset at -20 C". The worst unzeroed offset band at -20 C is
 * (37.5 uV + 1.2 uV/C x 45 C) / R = 91.5 uV / R: 0.915 A at 100 uOhm (5 A is 5.5 x it) and 1.83 A at
 * 50 uOhm (2.7 x). It is a FIXED floor, not scaled with full scale: scaling it up for a smaller shunt
 * would accept more implausible charge, the loosening direction. The app's CURRENT_GUARD.noiseA is the
 * same 5.0.
 *
 * kBlankConversions 8. The plan's figure for the ADS131M02's sinc3 settling after a start or a reset is
 * 3-4 conversion periods; 8 is twice that. ⚠️ NOT YET CHECKED AGAINST THE DATASHEET (SBASAE7): confirm the
 * settling time there before merge. A longer datasheet figure raises this; nothing may lower it.
 */
constexpr float   kRailFrac         = 0.95f;
constexpr float   kRFloorOhm        = 0.001f;
constexpr float   kOcvFloorV        = 11.6f;
constexpr float   kOcvCeilV         = 13.1f;
constexpr float   kNoiseA           = 5.0f;
constexpr uint8_t kBlankConversions = 8;
// The current channel's full scale: the ADC's +/-1.2 V input over the MAX40056U's 10 V/V and the shunt.
// The same two numbers AdcSense.cpp uses (kCsaGainVperV; the ADC reference), pinned there by a source test.
constexpr float   kAdcFsrV          = 1.2f;
constexpr float   kAmpGainVperV     = 10.0f;
// The shunt assumed when none is set (Calib's kDefaultShuntOhms, 100 uOhm) - only ever a fallback for a
// non-finite or non-positive value, which Calib never stores.
constexpr float   kDefaultShuntOhms = 0.0001f;
// RawState byte 2 bit 6 (kRawCurrentRefused) is set while the guard has refused MORE than this many seconds
// of non-blanked current since the last anchor. One second is ~3,900 conversions: a lone glitch is not a
// hole in the count, a rail for a second is.
constexpr double  kRefusedFlagS     = 1.0;

enum class IVerdict : uint8_t { Accept = 0, PosRail, NegRailNoCollapse, ChargeImplausible, Blanked, Count };

/** Full scale of the current channel in amps for a shunt of `shuntOhms`: 1200 A at 100 uOhm. */
inline float fullScaleAmps(float shuntOhms) {
  const float r = (isfinite(shuntOhms) && shuntOhms > 0.0f) ? shuntOhms : kDefaultShuntOhms;
  return kAdcFsrV / (kAmpGainVperV * r);
}

/**
 * The verdict on one conversion, rules applied in order:
 *   1. amps >= kRailFrac x fs                                              -> PosRail;
 *   2. amps <= -kRailFrac x fs and volts >= kOcvCeilV - kRailFrac x fs x kRFloorOhm (11.96 V at 1200 A:
 *      a real discharge that large collapses the terminal)                 -> NegRailNoCollapse;
 *   3. amps > max(kNoiseA, (volts - kOcvFloorV) / kRFloorOhm)              -> ChargeImplausible;
 *   4. otherwise                                                           -> Accept.
 *
 * ⚠️ DISCHARGE-SIDE CURRENT IS NEVER REFUSED BY RULE 3. A symmetric rule (a draw the voltage did not sag
 * for) refused 1,116 real driving rows on 733a, so it is not built (plan B4.7 "rejected alternative").
 * Smart-alternator regeneration - a large positive current at a high voltage - passes rule 3, because the
 * line rises 1,000 A per volt above 11.6 V. A diesel crank past 0.95 x fs at a collapsed voltage is
 * accepted here (rule 2 needs the voltage to stay up) and refused from health as clipped elsewhere.
 *
 * Non-finite amps -> Accept (there is nothing to integrate; the sampler drops such conversions before
 * they get here). NaN volts cannot satisfy rule 2, and drops out of rule 3's max exactly as fmaxf ignores
 * a NaN, so rule 3 becomes amps > kNoiseA - the app's currentVerdict does the same for NaN. ±inf volts is
 * NOT identical: +inf can satisfy rule 2 here. The sampler drops non-finite volts before the guard (and
 * restarts the blanking), so that path is unreachable on the board.
 */
inline IVerdict currentVerdict(float volts, float amps, float fsAmps) {
  if (!isfinite(amps)) return IVerdict::Accept;
  const float rail = kRailFrac * fsAmps;
  if (amps >= rail) return IVerdict::PosRail;
  if (amps <= -rail && volts >= kOcvCeilV - rail * kRFloorOhm) return IVerdict::NegRailNoCollapse;
  if (amps > fmaxf(kNoiseA, (volts - kOcvFloorV) / kRFloorOhm)) return IVerdict::ChargeImplausible;
  return IVerdict::Accept;
}

inline const char* verdictName(IVerdict v) {
  switch (v) {
    case IVerdict::Accept:            return "accept";
    case IVerdict::PosRail:           return "pos-rail";
    case IVerdict::NegRailNoCollapse: return "neg-rail-no-collapse";
    case IVerdict::ChargeImplausible: return "charge-implausible";
    case IVerdict::Blanked:           return "blanked";
    default:                          return "?";
  }
}

/**
 * The per-conversion bookkeeping Sampler.cpp runs, kept here so the host can replay a whole waveform
 * through exactly what the board does.
 *
 * ⚠️ THE FIRST kBlankConversions AFTER A START OR A FAILED FRAME ARE BLANKED, NOT JUDGED. The sampler
 * restarts this on Sampler.start() (the boot and every console stop/start) and on every conversion the
 * driver refused - which includes the sampler-path reinit, whose sampleNoWait() returns false. A blanked
 * conversion is refused like any other: its amp-seconds and seconds go to the refused side, unfilled.
 *
 * ⚠️ ONLY THE PLAN'S BLANKING IS KEPT OUT OF CURRENT_REFUSED. After a start or an ADC re-init
 * (restartBlanking(false)) the conversions are the filter settling, and they go to blanked* as well, which
 * RawState's flag subtracts. After a CRC failure or a non-finite frame (restartBlanking(true)) they do NOT
 * go to blanked*: each such blanking leaves ~2.3 ms of the count unfilled, and before 0.34.0 the next good
 * conversion covered that gap - so a burst of errors is a hole in the count, and it counts toward the flag
 * (B4.7 review).
 *
 * add() returns the verdict and accumulates the integrand only for a usable interval (dt > 0), the same
 * interval test the sampler applies to g_soc_as.
 */
struct Accumulator {
  uint8_t  blankLeft = kBlankConversions;
  bool     blankFlagged = false;                 // the blanking in progress counts toward CURRENT_REFUSED
  double   acceptedAs = 0.0, acceptedS = 0.0;
  double   refusedAs = 0.0, refusedS = 0.0;     // every refused conversion, blanked included
  double   blankedAs = 0.0, blankedS = 0.0;     // the start/re-init blanking: the part of refused* the flag skips
  // Lifetime conversions per verdict since boot, for the console only. ⚠️ EACH WRAPS AT 2^32: at 3,906
  // conversions/s the Accept count wraps after ~12.7 days of uptime. Nothing but `soc` reads them.
  uint32_t counts[(int)IVerdict::Count] = {0, 0, 0, 0, 0};

  /** Re-arm the blanking. `flagged`: false after a start or an ADC re-init (the filter settling, kept out
   *  of the flag), true after a CRC-failed or non-finite frame (a hole in the count, counted toward it). */
  void restartBlanking(bool flagged) { blankLeft = kBlankConversions; blankFlagged = flagged; }

  IVerdict judge(float volts, float amps, float fsAmps) {
    if (blankLeft) { --blankLeft; return IVerdict::Blanked; }
    return currentVerdict(volts, amps, fsAmps);
  }

  IVerdict add(float volts, float amps, float fsAmps, double dtS) {
    const IVerdict v = judge(volts, amps, fsAmps);
    ++counts[(int)v];
    if (dtS > 0.0) {
      const double as = (double)amps * dtS;
      if (v == IVerdict::Accept) { acceptedAs += as; acceptedS += dtS; }
      else {
        refusedAs += as; refusedS += dtS;
        if (v == IVerdict::Blanked && !blankFlagged) { blankedAs += as; blankedS += dtS; }
      }
    }
    return v;
  }

  void drain() {
    acceptedAs = acceptedS = refusedAs = refusedS = blankedAs = blankedS = 0.0;
  }
};

}  // namespace iguard
