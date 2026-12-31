// CalibPolicy - the calibration PROVENANCE rules, pure, so the host can test the
// exact logic Calib.cpp runs (test/calib_vectors.cpp). 0.34.0, plan B3.6.
//
// Calib stores what the board was calibrated WITH; this header decides what the
// record says ABOUT it: when it was done, whether the shunt value was checked
// against a reference, whether the zero rests on a `zero force` override (past
// the refusal band, or with no usable board temperature), and whether a
// measured self-current may be used. Calib.cpp owns one Provenance
// and changes it only through the transitions below, so the rules tested here
// are the rules on the board.
//
// ⚠️ NONE OF THIS CHANGES A MEASUREMENT. It reports provenance on the wire
// (Config byte 28 bits 3-5, byte 30 bit 2, bytes 36-37) so the app can say what
// a current figure rests on. The one number that would change a measurement -
// a self-current subtraction (B4.7) - is gated here on a recorded path test
// (amendment C15) and is never applied in this package.

#pragma once
#include <math.h>
#include <stdint.h>
#include "ZeroGuard.h"

namespace calpol {

// The same floor SetTime enforces (Ble.cpp refuses outside 2020..2100): a
// clock below it has never been set, whatever confidence() says.
constexpr uint32_t kMinStampEpoch = 1577836800u;   // 2020-01-01T00:00:00Z

/**
 * The calibratedAt stamp for a calibration done NOW.
 *
 * ⚠️ REFUSED WHILE THE CLOCK IS UNSYNCED, AND REFUSED MEANS 0, NOT "KEEP THE
 * OLD DATE". `syncedThisBoot` is clk::confidence() != Never: synced by the
 * phone since power-on (or, from 0.50.0, before a deep sleep the RTC counted
 * through: ClockMath.h, SyncCarry). After a reset the clock is restored from the NVS floor
 * and reads plausibly while missing every second the board was unpowered, so a
 * date taken from it can be days early. And keeping the PREVIOUS date would say
 * this calibration happened when an older one did - a wrong number that looks
 * right. 0 is "no date", which the app already shows as such.
 */
inline uint32_t stampEpoch(bool syncedThisBoot, uint32_t nowEpoch) {
  return (syncedThisBoot && nowEpoch >= kMinStampEpoch) ? nowEpoch : 0u;
}

/** Self-current bound for `cal self`: 0..200 mA. 0 = not measured. */
constexpr float kMaxSelfCurrentA = 0.2f;

struct Provenance {
  uint32_t calAt = 0;              // epoch of the last calibration step, 0 = no date
  bool     shuntVerified = false;  // set only by `cal shunt <ohm> --ref`
  bool     zeroForced = false;     // the stored zero rests on `zero force`: outside the band, OR
                                   // taken with no usable board temperature (unstamped, B5.2)
  float    selfA = 0.0f;           // measured board supply current, A; 0 = not measured
  bool     selfBypass = false;     // P7's path test recorded that it BYPASSES the shunt (C15)
  // 0.49.0 (AutoZero.h): the stored zero was taken from the car's own rest, not by
  // hand; and the tempco was fitted from rest, not typed in. Config byte 28 bits 6-7.
  bool     zeroAuto = false;
  bool     itcAuto = false;
};

/** `cal shunt <ohm> [--ref]`: --ref sets SHUNT_VERIFIED, a plain one clears it. */
inline void onShunt(Provenance &p, bool ref, uint32_t stamp) {
  p.shuntVerified = ref;
  p.calAt = stamp;
}

/**
 * A zero that Calib stored (console or BLE). ZERO_FORCED (Config byte 28
 * bit 4) means the stored zero exists only because of `zero force`, for
 * EITHER of two reasons:
 *   - ZeroGuard refused it (outside the amplifier-offset band) and the word
 *     overrode that (AcceptForced) - it may hold real current;
 *   - (0.34.0, B5.2) there was no usable board temperature, so the zero was
 *     stored UNSTAMPED (forcedNoTemp) - its offset drift cannot be corrected,
 *     even though it is inside the band.
 * The next unforced zero clears it. A `zero force` that both the band and a
 * stampable temperature accepted anyway is NOT forced: it would have been
 * stored without the word. The flag does not say which reason applies; T0 =
 * unknown (Config byte 29 = 0x80) alongside it means the temperature one.
 * (0.38.0) A bench-override zero (AcceptBenchOverride) sets it too, always:
 * nothing about that zero was checked.
 */
inline void onZeroStored(Provenance &p, zeroguard::Verdict v, uint32_t stamp, bool forcedNoTemp = false) {
  p.zeroForced = (v == zeroguard::Verdict::AcceptForced) || (v == zeroguard::Verdict::AcceptBenchOverride)
                 || forcedNoTemp;
  p.zeroAuto = false;   // a zero by hand, whatever it rests on
  p.calAt = stamp;
}

/**
 * A zero taken from the car's own rest (0.49.0, AutoZero.h). ZERO_AUTO (Config
 * byte 28 bit 6): the reading at rest was SET, so it says nothing about the
 * car's standing draw. Never ZERO_FORCED: it is always stamped, and it passes
 * the band or was reached by small steps from a zero that did.
 *
 * ⚠️ calAt IS NOT TOUCHED, AND THERE IS NO STAMP TO PASS (review, 0.50.0). It is
 * the date of the last calibration BY HAND, and the app reads it as the latest
 * moment the voltage gain can have changed: a resting reading older than it is
 * treated as taken before the voltage was calibrated (app repo, socCharge.ts
 * chargeCalFromSnapshots). An automatic zero is written several times a day.
 * Dating it here put every reading "before the calibration"; and on a clock not
 * synced since the boot - every boot after a deep sleep - it wrote 0 over the
 * date of a calibration somebody did by hand. ZERO_AUTO, and the zero's own
 * temperature stamp moving, are what say the zero changed.
 */
inline void onAutoZero(Provenance &p) {
  p.zeroAuto = true;
  p.zeroForced = false;
}

/* ---- a zero with no usable board temperature (0.34.0, B5.2; OPEN_WORK E4 hand-off from B4.3) ---- *
 * The zero's temperature stamp is what every later drift correction runs from
 * (src/ZeroTemp.h), and the offset drifts 9.4-11.0 mA/degC on the two boards
 * measured - so a zero taken while the reading is NaN, held stuck (TempStuck.h)
 * or stale (tempstuck::stampable false) is an offset nobody can correct. The
 * app already refuses to send ZeroCurrent then; the console `zero` and a BLE
 * ZeroCurrent from any other client did not. Now:
 *   - stampable temperature            -> Stamp: stored as before;
 *   - not stampable, not forced        -> Refuse: nothing stored (console and BLE alike);
 *   - not stampable, `zero force`      -> ForcedNoTemp: stored UNSTAMPED and ZERO_FORCED set
 *     (Config byte 28 bit 4), so the app can see the zero rests on an override.
 * `zero force` stays console-only (never BLE), and its band ceiling still applies. From 0.37.0
 * BLE ZeroCurrentNoTemp waives the temperature refusal ALONE - ZeroMode, below.
 * ------------------------------------------------------------------------------------------------- */
enum class ZeroTemp : uint8_t { Stamp, Refuse, ForcedNoTemp };
inline ZeroTemp zeroTempVerdict(bool tempStampable, bool force) {
  if (tempStampable) return ZeroTemp::Stamp;
  return force ? ZeroTemp::ForcedNoTemp : ZeroTemp::Refuse;
}

/* ---- which refusals a zero may waive (0.37.0) -------------------------------------------------- *
 * `zero force` used to waive TWO refusals with one bool: the offset band
 * (ZeroGuard: up to the 2 A ceiling - real current stored as "zero") and the
 * missing temperature above (only later drift correction suffers). The band is
 * the dangerous one, so `zero force` stays console-only and BLE has no path to
 * it (0.36.0 retired 0x18). The temperature waiver alone is what a board with
 * no answering sensor needs, and it is now a mode of its own:
 *   Strict       console `zero`, BLE ZeroCurrent 0x10: the band, and a usable temperature;
 *   AllowNoTemp  BLE ZeroCurrentNoTemp 0x1A: no temperature is stored UNSTAMPED and
 *                ZERO_FORCED (ForcedNoTemp, as `zero force` does) - THE BAND IS NOT WAIVED;
 *   Force        console `zero force` ONLY: both waived, the 2 A ceiling still refuses;
 *   BenchOverride (0.38.0) BLE ZeroCurrentBenchOverride 0x1B, the app's Developer Mode:
 *                the band, the CEILING and the temperature all waived - any count is
 *                stored, ZERO_FORCED. For a board with NO SHUNT INSTALLED, where AIN0
 *                floats near the rail and no plausibility check means anything; the
 *                zero is bogus until a shunt is fitted and the board re-zeroed.
 * BenchOverride is the only mode besides AllowNoTemp that BLE can reach, and it
 * is WIDER than Force. Force itself stays console-only and unchanged, and 0x18
 * stays retired: 0.36.0 removed a BLE `zero force` because a phone cannot see
 * the bench the way an operator at a serial cable can, and Chris chose this
 * bypass anyway on 2026-10-26, for the no-shunt bench alone (ZeroGuard.h).
 * waivesBand() is true for Force and BenchOverride; AdcSense passes it - not
 * the mode, not a bool of its own - as Calib::setCurrentZero's `force`, so
 * Strict and AllowNoTemp cannot reach zeroguard's AcceptForced. waivesCeiling()
 * is true for BenchOverride alone and goes in as `benchOverride` the same way. test/calib_vectors.cpp sweeps every
 * count from -20000 to 20000 to show AllowNoTemp stores exactly what Strict
 * would with a temperature, and nothing past the band.
 * ------------------------------------------------------------------------------------------------- */
enum class ZeroMode : uint8_t { Strict, AllowNoTemp, Force, BenchOverride };
inline bool waivesBand(ZeroMode m) { return m == ZeroMode::Force || m == ZeroMode::BenchOverride; }
inline bool waivesCeiling(ZeroMode m) { return m == ZeroMode::BenchOverride; }
inline bool waivesTemp(ZeroMode m) {
  return m == ZeroMode::AllowNoTemp || m == ZeroMode::Force || m == ZeroMode::BenchOverride;
}

/* ---- the queued BLE zero: the LAST request wins (Chris, 2026-10-26) ------------------------------ *
 * The three zero opcodes (0x10 Strict, 0x1A AllowNoTemp, 0x1B BenchOverride) are
 * written by the BLE task and run by loopTask one pass later. When more than one
 * arrives before that pass, the one queued LAST is run - NOT the widest. A
 * guarded ZeroCurrent sent after a bench override (from Diagnostics, or another
 * central) is a request for a CHECKED zero and must not be silently widened to
 * one that checks nothing. PR #39 first shipped widest-wins (bench override
 * checked first); Chris chose latest-wins on 2026-10-26.
 * Ble.cpp implements this contract by overwriting ONE pending slot
 * (g_zero_pending_mode, then g_zero_pending) on every zero opcode, so the slot
 * is always latestQueuedZero(whatever it held, the new request).
 * ------------------------------------------------------------------------------------------------- */
inline ZeroMode latestQueuedZero(ZeroMode previous, ZeroMode incoming) {
  (void)previous;   // however wide it was
  return incoming;
}

/** What a zero of `counts` taken in `mode` does - the temperature gate, then the band. */
struct ZeroDecision {
  ZeroTemp           temp;        // Refuse: nothing stored, Calib never asked
  zeroguard::Verdict band;        // Calib::setCurrentZero's own verdict for these counts
  bool               stores;      // temp != Refuse AND the band stores it
  bool               zeroForced;  // ZERO_FORCED after storing (onZeroStored)
};
inline ZeroDecision decideZero(int32_t counts, bool tempStampable, ZeroMode mode) {
  ZeroDecision d;
  d.temp   = zeroTempVerdict(tempStampable, waivesTemp(mode));
  d.band   = zeroguard::judge(counts, waivesBand(mode), waivesCeiling(mode));
  d.stores = d.temp != ZeroTemp::Refuse && zeroguard::stores(d.band);
  d.zeroForced = d.stores && (d.band == zeroguard::Verdict::AcceptForced
                              || d.band == zeroguard::Verdict::AcceptBenchOverride
                              || d.temp == ZeroTemp::ForcedNoTemp);
  return d;
}

/** `cal volts` (a fitted trim) and `cal itc`: only the date moves. */
inline void onTrim(Provenance &p, uint32_t stamp) { p.calAt = stamp; }

/** Is `amps` a self-current `cal self` may store? */
inline bool selfCurrentOk(float amps) {
  return isfinite(amps) && amps >= 0.0f && amps <= kMaxSelfCurrentA;
}

/**
 * `cal self <mA> [--bypass]`. Returns false (nothing changed) for a value out
 * of range. 0 clears the measurement and the path record together.
 *
 * ⚠️ --bypass IS THE PATH TEST, NOT A FORMALITY (C15). Whether the board's own
 * supply current passes through the shunt is not recorded anywhere in the
 * hardware repo. If it does, the shunt already measures it, and subtracting it
 * would count it twice; if it does not, the count reads high by it. Only P7's
 * comparison (board-reported parked current, advertising-only vs streaming,
 * against a meter in the B+ feed) can say which, and `--bypass` records that
 * the board's delta did NOT follow the meter's.
 */
inline bool onSelf(Provenance &p, float amps, bool bypassConfirmed) {
  if (!selfCurrentOk(amps)) return false;
  p.selfA = amps;
  p.selfBypass = amps > 0.0f && bypassConfirmed;
  return true;
}

/**
 * Config byte 28 bit 5. Set only for a MEASURED self-current whose path test
 * says it bypasses the shunt - the only case in which B4.7 may subtract it.
 * A value stored without --bypass stays an assumption: the bit is clear.
 */
inline bool selfCurrentSet(const Provenance &p) { return p.selfBypass && p.selfA > 0.0f; }

/**
 * Config bytes 36-37: itc in 0.1 count/degC, int16. round(itc * 10), clamped;
 * Calib refuses |itc| > 1000, so the clamp at +/-3276.7 never bites in use.
 * NaN (never stored) packs as 0.
 */
inline int16_t itcWire(float itcCountsPerC) {
  if (!isfinite(itcCountsPerC)) return 0;
  const float t = itcCountsPerC * 10.0f;
  if (t >= 32767.0f) return 32767;
  if (t <= -32768.0f) return -32768;
  return (int16_t)lroundf(t);   // half away from zero; lroundf, not roundf: one libm routine on the board
}

/** `zero measure` implies an itc only across at least this much temperature. */
constexpr float kMinItcSpanC = 10.0f;

/**
 * What `zero measure` reports. Computed from the frames and from values READ
 * from the calibration - it takes no Calib and returns no stamp, so it cannot
 * store anything (the console branch and AdcSense::measureZero are pinned to
 * call nothing that writes, test/calib_vectors.cpp).
 */
struct ZeroMeasure {
  double counts;      // mean raw current counts over the frames
  double relCounts;   // counts - the stored zero
  float  impliedItc;  // (counts - zero) / (T - T0), counts/degC; NaN unless |T - T0| >= 10 degC
};

inline ZeroMeasure measureReport(int64_t sum, uint32_t got, int32_t storedZero,
                                 float tempC, float zeroTempC) {
  ZeroMeasure m;
  m.counts = got ? (double)sum / (double)got : NAN;
  m.relCounts = m.counts - (double)storedZero;
  const float dt = tempC - zeroTempC;
  m.impliedItc = (got && isfinite(dt) && fabsf(dt) >= kMinItcSpanC)
                     ? (float)(m.relCounts / (double)dt) : NAN;
  return m;
}

}  // namespace calpol
