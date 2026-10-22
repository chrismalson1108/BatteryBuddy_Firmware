// Is this a crank at all? The test finishCrank applies before a record is
// allowed to exist, kept free of Arduino so test/crankgate_vectors.cpp can feed
// it the real records that made it necessary:
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/crankgate_vectors.cpp -o /tmp/cg && /tmp/cg
//
// ⚠️ IT WAS INLINE IN finishCrank, AND NOTHING TESTED IT. Sampler.cpp cannot be
// compiled on the host, so lowering kMinCrankAmps from 50 A to 5 A passed every
// host suite - and on the car would have recorded the 17-23 A accessory
// transients of 2026-09-26 as cranks again, at 32-60 mOhm, straight into the
// baseline and the health figure. Same reason RestWindow.h is pure.

#pragma once
#include <stdint.h>
#include <math.h>

namespace crank {

/**
 * What every real crank is, and no false trigger was.
 *
 * ⚠️ 50 A IS Thresholds::crankAmps - "the |I| that only a starter draws" - and
 * it already existed in CarState.h as the classifier's own definition. It was
 * never applied to what gets RECORDED. The real crank measured here drew 599 A;
 * the false ones 0.2 to 23 A, so the threshold is nowhere near either edge.
 *
 * ⚠️ 13.0 V IS Thresholds::runningVolts. Above it the alternator is up, so
 * whatever "rest" voltage the record carries is not rest and the dV/dI computed
 * from it is not a battery resistance.
 *
 * ⚠️ 4.0 V IS A SENSOR FLOOR, NOT A BATTERY ONE. A 12 V pack dragged below 4 V
 * by a starter would be an open cell, not a weak battery, and the board would
 * brown out with it - so in practice this only ever catches the ADC reporting
 * zeros, which is exactly what it caught.
 */
constexpr float kMinCrankAmps  = 50.0f;
constexpr float kMaxCrankRestV = 13.0f;
constexpr float kMinCrankVminV = 4.0f;

// Why a finished record was refused, in the order the tests are applied - the
// FIRST failing test is the one reported, so a record failing several names
// the earliest. None means it is a crank. ChargeNotDraw is TESTED first but
// numbered last (0.34.0, plan B4.7 SOH-1), so every earlier value keeps its number.
enum class Reject : uint8_t { None, NoStarter, EngineRunning, ImpossibleVmin, ChargeNotDraw };

/**
 * The gate, on the three numbers that decide it: the current from the same
 * conversion as the voltage minimum, the rest voltage the record is measured
 * against, and the minimum itself.
 *
 * ⚠️ THE NaN HANDLING IS PART OF THE CONTRACT, NOT AN ACCIDENT OF IT.
 *  - A NaN rest is NOT rejected. finishCrank falls back to the filter when the
 *    pre-window is too short, and the record's REST_UNCERTAIN flag is what says
 *    how far to trust it; only a FINITE rest above 13.0 V proves the engine was
 *    running.
 *  - A non-finite minimum IS rejected. There is no physical crank behind it.
 *  - A non-finite draw IS rejected. The inline test this replaced was
 *    `fabsf(i) < 50`, which is false for NaN and so ADMITTED it; the sampler
 *    drops every conversion with a non-finite current before it reaches the
 *    record, so that branch was unreachable - but a gate that would publish an
 *    unmeasured draw as a starter's is written to fail closed here.
 *
 * ⚠️ CURRENT INTO THE BATTERY IS NOT A START (0.34.0, plan B4.7 SOH-1). The draw test was `fabsf(i) >= 50`,
 * sign-blind, so on 2026-10-18 the ground test's +1,200 A rail - the front end pinned at full scale with
 * the battery at rest - passed it, and records #79-84 were stored as six cranks at 11.8 V (dataset fault
 * 2). A starter DRAWS: on this board's convention (+ = into the battery) every real start has i_at_vmin
 * <= -50 A (733a: -794.7 to -902.2 A over 89 starts; 7402: -570.4 to -606.1 A). So a finite i_at_vmin of
 * +50 A or more is ChargeNotDraw, tested FIRST because it names the actual fault, and the draw test is
 * written `!(isfinite(i) && i <= -50)` so a NaN - and now an infinite draw, which the old
 * `fabsf(i) >= 50` admitted - still fails closed. Over the 105 stored records (733a 95, 7402 10) this
 * rejects exactly #79-84 and loses no real start (test/crankgate_shared_vectors.cpp).
 */
inline Reject gate(float iAtVmin, float vRest, float vMin) {
  if (isfinite(iAtVmin) && iAtVmin >= kMinCrankAmps) return Reject::ChargeNotDraw;
  if (!(isfinite(iAtVmin) && iAtVmin <= -kMinCrankAmps)) return Reject::NoStarter;   // NaN and +/-inf fail closed
  if (isfinite(vRest) && vRest > kMaxCrankRestV)      return Reject::EngineRunning;
  if (!isfinite(vMin) || vMin < kMinCrankVminV)       return Reject::ImpossibleVmin;
  return Reject::None;
}

// The words the console has always used for each refusal.
inline const char* rejectName(Reject r) {
  switch (r) {
    case Reject::None:           return "none";
    case Reject::NoStarter:      return "draw";
    case Reject::EngineRunning:  return "engine was running";
    case Reject::ImpossibleVmin: return "impossible v_min";
    case Reject::ChargeNotDraw:  return "current into battery";
  }
  return "?";
}

/**
 * A board whose current sense reads backwards stops recording starts - every one is ChargeNotDraw - and
 * says nothing. So three ChargeNotDraw records IN A ROW, each above kSignFaultAmps, latch a Fault
 * ("current sign reversed?", FaultId::CurrentSign), and only a record the gate KEEPS - a real draw, proof
 * the sign is right - clears it. Any other outcome (a small ChargeNotDraw, NoStarter, EngineRunning,
 * ImpossibleVmin) breaks the run without clearing a latched fault.
 *
 * 300 A is a third of the smallest real 733a draw and half the Falcon's: no accessory load or alternator
 * surge reaches it, so the run is starter-sized current flowing the wrong way. The 10-18 ground test
 * (#79-84, six in 56 s at +1,200 A) would have raised it at #81.
 */
constexpr uint8_t kSignFaultRun  = 3;
constexpr float   kSignFaultAmps = 300.0f;

struct SignWatch {
  uint8_t run = 0;
  bool    latched = false;
  /** Feed every finished record's verdict; returns whether the fault is up afterwards. */
  bool note(Reject r, float iAtVmin) {
    if (r == Reject::None) { run = 0; latched = false; return false; }
    if (r == Reject::ChargeNotDraw && fabsf(iAtVmin) > kSignFaultAmps) {
      if (run < 255) ++run;
      if (run >= kSignFaultRun) latched = true;
    } else {
      run = 0;
    }
    return latched;
  }
};

}  // namespace crank
