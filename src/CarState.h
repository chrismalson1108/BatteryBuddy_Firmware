// What the car is doing, from voltage and current alone.
//
// PURE, NO ARDUINO, so test/carstate_vectors.cpp can drive it through whole
// scenarios on a host. The two pins that could have helped in hardware are both
// unconnected on V1 (P3T1755 ALERT, MAX40056 COP — see docs/HARDWARE_FINDINGS
// §7), so this is all the board has.
//
// The state drives the sample rate and therefore the parasitic draw, which is
// the whole reason it exists: 13 mA parked is 9.4 Ah over a 30-day park.

#pragma once
#include <math.h>
#include <stdint.h>

namespace car {

enum class State : uint8_t {
  Unknown            = 0,
  Resting            = 1,  // parked and settled — OCV windows run here
  ParkedActive       = 2,  // parked, something is drawing
  KeyOn              = 3,  // accessory load seen; a crank may be imminent
  Cranking           = 4,
  Charging           = 5,  // alternator up
  RunningNotCharging = 6,  // engine ran, alternator is not delivering — a fault
};

inline const char* name(State s) {
  switch (s) {
    case State::Resting:            return "resting";
    case State::ParkedActive:       return "parked";
    case State::KeyOn:              return "key-on";
    case State::Cranking:           return "cranking";
    case State::Charging:           return "charging";
    case State::RunningNotCharging: return "running-not-charging";
    default:                        return "unknown";
  }
}

/* ------------------------------------------------------------------ *
 * The telemetry flag bits this state implies (cross:X-05, W2-080).
 *
 * ⚠️ ENGINE_RUNNING WITHOUT CHARGING IS A DEAD ALTERNATOR, AND THE WIRE COULD
 * NEVER SAY IT. Ble.cpp derived both bits from `volts > 13.2`, so they were
 * always set together, and AT_REST was set whenever they were not - including
 * mid-crank and while running on the battery with the alternator gone. The
 * classifier already knows all of this; the mapping lives here, pure, so
 * test/carstate_vectors.cpp can pin it, and Ble.cpp applies it. Ble.cpp keeps
 * the voltage fallback ONLY for Unknown (the first seconds after boot) and
 * still ORs in the Sampler's own crank-in-progress bit as today.
 *
 * The values are the wire's (contract.ts TFlag); the other bits (SOC_VALID,
 * SOH_VALID, TIME_SYNCED, CONFIG_VALID) are not a function of the car state.
 * ------------------------------------------------------------------ */
constexpr uint8_t kTfEngineRunning   = 0x01;
constexpr uint8_t kTfAtRest          = 0x02;
constexpr uint8_t kTfCharging        = 0x04;
constexpr uint8_t kTfCrankInProgress = 0x08;

inline uint8_t telemetryFlags(State s) {
  switch (s) {
    case State::Resting:
    case State::ParkedActive:       return kTfAtRest;
    case State::KeyOn:              return 0;   // engine off, not at rest either
    case State::Cranking:           return kTfEngineRunning | kTfCrankInProgress;   // never AT_REST
    case State::Charging:           return kTfEngineRunning | kTfCharging;
    case State::RunningNotCharging: return kTfEngineRunning;   // the fault: running, not charging
    default:                        return 0;   // Unknown: the caller's voltage fallback
  }
}

/**
 * How hard to run the front end in each state.
 *
 * ⚠️ THE SAMPLE RATE ITSELF IS NEVER CHANGED, AND THAT IS DELIBERATE. The
 * obvious saving is to raise the ADC's OSR and convert more slowly, but the
 * crank detector's EMA constants (kFastAlpha = 0.0032f, kPreBuckets = 977) are
 * tuned to 256 us per sample. Moving OSR by one step moves every one of those
 * time constants with it, and the failure is silent: the detector still runs,
 * it just stops firing on a real dip. The rate stays at 3906 SPS in every state
 * and the saving comes from DUTY CYCLING the ADC in and out of STANDBY
 * (0.3 uA + 1 uA, against 2.07 mA converting).
 *
 * ⚠️ AND DUTY CYCLING HAS A BLIND WINDOW THAT CANNOT BE ENGINEERED AWAY. While
 * the ADC is in standby nothing is measured, so a crank starting in that gap is
 * missed. The gap is bounded to 750 ms and the mitigation is behavioural: a key
 * sits in ACC for a second or more before the starter engages, and the first
 * sample of the next burst that sees accessory current pulls the board back to
 * continuous. Stated rather than hidden - the alternative is 13 mA for ever,
 * which is 9.4 Ah over a 30-day park.
 */
struct Duty {
  uint16_t awakeMs;   // conversion burst
  uint16_t periodMs;  // 0 = never standby
};

/**
 * !! DUTY CYCLING IS DISABLED, 2026-09-25, BECAUSE IT WAS COSTING EVERY READING.
 *
 * Observed on a real board: fresh boot gives correct voltage and current for a
 * few seconds, the classifier settles to Resting, the ADC starts cycling into
 * STANDBY - and it comes back converting ZERO COUNTS on both channels. The part
 * keeps talking: frames arrive, CRC passes, so nothing upstream reports a fault
 * and the app shows a confident 0.0000 V. Only a reboot clears it, because only
 * begin() reconfigures the part, and then it happens again on the next park.
 *
 * !! A MONITOR THAT READS ZERO IS WORSE THAN ONE THAT DRAWS 1.5 mA MORE. The
 * saving here is 2.07 mA -> ~1.3 uA at 25 % duty, about 1.5 mA, which over a
 * 30-day park is 1.1 Ah - under 2 % of a 64 Ah battery. Against that: the
 * product does not measure. That is not a close trade.
 *
 * The code is KEPT, not deleted, because the reasoning above it is sound and
 * the blind-window analysis is still correct. Before re-enabling, wake() must
 * prove the part came back - read CLOCK and confirm CH0_EN/CH1_EN survived, and
 * reconfigure when they did not - and that has to be demonstrated on hardware
 * across many park cycles, not argued from the datasheet. AdcSense::poll() now
 * carries a watchdog that re-initialises on sustained all-zero frames, which is
 * the net rather than the fix.
 */
inline Duty dutyFor(State s) {
  (void)s;
  return { 0, 0 };   // continuous in every state - see the note above
}

/**
 * What the duty policy WOULD be. Kept so the intent survives, and pinned in
 * test/carstate_vectors.cpp (table and the 750 ms blind window) since
 * 2026-10-01 - before that nothing tested it, and the suite's duty assertions
 * ran against dutyFor(), which returns {0,0} and so could not fail (W2-094).
 * dutyFor() == {0,0} for EVERY state is pinned there too: re-enabling is a
 * hardware demonstration, not an edit.
 */
inline Duty dutyForWhenProven(State s) {
  switch (s) {
    case State::Resting:      return { 250, 1000 };  // 25% - OCV needs only a trickle
    case State::ParkedActive: return { 500, 1000 };  // 50% - something is drawing
    default:                  return { 0, 0 };       // key-on, cranking, charging: continuous
  }
}

/** Percentage of the time the ADC is converting, for reporting the budget. */
inline uint8_t dutyPercent(State s) {
  const Duty d = dutyFor(s);
  return d.periodMs ? (uint8_t)((d.awakeMs * 100u) / d.periodMs) : 100;
}

struct Thresholds {
  float chargingVolts   = 13.2f;   // alternator clearly up
  float runningVolts    = 13.0f;   // below this with the engine on is a fault
  float crankDipVolts   = 0.50f;   // below the settled rest level
  float keyOnDipVolts   = 0.20f;
  float crankAmps       = 50.0f;   // |I| that only a starter draws
  float accessoryAmps   = 2.0f;
  float restingAmps     = 0.5f;
  float restSeconds     = 300.0f;  // quiet this long before OCV is trusted
};

class Classifier {
 public:
  explicit Classifier(Thresholds t = {}) : th_(t) {}

  State state() const { return s_; }
  float restedSeconds() const { return rested_; }
  /**
   * Has the engine run within the last 120 s of quiet (a crank or a charging
   * voltage, not yet cleared by the stall rule below)? The load-transition log
   * rows (LogTrigger.h, 0.34.0 B5.2) fire only when this is false.
   */
  bool engineOn() const { return engine_on_; }
  /** The settled no-load level a dip is measured against. NaN until known. */
  float restVolts() const { return rest_v_; }

  /**
   * Fold in one reading. dt in seconds. Returns the state AFTER this sample.
   *
   * ⚠️ CRANKING IS TESTED FIRST AND CHARGING SECOND, AND THE ORDER MATTERS.
   * A starter motor disengaging is immediately followed by the alternator
   * coming up, so both conditions can be momentarily true; taking charging
   * first would end the crank early and truncate the waveform that the whole
   * product is built to capture.
   */
  State update(float volts, float amps, float dt) {
    if (!isfinite(volts) || !(dt > 0.0f)) return s_;
    const float ia = isfinite(amps) ? fabsf(amps) : 0.0f;

    // The rest reference tracks slowly and ONLY while genuinely quiet, so a
    // long accessory drain cannot drag it down and hide the next crank's dip.
    if (ia < th_.restingAmps && volts < th_.chargingVolts) {
      if (!isfinite(rest_v_)) rest_v_ = volts;
      else rest_v_ += (volts - rest_v_) * fminf(1.0f, dt / 600.0f);
    }

    const float dip = isfinite(rest_v_) ? (rest_v_ - volts) : 0.0f;

    State next;
    if (dip >= th_.crankDipVolts && ia >= th_.crankAmps) {
      next = State::Cranking;
      engine_on_ = true;
      since_crank_ = 0.0f;
    } else if (volts >= th_.chargingVolts) {
      next = State::Charging;
      engine_on_ = true;
      since_crank_ = 0.0f;
    } else if (engine_on_ && volts < th_.runningVolts && ia > th_.accessoryAmps) {
      // ⚠️ A REAL FAULT STATE, NOT A TRANSIENT. The engine has run and the
      // alternator is not holding the bus up, so the car is running off the
      // battery and will not restart. Only reachable after a crank or a
      // charging period, so a parked car with the radio on cannot trip it.
      next = State::RunningNotCharging;
    } else if (ia >= th_.accessoryAmps || dip >= th_.keyOnDipVolts) {
      next = State::KeyOn;
    } else if (ia >= th_.restingAmps) {
      next = State::ParkedActive;
    } else {
      next = State::Resting;
    }

    // The engine is only declared off after a sustained quiet period; a stall
    // at a junction is not the same event as parking.
    if (next == State::Resting || next == State::ParkedActive) {
      since_crank_ += dt;
      if (since_crank_ > 120.0f) engine_on_ = false;
    }

    rested_ = (next == State::Resting) ? (rested_ + dt) : 0.0f;
    s_ = next;
    return s_;
  }

  /** True once the car has been quiet long enough for an OCV window. */
  bool restedEnoughForOcv() const {
    return s_ == State::Resting && rested_ >= th_.restSeconds;
  }

 private:
  Thresholds th_;
  State s_ = State::Unknown;
  float rest_v_ = NAN;
  float rested_ = 0.0f;
  float since_crank_ = 1e9f;
  bool  engine_on_ = false;
};

/**
 * May this pass stand for "the battery as the starter found it" (E45 F1, the SOH
 * gate's counter latch in main.cpp)? Parked or key-on, AND the engine-on hold clear.
 *
 * ⚠️ THE STATE ALONE IS NOT ENOUGH (review R-F1). As the engine catches, a pass at
 * 13.0-13.2 V with more than 2 A of charge classifies KeyOn (under chargingVolts, not
 * RunningNotCharging's sub-13.0 V), 0.65-0.8 s after the trigger on real Camry starts -
 * and by then RunningNotCharging passes had marked the count charged, so that late
 * latch spoiled the figure and the gate fell back to v_rest on 15 of 20 replayed
 * pass phases. engineOn() turns true on the first Cranking pass and stays true through
 * the ramp, so no pass after the starter engaged can latch
 * (test/sohlatch_vectors.cpp replays four real crank waveforms).
 */
inline bool preCrankPass(State s, bool engineOn) {
  return !engineOn && (s == State::Resting || s == State::ParkedActive || s == State::KeyOn);
}

}  // namespace car
