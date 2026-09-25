// Continuous state of charge — the CDR's coulomb flowchart, as runnable maths.
//
// PURE, NO ARDUINO, so test/soc_vectors.cpp can run it on a host. Everything
// here is deterministic given (dt, amps, tempC).
//
// ⚠️ THE CDR SAYS THE GAIN LUT "WILL BE DERIVED ... USING MATLAB SIMULINK".
// It does not exist yet. So this ships a SEEDED table plus the CDR's own error
// -learning step, which is the honest shape: start from published lead-acid
// behaviour, then let each measured OCV correct the gains. A LUT invented here
// and presented as derived would be a fiction that looks like data.

#pragma once
#include <math.h>
#include <stdint.h>
#include "Estimate.h"

namespace soc {

/* ------------------------------------------------------------------ *
 * Capacity vs temperature
 * ------------------------------------------------------------------ */

/**
 * Usable capacity as a fraction of the 25 C rating.
 *
 * Lead-acid loses a large part of its capacity cold — this is a different
 * effect from the resistance rise in Estimate.h's tempFactor and must not be
 * confused with it. Seed values from published discharge curves; refined in
 * service by learn().
 */
inline float capacityFactor(float tempC) {
  if (tempC <= -20.0f) return 0.60f;
  if (tempC <=   0.0f) return 0.60f + (tempC - -20.0f) * (0.80f - 0.60f) / 20.0f;
  if (tempC <=  25.0f) return 0.80f + (tempC -   0.0f) * (1.00f - 0.80f) / 25.0f;
  if (tempC <=  40.0f) return 1.00f + (tempC -  25.0f) * (1.02f - 1.00f) / 15.0f;
  return 1.02f;
}

/**
 * Amp-seconds for a FULL charge at this temperature.
 *
 * CDR worked example lives one derivative away: 600 CCA -> 60 Ah, and 1% of
 * that is 2160 As, so a full charge is 216000 As at 25 C.
 */
inline float fullChargeAs(float cca, float tempC) {
  return 3600.0f * est::ahFromCca(cca) * capacityFactor(tempC);
}

/* ------------------------------------------------------------------ *
 * Gains
 * ------------------------------------------------------------------ */

/**
 * Coulombic efficiency, charge and discharge, learned per temperature band.
 *
 * ⚠️ EFFICIENCY, NOT THE CDR's COMBINED G = eta/K_temp. Storing the combined
 * gain bakes the battery's CAPACITY into the table, so the learned LUT stops
 * being valid the moment a different battery is fitted - which on a project
 * that replaces batteries to test SOH is the normal case, not an edge one.
 * Efficiency is dimensionless and transfers; K is recomputed from the rating.
 */
struct Gains {
  // Four temperature bands matching capacityFactor's knees.
  float chg[4] = { 0.70f, 0.80f, 0.90f, 0.88f };   // charge acceptance
  float dsg[4] = { 1.00f, 1.00f, 1.00f, 1.00f };   // discharge is ~lossless in coulombs
};

inline int tempBand(float tempC) {
  if (tempC <= -10.0f) return 0;
  if (tempC <=  10.0f) return 1;
  if (tempC <=  32.0f) return 2;
  return 3;
}

/* ------------------------------------------------------------------ *
 * The tracker
 * ------------------------------------------------------------------ */

/** What one 60-second window accumulated. */
struct Window {
  double asChg = 0.0;      // amp-seconds in  (current > 0)
  double asDsg = 0.0;      // amp-seconds out (current < 0, kept negative)
  double tempSum = 0.0;
  double currSum = 0.0;
  uint32_t n = 0;
  float seconds = 0.0f;

  void add(float amps, float tempC, float dt) {
    if (!(dt > 0.0f) || !isfinite(amps)) return;
    if (amps >= 0.0f) asChg += (double)amps * dt;
    else              asDsg += (double)amps * dt;
    if (isfinite(tempC)) tempSum += tempC;
    currSum += amps;
    n++;
    seconds += dt;
  }
  float tempAvg() const { return n ? (float)(tempSum / n) : NAN; }
  float currAvg() const { return n ? (float)(currSum / n) : NAN; }
  void reset() { *this = Window{}; }
};

class Tracker {
 public:
  void setCapacity(float cca) { cca_ = cca; }
  void setSoc(float pct)      { soc_ = clamp(pct); anchored_ = true; }
  bool anchored() const       { return anchored_; }
  float soc() const           { return soc_; }
  const Gains& gains() const  { return g_; }
  void setGains(const Gains& g) { g_ = g; }

  /** Fold one sample in. dt in seconds. */
  void sample(float amps, float tempC, float dt) {
    w_.add(amps, tempC, dt);
    tripChg_ += (amps > 0.0f) ? (double)amps * dt : 0.0;
    tripDsg_ += (amps < 0.0f) ? (double)amps * dt : 0.0;
  }

  /**
   * Close the 60 s window and advance SOC. Returns the delta applied.
   *
   * CDR: dSOC60 = (A_chg * G_c) + (A_dsg * G_d), with A_dsg negative so the
   * discharge term subtracts on its own.
   */
  float closeWindow() {
    if (w_.n == 0 || !anchored_ || !(cca_ > 0.0f)) { w_.reset(); return 0.0f; }
    const float t = w_.tempAvg();
    const float full = fullChargeAs(cca_, isfinite(t) ? t : 25.0f);
    if (!(full > 0.0f)) { w_.reset(); return 0.0f; }
    const int b = tempBand(isfinite(t) ? t : 25.0f);
    const float d = (float)((w_.asChg * g_.chg[b] + w_.asDsg * g_.dsg[b]) / full) * 100.0f;
    soc_ = clamp(soc_ + d);
    w_.reset();
    return d;
  }

  /**
   * The CDR's error-learning step, run when the car goes off and a true OCV
   * has been established.
   *
   * ⚠️ ONLY THE SIDE THAT DOMINATED THE TRIP IS ADJUSTED. The CDR splits on
   * P_chg = T_chg/(T_chg+T_dsg): below 0.2 the trip was essentially all
   * discharge and only G_d is solvable; above 0.8 only G_c is. In between both
   * are entangled and neither can be attributed - attempting it there would
   * push error from one gain into the other and oscillate.
   *
   * Applied as 0.9*old + 0.1*new, per the CDR.
   */
  void learn(float socTrue, float tempAvg) {
    if (!anchored_ || !(cca_ > 0.0f) || !isfinite(socTrue)) { resetTrip(); return; }
    const double total = tripChg_ - tripDsg_;          // tripDsg_ is negative
    if (!(total > 1.0)) { resetTrip(); return; }
    const float pChg = (float)(tripChg_ / total);
    const float full = fullChargeAs(cca_, tempAvg);
    const float dTrue = socTrue - socAtTripStart_;
    const int b = tempBand(tempAvg);

    if (pChg < 0.2f && tripDsg_ < -1.0) {
      const float implied = (dTrue * full / 100.0f - (float)tripChg_ * g_.chg[b]) / (float)tripDsg_;
      if (isfinite(implied) && implied > 0.2f && implied < 2.0f)
        g_.dsg[b] = 0.9f * g_.dsg[b] + 0.1f * implied;
    } else if (pChg > 0.8f && tripChg_ > 1.0) {
      const float implied = (dTrue * full / 100.0f - (float)tripDsg_ * g_.dsg[b]) / (float)tripChg_;
      if (isfinite(implied) && implied > 0.2f && implied < 2.0f)
        g_.chg[b] = 0.9f * g_.chg[b] + 0.1f * implied;
    }
    resetTrip();
  }

  void startTrip() { resetTrip(); socAtTripStart_ = soc_; }
  double tripChargeAs() const    { return tripChg_; }
  double tripDischargeAs() const { return tripDsg_; }

 private:
  static float clamp(float p) { return p < 0.0f ? 0.0f : (p > 100.0f ? 100.0f : p); }
  void resetTrip() { tripChg_ = 0.0; tripDsg_ = 0.0; }

  Window w_;
  Gains  g_;
  float  cca_ = 0.0f;
  float  soc_ = 50.0f;
  bool   anchored_ = false;
  double tripChg_ = 0.0, tripDsg_ = 0.0;
  float  socAtTripStart_ = 50.0f;
};

}  // namespace soc
