// Calib - the board's calibration, kept in NVS so it survives a reflash.
//
// Every number here is a property of ONE physical board: the resistors that
// happen to be fitted, the amplifier's own offset, the shunt somebody bolted
// on. None of it belongs in the firmware image, because the same image runs on
// every board and a constant compiled in is a constant that is wrong for all
// but one of them.
//
//   void setup() { Calib.begin(); }          // load, or fall back to defaults
//
// ⚠️ THE CURRENT ZERO IS THE REASON THIS MODULE EXISTS. main.cpp used to call
// zeroCurrent() at every boot, with a comment admitting that is wrong if the
// vehicle is live. On a bench with nothing connected it is harmless. On a car
// it captures whatever the alternator happens to be pushing at the moment the
// board powers up and calls it zero - so the first thing the product does on
// startup is decide that the current it is looking at is no current at all.
// The zero is now measured ONLY when somebody types `zero`, and read back from
// NVS on every boot after that.
//
// Defaults are chosen so an uncalibrated board reads with its nominal design
// constants and nothing silently "corrects" it in the wrong direction.

#pragma once
#include <Arduino.h>

// The shunt's default, defined ONCE. It used to exist twice - as kShuntOhms in
// AdcSense.cpp and again as a literal in Calib - and the AdcSense copy was
// dead: every amp reading came from Calib's. Two literals for one physical
// part is how a "fixed" value goes stale in the half nobody edits.
//
// 100 uOhm bolt-down shunt, chosen 2026-09-24. With the MAX40056U's 10 V/V and
// a +/-1.2 V ADC input that is +/-1200 A full scale and 143.05 uA per count.
constexpr float kDefaultShuntOhms = 0.000100f;

class CalibClass {
 public:
  // Opens NVS and loads whatever is stored. Missing keys take the defaults
  // below, so a virgin board comes up working rather than reading zero.
  void begin();

  // ⚠️ RETURNS FALSE IF THE WRITE DID NOT LAND, and callers must say so. Every
  // Preferences put() returns 0 on failure - a closed store, a read-only
  // handle, a full partition - and the library's own log_e is compiled out at
  // the default CORE_DEBUG_LEVEL of 0, so an unchecked write fails in total
  // silence. The first version of this file dropped all seven return values
  // and printed "(saved)" regardless.
  bool save();
  bool reset();     // defaults, then save
  void print() const;
  bool stored() const { return stored_; }   // was anything found in NVS?

  // ---- voltage channel -----------------------------------------------------
  // volts = counts * kVoltsPerCount * kVoltageScale * gain + offset
  // gain is a trim around 1.0, NOT the divider ratio - the ratio stays in
  // AdcSense where it is derived from the fitted resistors.
  float voltGain()   const { return v_gain_; }
  float voltOffset() const { return v_off_; }
  bool  setVoltGain(float g);
  bool  setVoltOffset(float v);

  // ---- current channel -----------------------------------------------------
  float shuntOhms() const { return shunt_; }
  bool  setShuntOhms(float r);

  int32_t currentZeroCounts() const { return i_zero_; }

  // ⚠️ THESE TWO ARE DIFFERENT QUESTIONS AND MUST NOT BE CONFLATED.
  // hasZero() is "did somebody run `zero`". currentZeroTempC() is "and was a
  // temperature recorded with it", which is NAN when the temp sensor was not
  // answering at the time. The first version used isnan(temp) to mean both, so
  // a perfectly good zero taken with a dead sensor reported itself as "NEVER
  // ZEROED" - advice that, followed in a car with the engine running, records
  // the alternator's current as zero. That is the exact failure this module
  // was written to prevent, reintroduced by an overloaded sentinel.
  bool    hasZero()           const { return zeroed_; }
  float   currentZeroTempC()  const { return i_zero_c_; }
  bool    setCurrentZero(int32_t counts, float tempC);

  // Worst-case MAX40056U offset is +/-20 uV, which through gain 10 is
  // +/-1398 counts. A real zero cannot be far outside that, so anything past
  // this band is current flowing through the shunt while somebody typed
  // `zero` - not an offset.
  static constexpr int32_t kMaxPlausibleZeroCounts = 2000;

  // Offset drift, in ADC COUNTS per degree C. Counts rather than amps on
  // purpose: the MAX40056's 500 nV/degC is referred to its input, so it scales
  // through the gain exactly as signal does and the counts figure is the same
  // whatever shunt is fitted (500 nV * 10 / 143.05 nV = 35 counts/degC).
  //
  // ⚠️ DEFAULT IS ZERO - no correction - and that is deliberate. The datasheet
  // gives the MAGNITUDE of the drift and not its SIGN, which is per-part. A
  // correction applied with the wrong sign doubles the error it was meant to
  // remove. Measure it on the bench (zero cold, warm the board, read the
  // apparent current, divide) and set it with `cal itc`.
  float currentTcCountsPerC() const { return i_tc_; }
  bool  setCurrentTcCountsPerC(float c);

  /* ---- provenance -------------------------------------------------------- *
   * ⚠️ A CALIBRATION WITH NO DATE IS A CALIBRATION NOBODY CAN TRUST. The
   * values were stored and the circumstances were not, so there was no way to
   * answer "was this board ever calibrated, or is it running the compiled-in
   * defaults?" - and the defaults are plausible numbers that produce plausible
   * readings, which is the worst kind of wrong. complete() is what the app
   * gates commissioning on.
   * ------------------------------------------------------------------------ */
  uint32_t calibratedAt() const { return cal_at_; }
  bool setCalibratedAt(uint32_t epoch);

  /**
   * Has this board had the two calibrations that cannot be defaulted?
   *
   * ⚠️ VOLTAGE GAIN IS THE ONE THAT MATTERS MOST, and it is not obvious why.
   * The divider is 14k/1k, so 1% resistors give about 1.4% error - 0.18 V on a
   * 12.6 V battery. The OCV-to-SOC curve spans 11.82 V to 12.80 V for 0 to
   * 100%, which is 0.98 V end to end. So 0.18 V of uncalibrated divider error
   * is EIGHTEEN PERCENT of state of charge, silently, for the life of the
   * install.
   *
   * The current zero is the other: the amplifier's offset divides by the shunt
   * exactly as signal does, so +/-20 uV of VOS at 100 uOhm is +/-200 mA - which
   * is larger than the entire parasitic draw it is meant to measure.
   */
  bool complete() const { return v_calibrated_ && zeroed_; }
  bool voltsCalibrated() const { return v_calibrated_; }

 private:
  void load();
  uint32_t cal_at_ = 0;
  bool     v_calibrated_ = false;

  float   v_gain_   = 1.0f;
  float   v_off_    = 0.0f;
  float   shunt_    = kDefaultShuntOhms;
  int32_t i_zero_   = 0;
  float   i_zero_c_ = NAN;         // NAN = no temperature recorded with the zero
  bool    zeroed_   = false;       // did anyone ever actually run `zero`?
  float   i_tc_     = 0.0f;        // counts/degC, 0 = correction off
  bool    stored_   = false;
};

extern CalibClass Calib;
