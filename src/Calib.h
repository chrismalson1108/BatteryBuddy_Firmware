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

class CalibClass {
 public:
  // Opens NVS and loads whatever is stored. Missing keys take the defaults
  // below, so a virgin board comes up working rather than reading zero.
  void begin();

  void save();      // write everything back to NVS
  void reset();     // defaults, then save
  void print() const;
  bool stored() const { return stored_; }   // was anything found in NVS?

  // ---- voltage channel -----------------------------------------------------
  // volts = counts * kVoltsPerCount * kVoltageScale * gain + offset
  // gain is a trim around 1.0, NOT the divider ratio - the ratio stays in
  // AdcSense where it is derived from the fitted resistors.
  float voltGain()   const { return v_gain_; }
  float voltOffset() const { return v_off_; }
  void  setVoltGain(float g);
  void  setVoltOffset(float v);

  // ---- current channel -----------------------------------------------------
  float shuntOhms() const { return shunt_; }
  void  setShuntOhms(float r);

  int32_t currentZeroCounts() const { return i_zero_; }
  float   currentZeroTempC()  const { return i_zero_c_; }
  void    setCurrentZero(int32_t counts, float tempC);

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
  void  setCurrentTcCountsPerC(float c);

 private:
  void load();

  float   v_gain_   = 1.0f;
  float   v_off_    = 0.0f;
  float   shunt_    = 0.000100f;   // 100 uOhm, the fitted part
  int32_t i_zero_   = 0;
  float   i_zero_c_ = NAN;         // NAN = never zeroed
  float   i_tc_     = 0.0f;        // counts/degC, 0 = correction off
  bool    stored_   = false;
};

extern CalibClass Calib;
