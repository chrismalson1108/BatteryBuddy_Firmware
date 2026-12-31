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
#include "ZeroGuard.h"
#include "CalibPolicy.h"   // the provenance rules (0.34.0, B3.6), host-tested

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
  // `verified` is `cal shunt <ohm> --ref`: the value was checked against a
  // reference. A plain `cal shunt` clears it (Config byte 28 bit 3).
  bool  setShuntOhms(float r, bool verified = false);
  bool  shuntVerified() const { return prov_.shuntVerified; }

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
  // force: the band override - calpol::waivesBand(mode), true for `zero force`
  // on the console only (ZeroMode::Force) - see src/ZeroGuard.h.
  // forcedNoTemp: the zero has no usable temperature and was stored only
  // because of `zero force` - ZERO_FORCED is set even inside the band
  // (calpol::zeroTempVerdict, 0.34.0 B5.2).
  bool    setCurrentZero(int32_t counts, float tempC, bool force = false, bool forcedNoTemp = false,
                          bool benchOverride = false);
  // 0.49.0: a zero taken from the car's own rest (AutoZero.h; ZeroStore.cpp is the
  // only caller). Always stamped: refused without a usable temperature. Refused
  // outside the offset band unless `beyondBand` says autozero::judge reached it by
  // small steps from a standing zero, and past the 2 A ceiling whatever it says.
  // Sets ZERO_AUTO, clears ZERO_FORCED. Does NOT move the calibration date
  // (calpol::onAutoZero says why), and neither does setCurrentTcAuto below.
  bool    setCurrentZeroAuto(int32_t counts, float tempC, bool beyondBand);
  bool    zeroAuto() const { return prov_.zeroAuto; }

  // The band is in ZeroGuard.h, with the bench measurement that set it. It
  // used to be 2000 here, derived from the amplifier alone, and it refused
  // every real zero on the one board measured.
  static constexpr int32_t kMaxPlausibleZeroCounts = zeroguard::kMaxPlausibleZeroCounts;

  // Offset drift, in ADC COUNTS per degree C. Counts rather than amps on
  // purpose: the MAX40056's 500 nV/degC is referred to its input, so it scales
  // through the gain exactly as signal does and the counts figure is the same
  // whatever shunt is fitted (datasheet typical: 500 nV * 10 / 143.05 nV = 35
  // counts/degC; MEASURED 9.4-11.0 mA/degC = about 66-77 counts/degC on the
  // two boards).
  //
  // ⚠️ DEFAULT IS ZERO - no correction - and that is deliberate. The datasheet
  // gives the MAGNITUDE of the drift and not its SIGN, which is per-part. A
  // correction applied with the wrong sign doubles the error it was meant to
  // remove. Measure it on the bench (zero cold, warm the board, read the
  // apparent current, divide) and set it with `cal itc`.
  float currentTcCountsPerC() const { return i_tc_; }
  bool  setCurrentTcCountsPerC(float c);
  // 0.49.0: the tempco fitted from rest (AutoZero.h). The same bound; sets ITC_AUTO,
  // which `cal itc` clears.
  bool  setCurrentTcAuto(float c);
  bool  itcAuto() const { return prov_.itcAuto; }

  // ---- board temperature (0.39.0) ----------------------------------------
  // degC ADDED to the P3T1755's reading (TempSense::cachedCelsius() and
  // readCelsius()), fitted by `cal temp <degC>` / BLE CalTemp 0x1C against a
  // reference. |offset| <= 10 degC.
  // ⚠️ DEFAULT IS ZERO - no correction - and that is deliberate, as for the
  // tempco above: one board read about 2 degC high, but nothing says every
  // part errs the same way, so no sign or size is assumed. Measure it.
  float tempOffsetC() const { return t_off_c_; }
  bool  setTempOffsetC(float c);

  // Does the stored zero rest on `zero force` - past the band (AcceptForced),
  // or with no usable board temperature (unstamped, B5.2)? The next unforced
  // zero clears it (Config byte 28 bit 4).
  bool  zeroForced() const { return prov_.zeroForced; }

  // The board's own supply current, measured by P7 (`cal self <mA>`), 0 = not
  // measured. ⚠️ 0.34.0 SUBTRACTS IT ONLY UNDER selfCurrentSet() - Config byte
  // 28 bit 5, true only when `--bypass` recorded that the path test found it
  // bypassing the shunt (amendment C15) - and then from the SOC count and the
  // trip sums, never the park figure (B4.7, main.cpp setSelfCurrent). A value
  // measured without `--bypass` is reported and never subtracted.
  float selfCurrentA() const { return prov_.selfA; }
  bool  selfCurrentBypass() const { return prov_.selfBypass; }
  bool  selfCurrentSet() const { return calpol::selfCurrentSet(prov_); }
  bool  setSelfCurrent(float amps, bool bypassConfirmed);

  /* ---- provenance -------------------------------------------------------- *
   * ⚠️ A CALIBRATION WITH NO DATE IS A CALIBRATION NOBODY CAN TRUST. The
   * values were stored and the circumstances were not, so there was no way to
   * answer "was this board ever calibrated, or is it running the compiled-in
   * defaults?" - and the defaults are plausible numbers that produce plausible
   * readings, which is the worst kind of wrong. complete() is what the app
   * gates commissioning on.
   * ------------------------------------------------------------------------ */
  uint32_t calibratedAt() const { return prov_.calAt; }
  // ⚠️ STAMPED BY EVERY SUCCESSFUL `cal volts`, ZERO (console or BLE), `cal
  // shunt` AND `cal itc`, in the same save as the value (0.34.0, B3.6) - it had
  // no caller before. calpol::stampEpoch: 0, "no date", while the clock has not
  // been synced by the phone since power-on; never the previous date.
  uint32_t stampNow() const;

  /**
   * Has this board had the calibration that cannot be defaulted?
   *
   * ⚠️ ONLY ONE OF THESE TWO IS GENUINELY PER-BOARD, AND IT IS THE ZERO.
   * This comment claimed the opposite until 2026-09-25 and the correction is
   * worth keeping, because the wrong version argues for a bench pass on every
   * install and the right one does not.
   *
   * Sort the error by what varies. GAIN is set by the schematic: the divider
   * ratio, the PGA loading (now compiled into kVoltageScale - see AdcSense.h),
   * the MAX40056U's fixed 10 V/V, and a shunt that is one part number for the
   * whole project. Every board built from these files has the same gain by
   * construction, and what is left is the TOLERANCE of R4 and R5, which are
   * ERA-8A and RNCF - precision thin film, not the 1% thick film the old
   * comment costed at eighteen points of SOC. Check a board against a meter
   * and it should already agree; if it does not, something is wrong with that
   * board and the trim is hiding a fault rather than calibrating one.
   *
   * OFFSET does not work that way. The MAX40056U's input offset is +/-20 uV
   * worst case, it divides by the shunt exactly as signal does, and at 100
   * uOhm that is +/-200 mA - larger than the entire parasitic draw it exists
   * to measure. It is per-part, it has no nominal value to compile in, and no
   * amount of design care removes it. It is also cheap to fix: open the shunt
   * circuit, type `zero`, done.
   *
   * So the bench procedure is one required step and one check, not two
   * calibrations - and voltsCalibrated() is retained as the record of whether
   * the check was ever actually performed, which is a different question from
   * whether the board reads correctly.
   */
  bool complete() const { return v_calibrated_ && zeroed_; }
  // Set by setVoltGain() - a successful `cal volts` - and cleared by reset().
  // ⚠️ Only since 0.28: before that nothing set it, so a board calibrated on
  // older firmware reads false here until `cal volts` is run again. A false
  // flag with a trim other than exactly 1.0 is that case; print() says so.
  bool voltsCalibrated() const { return v_calibrated_; }

 private:
  void load();
  // v1 -> v2 NVS migration; see the long note on the definition.
  void migrateStoredTrim(uint32_t from);
  // Current-magic boards the old migration already damaged; see the definition.
  void repairMigratedDefault();
  calpol::Provenance prov_;        // calibratedAt, shunt verified, zero forced, self-current
  bool     v_calibrated_ = false;

  float   v_gain_   = 1.0f;
  float   v_off_    = 0.0f;
  float   shunt_    = kDefaultShuntOhms;
  int32_t i_zero_   = 0;
  float   i_zero_c_ = NAN;         // NAN = no temperature recorded with the zero
  bool    zeroed_   = false;       // did anyone ever actually run `zero`?
  float   i_tc_     = 0.0f;        // counts/degC, 0 = correction off
  // One 32-bit store, written by loopTask only, read by every task that calls
  // TempSense.cachedCelsius() - atomic on Xtensa, like TempSense's lastC_.
  volatile float t_off_c_ = 0.0f;  // degC added to the temperature reading, 0 = off
  bool    stored_   = false;
};

extern CalibClass Calib;
