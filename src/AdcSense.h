// AdcSense - TI ADS131M02-Q1 external ADC: battery voltage + shunt current.
//
// One module per IC, same shape as TempSense: `AdcSenseClass` is the type,
// `AdcSense` the shared instance. main.cpp owns the pin numbers and passes
// them in.
//
//   void setup() { AdcSense.configure(PIN_ADC_MOSI, PIN_ADC_MISO, PIN_ADC_SCLK,
//                                     PIN_ADC_CS, PIN_ADC_READY, PIN_ADC_CLKIN); }
//   void loop()  { AdcSense.poll(); }
//
// WHAT IT MEASURES (both channels sampled SIMULTANEOUSLY - that is the whole
// reason this part is on the board rather than the ESP32's own SAR ADC):
//
//   CH0  current  AIN0P = MAX40056U OUT, AIN0N = MAX40056U REF
//                 The amplifier outputs REF + gain x Vshunt, and the ADC
//                 measures OUT - REF, so wherever REF sits cancels out.
//   CH1  voltage  AIN1P = battery through the R4/R5 divider, AIN1N = AGND
//                 through R6. R6 (931R) is there to match the divider's
//                 933R source impedance, NOT to divide - see kVoltsPerCount.
//
// ⚠️ 0x0000 IS NOT EVIDENCE OF A SHORT. There is no pull-up on ADC_MISO (the
// net is R15.2 and U2.15 only, through a 33R series resistor) and the ESP32
// disables its internal pulls on a pin handed to SPI.begin(). So a floating
// MISO cannot read 0xFFFF here, and every high-impedance fault - open DOUT
// joint, CS not arriving, unpowered digital core, dead die - reads 0x0000
// exactly like a genuine short to ground does. Use selfTest(), which applies
// its own pull-up and pull-down and CAN tell those apart. V2 should carry a
// 100k pull-up on ADC_MISO so that the distinction means something.
//
// ⚠️ CLKIN MUST BE RUNNING BEFORE THE FIRST SPI BYTE. The ADS131M02-Q1 clocks
// its serial interface from CLKIN ("An LVCMOS clock must be provided at the
// CLKIN pin continuously when the device is running in normal operation",
// datasheet 8.3.5). With no clock the part is not slow or wrong, it is mute -
// every read comes back 0x0000 or 0xFFFF and it looks like a dead chip or a
// wiring fault. configure() therefore starts the LEDC clock first, always.
//
// Datasheet: ADS131M02-Q1, SBASAE7, August 2022.

#pragma once
#include <Arduino.h>

#include "VoltScale.h"   // kDividerRatio, kPgaLoadingTrim, kVoltageScale
#include "CalibPolicy.h" // calpol::ZeroMode - which refusals a zero may waive (0.37.0)

class AdcSenseClass {
 public:
  // ---- one-time setup -----------------------------------------------------
  // Starts CLKIN, brings up SPI, resets the ADC and verifies it answered.
  // Returns true when the device acknowledged the reset AND reported a
  // plausible ID. Call once from setup().
  /**
   * Re-run configure() with the pins it was first given.
   *
   * Everything configure() needs is already stored on the object (cs_, drdy_,
   * miso_, mosi_, sclk_, clkin_), so recovery does not need the caller to
   * remember anything - which matters, because the caller here is poll()'s
   * watchdog and not setup().
   */
  bool reinit();

  bool configure(uint8_t mosi_pin, uint8_t miso_pin, uint8_t sclk_pin,
                 uint8_t cs_pin, uint8_t drdy_pin, uint8_t clkin_pin);

  bool isOnline() const { return online_; }
  // The part answered but will not hold kAdcClockReg. Offline, and NOT the OTA
  // confirm's "no ADC on this board": it must not confirm an image (OtaPolicy.h).
  bool clockRefused() const { return clockRefused_; }
  // Read CLOCK on the sampler path, reinit if it is not ours (RateWatch,
  // CrankRecord.h). True when it re-initialised.
  bool recheckClock();
  uint8_t drdyPin() const { return drdy_; }   // Sampler attaches its interrupt here

  // ---- measurements -------------------------------------------------------
  // sample() reads one conversion frame. Returns false if DRDY never asserted
  // within the timeout (which is the symptom of a stopped CLKIN). volts() and
  // amps() return the most recent good frame, or NAN before there is one.
  bool  sample();

  // Same conversion read as sample(), but WITHOUT waiting for DRDY - the caller
  // already knows a conversion is ready because the DRDY interrupt told it so.
  // Waiting again would burn a whole sample period per sample and cap the
  // achievable rate at half the ADC's. Only Sampler should use this.
  bool  sampleNoWait();
  float volts() const;        // battery volts at the connector
  float amps() const;         // shunt current, + into the battery (charging)
  float shuntMillivolts() const;   // raw drop across the shunt, for sanity checks

  int32_t rawCurrentCounts() const { return raw_i_; }   // signed 24-bit
  int32_t rawVoltageCounts() const { return raw_v_; }

  // ---- calibration --------------------------------------------------------
  // Average n frames with NO current flowing and keep the result as the zero.
  // The amplifier's own offset plus the ADC's is worth real amps once divided
  // by a 100 uOhm shunt, so this is measured, never assumed.
  // Measures the zero AND stamps the board temperature it was taken at, both
  // into NVS. Never call this automatically at boot: on a live vehicle it
  // would record whatever the alternator is pushing as "no current".
  // mode (0.37.0, CalibPolicy.h): Strict = console `zero` / BLE ZeroCurrent;
  // AllowNoTemp = BLE ZeroCurrentNoTemp, the temperature refusal waived and
  // the offset band NOT; Force = console `zero force` only, both waived.
  bool  zeroCurrent(uint16_t n = 256, calpol::ZeroMode mode = calpol::ZeroMode::Strict);
  int32_t currentZeroCounts() const;        // as stored
  int32_t effectiveZeroCounts() const { return zeroNow_; }   // temp-corrected

  // `zero measure [n]` (0.34.0, B3.6): average n raw frames and PRINT the
  // offset - counts, mA at the current shunt, the cached median temperature,
  // counts relative to the stored zero, and the itc it implies when the board
  // is 10 degC or more from the zero's stamp. ⚠️ STORES NOTHING: no Calib
  // setter, no zeroNow_, no NVS. It is how the offset is read at a second
  // temperature without overwriting the zero (plan P6).
  bool  measureZero(uint16_t n);

  // Seconds the temperature correction has HELD the last corrected zero on an
  // unusable temperature since boot (ZeroTemp.h), and whether it holds now.
  uint32_t zeroHeldS() const { return zeroHeldMs_ / 1000u; }
  bool     zeroHolding() const { return zeroHolding_; }

  // One-point voltage gain trim. Apply a KNOWN voltage to the battery input,
  // pass it in, and the measured error becomes Calib's gain. Averages n frames.
  // ⚠️ Only worth doing against a reference BETTER than the divider, which is
  // 0.05% thin film - a handheld DMM at +/-(0.5% + 2 digits) is ten times worse
  // and calibrating to it makes the board worse. calibrateVolts() says so if
  // the correction it computes is larger than the divider's own tolerance.
  bool  calibrateVolts(float applied_volts, uint16_t n = 64);

  // Re-derive the temperature-corrected zero now. poll() does this at 1 Hz, but
  // poll() only runs while `mon` is on - so `mon off`, a documented bring-up
  // mode, used to freeze the correction silently and leave every `read` using
  // a stale zero. Any path that reports a current outside poll() calls this.
  void  refreshZeroForTemperature() { updateZeroForTemp(); }

  // The same correction from a temperature the caller already has - normally
  // TempSense.cachedCelsius(), which TempSense.poll() refreshes about once a
  // second. ⚠️ USE THIS ONE FROM loop(). The parameterless form reads the
  // sensor (a ping plus a read, on a bus whose mutex is taken with
  // portMAX_DELAY), and calling it every loop pass put back ~100 I2C
  // transactions a second - the load TempSense.cpp's poll() comment records
  // removing - to track a value that moves over minutes. Same -45..130 C bound;
  // NAN or out-of-range HOLDS the last corrected zero (0.34.0, ZeroTemp.h).
  void  refreshZeroForTemperature(float cachedCelsius) {
    updateZeroForTempAt(cachedCelsius);
  }

  // ---- power ---------------------------------------------------------------
  // STANDBY drops the analog supply from 1.8 mA to 0.3 uA and the digital from
  // 270 uA to 1 uA. On a parked car that is not a rounding error: the whole
  // board is about 13 mA off the battery, which is 9.4 Ah over a 30-day park.
  // Conversions stop while in standby; wake() resumes them.
  bool standby();
  bool wake();
  bool isAwake() const { return awake_; }

  // ---- frame integrity ------------------------------------------------------
  // The device CRCs every output frame and it cannot be turned off. Until the
  // driver checked it, a garbled frame read as a plausible measurement - which
  // on a board with mis-wired SPI or a stopped CLKIN is the worst thing this
  // code could do. configure() probes which CRC variant the part is actually
  // using and only then arms enforcement; an unproven CRC never blocks bring-up.
  uint32_t crcOkCount()  const { return crcOk_; }
  uint32_t crcBadCount() const { return crcBad_; }
  uint32_t crcWorstRun() const { return crcWorst_; }
  bool     crcProven()   const { return crcProven_; }
  bool     crcEnforced() const { return crcEnforce_; }
  void     setCrcEnforce(bool on) { crcEnforce_ = on; }
  bool     lastFailWasCrc() const { return lastFailCrc_; }
  // How many times the zero-frame watchdog has re-initialised the part since
  // boot (poll() and the sampler path together), saturating at 255 - the
  // Config packet carries it in one spare byte so the app can record it.
  uint8_t  reinits() const { return reinits_ > 255 ? 255 : static_cast<uint8_t>(reinits_); }
  void     printCrc();
  void     setClkin(bool on);   // stop/start CLKIN, to prove it with a DMM
  void     printRawFrame();     // dump the 12 received bytes verbatim

  // ---- bring-up diagnostics --------------------------------------------------
  // "The ADC did not answer" has several causes that all read 0x0000, and the
  // log cannot tell them apart. These three separate them with no scope, no
  // probe and no extra hardware - which is the whole constraint on this bench.
  //
  //   selfTest()   asks the two nets the PART drives (MISO, DRDY) whether
  //                anything is driving them, and prints a verdict.
  //   bitBangId()  clocks a frame by hand at ~60 kHz, bypassing the SPI
  //                peripheral, to rule the peripheral itself in or out.
  //   probeNets()  holds each net the ESP32 drives at a known level, long
  //                enough to get a multimeter on the far end at the chip.
  void     selfTest();
  uint16_t bitBangId();
  void     probeNets();

  // bridgeTest() hunts SOLDER BRIDGES electrically. U2 is a TSSOP-20 on 0.65 mm
  // pitch, hand-soldered and then reworked, and pins 12..17 - CS, DRDY, SCLK,
  // DOUT, DIN, CLKIN - are six CONSECUTIVE pins that are also exactly the six
  // the ESP32 can reach. So every adjacent pair in the highest-risk run is
  // testable from firmware, and the test works even if the die is dead: it is
  // measuring copper and solder, not silicon.
  void     bridgeTest();

  // ---- raw register access ------------------------------------------------
  uint16_t readRegister(uint8_t addr);
  bool     writeRegister(uint8_t addr, uint16_t value);   // verifies by reading back

  // ---- loop service + logging (-> LOG) ------------------------------------
  // Call every loop(). Self-rate-limited (~1 Hz): takes a frame, raises or
  // clears Fault(FaultId::Adc), and reprints the status block when a reading
  // moves or the link state changes.
  void poll();

  void printStatus();      // the ---- separated debug block, unconditional
  void printRegisters();   // ID / STATUS / MODE / CLOCK / GAIN1, decoded

 private:
  void    probeCrc();                                 // learn the part's CRC variant
  bool    frame(const uint8_t *tx, uint8_t *rx);      // one 4-word SPI frame
  uint16_t transact(uint16_t cmd);                    // command, then read its response
  bool    waitDrdy(uint32_t timeout_us);

  uint16_t bitBangFrame(uint16_t cmd, uint8_t *rx_out);

  uint8_t cs_ = 0, drdy_ = 0, clkin_ = 0;
  uint8_t miso_ = 0, mosi_ = 0, sclk_ = 0;   // kept for the diagnostics above
  bool    online_   = false;
  bool    clockRefused_ = false;
  bool    writeClock();           // kAdcClockReg, up to 3 tries; false and clockRefused_ if none read back
  bool    awake_    = true;
  // Consecutive good frames whose data words were both exactly zero. See the
  // watchdog in poll(); a real conversion carries LSB noise, so a run of exact
  // zeros on BOTH channels is a configuration fault, not a measurement.
  uint16_t zeroRun_ = 0;
  uint16_t zeroRunFast_ = 0;   // the same run, counted on the sampler path
  uint16_t reinits_ = 0;
  bool    haveData_ = false;
  void    updateZeroForTemp();    // re-derive zeroNow_ from Calib + TempSense.cachedCelsius() (no bus traffic)
  void    updateZeroForTempAt(float celsius);   // ... from a temperature given
  bool    zeroTempCorrectionOn() const;         // tempco set AND a stamp recorded

  int32_t raw_i_ = 0, raw_v_ = 0;
  int32_t zeroNow_ = 0;           // Calib's zero, corrected for temperature drift
  uint32_t zeroHeldMs_ = 0;       // time spent holding zeroNow_ on an unusable temperature
  uint32_t zeroLastMs_ = 0;       // millis() at the last correction
  bool     zeroHolding_ = false;  // the last correction held
  uint16_t crcPoly_     = 0x1021; // CCITT; probeCrc() may adopt ANSI
  uint8_t  crcCover_    = 9;      // bytes of the frame the CRC covers
  bool     crcEnforce_  = false;  // armed ONLY by a frame the part actually sent
  bool     crcProven_   = false;
  uint32_t crcOk_       = 0;
  uint32_t crcBad_      = 0;
  uint32_t crcRun_      = 0;      // current consecutive-bad run
  uint32_t crcWorst_    = 0;      // worst run seen
  uint16_t crcLastRx_   = 0;
  uint16_t crcLastCalc_ = 0;
  bool     lastFailCrc_ = false;  // last sample() failure was CRC, not DRDY
  float   lastLogV_ = NAN;        // last voltage printStatus() reported
  uint32_t lastPollMs_ = 0;       // poll() rate-limit clock
};

extern AdcSenseClass AdcSense;   // the one shared instance
