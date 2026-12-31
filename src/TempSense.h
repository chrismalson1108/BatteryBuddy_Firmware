// TempSense - NXP P3T1755DP board-temperature sensor (I3C/I2C, driven as I2C).
//
// One module per IC. Every P3T1755 operation we use is a method on the shared
// `TempSense` object (Arduino style: `TempSenseClass` is the type, `TempSense`
// the instance - like `Wire` / `SPI`). main.cpp owns the pin numbers and passes
// them in.
//
//   void setup() { TempSense.configure(PIN_TEMP_SDA, PIN_TEMP_SCL, TEMP_ADDR); }
//   void loop()  { TempSense.poll(); }
//
// The P3T1755 ALERT pin is NOT wired on the Battery Buddy board, so the alert
// side of the chip (T_LOW/T_HIGH limits, comparator/interrupt mode, polarity,
// fault queue) is not exposed here - do any over-temperature reaction in
// firmware against readCelsius(). Reach those registers through the raw
// accessors below only if that changes.
//
// Built on the TempSensors_NXP_Arduino library (P3T1755 class) for the bus
// probe only. EVERY REGISTER READ AND WRITE GOES THROUGH I2cRegs.h, which can
// say it failed - the library's read_r16() returns an uninitialised buffer
// when the data phase fails, and its temp() divides that by 256 (0.33.0; see
// I2cRegs.h). Register/bit details: P3T1755 datasheet Rev 1.3, section 7.5.
//
// A reading is published only while TempStuck.h says the sensor is still
// measuring: a raw value that has not moved one LSB for 30 min of engine
// running, or 3 h at any time, is withheld as NaN until it moves (0.33.0).
//
// ⚠️ ONE READER, ONE VALUE (0.34.0, TEM-3). poll() is the only code that reads
// the Temp register for a consumer; it publishes the median of the last 3 good
// counts as cachedCelsius(), and the crank record, every log row, every
// telemetry push and the current zero's stamp all take that value. Before, each
// read the sensor itself at its own moment, so one garbage transfer (the
// field's 41.25 C) landed in whichever consumer happened to read it.
// readCelsius() remains for the console's instant `read` only.

#pragma once
#include <Arduino.h>

#include "TempStuck.h"

class P3T1755;   // fwd decl - keeps the library header out of main's include path

class TempSenseClass {
 public:
  // ---- one-time setup -----------------------------------------------------
  // Start the shared I2C bus, probe the sensor, and print the status block
  // once. The P3T1755 powers up ready (continuous conversion, 12-bit, 55 ms),
  // but an ESP32 reset does not power-cycle it, so a part left in shutdown
  // (Conf SD=1) is restarted here - the only register write setup makes, and
  // only when it is needed. Call once from setup(). Returns true when a
  // temperature read succeeds at i2c_addr (0x48..0x4F, datasheet Table 4).
  //
  // afterSleepTest (0.48.0): this boot is the wake from SleepMode's deep sleep,
  // which shut the part down itself (SD = 1) before cutting the rail. If the
  // I2C pull-ups held it up through the sleep it is still shut down, and that
  // SD = 1 is ours, not the 2026-10-18 freeze: it is restarted as usual but
  // does NOT trip the stuck latch - unless the restart write fails, which
  // trips it exactly as at any boot.
  bool configure(uint8_t sda_pin, uint8_t scl_pin, uint8_t i2c_addr,
                 uint32_t i2c_hz = 400000UL, bool afterSleepTest = false);

  bool isPresent();          // ping the bus right now (address ACK only)
  bool isOnline() const;     // did the most recent poll()'s temperature read succeed

  // ---- temperature -------------------------------------------------------
  // NAN if not configured, if the read fails at ANY phase (address or data),
  // or while the stuck-reading detector holds the sensor stuck - never a
  // value the bus did not just deliver. UNFILTERED, and a bus transaction:
  // the console's instant read only. Every consumer uses cachedCelsius().
  float readCelsius();

  /**
   * The last value poll() fetched, with no bus traffic at all.
   *
   * Prefer this everywhere the reading does not have to be this instant's.
   * Board temperature moves over minutes and poll() refreshes about once a
   * second; readCelsius() costs an I2C transaction and can block on a mutex
   * held by another task.
   *
   * NAN before the first successful poll, whenever the most recent poll's
   * read failed, and while the reading is held stuck - never a stale reading
   * from before it dropped.
   *
   * Since 0.34.0 it is the MEDIAN of the last 3 good counts
   * (tempstuck::Filter), and NAN too while the window cannot say (a lone
   * reading, or two that disagree by more than kSpikeC).
   *
   * Since 0.39.0 it includes Calib.tempOffsetC() (`cal temp`), so every
   * consumer - telemetry, log rows, cranks, the zero's stamp - sees the
   * calibrated figure. Defined in TempSense.cpp so this header needs no
   * Calib.h.
   */
  float cachedCelsius() const;
  // One poll() now, whatever its 1 Hz cadence says (0.50.0). For the one consumer
  // that needs the published value before loop() has run a pass: the wake probe
  // of a sleep cycle (SleepMode.cpp), which calls it twice - the median is
  // published from two reads that agree. Everything poll() does, it does.
  void pollNow();
  /**
   * How long ago poll() published the current cachedCelsius(), in ms.
   * Meaningful only while cachedCelsius() is finite. Read on other tasks: the
   * stamp is stored BEFORE the value, so a reader that races poll() can see an
   * older value with a newer stamp (at most one poll period off), never a new
   * value with an old stamp.
   */
  uint32_t cachedAgeMs() const { return millis() - liveMs_; }
  float readFahrenheit();    // NAN likewise
  int16_t readRaw();         // sign-extended 12-bit count, 1 LSB = 0.0625 C; INT16_MIN on a failed read

  // `cal temp <degC>` / BLE CalTemp 0x1C (0.39.0): fit Calib's temperature
  // offset so the reading matches `appliedC`, a reference thermometer at the
  // board. Computed against the UNCORRECTED median (lastC_), never
  // cachedCelsius(), so running it twice converges instead of compounding;
  // a fresh register read must agree with it. Refuses while stuck,
  // offline, with no published reading to check the read against, or for an
  // applied temperature outside -45..85 degC. True when Calib stored it.
  bool calibrateTemp(float appliedC);

  // ---- stuck-reading detector (TempStuck.h) ------------------------------
  // main.cpp says whether the engine is running before each poll(); the
  // detector's 30-minute rule only counts that time.
  void setEngineRunning(bool on) { engineRunning_ = on; }
  // True while the raw reading is held stuck: readCelsius()/cachedCelsius()
  // are NaN, Fault(TempSense) is raised and RawState byte 2 carries
  // live::kRawTempStuck. Written by poll() (and configure()) on the loop task
  // only. The detector behind it survives an ESP32 reset in RTC memory.
  bool stuck() const { return stuck_; }
  // Why stuck() is true: none / engine-30min / any-3h / conf (`temp` prints it).
  tempstuck::Reason stuckReason() const { return det_.reason; }
  // Rewrite the power-on Conf (0x28: continuous, 55 ms, SD = 0, OS = 0) and
  // read it back. poll() calls it on a trip and every 10 min while stuck;
  // `temp reinit` on the console calls it by hand. True when the write landed
  // and the read-back shows the part converting.
  bool reinit();
  // Does this Conf byte say the part is configured as last written? Per part
  // (tempstuck::p3t1755::configOk) - a TMP1075 lays its Conf out differently.
  bool configOk(uint8_t conf) const;

  // ---- conversion / power (Conf register bits R1:R0, SD, OS) ------------
  // Each returns false, and writes nothing, if its read of Conf failed.
  bool setConversionTime(uint16_t ms);   // 28, 55, 110 or 220 (default 55)
  bool shutdown();                       // SD = 1: stop converting, bus stays up
  bool startContinuous();                // SD = 0 (POR default)
  float readOneShot();                   // one conversion while shut down; NAN on any failure

  // ---- raw register escape hatch -------------------------------------
  // Every read reports failure and leaves *out untouched on one.
  bool readConfigRegister(uint8_t* out);
  bool writeConfigRegister(uint8_t value);
  bool readRegister16(uint8_t pointer, uint16_t* out);   // 0=Temp 2=T_LOW 3=T_HIGH
  bool writeRegister16(uint8_t pointer, uint16_t value);

  // ---- loop service + logging (-> LOG) -----------------------------
  // Call every loop(). Self-rate-limited (~1 Hz) so it's cheap to call often:
  // one checked Temp read, the stuck-reading detector, raises/clears
  // Fault(FaultId::TempSense) (no reading, or stuck), and reprints the status
  // block when TempC moves or the link state changes. Quiet otherwise, except
  // that a stuck trip, a recovery and every re-init are always logged.
  void poll();

  // Whether poll() prints its status block on a change. The READ must happen
  // whatever `mon` says - the estimators' temperature is cachedCelsius(), and
  // gating poll() on the monitor froze it at the bench value for a whole
  // `mon off` drive - so main.cpp calls poll() every pass and hands the
  // monitor flag to this instead. Default on, the behaviour before it existed.
  // Faults are raised either way; only the printing is gated.
  void setVerbose(bool on) { verbose_ = on; }

  void printStatus();        // the ---- separated debug block, unconditional
  void printHealth();        // read counters + the stuck detector (`temp`)
  void printConfig();        // decode the Conf register, SD bit first (`temp conf`)
                             // and whether it passes configOk()

 private:
  P3T1755* dev_    = nullptr;
  uint8_t  addr_   = 0;
  bool     online_ = false;
  float    lastLogC_ = NAN;   // last temperature printStatus() reported
  // Both read by other tasks (finishCrank, BLE, Store, AdcSense); one 32-bit
  // store each, written only by poll() - see cachedAgeMs() for the order.
  volatile float    lastC_  = NAN;   // what poll() published - see cachedCelsius()
  volatile uint32_t liveMs_ = 0;     // when it did - see cachedAgeMs()
  uint32_t lastPollMs_ = 0;   // poll() rate-limit clock
  bool     verbose_ = true;   // print on change - see setVerbose()

  tempstuck::Detector det_;   // poll() and configure() only (loop task)
  tempstuck::Filter   filt_;  // poll() only: the last 3 good counts
  // Conf read-back (0.34.0). expectedConf_ follows every ACKed write, so a
  // deliberate setConversionTime() is not mistaken for a fault (plan C26).
  uint8_t  expectedConf_    = tempstuck::p3t1755::kConfPOR;
  uint32_t lastConfCheckMs_ = 0;
  uint32_t confChecks_      = 0;   // read-backs attempted
  uint32_t confReadsFailed_ = 0;   // ...whose read failed (counted; decides nothing)
  uint32_t confTrips_       = 0;   // ...that found SD = 1 or a changed Conf
  int16_t  lastConfSeen_    = -1;  // the last Conf read back, -1 before the first
  // WARNING: A SEPARATE FLAG, NOT det_.stuck, BECAUSE readCelsius() RUNS ON OTHER
  // TASKS (the sampler's finishCrank, BLE telemetry, Store). One byte, written
  // only by poll(), read in one load - atomic on Xtensa, like Live.h's words.
  volatile bool stuck_ = false;
  bool     engineRunning_ = false;
  uint32_t readsOk_     = 0;  // poll() reads that delivered both bytes
  uint32_t readsFailed_ = 0;  // ...that did not (address NACK or data phase)
  uint32_t reinits_     = 0;  // reinit() calls this boot, console included

  bool readTempReg(uint16_t* reg);   // checked: pointer 0, two bytes
  bool readConf(uint8_t* conf);      // checked: pointer 1, one byte
  bool writeConf(uint8_t conf);      // true when ACKed; then expectedConf_ = conf
  uint16_t convDelayMs();            // wait for one conversion, from the R1:R0 bits
  void checkConf(uint32_t now);      // poll(), every tempstuck::kConfCheckMs
};

extern TempSenseClass TempSense;   // the one shared instance
