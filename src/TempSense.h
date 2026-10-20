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
  bool configure(uint8_t sda_pin, uint8_t scl_pin, uint8_t i2c_addr,
                 uint32_t i2c_hz = 400000UL);

  bool isPresent();          // ping the bus right now (address ACK only)
  bool isOnline() const;     // did the most recent poll()'s temperature read succeed

  // ---- temperature -------------------------------------------------------
  // NAN if not configured, if the read fails at ANY phase (address or data),
  // or while the stuck-reading detector holds the sensor stuck - never a
  // value the bus did not just deliver.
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
   */
  float cachedCelsius() const { return lastC_; }
  float readFahrenheit();    // NAN likewise
  int16_t readRaw();         // sign-extended 12-bit count, 1 LSB = 0.0625 C; INT16_MIN on a failed read

  // ---- stuck-reading detector (TempStuck.h) ------------------------------
  // main.cpp says whether the engine is running before each poll(); the
  // detector's 30-minute rule only counts that time.
  void setEngineRunning(bool on) { engineRunning_ = on; }
  // True while the raw reading is held stuck: readCelsius()/cachedCelsius()
  // are NaN, Fault(TempSense) is raised and RawState byte 2 carries
  // live::kRawTempStuck. Written by poll() (and configure()) on the loop task
  // only. The detector behind it survives an ESP32 reset in RTC memory.
  bool stuck() const { return stuck_; }
  // Rewrite the power-on Conf (0x28: continuous, 55 ms, SD = 0, OS = 0) and
  // read it back. poll() calls it on a trip and every 10 min while stuck;
  // `temp reinit` on the console calls it by hand. True when the write landed
  // and the read-back shows the part converting.
  bool reinit();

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

 private:
  P3T1755* dev_    = nullptr;
  uint8_t  addr_   = 0;
  bool     online_ = false;
  float    lastLogC_ = NAN;   // last temperature printStatus() reported
  float    lastC_    = NAN;   // last value poll() fetched - see cachedCelsius()
  uint32_t lastPollMs_ = 0;   // poll() rate-limit clock
  bool     verbose_ = true;   // print on change - see setVerbose()

  tempstuck::Detector det_;   // poll() and configure() only (loop task)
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
  bool writeConf(uint8_t conf);      // true when ACKed
  uint16_t convDelayMs();            // wait for one conversion, from the R1:R0 bits
};

extern TempSenseClass TempSense;   // the one shared instance
