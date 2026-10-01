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
// Built on the TempSensors_NXP_Arduino library (P3T1755 class). Register/bit
// details: P3T1755 datasheet Rev 1.3, section 7.5.

#pragma once
#include <Arduino.h>

class P3T1755;   // fwd decl - keeps the library header out of main's include path

class TempSenseClass {
 public:
  // ---- one-time setup -----------------------------------------------------
  // Start the shared I2C bus, probe the sensor, and print the status block
  // once. The P3T1755 powers up ready (continuous conversion, 12-bit, 55 ms) so
  // nothing else is configured - setup stays fast. Call once from setup().
  // Returns true when the sensor ACKs at i2c_addr (0x48..0x4F straight-binary,
  // datasheet Table 4).
  bool configure(uint8_t sda_pin, uint8_t scl_pin, uint8_t i2c_addr,
                 uint32_t i2c_hz = 400000UL);

  bool isPresent();          // ping the bus right now
  bool isOnline() const;     // result of the most recent probe/read

  // ---- temperature -------------------------------------------------------
  float readCelsius();       // NAN if not configured / not responding

  /**
   * The last value poll() fetched, with no bus traffic at all.
   *
   * Prefer this everywhere the reading does not have to be this instant's.
   * Board temperature moves over minutes and poll() refreshes about once a
   * second; readCelsius() costs two I2C transactions and can block on a mutex
   * held by another task.
   *
   * NAN before the first successful poll and whenever the most recent poll
   * found the sensor offline - never a stale reading from before it dropped.
   */
  float cachedCelsius() const { return lastC_; }
  float readFahrenheit();    // NAN likewise
  int16_t readRaw();         // sign-extended 12-bit count, 1 LSB = 0.0625 C

  // ---- conversion / power (Conf register bits R1:R0, SD, OS) ------------
  void setConversionTime(uint16_t ms);   // 28, 55, 110 or 220 (default 55)
  void shutdown();                       // SD = 1: stop converting, bus stays up
  void startContinuous();                // SD = 0 (POR default)
  float readOneShot();                   // one conversion while shut down

  // ---- raw register escape hatch -------------------------------------
  uint8_t  readConfigRegister();
  void     writeConfigRegister(uint8_t value);
  uint16_t readRegister16(uint8_t pointer);          // 0=Temp 2=T_LOW 3=T_HIGH
  void     writeRegister16(uint8_t pointer, uint16_t value);

  // ---- loop service + logging (-> LOG) -----------------------------
  // Call every loop(). Self-rate-limited (~1 Hz) so it's cheap to call often:
  // pings the sensor, raises/clears Fault(FaultId::TempSense), and reprints the
  // status block when TempC moves or the link state changes. Quiet otherwise.
  void poll();

  // Whether poll() prints its status block on a change. The READ must happen
  // whatever `mon` says - the estimators' temperature is cachedCelsius(), and
  // gating poll() on the monitor froze it at the bench value for a whole
  // `mon off` drive - so main.cpp calls poll() every pass and hands the
  // monitor flag to this instead. Default on, the behaviour before it existed.
  // Faults are raised either way; only the printing is gated.
  void setVerbose(bool on) { verbose_ = on; }

  void printStatus();        // the ---- separated debug block, unconditional
  void printConfig();        // decode the Conf register

 private:
  P3T1755* dev_    = nullptr;
  uint8_t  addr_   = 0;
  bool     online_ = false;
  float    lastLogC_ = NAN;   // last temperature printStatus() reported
  float    lastC_    = NAN;   // last value poll() fetched - see cachedCelsius()
  uint32_t lastPollMs_ = 0;   // poll() rate-limit clock
  bool     verbose_ = true;   // print on change - see setVerbose()

  bool ok();                  // dev_ != null && ping(); updates online_
  uint16_t convDelayMs();     // wait for one conversion, from the R1:R0 bits
};

extern TempSenseClass TempSense;   // the one shared instance
