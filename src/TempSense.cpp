// TempSense - NXP P3T1755DP board-temperature sensor (see TempSense.h).
//
// Built on the TempSensors_NXP_Arduino `P3T1755` class (itself derived from
// LM75B / I2C_device) for its address probe, ping(). Every register access is
// I2cRegs.h on `Wire` - the same bus the library object was built on - because
// the library's reads cannot report a failure (see I2cRegs.h). The P3T1755
// also speaks I3C; the ESP32 has no I3C controller, so it runs as a plain I2C
// target on the Wire bus.
//
// Configuration register (Conf, pointer 0x01), POR = 0x28:
//
//   bit 7   6   5   4   3   2    1   0
//       OS  R1  R0  F1  F0  POL  TM  SD
//
//   SD  shutdown          0 = continuous conversion (default)
//   R1:R0 conversion time 00=27.5ms  01=55ms(default)  10=110ms  11=220ms
//   OS  one-shot          write 1 while shut down to take a single reading
//   POL/TM/F1:F0          ALERT-pin behaviour - unused, ALERT is not wired
//
// Registers: Temp 0x00 (RO), Conf 0x01, T_LOW 0x02 (POR 75 C), T_HIGH 0x03
// (POR 80 C). Temp / T_LOW / T_HIGH are 12-bit two's complement, left-justified
// in 16 bits, 1 LSB = 0.0625 C  ->  degC = (int16_t)reg / 256.0.

#include "TempSense.h"

#include <math.h>
#include <Wire.h>
#include <Log.h>
#include <Fault.h>
#include <P3T1755.h>

#include "I2cRegs.h"

TempSenseClass TempSense;   // the shared instance declared in TempSense.h

namespace {

// Register pointers (datasheet Table 6). Temp is tempstuck::kRegTemp, the one
// tempstuck::sample() reads, so there is exactly one definition of it.
constexpr uint8_t REG_CONF = 0x01;

// Conf register bit masks
constexpr uint8_t CONF_SD = 0x01;
constexpr uint8_t CONF_CR = 0x60;   // R1:R0, bits 6:5
constexpr uint8_t CONF_OS = 0x80;
// Power-on Conf: continuous conversion, 55 ms, fault queue 2, comparator,
// ALERT active low (the ALERT bits do nothing here - the pin is not wired).
// This firmware never configures anything else, so it is what reinit() restores.
constexpr uint8_t CONF_POR = 0x28;

const uint16_t kConvMs[4] = {28, 55, 110, 220};   // R1:R0 -> conversion time

// poll() reprints the block when |TempC - last printed| >= this.
// Set to 0.0f to log every 0.0625 C step (noisy near a bit boundary).
constexpr float kLogDeadbandC = 0.1f;

// poll() touches the I2C bus at most this often, however fast loop() spins.
constexpr uint32_t kPollIntervalMs = 1000;

// Short "0x48" form for a byte (lib/Log's Hex always prints 8 digits).
// OK to return the static buffer: LOG copies each arg before the next call.
// NOT twice in one LOG(): both arguments would point at the same buffer.
const char* hexByte(uint8_t v) {
  static char buf[5];
  snprintf(buf, sizeof(buf), "0x%02X", v);
  return buf;
}

uint8_t convTimeCode(uint16_t ms) {
  if (ms <= 40)  return 0;   // 27.5 ms
  if (ms <= 80)  return 1;   // 55 ms
  if (ms <= 160) return 2;   // 110 ms
  return 3;                  // 220 ms
}

uint32_t minutes(uint32_t ms) { return ms / 60000UL; }

/* ---- the detector across a reset (TempStuck.h, "IT SURVIVES A RESET") ----- *
 * RTC SLOW MEMORY, NOT .bss, like CrashReport's crumbs: a panic, a watchdog or
 * a brownout reset leave it as it was; a power-on randomises it, and
 * tempstuck::restore() refuses anything whose magic and check do not match.
 * Written by poll() on the loop task once a second, read once by configure().
 * -------------------------------------------------------------------------- */
RTC_NOINIT_ATTR tempstuck::Saved g_saved;

}  // namespace

// ---------------------------------------------------------------------------
//  checked register access - the only way this file touches a register
// ---------------------------------------------------------------------------

bool TempSenseClass::readTempReg(uint16_t* reg) {
  return readRegister16(tempstuck::kRegTemp, reg);
}

bool TempSenseClass::readConf(uint8_t* conf) {
  return dev_ != nullptr && i2creg::read8(Wire, addr_, REG_CONF, conf);
}

bool TempSenseClass::writeConf(uint8_t conf) {
  return dev_ != nullptr && i2creg::write8(Wire, addr_, REG_CONF, conf);
}

// ---------------------------------------------------------------------------
//  one-time setup
// ---------------------------------------------------------------------------

bool TempSenseClass::configure(uint8_t sda_pin, uint8_t scl_pin,
                               uint8_t i2c_addr, uint32_t i2c_hz) {
  // Built once on the first call; the address is fixed for the sensor's life.
  static P3T1755 device(Wire, i2c_addr);
  dev_  = &device;
  addr_ = i2c_addr;

  Wire.begin(sda_pin, scl_pin, i2c_hz);

  // The P3T1755 powers up in continuous 12-bit mode, which is what we want,
  // and setup normally writes nothing. But the sensor is not reset with the
  // ESP32: a part left shut down (SD=1) by anything at all keeps its last
  // conversion in the Temp register and reads as a perfectly steady
  // temperature for ever - the shape of the 2026-10-18 freeze. So look, and
  // restart it if so.
  uint8_t conf = 0;
  if (readConf(&conf) && (conf & CONF_SD)) {
    const bool wrote = writeConf(static_cast<uint8_t>(conf & ~(CONF_SD | CONF_OS)));
    LOG.field("temperature", "P3T1755 was SHUT DOWN at boot - Conf", hexByte(conf),
              wrote ? "- conversions restarted" : "- restart write FAILED");
    if (wrote) delay(convDelayMs());   // so the read below is a new conversion, not the frozen one
  }

  // Pick up where the last boot left off: a freeze that outlives an ESP32
  // reset is still a freeze. Before printStatus(), so the boot report says so.
  const bool resumed = tempstuck::restore(det_, g_saved, millis());
  stuck_ = det_.stuck;
  if (resumed) {
    char v[96];
    snprintf(v, sizeof(v), "%s raw %d, unchanged %lu min before the reset",
             stuck_ ? "STUCK over a reset -" : "resumed:", (int)det_.count,
             (unsigned long)minutes(det_.runMs));
    LOG.field("", "stuck detector", v);
  }

  uint16_t reg = 0;
  online_ = readTempReg(&reg);
  printStatus();
  if (stuck_) reinit();   // still frozen after a reset that did not power it down: kick it now
  Fault.set(FaultId::TempSense, !online_ || stuck_);
  return online_;
}

bool TempSenseClass::isPresent() {
  return (dev_ != nullptr) && dev_->ping();
}

bool TempSenseClass::isOnline() const {
  return online_;
}

uint16_t TempSenseClass::convDelayMs() {
  uint8_t conf = 0;
  if (!readConf(&conf))
    return kConvMs[1] + 10;
  return kConvMs[(conf & CONF_CR) >> 5] + 10;   // + margin
}

// ---------------------------------------------------------------------------
//  temperature
// ---------------------------------------------------------------------------

float TempSenseClass::readCelsius() {
  // No separate ping: an address NACK fails the checked read just as surely,
  // and it is one bus transaction instead of two. And no value while the
  // detector holds the sensor stuck - a fresh read of a frozen register is
  // the same frozen number.
  if (stuck_)
    return NAN;
  uint16_t reg = 0;
  if (!readTempReg(&reg))
    return NAN;
  return tempstuck::celsiusFromReg(reg);
}

float TempSenseClass::readFahrenheit() {
  const float c = readCelsius();
  return isnan(c) ? NAN : (c * 9.0f / 5.0f + 32.0f);
}

int16_t TempSenseClass::readRaw() {
  uint16_t reg = 0;
  if (!readTempReg(&reg))
    return INT16_MIN;   // outside the 12-bit range, so it cannot be a count
  return tempstuck::countFromReg(reg);
}

// ---------------------------------------------------------------------------
//  stuck-reading recovery
// ---------------------------------------------------------------------------

bool TempSenseClass::reinit() {
  if (dev_ == nullptr)
    return false;
  ++reinits_;
  uint8_t before = 0, after = 0;
  const bool readBefore = readConf(&before);
  const bool wrote      = writeConf(CONF_POR);
  const bool readAfter  = readConf(&after);
  // OS is write-to-trigger and is not part of the verdict; SD must read 0.
  const bool converting = wrote && readAfter && !(after & CONF_SD);

  char was[24], now[24];
  if (readBefore) snprintf(was, sizeof(was), "0x%02X (SD=%u)", before, (unsigned)(before & CONF_SD));
  else            snprintf(was, sizeof(was), "unreadable");
  if (readAfter)  snprintf(now, sizeof(now), "0x%02X (SD=%u)", after, (unsigned)(after & CONF_SD));
  else            snprintf(now, sizeof(now), "unreadable");
  LOG("TempSense: re-init #", reinits_, "- Conf was", was, "; wrote 0x28", wrote ? "ok" : "FAILED",
      "; now", now, converting ? "- converting" : "- NOT confirmed converting");
  if (readBefore && (before & CONF_SD))
    LOG("TempSense:   the part WAS SHUT DOWN - its Temp register had stopped updating");
  return converting;
}

// ---------------------------------------------------------------------------
//  conversion / power
// ---------------------------------------------------------------------------

bool TempSenseClass::setConversionTime(uint16_t ms) {
  uint8_t conf = 0;
  if (!readConf(&conf))
    return false;
  const uint8_t code = convTimeCode(ms);
  const bool ok = writeConf(static_cast<uint8_t>((conf & ~CONF_CR) | (code << 5)));
  LOG("TempSense: conversion time", kConvMs[code], "ms", ok ? "" : "- write FAILED");
  return ok;
}

bool TempSenseClass::shutdown() {
  uint8_t conf = 0;
  return readConf(&conf) && writeConf(static_cast<uint8_t>(conf | CONF_SD));
}

bool TempSenseClass::startContinuous() {
  uint8_t conf = 0;
  return readConf(&conf) && writeConf(static_cast<uint8_t>(conf & ~CONF_SD));
}

float TempSenseClass::readOneShot() {
  uint8_t saved = 0;
  if (!readConf(&saved))
    return NAN;
  const uint8_t base = (saved & ~CONF_OS) | CONF_SD;   // force shutdown, OS clear

  if (!writeConf(base) || !writeConf(base | CONF_OS)) {   // OS = 1 -> one conversion
    writeConf(saved & ~CONF_OS);
    return NAN;
  }
  delay(convDelayMs());

  uint16_t reg = 0;
  const bool ok = readTempReg(&reg);
  writeConf(saved & ~CONF_OS);                        // restore original mode
  return ok ? tempstuck::celsiusFromReg(reg) : NAN;
}

// ---------------------------------------------------------------------------
//  raw register access
// ---------------------------------------------------------------------------

bool TempSenseClass::readConfigRegister(uint8_t* out) {
  return readConf(out);
}

bool TempSenseClass::writeConfigRegister(uint8_t value) {
  return writeConf(value);
}

bool TempSenseClass::readRegister16(uint8_t pointer, uint16_t* out) {   // also readTempReg()
  return dev_ != nullptr && i2creg::read16(Wire, addr_, pointer, out);
}

bool TempSenseClass::writeRegister16(uint8_t pointer, uint16_t value) {
  return dev_ != nullptr && i2creg::write16(Wire, addr_, pointer, value);
}

// ---------------------------------------------------------------------------
//  logging
// ---------------------------------------------------------------------------

void TempSenseClass::printStatus() {
  if (dev_ == nullptr) {
    LOG.field("temperature", "not configured - call TempSense.configure() in setup()");
    return;
  }

  // Reports only; online_ is poll()'s (and configure()'s) to set, so printing
  // the block cannot make poll() see a transition that did not happen.
  if (!dev_->ping()) {
    LOG.field("temperature", "OFFLINE - nothing answered at", hexByte(addr_),
              "(check the wiring and address straps)");
    lastLogC_ = NAN;
    return;
  }

  uint16_t reg  = 0;
  uint8_t  conf = 0;
  const bool haveT = readTempReg(&reg);
  const bool haveC = readConf(&conf);
  if (!haveT) {
    LOG.field("temperature", "P3T1755 answers at", hexByte(addr_),
              "but the temperature read FAILED - no reading");
    lastLogC_ = NAN;
    return;
  }

  const float   c   = tempstuck::celsiusFromReg(reg);
  const float   f   = c * 9.0f / 5.0f + 32.0f;
  const int16_t raw = tempstuck::countFromReg(reg);

  char v[48];
  snprintf(v, sizeof(v), "%.2f C   %.2f F%s", c, f, stuck_ ? "   STUCK - withheld" : "");
  LOG.field("temperature", v);
  if (haveC)
    LOG.field("", "P3T1755 at", hexByte(addr_), "- raw", raw, "counts, conversion",
              kConvMs[(conf & CONF_CR) >> 5], "ms,", (conf & CONF_SD) ? "SHUT DOWN (SD=1)" : "converting");
  else
    LOG.field("", "P3T1755 at", hexByte(addr_), "- raw", raw, "counts, Conf read FAILED");

  lastLogC_ = c;
}

void TempSenseClass::printHealth() {
  const tempstuck::Detector& d = det_;
  LOG("TempSense: reads ok", readsOk_, " failed", readsFailed_,
      " (a failed read is NaN, never the last value)");
  if (d.have) {
    char v[16];
    snprintf(v, sizeof(v), "%.4f", d.count / 16.0f);
    LOG("TempSense: raw", d.count, "(", v, "C ) unchanged for", minutes(d.runMs),
        "min,", minutes(d.runEngineMs), "of it engine running; longest this boot",
        minutes(d.longestRunMs), "min");
  }
  LOG("TempSense: stuck", stuck_ ? "YES - withheld until 3 readings in a row move off it" : "no",
      " trips", d.trips, " recoveries", d.recoveries, " re-inits", reinits_);
  LOG("TempSense: limits - no change for", minutes(tempstuck::kEngineStuckMs),
      "min engine running, or", minutes(tempstuck::kAnyStuckMs), "min at any time");
}

void TempSenseClass::poll() {
  const uint32_t now = millis();
  if (now - lastPollMs_ < kPollIntervalMs)
    return;
  lastPollMs_ = now;

  // One checked transaction. An address NACK fails it as surely as the ping
  // poll() used to make first, and a failed DATA phase - which the ping could
  // not see - now fails it too instead of reading a stale stack buffer.
  // tempstuck::sample() is that read plus the detector, the same code the host
  // suite drives (test/tempstuck_vectors.cpp).
  const tempstuck::Reading r = (dev_ != nullptr)
      ? tempstuck::sample(Wire, addr_, det_, now, engineRunning_)
      : tempstuck::Reading();
  const bool              ok    = r.readOk;
  const int16_t           count = r.count;
  const tempstuck::Step&  s     = r.step;
  if (ok) ++readsOk_; else ++readsFailed_;
  stuck_ = det_.stuck;
  g_saved = tempstuck::save(det_);   // a plain RAM store; survives a reset, not a power-on

  // Always logged, whatever `mon` says: these are rare and they are the
  // evidence for which failure this was.
  if (s.event == tempstuck::Event::Tripped) {
    char v[16];
    snprintf(v, sizeof(v), "%.4f", tempstuck::celsiusFromReg(r.reg));
    LOG("TempSense: STUCK - raw", count, "(", v, "C ) has not changed by one LSB for",
        minutes(det_.runMs), "min (", minutes(det_.runEngineMs),
        "with the engine running). Temperature withheld until it moves; re-initialising.");
  } else if (s.event == tempstuck::Event::Recovered) {
    LOG("TempSense: reading moving again - raw", count, "- temperature valid");
  }
  if (s.reinit) reinit();

  if (ok != online_) {          // report either transition once
    online_ = ok;
    if (verbose_) printStatus();
  }
  // Red status LED matches what we logged: no reading, or a reading we will
  // not publish.
  Fault.set(FaultId::TempSense, !online_ || stuck_);

  if (!s.valid) {               // failed read, or stuck - nothing to publish
    // WARNING: AND NOTHING TO REMEMBER. cachedCelsius() is now what the current
    // zero's drift correction is fed from loop(), in place of readCelsius() -
    // which returns NAN on a failed read and so falls back to the uncorrected
    // zero. Holding the last good reading here instead would keep correcting
    // against a temperature from before the sensor died, for as long as it
    // stays dead. NAN keeps the cached path's fallback identical.
    lastC_ = NAN;
    return;
  }

  const float c = r.celsius;
  // WARNING: KEEP IT. poll() read this and threw it away, so every consumer had
  // to call readCelsius() - which was a ping() transaction plus a temp()
  // transaction - to get a number poll() had already fetched. loop() did that
  // on EVERY pass at ~50 Hz, roughly 100 I2C transactions a second to maintain
  // a value that moves over minutes, contending with finishCrank's own
  // readCelsius() on core 1. Arduino's TwoWire serialises on a mutex taken with
  // portMAX_DELAY and each transaction has a ~50 ms timeout, so a wedged bus
  // blocks whichever task asks next - which can be the sampler, inside
  // finishCrank, under the watchdog.
  lastC_ = c;
  if (verbose_ && (isnan(lastLogC_) || fabsf(c - lastLogC_) >= kLogDeadbandC))
    printStatus();
}

void TempSenseClass::printConfig() {
  if (dev_ == nullptr) {
    LOG("TempSense: not configured (call TempSense.configure() first)");
    return;
  }
  uint8_t c = 0;
  if (!readConf(&c)) {
    LOG("TempSense: Conf read FAILED - no answer in the data phase (address ACK:",
        dev_->ping(), ")");
    return;
  }
  LOG("TempSense: Conf", hexByte(c), c == CONF_POR ? "(power-on default)" : "(NOT the power-on 0x28)");
  LOG("TempSense:   SD shutdown        ", static_cast<bool>(c & CONF_SD),
      (c & CONF_SD) ? "<- NOT CONVERTING: the Temp register holds its last value. `temp reinit` restarts it"
                    : "(converting continuously)");
  LOG("TempSense:   conversion time ms ", kConvMs[(c & CONF_CR) >> 5]);
  LOG("TempSense:   OS one-shot        ", static_cast<bool>(c & CONF_OS));
}
