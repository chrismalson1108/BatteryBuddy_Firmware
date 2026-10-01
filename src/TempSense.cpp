// TempSense - NXP P3T1755DP board-temperature sensor (see TempSense.h).
//
// Thin wrapper over the TempSensors_NXP_Arduino `P3T1755` class (itself derived
// from LM75B / I2C_device). The P3T1755 also speaks I3C; the ESP32 has no I3C
// controller, so it runs as a plain I2C target on the Wire bus.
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

TempSenseClass TempSense;   // the shared instance declared in TempSense.h

namespace {

// Conf register bit masks
constexpr uint8_t CONF_SD = 0x01;
constexpr uint8_t CONF_CR = 0x60;   // R1:R0, bits 6:5
constexpr uint8_t CONF_OS = 0x80;

const uint16_t kConvMs[4] = {28, 55, 110, 220};   // R1:R0 -> conversion time

// poll() reprints the block when |TempC - last printed| >= this.
// Set to 0.0f to log every 0.0625 C step (noisy near a bit boundary).
constexpr float kLogDeadbandC = 0.1f;

// poll() touches the I2C bus at most this often, however fast loop() spins.
constexpr uint32_t kPollIntervalMs = 1000;

const char* const kRule = "----------------------------------------";

// Short "0x48" form for a byte (lib/Log's Hex always prints 8 digits).
// OK to return the static buffer: LOG copies each arg before the next call.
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

}  // namespace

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

  // No register writes: the P3T1755 powers up in continuous 12-bit mode, which
  // is what we want. printStatus() does the probe and reports the result.
  printStatus();
  Fault.set(FaultId::TempSense, !online_);
  return online_;
}

bool TempSenseClass::isPresent() {
  online_ = (dev_ != nullptr) && dev_->ping();
  return online_;
}

bool TempSenseClass::isOnline() const {
  return online_;
}

bool TempSenseClass::ok() {
  online_ = (dev_ != nullptr) && dev_->ping();
  return online_;
}

uint16_t TempSenseClass::convDelayMs() {
  if (dev_ == nullptr)
    return kConvMs[1] + 10;
  const uint8_t conf = dev_->read_r8(P3T1755::Conf);
  return kConvMs[(conf & CONF_CR) >> 5] + 10;   // + margin
}

// ---------------------------------------------------------------------------
//  temperature
// ---------------------------------------------------------------------------

float TempSenseClass::readCelsius() {
  if (!ok())
    return NAN;
  return dev_->temp();
}

float TempSenseClass::readFahrenheit() {
  const float c = readCelsius();
  return isnan(c) ? NAN : (c * 9.0f / 5.0f + 32.0f);
}

int16_t TempSenseClass::readRaw() {
  if (!ok())
    return 0;
  return static_cast<int16_t>(dev_->read_r16(P3T1755::Temp)) / 16;   // 12-bit count
}

// ---------------------------------------------------------------------------
//  conversion / power
// ---------------------------------------------------------------------------

void TempSenseClass::setConversionTime(uint16_t ms) {
  if (dev_ == nullptr)
    return;
  const uint8_t code = convTimeCode(ms);
  dev_->bit_op8(P3T1755::Conf, ~CONF_CR, code << 5);
  LOG("TempSense: conversion time", kConvMs[code], "ms");
}

void TempSenseClass::shutdown() {
  if (dev_) dev_->bit_op8(P3T1755::Conf, ~CONF_SD, CONF_SD);
}

void TempSenseClass::startContinuous() {
  if (dev_) dev_->bit_op8(P3T1755::Conf, ~CONF_SD, 0x00);
}

float TempSenseClass::readOneShot() {
  if (!ok())
    return NAN;

  const uint8_t saved = dev_->read_r8(P3T1755::Conf);
  const uint8_t base  = (saved & ~CONF_OS) | CONF_SD;   // force shutdown, OS clear

  dev_->write_r8(P3T1755::Conf, base);
  dev_->write_r8(P3T1755::Conf, base | CONF_OS);        // OS = 1 -> one conversion
  delay(convDelayMs());

  const float c = dev_->temp();
  dev_->write_r8(P3T1755::Conf, saved & ~CONF_OS);      // restore original mode
  return c;
}

// ---------------------------------------------------------------------------
//  raw register access
// ---------------------------------------------------------------------------

uint8_t TempSenseClass::readConfigRegister() {
  return dev_ ? dev_->read_r8(P3T1755::Conf) : 0;
}

void TempSenseClass::writeConfigRegister(uint8_t value) {
  if (dev_) dev_->write_r8(P3T1755::Conf, value);
}

uint16_t TempSenseClass::readRegister16(uint8_t pointer) {
  return dev_ ? dev_->read_r16(pointer) : 0;
}

void TempSenseClass::writeRegister16(uint8_t pointer, uint16_t value) {
  if (dev_) dev_->write_r16(pointer, value);
}

// ---------------------------------------------------------------------------
//  logging
// ---------------------------------------------------------------------------

void TempSenseClass::printStatus() {
  LOG(kRule);

  if (dev_ == nullptr) {
    LOG("Temp sense: not configured - call TempSense.configure() in setup()");
    LOG(kRule);
    return;
  }

  online_ = dev_->ping();
  if (!online_) {
    LOG("Temp sense: OFFLINE   addr:", hexByte(addr_), "- check wiring / address straps");
    LOG(kRule);
    lastLogC_ = NAN;
    return;
  }

  const float    c    = dev_->temp();
  const float    f    = c * 9.0f / 5.0f + 32.0f;
  const int16_t  raw  = static_cast<int16_t>(dev_->read_r16(P3T1755::Temp)) / 16;
  const uint8_t  conf = dev_->read_r8(P3T1755::Conf);
  const uint16_t ct   = kConvMs[(conf & CONF_CR) >> 5];

  LOG("Temp sense: online   TempC:", c, "  TempF:", f);
  LOG("  addr:", hexByte(addr_), "  raw:", raw, "counts   conv:", ct, "ms");
  LOG(kRule);

  lastLogC_ = c;
}

void TempSenseClass::poll() {
  const uint32_t now = millis();
  if (now - lastPollMs_ < kPollIntervalMs)
    return;
  lastPollMs_ = now;

  const bool up = (dev_ != nullptr) && dev_->ping();

  if (up != online_) {          // report either transition once
    online_ = up;
    // printStatus() re-probes and leaves online_ authoritative; quiet, the
    // ping above is the answer.
    if (verbose_) printStatus();
  }
  Fault.set(FaultId::TempSense, !online_);   // red status LED matches what we logged

  if (!online_) {               // offline - nothing to read
    // ⚠️ AND NOTHING TO REMEMBER. cachedCelsius() is now what the current
    // zero's drift correction is fed from loop(), in place of readCelsius() -
    // which returns NAN on a failed ping and so falls back to the uncorrected
    // zero. Holding the last good reading here instead would keep correcting
    // against a temperature from before the sensor died, for as long as it
    // stays dead. NAN keeps the cached path's fallback identical.
    lastC_ = NAN;
    return;
  }

  const float c = dev_->temp();
  // WARNING: KEEP IT. poll() read this and threw it away, so every consumer had
  // to call readCelsius() - which is a ping() transaction plus a temp()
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
  const uint8_t c = dev_->read_r8(P3T1755::Conf);
  LOG("TempSense: Conf", hexByte(c));
  LOG("TempSense:   SD shutdown        ", static_cast<bool>(c & CONF_SD));
  LOG("TempSense:   conversion time ms ", kConvMs[(c & CONF_CR) >> 5]);
  LOG("TempSense:   OS one-shot        ", static_cast<bool>(c & CONF_OS));
}
