// Checked I2C register access - a read that can say it failed.
//
// PURE, NO ARDUINO: templated over anything shaped like Arduino's TwoWire
// (beginTransmission / write / endTransmission / requestFrom / available /
// read), so TempSense instantiates it with `Wire` and
// test/tempstuck_vectors.cpp drives it with a fake bus that drops bytes.
//
// WARNING: THE LIBRARY READ COULD NOT FAIL, SO A FAILED READ CAME BACK AS A
// TEMPERATURE. teddokano/I2C_device_Arduino 1.2.0's read_r16() is
//
//     uint8_t buff[2];
//     reg_r(reg, buff, sizeof(buff), stop);   // -> rx(): returns -1 and writes
//     return (buff[0] << 8) | buff[1];        //    NOTHING when requestFrom gets 0
//
// so when the data phase failed it returned an UNINITIALISED STACK BUFFER, and
// LM75B::temp() divided that by 256 and handed it on as degrees C. ping() only
// checks the address ACK, so "ping ok, read failed" published whatever those
// two stack bytes held - which, called from the same frame depth once a second,
// is plausibly the last good reading, every second, for ever. That is one of
// the two candidate mechanisms for board 441d644f733a's 55 h at exactly
// 19.625 C (2026-10-18..20; see TempStuck.h). Its rx() also spins on
// `while (!available())` if requestFrom returns fewer bytes than asked - a
// hang under the task watchdog. Nothing in this file waits on the bus.
//
// arduino-esp32 2.0.17 (the pinned core) returns 0 or the full count from
// requestFrom and defers a no-STOP endTransmission() to it, so in practice a
// failure here is "requestFrom returned 0". The partial-count path is handled
// anyway, because the cost is two lines and the alternative is the bug above.

#pragma once
#include <stddef.h>
#include <stdint.h>

namespace i2creg {

constexpr size_t kMaxRead = 4;   // the longest register this firmware reads is 2

/**
 * Pointer write, repeated START, read `n` bytes. True only when all `n`
 * arrived; `out` is written ONLY then, so a caller's buffer is never half-new
 * and never stale-but-reported-fresh.
 */
template <class Bus>
bool readBytes(Bus& bus, uint8_t addr, uint8_t reg, uint8_t* out, size_t n) {
  if (out == nullptr || n == 0 || n > kMaxRead) return false;
  bus.beginTransmission(static_cast<uint16_t>(addr));
  if (bus.write(reg) != 1) {
    bus.endTransmission(true);   // release the bus; the transfer is abandoned
    return false;
  }
  // A core that sends the pointer here (AVR-style, no bus mutex) reports its
  // NACK here. arduino-esp32 2.0.17 defers the write to requestFrom() and
  // returns non-zero only in slave mode or with no TX buffer (Wire never
  // begun) - framework states its own early returns already mishandle, which
  // no call from out here can repair. Unreachable on this board as wired.
  if (bus.endTransmission(false) != 0) return false;
  const size_t got = bus.requestFrom(static_cast<uint16_t>(addr), n, true);
  if (got != n) {
    while (bus.available() > 0) bus.read();   // leave nothing for the next transfer to misread
    return false;
  }
  uint8_t tmp[kMaxRead];
  for (size_t i = 0; i < n; ++i) {
    const int v = bus.read();
    if (v < 0) {
      while (bus.available() > 0) bus.read();
      return false;
    }
    tmp[i] = static_cast<uint8_t>(v);
  }
  for (size_t i = 0; i < n; ++i) out[i] = tmp[i];
  return true;
}

/** 16-bit register, MSB first (the P3T1755/LM75 order). `*out` untouched on failure. */
template <class Bus>
bool read16(Bus& bus, uint8_t addr, uint8_t reg, uint16_t* out) {
  uint8_t b[2];
  if (out == nullptr || !readBytes(bus, addr, reg, b, 2)) return false;
  *out = static_cast<uint16_t>((static_cast<uint16_t>(b[0]) << 8) | b[1]);
  return true;
}

/** 8-bit register. `*out` untouched on failure. */
template <class Bus>
bool read8(Bus& bus, uint8_t addr, uint8_t reg, uint8_t* out) {
  return readBytes(bus, addr, reg, out, 1);
}

/** 8-bit register write. True when the target ACKed every byte. */
template <class Bus>
bool write8(Bus& bus, uint8_t addr, uint8_t reg, uint8_t value) {
  bus.beginTransmission(static_cast<uint16_t>(addr));
  const bool queued = bus.write(reg) == 1 && bus.write(value) == 1;
  const bool acked  = bus.endTransmission(true) == 0;   // always end: it releases the bus
  return queued && acked;
}

/** 16-bit register write, MSB first. True when the target ACKed every byte. */
template <class Bus>
bool write16(Bus& bus, uint8_t addr, uint8_t reg, uint16_t value) {
  bus.beginTransmission(static_cast<uint16_t>(addr));
  const bool queued = bus.write(reg) == 1
                   && bus.write(static_cast<uint8_t>(value >> 8)) == 1
                   && bus.write(static_cast<uint8_t>(value & 0xFF)) == 1;
  const bool acked  = bus.endTransmission(true) == 0;
  return queued && acked;
}

}  // namespace i2creg
