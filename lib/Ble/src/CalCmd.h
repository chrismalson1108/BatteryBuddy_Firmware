// The argument of the five calibration commands (0x13-0x17, 0.36.0), decoded
// and refused here, in one Arduino-free header, so the host can pin it
// (test/opcodes_vectors.cpp). Ble.cpp's onWrite calls parse() and only queues
// what it accepts; the range checks stay where the console's already are -
// Calib's setters and AdcSense::calibrateVolts - so a BLE value and a typed
// one are refused by the same code.
//
// What parse() refuses is what the console's parseNumber/takeFlag refuse:
//   - argLen other than the exact size (the console refuses trailing junk);
//   - a float that is NaN or +/-inf (parseNumber: "nan", "inf");
//   - a flag byte other than 0 or 1 (a stray byte is not a "--ref").
//
// Floats are IEEE-754 binary32, LITTLE-ENDIAN - the byte order every other
// field on this wire uses and BleWire.h's put_f32 sends. No command took a
// float before 0.36.0; the app's encoder must use setFloat32(.., true).
//
//   g++ -std=gnu++11 -fsyntax-only -I lib/Ble/src -x c++ - <<< '#include "CalCmd.h"'

#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "Opcodes.h"

namespace calcmd {

enum class Parse : uint8_t {
  Ok,
  NotCal,       // not one of 0x13-0x17 or 0x1C (0x18, the retired zero force, is NotCal)
  BadLength,    // argLen is not the opcode's exact size
  NotFinite,    // the float is NaN or infinite
  BadFlag,      // the flag byte is neither 0 nor 1
};

struct Request {
  float value = 0.0f;   // volts / ohms / milliamps / counts per degC / degC; 0 for no-arg ops
  bool  flag  = false;  // ref (0x14) or bypass (0x15); false otherwise
};

/** The exact argLen of each opcode; -1 for an opcode that is not one of these. */
inline int argSize(uint8_t op) {
  switch (op) {
    case CMD_CAL_VOLTS:          return 4;
    case CMD_CAL_SHUNT:          return 5;
    case CMD_CAL_SELF:           return 5;
    case CMD_CAL_ITC:            return 4;
    case CMD_CAL_RESET:          return 0;
    case CMD_CAL_TEMP:           return 4;   // 0.39.0; NOT in Ble.cpp's 0x13-0x17 slots
    default:                     return -1;
  }
}

inline Parse parse(uint8_t op, const uint8_t *arg, uint8_t argLen, Request *out) {
  const int want = argSize(op);
  if (want < 0) return Parse::NotCal;
  if (argLen != want) return Parse::BadLength;
  Request r;
  if (want >= 4) {
    memcpy(&r.value, arg, 4);
    if (!isfinite(r.value)) return Parse::NotFinite;
  }
  if (want == 5) {
    if (arg[4] > 1) return Parse::BadFlag;
    r.flag = arg[4] == 1;
  }
  *out = r;
  return Parse::Ok;
}

inline const char *name(Parse p) {
  switch (p) {
    case Parse::Ok:        return "ok";
    case Parse::NotCal:    return "not a calibration opcode";
    case Parse::BadLength: return "wrong argLen";
    case Parse::NotFinite: return "value is NaN or infinite";
    case Parse::BadFlag:   return "flag byte is not 0 or 1";
  }
  return "?";
}

}  // namespace calcmd
