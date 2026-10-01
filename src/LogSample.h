// One row of the slow log, as it lies on flash and on the wire.
//
// No Arduino, so the host suites (storepolicy_vectors, logcodec_vectors) can
// build rows and the BLE wire tests can pack them:
//   g++ -std=gnu++11 -fsyntax-only -I src -x c++ - <<< '#include "LogSample.h"'
// It lived in Store.h, behind Arduino.h, where nothing on the host could see it.

#pragma once
#include <stdint.h>

// 12 bytes, matching SIZE.LOG_SAMPLE in the app's contract so a bulk transfer
// can ship the file's bytes verbatim.
struct LogSample {
  uint32_t epoch_s;   // 0 when the device has never been time-synced
  // ⚠️ MILLIVOLTS, NOT CENTIVOLTS. The contract's comment calls this field
  // "v_cv" and the app's decodeLogSamples divides it by 1000, not 100 - and the
  // canonical vector settles it: 12.61 V encodes as 0x3142 = 12610. Writing
  // centivolts here put every logged voltage on the phone at a tenth of its
  // real value, which on a 12 V battery reads as 1.26 V and looks like a dead
  // cell rather than like a unit error.
  uint16_t v_mv;      // millivolts
  int16_t  i_da;      // deci-amps, signed; + = into the battery
  int16_t  t_cc;      // centi-degrees C
  // 0xFFFF means "not computed". ZERO IS A VALID READING and the app renders it
  // as a flat 0% state of charge rather than as unknown.
  uint16_t soc;
};
static_assert(sizeof(LogSample) == 12, "LogSample must match the app's 12-byte LOG_SAMPLE");
