// ZeroStore - auto zero's Arduino half (0.49.0; docs/AUTO_ZERO.md).
//
// The policy is pure, in AutoZero.h. This file feeds it every loop pass, does
// what it decides (Calib, the SOC count) and keeps three things across a reboot
// in NVS namespace "bbzero":
//   - the configuration the `zero auto` console command sets (also reachable from
//     the app through the remote console, opcode 0x19);
//   - the tempco fit's sums, so a board does not start learning again at each boot;
//   - the last zero taken BY HAND, saved before the first automatic one replaces
//     it, for `zero auto restore`.
//
// ⚠️ WEAR: the zero is rewritten only when it has moved 5 mA (autozero::kMinMoveA)
// and only at known rest, at most once per 10-minute window; the fit at most once
// an hour. NEVER while Store.flashHeld().
//
// ⚠️ THE QUIET RUN IS RAM ONLY. A reboot starts the six hours again.

#pragma once
#include <stdint.h>
#include "AutoZero.h"
#include "Soc.h"

namespace zerostore {

/** Open NVS, load the configuration and the fit. setup(), after Calib.begin(). */
void begin();

/** One loop pass with a finite reading. */
struct PollInputs {
  float volts;
  float amps;         // the pass's mean accepted current, zero already taken off
  float dtS;          // the seconds it covers
  float tempC;        // the estimators' temperature; NaN: none usable
  bool  integrated;   // the SOC count took this pass
  bool  refused;      // the current guard refused part of it
  bool  active;       // a crank in progress, or the classifier says the engine is running
};
void poll(const PollInputs& in, soc::Tracker& soc);

const autozero::Config& config();
/** The last known rest read more discharge than the zero allows: a load, not absorbed. Config byte 30 bit 4. */
bool restLoad();

/** `zero auto ...` (Console.cpp). arg may be null. */
void console(const char *arg);

}  // namespace zerostore
