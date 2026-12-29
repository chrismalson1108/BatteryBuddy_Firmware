// DiagStore - the diagnostics' Arduino half (0.50.0; docs/DIAGNOSTICS.md).
//
// The rules are pure: CrankDiag.h (a start's waveform), Ripple.h and ChargeDiag.h
// (a drive). This file holds what they found, hands it to the wire (CHR_DIAG,
// BleWire.h packDiag) and to the `diag` console command.
//
//   - the newest start: analysed by the sampler when the record finishes, its
//     eight bytes kept in the crank record on flash, its bars in RAM only;
//   - the drive in progress, and the last one that finished. The finished one is
//     kept in RTC memory, so a reset does not lose it; a power cut does.
//
// Nothing here writes flash or NVS.

#pragma once
#include <stdint.h>
#include "CarState.h"
#include "CrankRecord.h"

namespace diagstore {

/** The newest start on flash, and the last drive if a reset left it. setup(), after Sampler.begin(). */
void begin();

/** A start the sampler has just finished and handed over (Sampler.takeFinishedCrank). */
void crankFinished(const CrankMeta &m);

/** Every loop pass, reading or not. */
struct PollInputs {
  bool       have;     // a finite reading this pass
  float      volts;    // the latest
  float      amps;     // the pass's mean accepted current, + into the battery
  float      tempC;    // NaN: none usable
  car::State st;
};
void poll(const PollInputs &in);

/** CHR_DIAG's frame: wire::SIZE_DIAG bytes. */
void pack(uint8_t *b);

/** `diag` (Console.cpp). */
void console(const char *arg);

}  // namespace diagstore
