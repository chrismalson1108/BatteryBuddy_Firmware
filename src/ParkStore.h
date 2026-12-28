// ParkStore - park sleep's NVS half (0.47.0; docs/PLAN_PARK_SLEEP.md).
//
// The policy is pure, in ParkSleep.h. This file keeps two things across a reboot
// in NVS namespace "bbpark":
//   - the configuration the `park` console command sets (also reachable from the
//     app through the remote console, opcode 0x19, except `park adcduty`);
//   - the no-drive clock and the tier-entry SOC snapshot, so a board that reboots
//     on day 6 of a park does not start counting again from zero.
//
// ⚠️ WEAR: the clock is written at most once an hour while it only grows
// (park::kSaveEveryS), at once on a drive, a snapshot or `park reset`, and NEVER
// while Store.flashHeld() - the same rule SocStore follows, so no NVS page erase
// can coincide with a starter. ~8,800 writes a year of a car that never moves;
// SocStore's budget allows ~158k over three years.
//
// ⚠️ A REBOOT LOSES UP TO AN HOUR OF THE CLOCK, NEVER ADDS ONE. A lost hour
// delays a tier by an hour; it can never make the board go silent early.

#pragma once
#include <stdint.h>
#include "ParkSleep.h"

namespace parkstore {

/** Open NVS, load the configuration and restore the clock and snapshot. setup(), after Store.begin(). */
void begin();

park::Tracker&       tracker();
const park::Config&  config();

/** Write what the tracker says is due. loopTask, every pass; waits for !flashHeld. */
void poll(bool flashHeld);

/** `park ...` (Console.cpp). arg may be null. */
void console(const char *arg);

}  // namespace parkstore
