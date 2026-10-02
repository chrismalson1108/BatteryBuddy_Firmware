// BootLog - the frame around the boot report on the serial console.
//
//   LOG.begin(SERIAL_BAUD);
//   bootlog::banner();                     // title card: version, build, chip, slot, reset
//   LOG.section("Last reset");             // each module then prints its own fields
//   bootlog::update(ota::bootReport());
//   ...
//   bootlog::summary(soc, anchored);       // last: one row per subsystem, then "Ready"
//
// Presentation only. Nothing here decides anything or touches a peripheral: the
// banner reads constants and eFuses, and the summary reads the state the
// modules already settled during setup(). A module whose state is wrong is
// fixed in that module; this only makes the result readable at a glance.

#pragma once

namespace bootlog {

/** The title card. Call right after LOG.begin(), before anything of ours can fail. */
void banner();

/** ota::bootReport()'s line(s) as fields: "OTA: a | OTA: b" -> one "update" line each. */
void update(const char *otaReport);

/**
 * The last thing setup() prints: every subsystem's state on one row, [ OK ],
 * [WARN] or [FAIL], so a board that came up wrong says so on the line still on
 * screen when the boot finishes. The SOC tracker lives in main.cpp, so main
 * hands over its two values.
 */
void summary(float socPct, bool socAnchored);

}  // namespace bootlog
