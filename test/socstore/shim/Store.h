// Host stand-in for src/Store.h, for the SocStore harness. SocStore touches
// exactly one thing in it: the crank-plausible flash hold poll() honours.
// Copied over the real Store.h in the build directory (see build.sh).
#pragma once

struct HarnessStore {
  bool held = false;
  bool flashHeld() const { return held; }
};
extern HarnessStore Store;
