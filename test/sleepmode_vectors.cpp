// sleepmode_vectors - the light-sleep backbone's pure decisions (src/SleepPolicy.h).
//
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/sleepmode_vectors.cpp -o sm && ./sm
//
// Pins: the console's argument (default, bounds, junk, `force`), and the guard
// that decides whether the board may sleep at all. A sleep blinds the board, so
// every state where a crank, a transfer or a flash hold could matter must
// refuse, the parked states must allow, and `force` must waive the car state
// and the flash hold - never a transfer or a crank capture.

#include <cstdio>
#include <cstring>

#include "SleepPolicy.h"

using namespace sleepmode;

static int fails = 0;
static void check(const char* what, bool ok) {
  if (!ok) fails++;
  std::printf("%-76s %s\n", what, ok ? "ok" : "FAIL");
}

static bool parses(const char* arg, uint32_t want) {
  uint32_t got = 0xFFFFFFFFu;
  return parseSeconds(arg, &got) && got == want;
}
static bool refused(const char* arg) {
  uint32_t got = 12345u;
  return !parseSeconds(arg, &got) && got == 12345u;   // *out untouched on refusal
}
static bool args(const char* arg, uint32_t wantS, bool wantForce) {
  Request r;
  r.seconds = 0;
  r.force   = !wantForce;
  return parseArgs(arg, &r) && r.seconds == wantS && r.force == wantForce;
}
static bool argsRefused(const char* arg) {
  Request r;
  r.seconds = 777;
  r.force   = true;
  return !parseArgs(arg, &r) && r.seconds == 777 && r.force;   // *out untouched
}

static const car::State kAll[] = {
  car::State::Unknown, car::State::Resting, car::State::ParkedActive, car::State::KeyOn,
  car::State::Cranking, car::State::Charging, car::State::RunningNotCharging,
};

int main() {
  // ---- one seconds token ------------------------------------------------------
  check("no argument is the one-minute default (60 s)",          parses(nullptr, 60));
  check("empty argument is the default too",                     parses("", 60));
  check("default is 60 s",                                       kDefaultSeconds == 60);
  check("5 s is the shortest sleep",                             parses("5", 5));
  check("3600 s is the longest sleep",                           parses("3600", 3600));
  check("1 s refused (under the flush + wake cost)",             refused("1"));
  check("4 s refused",                                           refused("4"));
  check("3601 s refused",                                        refused("3601"));
  check("99999 refused (five digits, but over the maximum)",     refused("99999"));
  check("999999999999 refused (no overflow to a legal value)",   refused("999999999999"));
  check("a sign is refused",                                     refused("-60"));
  check("a fraction is refused",                                 refused("60.5"));
  check("a unit is refused",                                     refused("60s"));
  check("a word is refused",                                     refused("minute"));
  check("a leading zero is still a number",                      parses("060", 60));

  // ---- the whole argument: a number and/or `force` ----------------------------
  check("args: none -> 60 s, not forced",                        args(nullptr, 60, false));
  check("args: empty -> 60 s, not forced",                       args("", 60, false));
  check("args: spaces only -> 60 s, not forced",                 args("   ", 60, false));
  check("args: '90' -> 90 s",                                    args("90", 90, false));
  check("args: 'force' -> 60 s forced",                          args("force", 60, true));
  check("args: 'force 90' -> 90 s forced",                       args("force 90", 90, true));
  check("args: '90 force' -> 90 s forced",                       args("90 force", 90, true));
  check("args: extra spaces and a trailing space are fine",      args("  90   force ", 90, true));
  check("args: a tab separates too",                             args("90\tforce", 90, true));
  check("args: 'force force' refused",                           argsRefused("force force"));
  check("args: two numbers refused",                             argsRefused("60 90"));
  check("args: an unknown word refused",                         argsRefused("60 now"));
  check("args: 'FORCE' is not force (exact word only)",          argsRefused("FORCE"));
  check("args: 'forced' is not force",                           argsRefused("forced"));
  check("args: an out-of-range number refused even with force",  argsRefused("force 4"));
  check("args: '6 0' refused (two numbers, not sixty)",          argsRefused("6 0"));

  // ---- the guard, not forced --------------------------------------------------
  check("Resting, nothing else: sleep allowed",
        decide(car::State::Resting, false, false, false, false, false) == Verdict::Ok);
  check("ParkedActive (a load on, parked): sleep allowed",
        decide(car::State::ParkedActive, false, false, false, false, false) == Verdict::Ok);
  check("KeyOn refused (a crank may be imminent)",
        decide(car::State::KeyOn, false, false, false, false, false) == Verdict::CarNotParked);
  check("Charging refused (engine running)",
        decide(car::State::Charging, false, false, false, false, false) == Verdict::CarNotParked);
  check("RunningNotCharging refused (engine running)",
        decide(car::State::RunningNotCharging, false, false, false, false, false) == Verdict::CarNotParked);
  check("Unknown refused (the classifier has not decided yet)",
        decide(car::State::Unknown, false, false, false, false, false) == Verdict::CarNotParked);
  check("Cranking state refused as a crank",
        decide(car::State::Cranking, false, false, false, false, false) == Verdict::Cranking);
  check("sampler reports a crank: refused even when parked",
        decide(car::State::Resting, true, false, false, false, false) == Verdict::Cranking);
  check("OTA in progress refused",
        decide(car::State::Resting, false, true, false, false, false) == Verdict::Busy);
  check("BLE bulk transfer in progress refused",
        decide(car::State::Resting, false, false, true, false, false) == Verdict::Busy);
  check("flash hold refused",
        decide(car::State::Resting, false, false, false, true, false) == Verdict::FlashHeld);
  check("reason order: OTA outranks a crank",
        decide(car::State::Cranking, true, true, false, false, false) == Verdict::Busy);
  check("reason order: a crank capture outranks the flash hold",
        decide(car::State::Resting, true, false, false, true, false) == Verdict::Cranking);

  // ---- the guard, forced: the car state and flash hold waived, nothing else -----
  {
    bool allOk = true, crankRefused = true, otaRefused = true, bulkRefused = true;
    for (car::State st : kAll) {
      // Every car state, with or without a flash hold, sleeps when forced.
      allOk = allOk && decide(st, false, false, false, false, true) == Verdict::Ok
                    && decide(st, false, false, false, true,  true) == Verdict::Ok;
      // ...but never through a crank capture, an OTA or a transfer.
      crankRefused = crankRefused && decide(st, true,  false, false, false, true) == Verdict::Cranking;
      otaRefused   = otaRefused   && decide(st, false, true,  false, false, true) == Verdict::Busy;
      bulkRefused  = bulkRefused  && decide(st, false, false, true,  false, true) == Verdict::Busy;
    }
    check("force: every car state sleeps, flash hold or not (bench board)",       allOk);
    check("force: a crank capture in progress is still refused, in every state",  crankRefused);
    check("force: an OTA is still refused, in every state",                       otaRefused);
    check("force: a BLE transfer is still refused, in every state",               bulkRefused);
  }

  // Every refusal has a sentence for the console.
  check("every verdict has a printable reason",
        std::strlen(verdictText(Verdict::Ok)) > 0 &&
        std::strlen(verdictText(Verdict::CarNotParked)) > 0 &&
        std::strlen(verdictText(Verdict::Cranking)) > 0 &&
        std::strlen(verdictText(Verdict::Busy)) > 0 &&
        std::strlen(verdictText(Verdict::FlashHeld)) > 0);

  // The flush delay is a real delay: long enough for a reply, short enough to feel prompt.
  check("flush delay is between 0.5 s and 5 s", kFlushMs >= 500 && kFlushMs <= 5000);

  std::printf("%d failure(s)\n", fails);
  return fails == 0 ? 0 : 1;
}
