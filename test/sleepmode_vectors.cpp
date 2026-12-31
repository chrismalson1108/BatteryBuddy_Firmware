// sleepmode_vectors - the deep-sleep backbone's pure decisions (src/SleepPolicy.h).
//
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/sleepmode_vectors.cpp -o sm && ./sm
//
// Pins: the console's argument (default, bounds, junk, `force`), and the guard
// that decides whether the board may sleep at all. A sleep blinds the board, so
// every state where a crank, a transfer or a flash hold could matter must
// refuse, the parked states must allow, and `force` must waive the car state
// and the flash hold - never a transfer or a crank capture.

#include <cmath>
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
        decide(car::State::Resting, false, false, false, false, false, false) == Verdict::Ok);
  check("ParkedActive (a load on, parked): sleep allowed",
        decide(car::State::ParkedActive, false, false, false, false, false, false) == Verdict::Ok);
  check("KeyOn refused (a crank may be imminent)",
        decide(car::State::KeyOn, false, false, false, false, false, false) == Verdict::CarNotParked);
  check("Charging refused (engine running)",
        decide(car::State::Charging, false, false, false, false, false, false) == Verdict::CarNotParked);
  check("RunningNotCharging refused (engine running)",
        decide(car::State::RunningNotCharging, false, false, false, false, false, false) == Verdict::CarNotParked);
  check("Unknown refused (the classifier has not decided yet)",
        decide(car::State::Unknown, false, false, false, false, false, false) == Verdict::CarNotParked);
  check("Cranking state refused as a crank",
        decide(car::State::Cranking, false, false, false, false, false, false) == Verdict::Cranking);
  check("sampler reports a crank: refused even when parked",
        decide(car::State::Resting, true, false, false, false, false, false) == Verdict::Cranking);
  check("OTA in progress refused",
        decide(car::State::Resting, false, true, false, false, false, false) == Verdict::Busy);
  check("BLE bulk transfer in progress refused",
        decide(car::State::Resting, false, false, true, false, false, false) == Verdict::Busy);
  check("flash hold refused",
        decide(car::State::Resting, false, false, false, true, false, false) == Verdict::FlashHeld);
  check("unconfirmed OTA image refused (the wake is a boot the rollback counter counts)",
        decide(car::State::Resting, false, false, false, false, false, true) == Verdict::OtaUnconfirmed);
  check("reason order: OTA outranks a crank",
        decide(car::State::Cranking, true, true, false, false, false, false) == Verdict::Busy);
  check("reason order: a crank capture outranks the flash hold",
        decide(car::State::Resting, true, false, false, true, false, false) == Verdict::Cranking);
  check("reason order: a transfer outranks the unconfirmed image",
        decide(car::State::Resting, false, true, false, false, false, true) == Verdict::Busy);
  check("reason order: the unconfirmed image outranks a crank and the car state",
        decide(car::State::KeyOn, true, false, false, true, false, true) == Verdict::OtaUnconfirmed);

  // ---- the guard, forced: the car state and flash hold waived, nothing else -----
  {
    bool allOk = true, crankRefused = true, otaRefused = true, bulkRefused = true, unconfRefused = true;
    for (car::State st : kAll) {
      // Every car state, with or without a flash hold, sleeps when forced.
      allOk = allOk && decide(st, false, false, false, false, true, false) == Verdict::Ok
                    && decide(st, false, false, false, true,  true, false) == Verdict::Ok;
      // ...but never through a crank capture, an OTA, a transfer or an unconfirmed image.
      crankRefused  = crankRefused  && decide(st, true,  false, false, false, true, false) == Verdict::Cranking;
      otaRefused    = otaRefused    && decide(st, false, true,  false, false, true, false) == Verdict::Busy;
      bulkRefused   = bulkRefused   && decide(st, false, false, true,  false, true, false) == Verdict::Busy;
      unconfRefused = unconfRefused && decide(st, false, false, false, false, true, true) == Verdict::OtaUnconfirmed
                                    && decide(st, false, false, false, true,  true, true) == Verdict::OtaUnconfirmed;
    }
    check("force: every car state sleeps, flash hold or not (bench board)",       allOk);
    check("force: a crank capture in progress is still refused, in every state",  crankRefused);
    check("force: an OTA is still refused, in every state",                       otaRefused);
    check("force: a BLE transfer is still refused, in every state",               bulkRefused);
    check("force: an unconfirmed OTA image is still refused, in every state",     unconfRefused);
  }

  // Every refusal has a sentence for the console.
  check("every verdict has a printable reason",
        std::strlen(verdictText(Verdict::Ok)) > 0 &&
        std::strlen(verdictText(Verdict::CarNotParked)) > 0 &&
        std::strlen(verdictText(Verdict::Cranking)) > 0 &&
        std::strlen(verdictText(Verdict::Busy)) > 0 &&
        std::strlen(verdictText(Verdict::FlashHeld)) > 0 &&
        std::strlen(verdictText(Verdict::OtaUnconfirmed)) > 0);

  // The flush delay is a real delay: long enough for a reply, short enough to feel prompt.
  check("flush delay is between 0.5 s and 5 s", kFlushMs >= 500 && kFlushMs <= 5000);

  // ---- the step record: only the probe steps count toward the on-time ------------
  {
    Step s[5];
    const char* nm = "x";
    s[0] = Step{nm, 1500000u, true, false, NAN};   // flush wait: this test's, not the probe's
    s[1] = Step{nm, 120u,     true, true,  NAN};   // ADC STANDBY
    s[2] = Step{nm, 60000000u, true, false, NAN};  // the sleep itself
    s[3] = Step{nm, 10100u,   true, true,  NAN};   // rail on + settle
    s[4] = Step{nm, 9000u,    true, true,  12.6f}; // ADC up + first voltage
    check("probeMicros sums only the probe steps (120 + 10100 + 9000)", probeMicros(s, 5) == 19220u);
    check("probeMicros of nothing is 0", probeMicros(s, 0) == 0u);
    Step big[2] = {Step{nm, 0xFFFFFFF0u, true, true, NAN}, Step{nm, 0xFFFFFFF0u, true, true, NAN}};
    check("probeMicros saturates rather than wrapping", probeMicros(big, 2) == 0xFFFFFFFFu);
    check("kMaxSteps has room for the 14 steps the sequence records", kMaxSteps >= 14);
    check("failedSteps of five ok steps is 0", failedSteps(s, 5) == 0u);
    s[1].ok = false;
    s[4].ok = false;
    check("failedSteps counts each step that is not ok (2 of 5)", failedSteps(s, 5) == 2u);
    check("failedSteps looks only at the first n", failedSteps(s, 1) == 0u);
    check("failedSteps of nothing is 0", failedSteps(s, 0) == 0u);
  }

  // ---- the probe window, the boot's split, the report and the readings in RTC SRAM ----
  {
    check("window: the live view's default 500 ms is used as is", probeWindowMs(500u) == 500u);
    check("window: 0 (streaming stopped) is the 500 ms default",  probeWindowMs(0u) == 500u);
    check("window: 250 ms follows the app",                         probeWindowMs(250u) == 250u);
    check("window: 20 ms is raised to 100 ms",                      probeWindowMs(20u) == 100u);
    check("window: 65535 ms is cut to 2000 ms - it is the on-time", probeWindowMs(65535u) == 2000u);
    check("window: the bounds themselves pass", probeWindowMs(100u) == 100u && probeWindowMs(2000u) == 2000u);

    // The boot before the app's clock: (since the wake, by the RTC) - (esp_timer).
    check("boot split: 412 ms since the wake, app clock at 300 ms -> 112 ms before the app",
          beforeAppUs(412000u, 300000u) == 112000u);
    check("boot split: the clocks agreeing exactly -> 0",        beforeAppUs(300000u, 300000u) == 0u);
    check("boot split: app clock ahead of the RTC -> 0, never a wrapped huge number",
          beforeAppUs(299000u, 300000u) == 0u);
    check("boot split: saturates at 32 bits", beforeAppUs(0x1FFFFFFFFull, 0u) == 0xFFFFFFFFu);

    // The probe readings ring: the RTC SRAM log a future loop fills one wake at a time.
    {
      ProbeRing r = ProbeRing();
      check("ring: a fresh ring is sane and empty", ringSane(r) && r.count == 0 && r.total == 0);
      for (uint16_t i = 1; i <= 3; ++i) {
        ProbeEntry e = ProbeEntry();
        e.number = i;
        e.volts  = 12.0f + i / 10.0f;
        ringPush(r, e);
      }
      check("ring: 3 pushed, 3 held", r.count == 3u && ringSane(r));
      check("ring: oldest first", ringAt(r, 0).number == 1u && ringAt(r, 2).number == 3u);
      for (uint16_t i = 4; i <= 20; ++i) {
        ProbeEntry e = ProbeEntry();
        e.number = i;
        ringPush(r, e);
      }
      check("ring: 20 pushed, the last 16 held", r.count == kProbeRing && ringSane(r));
      check("ring: the oldest held is #5, the newest #20",
            ringAt(r, 0).number == 5u && ringAt(r, static_cast<uint8_t>(kProbeRing - 1)).number == 20u);
      bool inOrder = true;
      for (uint8_t i = 1; i < r.count; ++i) inOrder = inOrder && ringAt(r, i).number == ringAt(r, i - 1).number + 1u;
      check("ring: held in push order across the wrap", inOrder);
      ProbeRing bad = r;
      bad.head = kProbeRing;
      check("ring: a head out of range is not sane (random RTC SRAM)", !ringSane(bad));
      bad = r;
      bad.count = static_cast<uint8_t>(kProbeRing + 1);
      check("ring: a count past the ring is not sane", !ringSane(bad));
    }
    check("restore: the deep-sleep layout has its own magic", kSavedMagic == 0x534C5032u);

    check("restore: all four match",           restorable(kSavedMagic, 0xAB, 0xAB, 0x1234, 0x1234, 14));
    check("restore: wrong magic refused",      !restorable(kSavedMagic ^ 1u, 0xAB, 0xAB, 0x1234, 0x1234, 14));
    check("restore: another image refused (its step names point into other flash)",
          !restorable(kSavedMagic, 0xAB, 0xAC, 0x1234, 0x1234, 14));
    check("restore: bad CRC refused",          !restorable(kSavedMagic, 0xAB, 0xAB, 0x1234, 0x1235, 14));
    check("restore: no steps refused",         !restorable(kSavedMagic, 0xAB, 0xAB, 0x1234, 0x1234, 0));
    check("restore: more steps than fit refused",
          !restorable(kSavedMagic, 0xAB, 0xAB, 0x1234, 0x1234, static_cast<uint8_t>(kMaxSteps + 1)));
    check("restore: exactly kMaxSteps allowed", restorable(kSavedMagic, 0xAB, 0xAB, 0x1234, 0x1234, kMaxSteps));
  }

  // ---- `sleep last` / `sleep calc` routing ------------------------------------
  {
    const char* r = subcommand("last", "last");
    check("subcommand: 'last' -> empty rest", r != nullptr && *r == '\0');
    r = subcommand("calc 45 0.9", "calc");
    check("subcommand: 'calc 45 0.9' -> '45 0.9'", r != nullptr && std::strcmp(r, "45 0.9") == 0);
    r = subcommand("calc   45", "calc");
    check("subcommand: extra spaces skipped", r != nullptr && std::strcmp(r, "45") == 0);
    check("subcommand: 'calcx' is not calc",   subcommand("calcx", "calc") == nullptr);
    check("subcommand: 'lastly' is not last",  subcommand("lastly", "last") == nullptr);
    check("subcommand: '60' is not last",      subcommand("60", "last") == nullptr);
    check("subcommand: no argument -> nullptr", subcommand(nullptr, "last") == nullptr);
    check("subcommand: 'force' is not last (so `sleep force` still sleeps)", subcommand("force", "last") == nullptr);
  }

  // ---- `sleep calc` arguments: two meter readings, an optional period and window ----
  {
    double a = -1, s = -1;
    uint32_t p = 0, w = 0;
    check("calc: '45 0.9' -> 45 mA, 0.9 mA, one wake a minute, a 5 s window",
          parseCalc("45 0.9", &a, &s, &p, &w) && a == 45.0 && s == 0.9 && p == 60u && w == 5000u);
    check("calc: '45 0.9 600' -> period 600 s, window still 5 s",
          parseCalc("45 0.9 600", &a, &s, &p, &w) && p == 600u && w == 5000u);
    check("calc: '45 0.9 300 2.5' -> window 2500 ms", parseCalc("45 0.9 300 2.5", &a, &s, &p, &w) && p == 300u && w == 2500u);
    check("calc: '45 0.9 60 0' -> no window: the probe alone", parseCalc("45 0.9 60 0", &a, &s, &p, &w) && w == 0u);
    check("calc: '45 0.9 60 60' -> the 60 s ceiling is allowed", parseCalc("45 0.9 60 60", &a, &s, &p, &w) && w == 60000u);
    check("calc: '45 0' -> a zero sleep current is allowed", parseCalc("45 0", &a, &s, &p, &w) && s == 0.0);
    check("calc: '.5 .25' -> leading-dot decimals", parseCalc(".5 .25", &a, &s, &p, &w) && a == 0.5 && s == 0.25);
    auto calcRefused = [](const char* in) {
      double a2 = 7, s2 = 7;
      uint32_t p2 = 7, w2 = 7;
      return !parseCalc(in, &a2, &s2, &p2, &w2) && a2 == 7 && s2 == 7 && p2 == 7u && w2 == 7u;   // untouched
    };
    check("calc: one number refused",                        calcRefused("45"));
    check("calc: nothing refused",                           calcRefused(""));
    check("calc: null refused",                              calcRefused(nullptr));
    check("calc: sleep above awake refused (swapped pair)",  calcRefused("0.9 45"));
    check("calc: a sign refused",                            calcRefused("45 -1"));
    check("calc: an exponent refused",                       calcRefused("45 1e-3"));
    check("calc: a unit refused",                            calcRefused("45mA 0.9"));
    check("calc: two dots refused",                          calcRefused("4.5.1 0.9"));
    check("calc: zero awake current refused",                calcRefused("0 0"));
    check("calc: over 5000 mA awake refused",                calcRefused("6000 1"));
    check("calc: period under 10 s refused",                 calcRefused("45 0.9 5"));
    check("calc: period over a day refused",                 calcRefused("45 0.9 86401"));
    check("calc: fractional period refused",                 calcRefused("45 0.9 30.5"));
    check("calc: a word where the window goes refused",      calcRefused("45 0.9 300 x"));
    check("calc: a window over 60 s refused",                calcRefused("45 0.9 300 60.5"));
    check("calc: a negative window refused",                 calcRefused("45 0.9 300 -5"));
    check("calc: a window with a unit refused",              calcRefused("45 0.9 300 5s"));
    check("calc: anything after the window refused",         calcRefused("45 0.9 300 5 x"));
  }

  // ---- the on-time per wake: 5 s in all, or the probe plus 2 s of advertising if longer ----------
  {
    check("onTime: a 1.9 s restart and probe fit inside the 5 s", onTimeMicros(1900000u, 5000u) == 5000000u);
    check("onTime: 3 s is the most that fits",                   onTimeMicros(3000000u, 5000u) == 5000000u);
    check("onTime: 3.5 s runs over, advertising keeps its 2 s",  onTimeMicros(3500000u, 5000u) == 5500000u);
    check("onTime: a zero window is the probe alone",            onTimeMicros(521877u, 0u) == 521877u);
    check("onTime: the default window is 5 s",                   kDefaultWindowMs == 5000u);
    check("onTime: saturates rather than wrapping",              onTimeMicros(0xFFFFFF00u, 60000u) == 0xFFFFFFFFu);
  }

  // ---- the arithmetic, against a hand-worked example ------------------------------
  // 45 mA awake, 0.9 mA asleep, a 25 ms probe every 300 s:
  //   avg = (45 * 0.025 + 0.9 * 299.975) / 300 = 271.1025 / 300 = 0.903675 mA
  //   always on 45 * 24 / 1000 = 1.080 Ah/day; sleeping 0.903675 * 0.024 = 0.0216882 Ah/day
  //   0.903675 / 45 = 2.0081667 % of always-on; awake 0.025 / 300 = 0.0083333 % of the time
  {
    Projection p;
    const bool ok = project(45.0, 0.9, 0.025, 300.0, &p);
    auto near = [](double got, double want) { return std::fabs(got - want) <= 1e-6 * std::fabs(want) + 1e-12; };
    check("project: the worked example is accepted", ok);
    check("project: average 0.903675 mA",              ok && near(p.avgMa, 0.903675));
    check("project: always on 1.080 Ah/day",           ok && near(p.ahDayAlwaysOn, 1.08));
    check("project: sleeping 0.0216882 Ah/day",        ok && near(p.ahDaySleeping, 0.0216882));
    check("project: 2.0081667 % of always-on",         ok && near(p.pctOfAlwaysOn, 2.00816667));
    check("project: awake 0.0083333 % of the time",    ok && std::fabs(p.awakePct - 0.0083333) < 1e-6);
    Projection same;
    check("project: sleep current == awake current is 100 % of always-on",
          project(45.0, 45.0, 0.025, 300.0, &same) && near(same.pctOfAlwaysOn, 100.0));
    Projection bad;
    check("project: refuses a period not longer than the probe", !project(45.0, 0.9, 300.0, 300.0, &bad));
    check("project: refuses a zero awake current",               !project(0.0, 0.0, 0.025, 300.0, &bad));
    check("project: refuses NaN",                                !project(NAN, 0.9, 0.025, 300.0, &bad));
    check("project: refuses a zero probe time",                  !project(45.0, 0.9, 0.0, 300.0, &bad));

    char b[200];
    formatBullet(b, sizeof b, 0.9, p, 300, 0.025);
    check("bullet: the worked example's sentence, exactly",
          std::strcmp(b, "Sleep mode draws 0.90 mA idle; waking for 25 ms every 5 min it uses 2.0 % of the "
                         "always-on charge (0.022 vs 1.080 Ah/day)") == 0);
    if (std::strstr(b, "waking for 25 ms") == nullptr) std::printf("    got: %s\n", b);
    formatBullet(b, sizeof b, 0.9, p, 90, 0.025);
    check("bullet: a period that is not whole minutes says seconds", std::strstr(b, "every 90 s") != nullptr);
    char tiny[8];
    formatBullet(tiny, sizeof tiny, 0.9, p, 300, 0.025);
    check("bullet: a short buffer is cut, never overrun", std::strlen(tiny) == sizeof tiny - 1);
  }

  // ---- a wake that ran over, by hand: 5.5 s on every 60 s -----------------------------
  // 45 mA awake, 0.9 mA asleep:
  //   avg = (45 * 5.5 + 0.9 * 54.5) / 60 = (247.5 + 49.05) / 60 = 4.9425 mA
  //   sleeping 4.9425 * 0.024 = 0.11862 Ah/day; 4.9425 / 45 = 10.983333 % of always-on
  //   awake 5.5 / 60 = 9.1666667 % of the time
  {
    Projection p;
    const bool ok = project(45.0, 0.9, 5.5, 60.0, &p);
    auto near = [](double got, double want) { return std::fabs(got - want) <= 1e-6 * std::fabs(want) + 1e-12; };
    check("cycle: accepted",                              ok);
    check("cycle: average 4.9425 mA",                     ok && near(p.avgMa, 4.9425));
    check("cycle: sleeping 0.11862 Ah/day",               ok && near(p.ahDaySleeping, 0.11862));
    check("cycle: 10.983333 % of always-on",              ok && near(p.pctOfAlwaysOn, 10.98333333));
    check("cycle: awake 9.1666667 % of the time",         ok && near(p.awakePct, 9.16666667));
    char b[200];
    formatBullet(b, sizeof b, 0.9, p, 60, 5.5);
    check("cycle: the bullet, exactly",
          std::strcmp(b, "Sleep mode draws 0.90 mA idle; waking for 5.5 s every 1 min it uses 11.0 % of the "
                         "always-on charge (0.119 vs 1.080 Ah/day)") == 0);
    if (std::strstr(b, "waking for 5.5 s") == nullptr) std::printf("    got: %s\n", b);
    Projection bad;
    check("cycle: refuses a period no longer than the on-time", !project(45.0, 0.9, 10.0, 10.0, &bad));
  }

  // ---- the chosen cycle, by hand: 5 s on every 60 s -----------------------------------
  // 45 mA awake, 0.9 mA asleep:
  //   avg = (45 * 5 + 0.9 * 55) / 60 = (225 + 49.5) / 60 = 4.575 mA; * 0.024 = 0.1098 Ah/day
  //   4.575 / 45 = 10.1666667 % of always-on; awake 5 / 60 = 8.3333333 % of the time
  {
    Projection p;
    const bool ok = project(45.0, 0.9, onTimeMicros(1900000u, kDefaultWindowMs) / 1e6, 60.0, &p);
    auto near = [](double got, double want) { return std::fabs(got - want) <= 1e-6 * std::fabs(want) + 1e-12; };
    check("5 s cycle: average 4.575 mA, 0.1098 Ah/day", ok && near(p.avgMa, 4.575) && near(p.ahDaySleeping, 0.1098));
    check("5 s cycle: 10.1666667 % of always-on, awake 8.3333333 % of the time",
          ok && near(p.pctOfAlwaysOn, 10.16666667) && near(p.awakePct, 8.33333333));
  }

  std::puts("-- the probe's current at the board's temperature now (review, 0.50.0)");
  {
    // amps = (raw - zero) x scale. The probe's conversions used the stored zero; with the zero the
    // temperature asks for, the same conversions read (usedZero - nowZero) x scale more.
    auto near = [](double got, double want, double tol) { return std::fabs(got - want) <= tol; };
    const float apc = -143.05e-6f;                       // the board as built: negative
    // 733a: the reading rises 11 mA/degC, so on a negative scale the raw offset FALLS 77 counts/degC.
    // Zero stamped at 20 degC, the board now at -20 degC: the corrected zero is 40 x 77 = 3080 counts higher.
    const int32_t used = 2790, now = 2790 + 3080;
    const float shift = zeroShiftAmps(used, now, apc);
    check("40 degC colder than the zero's stamp: the uncorrected probe reads 441 mA low", near(shift, 0.4406, 0.001));
    const float rawRead = -0.4406f - 0.040f;             // what the probe averaged: the offset error and a 40 mA draw
    check("...corrected, the car's 40 mA is what is left", near(rawRead + shift, -0.040, 0.001));
    check("...and it no longer looks like a load: 0.48 A uncorrected is at the 0.5 A that ends a sleep", std::fabs(rawRead) > 0.47f && std::fabs(rawRead + shift) < 0.05f);
    check("the same zero: nothing moves", zeroShiftAmps(used, used, apc) == 0.0f);
    check("a positive scale turns the shift over", near(zeroShiftAmps(used, now, 143.05e-6f), -0.4406, 0.001));
    check("no overflow at the ends of an int32", std::isfinite(zeroShiftAmps(INT32_MAX, INT32_MIN, apc)));
  }

  std::printf("%d failure(s)\n", fails);
  return fails == 0 ? 0 : 1;
}
