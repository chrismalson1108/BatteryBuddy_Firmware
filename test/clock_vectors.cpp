// The clock's decisions (src/ClockMath.h), and the shape of the code that
// applies them (src/Clock.cpp, src/Store.cpp - Arduino-bound, pinned by text).
//
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/clock_vectors.cpp -o /tmp/ck && /tmp/ck
//   (run from the repository root: the last section reads src/Clock.cpp and src/Store.*)
//
// ⚠️ THE DEFECT THIS EXISTS FOR (W2-020): every SetTime set the board clock
// back by its uptime, because the BLE handler computed the epoch AT BOOT and
// handed it to a method that passed it to the clock as NOW. A phone connecting
// after sixteen hours up put the clock sixteen hours into the past, and every
// crank and log row after it was dated into history that had already happened.
// The time handed to the clock must be the time read back - vector (a).

#include "../src/ClockMath.h"
#include <cstdio>
#include <cstring>
#include <string>

static int fails = 0;
static void eq(const char* what, long long got, long long want) {
  if (got != want) fails++;
  std::printf("%-68s got %11lld want %11lld %s\n", what, got, want, got == want ? "ok" : "FAIL");
}
static void boolv(const char* what, bool got, bool want) {
  if (got != want) fails++;
  std::printf("%-68s got %11s want %11s %s\n", what, got ? "true" : "false",
              want ? "true" : "false", got == want ? "ok" : "FAIL");
}
static void near(const char* what, float got, float want, float tol) {
  const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%-68s got %11.2f want %11.2f %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static std::string wholeFile(const char* path) {
  std::FILE* f = std::fopen(path, "rb");
  if (!f) return std::string();
  std::string all;
  char chunk[4096];
  size_t n;
  while ((n = std::fread(chunk, 1, sizeof(chunk), f)) > 0) all.append(chunk, n);
  std::fclose(f);
  return all;
}
static std::string functionBody(const char* path, const char* signature) {
  const std::string all = wholeFile(path);
  const size_t at = all.find(signature);
  if (at == std::string::npos) return std::string();
  const size_t end = all.find("\n}\n", at);
  return end == std::string::npos ? std::string() : all.substr(at, end - at);
}

int main() {
  using namespace clockmath;
  const uint32_t E = 1700000000u;              // 2023-11-14, a real time
  const int64_t Eus = (int64_t)E * 1000000LL;

  std::puts("-- correctedEpoch: the time handed to the clock IS the time read back --");
  // (a) At the instant of a sync, with the largest correction the clamp
  // allows, the epoch is exactly the phone's. Before this, a torn base or a
  // mis-set base could make even this read wrong.
  eq("(a) at the sync instant with +50000 ppm: E", correctedEpoch(Eus, Eus, 50000.0f), E);
  eq("    ...and with -50000 ppm: E", correctedEpoch(Eus, Eus, -50000.0f), E);
  eq("an hour later at +1000 ppm: E + 3600 + 3.6", correctedEpoch(Eus + 3600000000LL, Eus, 1000.0f), E + 3603);
  eq("an hour later at -1000 ppm: E + 3600 - 3.6", correctedEpoch(Eus + 3600000000LL, Eus, -1000.0f), E + 3596);
  eq("no correction in force: the plain RTC", correctedEpoch(Eus + 3600000000LL, Eus, 0.0f), E + 3600);
  eq("no sync this boot (base 0): the plain RTC", correctedEpoch(Eus + 3600000000LL, 0, 50000.0f), E + 3600);
  // (b) A torn 64-bit read of the base (W2-017): elapsed of order 1e15 us.
  // 1e15 us x 5 % = 5e13 us = 1.6 years added to the stamp. The reader-side
  // bound returns the uncorrected epoch instead.
  eq("(b) elapsed 1e15 us (torn base) at +50000 ppm: uncorrected, not E+1.6y",
     correctedEpoch(Eus, Eus - 1000000000000000LL, 50000.0f), E);
  eq("    elapsed 31 days: uncorrected (past the 30-day bound)",
     correctedEpoch(Eus + 31LL * 86400LL * 1000000LL, Eus, 50000.0f), E + 31 * 86400);
  eq("    elapsed 29 days at +1000 ppm: corrected (+2505.6 s)",
     correctedEpoch(Eus + 29LL * 86400LL * 1000000LL, Eus, 1000.0f), E + 29 * 86400 + 2505);
  eq("    a base in the future (negative elapsed): uncorrected",
     correctedEpoch(Eus, Eus + 5000000LL, 50000.0f), E);
  eq("an RTC below 2020 has never been set: 0, the contract's sentinel",
     correctedEpoch(1000000000LL * 1000000LL, 0, 0.0f), 0);
  eq("exactly 2020-01-01 is a time", correctedEpoch((int64_t)kEpochMin * 1000000LL, 0, 0.0f), kEpochMin);

  std::puts("\n-- decideSync: a step is adopted, never learned as drift -----------");
  {
    // (c) Phone says E+3600; we think E; last sync (phone's value) was E-3600.
    // Elapsed 7200 s, our error -3600 s: that is 50 % of the interval, which
    // no oscillator does - it is the uptime bug, a stale floor, or a bad phone
    // clock. Adopt the phone's time; do NOT fold it into the correction.
    SyncDecision d = decideSync(E + 3600, E, E - 3600, 0.0f);
    boolv("(c) 3600 s off over 7200 s: accept", d.accept, true);
    boolv("    ...but it is a STEP, not drift: learnDrift false", d.learnDrift, false);
    boolv("    ...and it SAYS so: step true (the console line is gated on it)", d.step, true);
    boolv("    ...correction untouched (0)", d.correctionPpm == 0.0f, true);
    boolv("    ...driftPpm is NaN, not a number someone could log", std::isnan(d.driftPpm), true);
    // The old code would have learned -500000 ppm and clamped to +50000 - the
    // clock would then run 5 % fast for ever. Pin that the clamp is NOT what
    // saved us here.
    boolv("    ...and not the +50000 clamp the old code produced", d.correctionPpm != 50000.0f, true);

    // (d) 5 s over 7200 s is 694 ppm - real RC drift, learned.
    d = decideSync(E + 7200, E + 7205, E, 0.0f);
    boolv("(d) 5 s over 7200 s: accept", d.accept, true);
    boolv("    ...learnDrift true", d.learnDrift, true);
    boolv("    ...not a step", d.step, false);
    near("    ...driftPpm ~ 694", d.driftPpm, 694.44f, 0.5f);
    near("    ...correction becomes -694 (accumulated from 0)", d.correctionPpm, -694.44f, 0.5f);
    d = decideSync(E + 7200, E + 7205, E, -300.0f);
    near("    with -300 in force it accumulates to -994", d.correctionPpm, -994.44f, 0.5f);

    // ⚠️ "NOT LEARNED" IS NOT "A STEP". A re-sync inside kMinDriftElapsedS, or
    // the first sync of a boot, is neither; the old console line printed
    // "step of 0 s ... not folded into the drift correction" for a phone that
    // reconnected within five minutes, which reads as a fault on the serial
    // log Chris reads.
    d = decideSync(E + 120, E + 120, E, 0.0f);
    boolv("a re-sync 120 s later, no error: not learned", d.learnDrift, false);
    boolv("    ...and NOT a step either", d.step, false);
    d = decideSync(E + 120, E + 121, E, 0.0f);
    boolv("a re-sync 120 s later, 1 s off (quantisation): not a step", d.step, false);
    d = decideSync(E, 0, 0, 0.0f);
    boolv("the first sync of a boot (no clock, no prior sync): not a step", d.step, false);
    d = decideSync(E + 3600, E, 0, 0.0f);
    boolv("a clock restored from the floor but no prior sync: not a step", d.step, false);

    // The boundary: 10 % of elapsed, floored at 60 s.
    d = decideSync(E + 7200, E + 7200 + 720, E, 0.0f);
    boolv("720 s over 7200 s (exactly 10 %): learned", d.learnDrift, true);
    d = decideSync(E + 7200, E + 7200 + 721, E, 0.0f);
    boolv("721 s over 7200 s: a step", d.learnDrift, false);
    boolv("    ...flagged as one", d.step, true);
    d = decideSync(E + 400, E + 400 + 60, E, 0.0f);
    boolv("60 s over 400 s (the 60 s floor, 15 %): learned", d.learnDrift, true);
    d = decideSync(E + 400, E + 400 + 61, E, 0.0f);
    boolv("61 s over 400 s: a step", d.learnDrift, false);
    // A genuinely bad oscillator, 5 % = 15 s over 300 s, is inside the bound:
    // the guard cannot suppress real drift (the WP's stated risk).
    d = decideSync(E + 301, E + 301 + 15, E, 0.0f);
    boolv("a 5 % oscillator (15 s over 301 s) is still learned", d.learnDrift, true);
    near("    ...at ~49834 ppm, inside the clamp", d.driftPpm, 49833.9f, 1.0f);
    d = decideSync(E + 301, E + 301 + 16, E, 0.0f);
    near("16 s over 301 s would be 53156 ppm: learned, then clamped to -50000", d.correctionPpm, -50000.0f, 0.01f);

    // No previous sync, no clock, or too soon: accept, learn nothing.
    d = decideSync(E, 0, 0, 123.0f);
    boolv("first sync of a boot: accept", d.accept, true);
    boolv("    ...no drift to learn", d.learnDrift, false);
    boolv("    ...correction carried unchanged (123)", d.correctionPpm == 123.0f, true);
    d = decideSync(E + 300, E + 300, E, 0.0f);
    boolv("300 s since the last sync: too short to learn", d.learnDrift, false);
    d = decideSync(E + 301, E + 301, E, 0.0f);
    boolv("301 s: long enough", d.learnDrift, true);
    near("    ...zero error learns zero drift", d.driftPpm, 0.0f, 0.001f);
    d = decideSync(E - 10, E, E, 0.0f);
    boolv("a phone epoch BEFORE the last sync (negative elapsed): no learning", d.learnDrift, false);
    boolv("    ...but still accepted (the phone is the authority)", d.accept, true);
  }

  std::puts("\n-- acceptPhoneEpoch: the plausibility window [2020, 2100) -----------");
  boolv("0 (never synced) is refused", acceptPhoneEpoch(0), false);
  boolv("2019-12-31 23:59:59 is refused", acceptPhoneEpoch(1577836799u), false);
  boolv("2020-01-01 is accepted", acceptPhoneEpoch(1577836800u), true);
  boolv("1700000000 (2023) is accepted", acceptPhoneEpoch(1700000000u), true);
  boolv("2099-12-31 23:59:59 is accepted", acceptPhoneEpoch(4102444799u), true);
  boolv("2100-01-01 is refused", acceptPhoneEpoch(4102444800u), false);
  boolv("0xFFFFFFFF (an uninitialised buffer) is refused", acceptPhoneEpoch(0xFFFFFFFFu), false);
  {
    SyncDecision d = decideSync(0xFFFFFFFFu, E, E - 3600, 0.0f);
    boolv("decideSync refuses what acceptPhoneEpoch refuses", d.accept, false);
    boolv("    ...and learns nothing from it", d.learnDrift, false);
    d = decideSync(1500000000u, E, E - 3600, 0.0f);   // 2017
    boolv("decideSync(2017, ...) refused", d.accept, false);
  }

  std::puts("\n-- floorShouldAdvance: the persisted floor only moves forward -------");
  // W1-034: syncFromPhone wrote the floor directly, bypassing this - and with
  // the uptime bug feeding it, a board up 40 minutes moved its floor back
  // 2400 s on every reconnect.
  boolv("1789997600 after 1790000000: NOT advanced (the W1-034 case)", floorShouldAdvance(1790000000u, 1789997600u), false);
  boolv("1790000001 after 1790000000: advanced", floorShouldAdvance(1790000000u, 1790000001u), true);
  boolv("equal: not advanced (no NVS write for nothing)", floorShouldAdvance(1790000000u, 1790000000u), false);
  boolv("0 never advances anything", floorShouldAdvance(1790000000u, 0), false);
  boolv("0 does not advance an empty floor either", floorShouldAdvance(0, 0), false);
  boolv("the first real time advances an empty floor", floorShouldAdvance(0, E), true);

  std::puts("\n-- Clock.cpp and Store.* are Arduino-bound; pin their shape ----------");
  {
    const std::string clock = wholeFile("src/Clock.cpp");
    boolv("src/Clock.cpp readable (run from the repo root)", !clock.empty(), true);
    // RE-PINNED 0.47.0 (app OPEN_WORK E45 F2): syncFromPhone returns whether it
    // adopted the time, so Store restamps held rows only after a real sync.
    const std::string sync = functionBody("src/Clock.cpp", "bool syncFromPhone(uint32_t phoneEpoch)");
    boolv("syncFromPhone found under its 0.47.0 signature (bool)", !sync.empty(), true);
    {
      const size_t refuse = sync.find("return false;");
      const size_t marker = sync.find("nvs.putUInt(\"syncgen\", g_rtc_gen)");
      boolv("syncFromPhone refuses (return false) BEFORE it can record the generation as phone-set",
            refuse != std::string::npos && marker != std::string::npos && refuse < marker, true);
    }
    boolv("syncFromPhone decides through clockmath::decideSync", sync.find("decideSync(") != std::string::npos, true);
    boolv("syncFromPhone's 'step of N s' line is gated on d.step, not on 'not learned'",
          sync.find("d.step") != std::string::npos, true);
    boolv("syncFromPhone persists the floor through saveFloor() - the monotonic guard",
          sync.find("saveFloor(") != std::string::npos, true);
    boolv("...and no longer writes the floor key directly",
          sync.find("putUInt(\"floor\"") == std::string::npos, true);
    boolv("...and no longer assigns last_floor_save itself",
          sync.find("last_floor_save =") == std::string::npos, true);
    const std::string now = functionBody("src/Clock.cpp", "uint32_t epochNow()");
    boolv("epochNow computes through clockmath::correctedEpoch", now.find("correctedEpoch(") != std::string::npos, true);
    boolv("epochNow snapshots the 64-bit base under the lock", now.find("portENTER_CRITICAL(") != std::string::npos, true);
    boolv("syncFromPhone stores the base under the lock", sync.find("portENTER_CRITICAL(") != std::string::npos, true);
    const std::string begin = functionBody("src/Clock.cpp", "void begin()");
    boolv("begin() seeds last_floor_save so the guard spans a reboot",
          begin.find("last_floor_save = ") != std::string::npos, true);
    // 0.47.0 (review R-F2): "was this RTC set by a phone" is an NVS generation,
    // never RTC memory (scripts/check_rtc_layout.py pins .rtc_noinit). A floor
    // restore starts a new generation, so a soft reset inside such a boot
    // still holds its log rows (PreSync.h).
    boolv("begin() starts a new RTC generation on a floor restore",
          begin.find("g_rtc_gen += 1;") != std::string::npos && begin.find("nvs.putUInt(\"rtcgen\", g_rtc_gen)") != std::string::npos, true);
    boolv("begin() calls the RTC phone-set only when syncgen exists and equals rtcgen",
          begin.find("haveSyncGen && syncGen == g_rtc_gen") != std::string::npos, true);
    boolv("Clock.cpp declares no RTC_NOINIT / RTC_DATA state (it would move g_crumbs, g_saved and the IDF clock)",
          clock.find("RTC_NOINIT_ATTR") == std::string::npos && clock.find("RTC_DATA_ATTR") == std::string::npos, true);
    // The critical section must not wrap settimeofday or NVS: both appear in
    // syncFromPhone, so pin that each lock is released before them by checking
    // the text order: the LAST portEXIT precedes the setNowUs call? Too
    // brittle. Pin instead that nvs.put* never appears between an ENTER and
    // its EXIT anywhere in the file.
    bool nvsInsideLock = false;
    size_t pos = 0;
    while ((pos = clock.find("portENTER_CRITICAL(", pos)) != std::string::npos) {
      const size_t exitAt = clock.find("portEXIT_CRITICAL(", pos);
      if (exitAt == std::string::npos) { nvsInsideLock = true; break; }
      const std::string inside = clock.substr(pos, exitAt - pos);
      if (inside.find("nvs.") != std::string::npos || inside.find("settimeofday") != std::string::npos ||
          inside.find("setNowUs(") != std::string::npos || inside.find("gettimeofday") != std::string::npos ||
          inside.find("nowUs()") != std::string::npos || inside.find("LOG(") != std::string::npos ||
          inside.find("LOG.") != std::string::npos)   // LOG.field / LOG.section print too
        nvsInsideLock = true;
      pos = exitAt;
    }
    boolv("no NVS write, time-of-day call or LOG inside any critical section", nvsInsideLock, false);
    boolv("Clock.cpp subtracts no uptime from any epoch", clock.find("millis()") == std::string::npos, true);

    const std::string store = wholeFile("src/Store.cpp");
    const std::string storeH = wholeFile("src/Store.h");
    boolv("Store::syncClock(uint32_t nowEpoch) exists", store.find("void StoreClass::syncClock(uint32_t nowEpoch)") != std::string::npos, true);
    boolv("Store.cpp has no epoch_at_boot_ member left", store.find("epoch_at_boot_") == std::string::npos, true);
    boolv("Store.h has no epoch_at_boot_ member left", storeH.find("epoch_at_boot_") == std::string::npos, true);
    boolv("Store.cpp subtracts no uptime from any epoch", store.find("millis() / 1000") == std::string::npos &&
          store.find("millis()/1000") == std::string::npos, true);
    const std::string sc = functionBody("src/Store.cpp", "void StoreClass::syncClock(uint32_t nowEpoch)");
    boolv("syncClock passes the phone's epoch UNCHANGED to clk::syncFromPhone",
          sc.find("clk::syncFromPhone(nowEpoch)") != std::string::npos, true);
    // RE-PINNED at integration: this used to pin the one-line setEpochAtBoot ->
    // syncClock compile bridge that kept Ble.cpp building until it switched to
    // syncClock. Ble.cpp has switched, so the bridge is gone, and a method
    // under the old name would invite the old uptime-subtracting caller back.
    boolv("Store.h declares no setEpochAtBoot (the old name invited epoch - uptime)",
          storeH.find("void setEpochAtBoot") == std::string::npos, true);
    const std::string poll = functionBody("src/Store.cpp", "void StoreClass::poll()");
    boolv("Store::poll saves the floor once on the first synced poll, then every 600 s",
          poll.find("floor_saved_this_boot_") != std::string::npos && poll.find("600000u") != std::string::npos, true);
  }

  std::printf("\n%s (%d failure%s)\n", fails ? "FAILED" : "all vectors pass", fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
