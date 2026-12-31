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

  std::puts("\n-- the last sync, carried through a deep sleep (review, 0.50.0) ----------");
  {
    // Every deep-sleep wake is a boot, and the sync lived in RAM: a board that had slept read "never synced"
    // until a phone connected, so the start after a long park was stored without REST_8H.
    const uint32_t syncE = 1790000000u;
    const int64_t syncUs = (int64_t)syncE * 1000000LL + 137;          // the RTC, read straight back after being set
    const int64_t nowUs3d = syncUs + 3LL * 86400LL * 1000000LL;
    boolv("the wake from a deep sleep, an intact record: taken back", syncCarryUsable(true, true, syncE, syncUs, nowUs3d), true);
    boolv("any other reset (a crash, the reset pin, a power-on): not", syncCarryUsable(false, true, syncE, syncUs, nowUs3d), false);
    boolv("a record whose magic or CRC failed: not", syncCarryUsable(true, false, syncE, syncUs, nowUs3d), false);
    boolv("an epoch outside 2020..2100: not", syncCarryUsable(true, true, 1500000000u, 1500000000LL * 1000000LL, nowUs3d), false);
    boolv("a base that is not the clock that epoch was set on (3 s apart): not", syncCarryUsable(true, true, syncE, syncUs + 3000000LL, nowUs3d), false);
    boolv("...2 s apart is the limit", syncCarryUsable(true, true, syncE, (int64_t)syncE * 1000000LL + kSyncCarrySlackUs, nowUs3d), true);
    boolv("a sync from the future (the clock went backwards): not", syncCarryUsable(true, true, syncE, syncUs, syncUs - 1), false);
    boolv("no upper age: a 40-day-old sync is still a fact, and confidence() calls it Stale", syncCarryUsable(true, true, syncE, syncUs, syncUs + 40LL * 86400LL * 1000000LL), true);
    // ⚠️ THE FLOOR IS SAVED FROM THE CORRECTED CLOCK, SO IT IS COMPARED WITH THE CORRECTED CLOCK
    // (floorAhead; Clock.cpp takes the carried sync back first). A sleeping board, two days after its
    // sync, with +1000 ppm in force - one second of quantisation between two syncs ten minutes apart:
    // the correction K is 173 s by then. One wake a minute for six hours, the floor saved whenever it
    // is 600 s behind, exactly as Store::poll does on a timed wake.
    boolv("no floor: nothing to step to", floorAhead(syncE, 0u), false);
    boolv("a clock never set (0) is behind any floor", floorAhead(0u, syncE), true);
    boolv("the clock at the floor, or past it: not stepped", !floorAhead(syncE, syncE) && !floorAhead(syncE + 1u, syncE), true);
    {
      const float ppm = 1000.0f;
      int64_t rtc = syncUs + 48LL * 3600LL * 1000000LL;                           // the RTC, which nothing steps here
      uint32_t floorS = correctedEpoch(rtc, syncUs, ppm);                         // saved from the corrected clock
      eq("(48 h at +1000 ppm: the corrected clock is 172 s ahead of the RTC)", (long long)floorS - (long long)(rtc / 1000000LL), 172);
      bool stepped = false, rawWouldStep = false, monotonic = true;
      uint32_t last = floorS;
      for (int wake = 0; wake < 360; ++wake) {
        rtc += 60LL * 1000000LL;
        const uint32_t now = correctedEpoch(rtc, syncUs, ppm);                     // the base is back in force at every wake
        stepped = stepped || floorAhead(now, floorS);
        rawWouldStep = rawWouldStep || floorAhead((uint32_t)(rtc / 1000000LL), floorS);
        monotonic = monotonic && now >= last && now - last <= 61u;
        last = now;
        if (floorBehindS(now, floorS) >= 600u) floorS = now;
      }
      boolv("six hours of wakes: the floor is never ahead of the corrected clock, so nothing is stepped", stepped, false);
      boolv("...and the clock moves 60 or 61 s a wake, never back and never by the correction again", monotonic, true);
      boolv("(compared with the RAW clock, as first written, it would have stepped)", rawWouldStep, true);
      eq("after those six hours the clock is still the RTC plus one correction: 194 s", (long long)last - (long long)(rtc / 1000000LL), 194);
    }
    // The time since a carried sync ran on the RC oscillator: never a base for drift.
    eq("drift base: the last sync of this boot", driftBaseEpoch(syncE, false), syncE);
    eq("drift base: none when that sync was carried through a sleep", driftBaseEpoch(syncE, true), 0);
    {
      // 3 days asleep, the RC 1 % fast: 2592 s of error. Against the carried sync that is inside the 10 % step
      // boundary and WOULD be learned - 10,000 ppm folded into every awake second after.
      const uint32_t phone = syncE + 3u * 86400u, ours = phone + 2592u;
      const SyncDecision learned = decideSync(phone, ours, syncE, 0.0f);
      boolv("(what would happen without the rule: 1 % of RC error learned as drift)", learned.learnDrift && learned.correctionPpm < -9000.0f, true);
      const SyncDecision d = decideSync(phone, ours, driftBaseEpoch(syncE, true), 0.0f);
      boolv("with it: accepted, not learned, the correction untouched", d.accept && !d.learnDrift && !d.step && d.correctionPpm == 0.0f, true);
    }
    eq("the record's CRC covers magic, epoch, base, the stale floor and the mark: 24 bytes", (long long)kSyncCarryCrcBytes, 24);

    // ⚠️ A FLOOR THE LAST SYNC OVERTOOK (third review). Four days asleep on an RC oscillator 2 % fast: the
    // clock, and the floor saved from it every ten minutes, are 6912 s ahead of the truth. The phone's sync
    // sets the clock back; the floor never moves backwards (W1-034). As first written, the next boot found
    // the floor "ahead of the clock", stepped the clock up to it and dropped the sync: every wake after a
    // visit undid the phone's correction and stamped its rows in the future.
    {
      const uint32_t truth = syncE + 4u * 86400u;                 // the phone's time at the visit
      const uint32_t fastFloor = truth + 6912u;                   // where the fast clock had put the floor
      eq("the sync set the clock back below the floor: that floor is recorded", staleFloorAtSync(truth, fastFloor), fastFloor);
      eq("a sync at or past the floor records none", staleFloorAtSync(fastFloor, fastFloor) + staleFloorAtSync(fastFloor + 5u, fastFloor), 0);
      const int64_t recUs = (int64_t)truth * 1000000LL + 90;      // the RTC as the sync set it
      const int64_t wakeUs = recUs + 3661LL * 1000000LL;          // an hour awake, then the first timed wake
      const uint32_t nowS = (uint32_t)(wakeUs / 1000000LL);
      boolv("at the first wake after the visit the old floor IS ahead of the clock", floorAhead(nowS, fastFloor), true);
      boolv("...the clock has run since the sync", ranSinceSync(true, truth, recUs, wakeUs), true);
      boolv("...so the floor is known to be stale, and the clock is not stepped to it", floorIsStale(true, fastFloor, fastFloor), true);
      boolv("...and the sync's status comes back, on a deep-sleep wake", syncCarryUsable(true, true, truth, recUs, wakeUs), true);
      boolv("after a crash instead: no status, but the same floor is still not adopted",
            !syncCarryUsable(false, true, truth, recUs, wakeUs) && floorIsStale(ranSinceSync(true, truth, recUs, wakeUs), fastFloor, fastFloor), true);
      // Two hours on, real time has passed that floor: saves resume, and the floor in NVS is a new one.
      const uint32_t newFloor = truth + 7300u;
      boolv("once real time has passed it the floor moves again", floorShouldAdvance(fastFloor, newFloor), true);
      boolv("...and a floor that is not the recorded one is a floor again", floorIsStale(true, fastFloor, newFloor), false);
      boolv("no record of a stale floor: the floor is always a floor", floorIsStale(true, 0u, fastFloor), false);
      boolv("a clock that has NOT run since the sync (the reset pin, a power cut): the floor is a floor",
            floorIsStale(ranSinceSync(true, truth, recUs, 5000000LL), fastFloor, fastFloor), false);
      // Past 30 days correctedEpoch() switches the correction off (its guard against a torn base), so the clock
      // reads behind the floor it saved while corrected. The floor is adopted, as on any boot - but the sync
      // is kept: with the correction off there is nothing left to apply twice (fourth review).
      const int64_t d31 = recUs + 31LL * 86400LL * 1000000LL, d29 = recUs + 29LL * 86400LL * 1000000LL;
      boolv("a sync 31 days old: the correction is off", correctionOff(d31, recUs), true);
      boolv("29 days old: it is on, and a floor ahead of that clock means the sync no longer describes it", correctionOff(d29, recUs), false);
      boolv("no base, or a base in the future: off", correctionOff(d31, 0) && correctionOff(recUs - 5, recUs), true);
      eq("(switching it off at day 30 with +100 ppm takes 259 s off the clock: 258 back, across the second it happens in)",
         (long long)correctedEpoch(recUs + 30LL * 86400LL * 1000000LL, recUs, 100.0f) - (long long)correctedEpoch(recUs + 30LL * 86400LL * 1000000LL + 1000000LL, recUs, 100.0f), 258);
      boolv("ranSinceSync: not with a record that failed its CRC, an epoch out of range, or a base that is not that clock",
            !ranSinceSync(false, truth, recUs, wakeUs) && !ranSinceSync(true, 1500000000u, recUs, wakeUs) && !ranSinceSync(true, truth, recUs + 3000000LL, wakeUs), true);
    }
    // How far the floor is behind the clock (Store::poll on a timed wake).
    eq("floor 600 s behind", floorBehindS(syncE + 600u, syncE), 600);
    eq("floor ahead of the clock: 0", floorBehindS(syncE, syncE + 5u), 0);
    eq("no clock: unknown", floorBehindS(0u, syncE), (long long)UINT32_MAX);
    eq("no floor yet: unknown", floorBehindS(syncE, 0u), (long long)UINT32_MAX);
  }

  std::puts("\n-- Clock.cpp and Store.* are Arduino-bound; pin their shape ----------");
  {
    const std::string clock = wholeFile("src/Clock.cpp");
    boolv("src/Clock.cpp readable (run from the repo root)", !clock.empty(), true);
    {
      const std::string resume = functionBody("src/Clock.cpp", "bool resumeSync(bool *ran, uint32_t *staleFloor)");
      boolv("resumeSync takes the status back through clockmath::syncCarryUsable, on esp_reset_reason() == ESP_RST_DEEPSLEEP",
            resume.find("syncCarryUsable(") != std::string::npos && resume.find("esp_reset_reason() == ESP_RST_DEEPSLEEP") != std::string::npos, true);
      boolv("...only from a record no other reset has marked", resume.find("c.interrupted == 0u && clockmath::syncCarryUsable(") != std::string::npos, true);
      boolv("...drops a record whose clock has not run since the sync", resume.find("*ran = clockmath::ranSinceSync(") != std::string::npos
            && resume.find("g_sync_carry.magic = 0;") != std::string::npos, true);
      boolv("...and after any other reset keeps it, marked: the status is over, the proof that the clock ran on is not",
            resume.find("c.interrupted = 1u;") != std::string::npos, true);
      const std::string beg = functionBody("src/Clock.cpp", "void begin()");
      const size_t res = beg.find("const bool resumed = resumeSync(&ran, &staleFloor);"), ahead = beg.find("clockmath::floorAhead(epochNow(), floorS)");
      boolv("begin() takes the carried sync back BEFORE the floor test, which reads the corrected clock",
            res != std::string::npos && ahead != std::string::npos && res < ahead, true);
      boolv("...and a floor ahead of the clock costs the sync only while the correction is on",
            beg.find("if (resumed && !clockmath::correctionOff(nowUs(), base)) dropSync();") != std::string::npos, true);
      boolv("...and never steps the clock to a floor the last sync overtook",
            beg.find("const bool stale = clockmath::floorIsStale(ran, staleFloor, floorS);") != std::string::npos
            && beg.find("if (!stale && clockmath::floorAhead(epochNow(), floorS)) {") != std::string::npos, true);
      const size_t drop = beg.find("dropSync();"), step = beg.find("setNowUs((int64_t)floorS * 1000000LL);");
      boolv("...and a floor ahead of even that drops the sync for good before the clock is stepped",
            drop != std::string::npos && step != std::string::npos && ahead < drop && drop < step, true);
      const std::string dropB = functionBody("src/Clock.cpp", "void dropSync()");
      boolv("dropSync() forgets it in RAM and in RTC memory",
            dropB.find("last_sync_us    = 0;") != std::string::npos && dropB.find("g_sync_carry.magic = 0;") != std::string::npos, true);
      const std::string s2 = functionBody("src/Clock.cpp", "void syncFromPhone(uint32_t phoneEpoch)");
      const size_t base = s2.find("clockmath::driftBaseEpoch(lastEpoch, sync_carried)"), refuse = s2.find("if (!d.accept) {"), clr = s2.find("sync_carried = false;");
      boolv("syncFromPhone measures drift against driftBaseEpoch(lastEpoch, sync_carried)", base != std::string::npos, true);
      boolv("...and only an ACCEPTED sync clears the mark: a refused SetTime must not let the next one learn the sleep",
            refuse != std::string::npos && clr != std::string::npos && base < refuse && refuse < clr, true);
      boolv("syncFromPhone writes the record for the next wake", s2.find("memcpy(&g_sync_carry, &c, sizeof c);") != std::string::npos, true);
      const size_t staleAt = s2.find("c.staleFloor = clockmath::staleFloorAtSync(phoneEpoch, last_floor_save);"), saveAt = s2.find("saveFloor(phoneEpoch);");
      boolv("...with the floor it overtook, read before saveFloor() can move the floor",
            staleAt != std::string::npos && saveAt != std::string::npos && staleAt < saveAt, true);
      boolv("the record is RTC memory that no constructor touches", clock.find("RTC_NOINIT_ATTR clockmath::SyncCarry g_sync_carry;") != std::string::npos, true);
    }
    const std::string sync = functionBody("src/Clock.cpp", "void syncFromPhone(uint32_t phoneEpoch)");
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
    boolv("...except on a sleep cycle's timed wake, where it waits until the floor is behind (store::wakeFloorDue)",
          poll.find("sleep_window_ && !floor_saved_this_boot_ && !store::wakeFloorDue(clk::floorBehindS())") != std::string::npos
          && poll.find("!wakeNotDue") != std::string::npos, true);
  }

  std::printf("\n%s (%d failure%s)\n", fails ? "FAILED" : "all vectors pass", fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
