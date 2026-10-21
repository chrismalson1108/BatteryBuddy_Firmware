// The wiring soc::Tracker never had, and the ordering trap inside it.
//
//   c++ -std=c++17 -O1 -Wall -o /tmp/socw test/socwiring_vectors.cpp && /tmp/socw
//
// ⚠️ THE TRACKER WAS DEAD CODE ON THE BOARD. main.cpp fed it samples and never
// called setSoc(), so anchored_ stayed false, closeWindow() returned on its
// first line every minute, learn() was never invoked and est.socPct was never
// written. It compiled, its own vectors passed, and it published nothing. The
// first three cases here are what that looked like from outside.

#include "../src/Soc.h"
#include "../src/Estimate.h"
#include "../src/OcvAnchor.h"
#include "../src/TempStuck.h"
#include "../lib/Ble/src/BleWire.h"
#include <cstdio>
#include <cmath>

using wire::SIZE_RAW_STATE;
using wire::packRawState;

static int fails = 0;
static void near(const char* what, float got, float want, float tol) {
  const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%-58s got %9.4f  want %9.4f  %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static void boolv(const char* what, bool got, bool want) {
  if (got != want) fails++;
  std::printf("%-58s got %9s  want %9s  %s\n", what, got ? "true" : "false",
              want ? "true" : "false", got == want ? "ok" : "FAIL");
}

static void eqi(const char* what, long got, long want) {
  if (got != want) fails++;
  std::printf("%-58s got %9ld  want %9ld  %s\n", what, got, want, got == want ? "ok" : "FAIL");
}

/** RawState byte 1 as the board would send it for this tracker (main.cpp's publish block). */
static uint8_t byte1(const soc::Tracker& t, uint32_t nowMs, uint32_t nowEpoch, bool synced) {
  live::RawState r;
  r.anchored      = t.anchored() ? 1 : 0;
  r.anchorKind    = t.wireKindBit();
  r.anchorAgeCode = t.wireAgeCode(nowMs, nowEpoch, synced);
  uint8_t b[SIZE_RAW_STATE];
  packRawState(r, b);
  return b[1];
}

/**
 * main.cpp's anchor block, minus the RawState stores and the LOG lines
 * (test/mainwiring_vectors.cpp pins main.cpp to the same calls in the same
 * order): close the trip - learning only if soc::Tracker::kLearnEnabled and the
 * temperature is measured - then decide, then anchor.
 */
static est::OcvAnchorDecision restStep(soc::Tracker& t, bool& tripOpen, ocvw::Method m, float volts,
                                       float tempC, uint32_t nowMs, uint32_t epoch) {
  const float socTrue = est::socFromOcv(volts, 0, tempC);
  if (tripOpen && t.anchored()) {
    if (soc::Tracker::kLearnEnabled && std::isfinite(tempC)) t.learn(socTrue, tempC);
    else t.closeTrip();
    tripOpen = false;
  }
  const est::OcvAnchorDecision d = est::ocvAnchorDecision(m, volts, tempC, t.anchored());
  if (d.anchor) t.setSoc(socTrue, d.kind, nowMs, epoch);
  return d;
}

/** One minute of steady current, as the loop would feed it at 50 ms. */
static void runMinute(soc::Tracker& t, float amps, float tempC) {
  for (int i = 0; i < 1200; i++) t.sample(amps, tempC, 0.05f);
  t.closeWindow();
}

int main() {
  const float CCA = 600.0f;          // -> 60 Ah, 216000 As full at 25 C

  std::printf("-- the defect: an unanchored tracker is inert --------------------\n");
  {
    soc::Tracker t;
    t.setCapacity(CCA);
    boolv("a fresh tracker is not anchored", t.anchored(), false);
    const float before = t.soc();
    // A 10 A charge for a minute is 600 As, about 0.28% of a 60 Ah battery.
    runMinute(t, 10.0f, 25.0f);
    near("unanchored: an hour of charge moves SOC not at all",
         t.soc() - before, 0.0f, 1e-6f);
  }

  std::printf("\n-- anchored, it counts ------------------------------------------\n");
  {
    soc::Tracker t;
    t.setCapacity(CCA);
    t.setSoc(50.0f);
    boolv("setSoc anchors it", t.anchored(), true);
    runMinute(t, 10.0f, 25.0f);
    // 600 As * 0.90 charge acceptance (25 C band) / 216000 As * 100
    near("one minute at +10 A", t.soc() - 50.0f, 0.25f, 0.01f);

    soc::Tracker d;
    d.setCapacity(CCA);
    d.setSoc(50.0f);
    runMinute(d, -10.0f, 25.0f);
    near("one minute at -10 A (discharge is ~lossless)", d.soc() - 50.0f, -0.2778f, 0.01f);
  }

  std::printf("\n-- capacity must be set or it stays inert -----------------------\n");
  {
    // g_battery_cca was never assigned, so this was the real state on the board
    // even if something had anchored it.
    soc::Tracker t;
    t.setSoc(50.0f);                 // anchored, but no capacity
    runMinute(t, 10.0f, 25.0f);
    near("no capacity: SOC cannot move", t.soc() - 50.0f, 0.0f, 1e-6f);
  }

  std::printf("\n-- anchored with capacity 0 must not be PUBLISHED (W2-008) ---------\n");
  {
    // A board whose commissioning write never landed: anchored at 80 % from a
    // rested OCV, then 10 h at -30 A. closeWindow() cannot move SOC without a
    // capacity, so soc() sits at 80 % through a 300 Ah discharge - and it was
    // published with TF_SOC_VALID. main.cpp now publishes only when
    // `anchored() && capacityAh() > 0`; this is the predicate it tests.
    soc::Tracker t;
    t.setSoc(80.0f);
    for (int m = 0; m < 600; m++) runMinute(t, -30.0f, 25.0f);
    boolv("anchored", t.anchored(), true);
    near("...and frozen at the anchor", t.soc(), 80.0f, 1e-6f);
    boolv("capacityAh() is 0, so the publish predicate is false",
          t.anchored() && t.capacityAh() > 0.0f, false);
    t.setCapacity(600.0f, 0.0f);
    boolv("...and true once a capacity arrives", t.anchored() && t.capacityAh() > 0.0f, true);
  }

  std::printf("\n-- what the learning step actually depends on --------------------\n");
  {
    // ⚠️ I ASSERTED AN ORDERING TRAP HERE THAT DOES NOT EXIST, and this vector
    // is what disproved it. learn() compares socTrue against socAtTripStart_
    // and never reads soc_, so anchoring before or after it gives the same
    // answer. Keeping the case because "these two are independent" is exactly
    // the kind of thing a later reader will re-litigate.
    auto drive = [&](soc::Tracker& t) {
      t.setCapacity(CCA); t.setSoc(50.0f); t.startTrip();
      for (int m = 0; m < 30; m++) runMinute(t, 20.0f, 25.0f);
    };
    soc::Tracker a, b;
    drive(a); drive(b);
    a.setSoc(62.0f); a.learn(62.0f, 25.0f);        // anchor then learn
    b.learn(62.0f, 25.0f); b.setSoc(62.0f);        // learn then anchor
    near("both orders learn the same gain",
         a.gains().chg[2] - b.gains().chg[2], 0.0f, 1e-9f);
    near("and both land on the OCV", a.soc() - b.soc(), 0.0f, 1e-9f);

    // THE REAL DEPENDENCY: startTrip captures soc_ as the baseline, so a trip
    // opened on an unanchored tracker measures against a 50% nothing
    // established. main.cpp only learns when anchored() for this reason.
    soc::Tracker u;
    u.setCapacity(CCA);
    u.startTrip();                                  // never anchored
    for (int m = 0; m < 30; m++) runMinute(u, 20.0f, 25.0f);
    const float g0 = u.gains().chg[2];
    u.learn(62.0f, 25.0f);
    near("an unanchored trip teaches nothing", u.gains().chg[2] - g0, 0.0f, 1e-9f);
  }

  std::printf("\n-- the gain moves toward the truth ------------------------------\n");
  {
    // The counter under-reports when charge acceptance is set too low, so the
    // learned gain must go UP. Getting the sign wrong here makes every
    // correction compound the error it was meant to remove.
    soc::Tracker t;
    t.setCapacity(CCA);
    t.setSoc(50.0f);
    t.startTrip();
    for (int m = 0; m < 30; m++) runMinute(t, 20.0f, 25.0f);
    const float before = t.gains().chg[2];
    const float counter = t.soc();
    t.learn(counter + 3.0f, 25.0f);            // the battery took MORE than counted
    boolv("counter under-read -> charge gain increases", t.gains().chg[2] > before, true);

    soc::Tracker u;
    u.setCapacity(CCA);
    u.setSoc(50.0f);
    u.startTrip();
    for (int m = 0; m < 30; m++) runMinute(u, 20.0f, 25.0f);
    const float before2 = u.gains().chg[2];
    u.learn(u.soc() - 3.0f, 25.0f);            // took LESS than counted
    boolv("counter over-read -> charge gain decreases", u.gains().chg[2] < before2, true);
  }

  std::printf("\n-- a mixed trip teaches nothing, on purpose ---------------------\n");
  {
    // The CDR only attributes error when one side dominated: below 0.2 or above
    // 0.8. In between the two gains are entangled and guessing pushes error
    // from one into the other.
    soc::Tracker t;
    t.setCapacity(CCA);
    t.setSoc(50.0f);
    t.startTrip();
    for (int m = 0; m < 15; m++) runMinute(t,  20.0f, 25.0f);
    for (int m = 0; m < 15; m++) runMinute(t, -20.0f, 25.0f);
    const float c = t.gains().chg[2], d = t.gains().dsg[2];
    t.learn(t.soc() + 2.0f, 25.0f);
    near("half charge half discharge: chg untouched", t.gains().chg[2] - c, 0.0f, 1e-6f);
    near("half charge half discharge: dsg untouched", t.gains().dsg[2] - d, 0.0f, 1e-6f);
  }

  /* ================================================================== *
   * 0.34.0 B2.6: the anchor's kind and age, the anchor policy, learning off
   * ================================================================== */
  const uint32_t H = 3600u;

  std::printf("\n-- the age-code table (mirrors the app's anchorAgeCode, B1.4) ----------\n");
  {
    struct Row { const char* what; bool known; double ageS; int code; };
    const Row rows[] = {
      { "0 s -> 1",               true, 0.0, 1 },
      { "3600 s -> 1",            true, 3600.0, 1 },
      { "3601 s -> 2",            true, 3601.0, 2 },
      { "31 h -> 31",             true, 31.0 * H, 31 },
      { "31 h + 1 s -> 32",       true, 31.0 * H + 1, 32 },
      { "35 h -> 32 (4 h steps)", true, 35.0 * H, 32 },
      { "35 h + 1 s -> 33",       true, 35.0 * H + 1, 33 },
      { "155 h -> 62",            true, 155.0 * H, 62 },
      { "155 h + 1 s -> 63",      true, 155.0 * H + 1, 63 },
      { "10 days -> 63",          true, 240.0 * H, 63 },
      { "unknown -> 63",          false, 0.0, 63 },
      { "NaN -> 63",              true, NAN, 63 },
      { "+Inf -> 63",             true, INFINITY, 63 },
      { "-1 s (clock went back) -> 63, never 'at most 1 h'", true, -1.0, 63 },
      { "-10 h -> 63",            true, -10.0 * H, 63 },
      { "-Inf -> 63",             true, -INFINITY, 63 },
    };
    for (const Row& r : rows) eqi(r.what, soc::anchorAgeCode(r.known, r.ageS), r.code);
    soc::Tracker u;
    eqi("unanchored -> 0 (and byte 1 = 0x00)", u.wireAgeCode(5000u, 1790000000u, true), 0);
    eqi("...byte 1 of an unanchored tracker", byte1(u, 5000u, 1790000000u, true), 0x00);
    // Exhaustive upper-bound property over every code: the bound the app reads
    // (rawState.ts anchorAgeMaxS) encodes to that code, one second more to a later one.
    bool all = true;
    for (int c = 1; c <= 62; ++c) {
      const double bound = (c <= 31 ? c : 31 + 4 * (c - 31)) * (double)H;
      all = all && soc::anchorAgeCode(true, bound) == c && soc::anchorAgeCode(true, bound + 1) > c;
    }
    boolv("codes 1-62: encode(bound) = code, encode(bound + 1 s) > code", all, true);
  }

  std::printf("\n-- the tracker's anchor: kind, age within the boot and across it -----\n");
  {
    const uint32_t E0 = 1790000000u;
    soc::Tracker t; t.setCapacity(640.0f, 50.0f);
    t.setSoc(85.0f, soc::AnchorKind::Rested12h, 1000u, E0);
    eqi("TrueRested this boot: kind bit 1", t.wireKindBit(), 1);
    eqi("3 h later (ms clock): byte 1 = 0x0F (12 h, at most 3 h)", byte1(t, 1000u + 3u * H * 1000u, 0u, false), 0x0F);
    eqi("...the same with a synced clock agreeing", byte1(t, 1000u + 3u * H * 1000u, E0 + 3u * H, true), 0x0F);
    eqi("3 h + 1 ms -> code 4", t.wireAgeCode(1000u + 3u * H * 1000u + 1u, 0u, false), 4);
    // B2.6 review notes (B3.6): within the boot, before the latch, the millis
    // age ALONE - a larger wall-clock age (both ends widened by the clock
    // residual) no longer wins. The wrap that rule once guarded is the latch's
    // job now (the latch-plus-epoch cases below).
    eqi("this boot, not latched: millis alone, a LARGER epoch age (50 h) is ignored -> 1",
        t.wireAgeCode(1000u + 60u * 1000u, E0 + 50u * H, true), 1);
    eqi("...and likewise when the clock is not synced", t.wireAgeCode(1000u + 60u * 1000u, E0 + 50u * H, false), 1);
    eqi("...and when it is SMALLER (clock went back), ms decides",
        t.wireAgeCode(1000u + 5u * H * 1000u, E0 - 100u, true), 5);

    soc::Tracker f; f.setCapacity(640.0f, 50.0f);
    f.setSoc(97.0f, soc::AnchorKind::Rested65, 0u, 0u);
    eqi("65-minute anchor: kind bit 0", f.wireKindBit(), 0);
    eqi("...byte 1 after 20 min = 0x05", byte1(f, 20u * 60u * 1000u, 0u, false), 0x05);

    soc::Tracker legacy; legacy.setSoc(50.0f);
    eqi("one-argument setSoc: kind 0, age unknown -> 0xFD", byte1(legacy, 123456u, E0, true), 0xFD);
  }

  std::printf("\n-- B2.6 review: the age input is never short (millis wrap, clock drift)\n");
  {
    // (a) An UNSTAMPED anchor (epoch 0) ages from millis() alone. Without the
    // latch, 49.7 days + 2 h later the 32-bit difference reads 2 h.
    const uint32_t a0 = 5000u;
    soc::Tracker t; t.setCapacity(640.0f, 50.0f);
    t.setSoc(80.0f, soc::AnchorKind::Rested12h, a0, 0u);
    eqi("unstamped, 2 h: code 2", t.wireAgeCode(a0 + 2u * H * 1000u, 0u, false), 2);
    eqi("unstamped, 155 h exactly: code 62", t.wireAgeCode(a0 + 155u * H * 1000u, 0u, false), 62);
    eqi("unstamped, 155 h + 1 ms: 63 (and latched)", t.wireAgeCode(a0 + 155u * H * 1000u + 1u, 0u, false), 63);
    // Hourly passes up to and past the wrap: never anything but 63.
    bool all63 = true;
    for (uint64_t ms = (uint64_t)a0 + 156ull * H * 1000ull; ms < (uint64_t)a0 + 4294967296ull + 10ull * H * 1000ull;
         ms += (uint64_t)H * 1000ull)
      all63 = all63 && t.wireAgeCode((uint32_t)ms, 0u, false) == 63;
    boolv("hourly from 156 h through the 49.7-day wrap + 10 h: always 63", all63, true);
    eqi("...the wrapped 2 h point itself: 63, not 2",
        t.wireAgeCode((uint32_t)((uint64_t)a0 + 4294967296ull + 2ull * H * 1000ull), 0u, false), 63);
    // Latch plus epoch: after the latch the epoch age is consulted, and only a
    // LARGER one is reported (still code 63); a smaller one, or a wrapped
    // millis value, can never bring the age back under 155 h.
    eqi("latched + stamped: a LARGER epoch age is reported (200 h)",
        [&] { soc::Tracker u; u.setSoc(80.0f, soc::AnchorKind::Rested12h, a0, 1790000000u);
              (void)u.wireAgeCode(a0 + 156u * H * 1000u, 0u, false);
              return (long)(u.anchorAgeS(a0 + 1000u, 1790000000u + 200u * H, true) == 200.0 * H); }(), 1);
    eqi("latched + stamped: a SMALLER epoch age (50 h) after the wrap still reads over 155 h -> 63",
        [&] { soc::Tracker u; u.setSoc(80.0f, soc::AnchorKind::Rested12h, a0, 1790000000u);
              (void)u.wireAgeCode(a0 + 156u * H * 1000u, 0u, false);
              const uint32_t wrapped = (uint32_t)((uint64_t)a0 + 4294967296ull + 2ull * H * 1000ull);
              return (long)(u.anchorAgeS(wrapped, 1790000000u + 50u * H, true) > 155.0 * H
                            && u.wireAgeCode(wrapped, 1790000000u + 50u * H, true) == 63); }(), 1);
    eqi("not latched + stamped (2 h by millis, 50 h by the epoch): code 2, the exact millis age",
        [&] { soc::Tracker u; u.setSoc(80.0f, soc::AnchorKind::Rested12h, a0, 1790000000u);
              return (long)u.wireAgeCode(a0 + 2u * H * 1000u, 1790000000u + 50u * H, true); }(), 2);
    t.setSoc(81.0f, soc::AnchorKind::Rested12h, 7000u, 0u);
    eqi("the next anchor clears the latch: 1 h -> code 1", t.wireAgeCode(7000u + H * 1000u, 0u, false), 1);
    soc::Tracker r; r.restoreSoc(70.0f, soc::AnchorKind::Rested12h, 1790000000u);
    eqi("a restored anchor ignores millis (epoch age only): 3 h", r.wireAgeCode(4000000000u, 1790000000u + 3u * H, true), 3);

    // (b) The clock residual: f = 10 % of the time since the sync at the stamp,
    // f/(1-f) = 11.1 % at the read (a slow clock under-counts the interval
    // itself: the true time is up to s/(1-f), B2.6 review notes, B3.6).
    eqi("clockAllowanceS(never) = 0", (long)soc::clockAllowanceS(UINT32_MAX), 0);
    eqi("clockAllowanceS(0) = 0", (long)soc::clockAllowanceS(0u), 0);
    eqi("clockAllowanceS(1 s) = 1 (rounded up)", (long)soc::clockAllowanceS(1u), 1);
    eqi("clockAllowanceS(24 h) = 8640 s (2.4 h)", (long)soc::clockAllowanceS(24u * H), 8640);
    eqi("anchorStampEpoch(0, ...) stays 0 (untrusted)", (long)soc::anchorStampEpoch(0u, 3600u), 0);
    eqi("anchorStampEpoch: now - 10 % of since-sync", (long)(1790000000u - soc::anchorStampEpoch(1790000000u, 20u * H)), 7200);
    eqi("clockAllowanceReadS(never) = 0", (long)soc::clockAllowanceReadS(UINT32_MAX), 0);
    eqi("clockAllowanceReadS(0) = 0", (long)soc::clockAllowanceReadS(0u), 0);
    eqi("clockAllowanceReadS(900 s) = 100 s (f/(1-f) = 1/9)", (long)soc::clockAllowanceReadS(900u), 100);
    eqi("clockAllowanceReadS(24 h) = 9600 s (2.67 h)", (long)soc::clockAllowanceReadS(24u * H), 9600);
    eqi("anchorAgeNowEpoch: now + 11.1 % of since-sync (600 s -> ceil(66.7) = 67)",
        (long)(soc::anchorAgeNowEpoch(1790000000u, 600u) - 1790000000u), 67);
    // The read-side bound is exact at the edge: a clock 10 % slow counts s = 0.9 t,
    // and t - s = s/9 is exactly the allowance; f alone (10 % of s) fell short.
    {
      const uint32_t t = 90000u, s = 81000u;               // 25 h true, counted 10 % slow
      boolv("a clock 10 % slow: true - counted = clockAllowanceReadS(counted)", t - s == soc::clockAllowanceReadS(s), true);
      boolv("...and f x counted (the old read side) fell short of it", soc::clockAllowanceS(s) < t - s, true);
    }
    eqi("anchorAgeNowEpoch saturates", (long)(soc::anchorAgeNowEpoch(UINT32_MAX - 5u, 3600u) == UINT32_MAX), 1);
    eqi("anchorAgeNowEpoch(0, ...) stays 0", (long)soc::anchorAgeNowEpoch(0u, 3600u), 0);
    // The reviewer's case: an anchor stamped 24 h after a sync on a clock that
    // ran 5 % fast (+72 min), read after a reboot 10 h later on a Fresh clock
    // (synced 600 s ago) that is 1 % slow. True age 10 h.
    const uint32_t T = 1790000000u;                       // the true epoch at the anchor
    const uint32_t clockAtStamp = T + 72u * 60u;          // 5 % of 24 h ahead
    const uint32_t trueRead = T + 10u * H;
    const uint32_t clockAtRead = trueRead - 6u;           // 1 % of 600 s behind
    const uint32_t bare = clockAtRead - clockAtStamp;     // what the bare clocks give
    boolv("the bare clocks under-report it (8 h 48 min < 10 h)", bare < 10u * H, true);
    soc::Tracker x; x.restoreSoc(75.0f, soc::AnchorKind::Rested12h, soc::anchorStampEpoch(clockAtStamp, 24u * H));
    const double widened = x.anchorAgeS(0u, soc::anchorAgeNowEpoch(clockAtRead, 600u), true);
    boolv("widened by the residual: at least the true 10 h", widened >= 10.0 * H, true);
    // stamp = T + 4320 - 8640 = T - 4320; now = T + 36000 - 6 + 67; age 40,381 s = 11.2 h.
    eqi("...code 12 (at most 12 h): over-reported by about 1.2 h, never short",
        x.wireAgeCode(0u, soc::anchorAgeNowEpoch(clockAtRead, 600u), true), 12);
  }

  std::printf("\n-- C8: a restored anchor is reported as restored ---------------------\n");
  {
    const uint32_t E0 = 1790000000u;
    soc::Tracker t; t.setCapacity(640.0f, 50.0f);
    t.restoreSoc(88.0f, soc::AnchorKind::Rested12h, E0);     // anc_k = 2 (12 h) in NVS
    boolv("restored: anchored", t.anchored(), true);
    boolv("...anchorKind() keeps the stored kind for the console", t.anchorKind() == soc::AnchorKind::Rested12h, true);
    eqi("...but byte 1 bit 1 = 0 (C8)", (byte1(t, 5000u, E0 + 2u * H, true) >> 1) & 1, 0);
    eqi("clock not synced yet: age unknown -> 0xFD", byte1(t, 5000u, E0 + 2u * H, false), 0xFD);
    eqi("clock synced, anchor 2 h old by its epoch -> code 2, byte 0x09", byte1(t, 5000u, E0 + 2u * H, true), 0x09);
    eqi("clock synced but behind the anchor epoch -> 63, never 'fresh'", byte1(t, 5000u, E0 - 60u, true), 0xFD);
    soc::Tracker noEp; noEp.restoreSoc(88.0f, soc::AnchorKind::Rested12h, 0u);   // a 0.33 snapshot
    eqi("restored with no anc_ep (0.33 snapshot): 0xFD for ever", byte1(noEp, 5000u, E0, true), 0xFD);
    // A new anchor this boot replaces the restored one completely.
    t.setSoc(84.0f, soc::AnchorKind::Rested12h, 7000u, E0 + 3u * H);
    eqi("a 12-hour anchor taken after the restore: kind 1 again, byte 0x07", byte1(t, 7000u, E0 + 3u * H, true), 0x07);
  }

  std::printf("\n-- C8: unanchored is byte 1 = 0x00 exactly, whatever is left over ----\n");
  {
    live::RawState r;
    r.anchored = 0; r.anchorKind = 1; r.anchorAgeCode = 3;   // stale kind and age from an old anchor
    uint8_t b[SIZE_RAW_STATE];
    packRawState(r, b);
    eqi("anchored 0, kind 1, age 3 -> byte 1 == 0x00", b[1], 0x00);
    r.anchorKind = 1; r.anchorAgeCode = 63;
    packRawState(r, b);
    eqi("anchored 0, kind 1, age 63 -> byte 1 == 0x00", b[1], 0x00);
    r.anchored = 1; r.anchorKind = 0xFF; r.anchorAgeCode = 0xFF;   // out-of-range fields are masked
    packRawState(r, b);
    eqi("anchored 1, kind 0xFF, age 0xFF -> 0xFF (masked, bit 0 set)", b[1], 0xFF);
  }

  std::printf("\n-- PR #31's stuck sensor drives NaN, and the anchor is refused --------\n");
  {
    // 733a, 10-18: 19.625 C (count 314) for good. 2 h parked, then a drive: the
    // detector trips 30 min into it (tempstuck_vectors.cpp "the field case").
    tempstuck::Detector det;
    uint32_t ms = 0;
    for (; ms < 2u * H * 1000u; ms += 1000u) tempstuck::update(det, true, 314, ms, false);
    for (uint32_t end = ms + 40u * 60u * 1000u; ms < end; ms += 1000u) tempstuck::update(det, true, 314, ms, true);
    boolv("the detector holds the reading stuck", det.stuck, true);
    // The estimators' temperature: NaN at once while stuck.
    const float tempC = tempstuck::estimatorTemp(19.625f, NAN, det.stuck, 0u);
    boolv("estimatorTemp is NaN", std::isnan(tempC), true);
    soc::Tracker t; t.setCapacity(640.0f, 50.0f);
    t.setSoc(83.3f, soc::AnchorKind::Rested12h, 0u, 0u);
    bool tripOpen = false;
    // The 10-19 12-hour reading: 12.570 V (rests.json #95 board_ocv 12.57021 /
    // ocv_readings.json 12.5702095 at epoch 1792429999), TrueRested at the frozen
    // 19.625 C (in 0.34.0, NaN). 0.31.2 anchored it: SoC 0.833 -> 0.909 (cloud_soc).
    // In-sample regression pin on one real event, not evidence.
    const est::OcvAnchorDecision d = restStep(t, tripOpen, ocvw::Method::TrueRested, 12.570f, tempC, ms, 0u);
    boolv("TrueRested at NaN: published", d.publish, true);
    boolv("...NOT anchored (reason: temperature)", !d.anchor && d.reason == est::AnchorReason::RefusedTempInvalid, true);
    near("...the counter keeps its own figure", t.soc(), 83.3f, 1e-4f);
  }

  std::printf("\n-- learning off: a 2 h charge trip then a 12 h rest leaves the seeds --\n");
  {
    boolv("soc::Tracker::kLearnEnabled is false (D8)", soc::Tracker::kLearnEnabled, false);
    const soc::Gains seeds;
    soc::Tracker t; t.setCapacity(640.0f, 50.0f);
    t.setSoc(60.0f, soc::AnchorKind::Rested12h, 0u, 0u);
    t.startTrip();
    bool tripOpen = true;
    for (int m = 0; m < 120; m++) runMinute(t, 15.0f, 25.0f);   // 108,000 As: 60 % of 50 Ah
    boolv("the trip was informative (learn() WOULD have moved a gain)", t.tripIsInformative(), true);
    // A reading that disagrees with the counter by 10 points: under learning
    // this moves chg[2] (see "the gain moves toward the truth" above).
    const float vTrue = est::ocvFromSoc(t.soc() - 10.0f, 0, 25.0f);
    const est::OcvAnchorDecision d = restStep(t, tripOpen, ocvw::Method::TrueRested, vTrue, 25.0f, 0u, 0u);
    boolv("the 12-hour reading anchored", d.anchor, true);
    bool same = true;
    for (int i = 0; i < 4; i++) same = same && t.gains().chg[i] == seeds.chg[i] && t.gains().dsg[i] == seeds.dsg[i];
    boolv("every gain is still the seed {0.70 0.80 0.90 0.88}/{1 1 1 1}", same, true);
    boolv("the trip was closed (totals reset, not merged into the next drive)",
          !t.tripOpen() && t.tripChargeAs() == 0.0 && !tripOpen, true);
    // The counterfactual, so the test cannot pass for the wrong reason: learn()
    // itself, called directly on the same evidence, does move the gain.
    soc::Tracker u; u.setCapacity(640.0f, 50.0f);
    u.setSoc(60.0f, soc::AnchorKind::Rested12h, 0u, 0u);
    u.startTrip();
    for (int m = 0; m < 120; m++) runMinute(u, 15.0f, 25.0f);
    u.learn(u.soc() - 10.0f, 25.0f);
    boolv("(learn() called directly still works and moves chg[2])", u.gains().chg[2] != seeds.chg[2], true);
  }

  std::printf("\n-- 65-minute results anchor only an unanchored counter ----------------\n");
  {
    soc::Tracker t; t.setCapacity(640.0f, 50.0f);
    bool tripOpen = false;
    est::OcvAnchorDecision d = restStep(t, tripOpen, ocvw::Method::Extrapolated, 12.60f, 30.0f, 1000u, 0u);
    boolv("fresh board: the 65-minute result anchors (kind 65)", d.anchor && t.anchorKind() == soc::AnchorKind::Rested65, true);
    const float first = t.soc();
    d = restStep(t, tripOpen, ocvw::Method::SettledTerminal, 12.75f, 30.0f, 2000u, 0u);
    boolv("next rest: a 65-minute result does NOT move it", !d.anchor && t.soc() == first, true);
    d = restStep(t, tripOpen, ocvw::Method::TrueRested, 12.50f, 30.0f, 3000u, 0u);
    boolv("a 12-hour reading does", d.anchor && t.soc() != first && t.anchorKind() == soc::AnchorKind::Rested12h, true);
  }

  std::printf("\n%s  (%d failure%s)\n", fails ? "FAILED" : "all vectors pass",
              fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
