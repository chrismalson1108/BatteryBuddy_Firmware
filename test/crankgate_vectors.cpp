// The gate finishCrank applies before a record is allowed to exist, asserted
// against the REAL records that made it necessary.
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/crankgate_vectors.cpp -o /tmp/cg && /tmp/cg
//
// WHAT THIS EXISTS TO STOP. On 2026-09-26 (device 441d644f7402) the board
// stored ten records and three of them were cranks. #1-3 were the ADC returning
// zero counts; #5-8 were accessory transients WHILE DRIVING, measured against
// the alternator's 13.1-13.25 V and yielding 32-60 mOhm against a genuine 9.3.
// They were synced, shown, and fed into the health figure. The gate in
// CrankGate.h removed them - and until this file nothing tested it: lowering
// kMinCrankAmps from 50 A to 5 A passed all eleven host suites, because none of
// them could include Sampler.cpp. The rows below were read back from
// crank_events, not made up.
#include "../src/CrankGate.h"
#include "../src/CrankRecord.h"
#include <cstdio>
#include <cmath>
#include <cstddef>
#include <string>

static int fails = 0;
static const char* name(crank::Reject r) { return crank::rejectName(r); }
static void yes(const char* what, bool got, bool want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-62s got %-18s want %-18s %s\n", what, got ? "true" : "false",
              want ? "true" : "false", ok ? "ok" : "FAIL");
}
static void eq(const char* what, unsigned long got, unsigned long want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-62s got %-18lu want %-18lu %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static void is(const char* what, crank::Reject got, crank::Reject want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-62s got %-18s want %-18s %s\n", what, name(got), name(want),
              ok ? "ok" : "FAIL");
}

int main() {
  using crank::Reject;
  using crank::gate;

  std::printf("--- the seven false records of 2026-09-26, as stored ---\n");
  // (i_at_vmin, v_rest, v_min). #1-3: the ADC reading zeros. The draw test
  // fires first because it is evaluated first; the v_min test would also have.
  is("#1  ADC zeros  i -0.18  rest 12.063  min 0.002", gate(-0.183821f, 12.062902f, 0.002117f), Reject::NoStarter);
  is("#2  ADC zeros  i -0.20  rest 12.086  min 0.017", gate(-0.2f,      12.086356f, 0.017f),    Reject::NoStarter);
  is("#3  ADC zeros  i -0.20  rest 12.080  min 0.002", gate(-0.2f,      12.079567f, 0.002f),    Reject::NoStarter);
  // #5-8: driving. Small draws AND an alternator rest - both tests would fire.
  is("#5  driving    i -12.5  rest 13.253  min 12.502", gate(-12.538006f, 13.253468f, 12.501909f), Reject::NoStarter);
  is("#6  driving    i -16.1  rest 13.085  min 12.540", gate(-16.1f,      13.084606f, 12.54f),     Reject::NoStarter);
  is("#7  driving    i -19.2  rest 13.150  min 12.528", gate(-19.150259f, 13.150047f, 12.528123f), Reject::NoStarter);
  is("#8  driving    i -22.8  rest 13.251  min 12.388", gate(-22.797062f, 13.250541f, 12.387556f), Reject::NoStarter);

  std::printf("\n--- each test stands on its own: the rows again, with the earlier test passed ---\n");
  // A starter-sized draw with the same rest and minimum. If the draw test were
  // the only one, a big accessory load while driving would be a crank.
  is("#5  rest 13.253 with a 600 A draw -> engine was running", gate(-600.0f, 13.253468f, 12.501909f), Reject::EngineRunning);
  is("#6  rest 13.085 with a 600 A draw -> engine was running", gate(-600.0f, 13.084606f, 12.54f),     Reject::EngineRunning);
  is("#7  rest 13.150 with a 600 A draw -> engine was running", gate(-600.0f, 13.150047f, 12.528123f), Reject::EngineRunning);
  is("#8  rest 13.251 with a 600 A draw -> engine was running", gate(-600.0f, 13.250541f, 12.387556f), Reject::EngineRunning);
  is("#1  min 0.002 with a 600 A draw -> impossible v_min",     gate(-600.0f, 12.062902f, 0.002117f),  Reject::ImpossibleVmin);
  is("#2  min 0.017 with a 600 A draw -> impossible v_min",     gate(-600.0f, 12.086356f, 0.017f),     Reject::ImpossibleVmin);

  std::printf("\n--- the genuine cranks are kept ---\n");
  is("441d645096ae #1  12.330 / 6.971 / -592.6 A (firmwareRoundTrip)", gate(-592.6f, 12.329679f, 6.971f), Reject::None);
  is("441d644f7402 #4  12.071 / 6.502 / -599.3 A",                     gate(-599.3f, 12.070623f, 6.502f), Reject::None);
  is("441d644f7402 #9  12.026 / 6.618 / -570.4 A",                     gate(-570.4f, 12.025902f, 6.618f), Reject::None);
  is("441d644f7402 #10 12.100 / 6.814 / -606.1 A",                     gate(-606.1f, 12.099631f, 6.814f), Reject::None);

  std::printf("\n--- the boundaries, exactly where finishCrank has always put them ---\n");
  is("draw 49.9 A  -> rejected",                 gate(-49.9f, 12.4f, 8.0f), Reject::NoStarter);
  is("draw 50.0 A  -> kept (|i| < 50 rejects)",  gate(-50.0f, 12.4f, 8.0f), Reject::None);
  is("draw +49.9 A -> rejected, no starter",     gate( 49.9f, 12.4f, 8.0f), Reject::NoStarter);
  // ⚠️ CHANGED DELIBERATELY IN 0.34.0 (plan B4.7 SOH-1). This vector read "+50.0 A -> kept (magnitude)": the
  // gate was sign-blind, and that is how the 10-18 ground test's +1,200 A rail was stored as #79-84. A
  // current INTO the battery is not a start.
  is("draw +50.0 A -> current into battery (0.34.0; was kept)", gate( 50.0f, 12.4f, 8.0f), Reject::ChargeNotDraw);
  is("rest 13.00 V -> kept (> 13.0 rejects)",    gate(-600.0f, 13.00f, 8.0f), Reject::None);
  is("rest 13.01 V -> engine was running",       gate(-600.0f, 13.01f, 8.0f), Reject::EngineRunning);
  is("v_min 3.99 V -> impossible",               gate(-600.0f, 12.4f, 3.99f), Reject::ImpossibleVmin);
  is("v_min 4.00 V -> kept (< 4.0 rejects)",     gate(-600.0f, 12.4f, 4.00f), Reject::None);

  std::printf("\n--- 0.34.0: current into the battery is not a start (SOH-1) ---\n");
  // (i_at_vmin, v_rest, v_min) as stored in crank_events. #79 is the first of the six ground-test records
  // (device 441d644f733a, 2026-10-18 02:57Z true clock): the front end at its +1,200 A rail.
  is("real 733a #79  +1200.0 A / 12.654882 / 11.800864 -> current into battery",
     gate(1200.000122f, 12.654882f, 11.800864f), Reject::ChargeNotDraw);
  is("real 733a #80  +1200.0 A / 11.905716 / 11.801558 -> current into battery",
     gate(1200.000122f, 11.905716f, 11.801558f), Reject::ChargeNotDraw);
  is("real 7402 #4   -599.3 A / 12.070623 / 6.502 -> kept", gate(-599.3f, 12.070623f, 6.502f), Reject::None);
  is("real 733a #1   -873.8 A / 12.693978 / 8.458 -> kept", gate(-873.799988f, 12.693978f, 8.458f), Reject::None);
  is("-50.0 A -> kept",                                     gate(-50.0f, 12.4f, 8.0f), Reject::None);
  is("-49.9 A -> no starter",                               gate(-49.9f, 12.4f, 8.0f), Reject::NoStarter);
  // ChargeNotDraw is tested FIRST: a +1200 A record with an alternator rest and an impossible minimum
  // names the sign, the actual fault.
  is("+1200 A with rest 13.5 V and v_min 2 V -> current into battery (first)", gate(1200.0f, 13.5f, 2.0f), Reject::ChargeNotDraw);
  is("+inf A -> not finite, so not ChargeNotDraw: no starter (fails closed)", gate(INFINITY, 12.4f, 8.0f), Reject::NoStarter);
  // Tightened with the sign fix: the old fabsf(i) >= 50 admitted an infinite draw as a starter's.
  is("-inf A -> no starter (a draw nobody measured fails closed)", gate(-INFINITY, 12.4f, 8.0f), Reject::NoStarter);
  eq("Reject::ChargeNotDraw keeps the earlier numbers (appended, value 4)", (unsigned long)Reject::ChargeNotDraw, 4);
  yes("rejectName(ChargeNotDraw) is 'current into battery'",
      std::string(crank::rejectName(Reject::ChargeNotDraw)) == "current into battery", true);

  std::printf("\n--- the sign watch: three in a row above 300 A latch the Fault, a kept record clears it ---\n");
  {
    crank::SignWatch w;
    yes("one ChargeNotDraw at +1200 A                  -> not yet", w.note(Reject::ChargeNotDraw, 1200.0f), false);
    yes("two                                           -> not yet", w.note(Reject::ChargeNotDraw, 1200.0f), false);
    yes("three in a row (the ground test's #81)        -> raised",  w.note(Reject::ChargeNotDraw, 1200.0f), true);
    yes("a NoStarter after it                          -> still latched", w.note(Reject::NoStarter, 0.2f), true);
    yes("a kept record (a real draw)                   -> cleared", w.note(Reject::None, -850.0f), false);
    crank::SignWatch b;
    b.note(Reject::ChargeNotDraw, 1200.0f); b.note(Reject::ChargeNotDraw, 1200.0f);
    yes("two, then a NoStarter breaks the run          -> not raised", b.note(Reject::NoStarter, 3.0f), false);
    yes("...then one more is only the first of a new run", b.note(Reject::ChargeNotDraw, 1200.0f), false);
    crank::SignWatch c;
    c.note(Reject::ChargeNotDraw, 300.0f); c.note(Reject::ChargeNotDraw, 300.0f);
    yes("three at exactly 300 A (not above)            -> not raised", c.note(Reject::ChargeNotDraw, 300.0f), false);
    crank::SignWatch d;
    d.note(Reject::ChargeNotDraw, 301.0f); d.note(Reject::ChargeNotDraw, 600.0f);
    yes("three just above 300 A                        -> raised", d.note(Reject::ChargeNotDraw, 301.0f), true);
    // The real sequence: #79-84, six ChargeNotDraw at +1,200 A in 56 s.
    crank::SignWatch g; bool up = false; int raisedAt = 0;
    const float seq[6] = {1200.000122f, 1200.000122f, 1200.0f, 1200.0f, 1200.000122f, 1200.0f};
    for (int k = 0; k < 6; ++k) { up = g.note(crank::gate(seq[k], 12.65f, 11.8f), seq[k]); if (up && !raisedAt) raisedAt = 79 + k; }
    eq("#79-84 replayed: the Fault rises at #81", (unsigned long)raisedAt, 81);
    up = g.note(crank::gate(-833.5f, 12.392422f, 7.74f), -833.5f);
    yes("...and #85 (a real start, -833.5 A) clears it", up, false);
  }

  std::printf("\n--- the 0.34.0 stamps: flags bits 7-15 (plan 4.1) ---\n");
  eq("kCflagRest8h is bit 7 (0x80)", kCflagRest8h, 0x80);
  eq("kCaptureRev is 5 (plan 4.3: 4 from 0.34.0; 5 from 0.43.0, OSR 512 and min-of-two buckets)", kCaptureRev, 5);
  eq("lost 0     -> class 0",  lostLog2(0), 0);
  eq("lost 1     -> class 1",  lostLog2(1), 1);
  eq("lost 2     -> class 2",  lostLog2(2), 2);
  eq("lost 3     -> class 2",  lostLog2(3), 2);
  eq("lost 39    -> class 6",  lostLog2(39), 6);
  eq("lost 16383 -> class 14", lostLog2(16383), 14);
  eq("lost 16384 -> class 15", lostLog2(16384), 15);
  eq("lost 65535 -> class 15", lostLog2(65535), 15);
  eq("lost 0xFFFFFF (the running ceiling) -> 15", lostLog2(kLostCountCeiling), 15);
  // The firmware-emitted wire vector crankRecord034Stamped: crankRecord2's 0x0046 + REST_8H + rev 4 + 3 lost.
  eq("stampFlags(0x0046, rest8h, 4, 3) == 0x24C6", stampFlags(0x0046, true, 4, 3), 0x24C6);
  eq("...and this firmware's revision moves only the rev nibble: 0x25C6", stampFlags(0x0046, true, kCaptureRev, 3), 0x25C6);
  eq("bits 0-6 kept, 7-15 replaced: stampFlags(0xFFFF, false, 4, 0) == 0x047F", stampFlags(0xFFFF, false, 4, 0), 0x047F);
  eq("stampFlags never touches kSohRejectCflags' bits (0x0059)", stampFlags(0x0000, true, 15, 65535) & 0x0059, 0);
  eq("an unstamped record (0.33) has bits 7-15 zero: 0x0046 & 0xFF80", 0x0046 & 0xFF80, 0);

  std::printf("\n--- REST_8H: 8 h since the engine last ran, on a synced clock ---\n");
  {
    using crank::rest8h; using crank::kRest8hS;
    const uint32_t E = 1792300000u;
    yes("8 h + 1 s after the reference, synced          -> set",   rest8h(E + kRest8hS + 1, E, true, 0), true);
    yes("exactly 8 h                                   -> set (>= 8 h)", rest8h(E + kRest8hS, E, true, 0), true);
    yes("8 h - 1 s                                     -> clear", rest8h(E + kRest8hS - 1, E, true, 0), false);
    yes("unsynced clock                                -> clear", rest8h(E + 20 * 3600, E, false, 0), false);
    yes("no reference (a reboot with no NVS value)     -> clear", rest8h(E + 20 * 3600, 0, true, 0), false);
    yes("crank epoch 0 (no time sync at capture)       -> clear", rest8h(0, E, true, 0), false);
    yes("reference after the crank (clock went back)   -> clear", rest8h(E, E + 60, true, 0), false);
    yes("8 h + 1 s but the clock may be 600 s ahead    -> clear", rest8h(E + kRest8hS + 1, E, true, 600), false);
    yes("8 h + 600 s with a 600 s allowance            -> set",   rest8h(E + kRest8hS + 600, E, true, 600), true);
    yes("an allowance larger than the interval         -> clear", rest8h(E + 100, E, true, 1000), false);
  }

  std::printf("\n--- the engine clock (C16): what REST_8H is judged against ---\n");
  {
    using crank::EngineClock; using crank::kRest8hS;
    const uint32_t T = 1792300000u;
    EngineClock c;
    eq("a fresh clock knows nothing (0)", c.refForCrankNow(T), 0);
    // A drive: evidence every second from T to T+1800 on a fresh sync (allowance 0).
    for (uint32_t t = T; t <= T + 1800; t += 1) c.note(true, t, 0);
    eq("...the newest evidence is its last second", c.lastActive, T + 1800);
    // Parked 9 h; then key-on 30 s before the crank (fuel pump, |I| >= 5 A).
    const uint32_t K = T + 1800 + 9 * 3600;
    c.note(false, K - 60, 0);
    for (uint32_t t = K; t <= K + 30; ++t) c.note(true, t, 0);
    eq("key-on 30 s before the trigger is the start itself: the reference is the drive's end",
       c.refForCrankNow(K + 30), T + 1800);
    yes("...so the start 9 h after the drive is REST_8H", crank::rest8h(K + 32, c.refForCrankNow(K + 30), true, 0), true);
    // A key-on that lasted 3 minutes before the crank: older than kKeyOnS, so it is a run of its own.
    EngineClock d;
    for (uint32_t t = T; t <= T + 600; ++t) d.note(true, t, 0);
    const uint32_t L = T + 600 + 9 * 3600;
    for (uint32_t t = L; t <= L + 180; ++t) d.note(true, t, 0);
    eq("activity that began 180 s before the trigger is not the start: reference = now", d.refForCrankNow(L + 180), L + 180);
    // A restart 20 minutes after a drive: the young key-on episode points back at the drive, 20 min ago.
    EngineClock e;
    for (uint32_t t = T; t <= T + 1800; ++t) e.note(true, t, 0);
    const uint32_t R = T + 1800 + 1200;
    e.note(true, R, 0);
    yes("a restart 20 min after a drive is not REST_8H", crank::rest8h(R + 2, e.refForCrankNow(R + 1), true, 0), false);
    // The stamp is moved later by the read-side allowance: 9 h of board time with 1 h of possible slowness.
    EngineClock f;
    f.note(true, T, 3600);
    eq("a stamp with a 3600 s read allowance sits 3600 s later", f.lastActive, T + 3600);
    yes("...so 7.9 h of real gap cannot be claimed as 8 h", crank::rest8h(T + 7 * 3600 + 3540 + 3600, f.lastActive, true, 0), false);
    // Activity on an unsynced clock makes the reference unknown.
    EngineClock g;
    for (uint32_t t = T; t <= T + 60; ++t) g.note(true, t, 0);
    g.note(true, 0, 0);
    eq("engine evidence while the clock is unsynced: unknown (0)", g.refForCrankNow(T + 20 * 3600), 0);
    yes("...and the dirty flag queues that unknown for NVS", g.dirty, true);
    eq("...as kEngineUnknown (not 0, which is an absent key)", g.persistValue(), crank::kEngineUnknown);
    EngineClock gu; gu.restore(crank::kEngineUnknown);
    eq("restoring kEngineUnknown is unknown", gu.refForCrankNow(T + 20 * 3600), 0);
    // A key-on after an unknown: the young episode's previous run is unknown too, so REST_8H stays clear.
    const uint32_t U = T + 20 * 3600;
    for (uint32_t t = U; t <= U + 20; ++t) g.note(true, t, 0);
    eq("...and the key-on after it still points at the unknown run (0)", g.refForCrankNow(U + 20), 0);
    // Restore from NVS: moved later by the persistence lag (10 min + the 2 min join).
    EngineClock h;
    h.restore(T);
    eq("restored eng_ep is moved later by kPersistLagS (720 s)", h.refForCrankNow(T + 9 * 3600), T + crank::kPersistLagS);
    yes("REST_8H at 8 h + 1 s after a RESTORED value -> clear (the lag)", crank::rest8h(T + kRest8hS + 1, h.refForCrankNow(T + kRest8hS), true, 0), false);
    yes("...set once 8 h past the lag", crank::rest8h(T + kRest8hS + crank::kPersistLagS, h.refForCrankNow(T + kRest8hS), true, 0), true);
    EngineClock z; z.restore(0);
    eq("a reboot with no NVS value: unknown, REST_8H clear", z.refForCrankNow(T + 20 * 3600), 0);

    // B4.7 review: what setup() hands restore() - crank::engineRestoreValue(eng_ep, newest crank epoch).
    using crank::engineRestoreValue; using crank::kEngineUnknown;
    eq("absent eng_ep, no crank on flash -> unknown", engineRestoreValue(0, 0), 0);
    eq("absent eng_ep WITH a crank on flash -> unknown (a crank's epoch is a run's START)", engineRestoreValue(0, T), 0);
    eq("recorded unknown -> unknown", engineRestoreValue(kEngineUnknown, T), 0);
    eq("eng_ep older than the newest crank (that run's end is unknown) -> unknown", engineRestoreValue(T - 1, T), 0);
    eq("eng_ep at the newest crank -> eng_ep", engineRestoreValue(T, T), T);
    eq("eng_ep newer than the newest crank -> eng_ep", engineRestoreValue(T + 7200, T), T + 7200);
    eq("eng_ep with no crank on flash -> eng_ep", engineRestoreValue(T, 0), T);
    {
      // The review's probe: newest crank at T, a 2 h drive after it, a 0.34.0 flash (no eng_ep) with the
      // engine off, and the next start at T + 8.5 h. The real rest is 6.5 h. The 0.34.0 build under review
      // restored from the crank (T + 720 s) and set REST_8H; now the reference is unknown and the bit clear.
      EngineClock b; b.restore(engineRestoreValue(0, T));
      const uint32_t S = T + 8 * 3600 + 1800;
      for (uint32_t t = S - 20; t <= S; ++t) b.note(true, t, 0);   // key-on, 20 s before the trigger
      yes("absent eng_ep + crank on flash, start 6.5 h after the drive: REST_8H clear",
          crank::rest8h(S + 2, b.refForCrankNow(S), true, 0), false);
      // The same board with eng_ep older than its newest crank (a reboot before that run's first write).
      EngineClock o; o.restore(engineRestoreValue(T - 3600, T));
      for (uint32_t t = S - 20; t <= S; ++t) o.note(true, t, 0);
      yes("eng_ep 1 h older than the newest crank: REST_8H clear", crank::rest8h(S + 2, o.refForCrankNow(S), true, 0), false);
    }

    // B4.7 review: the engine clock driven the way main.cpp drives it. epochNow() is NON-ZERO after a reset
    // (clk::begin() restores the NVS floor), while the clock is not synced this boot - so main.cpp feeds
    // note() crank::engineEvidenceEpoch(clockTrusted(), Store.epochNow()), which is 0 until the SetTime.
    using crank::engineEvidenceEpoch;
    eq("engineEvidenceEpoch: unsynced this boot -> 0 even with a non-zero floor clock", engineEvidenceEpoch(false, T), 0);
    eq("engineEvidenceEpoch: synced -> the clock", engineEvidenceEpoch(true, T), T);
    eq("engineEvidenceEpoch: synced but epoch 0 -> 0", engineEvidenceEpoch(true, 0), 0);
    {
      // A drive ends at T (synced, persisted). A 12 h power cut; the board boots with the floor clock at T
      // (+ the NVS lag), unsynced; a 30-min drive happens BEFORE the phone sets the clock; the clock then
      // syncs to the truth; the engine is restarted 1 h after that drive ended.
      EngineClock w; w.restore(engineRestoreValue(T, 0));
      const uint32_t trueBoot = T + 12 * 3600, floorBoot = T + 60;   // the floor clock lacks the 12 h
      for (uint32_t s = 0; s <= 1800; ++s) w.note(true, engineEvidenceEpoch(false, floorBoot + s), 0);
      yes("the unsynced drive queues an unknown for NVS", w.dirty && w.persistValue() == kEngineUnknown, true);
      const uint32_t driveEndTrue = trueBoot + 1800;
      for (uint32_t s = 1; s <= 600; ++s) w.note(false, engineEvidenceEpoch(true, driveEndTrue + s), 0);   // synced now
      const uint32_t R = driveEndTrue + 3600;
      for (uint32_t t = R - 20; t <= R; ++t) w.note(true, engineEvidenceEpoch(true, t), 0);
      eq("drive on the unsynced floor clock: the reference is unknown at the restart", w.refForCrankNow(R), 0);
      yes("...so the restart 1 h after that drive is NOT REST_8H", crank::rest8h(R + 2, w.refForCrankNow(R), true, 0), false);
      // What the 0.34.0 build under review did: the floor clock's epoch fed straight in.
      EngineClock bad; bad.restore(engineRestoreValue(T, 0));
      for (uint32_t s = 0; s <= 1800; ++s) bad.note(true, floorBoot + s, 0);
      for (uint32_t t = R - 20; t <= R; ++t) bad.note(true, t, 0);
      yes("(the ungated wiring would have claimed REST_8H here - the bug this pins)",
          crank::rest8h(R + 2, bad.refForCrankNow(R), true, 0), true);
    }
    // Persistence cadence: the first evidence queues at once, then at most every 600 s, and once at the end.
    EngineClock p;
    p.note(true, T, 0);
    yes("first evidence: queued", p.dirty, true);
    p.markQueued(T);
    for (uint32_t t = T + 1; t < T + 600; ++t) p.note(true, t, 0);
    yes("599 s later: not re-queued", p.dirty, false);
    p.note(true, T + 600, 0);
    yes("600 s later: re-queued", p.dirty, true);
    p.markQueued(T + 600);
    p.note(true, T + 700, 0);
    p.note(false, T + 800, 0);
    yes("the run ended 100 s ago (inside the join): not yet", p.dirty, false);
    p.note(false, T + 821, 0);
    yes("the run ended more than 120 s ago: queued once more", p.dirty, true);
    eq("...with its last second", p.persistValue(), T + 700);
  }

  std::printf("\n--- non-finite inputs ---\n");
  // A NaN rest is NOT a reason to reject: finishCrank falls back to the filter
  // when the pre-window is short, and the record's own flags say how soft the
  // rest is. Changing this would be a behaviour change, not a test.
  is("rest NaN   -> kept (only a FINITE rest above 13 V rejects)", gate(-600.0f, NAN, 8.0f), Reject::None);
  is("v_min NaN  -> impossible (fails closed)",                    gate(-600.0f, 12.4f, NAN), Reject::ImpossibleVmin);
  is("v_min +inf -> impossible (fails closed)",                    gate(-600.0f, 12.4f, INFINITY), Reject::ImpossibleVmin);
  // The sampler drops any conversion with a non-finite current before it gets
  // here, so this is unreachable on the board; it is pinned so that a draw
  // nobody measured can never be read as a starter.
  is("draw NaN   -> no starter (fails closed)",                    gate(NAN, 12.4f, 8.0f), Reject::NoStarter);

  std::printf("\n--- a stored record is only trusted when its header can be true ---\n");
  // crankMetaSane is what Store's readers check before they size a copy or a
  // transfer off `points`: a slot of erased flash reads 0xFFFF there, and a
  // reader that believed it would walk 4 x 65535 bytes past the record.
  CrankMeta m = {};
  m.seq = 1; m.points = 0;
  yes("seq 1, points 0 (a RAM-ring summary)          -> sane", crankMetaSane(m), true);
  m.points = kWaveformPoints;
  yes("seq 1, points 8192 (a full waveform)          -> sane", crankMetaSane(m), true);
  m.points = kWaveformPoints + 1;
  yes("seq 1, points 8193                            -> refused", crankMetaSane(m), false);
  m.points = 0xFFFF;
  yes("seq 1, points 0xFFFF (erased flash)           -> refused", crankMetaSane(m), false);
  m.points = 100; m.seq = 0;
  yes("seq 0 (a never-written slot)                  -> refused", crankMetaSane(m), false);

  std::printf("\n--- conversions a crank lost, from the gap between the ones it got ---\n");
  // samplerTask feeds lostConversions() the microseconds between consecutive
  // good conversions on every pass - into the crank's count while one is
  // recording, into PreLossRing (below) while none is. The rule is the shared
  // contract's: a gap of up to two ADC periods is jitter, beyond that every
  // whole period past the first is a conversion that never reached the record.
  eq("dt 0 (first conversion of the boot)             -> 0", lostConversions(0), 0);
  eq("dt 128 us (exactly one period)                  -> 0", lostConversions(128), 0);
  eq("dt 150 us (late, but nothing missed)            -> 0", lostConversions(150), 0);
  eq("dt 256 us (the contract's jitter ceiling)       -> 0", lostConversions(256), 0);
  eq("dt 257 us                                       -> 1", lostConversions(257), 1);
  eq("dt 384 us (two periods missing)                 -> 2", lostConversions(384), 2);
  // A 46 ms stall: 359 periods elapsed, one of them is the conversion we got.
  eq("dt 46000 us (a 46 ms stall)                     -> 358", lostConversions(46000), 358);

  std::printf("\n--- the conversion rate (0.43.0): CLOCK register, period, stored width ---\n");
  eq("kAdcClockReg is the reset default 0x030E but for OSR 010b", kAdcClockReg, 0x030A);
  eq("  channels and power mode unchanged from reset", kAdcClockReg & 0xFFE3, 0x030E & 0xFFE3);
  eq("  its OSR field decodes to kAdcOsr", 128u << ((kAdcClockReg >> 2) & 7u), kAdcOsr);
  eq("  turbo mode off", kAdcClockReg & 0x20, 0);
  eq("kAdcPeriodUs = 2 x OSR / 8 MHz", kAdcPeriodUs, 2u * kAdcOsr / 8u);
  eq("DeviceInfo's rate is the whole part of 1e6 / period", kAdcSampleRateHz, 1000000u / kAdcPeriodUs);
  eq("a stored point stays 256 us, so byte 40 stays 4 x 64 us", (uint32_t)kBucketSampInit * kAdcPeriodUs, 256u);
  yes("the pre-ring still spans 250 ms (rest window, ms)", kPreBuckets * kBucketSampInit * kAdcPeriodUs >= 250000u, true);
  yes("the pre-ring still fits byte 41's cap of 1020", kPreBuckets <= 1020, true);

  std::printf("\n--- RateWatch: when to ask the part whether it is still at OSR 512 ---\n");
  {
    RateWatch w;
    bool fired = false;
    for (int k = 0; k < 1000; ++k) fired = w.note(128) || fired;
    yes("a healthy 128 us never asks", fired, false);
    for (int k = 0; k < 63; ++k) fired = w.note(256) || fired;
    yes("63 gaps of 256 us: not yet", fired, false);
    yes("the 64th asks (a part back at OSR 1024)", w.note(256), true);
    for (int k = 0; k < 63; ++k) fired = w.note(256) || fired;
    yes("then a fresh run, not one read per conversion", fired, false);
    yes("...and asks again", w.note(256), true);
    for (int k = 0; k < 63; ++k) w.note(256);
    w.note(128);
    for (int k = 0; k < 63; ++k) fired = w.note(256) || fired;
    yes("one on-time gap restarts the run", fired, false);
    yes("192 us is still on time, 193 is late", RateWatch::kLateUs == 192, true);
  }

  std::printf("\n--- losses in the pre-trigger history the record opens with ---\n");
  // ⚠️ THE LOSS THAT MATTERS IS USUALLY BEFORE THE TRIGGER. On all 15 genuine
  // cranks in crank_events the trough sits at t_vmin -1 to -7 ms, i.e. in the
  // pre-ring seedFromPreRing copies into the record, because the detector
  // needs ~8 ms of v_fast falling before it fires. A count that started at the
  // trigger could not see a stall over the trough at all and stamped the
  // record "0 lost". PreLossRing is fed exactly as samplerTask feeds it: one
  // addGap per conversion that arrived, one closeBucket per pre-ring bucket.
  {
    static PreLossRing r;
    r.reset();
    for (int k = 0; k < kPreBuckets; ++k) { r.addGap(128); r.closeBucket(); }
    eq("977 clean buckets                              -> seed 0", r.seed(kPreBuckets), 0);

    // The reviewer's case: a 46 ms stall over the inrush trough, ending 31
    // buckets (about 8 ms) before the trigger.
    r.reset();
    for (int k = 0; k < 900; ++k) { r.addGap(128); r.closeBucket(); }
    r.addGap(46000); r.closeBucket();
    for (int k = 0; k < 31; ++k) { r.addGap(128); r.closeBucket(); }
    eq("46 ms stall ending 8 ms before the trigger      -> 358", r.seed(kPreBuckets), 358);

    // Boundary: the gap's bucket is the OLDEST one the record will hold...
    r.reset();
    for (int k = 0; k < 50; ++k) { r.addGap(128); r.closeBucket(); }
    r.addGap(46000); r.closeBucket();
    for (int k = 0; k < kPreBuckets - 1; ++k) { r.addGap(128); r.closeBucket(); }
    eq("gap in the oldest bucket still in the window    -> 358", r.seed(kPreBuckets), 358);
    // ...and one bucket later it has rolled out of the ring, so out of the record.
    r.addGap(128); r.closeBucket();
    eq("gap one bucket older than the window            -> 0", r.seed(kPreBuckets), 0);

    // Only the buckets the record is seeded with count.
    r.reset();
    for (int k = 0; k < 500; ++k) { r.addGap(128); r.closeBucket(); }
    r.addGap(384); r.closeBucket();
    for (int k = 0; k < 200; ++k) { r.addGap(128); r.closeBucket(); }
    eq("gap 201 buckets back, record seeded with 100    -> 0", r.seed(100), 0);
    eq("gap 201 buckets back, record seeded with 201    -> 2", r.seed(201), 2);
    eq("seed asks for more than the ring holds          -> all of it", r.seed(kWaveformPoints), 2);

    // ⚠️ THE TRIGGER PASS'S OWN GAP. At one conversion per bucket the trigger
    // conversion closes into the ring before the trigger test runs; at wider
    // buckets it sits in the open bucket. Both are in the record.
    r.reset();
    for (int k = 0; k < kPreBuckets; ++k) { r.addGap(128); r.closeBucket(); }
    r.addGap(46000); r.closeBucket();
    eq("trigger conversion ends a stall (closed bucket) -> 358", r.seed(kPreBuckets), 358);
    r.reset();
    for (int k = 0; k < kPreBuckets; ++k) { r.addGap(128); r.closeBucket(); }
    r.addGap(46000);
    eq("trigger conversion ends a stall (open bucket)   -> 358", r.seed(kPreBuckets), 358);

    // Two stalls in the window add; a stall past a u16 saturates rather than
    // wrapping to a small number.
    r.reset();
    r.addGap(46000); r.closeBucket();
    r.addGap(384);   r.closeBucket();
    eq("two gaps in the window add                      -> 360", r.seed(kPreBuckets), 360);
    r.reset();
    r.addGap(30000000u); r.closeBucket();   // 30 s parked
    eq("a 30 s gap saturates its bucket                 -> 65535", r.seed(kPreBuckets), 65535);

    // reset() is what samplerTask calls when it drops the history after a
    // crank: nothing from before it can reach the next record.
    r.reset();
    r.addGap(46000); r.closeBucket();
    r.reset();
    eq("after reset                                     -> 0", r.seed(kPreBuckets), 0);
    r.addGap(46000);
    r.reset();
    eq("open bucket cleared by reset                    -> 0", r.seed(kPreBuckets), 0);
  }

  std::printf("\n--- where the new fields sit in the 96-byte record ---\n");
  // Carved out of reserved[14], so every earlier offset is unchanged and a
  // record written before them reads 0 / 0.0 = not recorded.
  eq("offsetof(CrankMeta, pre_points)", offsetof(CrankMeta, pre_points), 80);
  eq("offsetof(CrankMeta, lost_samples)", offsetof(CrankMeta, lost_samples), 82);
  eq("offsetof(CrankMeta, r_plateau)", offsetof(CrankMeta, r_plateau), 84);
  eq("offsetof(CrankMeta, reserved)", offsetof(CrankMeta, reserved), 88);
  eq("sizeof(CrankMeta)", sizeof(CrankMeta), 96);
  eq("kCflagSamplesLost is bit 6 (0x40)", kCflagSamplesLost, 0x40);

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
