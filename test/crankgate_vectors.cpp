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
  is("draw +49.9 A -> rejected (magnitude)",     gate( 49.9f, 12.4f, 8.0f), Reject::NoStarter);
  is("draw +50.0 A -> kept (magnitude)",         gate( 50.0f, 12.4f, 8.0f), Reject::None);
  is("rest 13.00 V -> kept (> 13.0 rejects)",    gate(-600.0f, 13.00f, 8.0f), Reject::None);
  is("rest 13.01 V -> engine was running",       gate(-600.0f, 13.01f, 8.0f), Reject::EngineRunning);
  is("v_min 3.99 V -> impossible",               gate(-600.0f, 12.4f, 3.99f), Reject::ImpossibleVmin);
  is("v_min 4.00 V -> kept (< 4.0 rejects)",     gate(-600.0f, 12.4f, 4.00f), Reject::None);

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
  eq("dt 256 us (exactly one period)                  -> 0", lostConversions(256), 0);
  eq("dt 300 us (late, but nothing missed)            -> 0", lostConversions(300), 0);
  eq("dt 512 us (the contract's jitter ceiling)       -> 0", lostConversions(512), 0);
  eq("dt 513 us                                       -> 1", lostConversions(513), 1);
  eq("dt 768 us (two periods missing)                 -> 2", lostConversions(768), 2);
  // A 46 ms stall: 179 periods elapsed, one of them is the conversion we got.
  eq("dt 46000 us (a 46 ms stall)                     -> 178", lostConversions(46000), 178);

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
    for (int k = 0; k < kPreBuckets; ++k) { r.addGap(256); r.closeBucket(); }
    eq("977 clean buckets                              -> seed 0", r.seed(kPreBuckets), 0);

    // The reviewer's case: a 46 ms stall over the inrush trough, ending 31
    // buckets (about 8 ms) before the trigger.
    r.reset();
    for (int k = 0; k < 900; ++k) { r.addGap(256); r.closeBucket(); }
    r.addGap(46000); r.closeBucket();
    for (int k = 0; k < 31; ++k) { r.addGap(256); r.closeBucket(); }
    eq("46 ms stall ending 8 ms before the trigger      -> 178", r.seed(kPreBuckets), 178);

    // Boundary: the gap's bucket is the OLDEST one the record will hold...
    r.reset();
    for (int k = 0; k < 50; ++k) { r.addGap(256); r.closeBucket(); }
    r.addGap(46000); r.closeBucket();
    for (int k = 0; k < kPreBuckets - 1; ++k) { r.addGap(256); r.closeBucket(); }
    eq("gap in the oldest bucket still in the window    -> 178", r.seed(kPreBuckets), 178);
    // ...and one bucket later it has rolled out of the ring, so out of the record.
    r.addGap(256); r.closeBucket();
    eq("gap one bucket older than the window            -> 0", r.seed(kPreBuckets), 0);

    // Only the buckets the record is seeded with count.
    r.reset();
    for (int k = 0; k < 500; ++k) { r.addGap(256); r.closeBucket(); }
    r.addGap(768); r.closeBucket();
    for (int k = 0; k < 200; ++k) { r.addGap(256); r.closeBucket(); }
    eq("gap 201 buckets back, record seeded with 100    -> 0", r.seed(100), 0);
    eq("gap 201 buckets back, record seeded with 201    -> 2", r.seed(201), 2);
    eq("seed asks for more than the ring holds          -> all of it", r.seed(kWaveformPoints), 2);

    // ⚠️ THE TRIGGER PASS'S OWN GAP. At one conversion per bucket the trigger
    // conversion closes into the ring before the trigger test runs; at wider
    // buckets it sits in the open bucket. Both are in the record.
    r.reset();
    for (int k = 0; k < kPreBuckets; ++k) { r.addGap(256); r.closeBucket(); }
    r.addGap(46000); r.closeBucket();
    eq("trigger conversion ends a stall (closed bucket) -> 178", r.seed(kPreBuckets), 178);
    r.reset();
    for (int k = 0; k < kPreBuckets; ++k) { r.addGap(256); r.closeBucket(); }
    r.addGap(46000);
    eq("trigger conversion ends a stall (open bucket)   -> 178", r.seed(kPreBuckets), 178);

    // Two stalls in the window add; a stall past a u16 saturates rather than
    // wrapping to a small number.
    r.reset();
    r.addGap(46000); r.closeBucket();
    r.addGap(768);   r.closeBucket();
    eq("two gaps in the window add                      -> 180", r.seed(kPreBuckets), 180);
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
