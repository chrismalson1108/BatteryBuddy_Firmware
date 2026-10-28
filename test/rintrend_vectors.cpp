// rintrend::fold - a sharp internal-resistance rise between cranks (audit item 17).
//
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/rintrend_vectors.cpp -o /tmp/rt && /tmp/rt
//
// Every case is in ohms at 25 C, the input fold() takes. 5.0 mOhm is the
// baseline throughout: about what Lukesmobile's gated cranks read.

#include "../src/RinTrend.h"
#include <cstdio>
#include <cmath>

static int fails = 0;
static void near(const char* what, double got, double want, double tol) {
  const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%-62s got %9.4f want %9.4f %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static void yes(const char* what, bool got, bool want) {
  if (got != want) fails++;
  std::printf("%-62s got %-5s want %-5s %s\n", what, got ? "true" : "false",
              want ? "true" : "false", got == want ? "ok" : "FAIL");
}
static void verdict(const char* what, rintrend::Verdict got, rintrend::Verdict want) {
  if (got != want) fails++;
  std::printf("%-62s got %-16s want %-16s %s\n", what, rintrend::verdictName(got),
              rintrend::verdictName(want), got == want ? "ok" : "FAIL");
}

int main() {
  const float R = 0.005f;
  const uint32_t day = 86400u, t0 = 1790000000u;

  std::puts("-- seeding --");
  {
    rintrend::Baseline b;
    const rintrend::Result r = rintrend::fold(b, R, 1, t0, 625.0f);
    verdict("the first gated crank seeds the baseline", r.v, rintrend::Verdict::Seeded);
    near("...at its own R25 (mOhm)", b.r25 * 1000.0, 5.0, 1e-6);
    yes("...and is not a jump", b.jumped, false);
  }

  std::puts("\n-- the ordinary scatter is steady --");
  {
    rintrend::Baseline b;
    rintrend::fold(b, R, 1, t0, 625.0f);
    // Item 1's three cranks: 5.06 / 5.37 / 5.20 mOhm, about +/-3 %.
    verdict("+7.4 % (5.37 mOhm) is steady", rintrend::fold(b, 0.00537f, 2, t0 + day, 625.0f).v, rintrend::Verdict::Steady);
    verdict("5.06 mOhm is steady",          rintrend::fold(b, 0.00506f, 3, t0 + 2 * day, 625.0f).v, rintrend::Verdict::Steady);
    yes("no jump latched", b.jumped, false);
    // 0.40.0: the first kNewReadings after a seed are a running mean (then
    // the 5 % EMA, req #1; the CDR's was 0.25 / 0.75 from the second crank).
    near("the baseline is the running mean of R25 while warming (mOhm)", b.r25 * 1000.0,
         (5.0 + 5.37 + 5.06) / 3.0, 1e-4);
  }

  std::puts("\n-- a sharp rise is the alert --");
  {
    rintrend::Baseline b;
    rintrend::fold(b, R, 1, t0, 625.0f);
    const rintrend::Result r = rintrend::fold(b, 0.0065f, 2, t0 + 3 * day, 625.0f);   // +30 %
    verdict("+30 % is a SHARP RISE", r.v, rintrend::Verdict::Jump);
    near("deltaPct is against the PREVIOUS baseline", r.deltaPct, 30.0, 1e-3);
    near("prevR25 reported (mOhm)", r.prevR25 * 1000.0, 5.0, 1e-6);
    yes("jump latched in the baseline", b.jumped, true);
    near("...with its size", b.jumpPct, 30.0, 1e-3);
    // mean 5.75 mOhm after three days: dR0PerDay = 0.75/3 mOhm/day
    near("perDay is est::dR0PerDay of the baseline (mOhm/day)", r.perDay * 1000.0, 0.75 / 3.0, 1e-4);
    // The next crank, still high but within 20 % of the moved baseline, clears it.
    const rintrend::Result n = rintrend::fold(b, 0.0066f, 3, t0 + 4 * day, 625.0f);
    verdict("the next crank, +15 % of the moved baseline, is steady", n.v, rintrend::Verdict::Steady);
    yes("...and clears the latch", b.jumped, false);
  }

  std::puts("\n-- exactly at the threshold is not a jump --");
  {
    rintrend::Baseline b;
    rintrend::fold(b, 0.004f, 1, t0, 625.0f);
    verdict("+19 % is steady", rintrend::fold(b, 0.004f * 1.19f, 2, t0 + day, 625.0f).v, rintrend::Verdict::Steady);
  }

  std::puts("\n-- a sharp drop is reported but not alerted --");
  {
    rintrend::Baseline b;
    rintrend::fold(b, R, 1, t0, 625.0f);
    const rintrend::Result r = rintrend::fold(b, 0.0035f, 2, t0 + day, 625.0f);   // -30 %
    verdict("-30 % is a sharp drop", r.v, rintrend::Verdict::Drop);
    yes("...which does not latch the alert", b.jumped, false);
  }

  std::puts("\n-- the boot-time re-evaluation of the same crank changes nothing --");
  {
    rintrend::Baseline b;
    rintrend::fold(b, R, 1, t0, 625.0f);
    rintrend::fold(b, 0.0065f, 2, t0 + day, 625.0f);
    const float before = b.r25;
    const rintrend::Result r = rintrend::fold(b, 0.0065f, 2, t0 + day, 625.0f);
    verdict("the same seq + epoch is a duplicate", r.v, rintrend::Verdict::Duplicate);
    near("...the baseline does not move (mOhm)", b.r25 * 1000.0, before * 1000.0, 1e-9);
    yes("...and the latch survives", b.jumped, true);
    // A cleared ring restarts at seq 1, with a new epoch: that IS a new crank.
    verdict("seq 1 again after a clear, new epoch, is judged",
            rintrend::fold(b, before, 1, t0 + 5 * day, 625.0f).v, rintrend::Verdict::Steady);
  }

  std::puts("\n-- a re-commissioned battery rebases --");
  {
    rintrend::Baseline b;
    rintrend::fold(b, R, 1, t0, 625.0f);
    const rintrend::Result r = rintrend::fold(b, 0.0080f, 2, t0 + day, 700.0f);
    verdict("a new CCA re-seeds instead of alerting", r.v, rintrend::Verdict::Seeded);
    near("...at the new battery's R25 (mOhm)", b.r25 * 1000.0, 8.0, 1e-6);
    near("...and remembers the new rating", b.cca, 700.0, 1e-6);
    // An uncommissioned pass (cca 0) does not wipe a baseline.
    verdict("cca 0 neither rebases nor alerts on a steady crank",
            rintrend::fold(b, 0.0080f, 3, t0 + 2 * day, 0.0f).v, rintrend::Verdict::Steady);
    near("...and keeps the rating it had", b.cca, 700.0, 1e-6);
  }

  std::puts("\n-- 0.31.1: recommission() clears a swapped battery's verdict at once --");
  {
    const uint32_t inst0 = 1700000000u, inst1 = 1790000000u;
    rintrend::Baseline b;
    rintrend::fold(b, R, 1, t0, 625.0f);
    rintrend::fold(b, 0.0065f, 2, t0 + day, 625.0f);   // +30 %: latched
    yes("the old battery's jump is latched", b.jumped, true);
    yes("a 0.31.0 baseline has no date: the first pass ADOPTS it",
        rintrend::recommission(b, 625.0f, inst0, 2) == rintrend::Recommission::Adopted, true);
    yes("...and adopting clears nothing", b.jumped && std::isfinite(b.r25), true);
    yes("the same rating and date again is Same",
        rintrend::recommission(b, 625.0f, inst0, 3) == rintrend::Recommission::Same, true);
    yes("an uncommissioned pass (0, 0) is Same - it never wipes a baseline",
        rintrend::recommission(b, 0.0f, 0, 3) == rintrend::Recommission::Same, true);
    yes("...and the latch survives it", b.jumped, true);

    // The swap: same 625 CCA, a new install date; the board's newest crank is
    // #3, which the SOH gate refused under the old commissioning.
    yes("a SAME-RATING swap (new date) is Cleared",
        rintrend::recommission(b, 625.0f, inst1, 3) == rintrend::Recommission::Cleared, true);
    yes("...the jump latch is gone at once", b.jumped, false);
    yes("...and so is the baseline", std::isnan(b.r25), true);
    yes("...it names the newest crank on the board (#3), not the last folded (#2)", b.seq == 3, true);
    yes("...and the date is adopted on the next pass, not taken mid-write",
        b.installedAt == 0 && rintrend::recommission(b, 625.0f, inst1, 3) == rintrend::Recommission::Adopted
        && b.installedAt == inst1, true);

    // The reboot after the swap re-evaluates the OLD battery's newest crank.
    verdict("the old battery's folded crank #2, re-evaluated at boot, is not judged",
            rintrend::fold(b, 0.0065f, 2, t0 + day, 625.0f).v, rintrend::Verdict::Duplicate);
    // The review's case: crank #3 was refused by the SOH gate under the OLD
    // commissioning (AGM), never folded, and passes under the new one (Flooded).
    verdict("the old battery's UNFOLDED newer crank #3 is not judged either",
            rintrend::fold(b, 0.0078f, 3, t0 + 2 * day, 625.0f).v, rintrend::Verdict::Duplicate);
    verdict("...whatever its clock says (a fast RC clock stamped it late)",
            rintrend::fold(b, 0.0078f, 3, t0 + 400 * day, 625.0f).v, rintrend::Verdict::Duplicate);
    yes("...so neither seeds the new battery", std::isnan(b.r25), true);
    // The swap cut the power, so the new battery's first crank may be stamped
    // EARLIER than the old ones (clock back to its NVS floor). Seq still rises.
    const rintrend::Result s = rintrend::fold(b, 0.0042f, 4, t0, 625.0f);
    verdict("the new battery's first gated crank (#4) seeds, even stamped earlier", s.v, rintrend::Verdict::Seeded);
    near("...at its own R25 (mOhm)", b.r25 * 1000.0, 4.2, 1e-6);
    yes("...keeping the adopted date", b.installedAt == inst1, true);
    yes("...so the next pass is Same", rintrend::recommission(b, 625.0f, inst1, 4) == rintrend::Recommission::Same, true);
  }
  {
    // A new rating clears at once too - 0.31.0 waited for the next gated crank.
    rintrend::Baseline b;
    rintrend::fold(b, R, 1, t0, 625.0f);
    rintrend::fold(b, 0.0065f, 2, t0 + day, 625.0f);
    yes("a new CCA with the date unknown is Cleared",
        rintrend::recommission(b, 700.0f, 0, 2) == rintrend::Recommission::Cleared && !b.jumped, true);
    yes("...and the date that arrives after it is adopted, not a second clear",
        rintrend::recommission(b, 700.0f, 1700000000u, 2) == rintrend::Recommission::Adopted, true);
    // A virgin baseline names no crank: its first crank is never refused.
    rintrend::Baseline v;
    verdict("a virgin baseline seeds crank #1 at epoch 0",
            rintrend::fold(v, R, 1, 0, 625.0f).v, rintrend::Verdict::Seeded);
  }
  {
    // newestSeq unknown or behind (no sampler at boot): never below the last folded.
    rintrend::Baseline b;
    rintrend::fold(b, R, 1, t0, 625.0f);
    rintrend::fold(b, R, 5, t0 + day, 625.0f);
    rintrend::recommission(b, 625.0f, 1700000000u, 0);
    rintrend::recommission(b, 625.0f, 1790000000u, 0);
    yes("with newestSeq 0 the clear names the last folded crank (#5)", b.seq == 5, true);
    verdict("...which is refused", rintrend::fold(b, R, 5, t0 + day, 625.0f).v, rintrend::Verdict::Duplicate);
    verdict("...as is anything older (#4)", rintrend::fold(b, R, 4, t0, 625.0f).v, rintrend::Verdict::Duplicate);
    verdict("...and #6 seeds, clocked or not", rintrend::fold(b, R, 6, 0, 625.0f).v, rintrend::Verdict::Seeded);
  }

  {
    // Boot: numbering restarted below a cleared baseline's mark (reformat).
    rintrend::Baseline b;
    rintrend::fold(b, R, 40, t0, 625.0f);
    rintrend::recommission(b, 625.0f, 1700000000u, 40);
    rintrend::recommission(b, 625.0f, 1790000000u, 41);
    yes("a cleared baseline waits past #41", b.seq == 41, true);
    yes("numbering intact (newest #41 or above): untouched", !rintrend::renumbered(b, 41) && !rintrend::renumbered(b, 90) && b.seq == 41, true);
    yes("numbering restarted (newest on the board #2): lowered to #2", rintrend::renumbered(b, 2) && b.seq == 2, true);
    verdict("...so the next crank (#3) seeds instead of waiting weeks", rintrend::fold(b, R, 3, t0, 625.0f).v, rintrend::Verdict::Seeded);
    yes("a LIVE baseline is never renumbered", !rintrend::renumbered(b, 0) && b.seq == 3, true);
  }

  std::puts("\n-- the first date a live baseline sees is ADOPTED, whatever its age --");
  {
    // Deliberately no "older than the battery" rule: the newest folded crank can
    // predate the install date on the SAME battery (a pre-commission crank folded
    // by a boot re-evaluation, a lagging clock), and wiping a valid baseline to
    // catch a same-rating swap made during 0.31.0's hours on stable is a bad trade.
    rintrend::Baseline b;
    rintrend::fold(b, R, 1, t0, 625.0f);
    rintrend::fold(b, 0.0065f, 2, t0 + day, 625.0f);
    yes("a first date after the baseline's newest crank is Adopted, baseline and latch kept",
        rintrend::recommission(b, 625.0f, t0 + 2 * day, 2) == rintrend::Recommission::Adopted
        && std::isfinite(b.r25) && b.jumped, true);
  }

  std::puts("\n-- refusals --");
  {
    rintrend::Baseline b;
    rintrend::fold(b, R, 1, t0, 625.0f);
    verdict("NaN R25 is not judged", rintrend::fold(b, NAN, 2, t0 + day, 625.0f).v, rintrend::Verdict::Duplicate);
    verdict("zero R25 is not judged", rintrend::fold(b, 0.0f, 3, t0 + day, 625.0f).v, rintrend::Verdict::Duplicate);
    near("...and neither touched the baseline (mOhm)", b.r25 * 1000.0, 5.0, 1e-6);
    // No clock: the verdict still stands, the rate does not.
    rintrend::Baseline c;
    rintrend::fold(c, R, 1, 0, 625.0f);
    const rintrend::Result r = rintrend::fold(c, 0.0065f, 2, 0, 625.0f);
    verdict("an unclocked crank is still judged", r.v, rintrend::Verdict::Jump);
    yes("...but has no dR0/day", std::isnan(r.perDay), true);
    // Under an hour apart: est::dR0PerDay refuses.
    rintrend::Baseline d;
    rintrend::fold(d, R, 1, t0, 625.0f);
    yes("cranks 10 minutes apart give no dR0/day",
        std::isnan(rintrend::fold(d, 0.0051f, 2, t0 + 600, 625.0f).perDay), true);
  }

  std::puts("\n-- 0.40.0 (req #2): a step is judged only between similar temperatures --");
  {
    near("kJumpMaxTempDeltaC is 10 C", rintrend::kJumpMaxTempDeltaC, 10.0, 0.0);
    // The same +30 % R25 step, once 5 C from the baseline and once 35 C away.
    rintrend::Baseline near5;
    rintrend::fold(near5, R, 1, t0, 625.0f, 20.0f);
    near("the seed records its temperature", near5.tempC, 20.0, 1e-6);
    const rintrend::Result a = rintrend::fold(near5, 0.0065f, 2, t0 + day, 625.0f, 25.0f);
    verdict("+30 % at 25 C vs a 20 C baseline: SHARP RISE", a.v, rintrend::Verdict::Jump);
    yes("...latched", near5.jumped, true);
    yes("...and judged (not temp-apart)", a.tempApart, false);

    rintrend::Baseline far;
    rintrend::fold(far, R, 1, t0, 625.0f, 5.0f);
    const rintrend::Result f = rintrend::fold(far, 0.0065f, 2, t0 + day, 625.0f, 40.0f);
    verdict("+30 % at 40 C vs a 5 C baseline: NOT alarmed (steady)", f.v, rintrend::Verdict::Steady);
    yes("...flagged temp-apart", f.tempApart, true);
    yes("...nothing latched", far.jumped, false);
    near("...but the reading is still folded in (mOhm)", far.r25 * 1000.0, (6.5 + 5.0) / 2.0, 1e-4);
    near("...and the baseline temperature moves with the same weight", far.tempC, (40.0 + 5.0) / 2.0, 1e-4);

    // A temperature-apart crank was not judged, so it must not clear a latch.
    rintrend::Baseline lat;
    rintrend::fold(lat, R, 1, t0, 625.0f, 20.0f);
    rintrend::fold(lat, 0.0065f, 2, t0 + day, 625.0f, 22.0f);
    yes("a real rise latched", lat.jumped, true);
    const float pct = lat.jumpPct;
    rintrend::fold(lat, 0.0052f, 3, t0 + 2 * day, 625.0f, 45.0f);   // 24 C off the 21 C baseline
    yes("a temp-apart crank leaves the latch standing", lat.jumped, true);
    near("...and its size", lat.jumpPct, pct, 1e-6);
    rintrend::fold(lat, 0.0058f, 4, t0 + 3 * day, 625.0f, 25.0f);   // judged again, steady
    yes("the next JUDGED steady crank clears it", lat.jumped, false);

    rintrend::Baseline drop;
    rintrend::fold(drop, R, 1, t0, 625.0f, 35.0f);
    verdict("-30 % 25 C apart: not reported as a drop either",
            rintrend::fold(drop, 0.0035f, 2, t0 + day, 625.0f, 10.0f).v, rintrend::Verdict::Steady);

    rintrend::Baseline edge;
    rintrend::fold(edge, R, 1, t0, 625.0f, 15.0f);
    verdict("exactly 10 C apart is still judged", rintrend::fold(edge, 0.0065f, 2, t0 + day, 625.0f, 25.0f).v,
            rintrend::Verdict::Jump);

    // A 0.39 baseline restored from NVS has no temperature: judged as before.
    rintrend::Baseline old;
    rintrend::fold(old, R, 1, t0, 625.0f);          // tempC NaN
    verdict("an unknown baseline temperature is judged as 0.39 did",
            rintrend::fold(old, 0.0065f, 2, t0 + day, 625.0f, 40.0f).v, rintrend::Verdict::Jump);
    near("...and adopts this crank's temperature", old.tempC, 40.0, 1e-6);
  }

  std::puts("\n-- 0.40.0 (req #14): a new battery learns its R_new from its first 20 cranks --");
  {
    rintrend::Baseline b;
    rintrend::fold(b, R, 1, t0, 625.0f, 20.0f);
    rintrend::fold(b, 0.0052f, 2, t0 + day, 625.0f, 20.0f);
    yes("a first commissioning does not learn (rule of thumb)", rintrend::learningNew(b), false);
    near("...so rNewOf is 2.268/CCA (mOhm)", rintrend::rNewOf(b, 625.0f) * 1000.0, 3.6288, 1e-4);

    // A swap: a new install date.
    b.installedAt = 1790000000u;
    const rintrend::Recommission c = rintrend::recommission(b, 625.0f, 1795000000u, 2);
    yes("a new install date clears", c == rintrend::Recommission::Cleared, true);
    yes("...and arms the learning", b.learnNew && b.meanN == 0, true);
    yes("...learningNew", rintrend::learningNew(b), true);
    near("...rNewOf stays the rule of thumb while learning (mOhm)", rintrend::rNewOf(b, 625.0f) * 1000.0, 3.6288, 1e-4);

    // 25 synthetic readings: a deliberately rising ramp, so a mean and an
    // EMA that over-weights the newest give visibly different answers.
    // Reading i (1-based) is 4.00 + 0.05 * (i - 1) mOhm; the first 20 average
    // to 4.00 + 0.05 * 9.5 = 4.475 mOhm. A 0.25 EMA would sit near 4.80.
    double sum = 0.0; bool meanOk = true; bool counted = true;
    for (int i = 1; i <= 25; i++) {
      const double x = 4.00 + 0.05 * (i - 1);
      const double before = b.r25;
      rintrend::fold(b, (float)(x / 1000.0), 2 + i, t0 + (uint32_t)(i + 1) * day, 625.0f, 20.0f);
      if (i <= 20) {
        sum += x;
        if (std::fabs(b.r25 * 1000.0 - sum / i) > 1e-4) meanOk = false;
        if (b.meanN != i) counted = false;
        if (i == 19) {
          yes("after 19: still learning, no rNew", rintrend::learningNew(b) && !std::isfinite(b.rNew), true);
        }
      } else {
        // after the freeze: the 5 % EMA, and rNew does not move
        const double want = 0.05 * x + 0.95 * before * 1000.0;
        if (std::fabs(b.r25 * 1000.0 - want) > 1e-4) meanOk = false;
        if (b.meanN != rintrend::kNewReadings) counted = false;
      }
      if (i == 20) {
        near("at reading 20 rNew is frozen at the plain mean (mOhm)", b.rNew * 1000.0, 4.475, 1e-4);
        yes("...not over-weighted to the last reading (4.95)", b.rNew * 1000.0 < 4.5, true);
        yes("...learning over", rintrend::learningNew(b), false);
        near("...rNewOf now returns it (mOhm)", rintrend::rNewOf(b, 625.0f) * 1000.0, 4.475, 1e-4);
        near("...SOH there is exactly 100 %", est::sohRatioPct(b.r25, rintrend::rNewOf(b, 625.0f)), 100.0, 1e-3);
      }
    }
    yes("readings 1-20 are a running mean, 21-25 the 5 % EMA", meanOk, true);
    yes("meanN counted 1..20 and then held", counted, true);
    near("1 / kNewReadings is the EMA's own weight (seamless hand-over)", 1.0 / rintrend::kNewReadings, est::kR0NewWeight, 1e-7);
    near("rNew unchanged by readings 21-25 (mOhm)", b.rNew * 1000.0, 4.475, 1e-4);
    yes("the learned rNew is not the rule of thumb", std::fabs(rintrend::rNewOf(b, 625.0f) * 1000.0 - 3.6288) > 0.5, true);

    // The pass after the clear adopts the new date (the clear left it 0).
    yes("the new date is adopted after the clear",
        rintrend::recommission(b, 625.0f, 1795000000u, 40) == rintrend::Recommission::Adopted && !b.learnNew, true);
    // A rating-only correction is the same battery: no learning, no rNew.
    rintrend::Baseline r2 = b;
    const rintrend::Recommission c2 = rintrend::recommission(r2, 650.0f, b.installedAt, 40);
    yes("a CCA-only change clears", c2 == rintrend::Recommission::Cleared, true);
    yes("...but does not arm learning", !r2.learnNew && !std::isfinite(r2.rNew), true);
    yes("...and the same date adopted after it does not either",
        rintrend::recommission(r2, 650.0f, b.installedAt, 40) == rintrend::Recommission::Adopted && !r2.learnNew, true);

    // A swap to another rating whose Config write lands rating first: the
    // clear is on the CCA alone, then the NEW date is adopted - still a swap.
    rintrend::Baseline r3 = b;
    yes("rating first: Cleared", rintrend::recommission(r3, 700.0f, b.installedAt, 40) == rintrend::Recommission::Cleared, true);
    yes("...not yet learning", r3.learnNew, false);
    yes("...then the new date: Adopted", rintrend::recommission(r3, 700.0f, b.installedAt + 86400u, 40) == rintrend::Recommission::Adopted, true);
    yes("...and learning is armed", r3.learnNew, true);

    // A torn save: r25 written, meanN still 0 - the next crank re-starts the mean.
    rintrend::Baseline t;
    t.r25 = 0.009f; t.seq = 5; t.epoch = t0; t.meanN = 0; t.learnNew = true;
    rintrend::fold(t, 0.004f, 6, t0 + day, 625.0f, 20.0f);
    near("meanN 0 beside a stale r25: the reading replaces it (mOhm)", t.r25 * 1000.0, 4.0, 1e-4);
    yes("...counted as the first", t.meanN == 1, true);

    // Any seed warms up, not only a swap: a first commissioning's mean.
    rintrend::Baseline w;
    rintrend::fold(w, 0.0055f, 1, t0, 625.0f, 20.0f);    // a +10 % outlier seeds it
    for (uint32_t i = 2; i <= 20; i++) rintrend::fold(w, 0.005f, i, t0 + i * day, 625.0f, 20.0f);
    near("an outlier seed is 1/20 of the baseline after 20 cranks (mOhm)", w.r25 * 1000.0, 5.0 + 0.5 / 20.0, 1e-4);
    yes("...and no rNew was learned", std::isfinite(w.rNew), false);
  }

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
