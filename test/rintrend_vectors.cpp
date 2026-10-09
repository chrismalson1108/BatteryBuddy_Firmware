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
    // CDR filter: 0.25 new + 0.75 old.
    near("the baseline is the CDR-smoothed R25 (mOhm)", b.r25 * 1000.0,
         0.25 * 5.06 + 0.75 * (0.25 * 5.37 + 0.75 * 5.0), 1e-4);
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
    // smoothed 5.375 mOhm after three days: dR0PerDay = 0.375/3 mOhm/day
    near("perDay is est::dR0PerDay of the baseline (mOhm/day)", r.perDay * 1000.0, 0.375 / 3.0, 1e-4);
    // The next crank, still high but within 20 % of the moved baseline, clears it.
    const rintrend::Result n = rintrend::fold(b, 0.0062f, 3, t0 + 4 * day, 625.0f);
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

  std::puts("\n-- 0.31.2: the first date a live baseline sees, and the baseline is older than the battery --");
  {
    // A same-rating swap made while the board ran 0.31.0: the baseline is the
    // old battery's (cranks up to t0+day), the board's date is the new battery's.
    rintrend::Baseline b;
    rintrend::fold(b, R, 1, t0, 625.0f);
    rintrend::fold(b, 0.0065f, 2, t0 + day, 625.0f);   // latched
    yes("first date AFTER the baseline's newest crank: Cleared (it was the previous battery's)",
        rintrend::recommission(b, 625.0f, t0 + 2 * day, 2) == rintrend::Recommission::Cleared
        && std::isnan(b.r25) && !b.jumped && b.seq == 2, true);
    yes("...and the next pass adopts the date - no clear loop",
        rintrend::recommission(b, 625.0f, t0 + 2 * day, 2) == rintrend::Recommission::Adopted
        && rintrend::recommission(b, 625.0f, t0 + 2 * day, 2) == rintrend::Recommission::Same, true);
  }
  {
    rintrend::Baseline b;
    rintrend::fold(b, R, 1, t0, 625.0f);
    rintrend::fold(b, 0.0065f, 2, t0 + day, 625.0f);
    yes("first date BEFORE the baseline's newest crank: Adopted, baseline and latch kept",
        rintrend::recommission(b, 625.0f, t0 - 300 * day, 2) == rintrend::Recommission::Adopted
        && std::isfinite(b.r25) && b.jumped, true);
    yes("...and equal to it: Adopted too (strictly older is the rule)",
        [&] { rintrend::Baseline c; rintrend::fold(c, R, 1, t0, 625.0f);
              return rintrend::recommission(c, 625.0f, t0, 1) == rintrend::Recommission::Adopted; }(), true);
    yes("an unclocked baseline (epoch 0) is never judged by date",
        [&] { rintrend::Baseline c; rintrend::fold(c, R, 1, 0, 625.0f);
              return rintrend::recommission(c, 625.0f, t0, 1) == rintrend::Recommission::Adopted && std::isfinite(c.r25); }(), true);
    yes("a baseline with a date already is judged only by date change, not age",
        rintrend::recommission(b, 625.0f, t0 - 300 * day, 2) == rintrend::Recommission::Same, true);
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

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
