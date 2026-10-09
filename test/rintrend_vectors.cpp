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
