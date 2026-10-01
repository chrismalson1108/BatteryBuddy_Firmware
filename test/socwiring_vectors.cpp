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
#include <cstdio>
#include <cmath>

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

  std::printf("\n%s  (%d failure%s)\n", fails ? "FAILED" : "all vectors pass",
              fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
