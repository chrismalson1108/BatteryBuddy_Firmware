// The coulomb trip window: what opens it, what closes it, and what may teach
// the gains. Every case here is a defect found in real data on 2026-09-27.
//   c++ -std=c++17 -O1 -Wall -o /tmp/tripv test/trip_vectors.cpp && /tmp/tripv
#include "../src/Soc.h"
#include <cstdio>
#include <cmath>

static int fails = 0;
static void yes(const char* what, bool got, bool want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-62s got %-5s want %-5s %s\n", what, got ? "true" : "false",
              want ? "true" : "false", ok ? "ok" : "FAIL");
}
static void near(const char* what, double got, double want, double tol) {
  const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%-62s got %10.2f want %10.2f %s\n", what, got, want, ok ? "ok" : "FAIL");
}

/** Drive at `amps` for `seconds`, one sample a second. */
static void drive(soc::Tracker& t, float amps, int seconds, float tempC = 25.0f) {
  for (int i = 0; i < seconds; i++) t.sample(amps, tempC, 1.0f);
}

int main() {
  using namespace soc;

  std::puts("-- startTrip is idempotent: the 2026-09-27 mid-drive wipe --");
  {
    // car::Classifier has no hysteresis: `volts >= 13.2` is Charging and
    // anything below is not, so ordinary alternator behaviour re-enters
    // Charging repeatedly and main.cpp calls startTrip() on every entry.
    Tracker t;
    t.setCapacity(640.0f);
    t.setSoc(50.0f);
    t.startTrip();
    drive(t, 11.0f, 100);                       // 1100 As in
    near("charge after 100 s at 11 A", t.tripChargeAs(), 1100.0, 1.0);

    t.startTrip();                              // the voltage dipped and came back
    near("a second startTrip must NOT wipe it", t.tripChargeAs(), 1100.0, 1.0);

    drive(t, 11.0f, 100);
    near("and it keeps accumulating across the blip", t.tripChargeAs(), 2200.0, 1.0);
    yes("the window is still open", t.tripOpen(), true);
  }

  std::puts("\n-- the window closes on learning, and only then --");
  {
    Tracker t;
    t.setCapacity(640.0f);
    t.setSoc(50.0f);
    t.startTrip();
    drive(t, 11.0f, 60);
    yes("open while driving", t.tripOpen(), true);
    t.learn(52.0f, 25.0f);                      // settled rest -> trip closes
    yes("closed after learn", t.tripOpen(), false);
    near("and the accumulators are cleared", t.tripChargeAs(), 0.0, 1e-6);

    // Re-opening after a close is a NEW drive and must start from zero.
    t.startTrip();
    drive(t, 5.0f, 10);
    near("a new trip starts from zero", t.tripChargeAs(), 50.0, 1.0);
  }

  std::puts("\n-- only an informative trip may move the gains --");
  {
    // K25 for 640 CCA is 2304 As per 1% SOC; the floor is 5%.
    near("K25 at 600 CCA is the CDR's 2160", Tracker::k25AmpSeconds(600.0f), 2160.0, 0.5);
    near("K25 at 640 CCA", Tracker::k25AmpSeconds(640.0f), 2304.0, 0.5);

    Tracker t;
    t.setCapacity(640.0f);
    t.setSoc(50.0f);
    t.startTrip();
    // THE REAL DRIVE: about 4876 As moved, roughly 2.1% SOC. It must not learn.
    drive(t, 11.0f, 443);                       // ~4873 As over ~7.4 min
    yes("today's actual drive is NOT informative", t.tripIsInformative(), false);

    Gains before = t.gains();
    t.learn(58.0f, 25.0f);
    const bool unchanged = std::fabs(before.chg[2] - t.gains().chg[2]) < 1e-9f;
    yes("so the gains are untouched", unchanged, true);
    yes("but the window still closed", t.tripOpen(), false);
  }

  std::puts("\n-- a long enough drive does qualify --");
  {
    Tracker t;
    t.setCapacity(640.0f);
    t.setSoc(50.0f);
    t.startTrip();
    drive(t, 11.0f, 1200);                      // 13200 As, 20 min -> ~5.7% SOC
    yes("20 minutes at 11 A is informative", t.tripIsInformative(), true);
  }

  std::puts("\n-- charge alone is not a drive: a crank must not qualify --");
  {
    Tracker t;
    t.setCapacity(640.0f);
    t.setSoc(50.0f);
    t.startTrip();
    // 300 A for 40 s is 12000 As - over the charge floor - in well under the
    // time floor. Without the time gate a crank-and-switch-off would teach.
    drive(t, -300.0f, 40);
    yes("throughput clears the charge floor", t.tripThroughputAs() >= 5.0 * Tracker::k25AmpSeconds(640.0f), true);
    yes("but it is still not informative", t.tripIsInformative(), false);
  }

  std::puts("\n-- the floor scales with the battery, not a magic number --");
  {
    Tracker small, big;
    small.setCapacity(400.0f); small.setSoc(50.0f); small.startTrip();
    big.setCapacity(950.0f);   big.setSoc(50.0f);   big.startTrip();
    drive(small, 10.0f, 900);                   // 9000 As
    drive(big,   10.0f, 900);                   // the same charge
    yes("9000 As is enough for a 400 CCA battery", small.tripIsInformative(), true);
    yes("and not enough for a 950 CCA one", big.tripIsInformative(), false);
  }

  std::puts("\n-- the informative-trip floor scales with the Ah in use, not the CCA --");
  {
    // ⚠️ THE SECOND HARD-CODED CCA CONSTANT (W2-002, verifier item 2). The
    // floor used k25AmpSeconds(cca) = 3.6*cca, which for 625 CCA / 50 Ah is
    // 2250 As per percent against the counter's own 1800. A drive could move
    // the counter 6 % and still be judged too small to teach from.
    near("k25FromAh(50) is 1800 As per percent", Tracker::k25FromAh(50.0f), 1800.0, 0.5);
    near("k25AmpSeconds(625) stays 2250 for the CCA/10 fallback", Tracker::k25AmpSeconds(625.0f), 2250.0, 0.5);
    Tracker ah, cca;
    ah.setCapacity(625.0f, 50.0f);  ah.setSoc(50.0f);  ah.startTrip();
    cca.setCapacity(625.0f, 0.0f);  cca.setSoc(50.0f); cca.startTrip();
    // 5 % of 50 Ah is 9000 As; 5 % of 62.5 Ah is 11250 As. 10000 As over 20
    // minutes clears the first floor and not the second.
    drive(ah,  10.0f, 1000);
    drive(cca, 10.0f, 1000);
    yes("10000 As is informative for the 50 Ah battery", ah.tripIsInformative(), true);
    yes("...and not for the same battery scaled as 62.5 Ah", cca.tripIsInformative(), false);
  }

  std::puts("\n-- the park accumulator: what the car draws with the key out --");
  {
    Tracker t;
    t.setCapacity(640.0f);
    t.setSoc(80.0f);
    t.startPark();
    t.setQuiescent(true);
    // 25 mA for an hour. THE POINT: the logged sample series quantises at
    // 0.1 A, so this entire measurement is zero there. It only exists here.
    drive(t, -0.025f, 3600);
    near("an hour at 25 mA is 90 As out", t.parkRestAs(), -90.0, 0.1);
    near("mean draw comes back as 25 mA", t.parkRestMeanAmps() * 1000.0, 25.0, 0.5);
  }

  std::puts("\n-- a mean is refused until the modules have gone to sleep --");
  {
    Tracker t;
    t.setCapacity(640.0f); t.setSoc(80.0f);
    t.startPark(); t.setQuiescent(true);
    // ⚠️ THE CASE THAT WOULD CRY WOLF ON EVERY HEALTHY CAR. A car draws amps
    // for minutes after key-off while its buses time out.
    drive(t, -2.5f, 60);
    yes("60 s in, no mean is offered", std::isnan(t.parkRestMeanAmps()), true);
    drive(t, -0.025f, 1800);
    yes("past 30 minutes it reports one", std::isnan(t.parkRestMeanAmps()), false);
  }

  std::puts("\n-- startPark is idempotent, or a multi-day park restarts hourly --");
  {
    Tracker t;
    t.setCapacity(640.0f); t.setSoc(80.0f);
    t.startPark(); t.setQuiescent(true);
    drive(t, -0.030f, 3600);
    t.startPark();                 // a module woke: Resting -> ParkedActive -> Resting
    near("the park survives the state flap", t.parkRestAs(), -108.0, 0.1);
  }

  std::puts("\n-- the radio being on is not a parasitic fault --");
  {
    // ⚠️ THE DISTINCTION THE SECOND ACCUMULATOR EXISTS FOR. A large legitimate
    // draw must land in parkAs and NOT in the quiescent figure, or sitting in
    // the car with the radio on reads as a fault.
    Tracker t;
    t.setCapacity(640.0f); t.setSoc(80.0f);
    t.startPark();
    t.setQuiescent(false);
    drive(t, -8.0f, 600);                       // radio on, 4800 As
    t.setQuiescent(true);
    drive(t, -0.030f, 3600);                    // then genuinely quiet
    near("total out includes the radio", t.parkAs(), -(4800.0 + 108.0), 1.0);
    near("the quiescent figure does not", t.parkRestAs(), -108.0, 0.1);
    near("so the mean stays healthy", t.parkRestMeanAmps() * 1000.0, 30.0, 0.5);
  }

  std::puts("\n-- the engine starting ends the park --");
  {
    Tracker t;
    t.setCapacity(640.0f); t.setSoc(80.0f);
    t.startPark(); t.setQuiescent(true);
    drive(t, -0.030f, 3600);
    t.endPark();
    yes("closed", t.parkOpen(), false);
    drive(t, 11.0f, 100);
    near("and charging does not leak into it", t.parkRestAs(), -108.0, 0.1);
  }

  std::puts("\n-- a park lasts weeks, so the clock has to survive one --");
  {
    // ⚠️ THIS SHIPPED WRONG IN 0.21.0 AND WAS CAUGHT ON REVIEW. parkSeconds_
    // was a float summed at loop rate; over 8 simulated days at 20 Hz it
    // reached 782968 s against a true 691200 - a 13 % OVER-count, systematic
    // rather than random. parkRestMeanAmps divides by it, so the quiescent
    // draw read ~13 % LOW on exactly the long park the feature exists for.
    Tracker t;
    t.setCapacity(640.0f); t.setSoc(80.0f);
    t.startPark(); t.setQuiescent(true);
    const int hz = 20, days = 8;
    for (long i = 0; i < (long)hz * 86400 * days; i++) t.sample(-0.030f, 25.0f, 0.05f);
    const double want = (double)days * 86400.0;
    near("8 days of seconds, within 0.1 %", t.parkRestSeconds(), want, want * 0.001);
    // And the number that actually reaches the user.
    near("so the mean is still 30 mA", t.parkRestMeanAmps() * 1000.0, 30.0, 0.2);
  }

  std::printf("\n%s (%d failure%s)\n", fails ? "FAILED" : "PASSED", fails, fails == 1 ? "" : "s");
  return fails;
}
