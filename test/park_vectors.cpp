// The parked-draw accumulator: a signed NET mean, not a rectified one.
//   c++ -std=c++17 -O1 -Wall -o /tmp/parkv test/park_vectors.cpp && /tmp/parkv
//
// ⚠️ parkRestAs_ USED TO SUM ONLY THE PASSES WHERE amps < 0 (cross:X-09,
// L-002). The current channel carries about +/-81 mA of noise at rest, so with
// nothing drawn at all half the passes are negative and get summed, half are
// positive and get dropped, and the "mean quiescent draw" comes out at tens
// of milliamps of pure rectified noise. The board published ~97 mA for
// Lukesmobile; the signed mean of that same window is about -45 mA. The
// export called it park_quiescent_mean_mA and a reader took it as the car's
// parasitic draw. From 0.28 the integral is net (both signs), RawState byte 2
// bit 1 says so, and the app labels pre-0.28 figures 'upper bound, rectified'.

#include "../src/Soc.h"
#include <cstdio>
#include <cmath>

static int fails = 0;
static void near(const char* what, double got, double want, double tol) {
  const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%-62s got %10.3f want %10.3f %s\n", what, got, want, ok ? "ok" : "FAIL");
}

/** A quiescent park: one sample a second at `amps` plus alternating noise. */
static void park(soc::Tracker& t, float amps, float noise, int seconds) {
  t.startPark();
  t.setQuiescent(true);
  for (int i = 0; i < seconds; i++) {
    const float n = (i & 1) ? noise : -noise;
    t.sample(amps + n, 25.0f, 1.0f);
  }
}

int main() {
  using namespace soc;

  std::puts("-- zero-mean noise must read as zero draw, not as a fault --");
  {
    // +/-81 mA alternating, nothing actually drawn. The rectified sum reads
    // 40.5 mA (half the passes at 81 mA); the net sum reads nothing.
    Tracker t; t.setCapacity(625.0f, 50.0f); t.setSoc(80.0f);
    park(t, 0.0f, 0.081f, 3600);
    near("|mean| of pure +/-81 mA noise over an hour, mA", std::fabs(t.parkRestMeanAmps()) * 1000.0, 0.0, 1.0);
    near("...and the integral itself is ~0 As", t.parkRestAs(), 0.0, 1.0);
  }

  std::puts("\n-- a real draw still reads as itself --");
  {
    Tracker t; t.setCapacity(625.0f, 50.0f); t.setSoc(80.0f);
    park(t, -0.045f, 0.0f, 3600);
    near("a steady -45 mA reads 45 mA (positive = net draw)", t.parkRestMeanAmps() * 1000.0, 45.0, 0.01);
    near("...from -162 As over 3600 s", t.parkRestAs(), -162.0, 0.01);
  }
  {
    Tracker t; t.setCapacity(625.0f, 50.0f); t.setSoc(80.0f);
    park(t, -0.045f, 0.081f, 3600);
    // Rectified, this read 45 + ~40 = ~85 mA and escalated the parasitic band.
    near("-45 mA under +/-81 mA noise reads 45 +/- 1 mA", t.parkRestMeanAmps() * 1000.0, 45.0, 1.0);
  }

  std::puts("\n-- the sign survives: a net CHARGE while parked is negative --");
  {
    // A battery maintainer, or a solar trickle. Rectified, this read as a
    // draw of whatever the noise was; net, it is a negative "draw".
    Tracker t; t.setCapacity(625.0f, 50.0f); t.setSoc(80.0f);
    park(t, +0.030f, 0.081f, 3600);
    near("+30 mA of trickle charge reads -30 mA of draw", t.parkRestMeanAmps() * 1000.0, -30.0, 1.0);
  }

  std::puts("\n-- parkAs is net too, so a brief regen is not thrown away --");
  {
    Tracker t; t.setCapacity(625.0f, 50.0f); t.setSoc(80.0f);
    t.startPark(); t.setQuiescent(false);
    for (int i = 0; i < 600; i++) t.sample(-2.0f, 25.0f, 1.0f);    // 1200 As out
    for (int i = 0; i < 60;  i++) t.sample(+5.0f, 25.0f, 1.0f);    //  300 As back in
    near("total since key-off is the NET -900 As", t.parkAs(), -900.0, 0.5);
  }

  std::puts("\n-- the 30-minute refusal is unchanged --");
  {
    Tracker t; t.setCapacity(625.0f, 50.0f); t.setSoc(80.0f);
    park(t, -0.045f, 0.0f, 1799);
    if (!std::isnan(t.parkRestMeanAmps())) { fails++; std::puts("1799 s: a mean was offered  FAIL"); }
    else std::puts("1799 s: no mean yet                                            ok");
    t.sample(-0.045f, 25.0f, 1.0f);
    near("1800 s: the mean appears", t.parkRestMeanAmps() * 1000.0, 45.0, 0.01);
  }

  std::printf("\n%s (%d failure%s)\n", fails ? "FAILED" : "all vectors pass", fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
