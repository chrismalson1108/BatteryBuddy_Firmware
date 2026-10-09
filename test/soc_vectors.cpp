// The CDR's coulomb-counting worked example, executed.
//   c++ -std=c++17 -O1 -Wall -o /tmp/socv test/soc_vectors.cpp && /tmp/socv
#include "../src/Soc.h"
#include <cstdio>
#include <cmath>

static int fails = 0;
static void near(const char* what, float got, float want, float tol) {
  const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%-56s got %9.4f  want %9.4f  %s\n", what, got, want, ok ? "ok" : "FAIL");
}

int main() {
  using namespace soc;

  std::puts("-- the CDR's own numbers --");
  near("600 CCA -> 60 Ah", est::ahFromCca(600), 60.0f, 1e-3f);
  near("full charge at 25 C (As)", fullChargeAs(600, 25.0f), 216000.0f, 1.0f);
  near("1% of it is the CDR's K_25", fullChargeAs(600, 25.0f) / 100.0f, 2160.0f, 0.5f);

  std::puts("\n-- the capacity the counter is scaled to: rated Ah first, CCA/10 only without it --");
  {
    // ⚠️ THE BOARD DIVIDED BY CCA/10 WHILE THE PHONE DIVIDED BY THE COMMISSIONED
    // Ah (cross:X-03, W2-002). Lukesmobile is 625 CCA / 50 Ah: the board used
    // 62.5 Ah, +25 %, so a 10 Ah discharge read -16 % on the board and -20 % in
    // the app from the same anchor. The rated Ah the app already sends wins;
    // CCA/10 is the fallback for a battery whose label gave none.
    Tracker t;
    t.setCapacity(625.0f, 50.0f);
    near("setCapacity(625, 50) -> 50 Ah in use", t.capacityAh(), 50.0f, 1e-4f);
    near("...full charge at 25 C is 180000 As", fullChargeAsFromAh(t.capacityAh(), 25.0f), 180000.0f, 1.0f);
    near("...so 1 % is 1800 As (the figure the app must agree on)", Tracker::k25FromAh(t.capacityAh()), 1800.0f, 1e-3f);
    Tracker u;
    u.setCapacity(625.0f, 0.0f);
    near("setCapacity(625, 0) falls back to CCA/10 = 62.5 Ah", u.capacityAh(), 62.5f, 1e-4f);
    Tracker v;
    v.setCapacity(625.0f);
    near("the one-argument form is the (cca, 0) fallback", v.capacityAh(), 62.5f, 1e-4f);
    Tracker w;
    w.setCapacity(0.0f, 0.0f);
    near("nothing commissioned: capacity 0, and the tracker stays inert", w.capacityAh(), 0.0f, 1e-6f);
    near("fullChargeAs(cca) is fullChargeAsFromAh(cca/10)", fullChargeAs(600.0f, 25.0f),
         fullChargeAsFromAh(60.0f, 25.0f), 1e-3f);
    near("k25FromAh(60) is the CDR's 2160", Tracker::k25FromAh(60.0f), 2160.0f, 1e-3f);
  }
  {
    // The same 2160 As out of a 50 Ah battery is 1.2 %, not 1 %.
    Tracker t; t.setCapacity(625.0f, 50.0f); t.setSoc(80.0f);
    for (int i = 0; i < 60; i++) t.sample(-36.0f, 25.0f, 1.0f);
    near("2160 As out of 50 Ah is -1.2 %", t.closeWindow(), -1.2f, 0.01f);
  }

  std::puts("\n-- discharge 2160 As at 25 C must move SOC by exactly 1% --");
  {
    Tracker t;
    t.setCapacity(600.0f);
    t.setSoc(80.0f);
    Gains g;                      // discharge efficiency is 1.0 by default
    t.setGains(g);
    // 36 A for 60 s = 2160 As out.
    for (int i = 0; i < 60; i++) t.sample(-36.0f, 25.0f, 1.0f);
    const float d = t.closeWindow();
    near("delta applied", d, -1.0f, 0.01f);
    near("SOC after", t.soc(), 79.0f, 0.01f);
  }

  std::puts("\n-- charge is lossy, and that is the point of the gain --");
  {
    Tracker t; t.setCapacity(600.0f); t.setSoc(50.0f);
    for (int i = 0; i < 60; i++) t.sample(+36.0f, 25.0f, 1.0f);   // 2160 As in
    const float d = t.closeWindow();
    // 90% charge acceptance at 25 C -> 0.9% not 1.0%
    near("2160 As in at 90% acceptance", d, 0.90f, 0.01f);
  }

  std::puts("\n-- cold reduces usable capacity, so the same coulombs move SOC further --");
  {
    Tracker t; t.setCapacity(600.0f); t.setSoc(50.0f);
    for (int i = 0; i < 60; i++) t.sample(-36.0f, -20.0f, 1.0f);
    const float d = t.closeWindow();
    // capacityFactor(-20) = 0.60 -> 2160/(216000*0.6) = 1.667%
    near("2160 As out at -20 C", d, -1.667f, 0.01f);
  }

  std::puts("\n-- SOC is clamped, never wrapped --");
  {
    Tracker t; t.setCapacity(600.0f); t.setSoc(0.5f);
    for (int i = 0; i < 60; i++) t.sample(-360.0f, 25.0f, 1.0f);  // 10% out
    t.closeWindow();
    near("cannot go below 0", t.soc(), 0.0f, 1e-4f);
  }

  std::puts("\n-- an unanchored tracker refuses to guess --");
  {
    Tracker t; t.setCapacity(600.0f);       // no setSoc
    for (int i = 0; i < 60; i++) t.sample(-36.0f, 25.0f, 1.0f);
    near("no anchor, no delta", t.closeWindow(), 0.0f, 1e-6f);
  }

  std::puts("\n-- error learning moves the dominant gain toward truth --");
  {
    Tracker t; t.setCapacity(600.0f); t.setSoc(90.0f);
    t.startTrip();
    // An all-discharge trip: 21600 As out should read -10% at eta 1.0.
    for (int m = 0; m < 10; m++) {
      for (int i = 0; i < 60; i++) t.sample(-36.0f, 25.0f, 1.0f);
      t.closeWindow();
    }
    near("counted SOC after the trip", t.soc(), 80.0f, 0.05f);
    const float before = t.gains().dsg[2];
    // OCV says it actually fell further - the count was optimistic.
    t.learn(78.0f, 25.0f);
    const float after = t.gains().dsg[2];
    std::printf("%-56s %9.4f -> %9.4f\n", "discharge gain at 25 C", before, after);
    if (!(after > before)) { fails++; std::puts("   FAIL: gain did not move toward truth"); }
    if (after > before + 0.05f) { fails++; std::puts("   FAIL: moved more than the 0.1 step allows"); }
  }

  std::puts("\n-- a mixed trip teaches nothing, deliberately --");
  {
    Tracker t; t.setCapacity(600.0f); t.setSoc(50.0f);
    t.startTrip();
    for (int i = 0; i < 60; i++) t.sample(+36.0f, 25.0f, 1.0f);
    for (int i = 0; i < 60; i++) t.sample(-36.0f, 25.0f, 1.0f);
    t.closeWindow();
    const float c0 = t.gains().chg[2], d0 = t.gains().dsg[2];
    t.learn(40.0f, 25.0f);          // a big error, but unattributable
    near("charge gain unchanged",    t.gains().chg[2], c0, 1e-6f);
    near("discharge gain unchanged", t.gains().dsg[2], d0, 1e-6f);
  }

  std::puts("\n-- a dropped temperature reading does not drag the window's average toward 0 C --");
  {
    // ⚠️ add() skipped a NaN temperature in the SUM but still counted it in n,
    // so tempAvg() = tempSum / n read 20 C + one dropped I2C ping as 10 C. That
    // average picks the gain band and the capacity temperature correction, so
    // one missed ping moved a whole window toward the cold band.
    Window w;
    w.add(-1.0f, 20.0f, 1.0f);
    w.add(-1.0f, NAN,   1.0f);
    near("20 C then NaN averages 20 C, not 10", w.tempAvg(), 20.0f, 1e-4f);
    near("...and the current average still counts both samples", w.currAvg(), -1.0f, 1e-6f);
    Window none;
    none.add(-1.0f, NAN, 1.0f);
    if (!std::isnan(none.tempAvg())) { fails++; std::puts("   FAIL: an all-NaN window must average NaN, not 0"); }
    else std::puts("an all-NaN window averages NaN                            ok");
  }

  std::puts("\n-- audit item 18: the counter integrates the full-rate mean, not one conversion --");
  {
    // A load that pulses -20 A for 10 ms of every 50 ms over a -1 A base: a
    // true mean of -4.8 A. The loop runs every 50 ms, so one conversion per
    // pass always lands at the SAME phase of the pulse - here the quiet part -
    // and the old path integrated -1 A for an hour: 3.8 A low, every second.
    const double convS = 256e-6;
    const int perPass = 195;                       // 50 ms / 256 us
    Tracker full, one;
    full.setCapacity(600.0f); full.setSoc(80.0f);
    one.setCapacity(600.0f);  one.setSoc(80.0f);
    double trueAs = 0.0;
    for (int pass = 0; pass < 72000; pass++) {     // one hour at 20 Hz
      double as = 0.0, sec = 0.0;
      float last = 0.0f;
      for (int k = 0; k < perPass; k++) {
        const float amps = (k < 39) ? -20.0f : -1.0f;   // 39 x 256 us = 10 ms
        as += amps * convS; sec += convS; last = amps;
      }
      trueAs += as * (0.05 / sec);
      full.sample(intervalAmps(as, sec, last), 25.0f, 0.05f);
      one.sample(last, 25.0f, 0.05f);
      if (pass % 1200 == 1199) { full.closeWindow(); one.closeWindow(); }
    }
    const float wantPct = (float)(trueAs / (3600.0 * 60.0)) * 100.0f;   // 60 Ah, dsg gain 1.0
    near("full-rate mean: the hour's SOC drop matches the true charge",
         full.soc() - 80.0f, wantPct, 0.02f);
    if (!(std::fabs((one.soc() - 80.0f) - wantPct) > 1.0f)) {
      fails++; std::puts("   FAIL: the single-conversion path should alias this load by > 1 % SOC");
    } else std::puts("the single-conversion path aliases it by > 1 % SOC (the defect)   ok");
    near("intervalAmps: amp-seconds over the seconds they cover",
         intervalAmps(-0.5, 0.25, 99.0f), -2.0f, 1e-6f);
    near("intervalAmps: a sampler that did not run falls back to the last reading",
         intervalAmps(0.0, 0.0, -3.5f), -3.5f, 1e-6f);
    near("intervalAmps: a non-finite sum falls back too",
         intervalAmps(NAN, 0.05, -3.5f), -3.5f, 1e-6f);
  }

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
