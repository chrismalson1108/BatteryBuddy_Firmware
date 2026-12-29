// Auto zero (0.49.0): the current zero and its tempco from the car's own rest,
// driven through whole weeks of parks and drives on a host.
//   c++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib -o /tmp/azv test/autozero_vectors.cpp && /tmp/azv
//   (run from the repository root: the last section reads source files)
//
// The board in these runs is 733a's, as measured: reading = -468 mA + 11.0 mA/degC x T
// with nothing zeroed (app repo, docs/DATA_REVIEW_2026-10-20.md, section 2.3). The
// car, its temperatures and its wake-ups are MADE UP to exercise the rules.
//
// What these CANNOT show: that a real board's offset is a straight line in
// temperature outside 20-59 degC, what a real car draws at rest, or that six
// hours is long enough for an engine bay to stop cooling unevenly.

#include "../src/AutoZero.h"
#include "../src/Soc.h"
#include "../lib/Ble/src/BleWire.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>

using namespace autozero;

static int fails = 0;
static void yes(const char* what, bool ok) {
  if (!ok) fails++;
  std::printf("%-96s %s\n", what, ok ? "ok" : "FAIL");
}
static std::string readAll(const char* path) {
  std::ifstream f(path, std::ios::binary);
  std::stringstream s; s << f.rdbuf();
  std::string t = s.str(), out;
  for (char ch : t) if (ch != '\r') out += ch;
  return out;
}
static bool has(const std::string& s, const char* what) { return s.find(what) != std::string::npos; }
static bool before(const std::string& s, const char* a, const char* b) {
  const size_t i = s.find(a), j = s.find(b);
  return i != std::string::npos && j != std::string::npos && i < j;
}

static const float kApc = 143.05e-6f;   // amps per count: 1.2 V / 2^23, gain 10, 100 uOhm
static const float N = NAN;

// A repeatable noise source.
static uint32_t g_rng = 12345;
static double rnd() { g_rng = g_rng * 1664525u + 1013904223u; return (g_rng >> 8) / 16777216.0; }
static double gauss() { double s = 0; for (int i = 0; i < 12; ++i) s += rnd(); return s - 6.0; }

/** The front end as measured on 733a, and the calibration the glue would hold. */
struct Sim {
  double offA = -0.468, tcA = 0.0110;   // the offset, amps: offA + tcA x T
  Tracker  az;
  Config   cfg;
  Standing st;
  soc::Tracker soc;
  uint32_t ms = 1000, sec = 0;
  int stores = 0, keeps = 0, loads = 0, bands = 0, events = 0, tcSets = 0;
  Verdict last = Verdict::None;
  float lastResidual = 0.0f;
  bool apply = true;

  Sim() {
    st.zeroed = false; st.zeroCounts = 0; st.zeroTempC = N; st.tcCountsPerC = 0.0f; st.tcTrusted = false;
    soc.setCapacity(625.0f, 50.0f);
    soc.setSoc(80.0f);
  }
  double raw(double trueA, double T) const { return (trueA + offA + tcA * T) / kApc; }
  double zeroNow(double T) const {
    if (!st.zeroed) return 0.0;
    if (st.tcCountsPerC != 0.0f && std::isfinite(st.zeroTempC)) return st.zeroCounts + (T - st.zeroTempC) * st.tcCountsPerC;
    return st.zeroCounts;
  }
  double reading(double trueA, double T) const { return (raw(trueA, T) - zeroNow(T)) * kApc; }

  /** One second of the car. */
  void step(double trueA, double T, double volts, bool active, double noiseA = 0.0, bool usable = true) {
    const double rd = reading(trueA, T) + noiseA;
    soc.sample((float)rd, (float)T, 1.0f);
    ms += 1000; ++sec;
    if (sec % 60 == 0) soc.closeWindow();
    Pass p = noPass();
    p.dtS = 1.0f; p.counts = raw(trueA, T) + noiseA / kApc; p.volts = (float)volts; p.tempC = (float)T;
    p.usable = usable; p.active = active; p.countedAs = rd;
    const Action a = az.pass(p, ms, st, cfg, kApc);
    if (!a.event) return;
    ++events;
    last = a.decision.v; lastResidual = a.decision.residualA;
    if (a.decision.v == Verdict::Store) ++stores;
    if (a.decision.v == Verdict::Keep) ++keeps;
    if (a.decision.v == Verdict::Load) ++loads;
    if (a.decision.v == Verdict::Band) ++bands;
    if (!apply) return;
    if (a.decision.v == Verdict::Store) {
      if (a.setTc) { st.tcCountsPerC = a.tc; st.tcTrusted = true; ++tcSets; }
      st.zeroed = true; st.zeroCounts = a.decision.zeroCounts; st.zeroTempC = a.tempC;
    }
    if (a.retract) soc.replaceRestCharge(a.chgAs, a.dsgAs, -(double)cfg.drawA * a.seconds, a.tempC);
  }
  void quiet(double hours, double trueA, double T, double volts = 12.6) {
    for (long k = 0; k < (long)(hours * 3600); ++k) step(trueA, T, volts, false);
  }
};

/** A made-up car: one drive a day, then parked. Returns nothing; the Sim holds the outcome. */
struct Car {
  double drawA = 0.040;          // the standing draw, amps
  double extraA = 0.0;           // a fault: more draw at rest
  double ambientMean = 12.0, ambientSwing = 6.0;
  double T = 20.0;
  double driveA = 8.0;           // into the battery while driving
  bool   wakeups = true;
  void day(Sim& s, Sim* ref, int driveMin = 30, double parkHours = 23.5) {
    // The drive: the bay heats to 60 degC, the alternator holds 14.1 V.
    for (int k = 0; k < driveMin * 60; ++k) {
      T += (60.0 - T) / 600.0;
      const double a = driveA + 0.25 * driveA * gauss();
      s.step(a, T, 14.1, true, 0.0);
      if (ref) ref->step(a, T, 14.1, true, 0.0);
    }
    const long parkS = (long)(parkHours * 3600);
    for (long k = 0; k < parkS; ++k) {
      const double hour = (s.sec % 86400) / 3600.0;
      const double amb = ambientMean + ambientSwing * std::sin((hour - 9.0) / 24.0 * 2.0 * 3.14159265);
      T += (amb - T) / 2400.0;                                    // the bay cools over ~40 min
      double a = -(drawA + extraA);
      if (k < 300) a = -2.0; else if (k < 900) a = -0.6;          // modules going to sleep
      const double volts = 12.60 + 0.30 * std::exp(-k / 1200.0);
      double noise = 0.003 * gauss();
      if (wakeups && (k % 1500) < 10 && k > 900) noise -= 0.15;   // a module waking for 10 s
      s.step(a, T, volts, false, noise);
      if (ref) ref->step(a, T, volts, false, 0.0);
    }
  }
};

int main() {
  std::puts("-- configuration ----------------------------------------------------------------------------------");
  {
    const Config d;
    yes("on by default, tempco on, no standing draw", d.enabled && kEnabledByDefault && d.tempco && d.drawA == 0.0f);
    yes("six hours of ten-minute windows", kRestWindows * kBins * (kBinMs / 1000u) == 6u * 3600u);
    yes("a draw of 0..0.5 A; NaN, negative and 0.6 A read as 0",
        loadConfig(1, 1, 0.035f).drawA == 0.035f && loadConfig(1, 1, N).drawA == 0.0f &&
        loadConfig(1, 1, -0.1f).drawA == 0.0f && loadConfig(1, 1, 0.6f).drawA == 0.0f && drawOk(0.5f) && !drawOk(0.51f));
    yes("a stored 0 is off", !loadConfig(0, 1, 0.0f).enabled && !loadConfig(1, 0, 0.0f).tempco);
  }

  std::puts("\n-- one window -------------------------------------------------------------------------------------");
  {
    // 600 one-second passes close a window on the pass after the last bin ends.
    // spikeBins: how many of the window's sixty 10 s bins a 0.2 A wake-up lands in.
    auto run = [](double countsA, double countsB, double v0, double v1, float T, bool active, int usableEvery, int spikeBins) {
      Binner b; Window out = noWindow();
      for (int k = 0; k <= 600; ++k) {
        Pass p = noPass();
        p.dtS = 1.0f; p.counts = (k % 2 ? countsA : countsB); p.volts = (float)(v0 + (v1 - v0) * k / 600.0);
        p.tempC = T; p.usable = (k % usableEvery) == 0; p.active = active && k == 300;
        if (k >= 100 && k < 100 + 10 * spikeBins) p.counts -= 0.2 / kApc;
        p.countedAs = k % 2 ? 0.01 : -0.03;
        const Window w = b.pass(p, 1000u + 1000u * (uint32_t)k, kApc);
        if (w.closed) out = w;
      }
      return out;
    };
    Window w = run(-1000, -1000, 12.60, 12.58, 21.0f, false, 1, 0);
    yes("steady: calm, the median, the mean temperature", w.closed && w.calm == Calm::Yes && std::fabs(w.counts + 1000) < 0.5 && std::fabs(w.tempC - 21.0f) < 0.01f);
    yes("...600 s measured, and what the count integrated: in and out apart", std::fabs(w.seconds - 600.0f) < 1.0f && std::fabs(w.chgAs - 3.0) < 0.05 && std::fabs(w.dsgAs + 9.0) < 0.1);
    w = run(-1000, -1000, 12.60, 12.58, 21.0f, false, 1, 4);
    yes("0.2 A wake-ups in 4 of the 60 bins: still calm, and the median does not move", w.calm == Calm::Yes && std::fabs(w.counts + 1000) < 0.5);
    w = run(-1000, -1000, 12.60, 12.58, 21.0f, false, 1, 20);
    yes("...in 20 of them: the current moved", w.calm == Calm::Spread);
    w = run(-1000, -1000, 12.60, 12.58, 21.0f, true, 1, 0);
    yes("one pass with the engine running: not calm", w.calm == Calm::Active);
    w = run(-1000, -1000, 12.60, 12.40, 21.0f, false, 1, 0);
    yes("the voltage fell 0.2 V in the window: not calm", w.calm == Calm::VoltSpan);
    w = run(-1000, -1000, 12.60, 12.58, N, false, 1, 0);
    yes("no board temperature: not calm (a zero is never stored without a stamp)", w.calm == Calm::NoTemp);
    w = run(-1000, -1000, 12.60, 12.58, 21.0f, false, 3, 0);
    yes("one reading in three: too few", w.calm == Calm::NoData);
    Binner b; Pass p = noPass(); p.dtS = 1.0f; p.usable = true; p.volts = 12.6f; p.tempC = 20.0f;
    b.pass(p, 1000, kApc);
    w = b.pass(p, 1000 + 700000, kApc);
    yes("a stall longer than a window: closed, not calm", w.closed && w.calm != Calm::Yes);
  }

  std::puts("\n-- the quiet run --------------------------------------------------------------------------------");
  {
    auto win = [](double counts, float T, Calm c = Calm::Yes) {
      Window w = noWindow(); w.closed = true; w.calm = c; w.counts = counts; w.tempC = T; w.volts = 12.6f;
      w.seconds = 600.0f; w.chgAs = 1.0; w.dsgAs = -4.0;
      return w;
    };
    Run r; RestEvent e = noEvent();
    for (int k = 0; k < 35; ++k) e = r.add(win(-1000, 20.0f), kApc);
    yes("35 windows: not known rest yet", !e.rest && e.windows == 35 && !r.resting());
    e = r.add(win(-1000, 20.0f), kApc);
    yes("the 36th: known rest, and the whole six hours are owed back", e.rest && e.windows == 36 && std::fabs(e.chgAs - 36.0) < 1e-9 && std::fabs(e.dsgAs + 144.0) < 1e-9 && std::fabs(e.seconds - 21600.0f) < 1.0f);
    e = r.add(win(-1000, 20.0f), kApc);
    yes("the 37th: one window owed", e.rest && std::fabs(e.dsgAs + 4.0) < 1e-9 && std::fabs(e.seconds - 600.0f) < 0.1f);
    e = r.add(win(-1000 - 0.031 / kApc, 20.0f), kApc);
    yes("a 31 mA step: a new run, nothing owed", e.restarted && !e.rest && e.windows == 1);
    r.clear(); for (int k = 0; k < 40; ++k) e = r.add(win(-1000 + k * (0.019 / kApc), 20.0f + k), kApc);
    yes("19 mA and 1 degC a window (a tempco): one run", e.rest && e.windows == 40);
    r.clear(); bool broke = false; for (int k = 0; k < 40; ++k) { e = r.add(win(-1000 - k * (0.010 / kApc), 20.0f), kApc); broke = broke || (k > 0 && e.restarted); }
    yes("10 mA a window with no temperature change (a ramp): not one run", broke && !e.rest);
    r.clear(); for (int k = 0; k < 30; ++k) r.add(win(-1000, 20.0f), kApc);
    e = r.add(win(-1000, 20.0f, Calm::Spread), kApc);
    yes("a window that is not calm ends the run", !e.rest && e.windows == 0 && r.windows() == 0);
    r.clear(); for (int k = 0; k < 20; ++k) r.add(win(-1000, 20.0f), kApc);
    r.forgetOwed(); for (int k = 0; k < 16; ++k) e = r.add(win(-1000, 20.0f), kApc);
    yes("re-anchored 20 windows in: only the 16 after it are owed", e.rest && std::fabs(e.dsgAs + 64.0) < 1e-9);
    r.clear(); for (int k = 0; k < 14; ++k) e = r.add(win(-1000, 20.0f), kApc);
    yes("fit points start two hours in", e.slope && e.windows == 14 && !r.add(noWindow(), kApc).slope);
    r.clear(); for (int k = 0; k < 12; ++k) e = r.add(win(-1000, 20.0f), kApc);
    yes("...not before", !e.slope);
  }

  std::puts("\n-- the tempco fit ---------------------------------------------------------------------------------");
  {
    Fit f; g_rng = 7;
    // Six runs: 77 counts/degC, a different draw each night, 3 degC of swing, 25 counts of noise.
    for (int night = 0; night < 6; ++night) {
      f.newGroup();
      const double a = -3000 + 150 * night;
      for (int k = 0; k < 24; ++k) { const float T = 10.0f + night + 3.0f * std::sin(k / 4.0f); f.add(T, a + 77.0 * T + 25.0 * gauss()); }
    }
    yes("77 counts/degC recovered across six nights with six different draws", std::fabs(f.slope() - 77.0f) < 4.0f);
    yes("...and trusted", f.trusted() && f.stdErr() < 8.0f);
    Fit g; g.newGroup(); for (int k = 0; k < 40; ++k) g.add(15.0f + 0.05f * (k % 3), -3000 + 77.0 * 15.0 + 25.0 * gauss());
    yes("forty points at one temperature: no slope to trust", !g.trusted());
    Fit h; for (int night = 0; night < 6; ++night) { h.newGroup(); for (int k = 0; k < 24; ++k) h.add(10.0f + 3.0f * std::sin(k / 4.0f), -3000 + 400.0 * gauss()); }
    yes("noise with no slope in it: not trusted", !h.trusted());
    Fit w; for (int night = 0; night < 6; ++night) { w.newGroup(); for (int k = 0; k < 24; ++k) { const float T = 10.0f + 3.0f * std::sin(k / 4.0f); w.add(T, 300.0 * T); } }
    yes("300 counts/degC: past anything a board does, refused", !w.trusted() && std::fabs(w.slope() - 300.0f) < 1.0f);
    Fit n2; n2.newGroup(); n2.add(10.0f, 0.0); n2.add(20.0f, 770.0);
    yes("two points: a slope, never trusted", std::fabs(n2.slope() - 77.0f) < 0.01f && !n2.trusted());
    const float before = f.state().n; f.newGroup();
    yes("an older run fades by 3 % when a new one starts", std::fabs(f.state().n - before * kFade) < 1e-3f);
    FitState bad = noFit(); bad.sxx = NAN; Fit r; r.restore(bad);
    yes("a stored fit with NaN in it is dropped", r.state().sxx == 0.0 && r.state().n == 0.0f);
    r.restore(f.state()); yes("a stored fit is restored as it was", std::fabs(r.slope() - f.slope()) < 1e-6f && r.trusted());
    bad = noFit(); bad.sxx = -1.0; yes("...and a negative sum is not sane", !fitSane(bad));
  }

  std::puts("\n-- the decision -----------------------------------------------------------------------------------");
  {
    const Config c;
    Standing none; none.zeroed = false; none.zeroCounts = 0; none.zeroTempC = N; none.tcCountsPerC = 0; none.tcTrusted = false;
    Decision d = judge(-3272, 0.0f, none, c, kApc, false);
    yes("never zeroed, -468 mA at rest: stored (733a at 0 degC)", d.v == Verdict::Store && d.zeroCounts == -3272 && !d.beyondBand);
    d = judge(-4390, -15.0f, none, c, kApc, false);
    yes("never zeroed, -628 mA: outside the offset band, refused", d.v == Verdict::Band);
    d = judge(-15000, 20.0f, none, c, kApc, false);
    yes("over 2 A: refused whatever came before", d.v == Verdict::Ceiling);
    yes("no temperature, or one no car reaches: nothing stored",
        judge(-1000, N, none, c, kApc, false).v == Verdict::NoTemp && judge(-1000, 140.0f, none, c, kApc, false).v == Verdict::NoTemp);
    Standing s; s.zeroed = true; s.zeroCounts = -2000; s.zeroTempC = 20.0f; s.tcCountsPerC = 0; s.tcTrusted = false;
    d = judge(-2000 - 0.059 / kApc, 20.0f, s, c, kApc, false);
    yes("59 mA more discharge than the zero: absorbed", d.v == Verdict::Store && std::fabs(d.residualA + 0.059f) < 0.001f);
    d = judge(-2000 - 0.061 / kApc, 20.0f, s, c, kApc, false);
    yes("61 mA more: a load, NOT absorbed", d.v == Verdict::Load && std::fabs(d.gateA - 0.060f) < 1e-6f);
    d = judge(-2000 - 0.250 / kApc, 10.0f, s, c, kApc, false);
    yes("250 mA more, 10 degC from the stamp, tempco unknown: could be drift (gate 260 mA), absorbed", d.v == Verdict::Store);
    s.tcCountsPerC = 77.0f; s.tcTrusted = true;
    d = judge(-2000 - 770 - 0.250 / kApc, 10.0f, s, c, kApc, false);
    yes("...with the tempco known: a load (gate 110 mA)", d.v == Verdict::Load && std::fabs(d.gateA - 0.110f) < 1e-5f);
    d = judge(-2000 - 770, 10.0f, s, c, kApc, false);
    yes("the reading the tempco predicts: kept, nothing written", d.v == Verdict::Keep && std::fabs(d.residualA) < 0.001f);
    d = judge(-2000 - 770, 10.0f, s, c, kApc, true);
    yes("...unless a new tempco is due: written together", d.v == Verdict::Store);
    d = judge(-2000 + 0.700 / kApc, 20.0f, s, c, kApc, false);
    yes("700 mA HIGHER than the zero (a load at the first zero has gone): taken", d.v == Verdict::Store && d.residualA > 0.69f);
    s.zeroCounts = -3900; s.zeroTempC = -8.0f; s.tcCountsPerC = 0; s.tcTrusted = false;
    d = judge(-4100, -10.0f, s, c, kApc, false);
    yes("past the band by a small step from a standing zero (deep cold): stored, marked", d.v == Verdict::Store && d.beyondBand && d.zeroCounts == -4100);
    s.zeroCounts = 3900; s.zeroTempC = 20.0f;
    d = judge(3900 + 0.200 / kApc, 20.0f, s, c, kApc, false);
    yes("past the band by a jump: refused", d.v == Verdict::Band);
    Config dr; dr.drawA = 0.040f;
    d = judge(-3272, 0.0f, none, dr, kApc, false);
    yes("a 40 mA standing draw typed in: the zero sits 40 mA above the rest reading", d.v == Verdict::Store && d.zeroCounts == -3272 + (int32_t)std::lround(0.040 / kApc));
    s.zeroed = true; s.zeroCounts = -2000; s.zeroTempC = N; s.tcCountsPerC = 0;
    yes("a standing zero with no temperature stamp: the band decides, as if never zeroed", judge(-2500, 20.0f, s, c, kApc, false).v == Verdict::Store);
    yes("only a set or a confirmed zero means the car was at rest", atRest(Verdict::Store) && atRest(Verdict::Keep) && !atRest(Verdict::Load) && !atRest(Verdict::Band) && !atRest(Verdict::None));
  }

  std::puts("\n-- the count at known rest (soc::Tracker::replaceRestCharge) -------------------------------------------");
  {
    soc::Tracker t; t.setCapacity(625.0f, 50.0f); t.setSoc(80.0f);
    // Six hours of a phantom -250 mA: -1.5 Ah of a 50 Ah battery is -3 points.
    for (int k = 0; k < 360; ++k) { for (int s = 0; s < 60; ++s) t.sample(-0.25f, 25.0f, 1.0f); t.closeWindow(); }
    yes("six hours of a phantom 250 mA cost 3 points", std::fabs(t.soc() - 77.0f) < 0.05f);
    const float back = t.replaceRestCharge(0.0, -0.25 * 21600.0, 0.0, 25.0f);
    yes("...taken back: 80 again", std::fabs(back - 3.0f) < 0.05f && std::fabs(t.soc() - 80.0f) < 0.05f);
    t.replaceRestCharge(0.0, 0.0, -0.040 * 21600.0, 25.0f);
    yes("a 40 mA standing draw for six hours is counted instead: 0.48 points", std::fabs(t.soc() - 79.52f) < 0.02f);
    soc::Tracker u; u.setCapacity(625.0f, 50.0f);
    yes("unanchored: nothing was counted, nothing is taken back", u.replaceRestCharge(0.0, -5400.0, 0.0, 25.0f) == 0.0f);
    yes("NaN in: nothing", t.replaceRestCharge(N, 0.0, 0.0, 25.0f) == 0.0f);
    const double parkBefore = t.parkRestAs();
    t.replaceRestCharge(0.0, -100.0, 0.0, 25.0f);
    yes("the park sums are what the shunt read: not touched", t.parkRestAs() == parkBefore);
  }

  std::puts("\n-- 733a, never zeroed: three weeks of one drive a day ----------------------------------------------");
  {
    g_rng = 1;
    Sim s; Car car;
    // The first evening: drive, then park. Known rest is six hours of calm, agreeing windows.
    car.day(s, nullptr, 30, 5.9);
    yes("5.9 h into the first park: nothing stored yet", s.stores == 0 && !s.st.zeroed);
    for (int k = 0; k < 3 * 3600; ++k) { car.T += (10.0 - car.T) / 2400.0; s.step(-0.040, car.T, 12.6, false, 0.003 * gauss()); }
    yes("...by 8.9 h: the first zero", s.stores >= 1 && s.st.zeroed);
    const double r0 = s.reading(-0.040, car.T);
    yes("the rest reading is now 0 +/- 5 mA (it was about -400 mA)", std::fabs(r0) < 0.005);
    std::printf("    first zero %d counts at %.1f degC; the rest reading went from %.0f mA to %.1f mA\n", (int)s.st.zeroCounts, s.st.zeroTempC,
                (-0.040 + s.offA + s.tcA * car.T) * 1000.0, r0 * 1000.0);
    for (int d = 0; d < 20; ++d) car.day(s, nullptr);
    yes("after three weeks the tempco is fitted and applied", s.tcSets >= 1 && s.st.tcTrusted);
    yes("...within 10 % of the board's 76.9 counts/degC", std::fabs(s.st.tcCountsPerC - 76.9f) < 7.7f);
    std::printf("    tempco applied: %.1f counts/degC (%.2f mA/degC), fit n %.0f, Sxx %.0f, se %.1f; zero written %d times in 21 days\n",
                s.st.tcCountsPerC, s.st.tcCountsPerC * kApc * 1000.0, s.az.fit().state().n, s.az.fit().state().sxx, s.az.fit().stdErr(), s.stores);
    yes("no load was ever called on a healthy car", s.loads == 0 && s.bands == 0);
    yes("flash: under 12 zero writes a day", s.stores < 21 * 12);
    // Straight after a drive the bay is at 50-60 degC: this is where a zero alone is wrong.
    const double hot = s.reading(-0.040, 55.0), hotNoTc = (-0.040 + s.offA + s.tcA * 55.0) - (s.offA + s.tcA * s.st.zeroTempC) + 0.040;
    yes("at 55 degC after a drive the reading is within 60 mA of the truth", std::fabs(hot + 0.040) < 0.060);
    std::printf("    at 55 degC: reads %.0f mA for a true -40 mA (a zero with no tempco would read about %+.0f mA)\n", hot * 1000.0, (hotNoTc - 0.040) * 1000.0);
  }

  std::puts("\n-- what it does to the count: 14 days with no anchor -------------------------------------------------");
  {
    // The same car three ways, against a count fed the TRUE current. The drive puts
    // back what a 40 mA standing draw takes, so the true SOC stays near 80 % and
    // nothing here runs into 0 or 100. 50 Ah, as 733a's battery.
    auto run4 = [](bool enabled, float drawA, double ambient, double* errPts) {
      g_rng = 3;
      Sim s, ref; Car car;
      car.driveA = 2.2; car.ambientMean = ambient; car.T = ambient;
      s.cfg.drawA = drawA; s.apply = enabled;
      ref.offA = 0.0; ref.tcA = 0.0; ref.apply = false;      // a perfect sensor, nothing to correct
      for (int d = 0; d < 4; ++d) car.day(s, &ref);
      *errPts = s.soc.soc() - ref.soc.soc();
      return ref.soc.soc();
    };
    double off = 0, on0 = 0, on40 = 0, offC = 0, on0C = 0, on40C = 0;
    const double truth = run4(false, 0.0f, 30.0, &off);
    run4(true, 0.0f, 30.0, &on0);
    run4(true, 0.040f, 30.0, &on40);
    run4(false, 0.0f, 10.0, &offC);
    run4(true, 0.0f, 10.0, &on0C);
    run4(true, 0.040f, 10.0, &on40C);
    std::printf("    count error after 4 days with no anchor, points of SOC (true SOC %.0f %%):\n", truth);
    std::printf("      bay near 30 degC at rest: no auto zero %+.1f | auto zero, draw unknown %+.1f | auto zero, draw 40 mA typed in %+.1f\n", off, on0, on40);
    std::printf("      bay near 10 degC at rest: no auto zero %+.1f | auto zero, draw unknown %+.1f | auto zero, draw 40 mA typed in %+.1f\n", offC, on0C, on40C);
    yes("the true SOC stayed between 70 and 90 %", truth > 70.0 && truth < 90.0);
    yes("without it, 4 warm days cost more than 15 points (the review measured up to 19.6 in 1-4 days)", off < -15.0);
    yes("...and 4 cold days more than 50", offC < -50.0);
    yes("with it, and the standing draw typed in: within 1.5 points, warm and cold", std::fabs(on40) < 1.5 && std::fabs(on40C) < 1.5);
    yes("with it, draw unknown: HIGH by the 40 mA it cannot see, 7.5 points in 4 days", on0 > 5.5 && on0 < 9.5 && on0C > 5.5 && on0C < 9.5);
  }

  std::puts("\n-- a new drain, and one that was there at the start -------------------------------------------------");
  {
    g_rng = 5;
    Sim s; Car car;
    for (int d = 0; d < 12; ++d) car.day(s, nullptr);
    const int loadsBefore = s.loads;
    car.extraA = 0.200;                                   // something starts drawing 200 mA when parked
    for (int d = 0; d < 6; ++d) car.day(s, nullptr);
    yes("a 200 mA drain that starts on day 12 is called a load", loadsBefore == 0 && s.loads > 0 && s.last == Verdict::Load);
    const double rd = s.reading(-0.240, car.T);
    yes("...and after six days of it the reading still shows it (within 30 mA)", std::fabs(rd + 0.200) < 0.030);
    std::printf("    the reading at rest: %.0f mA; last residual %.0f mA\n", rd * 1000.0, s.lastResidual * 1000.0);
    car.extraA = 0.0;
    for (int d = 0; d < 2; ++d) car.day(s, nullptr);
    yes("the drain is fixed: back to rest, no load", s.last == Verdict::Keep || s.last == Verdict::Store);
    yes("...and the reading is back at 0 +/- 15 mA", std::fabs(s.reading(-0.040, car.T)) < 0.015);

    // A dome light on through the first-ever zero, at a temperature where it happens to fit the band.
    Sim t; t.offA = 0.10; t.tcA = 0.0;
    t.quiet(7.0, -0.50, 20.0);
    yes("0.5 A on at the very first zero, and inside the band: it IS taken for zero (the limit, stated)", t.stores >= 1 && std::fabs(t.reading(-0.50, 20.0)) < 0.005);
    t.quiet(7.0, -0.04, 20.0);
    yes("...and when the light goes off the zero comes back up by itself", std::fabs(t.reading(-0.04, 20.0)) < 0.005);
    Sim u; u.offA = -0.30; u.tcA = 0.0;
    u.quiet(8.0, -0.70, 20.0);
    yes("a dome light on a never-zeroed board whose offset does not hide it: refused, nothing stored", u.stores == 0 && u.bands > 0 && !u.st.zeroed);
  }

  std::puts("\n-- cold, and a board that was zeroed by hand --------------------------------------------------------");
  {
    Sim s; s.cfg.tempco = false;                          // 733a parked through a cold week, no tempco applied
    s.quiet(8.0, -0.04, 2.0);
    yes("first zero at 2 degC (-486 mA: inside the band)", s.stores >= 1 && s.st.zeroed);
    for (int k = 0; k < 17; ++k) s.quiet(1.0, -0.04, 2.0 - k);    // one degree an hour, down to -15 degC
    yes("then down to -15 degC, where the offset passes the band: followed by small steps", s.loads == 0 && s.bands == 0 && std::fabs(s.reading(-0.04, -15.0)) < 0.015);
    yes("...the stored zero is past 4000 counts", zeroguard::magnitude(s.st.zeroCounts) > zeroguard::kMaxPlausibleZeroCounts);
    Sim s2; s2.quiet(8.0, -0.04, 2.0);
    for (int k = 0; k < 17; ++k) s2.quiet(1.0, -0.04, 2.0 - k);
    yes("with the tempco fitted on the way down, the stored zero stays inside the band and the reading still follows",
        s2.tcSets >= 1 && s2.loads == 0 && std::fabs(s2.reading(-0.04, -15.0)) < 0.015);

    Sim m; m.offA = -0.20; m.tcA = 0.0;                   // zeroed by hand, cable off, at 20 degC
    m.st.zeroed = true; m.st.zeroCounts = (int32_t)std::lround(-0.20 / kApc); m.st.zeroTempC = 20.0f;
    m.quiet(7.0, -0.035, 20.0);
    yes("a hand zero, then a 35 mA standing draw: inside the gate, so absorbed (type the draw in to keep it)", m.stores >= 1 && std::fabs(m.reading(-0.035, 20.0)) < 0.005);
    Sim m2; m2.offA = -0.20; m2.tcA = 0.0; m2.cfg.drawA = 0.035f;
    m2.st.zeroed = true; m2.st.zeroCounts = (int32_t)std::lround(-0.20 / kApc); m2.st.zeroTempC = 20.0f;
    m2.quiet(7.0, -0.035, 20.0);
    yes("...with `zero auto draw 35`: the reading at rest stays -35 mA", std::fabs(m2.reading(-0.035, 20.0) + 0.035) < 0.005);
    Sim m3; m3.offA = -0.20; m3.tcA = 0.0;
    m3.st.zeroed = true; m3.st.zeroCounts = (int32_t)std::lround(-0.20 / kApc); m3.st.zeroTempC = 20.0f;
    m3.quiet(7.0, -0.300, 20.0);
    yes("a hand zero, then 300 mA at rest: a load, the hand zero stands", m3.stores == 0 && m3.loads > 0 && std::fabs(m3.reading(-0.300, 20.0) + 0.300) < 0.005);
  }

  std::puts("\n-- what must never be taken for rest ----------------------------------------------------------------");
  {
    Sim s;
    for (int k = 0; k < 8 * 3600; ++k) s.step(6.0, 40.0, 14.1, true);
    yes("eight hours of driving: no window is calm, nothing stored", s.events == 0 && s.stores == 0);
    Sim c2;
    for (int k = 0; k < 8 * 3600; ++k) c2.step(0.5, 20.0, 13.4, false);
    yes("eight hours on a charger at 13.4 V, steady 0.5 A: not rest", c2.events == 0 && c2.stores == 0);
    Sim d;
    for (int h = 0; h < 12; ++h) { d.quiet(5.5, -0.04, 15.0); for (int k = 0; k < 120; ++k) d.step(-3.0, 15.0, 12.3, false); }
    yes("a door opened every 5.5 hours for three days: never six hours, nothing stored", d.stores == 0 && d.events == 0);
    Sim n;
    for (int k = 0; k < 8 * 3600; ++k) n.step(-0.04, N, 12.6, false);
    yes("no board temperature for eight hours: nothing stored", n.stores == 0 && n.events == 0);
    Sim u;
    for (int k = 0; k < 8 * 3600; ++k) u.step(-0.04, 20.0, 12.6, false, 0.0, false);
    yes("no usable reading for eight hours: nothing stored", u.stores == 0 && u.events == 0);
    Sim o; o.cfg.tempco = false; Car car; g_rng = 9;
    for (int dd = 0; dd < 21; ++dd) car.day(o, nullptr);
    yes("`zero auto tempco off`: the zero still follows, the tempco is fitted and never applied", o.stores > 0 && o.tcSets == 0 && o.st.tcCountsPerC == 0.0f && o.az.fit().trusted());
  }

  std::puts("\n-- the wire: Config byte 28 bits 6-7, byte 30 bits 3-4 ------------------------------------------------");
  {
    wire::ConfigInputs in = {};
    in.itcReported = true; in.hasZero = true; in.zeroTempC = 20.0f;
    uint8_t a[wire::SIZE_CONFIG], b[wire::SIZE_CONFIG];
    wire::packConfig(in, a);
    in.zeroAuto = true; in.itcAuto = true; in.autoZeroOn = true; in.restLoad = true;
    wire::packConfig(in, b);
    yes("ZERO_AUTO 0x40 and ITC_AUTO 0x80 in byte 28", (a[28] & 0xC0) == 0 && (b[28] & 0xC0) == 0xC0 && (a[28] & 0x3F) == (b[28] & 0x3F));
    yes("AUTO_ZERO_ON 0x08 and REST_LOAD 0x10 in byte 30", (a[30] & 0x18) == 0 && (b[30] & 0x18) == 0x18 && (a[30] & 0xE7) == (b[30] & 0xE7));
    bool same = true; for (size_t i = 0; i < wire::SIZE_CONFIG - 2; ++i) if (i != 28 && i != 30) same = same && a[i] == b[i];
    yes("...and no other byte moves", same);
    in.itcReported = false; wire::packConfig(in, b);
    yes("a frame that does not report provenance carries none of them", (b[28] & 0xC0) == 0 && (b[30] & 0x18) == 0);
  }

  std::puts("\n-- wiring (source text) ---------------------------------------------------------------------------------");
  {
    const std::string hdr = readAll("src/AutoZero.h"), cal = readAll("src/Calib.cpp"), zs = readAll("src/ZeroStore.cpp"),
                      mainc = readAll("src/main.cpp"), con = readAll("src/Console.cpp"), ble = readAll("lib/Ble/src/Ble.cpp"),
                      rc = readAll("lib/Ble/src/RemoteConsole.h"), sh = readAll("scripts/run_host_tests.sh");
    yes("the sources are readable", !hdr.empty() && !cal.empty() && !zs.empty() && !mainc.empty() && !con.empty() && !ble.empty() && !rc.empty() && !sh.empty());
    yes("AutoZero.h never looks at the classifier: a wrong zero cannot hide the rest that corrects it", !has(hdr, "#include \"CarState.h\"") && !has(hdr, "car::"));
    yes("AutoZero.h is in the gnu++11 header check", has(sh, "src/AutoZero.h"));
    const size_t at = cal.find("bool CalibClass::setCurrentZeroAuto(");
    const std::string fn = at == std::string::npos ? std::string() : cal.substr(at, cal.find("\n}\n", at) - at);
    yes("Calib::setCurrentZeroAuto exists", !fn.empty());
    yes("...refuses past the 2 A ceiling, and outside the band unless told it was reached by small steps",
        has(fn, "zeroguard::kForceCeilingCounts") && has(fn, "zeroguard::kMaxPlausibleZeroCounts") && has(fn, "beyondBand"));
    yes("...never stores without a temperature", has(fn, "zerotemp::usable(tempC)") && before(fn, "zerotemp::usable(tempC)", "i_zero_   = counts;"));
    yes("...marks it automatic, not forced, and dates it before save()", has(fn, "calpol::onAutoZero(prov_, stampNow());") && before(fn, "calpol::onAutoZero(prov_, stampNow());", "save()"));
    yes("a zero by hand clears ZERO_AUTO (calpol::onZeroStored)", has(readAll("src/CalibPolicy.h"), "p.zeroAuto = false;"));
    yes("main.cpp: zerostore::begin() in setup, zerostore::poll() after the count's sample()",
        has(mainc, "zerostore::begin();") && before(mainc, "if (pc.integrate) g_soc.sample(pc.amps, g_temp_c, pc.dt);", "zerostore::poll("));
    yes("Console: `zero auto ...` goes to zerostore::console before any zero is taken",
        before(con, "zerostore::console(", "AdcSense.zeroCurrent(256, force ? calpol::ZeroMode::Force : calpol::ZeroMode::Strict);"));
    yes("ZeroStore.cpp: no NVS write while the flash is held", has(zs, "Store.flashHeld()"));
    yes("ZeroStore.cpp: the hand zero is kept before the first automatic one replaces it",
        before(zs, "if (Calib.hasZero() && !Calib.zeroAuto()) saveManual();", "Calib.setCurrentZeroAuto("));
    yes("ZeroStore.cpp: a held flash stops the zero being written, not the count being corrected",
        before(zs, "if (v == Verdict::Store && !Store.flashHeld()) {", "if (a.retract)"));
    yes("ZeroStore.cpp: the count is told when known rest is confirmed", has(zs, "replaceRestCharge("));
    yes("Ble.cpp reports the four bits", has(ble, "in.zeroAuto") && has(ble, "in.itcAuto") && has(ble, "in.autoZeroOn") && has(ble, "in.restLoad"));
    yes("`zero force` is still console-only, and `zero auto` is not a way round it", has(rc, "\"zero force\"") && !has(zs, "ZeroMode::Force") && !has(zs, "zeroCurrent("));
  }

  std::printf("\n%s\n", fails ? "AUTOZERO VECTORS: FAIL" : "AUTOZERO VECTORS: PASS");
  return fails ? 1 : 0;
}
