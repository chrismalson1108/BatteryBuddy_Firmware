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
//
// ⚠️ EVERY SCENARIO RUNS TWICE: with the current scale NEGATIVE, as on every
// board built so far (AdcSense.cpp kCurrentSign = -1: the sense leads are the
// other way round, so a load RAISES the raw counts), and with it positive, as
// a board with the leads the right way round would have it. 0.49.0 was first
// written and tested with a positive scale only, and its glue refused a
// negative one: it could not have taken a single zero on a board (review, 0.50.0).

#include "../src/AutoZero.h"
#include "../src/CalibPolicy.h"
#include "../src/Soc.h"
#include "../lib/Ble/src/BleWire.h"
#include <cmath>
#include <cstddef>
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

static const float kApcSize = 143.05e-6f;   // amps per count: 1.2 V / 2^23, gain 10, 100 uOhm
static float kApc = kApcSize;               // signed: set for each of the two runs (scenarios())
static const float N = NAN;
/** Raw counts written for a positive scale: with a negative one the same reading is the other side of 0. */
static double K(double counts) { return kApc > 0.0f ? counts : -counts; }
/** Amps as raw counts on this run's scale. */
static double A(double amps) { return amps / kApc; }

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
  int stores = 0, keeps = 0, loads = 0, bands = 0, chargings = 0, events = 0, tcSets = 0;
  Verdict last = Verdict::None;
  float lastResidual = 0.0f;
  bool apply = true;
  double lost = 0.0;       // soc.clampLostPts() at the last pass, as ZeroStore keeps it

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
    p.usable = usable; p.active = active; p.countedAs = rd; p.countedS = 1.0f;
    p.clampedPts = soc.clampLostPts() - lost; lost = soc.clampLostPts();
    const Action a = az.pass(p, ms, st, cfg, kApc);
    if (!a.event) return;
    ++events;
    last = a.decision.v; lastResidual = a.decision.residualA;
    if (a.decision.v == Verdict::Store) ++stores;
    if (a.decision.v == Verdict::Keep) ++keeps;
    if (a.decision.v == Verdict::Load) ++loads;
    if (a.decision.v == Verdict::Band) ++bands;
    if (a.decision.v == Verdict::Charging) ++chargings;
    if (!apply) return;
    if (a.decision.v == Verdict::Store) {
      if (a.setTc) { st.tcCountsPerC = a.tc; st.tcTrusted = true; ++tcSets; }
      st.zeroed = true; st.zeroCounts = a.decision.zeroCounts; st.zeroTempC = a.tempC;
      st.drawA = cfg.drawA;                    // ZeroStore keeps the draw an automatic zero was stored with
    }
    if (a.retract) soc.replaceRestCharge(a.chgAs, a.dsgAs, -(double)cfg.drawA * a.seconds, a.tempC, a.clampedPts);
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

/** Every rule, on a scale of one sign. kApc is set by the caller. */
static void scenarios(const char* which) {
  std::printf("\n================ %s: %.2f uA per count ================\n", which, kApc * 1e6);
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
        p.countedAs = k % 2 ? 0.01 : -0.03; p.countedS = 1.0f;
        if (k >= 100 && k < 100 + 10 * spikeBins) p.countedAs -= 0.2;      // the wake-up is real current: the count saw it
        const Window w = b.pass(p, 1000u + 1000u * (uint32_t)k, kApc);
        if (w.closed) out = w;
      }
      return out;
    };
    Window w = run(-1000, -1000, 12.60, 12.58, 21.0f, false, 1, 0);
    yes("steady: calm, the median, the mean temperature", w.closed && w.calm == Calm::Yes && std::fabs(w.counts + 1000) < 0.5 && std::fabs(w.tempC - 21.0f) < 0.01f);
    // RE-PINNED (third review, 0.50.0): this used to pin "in and out apart", 3 As in and 9 As out - everything the
    // count integrated, which is what was then taken back. Only the BASELINE is owed: the median of the bins' mean
    // counted current (here -0.01 A, every bin alike) over the seconds counted.
    yes("...600 s measured and counted, and the count's baseline: -0.01 A for 600 s is 6 As out, none in",
        std::fabs(w.seconds - 600.0f) < 1.0f && std::fabs(w.countedS - 600.0f) < 1.0f && w.chgAs == 0.0 && std::fabs(w.dsgAs + 6.0) < 0.05);
    w = run(-1000, -1000, 12.60, 12.58, 21.0f, false, 1, 4);
    yes("0.2 A wake-ups in 4 of the 60 bins: still calm, and the median does not move", w.calm == Calm::Yes && std::fabs(w.counts + 1000) < 0.5);
    yes("...and the 8 As those wake-ups drew are NOT in the baseline: still 6 As out, so they stay counted", std::fabs(w.dsgAs + 6.0) < 0.05);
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
      w.seconds = 600.0f; w.countedS = 600.0f; w.chgAs = 1.0; w.dsgAs = -4.0; w.clampedPts = 0.25;
      return w;
    };
    Run r; RestEvent e = noEvent();
    for (int k = 0; k < 35; ++k) e = r.add(win(-1000, 20.0f), kApc);
    yes("35 windows: not known rest yet", !e.rest && e.windows == 35 && !r.resting());
    e = r.add(win(-1000, 20.0f), kApc);
    yes("the 36th: known rest, and the whole six hours are owed back", e.rest && e.windows == 36 && std::fabs(e.chgAs - 36.0) < 1e-9 && std::fabs(e.dsgAs + 144.0) < 1e-9 && std::fabs(e.seconds - 21600.0f) < 1.0f);
    e = r.add(win(-1000, 20.0f), kApc);
    yes("the 37th: one window owed", e.rest && std::fabs(e.dsgAs + 4.0) < 1e-9 && std::fabs(e.seconds - 600.0f) < 0.1f && std::fabs(e.clampedPts - 0.25) < 1e-9);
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
    const float V = 12.6f;                                // a battery at rest
    Standing none; none.zeroed = false; none.zeroCounts = 0; none.zeroTempC = N; none.tcCountsPerC = 0; none.tcTrusted = false;
    Decision d = judge(K(-3272), 0.0f, V, none, c, kApc, false);
    yes("never zeroed, -468 mA at rest: stored (733a at 0 degC)", d.v == Verdict::Store && d.zeroCounts == (int32_t)K(-3272) && !d.beyondBand);
    d = judge(K(-4390), -15.0f, V, none, c, kApc, false);
    yes("never zeroed, -628 mA: outside the offset band, refused", d.v == Verdict::Band);
    d = judge(K(-15000), 20.0f, V, none, c, kApc, false);
    yes("over 2 A: refused whatever came before", d.v == Verdict::Ceiling);
    yes("no temperature, or one no car reaches: nothing stored",
        judge(K(-1000), N, V, none, c, kApc, false).v == Verdict::NoTemp && judge(K(-1000), 140.0f, V, none, c, kApc, false).v == Verdict::NoTemp);
    yes("a scale of 0, or one that is not a number: nothing stored",
        judge(K(-1000), 20.0f, V, none, c, 0.0f, false).v == Verdict::NoTemp && judge(K(-1000), 20.0f, V, none, c, N, false).v == Verdict::NoTemp);
    Standing s; s.zeroed = true; s.zeroCounts = (int32_t)K(-2000); s.zeroTempC = 20.0f; s.tcCountsPerC = 0; s.tcTrusted = false;
    d = judge(K(-2000) + A(-0.059), 20.0f, V, s, c, kApc, false);
    yes("59 mA more discharge than the zero: absorbed", d.v == Verdict::Store && std::fabs(d.residualA + 0.059f) < 0.001f);
    d = judge(K(-2000) + A(-0.061), 20.0f, V, s, c, kApc, false);
    yes("61 mA more: a load, NOT absorbed", d.v == Verdict::Load && std::fabs(d.gateA - 0.060f) < 1e-6f);
    d = judge(K(-2000) + A(-0.250), 10.0f, V, s, c, kApc, false);
    yes("250 mA more, 10 degC from the stamp, tempco unknown: could be drift (gate 260 mA), absorbed", d.v == Verdict::Store);
    s.tcCountsPerC = (float)K(77.0); s.tcTrusted = true;
    d = judge(K(-2000 - 770) + A(-0.250), 10.0f, V, s, c, kApc, false);
    yes("...with the tempco known: a load (gate 110 mA)", d.v == Verdict::Load && std::fabs(d.gateA - 0.110f) < 1e-5f);
    d = judge(K(-2000 - 770), 10.0f, V, s, c, kApc, false);
    yes("the reading the tempco predicts: kept, nothing written", d.v == Verdict::Keep && std::fabs(d.residualA) < 0.001f);
    d = judge(K(-2000 - 770), 10.0f, V, s, c, kApc, true);
    yes("...unless a new tempco is due: written together", d.v == Verdict::Store);
    d = judge(K(-2000) + A(0.700), 20.0f, V, s, c, kApc, false);
    yes("700 mA HIGHER than the zero (a load at the first zero has gone): taken", d.v == Verdict::Store && d.residualA > 0.69f);
    s.zeroCounts = (int32_t)K(-3900); s.zeroTempC = -8.0f; s.tcCountsPerC = 0; s.tcTrusted = false;
    d = judge(K(-4100), -10.0f, V, s, c, kApc, false);
    yes("past the band by a small step from a standing zero (deep cold): stored, marked", d.v == Verdict::Store && d.beyondBand && d.zeroCounts == (int32_t)K(-4100));
    s.zeroCounts = (int32_t)K(3900); s.zeroTempC = 20.0f;
    d = judge(K(3900) + A(0.200), 20.0f, V, s, c, kApc, false);
    yes("past the band by a jump: refused", d.v == Verdict::Band);
    Config dr; dr.drawA = 0.040f;
    d = judge(K(-3272), 0.0f, V, none, dr, kApc, false);
    yes("a 40 mA standing draw typed in: the zero is where the rest reads -40 mA", d.v == Verdict::Store && d.zeroCounts == (int32_t)std::lround(K(-3272) + A(0.040)));
    s.zeroed = true; s.zeroCounts = (int32_t)K(-2000); s.zeroTempC = N; s.tcCountsPerC = 0;
    yes("a standing zero with no temperature stamp: the band decides, as if never zeroed", judge(K(-2500), 20.0f, V, s, c, kApc, false).v == Verdict::Store);
    // Sixth review: that rule is kept, knowing what it costs - the reviewer's case, a hand zero at 1500 counts
    // and a 300 mA drain at the first known rest, is taken for zero. So the board says it when it happens.
    {
      Standing hand = s; hand.zeroCounts = (int32_t)K(1500);
      const Decision dz = judge(K(1500) + A(-0.300), 20.0f, V, hand, c, kApc, false);
      yes("...so a 300 mA drain at the first known rest replaces an unstamped hand zero (a stamped one calls it a load)",
          dz.v == Verdict::Store && (hand.zeroTempC = 20.0f, judge(K(1500) + A(-0.300), 20.0f, V, hand, c, kApc, false).v == Verdict::Load));
      const std::string zs2 = readAll("src/ZeroStore.cpp");
      yes("ZeroStore keeps the hand zero first and logs that an unstamped one was replaced, not followed",
          before(zs2, "if (Calib.hasZero() && !Calib.zeroAuto()) saveManual();", "Calib.setCurrentZeroAuto(a.decision.zeroCounts, a.tempC, a.decision.beyondBand)")
          && before(zs2, "const bool unstamped = Calib.hasZero() && !Calib.zeroAuto() && !isfinite(Calib.currentZeroTempC());", "if (Calib.hasZero() && !Calib.zeroAuto()) saveManual();")
          && has(zs2, "REPLACED as if never zeroed, not followed"));
    }
    yes("only a set or a confirmed zero means the car was at rest",
        atRest(Verdict::Store) && atRest(Verdict::Keep) && !atRest(Verdict::Load) && !atRest(Verdict::Band) && !atRest(Verdict::None) && !atRest(Verdict::Charging));

    // A charger (review, 0.50.0). "A rest that reads higher is taken" holds only while
    // nothing pushes current IN; a battery held at 13.0 V or more is being charged.
    Standing h; h.zeroed = true; h.zeroCounts = (int32_t)K(-2000); h.zeroTempC = 20.0f; h.tcCountsPerC = 0; h.tcTrusted = false;
    yes("never zeroed, the battery held at 13.1 V: no first zero from it", judge(K(-3272), 20.0f, 13.1f, none, c, kApc, false).v == Verdict::Charging);
    yes("150 mA higher than the zero at 13.1 V: a charger, NOT taken", judge(K(-2000) + A(0.150), 20.0f, 13.1f, h, c, kApc, false).v == Verdict::Charging);
    yes("...the same 150 mA at a resting 12.7 V: taken, as before", judge(K(-2000) + A(0.150), 20.0f, 12.7f, h, c, kApc, false).v == Verdict::Store);
    yes("40 mA higher at 13.1 V: inside the gate, drift either way, taken", judge(K(-2000) + A(0.040), 20.0f, 13.1f, h, c, kApc, false).v == Verdict::Store);
    yes("300 mA LOWER at 13.1 V: still a load", judge(K(-2000) + A(-0.300), 20.0f, 13.1f, h, c, kApc, false).v == Verdict::Load);
    yes("held starts at exactly 13.0 V; 12.99 V is a rest",
        judge(K(-2000) + A(0.150), 20.0f, kRestCeilingV, h, c, kApc, false).v == Verdict::Charging &&
        judge(K(-2000) + A(0.150), 20.0f, 12.99f, h, c, kApc, false).v == Verdict::Store);
    yes("a voltage that is not a number counts as held: nothing is taken on it",
        judge(K(-3272), 20.0f, N, none, c, kApc, false).v == Verdict::Charging && judge(K(-2000) + A(0.150), 20.0f, N, h, c, kApc, false).v == Verdict::Charging);
    yes("the ceiling is 13.0 V, under the classifier's 13.2 V", kRestCeilingV == 13.0f && kRestCeilingV < kChargingVolts);

    // Changing the typed-in standing draw (found in the review of 0.50.0's fixes). An automatic zero holds the
    // draw it was stored with; a rest must be judged with THAT draw, or the change itself reads as current.
    const double rest = K(-3000);
    Standing z; z.zeroed = true; z.zeroTempC = 20.0f; z.tcCountsPerC = 0; z.tcTrusted = false;
    z.zeroCounts = (int32_t)std::lround(rest + A(0.440)); z.drawA = 0.440f;      // stored with 440 mA, typed for 40
    Config c40; c40.drawA = 0.040f;
    d = judge(rest, 20.0f, V, z, c40, kApc, false);
    yes("the draw corrected from 440 to 40 mA: NOT a load - the offset has not moved", d.v == Verdict::Store && std::fabs(d.residualA) < 0.001f);
    yes("...and the zero is written where the rest reads -40 mA", d.zeroCounts == (int32_t)std::lround(rest + A(0.040)));
    Standing asWritten = z; asWritten.drawA = N;
    yes("(judged against today's draw alone, as first written: 400 mA of drain that is not there, for good)",
        judge(rest, 20.0f, V, asWritten, c40, kApc, false).v == Verdict::Load);
    d = judge(rest + A(-0.200), 20.0f, V, z, c40, kApc, false);
    yes("a real 200 mA drain is still a load, whatever was typed since", d.v == Verdict::Load && std::fabs(d.residualA + 0.200f) < 0.001f);
    Config c440; c440.drawA = 0.440f;
    yes("the same draw and the same rest: kept, nothing written", judge(rest, 20.0f, V, z, c440, kApc, false).v == Verdict::Keep);
    z.zeroCounts = (int32_t)std::lround(rest + A(0.040)); z.drawA = 0.040f;
    Config c120; c120.drawA = 0.120f;
    d = judge(rest, 20.0f, V, z, c120, kApc, false);
    yes("the draw raised from 40 to 120 mA: written, and the rest then reads -120 mA", d.v == Verdict::Store && d.zeroCounts == (int32_t)std::lround(rest + A(0.120)));
    Config c42; c42.drawA = 0.042f;
    yes("a change under 5 mA is not worth a write", judge(rest, 20.0f, V, z, c42, kApc, false).v == Verdict::Keep);
    z.zeroCounts = (int32_t)K(3900); z.drawA = 0.0f;
    Config c300; c300.drawA = 0.300f;
    yes("a draw that would carry the zero out of the offset band in one jump: refused", judge(K(3900), 20.0f, V, z, c300, kApc, false).v == Verdict::Band);
    Standing byHand; byHand.zeroed = true; byHand.zeroCounts = (int32_t)K(-2000); byHand.zeroTempC = 20.0f; byHand.tcCountsPerC = 0; byHand.tcTrusted = false;
    yes("a zero by hand holds no draw: today's is used, as before", std::isnan(byHand.drawA) && zeroDrawA(byHand, c40) == 0.040f && zeroDrawA(z, c40) == 0.0f);
    Standing bad = z; bad.drawA = 0.9f;
    yes("a kept draw outside 0..0.5 A is not believed", zeroDrawA(bad, c40) == 0.040f);

    // A hand zero kept aside comes back on today's temperature offset (`cal temp` since).
    yes("a stamp kept at offset 0, restored at offset +2 degC: 2 degC higher, as the live stamp moved", rebasedStamp(25.0f, 0.0f, 2.0f) == 27.0f);
    yes("no change of offset: as it was", rebasedStamp(25.0f, 1.5f, 1.5f) == 25.0f);
    yes("no stamp stays no stamp; an offset that is not known leaves the stamp alone", std::isnan(rebasedStamp(N, 0.0f, 2.0f)) && rebasedStamp(25.0f, N, 2.0f) == 25.0f);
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

    // ⚠️ WHAT THE CLAMP THREW AWAY IS NOT OWED BACK (third review). A never-zeroed board reading +0.2 A at rest,
    // the battery anchored at 100 %: six hours of phantom charge that closeWindow() computed and the clamp dropped.
    soc::Tracker full; full.setCapacity(625.0f, 50.0f); full.setSoc(100.0f);
    for (int k = 0; k < 360; ++k) { for (int s = 0; s < 60; ++s) full.sample(0.2f, 25.0f, 1.0f); full.closeWindow(); }
    // (The seed charge gain is 0.9, so 1.2 Ah read is 1.08 Ah counted: 2.16 points of 50 Ah.)
    yes("anchored at 100 %, six hours of a phantom +0.2 A: the count stays at 100, and 2.16 points were thrown away",
        full.soc() == 100.0f && std::fabs(full.clampLostPts() - 2.16) < 0.001);
    soc::Tracker asWritten = full;
    asWritten.replaceRestCharge(0.2 * 21600.0, 0.0, 0.0, 25.0f);
    yes("(taking it all back, as first written: 97.84 % with nothing having left the battery)", std::fabs(asWritten.soc() - 97.84f) < 0.01f);
    full.replaceRestCharge(0.2 * 21600.0, 0.0, 0.0, 25.0f, full.clampLostPts());
    yes("with what the clamp dropped left out: still 100 %, to a thousandth of a point", std::fabs(full.soc() - 100.0f) < 0.001f);
    soc::Tracker draw = asWritten; draw.setSoc(100.0f);
    for (int k = 0; k < 360; ++k) { for (int s = 0; s < 60; ++s) draw.sample(0.2f, 25.0f, 1.0f); draw.closeWindow(); }
    const double lostThen = draw.clampLostPts() - asWritten.clampLostPts();
    draw.replaceRestCharge(0.2 * 21600.0, 0.0, -0.040 * 21600.0, 25.0f, lostThen);
    yes("...and a 40 mA standing draw is still counted for those six hours: 99.52 %", std::fabs(draw.soc() - 99.52f) < 0.02f);
    soc::Tracker empty; empty.setCapacity(625.0f, 50.0f); empty.setSoc(0.0f);
    for (int k = 0; k < 360; ++k) { for (int s = 0; s < 60; ++s) empty.sample(-0.4f, 25.0f, 1.0f); empty.closeWindow(); }
    yes("the same at the bottom: pinned at 0 %, 4.8 points thrown away the other way", empty.soc() == 0.0f && std::fabs(empty.clampLostPts() + 4.8) < 0.02);
    empty.replaceRestCharge(0.0, -0.4 * 21600.0, 0.0, 25.0f, empty.clampLostPts());
    yes("...and the first known rest leaves it at 0 %, not at 4.8", empty.soc() == 0.0f);
    yes("NaN for the clamp term: nothing is done", t.replaceRestCharge(0.0, -10.0, 0.0, 25.0f, (double)N) == 0.0f);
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
    yes("...within 10 % of the board's 76.9 counts/degC, with the scale's sign", std::fabs(s.st.tcCountsPerC - (float)(0.0110 / kApc)) < 7.7f);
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
    // ⚠️ A REAL LOAD INSIDE A CALM WINDOW STAYS COUNTED (third review). Calm is judged on the middle 80 % of the
    // bins, so a module that wakes for 20 s every ten minutes does not end the rest - and it draws real current.
    // Both boards below have a perfect sensor (no offset) and the 40 mA draw typed in, so the only difference
    // between them is what auto zero does to the count.
    {
      Sim az, plain;
      az.offA = 0.0; az.tcA = 0.0; az.cfg.drawA = 0.040f;
      plain.offA = 0.0; plain.tcA = 0.0; plain.apply = false;        // counts what the shunt reads, nothing taken back
      const double start = plain.soc.soc();
      for (long k = 0; k < 30L * 3600L; ++k) {
        const double a = (k % 600) < 20 ? -3.0 : -0.040;             // 3 A for 20 s in every 10 minutes: 0.1 A on average
        az.step(a, 20.0, 12.6, false);
        plain.step(a, 20.0, 12.6, false);
      }
      yes("(30 h of a module drawing 3 A for 20 s every 10 min: the rest is still known rest, no load is called)", az.events > 0 && az.loads == 0);
      yes("(what really left the battery in those 30 h: over 8 points of a 50 Ah battery)", start - plain.soc.soc() > 8.0);
      yes("auto zero leaves it in the count: within 0.3 points of the plain count", std::fabs(az.soc.soc() - plain.soc.soc()) < 0.3);
      std::printf("    30 h with a 3 A, 20 s load every 10 min: the plain count fell %.1f points, with auto zero %.1f (taking back ALL that was counted hid about 5.8 of them)\n",
                  start - plain.soc.soc(), start - az.soc.soc());
    }
    // ...and the count is not moved by charge its clamp never applied.
    {
      Sim top; top.offA = 0.20; top.tcA = 0.0;                        // never zeroed, reading +200 mA at rest
      top.soc.setSoc(100.0f);
      top.quiet(8.0, 0.0, 20.0);
      yes("never zeroed, +200 mA at rest, anchored at 100 %: the first zero is taken, and the count is still 100 %",
          top.stores >= 1 && top.soc.soc() > 99.9f);
    }
    Sim typo; typo.cfg.drawA = 0.440f;                    // 440 typed for 40
    typo.quiet(8.0, -0.04, 20.0);
    yes("`zero auto draw 440`, typed for 40: the rest reads -440 mA, as told", typo.stores >= 1 && std::fabs(typo.reading(-0.04, 20.0) + 0.440) < 0.005);
    typo.cfg.drawA = 0.040f;
    typo.quiet(8.0, -0.04, 20.0);
    yes("...corrected to 40: no load is called, and the rest reads -40 mA", typo.loads == 0 && std::fabs(typo.reading(-0.04, 20.0) + 0.040) < 0.005);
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
    // Under 13.2 V a charger's windows ARE calm: the voltage ceiling is what keeps it out (review, 0.50.0).
    Sim c3; c3.quiet(8.0, -0.04, 20.0);
    const int32_t zeroAtRest = c3.st.zeroCounts;
    yes("(a first zero from eight hours of rest, to start from)", c3.st.zeroed && c3.stores >= 1);
    const float fitBefore = c3.az.fit().state().n;
    for (int k = 0; k < 12 * 3600; ++k) c3.step(0.150, 20.0 + k / 7200.0, 13.1, false);   // 6 degC warmer by the end
    yes("a maintainer holding 13.1 V with 150 mA going in for 12 h: the zero does not move", c3.st.zeroCounts == zeroAtRest && c3.chargings > 0 && c3.loads == 0);
    // (A new run fades the older points by 3 %, so the count may only fall: 60 windows of charger would add ~60.)
    yes("...and none of its windows is a point for the tempco fit", fitBefore > 20.0f && c3.az.fit().state().n <= fitBefore);
    yes("...and the reading shows the charge (190 mA against a zero that holds the 40 mA draw, at the zero's temperature)",
        std::fabs(c3.reading(0.150, c3.st.zeroTempC) - 0.190) < 0.005);
    c3.quiet(8.0, -0.04, 20.0);
    yes("unplugged: rest reads 0 again, and no load is called", c3.loads == 0 && std::fabs(c3.reading(-0.04, 20.0)) < 0.005);
    Sim c4;
    for (int k = 0; k < 12 * 3600; ++k) c4.step(0.150, 20.0, 13.1, false);
    yes("a never-zeroed board on that maintainer: no first zero from it", !c4.st.zeroed && c4.stores == 0 && c4.chargings > 0);
    Sim c5; c5.quiet(8.0, -0.04, 20.0);
    for (int k = 0; k < 12 * 3600; ++k) c5.step(0.100, 20.0, 12.8, false);
    yes("a trickle too weak to lift the battery to 13.0 V IS taken for the zero (the limit, stated)", std::fabs(c5.reading(0.100, 20.0)) < 0.005);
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

}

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

  // As built, then as a board with the sense leads the right way round would be.
  kApc = -kApcSize; scenarios("THE BOARD AS BUILT (negative scale: a load raises the raw counts)");
  kApc = +kApcSize; scenarios("A positive scale");

  std::puts("\n-- the scale's sign, and the glue's arithmetic ---------------------------------------------------------");
  {
    yes("scaleOk: any finite scale but 0, of either sign", scaleOk(kApcSize) && scaleOk(-kApcSize) && !scaleOk(0.0f) && !scaleOk(N) && !scaleOk(INFINITY));
    // What AdcSense reports is (raw - zero) x scale; rawCounts() undoes it, whatever the sign.
    bool back = true;
    for (float apc : {kApcSize, -kApcSize})
      for (double raw : {-3272.0, 1500.0, 0.0, 4100.0})
        for (int32_t zero : {-2000, 0, 3100}) back = back && std::fabs(rawCounts(zero, (float)((raw - zero) * apc), apc) - raw) < 0.05;
    yes("rawCounts() gives the raw counts back from a reading and the zero in use, either sign", back);
    // The whole point, at the glue's own level: a parked car on the board as built.
    Sim s; kApc = -kApcSize;
    s.quiet(8.0, -0.04, 20.0);
    yes("on the board as built, eight hours of rest take a zero (0.49.0 as written took none)", s.st.zeroed && s.stores >= 1);
    yes("...and a load raises the raw counts there", s.raw(-0.5, 20.0) > s.raw(0.0, 20.0));
    kApc = kApcSize;
  }

  std::puts("\n-- the last known rest's warning, kept through a reset and a sleep (RestKept) -------------------------------");
  {
    RestKept k; std::memset(&k, 0, sizeof k);
    k.magic = kRestKeptMagic; k.load = 1; k.residualA = -0.200f; k.gateA = 0.060f; k.epoch = 1800000000u;
    yes("a kept load is believed when intact", restKeptLoad(k, true));
    yes("...not when the CRC did not match", !restKeptLoad(k, false));
    RestKept x = k; x.load = 0; yes("a kept rest that was not a load restores nothing", !restKeptLoad(x, true));
    x = k; x.residualA = N; yes("NaN in it: not believed", !restKeptLoad(x, true));
    x = k; x.residualA = 0.150f; yes("a 'load' that reads HIGHER than the zero is not one", !restKeptLoad(x, true));
    x = k; x.magic = 0; yes("a cleared record restores nothing", !restKeptLoad(x, true));
    std::memset(&x, 0xA5, sizeof x); yes("power-on noise is not believed", !restKeptLoad(x, true));
    yes("the CRC covers everything before it", kRestKeptCrcBytes == offsetof(RestKept, crc) && kRestKeptCrcBytes == 20);
    // What changes the bit: only a window that judged the car's own draw.
    yes("a load sets it, from clear or set", restLoadAfter(false, Verdict::Load) && restLoadAfter(true, Verdict::Load));
    yes("a rest at the car's usual draw clears it (zero set, or confirmed)", !restLoadAfter(true, Verdict::Store) && !restLoadAfter(true, Verdict::Keep));
    yes("a charger holding the battery up says nothing about the drain: it stays as it was",
        restLoadAfter(true, Verdict::Charging) && !restLoadAfter(false, Verdict::Charging));
    yes("...and so does a reading outside the band, over 2 A, or with no temperature",
        restLoadAfter(true, Verdict::Band) && restLoadAfter(true, Verdict::Ceiling) && restLoadAfter(true, Verdict::NoTemp) && restLoadAfter(true, Verdict::None) &&
        !restLoadAfter(false, Verdict::Band));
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
    // RE-PINNED (review, 0.50.0): it used to date the calibration too (onAutoZero(prov_, stampNow())). The app reads
    // that date as the latest the voltage gain can have changed, and on an unsynced clock it wrote 0 over a hand
    // calibration's date (CalibPolicy.h). An automatic zero or tempco now leaves the date alone.
    yes("...marks it automatic, not forced, before save(), and does NOT move the calibration date",
        has(fn, "calpol::onAutoZero(prov_);") && before(fn, "calpol::onAutoZero(prov_);", "save()") && !has(fn, "stampNow()"));
    const size_t tcAt = cal.find("bool CalibClass::setCurrentTcAuto(");
    const std::string tcFn = tcAt == std::string::npos ? std::string() : cal.substr(tcAt, cal.find("\n}\n", tcAt) - tcAt);
    yes("Calib::setCurrentTcAuto does not move it either", !tcFn.empty() && has(tcFn, "prov_.itcAuto = true;") && !has(tcFn, "stampNow()") && !has(tcFn, "onTrim"));
    {
      calpol::Provenance pr; pr.calAt = 1790000000u; pr.zeroForced = true;
      calpol::onAutoZero(pr);
      yes("calpol::onAutoZero: ZERO_AUTO set, ZERO_FORCED cleared, the date as it was", pr.zeroAuto && !pr.zeroForced && pr.calAt == 1790000000u);
      calpol::onZeroStored(pr, zeroguard::Verdict::Accept, 1790000600u);
      yes("...and a zero by hand after it dates the calibration and clears ZERO_AUTO", !pr.zeroAuto && pr.calAt == 1790000600u);
    }
    yes("a zero by hand clears ZERO_AUTO (calpol::onZeroStored)", has(readAll("src/CalibPolicy.h"), "p.zeroAuto = false;"));
    yes("main.cpp: zerostore::begin() in setup, zerostore::poll() after the count's sample()",
        has(mainc, "zerostore::begin();") && before(mainc, "if (pc.integrate) g_soc.sample(pc.amps, g_temp_c, pc.dt);", "zerostore::poll("));
    yes("Console: `zero auto ...` goes to zerostore::console before any zero is taken",
        before(con, "zerostore::console(", "AdcSense.zeroCurrent(256, force ? calpol::ZeroMode::Force : calpol::ZeroMode::Strict);"));
    yes("ZeroStore.cpp: no NVS write while the flash is held", has(zs, "Store.flashHeld()"));
    yes("ZeroStore.cpp takes a scale of either sign: scaleOk(), never a test for a positive one",
        has(zs, "scaleOk(apc)") && !has(zs, "apc > 0.0f") && !has(hdr, "ampsPerCount > 0.0f"));
    yes("ZeroStore.cpp turns the reading back into raw counts with rawCounts()", has(zs, "p.counts = rawCounts(AdcSense.effectiveZeroCounts(), in.amps, apc);"));
    yes("AutoZero.h: sizes use the scale's magnitude", has(hdr, "w.spreadCounts * fabsf(ampsPerCount) > kMaxSpreadA") && has(hdr, "fabs(w.counts - counts) * fabsf(ampsPerCount)"));
    yes("AutoZero.h: the window's voltage reaches the decision", has(hdr, "a.decision = judge(e.counts, e.tempC, e.volts, s, c, ampsPerCount, wantTc);"));
    yes("ZeroStore.cpp keeps the last known rest's verdict in RTC memory, and takes it back at boot",
        has(zs, "RTC_NOINIT_ATTR RestKept g_rest_kept;") && has(zs, "keepRest(restLoad_, a.decision.residualA, a.decision.gateA, lastEpoch_);") &&
        has(zs, "restKeptLoad(k, k.crc == restKeptCrc(k))"));
    yes("...decided by restLoadAfter(), and written only when a window judged the car's own draw",
        has(zs, "restLoad_ = restLoadAfter(restLoad_, v);") && before(zs, "if (v == Verdict::Load || atRest(v)) {", "keepRest(restLoad_,"));
    yes("...and drops it when auto zero is switched off", has(zs, "g_rest_kept.magic = 0;"));
    yes("ZeroStore.cpp records the draw an automatic zero is stored with, after Calib has taken the zero",
        before(zs, "if (Calib.setCurrentZeroAuto(a.decision.zeroCounts, a.tempC, a.decision.beyondBand)) {", "prefs.putFloat(kZd, cfg_.drawA)"));
    yes("...and hands it to the rules for an automatic zero only", has(zs, "s.drawA = Calib.zeroAuto() ? zeroDrawA_ : NAN;"));
    yes("ZeroStore.cpp keeps the temperature offset beside the hand zero's stamp, and rebases the stamp on restore",
        has(zs, "prefs.putFloat(kMzO,  Calib.tempOffsetC());") && has(zs, "rebasedStamp(prefs.getFloat(kMzT, NAN)"));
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
