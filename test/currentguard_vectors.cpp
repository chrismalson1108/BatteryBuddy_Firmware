// The current plausibility guard (src/CurrentGuard.h, 0.34.0, plan B4.7 SOC-2), on the rules, on real
// crank waveforms, through the tracker, and over a synthetic sweep of batteries, shunts and loads.
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/currentguard_vectors.cpp -o /tmp/cgd && /tmp/cgd
//   (run from the repository root: it reads test/fixtures/crank_*.csv)
//
// LABELS. The real-waveform checks are IN-SAMPLE REGRESSION PINS: the rules were written knowing the
// 2026-10-18 ground test, and the five records are 733a #79 (the first rail record), #75 and #1 (genuine
// starts, 0.31.2 and 0.23.0) and the Falcon 7402 #4 and #9 (the other board, firmware <= 0.22). They pin that
// the guard refuses the rail and nothing a real start or charge produced; they are not accuracy evidence.
// The synthetic sweep is a property check over batteries the data does not contain.
#include "../src/CurrentGuard.h"
#include "../src/Soc.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>

static int fails = 0;
static void yes(const char* what, bool got, bool want = true) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-84s %s\n", what, ok ? "ok" : "FAIL");
}
static void eqf(const char* what, double got, double want, double tol) {
  const bool ok = std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%-70s got %-14.6g want %-14.6g %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static void eqi(const char* what, long got, long want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-70s got %-14ld want %-14ld %s\n", what, got, want, ok ? "ok" : "FAIL");
}
using iguard::IVerdict;
static void is(const char* what, IVerdict got, IVerdict want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-70s got %-22s want %-22s %s\n", what, iguard::verdictName(got), iguard::verdictName(want), ok ? "ok" : "FAIL");
}

struct Pt { int32_t tUs; int32_t mv; int32_t da; };
static std::vector<Pt> loadCsv(const char* name) {
  std::vector<Pt> out;
  const std::string paths[] = { std::string("test/fixtures/") + name, std::string("../test/fixtures/") + name };
  for (const std::string& p : paths) {
    FILE* f = std::fopen(p.c_str(), "r");
    if (!f) continue;
    char line[256];
    while (std::fgets(line, sizeof line, f)) {
      if (line[0] == '#' || line[0] == 't') continue;
      Pt q;
      if (std::sscanf(line, "%d,%d,%d", &q.tUs, &q.mv, &q.da) == 3) out.push_back(q);
    }
    std::fclose(f);
    break;
  }
  return out;
}

// One record through the guard, every stored point judged (no blanking: these are mid-run conversions),
// each point standing for its bucket's time. Returns the accumulator; *minHead gets the smallest
// charge-side headroom max(5 A, (V - 11.6) / 1 mOhm) - I over points above the noise floor.
static iguard::Accumulator replay(const std::vector<Pt>& w, float fs, double* minHead, long* atOrAboveRail) {
  iguard::Accumulator acc;
  acc.blankLeft = 0;
  *minHead = 1e9; *atOrAboveRail = 0;
  for (size_t k = 0; k < w.size(); ++k) {
    const float v = w[k].mv / 1000.0f, a = w[k].da / 10.0f;
    const double dt = (k + 1 < w.size()) ? (w[k + 1].tUs - w[k].tUs) * 1e-6 : (w[k].tUs - w[k - 1].tUs) * 1e-6;
    acc.add(v, a, fs, dt);
    if (a >= iguard::kRailFrac * fs) ++*atOrAboveRail;
    if (a > iguard::kNoiseA) {
      const double h = std::fmax(iguard::kNoiseA, (v - iguard::kOcvFloorV) / iguard::kRFloorOhm) - a;
      if (h < *minHead) *minHead = h;
    }
  }
  return acc;
}

int main() {
  std::puts("-- the constants (plan B4.7; C32's corrected noise arithmetic) -------------------------------");
  eqf("kRailFrac", iguard::kRailFrac, 0.95, 1e-7);
  eqf("kRFloorOhm", iguard::kRFloorOhm, 0.001, 1e-10);
  eqf("kOcvFloorV", iguard::kOcvFloorV, 11.6, 1e-6);
  eqf("kOcvCeilV", iguard::kOcvCeilV, 13.1, 1e-6);
  eqf("kNoiseA", iguard::kNoiseA, 5.0, 0);
  eqi("kBlankConversions", iguard::kBlankConversions, 8);
  eqf("kRefusedFlagS (= soc::Tracker::kRefusedFlagS)", iguard::kRefusedFlagS, soc::Tracker::kRefusedFlagS, 0);
  eqf("full scale at 100 uOhm", iguard::fullScaleAmps(0.0001f), 1200.0, 1e-3);
  eqf("full scale at 50 uOhm", iguard::fullScaleAmps(0.00005f), 2400.0, 1e-3);
  eqf("full scale at 200 uOhm", iguard::fullScaleAmps(0.0002f), 600.0, 1e-3);
  eqf("full scale with a NaN shunt falls back to 100 uOhm", iguard::fullScaleAmps(NAN), 1200.0, 1e-3);
  eqf("full scale with a 0 shunt falls back to 100 uOhm", iguard::fullScaleAmps(0.0f), 1200.0, 1e-3);
  // C32: the worst unzeroed offset band at -20 C is (37.5 + 1.2 x 45) uV / R. 5 A is 5.5 x it at 100 uOhm
  // and 2.7 x at 50 uOhm - not "8 x" as the plan said; the floor is fixed, not scaled.
  {
    const double band100 = (37.5e-6 + 1.2e-6 * 45.0) / 100e-6, band50 = (37.5e-6 + 1.2e-6 * 45.0) / 50e-6;
    eqf("worst unzeroed offset at -20 C, 100 uOhm (A)", band100, 0.915, 1e-9);
    eqf("worst unzeroed offset at -20 C, 50 uOhm (A)", band50, 1.83, 1e-9);
    yes("5 A is 5.5 x the 100 uOhm band and 2.7 x the 50 uOhm band (C32)",
        std::fabs(5.0 / band100 - 5.46) < 0.01 && std::fabs(5.0 / band50 - 2.73) < 0.01);
    is("the worst 50 uOhm offset (+1.83 A) at 11.0 V is accepted", iguard::currentVerdict(11.0f, 1.83f, 2400.0f), IVerdict::Accept);
  }

  std::puts("\n-- the rules, in order ---------------------------------------------------------------------");
  const float fs = 1200.0f;
  is("1. +1140 A (0.95 fs) at 12.6 V            -> pos-rail", iguard::currentVerdict(12.6f, 1140.0f, fs), IVerdict::PosRail);
  is("1. +1139 A at 14.2 V                      -> accept (the line is 2600 A)", iguard::currentVerdict(14.2f, 1139.0f, fs), IVerdict::Accept);
  is("1. +1200 A at 11.478 V (the 10-18 log row) -> pos-rail", iguard::currentVerdict(11.478f, 1200.0f, fs), IVerdict::PosRail);
  is("1. +2280 A at 50 uOhm                     -> pos-rail", iguard::currentVerdict(14.2f, 2280.0f, 2400.0f), IVerdict::PosRail);
  is("2. -1140 A at 11.97 V (no collapse)       -> neg-rail-no-collapse", iguard::currentVerdict(11.97f, -1140.0f, fs), IVerdict::NegRailNoCollapse);
  is("2. -1140 A at 11.95 V (a collapse)        -> accept", iguard::currentVerdict(11.95f, -1140.0f, fs), IVerdict::Accept);
  is("2. -1200 A at 8.0 V (a real clipped crank) -> accept", iguard::currentVerdict(8.0f, -1200.0f, fs), IVerdict::Accept);
  is("2. -1139 A at 12.6 V (under the rail)     -> accept", iguard::currentVerdict(12.6f, -1139.0f, fs), IVerdict::Accept);
  is("3. +5 A at 11.0 V (the noise floor)       -> accept", iguard::currentVerdict(11.0f, 5.0f, fs), IVerdict::Accept);
  is("3. +5.01 A at 11.0 V                      -> charge-implausible", iguard::currentVerdict(11.0f, 5.01f, fs), IVerdict::ChargeImplausible);
  is("3. +149 A at 11.75 V (line 150 A)         -> accept", iguard::currentVerdict(11.75f, 149.0f, fs), IVerdict::Accept);
  is("3. +151 A at 11.75 V                      -> charge-implausible", iguard::currentVerdict(11.75f, 151.0f, fs), IVerdict::ChargeImplausible);
  is("3. +60 A at 14.2 V (the alternator)       -> accept", iguard::currentVerdict(14.2f, 60.0f, fs), IVerdict::Accept);
  is("3. the 7402 bench row: +108.4 A... at 0.003 V -> charge-implausible", iguard::currentVerdict(0.003f, 108.4f, fs), IVerdict::ChargeImplausible);
  is("3. the 7402 bench log row: +1084 A at 0.003 V -> charge-implausible (rule 3; < 0.95 fs)", iguard::currentVerdict(0.003f, 1084.0f, fs), IVerdict::ChargeImplausible);
  is("NaN volts: rule 3 is amps > 5 A -> +6 A refused", iguard::currentVerdict(NAN, 6.0f, fs), IVerdict::ChargeImplausible);
  is("NaN volts: +4 A accepted", iguard::currentVerdict(NAN, 4.0f, fs), IVerdict::Accept);
  is("NaN volts: -1150 A cannot be a no-collapse rail", iguard::currentVerdict(NAN, -1150.0f, fs), IVerdict::Accept);
  is("NaN amps -> accept (nothing to integrate)", iguard::currentVerdict(12.5f, NAN, fs), IVerdict::Accept);
  is("-3 A parked draw at 12.5 V                -> accept", iguard::currentVerdict(12.5f, -3.0f, fs), IVerdict::Accept);

  std::puts("\n-- C32: kOcvCeilV against the highest observed post-drive quiet voltage --------------------");
  // 733a 12.986 V (28 s after an engine row), 7402 12.859 V (analysis2 dataset clean CSVs). A battery resting
  // there that DID deliver a rail-sized draw through the floor resistance would read at most V - 0.95 fs x 1 mOhm.
  for (float vq : { 12.986f, 12.859f }) {
    char what[96];
    std::snprintf(what, sizeof what, "rest %.3f V, -0.95 fs through 1 mOhm (terminal %.3f V) -> accept", vq, vq - 1.14f);
    is(what, iguard::currentVerdict(vq - iguard::kRailFrac * fs * iguard::kRFloorOhm, -iguard::kRailFrac * fs, fs), IVerdict::Accept);
    std::snprintf(what, sizeof what, "rest %.3f V itself, -0.3 A parked             -> accept", vq);
    is(what, iguard::currentVerdict(vq, -0.3f, fs), IVerdict::Accept);
  }
  yes("the observed maximum (12.986 V) sits 114 mV under kOcvCeilV", iguard::kOcvCeilV - 12.986f > 0.1f);

  std::puts("\n-- the accumulator: blanking, refused time, counts ------------------------------------------");
  {
    iguard::Accumulator acc;
    for (int k = 0; k < 8; ++k) acc.add(12.6f, -0.5f, fs, 256e-6);
    eqi("the first 8 conversions after a start are blanked", acc.counts[(int)IVerdict::Blanked], 8);
    eqf("...their seconds are refused, not accepted", acc.refusedS, 8 * 256e-6, 1e-12);
    eqf("...and all of them are the blanked part", acc.blankedS, 8 * 256e-6, 1e-12);
    acc.add(12.6f, -0.5f, fs, 256e-6);
    eqi("the 9th is judged (accepted)", acc.counts[(int)IVerdict::Accept], 1);
    acc.add(12.6f, 1200.0f, fs, 256e-6);
    eqi("a rail after blanking is pos-rail", acc.counts[(int)IVerdict::PosRail], 1);
    eqf("refused seconds now 9 conversions, blanked still 8", acc.refusedS - acc.blankedS, 256e-6, 1e-12);
    acc.add(12.6f, -0.5f, fs, 0.0);
    eqf("an unusable interval (dt 0) is judged but adds no time", acc.acceptedS, 256e-6, 1e-12);
    acc.restartBlanking();
    eqi("restartBlanking re-arms 8", acc.blankLeft, 8);
    acc.drain();
    yes("drain zeroes the sums and keeps the lifetime counts",
        acc.acceptedAs == 0 && acc.refusedS == 0 && acc.blankedS == 0 && acc.counts[(int)IVerdict::Blanked] == 8);
  }

  std::puts("\n-- real stored waveforms (IN-SAMPLE REGRESSION PINS) ------------------------------------------");
  struct Rec { const char* file; const char* label; bool rail; long points; };
  const Rec recs[] = {
    {"crank_733a_79.csv", "733a #79 (the ground-test rail, 0.31.2)", true,  8073},
    {"crank_733a_75.csv", "733a #75 (a real start, 0.31.2)",          false, 5447},
    {"crank_733a_1.csv",  "733a #1 (a real start, 0.23.0)",           false, 5165},
    {"crank_7402_4.csv",  "7402 #4 (the Falcon, <= 0.22)",            false, 4216},
    {"crank_7402_9.csv",  "7402 #9 (the Falcon, <= 0.22)",            false, 7267},
  };
  long genuineRefused = 0;
  double genuineMinHead = 1e9;
  for (const Rec& r : recs) {
    const std::vector<Pt> w = loadCsv(r.file);
    char what[128];
    std::snprintf(what, sizeof what, "%s: %ld points read", r.label, r.points);
    eqi(what, (long)w.size(), r.points);
    if ((long)w.size() != r.points) continue;
    double head; long rail;
    const iguard::Accumulator acc = replay(w, fs, &head, &rail);
    const long refused = (long)(w.size() - acc.counts[(int)IVerdict::Accept]);
    if (r.rail) {
      eqi("733a #79: points at or above 0.95 fs", rail, 7723);
      eqi("733a #79: every one of them refused as pos-rail", acc.counts[(int)IVerdict::PosRail], 7723);
      eqi("733a #79: refused in all (the rail plus its implausible-charge edges)", refused,
          (long)(acc.counts[(int)IVerdict::PosRail] + acc.counts[(int)IVerdict::ChargeImplausible]));
      yes("733a #79: the refused rail time is over 15 s of the record's 16.5 s", acc.refusedS > 15.0 && acc.refusedS < 16.6);
      // Before 0.34.0 every conversion was integrated: the record alone carried ~+18,900 As (10.5 points of 50 Ah).
      const double all = acc.acceptedAs + acc.refusedAs;
      std::printf("    #79: all current %.0f As, accepted %.2f As over %.2f s, refused %.0f As over %.2f s\n",
                  all, acc.acceptedAs, acc.acceptedS, acc.refusedAs, acc.refusedS);
      yes("733a #79: before the guard the record integrated more than 18,000 As", all > 18000.0);
      yes("733a #79: what is accepted is under 5 As either way", std::fabs(acc.acceptedAs) < 5.0);
    } else {
      std::snprintf(what, sizeof what, "%s: 0 points refused", r.label);
      eqi(what, refused, 0);
      genuineRefused += refused;
      if (head < genuineMinHead) genuineMinHead = head;
    }
  }
  eqi("the four real starts: 0 of their points refused", genuineRefused, 0);
  std::printf("    smallest charge-side headroom above the 5 A floor on those starts: %.1f A\n", genuineMinHead);
  yes("...and it is at least 150 A (7402 #9 at 11.799 V, +16 A: 183 A)", genuineMinHead >= 150.0);

  std::puts("\n-- through the tracker: #79 then 60 s of quiet adds nothing, and the bit says so --------------");
  {
    const std::vector<Pt> w = loadCsv("crank_733a_79.csv");
    soc::Tracker t;
    t.setCapacity(640.0f, 50.0f);
    t.setSoc(80.0f);
    iguard::Accumulator acc;
    acc.blankLeft = 0;
    double old = 0.0;                 // what 0.33 integrated: everything
    uint32_t passUs = 0;
    auto pass = [&](double dtS) {
      const soc::PassCharge pc = soc::passCharge(acc.acceptedAs, acc.acceptedS, acc.refusedS, 0.0f, true, (float)dtS);
      if (acc.refusedS > 0.0) t.noteRefused(acc.refusedAs - acc.blankedAs, acc.refusedS - acc.blankedS);
      if (pc.integrate) t.sample(pc.amps, 25.0f, pc.dt);
      acc.drain();
    };
    // Each stored point stands for its bucket: replayed as its bucket's conversions at 256 us.
    for (size_t k = 0; k + 1 < w.size(); ++k) {
      const uint32_t bucket = (uint32_t)(w[k + 1].tUs - w[k].tUs);
      for (uint32_t c = 0; c < bucket / 256u; ++c) {
        acc.add(w[k].mv / 1000.0f, w[k].da / 10.0f, fs, 256e-6);
        old += (w[k].da / 10.0) * 256e-6;
        passUs += 256u;
        if (passUs >= 50000u) { pass(passUs * 1e-6); passUs = 0; }
      }
    }
    // 60 s of quiet at -0.4 A, 12.65 V.
    for (uint32_t c = 0; c < 60u * 3906u; ++c) {
      acc.add(12.65f, -0.4f, fs, 256e-6);
      old += -0.4 * 256e-6;
      passUs += 256u;
      if (passUs >= 50000u) { pass(passUs * 1e-6); passUs = 0; }
    }
    if (passUs) pass(passUs * 1e-6);
    t.closeWindow();
    std::printf("    soc after: %.4f %% (0.33 would have counted %+.0f As = %+.2f points)\n", t.soc(), old, old / (36.0 * 50.0));
    yes("the count moved by less than 0.05 points (the quiet -0.4 A and #79's own small draws)", std::fabs(t.soc() - 80.0f) < 0.05f);
    yes("...and did not move UP (no rail charge counted)", t.soc() <= 80.0f);
    yes("0.33's integrator would have added more than +10 points from this record", old / (36.0 * 50.0) > 10.0);
    yes("refused seconds since the anchor > 15 s", t.refusedSeconds() > 15.0);
    yes("RawState bit 6 (currentRefused) is set", t.currentRefused());
    t.setSoc(70.0f);
    yes("setSoc clears it", !t.currentRefused() && t.refusedSeconds() == 0.0 && t.refusedAs() == 0.0);
    t.noteRefused(1200.0 * 0.9, 0.9);
    yes("0.9 s refused is not the bit (more than 1 s)", !t.currentRefused());
    t.noteRefused(1200.0 * 0.2, 0.2);
    yes("1.1 s is", t.currentRefused());
    t.restoreRefused(5.0, 2.0);
    yes("restoreRefused (a restored anchor's refs) brings the state back", t.currentRefused() && t.refusedAs() == 5.0);
  }

  std::puts("\n-- passCharge: refused time is not filled ---------------------------------------------------");
  {
    soc::PassCharge pc = soc::passCharge(-10.0, 0.04, 0.01, 0.0f, true, 0.05f);
    eqf("accepted -10 As over 0.04 s, refused 0.01 s: amps", pc.amps, -250.0, 1e-3);
    eqf("...dt scaled to the accepted fraction (0.05 x 0.8)", pc.dt, 0.04, 1e-6);
    pc = soc::passCharge(-10.0, 0.05, 0.0, 0.0f, true, 0.05f);
    eqf("nothing refused: the wall dt as before", pc.dt, 0.05, 1e-9);
    pc = soc::passCharge(0.0, 0.0, 0.05, 99.0f, true, 0.05f);
    yes("only refused time: no sample()", !pc.integrate);
    pc = soc::passCharge(0.0, 0.0, 0.0, -3.5f, true, 0.05f);
    yes("the sampler did not run: the latest conversion, when the guard accepts it", pc.integrate && pc.amps == -3.5f);
    pc = soc::passCharge(0.0, 0.0, 0.0, 1200.0f, false, 0.05f);
    yes("...and nothing when the guard refuses that conversion", !pc.integrate);
  }

  std::puts("\n-- self-current (SOC-5): the count and the trip take it, the park keeps the shunt's amps ------");
  {
    soc::Tracker t;
    t.setCapacity(640.0f, 50.0f);
    t.setSoc(80.0f);
    t.setSelfCurrent(0.020f);
    t.startPark(); t.setQuiescent(true);
    for (int m = 0; m < 24 * 60; ++m) {           // 24 h at 0 A through the shunt, 1 s passes
      for (int k = 0; k < 60; ++k) t.sample(0.0f, 25.0f, 1.0f);
      t.closeWindow();
    }
    // 0.48 Ah of 50 Ah. The tolerance is the float32 soc_ the tracker keeps: 1,440 window steps of 6.7e-4
    // points each, rounded at 80 % (ulp 7.6e-6), lose up to ~0.005 points over the day.
    eqf("0.020 A over 24 h on 50 Ah moves the SoC by -0.96 points", t.soc() - 80.0f, -0.96, 0.005);
    eqf("...while parkRestAs (the car's draw) stays 0", t.parkRestAs(), 0.0, 0);
    eqf("...and the trip's discharge counts it", t.tripDischargeAs(), -0.020 * 86400.0, 1e-3);
    soc::Tracker u;
    u.setCapacity(640.0f, 50.0f); u.setSoc(80.0f); u.setSelfCurrent(0.0f);
    for (int m = 0; m < 60; ++m) { for (int k = 0; k < 60; ++k) u.sample(0.0f, 25.0f, 1.0f); u.closeWindow(); }
    eqf("no self-current set (not measured / not bypass): nothing subtracted", u.soc(), 80.0, 0);
    u.setSelfCurrent(NAN);
    eqf("a NaN self-current is 0", u.selfCurrent(), 0.0, 0);
    u.setSelfCurrent(-0.02f);
    eqf("a negative self-current is 0", u.selfCurrent(), 0.0, 0);
  }

  std::puts("\n-- the synthetic sweep: CCA 300-1000, R x {1,1.5,3} x {1,1.6,2.5}, OCV 11.8-13.0, 3 shunts -------");
  {
    long judged = 0, genuineRefused2 = 0, posRails = 0, posRailsRefused = 0;
    for (float shuntUohm : { 50.0f, 100.0f, 200.0f }) {
      const float fsS = iguard::fullScaleAmps(shuntUohm * 1e-6f);
      const float clip = 0.99897f * fsS;     // what the ADC can report
      for (int cca = 300; cca <= 1000; cca += 50) {
        for (float age : { 1.0f, 1.5f, 3.0f }) {
          for (float cold : { 1.0f, 1.6f, 2.5f }) {
            const float r = 2.268f / cca * age * cold;
            for (int o = 0; o <= 12; ++o) {
              const float ocv = 11.8f + 0.1f * o;
              // Starter draws from 100 A to 2.5 x CCA; the terminal sags by I x R (only physical above 4 V).
              for (float i = 100.0f; i <= 2.5f * cca; i += 50.0f) {
                const float v = ocv - i * r;
                if (v < 4.0f) break;
                const float a = -(i < clip ? i : clip);   // a draw past full scale reads as the clip
                ++judged;
                if (iguard::currentVerdict(v, a, fsS) != IVerdict::Accept) ++genuineRefused2;
              }
              // Alternator and smart-alternator charge: up to 250 A, terminal OCV + I x R, regulated 12.8-15.0 V.
              for (float i = 0.5f; i <= 250.0f; i += 2.5f) {
                const float v = ocv + i * r;
                if (v > 15.0f) break;
                ++judged;
                if (iguard::currentVerdict(v, i, fsS) != IVerdict::Accept) ++genuineRefused2;
              }
              // Parked loads and the unzeroed offset band either way, at the rest voltage.
              for (float i : { -5.0f, -1.6f, -0.5f, -0.05f, 0.0f, 0.5f, 1.83f, 4.99f }) {
                ++judged;
                if (iguard::currentVerdict(ocv, i, fsS) != IVerdict::Accept) ++genuineRefused2;
              }
              // Every positive rail is refused, whatever the voltage.
              for (float f : { 0.95f, 0.97f, 0.99897f }) {
                ++posRails;
                if (iguard::currentVerdict(ocv, f * fsS, fsS) == IVerdict::PosRail) ++posRailsRefused;
              }
            }
          }
        }
      }
    }
    std::printf("    %ld genuine synthetic samples judged\n", judged);
    eqi("no genuine synthetic sample refused (starts, charge, parked, offset)", genuineRefused2, 0);
    eqi("every positive rail refused", posRailsRefused, posRails);
    is("a negative rail at 11.96 V (fs 1200) is refused", iguard::currentVerdict(11.96f, -1140.0f, 1200.0f), IVerdict::NegRailNoCollapse);
    is("...and one at 8 V accepted", iguard::currentVerdict(8.0f, -1140.0f, 1200.0f), IVerdict::Accept);
  }

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
