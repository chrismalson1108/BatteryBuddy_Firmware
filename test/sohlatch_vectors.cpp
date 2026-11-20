// The SOH gate's counter latch on REAL crank waveforms (E45 F1, review R-F1): est::SohChargeLatch in
// src/OcvAnchor.h with car::preCrankPass in src/CarState.h - the code main.cpp's pollEstimators runs.
//
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/sohlatch_vectors.cpp -o /tmp/slv && /tmp/slv
//   (run from the repository root: it reads test/fixtures/crankwave_cfae_*.csv)
//
// ⚠️ WHY A WAVEFORM AND NOT A TEXT PIN. The first cut latched on every Resting / ParkedActive / KeyOn pass.
// As the engine catches, a pass at 13.0-13.2 V with more than 2 A of charge classifies KeyOn - under
// chargingVolts, above RunningNotCharging's 13.0 V - 0.65-0.8 s after the trigger, after RunningNotCharging
// passes had already marked the count charged. That late latch replaced the clean pre-crank one, and the
// gate fell back to v_rest. Nothing in main.cpp's text shows it; the classifier on a real waveform does.
//
// The four records are Luke's Camry (1c8f5733cfae) cold-soak starts #40, #45, #47 and #49 (new battery),
// as stored at 256 us. Each is replayed at the board's ~50 ms pass rate on five pass phases (0-40 ms):
// the classifier sees one conversion per pass, the latch the pass's mean current (as main.cpp feeds it).

#include "../src/OcvAnchor.h"
#include <cmath>
#include <cstdio>
#include <vector>

static int fails = 0;
static void check(const char* what, bool ok) {
  if (!ok) ++fails;
  std::printf("  %-100s %s\n", what, ok ? "ok" : "FAIL");
}

struct Pt { double tMs; float v, a; };
static std::vector<Pt> load(const char* path) {
  std::vector<Pt> w;
  std::FILE* f = std::fopen(path, "r");
  if (!f) { std::printf("  cannot open %s (run from the repository root)\n", path); ++fails; return w; }
  char line[128];
  while (std::fgets(line, sizeof line, f)) {
    long t; int mv, da;
    if (line[0] == '#' || line[0] == 't') continue;
    if (std::sscanf(line, "%ld,%d,%d", &t, &mv, &da) == 3) w.push_back({t / 1000.0, mv / 1000.0f, da / 10.0f});
  }
  std::fclose(f);
  return w;
}

/** A counter the gate may use: a 12-hour anchor of THIS battery taken this boot, 5 h before the start. */
static est::SohCounter goodCounter() {
  est::SohCounter c;
  c.anchored = true; c.anchor12h = true; c.anchorEpoch = 1795100000u; c.installedAt = 1794855327u;
  c.ageS = 5.0 * 3600.0; c.currentRefused = false; c.socPct = 96.0f; c.capacityAh = 50.0f; c.chem = 0;
  return c;
}

struct Outcome { bool used; double latchAtMs; };

/**
 * One start: parked, then 30 s with the key on at the record's first level, then the record at ~50 ms per
 * pass. `gateEngine` false replays the FIRST CUT's rule (state only), for the regression line.
 */
static Outcome replay(const std::vector<Pt>& w, double phaseMs, bool gateEngine) {
  const uint32_t t0 = 1000000u;   // millis() at the trigger
  car::Classifier cls;
  est::SohChargeLatch latch;
  const est::SohCounter c = goodCounter();
  uint32_t ms = t0 - 40000u;
  for (int i = 0; i < 200; ++i, ms += 50u) {   // parked: rest reference ~12.62 V, engine off
    const car::State st = cls.update(12.62f, -0.03f, 0.05f);
    latch.pass(st, gateEngine ? cls.engineOn() : false, -0.03f, 1u, true, ms, c);
  }
  for (int i = 0; i < 600 && ms < t0 - 300u; ++i, ms += 50u) {   // key on
    const car::State st = cls.update(w[0].v, w[0].a, 0.05f);
    latch.pass(st, gateEngine ? cls.engineOn() : false, w[0].a, 1u, true, ms, c);
  }
  size_t j = 0;
  for (double tp = w.front().tMs + phaseMs; tp <= w.back().tMs; tp += 50.0) {
    while (j + 1 < w.size() && w[j + 1].tMs <= tp) ++j;
    double s = 0; int n = 0;
    for (const Pt& p : w) if (p.tMs > tp - 50.0 && p.tMs <= tp) { s += p.a; ++n; }
    const float passA = n ? (float)(s / n) : w[j].a;
    const car::State st = cls.update(w[j].v, w[j].a, 0.05f);
    latch.pass(st, gateEngine ? cls.engineOn() : false, passA, 1u, true, (uint32_t)((double)t0 + tp), c);
  }
  est::SohCounterWhy why;
  const float soc = latch.forCrank(t0, &why);
  return { std::isfinite(soc), (double)(int32_t)(latch.ms - t0) };
}

int main() {
  const char* seqs[] = { "40", "45", "47", "49" };
  int usedNew = 0, usedOld = 0, runs = 0;
  double latestNew = -1e9;
  std::puts("-- four real Camry starts x five pass phases, the latch gated on the engine-on hold --");
  for (const char* q : seqs) {
    char path[96]; std::snprintf(path, sizeof path, "test/fixtures/crankwave_cfae_%s.csv", q);
    const std::vector<Pt> w = load(path);
    if (w.empty()) continue;
    for (int ph = 0; ph < 50; ph += 10) {
      const Outcome n = replay(w, ph, true), o = replay(w, ph, false);
      ++runs; usedNew += n.used; usedOld += o.used;
      if (n.latchAtMs > latestNew) latestNew = n.latchAtMs;
      std::printf("  #%s phase %2d ms: latch at %+6.0f ms -> %-7s | first cut: latch at %+6.0f ms -> %s\n", q, ph,
                  n.latchAtMs, n.used ? "counter" : "v_rest", o.latchAtMs, o.used ? "counter" : "v_rest");
    }
  }
  char w[128];
  std::snprintf(w, sizeof w, "the counter's figure reaches the gate on every replay (%d of %d)", usedNew, runs);
  check(w, runs == 20 && usedNew == runs);
  check("...and every latch it used was taken before the trigger (no pass from the ramp after the start)", latestNew <= 0.0);
  std::snprintf(w, sizeof w, "REGRESSION PIN: the first cut's state-only latch loses it on most phases (%d of %d kept)", usedOld, runs);
  check(w, usedOld < runs);

  std::puts("\n-- a recrank is not judged on the latch taken before the previous crank (review R-RC) --");
  {
    // cfae #36 and #37, 2026-11-16 18:56Z, the new battery's first two starts: #36 caught (13.76 V) and
    // stalled; #37 triggered 10,852 ms later (uptime 149,504 - 1,032 -> 160,300 - 976).
    const std::vector<Pt> w36 = load("test/fixtures/crankwave_cfae_36.csv"), w37 = load("test/fixtures/crankwave_cfae_37.csv");
    struct Case { const char* what; bool caught; uint32_t gapMs; };
    const Case cases[] = {
      {"#36 caught and stalled, #37 10.85 s later (as recorded)", true, 10852u},
      {"#36 a no-start, #37 10.85 s later", false, 10852u},
      {"#36 caught and stalled, key left on 90 s, then #37", true, 90000u},
    };
    for (const Case& k : cases) {
      if (w36.empty() || w37.empty()) break;
      car::Classifier cls;
      est::SohChargeLatch latch;
      const est::SohCounter c = goodCounter();
      uint32_t ms = 100000u;
      auto pass = [&](float v, float a, float passA) { latch.pass(cls.update(v, a, 0.05f), cls.engineOn(), passA, 1u, true, ms, c); };
      for (; ms < 160000u; ms += 50u) pass(12.45f, -0.05f, -0.05f);   // parked
      for (; ms < 162000u; ms += 50u) pass(12.39f, -1.0f, -1.0f);     // key on
      auto record = [&](const std::vector<Pt>& w, uint32_t trig, bool noStart) {
        size_t j = 0;
        for (double tp = w.front().tMs; tp <= w.back().tMs; tp += 50.0) {
          while (j + 1 < w.size() && w[j + 1].tMs <= tp) ++j;
          float v = w[j].v, a = w[j].a;
          if (noStart && tp > 500.0) { v = 12.2f; a = -5.0f; }   // never caught: back to key-on
          ms = (uint32_t)((double)trig + tp);
          pass(v, a, a);
        }
      };
      const uint32_t t36 = 162250u;
      record(w36, t36, !k.caught);
      est::SohCounterWhy why36, why37;
      const bool used36 = std::isfinite(latch.forCrank(t36, &why36));
      if (k.caught) for (ms += 50u; ms < t36 + 2500u; ms += 50u) pass(13.70f, 30.0f, 30.0f);   // ran, then stalled
      for (ms += 50u; ms < t36 + k.gapMs - 250u; ms += 50u) pass(12.18f, -5.5f, -5.5f);       // key on after it
      const uint32_t t37 = t36 + k.gapMs;
      record(w37, t37, false);
      const bool used37 = std::isfinite(latch.forCrank(t37, &why37));
      char w[160];
      std::snprintf(w, sizeof w, "%s: #36 uses the counter, #37 NoLatch (v_rest, as 0.46.0)", k.what);
      check(w, used36 && !used37 && why37 == est::SohCounterWhy::NoLatch);
    }
    // A real new start after the engine-on hold has cleared (key off, 2+ min quiet) latches afresh.
    car::Classifier cls;
    est::SohChargeLatch latch;
    uint32_t ms = 100000u;
    for (; ms < 160000u; ms += 50u) latch.pass(cls.update(12.45f, -0.05f, 0.05f), cls.engineOn(), -0.05f, 1u, true, ms, goodCounter());
    latch.pass(cls.update(8.5f, -700.0f, 0.05f), cls.engineOn(), -700.0f, 1u, true, ms, goodCounter());   // a crank at 160 s
    for (ms += 50u; ms < 300000u; ms += 50u) latch.pass(cls.update(12.40f, -0.05f, 0.05f), cls.engineOn(), -0.05f, 1u, true, ms, goodCounter());
    est::SohCounterWhy why;
    check("a start after the engine-on hold cleared (2+ min of quiet) latches afresh and uses the counter",
          std::isfinite(latch.forCrank(ms, &why)) && !latch.cranked);
  }

  std::puts("\n-- the window and the reasons --");
  {
    est::SohChargeLatch l;
    est::SohCounterWhy why;
    check("no latch at all: NaN, NoLatch", std::isnan(l.forCrank(5000u, &why)) && why == est::SohCounterWhy::NoLatch);
    l.pass(car::State::Resting, false, -0.03f, 1u, true, 100000u, goodCounter());
    check("a latch 2 min + 1 ms before the trigger: NoLatch (too stale)",
          std::isnan(l.forCrank(100000u + 120001u, &why)) && why == est::SohCounterWhy::NoLatch);
    check("exactly 2 min before: used", std::isfinite(l.forCrank(100000u + 120000u, &why)) && why == est::SohCounterWhy::Used);
    check("1 s after the trigger (the classifier trails the sampler): used; 1.001 s: NoLatch",
          std::isfinite(l.forCrank(99000u, &why)) && std::isnan(l.forCrank(98999u, &why)));
    l.pass(car::State::KeyOn, true, -8.0f, 1u, true, 101000u, goodCounter());
    check("a KeyOn pass inside the engine-on hold does not move the latch", l.ms == 100000u);
    l.pass(car::State::Charging, false, 30.0f, 1u, true, 102000u, goodCounter());
    l.pass(car::State::Resting, false, -0.03f, 1u, true, 103000u, goodCounter());
    check("after a Charging pass the next latch is Charged (NaN)",
          std::isnan(l.forCrank(103000u, &why)) && why == est::SohCounterWhy::Charged);
    l.pass(car::State::Resting, false, -0.03f, 2u, true, 104000u, goodCounter());
    check("a new anchor this boot (generation moves) clears it", std::isfinite(l.forCrank(104000u, &why)));
    l.pass(car::State::Resting, false, -0.03f, 3u, false, 105000u, goodCounter());
    check("a restored anchor (or none) never clears it", std::isnan(l.forCrank(105000u, &why)) && why == est::SohCounterWhy::Charged);
    est::SohCounter agm = goodCounter(); agm.chem = 1;
    l.pass(car::State::Resting, false, -0.03f, 4u, true, 106000u, agm);
    check("an AGM battery: NotFlooded (v_rest exactly as 0.46.0)", std::isnan(l.forCrank(106000u, &why)) && why == est::SohCounterWhy::NotFlooded);
    check("car::preCrankPass: parked or key-on with the engine-on hold clear, nothing else",
          car::preCrankPass(car::State::Resting, false) && car::preCrankPass(car::State::ParkedActive, false)
          && car::preCrankPass(car::State::KeyOn, false) && !car::preCrankPass(car::State::KeyOn, true)
          && !car::preCrankPass(car::State::Cranking, false) && !car::preCrankPass(car::State::RunningNotCharging, false)
          && !car::preCrankPass(car::State::Charging, false) && !car::preCrankPass(car::State::Unknown, false));
  }

  std::printf("\n%s (%d failures)\n", fails ? "SOME CHECKS FAIL" : "ALL CHECKS PASS", fails);
  return fails ? 1 : 0;
}
