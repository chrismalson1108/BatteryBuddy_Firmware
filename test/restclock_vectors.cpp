// The 12-hour rest across short parked module wakes (E45 F1, ocvw::RestClock in src/OcvWindows.h).
//
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/restclock_vectors.cpp -o /tmp/rcv && /tmp/rcv
//   (run from the repository root: it reads test/fixtures/park_*.csv)
//
// Two halves.
//
// 1. REAL NIGHTS. Six parks as the boards logged them (bb-read samples, read-only, 2026-11-20): Luke's Camry
//    (1c8f5733cfae, new battery) 11-17, 11-18, 11-19 and 11-20, and the Corolla (1c8f5733ce4a, AGM) 11-15/16
//    and the 45 h park of 11-17/18. Each is replayed through the real car::Classifier and RestClock, row by
//    row. ⚠️ LOGGED ROWS, 10-60 s apart, not the board's 20 Hz passes: a wake that flaps across 0.5 A
//    between rows flaps more often on the board, which kWakeCloseMs absorbs. What is pinned: under the rule
//    before E45 (any non-Resting pass restarts the rest) not one of the four Camry nights reaches 12 hours;
//    under RestClock every one does, between 12 and 13 h after key-off, across its real wakes.
//
// 2. WHAT IT MUST NEVER ADMIT. Synthetic passes: an engine start, a drive, a charger, a key left in ACC,
//    a long wake, a heavy wake, a wake inside the engine-on hold, a module that wakes every half hour, a
//    wake just before the 12 hours (the 2 h quiet rule) - each ends the rest or withholds the reading.

#include "../src/OcvWindows.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

static int fails = 0;
static void check(const char* what, bool ok) {
  if (!ok) ++fails;
  std::printf("  %-96s %s\n", what, ok ? "ok" : "FAIL");
}

struct Row { uint32_t t; int mv; int da; };

static std::vector<Row> load(const char* path) {
  std::vector<Row> rows;
  std::FILE* f = std::fopen(path, "r");
  if (!f) { std::printf("  cannot open %s (run from the repository root)\n", path); ++fails; return rows; }
  char line[256];
  while (std::fgets(line, sizeof line, f)) {
    if (line[0] == '#' || line[0] == 't') continue;
    Row r;
    if (std::sscanf(line, "%u,%d,%d", &r.t, &r.mv, &r.da) == 3) rows.push_back(r);
  }
  std::fclose(f);
  return rows;
}

struct Replay {
  uint32_t keyOffS = 0;        // the last row the classifier called Charging (engine on)
  uint32_t oldMaxRestS = 0;    // the longest uninterrupted Resting run: the rule before E45
  bool     ready = false;
  uint32_t readyAtS = 0;       // first row RestClock says trueRestReady, seconds from the first row
  uint32_t quietAtReadyS = 0;
  uint32_t sinceWakeAtReadyS = 0;
  uint8_t  wakes = 0;
  float    wakesAh = 0.0f;
  float    voltsAtReady = NAN;
  int      endsNotParked = 0, endsOther = 0;
  ocvw::RestEnd lastOther = ocvw::RestEnd::None;
  bool     restingAtEnd = true;
};

static Replay replay(const std::vector<Row>& rows) {
  Replay r;
  uint32_t lastChargingS = 0;
  car::Classifier cls;
  ocvw::RestClock rc;
  for (size_t i = 0; i < rows.size(); ++i) {
    const float v = rows[i].mv / 1000.0f, a = rows[i].da / 10.0f;
    const float dt = i ? (float)(rows[i].t - rows[i - 1].t) : 1.0f;
    const car::State st = cls.update(v, a, dt > 0.0f ? dt : 1.0f);
    if (st == car::State::Charging) lastChargingS = rows[i].t;
    if ((uint32_t)cls.restedSeconds() > r.oldMaxRestS) r.oldMaxRestS = (uint32_t)cls.restedSeconds();
    const uint32_t ms = rows[i].t * 1000u;
    const ocvw::RestClock::Step s = rc.update(st, cls.engineOn(), a, ms);
    if (s.ended == ocvw::RestEnd::NotParked) ++r.endsNotParked;
    else if (s.ended != ocvw::RestEnd::None) { ++r.endsOther; r.lastOther = s.ended; }
    if (!r.ready && rc.trueRestReady(ms)) {
      r.ready = true;
      r.keyOffS = lastChargingS;   // the drive before this rest, not the one after it
      r.readyAtS = rows[i].t;
      r.quietAtReadyS = rc.quietMs(ms) / 1000u;
      r.sinceWakeAtReadyS = rc.quietSinceWakeMs(ms) / 1000u;
      r.wakes = rc.wakes();
      r.wakesAh = rc.wakesAh();
      r.voltsAtReady = v;
    }
  }
  r.restingAtEnd = rc.resting();
  return r;
}

static void realNight(const char* path, const char* name, bool oldReaches) {
  const std::vector<Row> rows = load(path);
  if (rows.empty()) return;
  const Replay r = replay(rows);
  const double sinceOffH = (r.readyAtS - r.keyOffS) / 3600.0;
  std::printf("%s: %zu rows, %.1f h; longest uninterrupted rest %.2f h; 12-hour reading %s at %.2f h after key-off "
              "(quiet %.2f h, %.2f h since the last of %u wake(s), %.0f mAh of wakes), %.3f V\n",
              name, rows.size(), (rows.back().t - rows.front().t) / 3600.0, r.oldMaxRestS / 3600.0,
              r.ready ? "READY" : "never", r.ready ? sinceOffH : 0.0, r.quietAtReadyS / 3600.0,
              r.sinceWakeAtReadyS / 3600.0, (unsigned)r.wakes, r.wakesAh * 1000.0, r.voltsAtReady);
  char w[160];
  std::snprintf(w, sizeof w, "%s: the rule before E45 %s 12 h of uninterrupted rest", name,
                oldReaches ? "reaches" : "never reaches");
  check(w, (r.oldMaxRestS >= 43200u) == oldReaches);
  std::snprintf(w, sizeof w, "%s: RestClock gives the 12-hour reading", name);
  check(w, r.ready);
  if (!r.ready) return;
  std::snprintf(w, sizeof w, "%s: ...after 12 h of quiet and >= 2 h since the last wake", name);
  check(w, r.quietAtReadyS >= 43200u && r.sinceWakeAtReadyS >= 7200u);
  std::snprintf(w, sizeof w, "%s: ...no more than an hour after 12 h from key-off (the wakes are minutes)", name);
  check(w, sinceOffH >= 12.0 && sinceOffH <= 13.0);
  std::snprintf(w, sizeof w, "%s: ...the wakes it carried total under 0.3 Ah (1 Ah is the limit)", name);
  check(w, r.wakesAh < 0.3f);
  std::snprintf(w, sizeof w, "%s: the drive at the end ends the rest", name);
  check(w, !r.restingAtEnd);
}

/* ---- synthetic passes ---------------------------------------------------- */
struct Sim {
  ocvw::RestClock rc;
  uint32_t ms = 0;
  ocvw::RestEnd lastEnd = ocvw::RestEnd::None;
  Sim() { rc.update(car::State::Resting, false, -0.03f, 0u); }   // the rest begins at t = 0
  /** Quiet until the rest's quiet time is `q` (from wherever it stands now). */
  void quietTo(uint32_t q) { const uint32_t have = rc.quietMs(ms); if (q > have) quiet(q - have); }
  void run(car::State st, float amps, uint32_t forMs, bool engineOn = false, uint32_t stepMs = 1000u) {
    for (uint32_t t = 0; t < forMs; t += stepMs) {
      ms += stepMs;
      const ocvw::RestClock::Step s = rc.update(st, engineOn, amps, ms);
      if (s.ended != ocvw::RestEnd::None) lastEnd = s.ended;
    }
  }
  void quiet(uint32_t forMs) { run(car::State::Resting, -0.03f, forMs); }
  void wake(float amps, uint32_t forMs) { run(car::State::ParkedActive, amps, forMs); }
  bool ready() const { return rc.trueRestReady(ms); }
};
constexpr uint32_t kMin = 60000u, kHour = 3600000u;

static void synthetic() {
  std::puts("\n-- synthetic: what a tolerated wake is ---------------------------------------------------");
  {
    Sim s; s.quiet(12 * kHour - 1000u);
    check("12 h of quiet less a second: not yet", !s.ready());
    s.quiet(1000u);
    check("12 h of uninterrupted quiet: ready (the rule before E45, unchanged)", s.ready());
  }
  {
    Sim s; s.quiet(5 * kHour); s.wake(-0.56f, 9 * kMin); s.quiet(ocvw::kWakeCloseMs + 1000u);   // a full quiet minute closes it
    check("a Camry +5 h wake (9 min at 0.56 A, 84 mAh) is tolerated: still resting, 1 wake",
          s.rc.resting() && s.rc.wakes() == 1 && s.lastEnd == ocvw::RestEnd::None);
    check("...its charge is recorded (84 mAh +/- 1)", std::fabs(s.rc.wakesAh() * 1000.0f - 84.0f) < 1.5f);
    check("...and its 9 min are not rest: quiet is 5 h + the closing minute",
          s.rc.quietMs(s.ms) == 5 * kHour + 60000u && s.rc.lastWakeMs() == 9 * kMin + 1000u);
    s.quietTo(12 * kHour - 1000u);
    check("12 h of quiet less a second (12 h 9 min after key-off): not yet", !s.ready() && s.ms == 12 * kHour + 9 * kMin);
    s.quiet(1000u);
    check("12 h of quiet: ready, 7 h after the wake", s.ready());
  }
  {
    Sim s; s.quiet(11 * kHour); s.wake(-0.6f, 5 * kMin); s.quiet(2 * kHour);   // closes 1 s in: 2 h less a second since
    check("a wake at +11 h: 12 h of quiet reached but 2 h since it less a second - withheld",
          !s.ready() && s.rc.resting() && s.rc.quietMs(s.ms) > 12 * kHour);
    s.quiet(1000u);
    check("...ready once 2 h of quiet follow the wake", s.ready());
  }
  {
    Sim s; s.quiet(kHour);
    for (int i = 0; i < 5; ++i) { s.run(car::State::ParkedActive, -0.6f, 20000u); s.quiet(15000u); }  // flapping
    s.quiet(kMin + 1000u);
    check("a wake that dips under 0.5 A for 15 s at a time is ONE wake (the close needs a quiet minute)",
          s.rc.wakes() == 1 && s.rc.resting());
  }
  {
    Sim s; s.quiet(kHour); s.run(car::State::KeyOn, -1.9f, 30000u); s.wake(-0.8f, 2 * kMin); s.quiet(kMin + 1000u);
    check("a wake with a KeyOn moment (a -2 A spike, as the Corolla's) is tolerated when its mean is <= 2 A",
          s.rc.resting() && s.rc.wakes() == 1);
  }

  std::puts("\n-- synthetic: what can never be inside a rest ----------------------------------------------");
  struct Case { const char* what; car::State st; float amps; uint32_t forMs; bool engineOn; ocvw::RestEnd want; };
  const Case cases[] = {   // each after 6 h of quiet, followed by 13 h more
    {"an engine start (one Cranking pass) ends the rest",            car::State::Cranking, -800.0f, 1000u, false, ocvw::RestEnd::NotParked},
    {"a drive (Charging) ends the rest",                             car::State::Charging, 20.0f, 1000u, true, ocvw::RestEnd::NotParked},
    {"running on the battery (RunningNotCharging) ends the rest",    car::State::RunningNotCharging, -15.0f, 1000u, true, ocvw::RestEnd::NotParked},
    {"Unknown ends the rest",                                        car::State::Unknown, 0.0f, 1000u, false, ocvw::RestEnd::NotParked},
    {"a charger at +0.6 A (under 13.2 V, so not Charging) ends it",  car::State::ParkedActive, 0.6f, 1000u, false, ocvw::RestEnd::Charge},
    // KeyOn by the dip rule (>= 0.2 V under the rest reference) with a small current: a pass that can occur
    // with a net-charging mean, which ParkedActive (|I| >= 0.5 A on one conversion) at +0.1 A cannot.
    {"a KeyOn-by-dip wake pass with a net-charging mean (+0.1 A) ends it", car::State::KeyOn, 0.1f, 1000u, false, ocvw::RestEnd::Charge},
    {"a load inside the engine's 120 s hold ends it",                car::State::ParkedActive, -0.8f, 1000u, true, ocvw::RestEnd::EngineOn},
    {"a 16-minute wake at 0.6 A ends it",                            car::State::ParkedActive, -0.6f, 16 * kMin, false, ocvw::RestEnd::WakeTooLong},
    {"a key left in ACC (10 A for 4 min, 0.67 Ah) ends it",          car::State::KeyOn, -10.0f, 4 * kMin, false, ocvw::RestEnd::WakeTooMuch},
  };
  for (const Case& c : cases) {
    Sim s; s.quiet(6 * kHour); s.run(c.st, c.amps, c.forMs, c.engineOn); s.quiet(13 * kHour);
    char w[160];
    std::snprintf(w, sizeof w, "%s (%s)", c.what, ocvw::restEndName(c.want));
    // The quiet after it is a NEW rest: 13 h of it is ready, but its quiet is the 13 h, not 19.
    check(w, s.lastEnd == c.want && s.rc.quietMs(s.ms) <= 13 * kHour);
  }
  {
    Sim s; s.quiet(6 * kHour); s.run(car::State::KeyOn, -2.5f, kMin); s.quiet(kMin + 1000u);
    check("a one-minute wake averaging 2.5 A ends it (WakeMeanHigh) and the quiet after is a new rest",
          s.lastEnd == ocvw::RestEnd::WakeMeanHigh && s.rc.resting() && s.rc.wakes() == 0 && s.rc.quietMs(s.ms) == kMin);
  }
  {
    // A module that wakes for 5 min at 1.5 A (125 mAh) every 30 min: each wake passes on its own,
    // the rest's total passes 1 Ah on the 9th, and 2 h of quiet never comes anyway.
    Sim s; s.quiet(kHour);
    bool everReady = false;
    for (int i = 0; i < 40; ++i) { s.wake(-1.5f, 5 * kMin); s.quiet(25 * kMin); everReady |= s.ready(); }
    check("a module waking every 30 min never gives a 12-hour reading", !everReady);
    check("...and its wakes end the rest once they pass 1 Ah between them (WakesTotal)",
          s.lastEnd == ocvw::RestEnd::WakesTotal);
  }
  {
    Sim s; s.quiet(13 * kHour); s.wake(-0.6f, 5 * kMin);
    check("while a wake is open the reading is withheld and the quiet clock stands still",
          !s.ready() && s.rc.quietMs(s.ms) == 13 * kHour);
  }
  {
    // The windows' own rule is untouched: the two-argument evaluate still uses their clock.
    ocvw::Windows w;
    for (uint32_t t = 0; t <= 12 * kHour; t += 10000u) w.add(t, 12.6f);
    check("Windows::evaluate(v, p) is TrueRested at 12 h of ITS clock, as before",
          w.evaluate(12.55f, false).method == ocvw::Method::TrueRested);
    check("Windows::evaluate(v, p, false) is not, whatever its clock says",
          w.evaluate(12.55f, false, false).method != ocvw::Method::TrueRested);
    ocvw::Windows y;
    for (uint32_t t = 0; t <= 2 * kHour; t += 10000u) y.add(t, 12.6f);
    check("...and (v, p, true) is TrueRested on young windows: the caller's clock decides",
          y.evaluate(12.55f, false, true).method == ocvw::Method::TrueRested);
  }
}

int main() {
  std::puts("-- real nights (logged rows replayed through car::Classifier and ocvw::RestClock) ---------");
  realNight("test/fixtures/park_cfae_1117.csv", "cfae 11-17", false);
  realNight("test/fixtures/park_cfae_1118.csv", "cfae 11-18", false);
  realNight("test/fixtures/park_cfae_1119.csv", "cfae 11-19", false);
  realNight("test/fixtures/park_cfae_1120.csv", "cfae 11-20", false);
  realNight("test/fixtures/park_ce4a_1116.csv", "ce4a 11-16", false);
  realNight("test/fixtures/park_ce4a_1117.csv", "ce4a 11-17 (45 h)", true);
  synthetic();

  std::puts("\n-- ParkHold: within one park a 12-hour reading is not replaced by a lesser one --------------");
  {
    ocvw::ParkHold h;
    check("a new park: every result may publish", h.mayPublish(ocvw::Method::Extrapolated) && h.mayPublish(ocvw::Method::TrueRested));
    h.published(ocvw::Method::Extrapolated);
    check("a 65-minute result does not hold the park", h.mayPublish(ocvw::Method::SettledTerminal));
    h.published(ocvw::Method::TrueRested);
    check("after a 12-hour reading: a 65-minute, settled or projected result of the same park is held (cfae 11-19)",
          !h.mayPublish(ocvw::Method::Extrapolated) && !h.mayPublish(ocvw::Method::SettledTerminal)
          && !h.mayPublish(ocvw::Method::Projected12h));
    check("...a later 12-hour reading still publishes", h.mayPublish(ocvw::Method::TrueRested));
    h.engineRan();
    check("an engine run ends the park", h.mayPublish(ocvw::Method::Extrapolated));
    h.published(ocvw::Method::TrueRested);
    h.swapped();
    check("a battery swap ends it too: the new battery's 65-minute result publishes and may anchor (review R-RC)",
          h.mayPublish(ocvw::Method::Extrapolated));
  }

  std::puts("\n-- the constants (each is ratchet-pinned in guardratchet_vectors.cpp) -------------------");
  check("kWakeMaxMs 15 min, kWakeMaxAh 0.5, kWakeMaxMeanA 2.0, kRestMaxWakeAh 1.0",
        ocvw::kWakeMaxMs == 900000u && ocvw::kWakeMaxAh == 0.5f && ocvw::kWakeMaxMeanA == 2.0f && ocvw::kRestMaxWakeAh == 1.0f);
  check("kQuietAfterWakeMs 2 h, kWakeCloseMs 60 s, kWakeMaxChargeA = car restingAmps (0.5 A)",
        ocvw::kQuietAfterWakeMs == 7200000u && ocvw::kWakeCloseMs == 60000u
        && ocvw::kWakeMaxChargeA == car::Thresholds{}.restingAmps);

  std::printf("\n%s (%d failures)\n", fails ? "SOME CHECKS FAIL" : "ALL CHECKS PASS", fails);
  return fails ? 1 : 0;
}
