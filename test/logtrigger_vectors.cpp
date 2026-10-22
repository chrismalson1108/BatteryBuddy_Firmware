// A log row at every parked load transition (0.34.0, B5.2, OCV-11): src/LogTrigger.h.
//
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/logtrigger_vectors.cpp -o /tmp/ltv && /tmp/ltv
//
// The rule itself, exhaustively; the real classifier driven through a wake and
// a drive; and the miss model (a wake shorter than the cadence falls between
// rows about max(0, 1 - d/c) of the time) with and without the request; and
// the deferred edge (an edge inside the 10 s rate limit asked at its end). The
// real Store.cpp half - requestRow() through the flash hold and the RAM queue -
// is in the storage harness (test/littlefs, scenario "request").

#include "LogTrigger.h"
#include "CarState.h"

#include <cmath>
#include <cstdio>
#include <vector>

static int fails = 0;
static void ok(const char *what, bool v) {
  if (!v) ++fails;
  std::printf("  %-96s %s\n", what, v ? "ok" : "FAIL");
}

using car::State;
using logtrigger::shouldRequestRow;
using logtrigger::kNever;

static const State kAll[] = {State::Unknown, State::Resting, State::ParkedActive, State::KeyOn,
                             State::Cranking, State::Charging, State::RunningNotCharging};

/**
 * A model of Store::poll's cadence for one wake (not Store.cpp itself - the
 * storage harness runs that): periodic rows every `cadenceS` with phase
 * `phaseS`, plus, when `request`, a row at each edge (>= kMinGapToLastRowMs
 * after the last row - 2 s at this 1 s resolution - restarting the cadence).
 * Does any row land inside [start, start + d)?
 */
static bool wakeLogged(int phaseS, int d, int cadenceS, bool request) {
  const int start = 1000;
  int last = phaseS - cadenceS;          // the last periodic row before t = 0
  bool pendingStart = request, pendingEnd = request;
  for (int t = 0; t < start + d + 2 * cadenceS; ++t) {
    bool row = false;
    const bool edgeDue = (pendingStart && t >= start) || (pendingEnd && t >= start + d);
    if (edgeDue && (uint32_t)(t - last) * 1000u >= logtrigger::kMinGapToLastRowMs) {
      row = true;
      if (pendingStart && t >= start) pendingStart = false; else pendingEnd = false;
    } else if (t - last >= cadenceS) {
      row = true;
    }
    if (row) {
      last = t;
      if (t >= start && t < start + d) return true;
    }
  }
  return false;
}

int main() {
  std::puts("-- the rule: engine off, Resting <-> {ParkedActive, KeyOn}, either way (plan B5.2 acceptance) --");
  ok("Resting -> ParkedActive, engine off: true", shouldRequestRow(State::Resting, State::ParkedActive, true, kNever));
  ok("ParkedActive -> Resting, engine off: true (the reverse)", shouldRequestRow(State::ParkedActive, State::Resting, true, kNever));
  ok("Resting -> KeyOn and KeyOn -> Resting: true",
     shouldRequestRow(State::Resting, State::KeyOn, true, kNever) && shouldRequestRow(State::KeyOn, State::Resting, true, kNever));
  ok("Charging -> Resting: false (the drive capture logs it)", !shouldRequestRow(State::Charging, State::Resting, true, kNever));
  ok("Cranking / RunningNotCharging -> Resting: false",
     !shouldRequestRow(State::Cranking, State::Resting, true, kNever)
     && !shouldRequestRow(State::RunningNotCharging, State::Resting, true, kNever));
  ok("Unknown -> Resting (the boot): false - Store logs the boot's first row anyway",
     !shouldRequestRow(State::Unknown, State::Resting, true, kNever));
  ok("ParkedActive <-> KeyOn: false (no rest edge)",
     !shouldRequestRow(State::ParkedActive, State::KeyOn, true, kNever) && !shouldRequestRow(State::KeyOn, State::ParkedActive, true, kNever));
  ok("no change (Resting -> Resting): false", !shouldRequestRow(State::Resting, State::Resting, true, kNever));
  ok("a second request within 10 s: false (9,999 ms)", !shouldRequestRow(State::Resting, State::ParkedActive, true, 9999));
  ok("...at 10 s: true (10,000 ms)", shouldRequestRow(State::Resting, State::ParkedActive, true, 10000));
  ok("the rate limit is kRestLogIntervalS, 10 s", logtrigger::kRestLogIntervalS == 10 && logtrigger::kMinRequestSpacingMs == 10000u);
  {
    bool any = false;
    for (State a : kAll) for (State b : kAll) any = any || shouldRequestRow(a, b, false, kNever);
    ok("engine on: false for every one of the 49 state pairs", !any);
    int n = 0;
    for (State a : kAll) for (State b : kAll) n += shouldRequestRow(a, b, true, kNever) ? 1 : 0;
    ok("engine off: exactly 4 of the 49 pairs trigger (Resting <-> ParkedActive, Resting <-> KeyOn)", n == 4);
  }

  std::puts("\n-- Store's side: one row per epoch second (the cloud keys on (device, epoch_s)) --");
  ok("nothing requested: not due", !logtrigger::requestedRowDue(false, true, 60000));
  ok("requested, no row yet this boot: due", logtrigger::requestedRowDue(true, false, 0));
  // Review round 2: 1000 ms of millis() can be 950 ms of the drift-corrected epoch (5 % clamp),
  // so the gap is 1100 ms, not 1000. The 1000 ms boundary now waits - a tightening.
  ok("the clamp-derived minimum gap is 1053 ms (ceil(1000 / (1 - 0.05)))", logtrigger::kMinGapForClampMs == 1053u);
  ok("requested 999 ms after the last row: waits", !logtrigger::requestedRowDue(true, true, 999));
  ok("requested 1,000 ms after the last row: waits (could share the second on a 5 % slow clock)",
     !logtrigger::requestedRowDue(true, true, 1000));
  ok("requested 1,099 ms after the last row: waits", !logtrigger::requestedRowDue(true, true, 1099));
  ok("requested 1,100 ms after the last row: due", logtrigger::requestedRowDue(true, true, 1100));
  {
    // Worst case, exhaustively at 1 ms resolution: the earlier row at every fractional epoch
    // position, the corrected clock at its slowest (0.95 epoch-s per millis-s) and the gap at
    // its minimum. Every pair lands in different epoch seconds; at 1000 ms some do not.
    int sameAt1100 = 0, sameAt1000 = 0;
    for (int fracMs = 0; fracMs < 1000; ++fracMs) {
      const double a = 100.0 + fracMs / 1000.0;
      sameAt1100 += (std::floor(a) == std::floor(a + 1.100 * 0.95)) ? 1 : 0;
      sameAt1000 += (std::floor(a) == std::floor(a + 1.000 * 0.95)) ? 1 : 0;
    }
    ok("a 5 % slow epoch clock: 0 of 1000 phases share a second at the 1100 ms gap", sameAt1100 == 0);
    ok("...while the old 1000 ms gap shared a second on 50 of 1000 phases (the review's case)", sameAt1000 == 50);
  }

  std::puts("\n-- the real classifier through a 53 s wake, 1 s passes (car::Classifier, main.cpp's call) --");
  {
    car::Classifier c;
    uint32_t lastReq = 0; bool valid = false;
    std::vector<int> req;
    for (int t = 1; t <= 1200; ++t) {
      const float amps = (t >= 600 && t < 653) ? -0.6f : -0.05f;   // a 0.6 A wake for 53 s (733a's: 0.5-0.7 A)
      const State prev = c.state();
      const State now = c.update(12.60f, amps, 1.0f);
      const uint32_t ms = (uint32_t)t * 1000u;
      if (shouldRequestRow(prev, now, !c.engineOn(), valid ? ms - lastReq : kNever)) {
        req.push_back(t); lastReq = ms; valid = true;
      }
    }
    ok("two requests: the wake's start (t = 600 s) and its end (t = 653 s)", req.size() == 2 && req[0] == 600 && req[1] == 653);
  }
  {
    car::Classifier c;
    uint32_t lastReq = 0; bool valid = false;
    int during = 0, after = 0;
    for (int t = 1; t <= 900; ++t) {
      float v = 12.6f, a = -0.05f;
      if (t < 300) { v = 14.2f; a = 20.0f; }                          // driving, charging
      else if (t >= 330 && t < 360) { a = -3.0f; }                    // a shutdown load 30 s after the stop
      else if (t >= 700 && t < 740) { a = -0.8f; }                    // a wake 400 s after the stop
      const State prev = c.state();
      const State now = c.update(v, a, 1.0f);
      const uint32_t ms = (uint32_t)t * 1000u;
      if (shouldRequestRow(prev, now, !c.engineOn(), valid ? ms - lastReq : kNever)) {
        (t < 420 ? during : after)++; lastReq = ms; valid = true;
      }
    }
    ok("a load within 120 s of the engine stopping: no request (engineOn, the drive capture's tail)", during == 0);
    ok("a wake after the 120 s: both edges requested", after == 2);
  }
  {
    car::Classifier c;
    uint32_t lastReq = 0; bool valid = false;
    int n = 0;
    for (int t = 1; t <= 3600; ++t) {                                  // a load flapping every second for an hour
      const State prev = c.state();
      const State now = c.update(12.6f, (t % 2) ? -0.6f : -0.05f, 1.0f);
      const uint32_t ms = (uint32_t)t * 1000u;
      if (shouldRequestRow(prev, now, !c.engineOn(), valid ? ms - lastReq : kNever)) { ++n; lastReq = ms; valid = true; }
    }
    ok("a load flapping every 1 s for an hour: at most 360 requests (one per 10 s)", n <= 360 && n >= 350);
  }

  std::puts("\n-- an edge inside the rate limit is DEFERRED, not dropped (B5.2 review; logtrigger::EdgeLogger) --");
  {
    using logtrigger::deferredRowDue;
    ok("nothing latched: never due", !deferredRowDue(false, State::Resting, State::ParkedActive, true, 60000));
    ok("latched, 9,999 ms since the last request: waits", !deferredRowDue(true, State::Resting, State::ParkedActive, true, 9999));
    ok("latched, 10 s, Resting after a ParkedActive row: due (the wake's end)",
       deferredRowDue(true, State::Resting, State::ParkedActive, true, 10000));
    ok("latched, 10 s, ParkedActive after a Resting row: due (a wake's start)",
       deferredRowDue(true, State::ParkedActive, State::Resting, true, 10000));
    ok("latched, but back on the logged side (ParkedActive / KeyOn after a ParkedActive row): not due",
       !deferredRowDue(true, State::ParkedActive, State::ParkedActive, true, 10000)
       && !deferredRowDue(true, State::KeyOn, State::ParkedActive, true, 10000)
       && !deferredRowDue(true, State::Resting, State::Resting, true, 10000));
    ok("latched, engine on: not due", !deferredRowDue(true, State::Resting, State::ParkedActive, false, 10000));
    ok("latched, now Charging / Cranking / Unknown: not due",
       !deferredRowDue(true, State::Charging, State::Resting, true, 10000)
       && !deferredRowDue(true, State::Cranking, State::Resting, true, 10000)
       && !deferredRowDue(true, State::Unknown, State::ParkedActive, true, 10000));
  }
  {
    // The real classifier through a wake of every length from 1 to 60 s, 1 s passes. Before the latch a wake
    // under 10 s got ONE request (its start); its end waited for the next periodic row.
    int bad = 0, total = 0, spacingBad = 0;
    for (int d = 1; d <= 60; ++d) {
      car::Classifier c;
      logtrigger::EdgeLogger lg;
      std::vector<int> req;
      for (int t = 1; t <= 900; ++t) {
        const float amps = (t >= 600 && t < 600 + d) ? -0.6f : -0.05f;
        const State prev = c.state();
        const State now = c.update(12.60f, amps, 1.0f);
        if (lg.step(prev, now, !c.engineOn(), (uint32_t)t * 1000u)) req.push_back(t);
      }
      total += (int)req.size();
      for (size_t i = 1; i < req.size(); ++i) spacingBad += (req[i] - req[i - 1] < 10) ? 1 : 0;
      const int endDue = 600 + d < 610 ? 610 : 600 + d;
      const bool good = req.size() == 2 && req[0] == 600 && req[1] == endDue;
      bad += good ? 0 : 1;
    }
    ok("1-60 s wakes: exactly two requests each - the start, and the end at max(end, start + 10 s)", bad == 0 && total == 120);
    ok("...never two requests within 10 s", spacingBad == 0);
  }
  {
    // A wake that flaps back to Resting for 1 s every 7 s for 70 s (current around the 0.5 A threshold), then ends.
    car::Classifier c;
    logtrigger::EdgeLogger lg;
    std::vector<int> req;
    for (int t = 1; t <= 900; ++t) {
      const bool on = t >= 600 && t < 670 && ((t - 600) % 7) != 6;
      const State prev = c.state();
      const State now = c.update(12.60f, on ? -0.6f : -0.05f, 1.0f);
      if (lg.step(prev, now, !c.engineOn(), (uint32_t)t * 1000u)) req.push_back(t);
    }
    int spacingBad = 0;
    for (size_t i = 1; i < req.size(); ++i) spacingBad += (req[i] - req[i - 1] < 10) ? 1 : 0;
    int lastBefore = 0, firstAfter = 0;
    for (int t : req) { if (t < 670) lastBefore = t; else if (!firstAfter) firstAfter = t; }
    ok("a flapping wake: the first request is its start", !req.empty() && req[0] == 600);
    ok("...never two requests within 10 s", spacingBad == 0);
    ok("...and its final end (t = 670) is logged within 10 s of the request before it (or at once)",
       firstAfter == (lastBefore + 10 > 670 ? lastBefore + 10 : 670));
  }
  {
    car::Classifier c;
    logtrigger::EdgeLogger lg;
    int n = 0;
    for (int t = 1; t <= 3600; ++t) {
      const State prev = c.state();
      const State now = c.update(12.6f, (t % 2) ? -0.6f : -0.05f, 1.0f);
      n += lg.step(prev, now, !c.engineOn(), (uint32_t)t * 1000u) ? 1 : 0;
    }
    ok("EdgeLogger, a load flapping every 1 s for an hour: still at most 360 requests", n <= 360 && n >= 300);
  }
  {
    // The latch does not survive the engine: a suppressed edge, then a drive, gives no stale request.
    logtrigger::EdgeLogger lg;
    const bool a = lg.step(State::Resting, State::ParkedActive, true, 1000);
    const bool b = lg.step(State::ParkedActive, State::Resting, true, 3000);   // suppressed, latched
    const bool c = lg.step(State::Resting, State::Charging, false, 5000);      // engine on: latch cleared
    const bool d = lg.step(State::Charging, State::Resting, true, 200000);     // not a load edge, latch gone
    ok("a latched edge is cleared by the engine running (no stale request after a drive)", a && !b && !c && !d && !lg.latched);
  }

  std::puts("\n-- the miss model: a wake shorter than the cadence, over every phase of the 60 s grid --");
  {
    int missBefore = 0, missAfter = 0;
    for (int ph = 0; ph < 60; ++ph) {
      missBefore += wakeLogged(ph, 53, 60, false) ? 0 : 1;
      missAfter  += wakeLogged(ph, 53, 60, true) ? 0 : 1;
    }
    ok("53 s wake at 60 s, no request: missed on 7 of 60 phases (11.7 % = 1 - 53/60, the plan's ~12 %)", missBefore == 7);
    ok("...with the edge request: missed on 0 of 60", missAfter == 0);
    int miss5 = 0;
    for (int ph = 0; ph < 60; ++ph) miss5 += wakeLogged(ph, 5, 60, true) ? 0 : 1;
    ok("a 5 s wake with the request: logged on every phase too", miss5 == 0);
  }
  {
    // IN-SAMPLE REGRESSION PIN, NOT EVIDENCE: the 31 733a wakes the 10 s rest
    // capture resolved (rests.json kind 'wake', n_rows >= 2 and MEAN row
    // spacing <= 15 s, so the 368 s and 528 s wakes contain longer gaps;
    // the B5.2 round-2 reviewer's recount with EVERY gap <= 15 s gives 33
    // wakes, median 55 s, 20.5 % missed - the same conclusion),
    // duration = first..last row + one 10 s cadence (an estimate, +/- 10 s).
    // Biased long: a wake under ~10 s leaves at most one row and is not here.
    const int durs[] = {20, 20, 20, 20, 30, 30, 31, 31, 31, 50, 50, 50, 50, 51, 55, 55,
                        55, 60, 60, 62, 63, 63, 64, 64, 64, 70, 70, 72, 84, 368, 528};
    double model = 0.0;
    int missBefore = 0, missAfter = 0, cells = 0;
    for (int d : durs) {
      model += d >= 60 ? 0.0 : 1.0 - d / 60.0;
      for (int ph = 0; ph < 60; ++ph) {
        ++cells;
        missBefore += wakeLogged(ph, d, 60, false) ? 0 : 1;
        missAfter  += wakeLogged(ph, d, 60, true) ? 0 : 1;
      }
    }
    model /= 31.0;
    char buf[160];
    std::snprintf(buf, sizeof(buf), "733a's 31 resolved wakes at 60 s: max(0, 1 - d/c) averages %.1f %% (in-sample)", 100.0 * model);
    ok(buf, std::fabs(model - 0.1995) < 0.0005);
    std::snprintf(buf, sizeof(buf), "...the phase model agrees: %d of %d wake-phases missed (%.1f %%) before; %d after",
                  missBefore, cells, 100.0 * missBefore / cells, missAfter);
    ok(buf, std::fabs((double)missBefore / cells - model) < 0.002 && missAfter == 0);
  }

  std::printf("\n%s (%d failures)\n", fails ? "SOME CHECKS FAIL" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
