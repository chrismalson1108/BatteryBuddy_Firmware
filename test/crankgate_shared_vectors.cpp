// The crank gate (src/CrankGate.h) on EVERY crank record both boards ever stored - the app repo's shared
// vector __tests__/fixtures/shared/crankGateVectors.json (plan B4.7 SOH-1; the #79 vector plan B2.4 deferred
// so that no vector ever asserted the sign-blind bug).
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/crankgate_shared_vectors.cpp -o /tmp/cgs && /tmp/cgs
//
// IN-SAMPLE REGRESSION PINS, not accuracy evidence: 733a #1-95 and 7402 #1-10 as gate() sees them (i_at_vmin
// in mA, v_rest and v_min in uV), with the 0.34.0 verdict. The app's isAdmissibleCrankRecord keeps exactly the
// records this keeps (__tests__/crankGateShared.test.ts), and scripts/check_shared_vectors.py --app compares
// the canonical text below with the app's JSON.
#include "../src/CrankGate.h"
#include "shared_vectors.h"
#include "shared_util.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

static const char* kSharedSha = "ef805621fb9254205dfcfae32440d97fb4decce2b201cd5e78e85ca7fdb0a853";  // shared: crankGateVectors.json

static int fails = 0;
static void yes(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-78s %s\n", what, got ? "ok" : "FAIL");
}
static void eq(const char* what, long got, long want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-78s got %-6ld want %-6ld %s\n", what, got, want, ok ? "ok" : "FAIL");
}

static const char* word(crank::Reject r) {
  switch (r) {
    case crank::Reject::None:           return "none";
    case crank::Reject::NoStarter:      return "no-starter";
    case crank::Reject::EngineRunning:  return "engine-running";
    case crank::Reject::ImpossibleVmin: return "impossible-vmin";
    case crank::Reject::ChargeNotDraw:  return "charge-not-draw";
  }
  return "?";
}

// The sign-blind gate every firmware before 0.34.0 shipped, kept here only to count what the fix changes.
static crank::Reject oldGate(float i, float vRest, float vMin) {
  if (!(std::fabs(i) >= crank::kMinCrankAmps)) return crank::Reject::NoStarter;
  if (std::isfinite(vRest) && vRest > crank::kMaxCrankRestV) return crank::Reject::EngineRunning;
  if (!std::isfinite(vMin) || vMin < crank::kMinCrankVminV) return crank::Reject::ImpossibleVmin;
  return crank::Reject::None;
}

int main() {
  yes("crankGateVectors: the canonical text hashes to kSharedSha",
      sharedv::sha256Hex(shared::kCanon_crankGateVectors) == kSharedSha);
  const auto rows = sharedv::lines(shared::kCanon_crankGateVectors);
  yes("first line is the format", !rows.empty() && rows[0] == "bb-shared/crankGateVectors/1");

  long n = 0, n733 = 0, n7402 = 0, mismatches = 0, changed = 0, kept = 0, startsLost = 0;
  std::string changedSeqs;
  for (size_t k = 1; k < rows.size(); ++k) {
    const auto f = sharedv::split(rows[k], ',');
    if (f.size() != 7 || f[0] != "G") { fails++; std::printf("FAIL bad row %s\n", rows[k].c_str()); continue; }
    ++n;
    (f[1] == "733a" ? n733 : n7402)++;
    const long seq = (long)sharedv::num(f[2]);
    // The board holds floats: the canonical integers back to the float the gate compares.
    const float i = (float)(sharedv::num(f[3]) / 1000.0);
    const float vr = (float)(sharedv::num(f[4]) / 1e6), vm = (float)(sharedv::num(f[5]) / 1e6);
    const crank::Reject now = crank::gate(i, vr, vm), before = oldGate(i, vr, vm);
    if (f[6] != word(now)) {
      ++mismatches;
      std::printf("FAIL %s #%ld: gate says %s, the vector says %s\n", f[1].c_str(), seq, word(now), f[6].c_str());
    }
    if (now == crank::Reject::None) ++kept;
    if (now != before) {
      ++changed;
      changedSeqs += f[1] + "#" + std::to_string(seq) + " ";
      // A real start is a kept record that the OLD gate also kept: the fix may only remove records the old
      // gate admitted, and only ones whose current flows INTO the battery.
      if (before == crank::Reject::None && now != crank::Reject::ChargeNotDraw) ++startsLost;
    }
  }
  std::printf("    changed by the 0.34.0 sign fix: %s\n", changedSeqs.c_str());
  eq("105 records: 733a #1-95 and 7402 #1-10", n, 105);
  eq("...95 on 733a", n733, 95);
  eq("...10 on 7402", n7402, 10);
  eq("the 0.34.0 gate agrees with every recorded verdict", mismatches, 0);
  eq("exactly six records change, all to current-into-battery", changed, 6);
  yes("...and they are 733a #79-84 (the 10-18 ground test, +1200 A)",
      changedSeqs == "733a#79 733a#80 733a#81 733a#82 733a#83 733a#84 ");
  eq("no real start is lost", startsLost, 0);
  eq("records kept: 89 real 733a starts + the Falcon's #4, #9, #10", kept, 92);

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
