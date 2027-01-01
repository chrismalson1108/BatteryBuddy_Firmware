// SocStore's pure rules (0.34.0, B2.6): the gains-blob version migration.
//
//   c++ -std=c++17 -O1 -Wall -Wextra -I src -o /tmp/ssv test/socstore_vectors.cpp && /tmp/ssv
//
// The NVS side - the v1 blob backed up to gains_v1 before the seeds are
// written, power cuts during the migration, the anchor keys anc_k / anc_ep
// round-tripping through a reboot and the C8 restore - runs against the REAL
// src/SocStore.cpp in the harness (test/socstore/rin_harness.cpp, step 6 of
// scripts/run_host_tests.sh). This file pins the decision those writes follow.
//
// Synthetic unit vectors. The 0.848 is 733a's learned chg[3] (estimator_state
// gains_chg, plan SOC-4); it is a fixture value, not an accuracy claim.

#include "../src/SocStore.h"
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

static int fails = 0;
static void yes(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-78s %s\n", what, got ? "ok" : "FAIL");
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
static std::string body(const std::string& s, const char* head) {
  const size_t i = s.find(head);
  if (i == std::string::npos) return "";
  const size_t j = s.find("\n}\n", i);
  return s.substr(i, j == std::string::npos ? std::string::npos : j - i);
}
static bool isSeeds(const soc::Gains& g) {
  const float c[4] = { 0.70f, 0.80f, 0.90f, 0.88f };
  for (int i = 0; i < 4; i++) if (g.chg[i] != c[i] || g.dsg[i] != 1.0f) return false;
  return true;
}

int main() {
  std::puts("-- the seeds and the version are pinned by value --------------------------");
  yes("kGainsVersion == 2", socstore::kGainsVersion == 2);
  yes("soc::Gains{} is the seed table {0.70 0.80 0.90 0.88} / {1 1 1 1}", isSeeds(soc::Gains{}));

  // 733a's learned table as 0.33 left it in NVS: chg[3] 0.880 -> 0.848.
  soc::Gains learned;
  learned.chg[3] = 0.848f;

  std::puts("\n-- a v1 blob loads as the seeds; a v2 blob is untouched ---------------------");
  {
    const socstore::GainsLoad v1 = socstore::migrateGains(1, learned);
    yes("v1 with chg[3] = 0.848 -> reset", v1.reset);
    yes("...loads as the seeds", isSeeds(v1.gains));
    const socstore::GainsLoad v0 = socstore::migrateGains(0, learned);
    yes("version 0 (below 1, a corrupt byte) -> reset to the seeds too", v0.reset && isSeeds(v0.gains));
    const socstore::GainsLoad v2 = socstore::migrateGains(2, learned);
    yes("v2 -> not reset", !v2.reset);
    yes("...kept exactly (chg[3] still 0.848)", v2.gains.chg[3] == 0.848f && v2.gains.chg[0] == 0.70f);
    const socstore::GainsLoad v9 = socstore::migrateGains(9, learned);
    yes("a newer version (9) is kept, not reset", !v9.reset && v9.gains.chg[3] == 0.848f);
    // The migrated table reads back as v2: migrating the result again changes nothing.
    const socstore::GainsLoad again = socstore::migrateGains(socstore::kGainsVersion, v1.gains);
    yes("the migrated table, stored as v2, reads back unchanged", !again.reset && isSeeds(again.gains));
  }

  std::puts("\n-- the snapshot's 0.34 fields default to 'not saved' -----------------------");
  {
    socstore::Snapshot s;
    yes("anchorKind 0 (None), anchorEpoch 0 (age unknown)", s.anchorKind == 0 && s.anchorEpoch == 0);
    yes("gainsReset false", !s.gainsReset);
  }

  std::puts("\n-- an anchored figure that has not moved is still re-stamped (fourth review, 0.50.0) --");
  {
    // poll() writes only when the figure moves 0.1 %, and applyTo() refuses a snapshot stamped over 12 h ago.
    // With an automatic zero a parked car's count is flat, so the stamp stayed at the last anchor and a reset a
    // day into a park threw the state of charge away.
    const uint32_t E = 1790000000u;
    yes("3 h since the last save, anchored: due", socstore::restampDue(true, E + 3u * 3600u, E));
    yes("2 h 59 min: not yet", !socstore::restampDue(true, E + 3u * 3600u - 60u, E));
    yes("never while unanchored: there is no figure to keep fresh", !socstore::restampDue(false, E + 86400u, E));
    yes("no clock, or nothing saved yet, or a clock behind the stamp: no", !socstore::restampDue(true, 0u, E) && !socstore::restampDue(true, E + 86400u, 0u) && !socstore::restampDue(true, E - 60u, E));
    yes("three hours is well inside the twelve applyTo() allows", socstore::kRestampAfterS * 3u < (uint32_t)socstore::kMaxRestoreAgeS);
    // A day parked: the stamp is never over 3 h 10 min old (poll looks every 10 minutes), where it was 24 h.
    uint32_t stamp = E, oldest = 0, writes = 0;
    for (uint32_t t = E; t <= E + 86400u; t += 600u) {
      if (socstore::restampDue(true, t, stamp)) { stamp = t; ++writes; }
      if (t - stamp > oldest) oldest = t - stamp;
    }
    yes("a day parked and flat: 8 stamps, and the snapshot is never more than 3 h old", writes == 8 && oldest <= 3u * 3600u);
  }

  std::puts("\n-- the figure's time asleep counts against the 12 h, through a restart too (fifth review, 0.50.0) --");
  {
    // A sleep cycle refuses a figure past 12 h asleep since its anchor (SleepCycle.h). SocStore's stamp is fresh
    // from the last full wake, so an ordinary restart brought the same figure back with that time forgotten - or
    // after the cycle had already refused it. The NVS side runs in test/socstore/rin_harness.cpp.
    const int32_t H = 3600;
    yes("no time asleep: the old rule exactly - 12 h is restored, a second more is not",
        !socstore::tooStaleToRestore(12 * H, 0u) && socstore::tooStaleToRestore(12 * H + 1, 0u) && !socstore::tooStaleToRestore(0, 0u));
    yes("an unknowable age is never restored", socstore::tooStaleToRestore(-1, 0u));
    yes("9 h asleep when saved, restarted 10 min later: restored", !socstore::tooStaleToRestore(600, 9u * 3600u));
    yes("...3 h later: the last second that is", !socstore::tooStaleToRestore(3 * H, 9u * 3600u) && socstore::tooStaleToRestore(3 * H + 1, 9u * 3600u));
    yes("a figure the cycle refused (12 h 1 min asleep) is refused here at any age", socstore::tooStaleToRestore(0, 12u * 3600u + 60u) && socstore::tooStaleToRestore(5 * H, 12u * 3600u + 60u));
    yes("a saturated tally does not wrap back to young", socstore::tooStaleToRestore(0, UINT32_MAX) && socstore::tooStaleToRestore(12 * H, UINT32_MAX));
    // The reviewer's case: 12 h asleep in all since the anchor, 7 h of it before the last full wake's save,
    // 5 h after. The carry refuses; the stamp is 5 h old.
    yes("7 h saved + a 5 h 1 min gap: refused, where the stamp alone said 5 h old", socstore::tooStaleToRestore(5 * H + 60, 7u * 3600u));

    soc::Tracker t; t.setCapacity(625.0f, 50.0f);
    yes("a tracker with no figure has no time asleep", t.uncountedS() == 0u);
    t.restoreSoc(72.0f, soc::AnchorKind::Rested12h, 1790000000u);
    yes("restoreSoc() alone starts it at 0", t.uncountedS() == 0u);
    t.restoreUncounted(9u * 3600u);
    yes("restoreUncounted() gives a resumed figure its time asleep", t.uncountedS() == 9u * 3600u);
    t.setSoc(70.0f, soc::AnchorKind::Rested12h, 1000u, 1790000000u);
    yes("a new anchor clears it", t.uncountedS() == 0u);
    t.restoreSoc(72.0f, soc::AnchorKind::Rested12h, 1790000000u); t.restoreUncounted(4000u); t.dropAnchor();
    yes("dropAnchor() clears it, and a later restore does not find it again", t.uncountedS() == 0u && (t.restoreSoc(60.0f, soc::AnchorKind::Rested65, 0u), t.uncountedS() == 0u));

    const std::string c = readAll("src/SocStore.cpp");
    const std::string apply = body(c, "bool applyTo(soc::Tracker &t, uint32_t nowEpoch) {"), save = body(c, "bool saveNow(const soc::Tracker &t, uint32_t nowEpoch) {");
    yes("applyTo() refuses on the age and the saved time asleep together, before it restores",
        before(apply, "if (tooStaleToRestore(age, snap_.uncountedS)) {", "t.restoreSoc(snap_.soc, (soc::AnchorKind)snap_.anchorKind, snap_.anchorEpoch);"));
    yes("...and gives the restored tracker the saved tally, not the tally plus the gap", has(apply, "t.restoreUncounted(snap_.uncountedS);"));
    yes("saveNow() writes it before the stamp, and both before the magic",
        before(save, "prefs.putUInt(kUnc, t.uncountedS())", "prefs.putUInt(kAt, nowEpoch)") && before(save, "prefs.putUInt(kAt, nowEpoch)", "prefs.putUInt(kMagic, kMagicV1)"));
    yes("begin() reads it only when the key is there (an absent key logs an error)", has(c, "snap_.uncountedS = prefs.isKey(kUnc) ? prefs.getUInt(kUnc, 0) : 0u;"));
    yes("clear() removes it", has(body(c, "bool clear() {"), "kUnc,"));
    const std::string m = readAll("src/main.cpp"), sa = readAll("src/SleepAuto.cpp"), sh = readAll("src/SleepAuto.h");
    yes("main.cpp: a figure resumed from the sleep cycle takes its time asleep with it",
        before(m, "g_soc.restoreSoc(n.soc, static_cast<soc::AnchorKind>(n.kind), n.epoch);", "g_soc.restoreUncounted(n.uncountedS);"));
    yes("...and tells the cycle the tracker's own tally each pass", before(m, "n.uncountedS = g_soc.uncountedS();", "SleepAuto.noteSoc(n);"));
    yes("SleepAuto keeps no copy of its own: an ordinary restart lost it there", !has(sa, "soc_uncounted_s_") && !has(sh, "soc_uncounted_s_"));
  }

  std::puts("\n-- a stamp ahead of the clock is written again at once (fifth review, 0.50.0) --");
  {
    // A clock that ran fast through a sleep, the wake's first save stamped with it, and a phone's SetTime that
    // sets the clock back: a restart before the next periodic save found the stamp in the future.
    const uint32_t E = 1790000000u;
    yes("6,912 s ahead (4 days at 2 % fast): rewrite", socstore::stampAhead(true, E, E + 6912u));
    yes("61 s ahead: rewrite; 60 s: left (a sync's own rounding is not a step)", socstore::stampAhead(true, E, E + 61u) && !socstore::stampAhead(true, E, E + 60u));
    yes("a stamp behind the clock, or equal to it, is the ordinary case", !socstore::stampAhead(true, E, E) && !socstore::stampAhead(true, E + 3600u, E));
    yes("never while unanchored, and never with no clock", !socstore::stampAhead(false, E, E + 6912u) && !socstore::stampAhead(true, 0u, E));
    yes("nothing saved yet (stamp 0) is not ahead", !socstore::stampAhead(true, E, 0u));
    yes("the minute is far inside what a restore tolerates (900 s)", socstore::kStampAheadS < 900u);
    const std::string c = readAll("src/SocStore.cpp");
    const std::string poll = body(c, "void poll(const soc::Tracker &t, uint32_t nowEpoch) {");
    yes("poll(): after the unanchored guard and the flash hold, before the ten-minute cadence",
        before(poll, "if (!t.anchored() && restored_ && snap_.anchored) return;", "if (t.anchored() && (stamp_due_ || stampAhead(true, nowEpoch, last_save_epoch_))")
        && before(poll, "if (Store.flashHeld()) return;", "if (t.anchored() && (stamp_due_ || stampAhead(true, nowEpoch, last_save_epoch_))")
        && before(poll, "if (t.anchored() && (stamp_due_ || stampAhead(true, nowEpoch, last_save_epoch_))", "if (last_save_ms_ && (now - last_save_ms_) < kSaveIntervalMs) return;"));
    yes("...on its own retry clock, not the save's that made the stamp", has(poll, "(!stamp_try_ms_ || (now - stamp_try_ms_) >= kRefusedRetryMs)") && has(poll, "stamp_try_ms_ = now ? now : 1u;"));
  }

  std::puts("\n-- a clock stepped FORWARD re-stamps too (sixth review, 0.50.0) --");
  {
    // The fifth review's fix saw only a clock set back. Three weeks asleep on an oscillator 1 % slow leaves the
    // clock five hours behind; the phone steps it forward, and the save made a second earlier reads five hours
    // old. tooStaleToRestore() then added that to the figure's eight hours asleep and refused a current figure.
    const uint32_t E = 1790000000u;
    yes("50 ms on, the clock 5 h on: a step", socstore::clockStepped(E, E + 5u * 3600u, 50u));
    yes("50 ms on, the clock 6,912 s back: a step", socstore::clockStepped(E + 6912u, E, 50u));
    yes("the clock moving with millis() is not: 50 ms, 10 min, a day", !socstore::clockStepped(E, E, 50u) && !socstore::clockStepped(E, E + 600u, 600000u) && !socstore::clockStepped(E, E + 86400u, 86400000u));
    yes("a minute either way is allowed for (a sync's rounding, the drift correction)", !socstore::clockStepped(E, E + 60u, 0u) && !socstore::clockStepped(E + 60u, E, 0u) && socstore::clockStepped(E, E + 61u, 0u) && socstore::clockStepped(E + 61u, E, 0u));
    yes("the clock set for the first time is a step: a stamp of 0 has no usable age", socstore::clockStepped(0u, E, 50u));
    yes("no clock now: nothing to stamp with", !socstore::clockStepped(E, 0u, 50u) && !socstore::clockStepped(0u, 0u, 50u));
    yes("(what it prevents: 8 h asleep and a stamp 5 h behind the corrected clock was refused)", socstore::tooStaleToRestore(5 * 3600, 8u * 3600u) && !socstore::tooStaleToRestore(11, 8u * 3600u));
    const std::string c = readAll("src/SocStore.cpp");
    const std::string poll = body(c, "void poll(const soc::Tracker &t, uint32_t nowEpoch) {");
    yes("poll() watches the clock ahead of every guard, and latches a step",
        before(poll, "if (clockStepped(poll_epoch_, nowEpoch, now - poll_ms_)) stamp_due_ = true;", "pollRin(now);")
        && before(poll, "if (clockStepped(poll_epoch_, nowEpoch, now - poll_ms_)) stamp_due_ = true;", "if (!t.anchored() && restored_ && snap_.anchored) return;"));
    yes("...acts on it where a save is allowed, with the backward case", has(poll, "if (t.anchored() && (stamp_due_ || stampAhead(true, nowEpoch, last_save_epoch_))"));
    yes("...and only a save that landed clears the latch", has(body(c, "bool saveNow(const soc::Tracker &t, uint32_t nowEpoch) {"), "stamp_due_ = false;   // the snapshot carries this clock now"));
  }

  std::printf("\n%s  (%d failure%s)\n", fails ? "FAILED" : "all vectors pass", fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
