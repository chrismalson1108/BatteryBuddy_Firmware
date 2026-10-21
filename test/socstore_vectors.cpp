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

static int fails = 0;
static void yes(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-78s %s\n", what, got ? "ok" : "FAIL");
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

  std::printf("\n%s  (%d failure%s)\n", fails ? "FAILED" : "all vectors pass", fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
