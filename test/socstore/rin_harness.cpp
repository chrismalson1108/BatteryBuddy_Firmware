// The Rin trend baseline through the REAL src/SocStore.cpp: a battery swap,
// the reboots that follow it, and a power cut after every single NVS write.
//
//   bash test/socstore/build.sh <out-dir> && <out-dir>/rin_harness <out-dir>
//
// rintrend_vectors.cpp proves recommission() and fold() as pure functions. What
// it cannot prove is the part that broke on paper while 0.31.1 was written:
// SocStore restored a baseline only when r25 was finite, so a cleared baseline
// came back from a reboot naming no crank, and the boot-time re-evaluation then
// seeded the NEW battery from the OLD battery's newest crank. This board resets
// about once per app sync, so "after a reboot" is "within minutes".
//
// Each boot is its own process (fork), so SocStore's statics start empty exactly
// as they do on the board, while NVS - a file here - survives. A power cut is an
// _exit() straight after the Nth NVS write has committed (NVS writes one key
// atomically), followed by the next boot.
//
// refreshRinCommissioning() and noteRinTrend() below mirror main.cpp's (which
// is Arduino-bound); mainwiring_vectors.cpp pins main.cpp's bodies to the same
// calls.

#include "SocStore.h"
#include "Preferences.h"
#include "Store.h"
#include "Log.h"

#include <sys/wait.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <string>
#include <vector>

/* ---------------------------------------------------------------- shims --- */
namespace {
std::map<std::string, std::map<std::string, std::vector<uint8_t>>> g_nvs;
std::string g_nvs_path;
uint32_t g_ms = 1000;
uint32_t g_puts = 0;
uint32_t g_cut_after = 0;   // 0 = no power cut this boot
std::string g_log;
int g_fails = 0;

void saveNvs() {
  FILE *f = fopen(g_nvs_path.c_str(), "w");
  if (!f) { perror("nvs save"); _exit(3); }
  for (auto &ns : g_nvs)
    for (auto &kv : ns.second) {
      fprintf(f, "%s %s ", ns.first.c_str(), kv.first.c_str());
      for (uint8_t b : kv.second) fprintf(f, "%02x", b);
      fprintf(f, " .\n");
    }
  fclose(f);
}
void loadNvs() {
  g_nvs.clear();
  FILE *f = fopen(g_nvs_path.c_str(), "r");
  if (!f) return;
  char ns[64], key[64], hex[512], dot[4];
  while (fscanf(f, "%63s %63s %511s %3s", ns, key, hex, dot) == 4) {
    std::vector<uint8_t> v;
    std::string h = hex;
    if (h == ".") h.clear();
    for (size_t i = 0; i + 1 < h.size(); i += 2) v.push_back((uint8_t)strtoul(h.substr(i, 2).c_str(), nullptr, 16));
    g_nvs[ns][key] = v;
  }
  fclose(f);
}
size_t put(const std::string &ns, const char *k, const void *p, size_t n) {
  g_nvs[ns][k] = std::vector<uint8_t>((const uint8_t *)p, (const uint8_t *)p + n);
  if (g_cut_after && ++g_puts == g_cut_after) {   // the power goes, this write kept
    saveNvs();
    fflush(stdout);
    _exit(77);
  }
  return n;
}
template <class T> T get(const std::string &ns, const char *k, T def) {
  auto &m = g_nvs[ns];
  auto it = m.find(k);
  if (it == m.end() || it->second.size() != sizeof(T)) return def;
  T v; memcpy(&v, it->second.data(), sizeof(T));
  return v;
}
}  // namespace

uint32_t millis() { return g_ms; }
HarnessStore Store;
HarnessLog LOG;
std::string &harnessLog() { return g_log; }

bool Preferences::begin(const char *ns, bool) { ns_ = ns; g_nvs[ns_]; return true; }
bool Preferences::clear() { g_nvs[ns_].clear(); return true; }
uint32_t Preferences::getUInt(const char *k, uint32_t d) { return get<uint32_t>(ns_, k, d); }
size_t Preferences::putUInt(const char *k, uint32_t v) { return put(ns_, k, &v, sizeof v); }
float Preferences::getFloat(const char *k, float d) { return get<float>(ns_, k, d); }
size_t Preferences::putFloat(const char *k, float v) { return put(ns_, k, &v, sizeof v); }
double Preferences::getDouble(const char *k, double d) { return get<double>(ns_, k, d); }
size_t Preferences::putDouble(const char *k, double v) { return put(ns_, k, &v, sizeof v); }
uint8_t Preferences::getUChar(const char *k, uint8_t d) { return get<uint8_t>(ns_, k, d); }
size_t Preferences::putUChar(const char *k, uint8_t v) { return put(ns_, k, &v, sizeof v); }
size_t Preferences::getBytes(const char *k, void *buf, size_t maxLen) {
  auto &m = g_nvs[ns_];
  auto it = m.find(k);
  if (it == m.end()) return 0;
  const size_t n = it->second.size() < maxLen ? it->second.size() : maxLen;
  memcpy(buf, it->second.data(), n);
  return n;
}
size_t Preferences::putBytes(const char *k, const void *buf, size_t len) { return put(ns_, k, buf, len); }

/* ------------------------------------------------------- the board's side --- */
namespace {
const float    kCca = 625.0f;
const uint32_t kOld = 1700000000u;   // the old battery's install date
const uint32_t kNew = 1790000000u;   // the new battery's: the app's replace flow
const uint32_t kT0  = 1790000000u, kDay = 86400u;
const uint32_t kNewestOld = 3;            // the board's newest crank at the re-commission: the old
                                          // battery's #3, which its SOH gate refused (never folded)
soc::Tracker g_tracker;

// main.cpp refreshRinCommissioning(), minus the two-pass date guard and the log line.
rintrend::Recommission refreshRinCommissioning(float cca, uint32_t installedAt) {
  rintrend::Baseline b = socstore::rinBaseline();
  const rintrend::Recommission c = rintrend::recommission(b, cca, installedAt, kNewestOld);
  if (c != rintrend::Recommission::Same) socstore::noteRinBaseline(b);
  return c;
}
// main.cpp noteRinTrend(): fold a gated crank into the persisted baseline.
rintrend::Verdict noteRinTrend(uint32_t seq, uint32_t epoch, float r25, float cca) {
  rintrend::Baseline b = socstore::rinBaseline();
  const rintrend::Result r = rintrend::fold(b, r25, seq, epoch, cca);
  if (r.v != rintrend::Verdict::Duplicate) socstore::noteRinBaseline(b);
  return r.v;
}
void pollStore() { g_ms += 1000; socstore::poll(g_tracker, kT0 + 10 * kDay); }

void check(const char *what, bool ok) {
  if (!ok) g_fails++;
  printf("    %-74s %s\n", what, ok ? "ok" : "FAIL");
}

/** One boot in its own process. Returns its exit status: 0 ok, 1 a check failed, 77 cut. */
int boot(const char *title, const std::function<void()> &body, uint32_t cutAfter = 0) {
  fflush(stdout);
  const pid_t pid = fork();
  if (pid == 0) {
    loadNvs();
    g_fails = 0;
    printf("  boot: %s\n", title);
    socstore::begin();
    g_puts = 0;               // count only the writes the body causes
    g_cut_after = cutAfter;
    body();
    g_cut_after = 0;
    saveNvs();
    fflush(stdout);
    _exit(g_fails ? 1 : 0);
  }
  int st = 0;
  waitpid(pid, &st, 0);
  return WIFEXITED(st) ? WEXITSTATUS(st) : 2;
}

int failures = 0;
void expectOk(int st) { if (st != 0) { failures++; printf("    ^ boot exited %d\n", st); } }

/** NVS as firmware 0.31.0 left it: the old battery, crank #2 latched a +30 % jump, no rininst key. */
void seed031() {
  g_nvs.clear();
  float r = 0.005f, cca = kCca, jump = 30.0f;
  uint32_t seq = 2, at = kT0 + kDay;
  auto &m = g_nvs["bbsoc"];
  m["rinr"].assign((uint8_t *)&r, (uint8_t *)&r + 4);
  m["rinseq"].assign((uint8_t *)&seq, (uint8_t *)&seq + 4);
  m["rinat"].assign((uint8_t *)&at, (uint8_t *)&at + 4);
  m["rincca"].assign((uint8_t *)&cca, (uint8_t *)&cca + 4);
  m["rinjump"].assign((uint8_t *)&jump, (uint8_t *)&jump + 4);
  saveNvs();
}

/** The swap reached the board and was saved: the state every cut point must converge to. */
void expectSwappedAndRecovered(const char *tag) {
  char t[128];
  snprintf(t, sizeof t, "%s: recovery boot", tag);
  expectOk(boot(t, [] {
    // Every boot re-runs the commissioning check (BLE restores the NEW date from its own NVS).
    refreshRinCommissioning(kCca, kNew);
    pollStore();
    const rintrend::Baseline &b = socstore::rinBaseline();
    check("no baseline (the old battery's is gone)", std::isnan(b.r25));
    check("no sharp-rise latch, so RawState byte 2 bit 3 is clear", !b.jumped);
    check("it names the board's newest crank at the clear (#3), not the last folded (#2)", b.seq == kNewestOld);
  }));
  snprintf(t, sizeof t, "%s: the reboot after it", tag);
  expectOk(boot(t, [] {
    refreshRinCommissioning(kCca, kNew);
    pollStore();
    check("the new date is recorded", socstore::rinBaseline().installedAt == kNew);
    check("the boot-time re-evaluation of the OLD crank #2 is not judged",
          noteRinTrend(2, kT0 + kDay, 0.0065f, kCca) == rintrend::Verdict::Duplicate);
    // The review's case: the old battery's NEWEST crank #3 was refused by the SOH
    // gate under the old commissioning and never folded; the new commissioning
    // lets it through. It was captured before the clear, so it is not judged.
    check("nor its UNFOLDED newer crank #3",
          noteRinTrend(3, kT0 + 2 * kDay, 0.0078f, kCca) == rintrend::Verdict::Duplicate);
    check("...so the new battery is not seeded from either", std::isnan(socstore::rinBaseline().r25));
  }));
}
}  // namespace

int main(int argc, char **argv) {
  const std::string dir = argc > 1 ? argv[1] : ".";
  g_nvs_path = dir + "/rin_nvs.txt";

  printf("-- upgrade from 0.31.0: the date is adopted, nothing is cleared --\n");
  seed031();
  expectOk(boot("first 0.31.1 boot, same battery", [] {
    const rintrend::Baseline &b0 = socstore::rinBaseline();
    check("the 0.31.0 baseline restores (5.0 mOhm, crank #2, latched)",
          fabsf(b0.r25 - 0.005f) < 1e-7f && b0.seq == 2 && b0.jumped && b0.installedAt == 0);
    check("the commissioning check ADOPTS the date", refreshRinCommissioning(kCca, kOld) == rintrend::Recommission::Adopted);
    pollStore();
    check("...and keeps the baseline and its latch", fabsf(socstore::rinBaseline().r25 - 0.005f) < 1e-7f
          && socstore::rinBaseline().jumped);
  }));
  expectOk(boot("reboot", [] {
    const rintrend::Baseline &b = socstore::rinBaseline();
    check("rininst survived the reboot", b.installedAt == kOld);
    check("the same battery is Same - no write", refreshRinCommissioning(kCca, kOld) == rintrend::Recommission::Same);
    check("an uncommissioned pass (0, 0) is Same", refreshRinCommissioning(0.0f, 0) == rintrend::Recommission::Same);
    check("the latch is still the board's verdict", b.jumped);
  }));

  printf("\n-- a same-rating swap: cleared at once, and it survives the reboots after --\n");
  expectOk(boot("the app commissions the new battery (625 CCA, new date)", [] {
    check("the commissioning check CLEARS", refreshRinCommissioning(kCca, kNew) == rintrend::Recommission::Cleared);
    check("the latch is clear on the SAME pass, before any NVS write",
          !socstore::rinBaseline().jumped && std::isnan(socstore::rinBaseline().r25));
    Store.held = true;   // a crank-plausible hold: the write waits
    pollStore();
    Store.held = false;
    pollStore();
  }));
  expectSwappedAndRecovered("swap");
  expectOk(boot("the new battery's first gated crank", [] {
    refreshRinCommissioning(kCca, kNew);
    // The swap cut the power: the clock restarts from its NVS floor, so this
    // crank can be stamped EARLIER than the old ones. Its seq still rises.
    check("crank #4 seeds the new baseline, even stamped before the old cranks",
          noteRinTrend(4, kT0, 0.0042f, kCca) == rintrend::Verdict::Seeded);
    pollStore();
  }));
  expectOk(boot("reboot", [] {
    const rintrend::Baseline &b = socstore::rinBaseline();
    check("the new battery's 4.2 mOhm baseline restores", fabsf(b.r25 - 0.0042f) < 1e-7f);
    check("under the new date, not latched", b.installedAt == kNew && !b.jumped);
    check("and the commissioning check is Same", refreshRinCommissioning(kCca, kNew) == rintrend::Recommission::Same);
  }));

  printf("\n-- a rating-only change (same date) clears too --\n");
  seed031();
  expectOk(boot("0.31.1 adopts the old date", [] { refreshRinCommissioning(kCca, kOld); pollStore(); }));
  expectOk(boot("the app commissions 700 CCA, same date", [] {
    check("a new rating is Cleared", refreshRinCommissioning(700.0f, kOld) == rintrend::Recommission::Cleared);
    pollStore();
  }));
  expectOk(boot("reboot", [] {
    check("the date is adopted again, nothing else", refreshRinCommissioning(700.0f, kOld) == rintrend::Recommission::Adopted);
    pollStore();
    check("no baseline, no latch", std::isnan(socstore::rinBaseline().r25) && !socstore::rinBaseline().jumped);
    check("the old crank #2 is not judged", noteRinTrend(2, kT0 + kDay, 0.0065f, 700.0f) == rintrend::Verdict::Duplicate);
    check("a new crank (#4) seeds under 700 CCA", noteRinTrend(4, kT0 + 5 * kDay, 0.0040f, 700.0f) == rintrend::Verdict::Seeded
          && socstore::rinBaseline().cca == 700.0f);
    pollStore();
  }));
  expectOk(boot("reboot", [] {
    check("the 700 CCA baseline restores and is Same",
          fabsf(socstore::rinBaseline().r25 - 0.0040f) < 1e-7f
          && refreshRinCommissioning(700.0f, kOld) == rintrend::Recommission::Same);
  }));

  printf("\n-- the swap's write cut by a power loss after each NVS key --\n");
  int cuts = 0;
  for (uint32_t k = 1; k <= 6; k++) {
    seed031();
    expectOk(boot("0.31.1 adopts the old date", [] { refreshRinCommissioning(kCca, kOld); pollStore(); }));
    char t[64];
    snprintf(t, sizeof t, "swap, power cut after write %u", k);
    const int st = boot(t, [] { refreshRinCommissioning(kCca, kNew); pollStore(); }, k);
    if (st != 77) { failures++; printf("    ^ expected a power cut, boot exited %d\n", st); continue; }
    cuts++;
    snprintf(t, sizeof t, "cut %u", k);
    expectSwappedAndRecovered(t);
  }
  {
    // A cut before the write began - the flash hold never released before the reset.
    seed031();
    expectOk(boot("0.31.1 adopts the old date", [] { refreshRinCommissioning(kCca, kOld); pollStore(); }));
    expectOk(boot("swap queued under a flash hold, reset before it released", [] {
      refreshRinCommissioning(kCca, kNew);
      Store.held = true;
      pollStore();
    }));
    expectSwappedAndRecovered("no write at all");
  }

  printf("\n-- 0.31.2: the new battery's FIRST seed, cut by a power loss after each NVS key --\n");
  for (uint32_t k = 1; k <= 6; k++) {
    seed031();
    expectOk(boot("0.31.1 adopts the old date", [] { refreshRinCommissioning(kCca, kOld); pollStore(); }));
    expectOk(boot("swap", [] { refreshRinCommissioning(kCca, kNew); pollStore(); }));
    expectOk(boot("reboot: the new date adopted", [] { refreshRinCommissioning(kCca, kNew); pollStore(); }));
    char t[64];
    snprintf(t, sizeof t, "new crank #4 seeds, power cut after write %u", k);
    const int st = boot(t, [] {
      refreshRinCommissioning(kCca, kNew);
      noteRinTrend(4, kT0, 0.0042f, kCca);
      pollStore();
    }, k);
    if (st != 77) { failures++; printf("    ^ expected a power cut, boot exited %d\n", st); continue; }
    cuts++;
    snprintf(t, sizeof t, "seed cut %u: recovery boot", k);
    expectOk(boot(t, [] {
      refreshRinCommissioning(kCca, kNew);
      noteRinTrend(4, kT0, 0.0042f, kCca);   // the boot-time evaluation of the newest crank, #4
      pollStore();
      const rintrend::Baseline &b = socstore::rinBaseline();
      check("the new battery's crank #4 is not lost: 4.2 mOhm baseline", fabsf(b.r25 - 0.0042f) < 1e-7f);
      check("...not latched, under the new date", !b.jumped && b.installedAt == kNew);
    }));
    snprintf(t, sizeof t, "seed cut %u: the reboot after it", k);
    expectOk(boot(t, [] {
      const rintrend::Baseline &b = socstore::rinBaseline();
      check("the seed survived the reboot, naming crank #4", fabsf(b.r25 - 0.0042f) < 1e-7f && b.seq == 4);
      check("and the commissioning check is Same", refreshRinCommissioning(kCca, kNew) == rintrend::Recommission::Same);
    }));
  }

  printf("\n-- 0.31.2: the clear AND the first seed in one save (one flash hold), cut after each key --\n");
  for (uint32_t k = 1; k <= 7; k++) {
    seed031();
    expectOk(boot("0.31.1 adopts the old date", [] { refreshRinCommissioning(kCca, kOld); pollStore(); }));
    char t[72];
    snprintf(t, sizeof t, "key on: swap, date, new crank #4 - one save, cut after write %u", k);
    const int st = boot(t, [] {
      Store.held = true;                       // the whole sequence lands during the hold
      refreshRinCommissioning(kCca, kNew);     // Cleared
      refreshRinCommissioning(kCca, kNew);     // Adopted
      noteRinTrend(4, kT0, 0.0042f, kCca);     // the new battery's first gated crank seeds
      pollStore();                             // held: nothing written
      Store.held = false;
      pollStore();                             // one save: cleared + seeded, over the OLD r25
    }, k);
    if (st != 77) { failures++; printf("    ^ expected a power cut, boot exited %d\n", st); continue; }
    cuts++;
    snprintf(t, sizeof t, "coalesced cut %u: recovery boot", k);
    expectOk(boot(t, [] {
      refreshRinCommissioning(kCca, kNew);
      noteRinTrend(4, kT0, 0.0042f, kCca);   // the boot-time evaluation of the newest crank
      pollStore();
      const rintrend::Baseline &b = socstore::rinBaseline();
      check("NEVER the old battery's 5.0 mOhm baseline", !(fabsf(b.r25 - 0.005f) < 1e-7f));
      check("NEVER the old battery's latch on the new one", !b.jumped);
      check("either the new seed (4.2 mOhm) or none yet", std::isnan(b.r25) || fabsf(b.r25 - 0.0042f) < 1e-7f);
    }));
  }

  printf("\n%s (%d failing boots, %d power cuts exercised)\n",
         failures ? "SOCSTORE RIN HARNESS: FAIL" : "SOCSTORE RIN HARNESS: PASS", failures, cuts);
  return failures ? 1 : 0;
}
