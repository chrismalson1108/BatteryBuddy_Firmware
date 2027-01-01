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
std::string g_refuse_key;   // a key whose every write fails (returns 0, stores nothing)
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
  if (!g_refuse_key.empty() && g_refuse_key == k) return 0;   // NVS refused it: nothing written
  g_nvs[ns][k] = std::vector<uint8_t>((const uint8_t *)p, (const uint8_t *)p + n);
  if (g_cut_after && ++g_puts == g_cut_after) {   // the power goes, this write kept
    saveNvs();
    fflush(stdout);
    _exit(77);
  }
  return n;
}
// A remove commits on its own like a put, so it counts towards a power cut too
// (B3.6: clear() removes key by key and must survive a cut after any one).
bool erase(const std::string &ns, const char *k) {
  if (!g_refuse_key.empty() && g_refuse_key == k) return false;   // NVS refused it: nothing removed
  if (!g_nvs[ns].erase(k)) return false;                          // ESP32: absent key -> false
  if (g_cut_after && ++g_puts == g_cut_after) {
    saveNvs();
    fflush(stdout);
    _exit(77);
  }
  return true;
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
// A whole-namespace erase also commits on its own; counted as one write, so a
// cut can land straight after it (SocStore no longer calls it - B3.6 - but a
// return to clear()-then-put would be caught by the clear() cut boots below).
bool Preferences::clear() {
  g_nvs[ns_].clear();
  if (g_cut_after && ++g_puts == g_cut_after) { saveNvs(); fflush(stdout); _exit(77); }
  return true;
}
bool Preferences::remove(const char *k) { return erase(ns_, k); }
bool Preferences::isKey(const char *k) { return g_nvs[ns_].count(k) != 0; }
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
rintrend::Verdict noteRinTrend(uint32_t seq, uint32_t epoch, float r25, float cca, float tempC = NAN) {
  rintrend::Baseline b = socstore::rinBaseline();
  const rintrend::Result r = rintrend::fold(b, r25, seq, epoch, cca, tempC);
  if (r.v != rintrend::Verdict::Duplicate) socstore::noteRinBaseline(b);
  return r.v;
}
void pollStore() { g_ms += 1000; socstore::poll(g_tracker, kT0 + 10 * kDay); }

void check(const char *what, bool ok) {
  if (!ok) g_fails++;
  printf("    %-74s %s\n", what, ok ? "ok" : "FAIL");
}

/** One boot in its own process. Returns its exit status: 0 ok, 1 a check failed, 77 cut. */
int boot(const char *title, const std::function<void()> &body, uint32_t cutAfter = 0, bool sleepWake = false) {
  fflush(stdout);
  const pid_t pid = fork();
  if (pid == 0) {
    loadNvs();
    g_fails = 0;
    printf("  boot: %s\n", title);
    if (sleepWake) socstore::skipBootCount();   // main.cpp, on a sleep cycle's timed wake (0.48.0)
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

/** A boot whose power cut can land inside socstore::begin() (the gains migration runs there). */
int bootCutInBegin(const char *title, uint32_t cutAfter, const std::function<void()> &body = [] {}) {
  fflush(stdout);
  const pid_t pid = fork();
  if (pid == 0) {
    loadNvs();
    g_fails = 0;
    printf("  boot: %s\n", title);
    g_puts = 0;
    g_cut_after = cutAfter;   // counts begin()'s own writes: boots, then the migration
    socstore::begin();
    g_cut_after = 0;
    body();
    saveNvs();
    fflush(stdout);
    _exit(g_fails ? 1 : 0);
  }
  int st = 0;
  waitpid(pid, &st, 0);
  return WIFEXITED(st) ? WEXITSTATUS(st) : 2;
}

template <class T> void putRaw(const char *k, const T &v) {
  g_nvs["bbsoc"][k].assign((const uint8_t *)&v, (const uint8_t *)&v + sizeof(T));
}
std::vector<uint8_t> nvsKey(const char *k) {
  auto &m = g_nvs["bbsoc"];
  auto it = m.find(k);
  return it == m.end() ? std::vector<uint8_t>() : it->second;
}
// A v1 table as 0.33 could leave it. chg[3] 0.848 is 733a's real learned value
// (0.880 -> 0.848, plan SOC-4; its only learned gain in estimator_state.json).
// dsg[2] 0.97 is SYNTHETIC - 733a's gains_dsg are [1,1,1,1] in all 605 non-null
// reads - so the dsg half of the gains_v1 copy is checked byte for byte too.
const float kV1Chg[4] = { 0.70f, 0.80f, 0.90f, 0.848f };
const float kV1Dsg[4] = { 1.00f, 1.00f, 0.97f, 1.00f };
const uint32_t kSavedAt = kT0 + 10 * kDay - 600;   // ten minutes before pollStore's clock

/** NVS as firmware 0.33.0 left it: an anchored SOC, learned v1 gains, no gver / anc_k / anc_ep keys. */
void seed033() {
  g_nvs.clear();
  putRaw("magic", (uint32_t)0x534F4301);
  putRaw("soc", 83.3f);
  putRaw("anch", (uint8_t)1);
  g_nvs["bbsoc"]["chg"].assign((const uint8_t *)kV1Chg, (const uint8_t *)kV1Chg + 16);
  g_nvs["bbsoc"]["dsg"].assign((const uint8_t *)kV1Dsg, (const uint8_t *)kV1Dsg + 16);
  putRaw("tripc", 1200.0);
  putRaw("tripd", -300.0);
  putRaw("at", kSavedAt);
  putRaw("boots", (uint32_t)40);
  saveNvs();
}
bool isSeeds(const soc::Gains &g) {
  const float c[4] = { 0.70f, 0.80f, 0.90f, 0.88f };
  for (int i = 0; i < 4; i++) if (g.chg[i] != c[i] || g.dsg[i] != 1.0f) return false;
  return true;
}
bool backupIsV1() {
  const std::vector<uint8_t> b = nvsKey("gains_v1");
  return b.size() == 32 && memcmp(b.data(), kV1Chg, 16) == 0 && memcmp(b.data() + 16, kV1Dsg, 16) == 0;
}
bool nvsGainsAreSeeds() {
  soc::Gains g;
  const std::vector<uint8_t> c = nvsKey("chg"), d = nvsKey("dsg");
  return c.size() == 16 && d.size() == 16 && memcmp(c.data(), g.chg, 16) == 0 && memcmp(d.data(), g.dsg, 16) == 0;
}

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

/** NVS as 0.40.0 leaves battery A after it learned its rNew (4.2 mOhm) under date kNew. */
void seedLearned(uint8_t rinn, float rinnew, float r25) {
  g_nvs.clear();
  putRaw("rinr", r25);
  putRaw("rinseq", (uint32_t)30);
  putRaw("rinat", kT0 + 30 * kDay);
  putRaw("rininst", kNew);
  putRaw("rincca", kCca);
  putRaw("rinjump", (float)NAN);
  putRaw("rint", 20.0f);
  putRaw("rinn", rinn);
  putRaw("rinnew", rinnew);
  saveNvs();
}
const uint32_t kNew2 = kNew + 400 * kDay;   // battery B's install date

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
  for (uint32_t k = 1; k <= 9; k++) {   // 0.40.0: nine Rin keys (rint, rinn, rinnew)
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
  for (uint32_t k = 1; k <= 9; k++) {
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
  for (uint32_t k = 1; k <= 10; k++) {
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

  /* ================================================================== *
   * 0.40.0 (req #14): a new battery learns its R_new across reboots
   * ================================================================== */
  printf("\n-- 0.40.0: the learning state (rinn, rinnew, rint) survives every reboot --\n");
  seed031();
  expectOk(boot("0.31 NVS, first 0.40 boot", [] {
    const rintrend::Baseline &b = socstore::rinBaseline();
    check("a pre-0.40 baseline is warmed up and not learning (no rinn key)",
          b.meanN == rintrend::kNewReadings && !b.learnNew);
    check("...its temperature is unknown (no rint key)", std::isnan(b.tempC));
    refreshRinCommissioning(kCca, kOld); pollStore();
  }));
  expectOk(boot("swap: a new install date", [] {
    check("Cleared", refreshRinCommissioning(kCca, kNew) == rintrend::Recommission::Cleared);
    pollStore();
  }));
  expectOk(boot("reboot before the new battery has cranked", [] {
    const rintrend::Baseline &b = socstore::rinBaseline();
    check("armed with no r25: learning restored beside a NaN baseline", b.learnNew && std::isnan(b.r25));
    refreshRinCommissioning(kCca, kNew);
    for (uint32_t i = 0; i < 5; i++) noteRinTrend(4 + i, kT0 + i * kDay, 0.0040f + 0.0001f * i, kCca, 20.0f);
    pollStore();
  }));
  expectOk(boot("reboot after 5 cranks", [] {
    const rintrend::Baseline &b = socstore::rinBaseline();
    check("meanN 5, learning, r25 the mean 4.2 mOhm, tempC 20 restored",
          b.meanN == 5 && b.learnNew && fabsf(b.r25 - 0.0042f) < 1e-7f && fabsf(b.tempC - 20.0f) < 1e-4f);
    check("rNew not yet learned", std::isnan(b.rNew) && rintrend::rNewOf(b, kCca) == est::rNewRuleOfThumb(kCca));
    for (uint32_t i = 5; i < 20; i++) noteRinTrend(4 + i, kT0 + i * kDay, 0.0042f, kCca, 20.0f);
    pollStore();
  }));
  expectOk(boot("reboot after 20 cranks", [] {
    const rintrend::Baseline &b = socstore::rinBaseline();
    check("meanN 20, learning over, rNew 4.2 mOhm restored", b.meanN == rintrend::kNewReadings && !b.learnNew && fabsf(b.rNew - 0.0042f) < 1e-6f);
    check("rNewOf returns the learned value", fabsf(rintrend::rNewOf(b, kCca) - 0.0042f) < 1e-6f);
    noteRinTrend(30, kT0 + 30 * kDay, 0.0062f, kCca, 21.0f);   // +48 %: a jump, and the EMA takes 5 %
    pollStore();
  }));
  expectOk(boot("reboot after the 21st crank", [] {
    const rintrend::Baseline &b = socstore::rinBaseline();
    check("the 5 % EMA moved r25 (4.30 mOhm), rNew held", fabsf(b.r25 - 0.0043f) < 1e-6f && fabsf(b.rNew - 0.0042f) < 1e-6f);
    check("...the jump latched", b.jumped);
  }));
  expectOk(boot("a learned count with no usable rNew is not trusted", [] {
    putRaw("rinnew", (float)NAN);
  }));
  expectOk(boot("reboot: back to the rule of thumb", [] {
    const rintrend::Baseline &b = socstore::rinBaseline();
    check("without a usable rinnew: the rule of thumb", std::isnan(b.rNew)
          && rintrend::rNewOf(b, kCca) == est::rNewRuleOfThumb(kCca));
  }));
  expectOk(boot("clear() removes the 0.40 keys", [] {
    check("clear() succeeds", socstore::clear());
    check("rint, rinn, rinnew gone", nvsKey("rint").empty() && nvsKey("rinn").empty() && nvsKey("rinnew").empty());
  }));

  printf("\n-- 0.40.0: a swap's save cut after each key never hands battery A's rNew to battery B --\n");
  for (uint32_t k = 1; k <= 9; k++) {
    seedLearned(rintrend::kNewReadings, 0.0042f, 0.0043f);
    char t[72];
    snprintf(t, sizeof t, "swap A -> B, power cut after write %u", k);
    const int st = boot(t, [] { refreshRinCommissioning(kCca, kNew2); pollStore(); }, k);
    if (st != 77) { failures++; printf("    ^ expected a power cut, boot exited %d\n", st); continue; }
    cuts++;
    snprintf(t, sizeof t, "swap cut %u: recovery boot, two passes", k);
    expectOk(boot(t, [] {
      refreshRinCommissioning(kCca, kNew2);
      refreshRinCommissioning(kCca, kNew2);
      pollStore();
      const rintrend::Baseline &b = socstore::rinBaseline();
      check("NEVER battery A's 4.2 mOhm rNew under battery B", !(fabsf(rintrend::rNewOf(b, kCca) - 0.0042f) < 1e-6f));
      check("battery B is learning its own", b.learnNew && b.installedAt == kNew2);
    }));
  }

  printf("\n-- 0.40.0: the 20th crank's save cut after each key: the rNew is not lost for good --\n");
  for (uint32_t k = 1; k <= 9; k++) {
    seedLearned((uint8_t)(19 | 0x80), (float)NAN, 0.0042f);
    char t[72];
    snprintf(t, sizeof t, "crank #31 freezes rNew, power cut after write %u", k);
    const int st = boot(t, [] {
      refreshRinCommissioning(kCca, kNew);
      noteRinTrend(31, kT0 + 31 * kDay, 0.0042f, kCca, 20.0f);
      pollStore();
    }, k);
    if (st != 77) { failures++; printf("    ^ expected a power cut, boot exited %d\n", st); continue; }
    cuts++;
    snprintf(t, sizeof t, "freeze cut %u: recovery, the boot re-evaluation and one more crank", k);
    expectOk(boot(t, [] {
      refreshRinCommissioning(kCca, kNew);
      noteRinTrend(31, kT0 + 31 * kDay, 0.0042f, kCca, 20.0f);
      noteRinTrend(32, kT0 + 32 * kDay, 0.0042f, kCca, 20.0f);
      pollStore();
      const rintrend::Baseline &b = socstore::rinBaseline();
      check("rNew learned (4.2 mOhm), not the rule of thumb for ever",
            !b.learnNew && fabsf(rintrend::rNewOf(b, kCca) - 0.0042f) < 1e-6f);
    }));
  }

  /* ================================================================== *
   * 0.34.0 B2.6: gains-blob version 2 (D8, C28), the anchor keys, C8
   * ================================================================== */
  printf("\n-- 0.34.0: a v1 gains blob loads as the seeds, and is kept in gains_v1 --\n");
  seed033();
  expectOk(boot("first 0.34.0 boot over 0.33.0's NVS", [] {
    const socstore::Snapshot &s = socstore::snapshot();
    check("the snapshot restores (83.3 %, anchored)", socstore::restored() && s.anchored && fabsf(s.soc - 83.3f) < 1e-4f);
    check("gains version at boot read as 1 (no gver key)", s.gainsVersion == 1);
    check("the learned v1 gains (chg[3] 0.848) load as the SEEDS", isSeeds(s.gains) && s.gainsReset);
    check("NVS gains_v1 holds the v1 chg[4] + dsg[4] byte for byte (C28)", backupIsV1());
    check("NVS chg/dsg now hold the seeds", nvsGainsAreSeeds());
    check("NVS gver = 2", nvsKey("gver").size() == 1 && nvsKey("gver")[0] == 2);
    check("the discarded values are LOGged (chg 0.848)", harnessLog().find("0.848") != std::string::npos);
    check("no anc_k / anc_ep in a 0.33 snapshot: kind None, epoch 0", s.anchorKind == 0 && s.anchorEpoch == 0);
    g_tracker.setCapacity(640.0f, 50.0f);
    check("applyTo resumes it (saved 10 min ago)", socstore::applyTo(g_tracker, kT0 + 10 * kDay));
    check("...reported as restored: kind bit 0 (C8)", g_tracker.anchorRestored() && g_tracker.wireKindBit() == 0);
    check("...age unknown (no anc_ep): code 63 even with a synced clock",
          g_tracker.wireAgeCode(5000u, kT0 + 10 * kDay, true) == 63);
    check("...the tracker counts with the seeds", isSeeds(g_tracker.gains()));
    harnessLog().clear();
    socstore::printStatus(kT0 + 10 * kDay);
    check("console `soc` prints the gains_v1 backup", harnessLog().find("gains_v1 backup chg") != std::string::npos
          && harnessLog().find("0.848") != std::string::npos);
  }));
  expectOk(boot("reboot: v2 now, nothing reset again", [] {
    const socstore::Snapshot &s = socstore::snapshot();
    check("gains version at boot 2, not reset", s.gainsVersion == 2 && !s.gainsReset);
    check("the seeds read back as v2", isSeeds(s.gains));
    check("gains_v1 is still the v1 values", backupIsV1());
  }));

  printf("\n-- 0.34.0: a v2 blob is untouched, and gets no backup --\n");
  seed033();
  putRaw("gver", (uint8_t)2);
  saveNvs();
  expectOk(boot("a v2 blob holding non-seed gains", [] {
    const socstore::Snapshot &s = socstore::snapshot();
    check("not reset: chg[3] is still 0.848", !s.gainsReset && s.gains.chg[3] == 0.848f && s.gains.dsg[2] == 0.97f);
    check("no gains_v1 key written", nvsKey("gains_v1").empty());
  }));

  printf("\n-- 0.34.0: the gains_v1 backup write FAILS: nothing migrates, and the next boot retries --\n");
  // The review's case: putBytes(gains_v1) refused (a nearly full NVS) while the
  // smaller writes succeed. saveNow() used to write gver = 2 over the still-v1
  // chg/dsg, so the next boot kept 0.848 for ever with no backup.
  seed033();
  g_refuse_key = "gains_v1";
  expectOk(boot("0.34.0 boot over 0.33.0, NVS refuses gains_v1; applyTo, saveNow, poll", [] {
    const socstore::Snapshot &s = socstore::snapshot();
    check("gains version at boot 1, NOT reset", s.gainsVersion == 1 && !s.gainsReset);
    check("the v1 gains stay in use (chg[3] 0.848, dsg[2] 0.97)", s.gains.chg[3] == 0.848f && s.gains.dsg[2] == 0.97f);
    check("no gains_v1 key", nvsKey("gains_v1").empty());
    check("the failure is LOGged", harnessLog().find("backup to gains_v1 failed") != std::string::npos);
    g_tracker.setCapacity(640.0f, 50.0f);
    check("applyTo resumes it", socstore::applyTo(g_tracker, kT0 + 10 * kDay));
    check("...counting with the v1 gains", g_tracker.gains().chg[3] == 0.848f);
    check("saveNow lands", socstore::saveNow(g_tracker, kT0 + 10 * kDay));
    g_ms += socstore::kSaveIntervalMs + 1;
    g_tracker.setSoc(70.0f, soc::AnchorKind::Rested12h, millis(), kT0 + 10 * kDay);   // moves SOC: poll saves
    socstore::poll(g_tracker, kT0 + 10 * kDay + 601);
    check("...and the periodic save landed too", socstore::lastSaveEpoch() == kT0 + 10 * kDay + 601);
    check("after both saves: NO gver in NVS (the next boot must migrate)", nvsKey("gver").empty());
    check("...and NVS chg/dsg still hold the v1 bytes, untouched",
          nvsKey("chg").size() == 16 && memcmp(nvsKey("chg").data(), kV1Chg, 16) == 0
          && nvsKey("dsg").size() == 16 && memcmp(nvsKey("dsg").data(), kV1Dsg, 16) == 0);
    harnessLog().clear();
    socstore::printStatus(kT0 + 10 * kDay);
    check("console `soc` says the v1 gains were KEPT, not reset", harnessLog().find("v1 KEPT") != std::string::npos);
  }));
  g_refuse_key.clear();
  expectOk(boot("healthy reboot: the migration retries and lands", [] {
    const socstore::Snapshot &s = socstore::snapshot();
    check("gains version at boot read as 1 again, and reset this time", s.gainsVersion == 1 && s.gainsReset);
    check("the seeds are active", isSeeds(s.gains));
    check("gains_v1 holds the v1 chg[4] + dsg[4] byte for byte", backupIsV1());
    check("NVS chg/dsg are the seeds and gver is 2",
          nvsGainsAreSeeds() && nvsKey("gver").size() == 1 && nvsKey("gver")[0] == 2);
  }));
  expectOk(boot("reboot: v2, not reset again; a bench clear() keeps gains_v1", [] {
    const socstore::Snapshot &s = socstore::snapshot();
    check("gains version at boot 2, not reset", s.gainsVersion == 2 && !s.gainsReset && isSeeds(s.gains));
    check("clear() succeeds", socstore::clear());
    check("...the snapshot is gone (no magic, no gver)", nvsKey("magic").empty() && nvsKey("gver").empty());
    check("...but gains_v1 is still the v1 values (C28)", backupIsV1());
  }));

  // The same refusal, but a save from a tracker that never had applyTo (it holds
  // the seeds): the un-backed-up v1 blob is the ONLY copy, so it must not be
  // overwritten - with seeds or anything else.
  seed033();
  g_refuse_key = "gains_v1";
  expectOk(boot("NVS refuses gains_v1; saveNow from a tracker that holds the seeds", [] {
    soc::Tracker fresh;
    check("the fresh tracker holds the seeds", isSeeds(fresh.gains()));
    socstore::saveNow(fresh, kT0 + 10 * kDay);
    check("NVS chg/dsg still hold the v1 bytes - never the seeds without a backup",
          nvsKey("chg").size() == 16 && memcmp(nvsKey("chg").data(), kV1Chg, 16) == 0
          && nvsKey("dsg").size() == 16 && memcmp(nvsKey("dsg").data(), kV1Dsg, 16) == 0);
    check("...and no gver", nvsKey("gver").empty());
  }));
  g_refuse_key.clear();
  expectOk(boot("healthy reboot: the real v1 values reach gains_v1", [] {
    check("gains_v1 holds the v1 chg[4] + dsg[4] byte for byte", backupIsV1());
    check("the seeds are active and gver is 2",
          isSeeds(socstore::snapshot().gains) && nvsKey("gver").size() == 1 && nvsKey("gver")[0] == 2);
  }));

  printf("\n-- 0.34.0 (B2.6 review): clear() never deletes un-backed-up v1 gains --\n");
  // gains_v2_ false (the boot's gains_v1 write failed): chg/dsg are the only
  // copy. The old clear() wiped them, and the next boot wrote the seeds as v2.
  seed033();
  g_refuse_key = "gains_v1";
  expectOk(boot("NVS still refuses gains_v1: clear() refuses and clears nothing", [] {
    harnessLog().clear();
    check("clear() returns false", !socstore::clear());
    check("...the refusal is LOGged", harnessLog().find("clear REFUSED") != std::string::npos);
    check("...the snapshot is still there (magic kept)", !nvsKey("magic").empty());
    check("...and chg/dsg still hold the v1 bytes",
          nvsKey("chg").size() == 16 && memcmp(nvsKey("chg").data(), kV1Chg, 16) == 0
          && nvsKey("dsg").size() == 16 && memcmp(nvsKey("dsg").data(), kV1Dsg, 16) == 0);
  }));
  expectOk(boot("boot-time backup failed, NVS healthy again by the clear: clear() backs up first", [] {
    check("the boot kept v1 (gains_v1 refused at begin)", !socstore::snapshot().gainsReset && nvsKey("gains_v1").empty());
    g_tracker = soc::Tracker{};
    g_tracker.setCapacity(640.0f, 50.0f);
    check("applyTo resumes it, counting with the v1 gains",
          socstore::applyTo(g_tracker, kT0 + 10 * kDay) && g_tracker.gains().chg[3] == 0.848f);
    g_refuse_key.clear();   // in this boot only (the child)
    check("clear() succeeds", socstore::clear());
    check("...gains_v1 now holds the v1 chg[4] + dsg[4] byte for byte", backupIsV1());
    check("...the snapshot is gone", nvsKey("magic").empty() && nvsKey("chg").empty() && nvsKey("gver").empty());
    check("a save from the tracker still holding v1 gains writes no chg/dsg/gver",
          socstore::saveNow(g_tracker, kT0 + 10 * kDay) && nvsKey("chg").empty() && nvsKey("gver").empty());
  }));
  g_refuse_key.clear();
  expectOk(boot("the next boot: seeds as v2, the v1 values safe in gains_v1", [] {
    const socstore::Snapshot &s = socstore::snapshot();
    check("reset to the seeds (no chg/dsg saved)", s.gainsReset && isSeeds(s.gains));
    check("gver 2", nvsKey("gver").size() == 1 && nvsKey("gver")[0] == 2);
    check("gains_v1 is still the v1 values", backupIsV1());
    check("the boot LOG names gains_v1, which does hold a copy",
          harnessLog().find("kept in NVS gains_v1") != std::string::npos);
  }));
  // A snapshot with no chg/dsg and no gains_v1 (nothing learned was ever saved):
  // the LOG must not claim a copy in gains_v1.
  seed033();
  g_nvs["bbsoc"].erase("chg");
  g_nvs["bbsoc"].erase("dsg");
  saveNvs();
  expectOk(boot("a snapshot with no chg/dsg: nothing to keep, and the LOG says so", [] {
    check("reset to the seeds, gver 2", socstore::snapshot().gainsReset && nvsKey("gver").size() == 1);
    check("no gains_v1 written", nvsKey("gains_v1").empty());
    check("the LOG says there was nothing to keep, not 'kept in NVS gains_v1'",
          harnessLog().find("none saved, nothing to keep") != std::string::npos
          && harnessLog().find("kept in NVS gains_v1") == std::string::npos);
  }));

  printf("\n-- 0.34.0 (B2.6 review notes, B3.6): a power cut inside clear() never removes gains_v1 --\n");
  // clear() used to be prefs.clear() then a put of gains_v1: a cut between the
  // two lost the only copy of the learned v1 gains. It now removes the snapshot
  // keys one by one, magic first, and never gains_v1. Cut after each removal of
  // a clear over a migrated board (gains_v1 = the v1 values, chg/dsg = seeds,
  // gver 2, a Rin baseline), then boot again.
  {
    auto seedMigrated = [] {
      seed033();
      g_nvs["bbsoc"]["gains_v1"].assign((const uint8_t *)kV1Chg, (const uint8_t *)kV1Chg + 16);
      g_nvs["bbsoc"]["gains_v1"].insert(g_nvs["bbsoc"]["gains_v1"].end(), (const uint8_t *)kV1Dsg, (const uint8_t *)kV1Dsg + 16);
      soc::Gains seeds;
      g_nvs["bbsoc"]["chg"].assign((const uint8_t *)seeds.chg, (const uint8_t *)seeds.chg + 16);
      g_nvs["bbsoc"]["dsg"].assign((const uint8_t *)seeds.dsg, (const uint8_t *)seeds.dsg + 16);
      putRaw("gver", (uint8_t)2);
      putRaw("anc_k", (uint8_t)2);
      putRaw("anc_ep", (uint32_t)(kT0 + 9 * kDay));
      putRaw("rinr", 0.005f);
      putRaw("rinseq", (uint32_t)7);
      putRaw("rinat", (uint32_t)(kT0 + 9 * kDay));
      putRaw("rincca", kCca);
      putRaw("rinjump", (float)NAN);
      putRaw("rininst", kNew);
      saveNvs();
    };
    uint32_t k = 1;
    for (; k <= 40; k++) {
      seedMigrated();
      char t[96];
      snprintf(t, sizeof t, "clear() on a migrated board, power cut after removal %u", k);
      const int st = boot(t, [] { (void)socstore::clear(); }, k);
      if (st == 0) break;                        // clear() finished before the k-th write: every cut covered
      if (st != 77) { failures++; printf("    ^ expected a power cut, boot exited %d\n", st); break; }
      cuts++;
      snprintf(t, sizeof t, "clear cut %u: recovery boot", k);
      expectOk(boot(t, [] {
        check("gains_v1 is still the v1 values, byte for byte", backupIsV1());
        check("no snapshot restored (the magic went first)", !socstore::restored() && nvsKey("magic").empty());
        const rintrend::Baseline b = socstore::rinBaseline();
        check("the Rin baseline is whole or gone, never half-cleared",
              !std::isfinite(b.r25) || (b.r25 == 0.005f && b.seq == 7u));
      }));
    }
    if (!(k >= 18 && k <= 40)) { failures++; printf("    ^ the cut loop stopped at %u, before the end of clear()\n", k); }
    else printf("    the cut loop covered every one of clear()'s %u writes                     ok\n", k - 1);
    seedMigrated();
    expectOk(boot("clear() on a migrated board, no cut", [] {
      check("clear() succeeds", socstore::clear());
      bool onlyV1 = nvsKey("gains_v1").size() == 32;
      for (auto &kv : g_nvs["bbsoc"]) onlyV1 = onlyV1 && kv.first == "gains_v1";
      check("...NVS holds gains_v1 and nothing else", onlyV1 && backupIsV1());
    }));
    // A magic that will not go: the clear refuses and removes nothing.
    seedMigrated();
    g_refuse_key = "magic";
    expectOk(boot("NVS refuses to remove the magic: clear() refuses, nothing removed", [] {
      harnessLog().clear();
      const size_t before = g_nvs["bbsoc"].size();
      check("clear() returns false", !socstore::clear());
      check("...the refusal is LOGged", harnessLog().find("clear REFUSED") != std::string::npos);
      check("...every key is still there", g_nvs["bbsoc"].size() == before && !nvsKey("magic").empty());
    }));
    g_refuse_key.clear();
  }

  printf("\n-- 0.34.0: a virgin board's first save is version 2 at once --\n");
  g_nvs.clear();
  saveNvs();
  expectOk(boot("virgin board: no snapshot; saveNow", [] {
    check("nothing restored", !socstore::restored());
    check("saveNow lands", socstore::saveNow(g_tracker, kT0 + 10 * kDay));
    check("NVS chg/dsg are the seeds and gver is 2",
          nvsGainsAreSeeds() && nvsKey("gver").size() == 1 && nvsKey("gver")[0] == 2);
    check("no gains_v1 (nothing to keep)", nvsKey("gains_v1").empty());
  }));
  expectOk(boot("reboot: v2, nothing to migrate", [] {
    const socstore::Snapshot &s = socstore::snapshot();
    check("gains version at boot 2, not reset", s.gainsVersion == 2 && !s.gainsReset && isSeeds(s.gains));
  }));

  printf("\n-- 0.34.0: the migration cut by a power loss after each NVS write --\n");
  // begin()'s writes on this NVS: boots, gains_v1, chg, dsg, gver.
  for (uint32_t k = 1; k <= 5; k++) {
    seed033();
    char t[80];
    snprintf(t, sizeof t, "0.34.0 boot over 0.33.0, power cut after write %u", k);
    const int st = bootCutInBegin(t, k);
    if (st != 77) { failures++; printf("    ^ expected a power cut, boot exited %d\n", st); continue; }
    cuts++;
    snprintf(t, sizeof t, "migration cut %u: recovery boot", k);
    expectOk(boot(t, [] {
      check("the backup is the v1 values - never the seeds", backupIsV1());
      check("the active gains are the seeds", isSeeds(socstore::snapshot().gains));
      check("chg/dsg in NVS are the seeds and gver is 2",
            nvsGainsAreSeeds() && nvsKey("gver").size() == 1 && nvsKey("gver")[0] == 2);
    }));
  }

  printf("\n-- 0.34.0: the anchor keys round-trip; a restored 12 h anchor reports kind 0 (C8) --\n");
  seed033();
  expectOk(boot("0.34.0 anchors from a 12-hour reading and saves", [] {
    g_tracker.setCapacity(640.0f, 50.0f);
    socstore::applyTo(g_tracker, kT0 + 10 * kDay);
    g_tracker.setSoc(86.0f, soc::AnchorKind::Rested12h, millis(), kT0 + 10 * kDay - 3600);
    check("anchored this boot: kind bit 1", g_tracker.wireKindBit() == 1);
    check("saveNow lands", socstore::saveNow(g_tracker, kT0 + 10 * kDay));
  }));
  expectOk(boot("reboot", [] {
    const socstore::Snapshot &s = socstore::snapshot();
    check("anc_k = 12 h (2) came back", s.anchorKind == (uint8_t)soc::AnchorKind::Rested12h);
    check("anc_ep came back", s.anchorEpoch == kT0 + 10 * kDay - 3600);
    g_tracker.setCapacity(640.0f, 50.0f);
    check("applyTo resumes it", socstore::applyTo(g_tracker, kT0 + 10 * kDay));
    check("C8: restore with anc_k = 12 h gives byte 1 bit 1 = 0", g_tracker.wireKindBit() == 0);
    check("...the console still knows it was a 12-hour anchor", g_tracker.anchorKind() == soc::AnchorKind::Rested12h);
    check("...age from anc_ep once the clock is synced: 1 h + 60 s -> code 2",
          g_tracker.wireAgeCode(1000u, kT0 + 10 * kDay + 60, true) == 2);
    check("...and 63 before the app syncs the clock", g_tracker.wireAgeCode(1000u, kT0 + 10 * kDay + 60, false) == 63);
  }));

  printf("\n-- 0.34.0: a new anchor makes the periodic save due even at the same percentage --\n");
  seed033();
  expectOk(boot("anchor at the same SOC, then poll", [] {
    g_tracker.setCapacity(640.0f, 50.0f);
    socstore::applyTo(g_tracker, kT0 + 10 * kDay);
    socstore::saveNow(g_tracker, kT0 + 10 * kDay);       // the cadence starts here
    g_ms += socstore::kSaveIntervalMs + 1;
    check("before: anc_k in NVS is the restored snapshot's (none = 0)", nvsKey("anc_k").size() == 1 && nvsKey("anc_k")[0] == 0);
    g_tracker.setSoc(83.3f, soc::AnchorKind::Rested12h, millis(), kT0 + 10 * kDay);   // same 83.3 %
    socstore::poll(g_tracker, kT0 + 10 * kDay + 601);
    check("poll saved although SOC moved < 0.1 %: anc_k = 12 h (2), at = the poll's epoch",
          nvsKey("anc_k").size() == 1 && nvsKey("anc_k")[0] == 2 && socstore::lastSaveEpoch() == kT0 + 10 * kDay + 601);
    g_ms += socstore::kSaveIntervalMs + 1;
    socstore::poll(g_tracker, kT0 + 10 * kDay + 1202);
    check("...and not again with nothing new (at unchanged)", socstore::lastSaveEpoch() == kT0 + 10 * kDay + 601);
  }));

  printf("\n-- 0.34.0 B4.7: the guard's refusals (refs) and the engine epoch (eng_ep) survive a reboot --\n");
  seed033();
  expectOk(boot("0.33 snapshot: no refs key restores as no refusals; no eng_ep is unknown (0)", [] {
    g_tracker = soc::Tracker{};
    g_tracker.setCapacity(640.0f, 50.0f);
    check("applyTo resumes the anchor", socstore::applyTo(g_tracker, kT0 + 10 * kDay));
    check("...with no refusals recorded", g_tracker.refusedSeconds() == 0.0 && !g_tracker.currentRefused());
    check("eng_ep absent -> engineEpoch() 0 (REST_8H clear)", socstore::engineEpoch() == 0u);
    // Anchor now, then the guard refuses 21.5 s of rail, and the engine stopped at E.
    g_tracker.setSoc(80.0f, soc::AnchorKind::Rested12h, millis(), kT0 + 10 * kDay);
    g_tracker.noteRefused(25800.0, 21.5);
    socstore::saveNow(g_tracker, kT0 + 10 * kDay);
    check("refs written as two doubles", nvsKey("refs").size() == 16);
    socstore::noteEngineEpoch(kT0 + 10 * kDay - 3600);
    pollStore();
    check("eng_ep written by poll() (no flash hold)", nvsKey("eng_ep").size() == 4);
  }));
  expectOk(boot("reboot: the refusals come back with the restored anchor; eng_ep is read", [] {
    g_tracker = soc::Tracker{};
    g_tracker.setCapacity(640.0f, 50.0f);
    check("applyTo resumes the anchor", socstore::applyTo(g_tracker, kT0 + 10 * kDay));
    check("...and its 21.5 s of refusals: CURRENT_REFUSED still set", g_tracker.refusedSeconds() == 21.5 && g_tracker.currentRefused());
    check("...and the amp-seconds", g_tracker.refusedAs() == 25800.0);
    check("eng_ep = the saved engine epoch", socstore::engineEpoch() == kT0 + 10 * kDay - 3600);
    g_tracker.setSoc(78.0f, soc::AnchorKind::Rested12h, millis(), kT0 + 10 * kDay);
    check("a new anchor clears them", !g_tracker.currentRefused());
    check("clear() succeeds", socstore::clear());
    check("...and removes refs and eng_ep", nvsKey("refs").empty() && nvsKey("eng_ep").empty());
  }));
  expectOk(boot("reboot after clear(): eng_ep unknown", [] {
    check("engineEpoch() 0", socstore::engineEpoch() == 0u);
  }));

  // B4.7 review round 2. Refused current is never integrated, so a refusal at rest does not move the SOC;
  // poll() used to skip the save unless the SOC moved 0.1 % or the anchor changed, refs never reached NVS,
  // and a reboot restored "nothing refused" - RawState CURRENT_REFUSED clear, which 0.34.0 packs and the
  // app reads as a statement. Every boot here ends WITHOUT an explicit saveNow(): only poll() writes.
  printf("\n-- 0.34.0 B4.7 (review round 2): a refusal at rest reaches NVS through poll() alone --\n");
  static const auto refsInNvs = [](double &as, double &sec) {
    const std::vector<uint8_t> v = nvsKey("refs");
    if (v.size() != 16) return false;
    memcpy(&as, v.data(), 8); memcpy(&sec, v.data() + 8, 8);
    return true;
  };
  static const uint32_t kE = kT0 + 10 * kDay;
  seed033();
  expectOk(boot("anchor, poll saves; the rail is refused at rest (SOC unchanged); poll() only", [] {
    g_tracker = soc::Tracker{};
    g_tracker.setCapacity(640.0f, 50.0f);
    socstore::applyTo(g_tracker, kE);
    g_tracker.setSoc(80.0f, soc::AnchorKind::Rested12h, millis(), kE);
    g_ms += 1000; socstore::poll(g_tracker, kE);
    double as = -1, sec = -1;
    check("the anchor's save: refs = 0 As over 0 s", refsInNvs(as, sec) && as == 0.0 && sec == 0.0);
    g_tracker.noteRefused(25800.0, 21.5);           // the 10-18 rail: 21.5 s refused, the SOC does not move
    check("CURRENT_REFUSED is set in RAM, the SOC has not moved", g_tracker.currentRefused() && g_tracker.soc() == 80.0f);
    g_ms += 61000; socstore::poll(g_tracker, kE + 61);
    check("61 s later (inside the 10-min cadence) poll() saved it: refs = 25800 As over 21.5 s",
          refsInNvs(as, sec) && as == 25800.0 && sec == 21.5);
    check("...stamped with that poll's epoch", socstore::lastSaveEpoch() == kE + 61);
    for (int i = 1; i <= 5; i++) { g_ms += 700000; socstore::poll(g_tracker, kE + 61 + 700 * i); }
    check("five polls 700 s apart with nothing new: no further write", socstore::lastSaveEpoch() == kE + 61);
  }));
  expectOk(boot("reboot: CURRENT_REFUSED survives", [] {
    g_tracker = soc::Tracker{};
    g_tracker.setCapacity(640.0f, 50.0f);
    check("applyTo resumes the anchor", socstore::applyTo(g_tracker, kE + 3600));
    check("...with 21.5 s refused: CURRENT_REFUSED still set", g_tracker.refusedSeconds() == 21.5 && g_tracker.currentRefused());
    check("...and 25800 As", g_tracker.refusedAs() == 25800.0);
  }));

  seed033();
  expectOk(boot("refusals below the 1 s flag, then past it: each reaches NVS through poll()", [] {
    g_tracker = soc::Tracker{};
    g_tracker.setCapacity(640.0f, 50.0f);
    socstore::applyTo(g_tracker, kE);
    g_tracker.setSoc(80.0f, soc::AnchorKind::Rested12h, millis(), kE);
    g_ms += 1000; socstore::poll(g_tracker, kE);
    double as = -1, sec = -1;
    g_tracker.noteRefused(600.0, 0.5);              // below kRefusedFlagS: no flag, no edge
    g_ms += 61000; socstore::poll(g_tracker, kE + 61);
    check("0.5 s refused (no flag): not saved at once (cadence not due)", refsInNvs(as, sec) && sec == 0.0);
    g_ms += socstore::kSaveIntervalMs; socstore::poll(g_tracker, kE + 661);
    check("...saved at the next periodic pass: more refused time is a change (0.5 s)", refsInNvs(as, sec) && sec == 0.5 && as == 600.0);
    g_tracker.noteRefused(700.0, 0.6);              // 1.1 s: past the flag
    g_ms += 61000; socstore::poll(g_tracker, kE + 722);
    check("1.1 s: the flag's first pass saves at once (refs 1300 As over 1.1 s)",
          refsInNvs(as, sec) && fabs(sec - 1.1) < 1e-12 && as == 1300.0 && g_tracker.currentRefused());
  }));
  expectOk(boot("reboot: the 1.1 s survive, CURRENT_REFUSED set", [] {
    g_tracker = soc::Tracker{};
    g_tracker.setCapacity(640.0f, 50.0f);
    check("applyTo resumes the anchor", socstore::applyTo(g_tracker, kE + 1200));
    check("...CURRENT_REFUSED set", g_tracker.currentRefused() && fabs(g_tracker.refusedSeconds() - 1.1) < 1e-12);
    g_ms += 1000; socstore::poll(g_tracker, kE + 1200);   // the boot's first pass saves (as it always has)
    const uint32_t at = socstore::lastSaveEpoch();
    g_ms += 61000; socstore::poll(g_tracker, kE + 1261);
    check("a restored flag is not a new edge: no write 61 s later", socstore::lastSaveEpoch() == at);
  }));

  seed033();
  expectOk(boot("the edge save waits for the flash hold, then lands", [] {
    g_tracker = soc::Tracker{};
    g_tracker.setCapacity(640.0f, 50.0f);
    socstore::applyTo(g_tracker, kE);
    g_tracker.setSoc(80.0f, soc::AnchorKind::Rested12h, millis(), kE);
    g_ms += 1000; socstore::poll(g_tracker, kE);
    double as = -1, sec = -1;
    g_tracker.noteRefused(25800.0, 21.5);
    Store.held = true;
    g_ms += 61000; socstore::poll(g_tracker, kE + 61);
    check("held (a crank is plausible): refs not written", refsInNvs(as, sec) && sec == 0.0);
    Store.held = false;
    g_ms += 1000; socstore::poll(g_tracker, kE + 62);
    check("released: the next pass writes it (21.5 s)", refsInNvs(as, sec) && sec == 21.5);
  }));

  // A refusing NVS: the edge save fails, is not retried on every 50 ms pass, and is retried after a minute.
  seed033();
  g_refuse_key = "refs";
  expectOk(boot("NVS refuses refs: the edge save is retried at most once a minute", [] {
    g_tracker = soc::Tracker{};
    g_tracker.setCapacity(640.0f, 50.0f);
    socstore::applyTo(g_tracker, kE);
    g_tracker.setSoc(80.0f, soc::AnchorKind::Rested12h, millis(), kE);
    g_ms += 1000; socstore::poll(g_tracker, kE);    // fails (refs refused): logged once
    static const auto fails = [] {
      size_t n = 0, at = 0; const std::string &l = harnessLog();
      while ((at = l.find("save FAILED - estimator", at)) != std::string::npos) { n++; at++; }
      return n;
    };
    const size_t f0 = fails();
    g_tracker.noteRefused(25800.0, 21.5);
    g_ms += 61000; socstore::poll(g_tracker, kE + 61);
    check("the edge attempts a save, which fails (one more FAILED line)", fails() == f0 + 1);
    for (int i = 0; i < 20; i++) { g_ms += 50; socstore::poll(g_tracker, kE + 61); }
    check("...not retried on the next 20 passes (1 s)", fails() == f0 + 1);
    g_ms += 60000; socstore::poll(g_tracker, kE + 122);
    check("...retried a minute later", fails() == f0 + 2);
  }));
  g_refuse_key.clear();

  // ---- 0.34.0 B5.2 (OCV-12): the last OCV reading, NVS key ocvsnap ----------------------------------
  // 733a's 12-hour reading of 2026-10-03 (estimator_state.json), as the float32 words it published.
  static const auto reading = [](uint32_t epoch) {
    ocvsnap::Snapshot r;
    r.volts = 12.5317649841309f; r.tempC = 26.375f; r.epoch = epoch; r.restedS = 43200u; r.method = 2;
    r.v0 = 12.6513061523438f; r.v1 = 12.6403760910034f; r.v2 = 12.6295938491821f; r.extrapolated = NAN;
    r.unanchored = false; r.stampSynced = true;
    return r;
  };
  static const auto sameReading = [](const ocvsnap::Snapshot &a, const ocvsnap::Snapshot &b) {
    uint8_t x[ocvsnap::kBytes], y[ocvsnap::kBytes];
    ocvsnap::encode(a, x); ocvsnap::encode(b, y);
    return memcmp(x, y, sizeof(x)) == 0;
  };
  seed033();
  expectOk(boot("B5.2: a 0.33 NVS has no ocvsnap; a reading is queued and waits for the flash hold", [] {
    ocvsnap::Snapshot out;
    check("no key: Absent", socstore::ocvSnapshot(&out) == ocvsnap::Decode::Absent);
    socstore::noteOcvReading(reading(kE));
    Store.held = true;
    g_ms += 1000; socstore::poll(g_tracker, kE);
    check("held (a crank is plausible): not written", nvsKey("ocvsnap").empty());
    Store.held = false;
    g_ms += 1000; socstore::poll(g_tracker, kE);
    check("released: written, one 44-byte blob", nvsKey("ocvsnap").size() == ocvsnap::kBytes);
  }));
  expectOk(boot("reboot: the reading comes back bit for bit (Ok); a newer one replaces it", [] {
    ocvsnap::Snapshot out;
    check("decoded Ok, identical to what was queued",
          socstore::ocvSnapshot(&out) == ocvsnap::Decode::Ok && sameReading(out, reading(kE)));
    socstore::noteOcvReading(reading(kE + 100));
    socstore::noteOcvReading(reading(kE + 200));     // two readings before the write: only the newest is kept
    g_ms += 1000; socstore::poll(g_tracker, kE + 300);
  }));
  expectOk(boot("reboot: only the newest reading is in NVS", [] {
    ocvsnap::Snapshot out;
    check("epoch kE + 200, not kE + 100", socstore::ocvSnapshot(&out) == ocvsnap::Decode::Ok && out.epoch == kE + 200);
  }));
  // The SOC's "never unanchored over anchored" guard must not keep a READING out of NVS.
  seed033();
  expectOk(boot("B5.2: an unanchored tracker over an anchored snapshot still saves the reading", [] {
    g_tracker = soc::Tracker{};                       // applyTo never called: unanchored
    socstore::noteOcvReading(reading(kE));
    g_ms += 1000; socstore::poll(g_tracker, kE);
    check("the SOC save is held back by its guard, the reading is written",
          nvsKey("ocvsnap").size() == ocvsnap::kBytes && socstore::lastSaveEpoch() == kSavedAt);
  }));
  // A refusing NVS: logged, not retried on every pass, retried a minute later.
  seed033();
  g_refuse_key = "ocvsnap";
  expectOk(boot("B5.2: NVS refuses ocvsnap: retried at most once a minute", [] {
    static const auto fails = [] {
      size_t n = 0, at = 0; const std::string &l = harnessLog();
      while ((at = l.find("OCV snapshot save FAILED", at)) != std::string::npos) { n++; at++; }
      return n;
    };
    socstore::noteOcvReading(reading(kE));
    g_ms += 1000; socstore::poll(g_tracker, kE);
    check("the first attempt fails and says so", fails() == 1);
    for (int i = 0; i < 20; i++) { g_ms += 50; socstore::poll(g_tracker, kE); }
    check("...not retried on the next 20 passes", fails() == 1);
    g_ms += 60000; socstore::poll(g_tracker, kE + 61);
    check("...retried a minute later", fails() == 2);
  }));
  g_refuse_key.clear();
  // Damaged blobs are refused at boot, never restored.
  {
    uint8_t b[ocvsnap::kBytes];
    ocvsnap::encode(reading(kE), b);
    seed033();
    b[20] ^= 0x01;   // the rest seconds: the CRC no longer matches
    g_nvs["bbsoc"]["ocvsnap"].assign(b, b + sizeof(b));
    saveNvs();
    expectOk(boot("B5.2: a blob with one flipped bit: BadCrc, nothing restored", [] {
      ocvsnap::Snapshot out; out.epoch = 7;
      check("BadCrc, output untouched", socstore::ocvSnapshot(&out) == ocvsnap::Decode::BadCrc && out.epoch == 7);
    }));
    seed033();
    g_nvs["bbsoc"]["ocvsnap"].assign(b, b + 40);
    saveNvs();
    expectOk(boot("B5.2: a short blob: BadLength", [] {
      ocvsnap::Snapshot out;
      check("BadLength", socstore::ocvSnapshot(&out) == ocvsnap::Decode::BadLength);
    }));
  }
  // A power cut straight after the one write: the blob is whole (NVS writes a key atomically).
  seed033();
  {
    const int st = boot("B5.2: power cut straight after the ocvsnap write", [] {
      socstore::noteOcvReading(reading(kE));
      g_ms += 1000; socstore::poll(g_tracker, kE);
    }, 1);
    if (st != 77) { failures++; printf("    ^ expected a cut (77), got %d\n", st); }
    cuts++;
    expectOk(boot("reboot after the cut: the reading is there, whole", [] {
      ocvsnap::Snapshot out;
      check("Ok and identical", socstore::ocvSnapshot(&out) == ocvsnap::Decode::Ok && sameReading(out, reading(kE)));
    }));
  }
  // A bench clear() forgets it (with refs and eng_ep, B4.7).
  expectOk(boot("B5.2: clear() removes ocvsnap", [] {
    check("clear() succeeds", socstore::clear());
    check("ocvsnap gone from NVS", nvsKey("ocvsnap").empty());
    ocvsnap::Snapshot out;
    check("...and this boot no longer offers it", socstore::ocvSnapshot(&out) == ocvsnap::Decode::Absent);
  }));
  expectOk(boot("reboot after clear(): Absent", [] {
    ocvsnap::Snapshot out;
    check("Absent", socstore::ocvSnapshot(&out) == ocvsnap::Decode::Absent);
  }));

  printf("\n-- 0.48.0: a sleep cycle is one restart in the count, however many wakes it has --\n");
  seed033();
  expectOk(boot("an ordinary boot, then the cycle begins", [] {
    const uint32_t n = socstore::snapshot().reboots;
    socstore::countSleep();
    check("one more, in RAM and in NVS", socstore::snapshot().reboots == n + 1 && get<uint32_t>("bbsoc", "boots", 0) == n + 1);
    const uint32_t v = n + 1;
    put("bbtest", "n", &v, sizeof v);
  }));
  for (int i = 0; i < 3; ++i)
    expectOk(boot("a timed wake", [] {
      const uint32_t n = get<uint32_t>("bbtest", "n", 0);
      check("the same count, in RAM and in NVS",
            n && socstore::snapshot().reboots == n && get<uint32_t>("bbsoc", "boots", 0) == n);
      check("...and the rest of the state still restored", socstore::restored());
    }, 0, true));
  expectOk(boot("an ordinary boot after it", [] {
    check("counted", socstore::snapshot().reboots == get<uint32_t>("bbtest", "n", 0) + 1);
  }));

  printf("\n-- 0.50.0 (fifth review): the figure's time asleep is saved with it --\n");
  {
    // A sleep cycle refuses a figure past 12 h asleep since its anchor. SocStore's stamp is fresh from the
    // last full wake, so an ordinary restart brought the same figure back with that time forgotten.
    constexpr uint32_t E = kT0 + 20 * kDay;
    seed033();
    expectOk(boot("a figure resumed from a sleep cycle, 9 h asleep since its anchor, is saved", [] {
      g_tracker.setCapacity(kCca, 50.0f);
      g_tracker.restoreSoc(72.0f, soc::AnchorKind::Rested12h, E - 86400u);
      g_tracker.restoreUncounted(9u * 3600u);
      check("saved", socstore::saveNow(g_tracker, E));
      check("unc = 9 h in NVS", get<uint32_t>("bbsoc", "unc", 0) == 9u * 3600u);
    }));
    expectOk(boot("an ordinary restart ten minutes later: resumed, with its 9 h", [] {
      soc::Tracker t; t.setCapacity(kCca, 50.0f);
      check("restored", socstore::applyTo(t, E + 600u) && t.anchored() && t.anchorRestored());
      check("...and the tracker has the 9 h - not 0, and not the 9 h plus the gap", t.uncountedS() == 9u * 3600u);
    }));
    expectOk(boot("a restart four hours after the save: 13 h uncounted in all", [] {
      soc::Tracker t; t.setCapacity(kCca, 50.0f);
      check("refused, though the stamp is only 4 h old", !socstore::applyTo(t, E + 4u * 3600u) && !t.anchored());
      g_ms += 700000; socstore::poll(t, E + 4u * 3600u);
      check("...and the unanchored count is not written over the snapshot", get<uint32_t>("bbsoc", "at", 0) == E && get<uint32_t>("bbsoc", "unc", 0) == 9u * 3600u);
    }));
    expectOk(boot("a new anchor clears the time asleep, and is saved without any", [] {
      g_tracker.setCapacity(kCca, 50.0f);
      g_tracker.restoreSoc(72.0f, soc::AnchorKind::Rested12h, E - 86400u);
      g_tracker.restoreUncounted(9u * 3600u);
      g_tracker.setSoc(70.0f, soc::AnchorKind::Rested12h, g_ms, E);
      check("uncountedS() is 0 for a figure anchored this boot", g_tracker.uncountedS() == 0u);
      check("saved with unc 0", socstore::saveNow(g_tracker, E) && get<uint32_t>("bbsoc", "unc", 1) == 0u);
    }));
    expectOk(boot("...and 11 h later it is restored, as on every board before 0.50.0", [] {
      soc::Tracker t; t.setCapacity(kCca, 50.0f);
      check("restored at 11 h, with no time asleep", socstore::applyTo(t, E + 11u * 3600u) && t.uncountedS() == 0u);
    }));
    // A snapshot written before 0.50.0 has no unc key at all.
    seed033();
    expectOk(boot("a 0.33 snapshot has no unc: it reads as 0", [] {
      check("uncountedS 0", socstore::snapshot().uncountedS == 0u);
    }));
  }

  printf("\n-- 0.50.0 (fifth review): a stamp ahead of the clock is written again at once --\n");
  {
    // Asleep four days on an RC oscillator 2 % fast: the clock is 6,912 s ahead when a phone wakes the board.
    constexpr uint32_t E = kT0 + 30 * kDay;
    seed033();
    expectOk(boot("the wake a phone causes: saved on the fast clock, then SetTime sets the clock back", [] {
      g_tracker.setCapacity(kCca, 50.0f);
      g_tracker.restoreSoc(72.0f, soc::AnchorKind::Rested12h, 0u);
      g_ms += 1000; socstore::poll(g_tracker, E + 6912u);            // the boot's first poll
      check("(the first save carries the fast clock's stamp)", socstore::lastSaveEpoch() == E + 6912u);
      g_ms += 50; socstore::poll(g_tracker, E);                      // SetTime has landed: the very next pass
      check("the stamp is rewritten on that pass, not at the next ten-minute save", socstore::lastSaveEpoch() == E && get<uint32_t>("bbsoc", "at", 0) == E);
      g_ms += 50; socstore::poll(g_tracker, E + 1u);
      check("...once: the pass after writes nothing", get<uint32_t>("bbsoc", "at", 0) == E);
      g_ms += 50; socstore::poll(g_tracker, E - 30u);
      check("a clock set back by under a minute rewrites nothing", get<uint32_t>("bbsoc", "at", 0) == E);
    }));
    expectOk(boot("the restart 30 s after that sync (an update's own, or the reset some phones cause)", [] {
      soc::Tracker t; t.setCapacity(kCca, 50.0f);
      check("the figure is 30 s old and is restored", socstore::restoredAgeSeconds(E + 30u) == 30 && socstore::applyTo(t, E + 30u) && t.anchored());
    }));
    expectOk(boot("never while a crank is plausible: the rewrite waits for the flash hold", [] {
      g_tracker.setCapacity(kCca, 50.0f);
      g_tracker.restoreSoc(72.0f, soc::AnchorKind::Rested12h, 0u);
      g_ms += 1000; socstore::poll(g_tracker, E + 7200u + 6912u);
      Store.held = true;
      g_ms += 50; socstore::poll(g_tracker, E + 7200u);
      check("held: the stamp stays", socstore::lastSaveEpoch() == E + 7200u + 6912u);
      Store.held = false;
      g_ms += 50; socstore::poll(g_tracker, E + 7200u);
      check("released: rewritten on that pass", socstore::lastSaveEpoch() == E + 7200u);
    }));
    expectOk(boot("an unanchored count rewrites nothing: there is no figure to keep", [] {
      soc::Tracker t; t.setCapacity(kCca, 50.0f);
      g_ms += 1000; socstore::poll(t, E);
      check("the snapshot's stamp is untouched", get<uint32_t>("bbsoc", "at", 0) == E + 7200u);
    }));
    // A save that fails is tried again a minute later, not on every 50 ms pass.
    expectOk(boot("a rewrite that NVS refuses is retried once a minute", [] {
      g_tracker.setCapacity(kCca, 50.0f);
      g_tracker.restoreSoc(72.0f, soc::AnchorKind::Rested12h, 0u);
      g_ms += 1000; socstore::poll(g_tracker, E + 20000u);
      g_refuse_key = "at";
      harnessLog().clear();
      g_ms += 50; socstore::poll(g_tracker, E + 10000u);
      g_ms += 50; socstore::poll(g_tracker, E + 10000u);
      g_ms += 50; socstore::poll(g_tracker, E + 10000u);
      size_t n = 0, at = 0;
      while ((at = harnessLog().find("save FAILED", at)) != std::string::npos) { ++n; ++at; }
      check("three passes, one attempt", n == 1);
      g_refuse_key.clear();
      g_ms += 60000; socstore::poll(g_tracker, E + 10060u);
      check("a minute later it is tried again, and lands", socstore::lastSaveEpoch() == E + 10060u);
    }));
    // Sixth review: the clock ran SLOW through the sleep, and the phone steps it forward.
    expectOk(boot("three weeks at 1 % slow: the phone steps the clock 5 h forward", [] {
      g_tracker.setCapacity(kCca, 50.0f);
      g_tracker.restoreSoc(72.0f, soc::AnchorKind::Rested12h, 0u);
      g_tracker.restoreUncounted(8u * 3600u);                        // 8 h asleep since its anchor
      g_ms += 1000; socstore::poll(g_tracker, E + 40000u);           // the boot's first poll, on the slow clock
      check("(the first save carries the slow clock's stamp)", socstore::lastSaveEpoch() == E + 40000u);
      g_ms += 50; socstore::poll(g_tracker, E + 40000u + 5u * 3600u);   // SetTime has landed
      check("the stamp is rewritten on that pass", socstore::lastSaveEpoch() == E + 40000u + 5u * 3600u && get<uint32_t>("bbsoc", "at", 0) == E + 40000u + 5u * 3600u);
      g_ms += 600000; socstore::poll(g_tracker, E + 40000u + 5u * 3600u + 600u);
      check("...and ten minutes of an honest clock later nothing is rewritten", get<uint32_t>("bbsoc", "at", 0) == E + 40000u + 5u * 3600u);
    }));
    expectOk(boot("the restart 11 s after that sync: 8 h asleep and 11 s old, not 8 h and 5 h", [] {
      soc::Tracker t; t.setCapacity(kCca, 50.0f);
      check("restored, with its 8 h", socstore::applyTo(t, E + 40000u + 5u * 3600u + 11u) && t.anchored() && t.uncountedS() == 8u * 3600u);
    }));
    expectOk(boot("a figure saved before the clock was ever set is stamped once it is", [] {
      g_tracker.setCapacity(kCca, 50.0f);
      g_tracker.restoreSoc(72.0f, soc::AnchorKind::Rested12h, 0u);
      g_ms += 1000; socstore::poll(g_tracker, 0u);
      check("(saved with no clock: stamp 0, no usable age)", get<uint32_t>("bbsoc", "at", 1) == 0u);
      g_ms += 50; socstore::poll(g_tracker, E + 90000u);
      check("the first sync stamps it", get<uint32_t>("bbsoc", "at", 0) == E + 90000u);
    }));
    expectOk(boot("clear() removes unc with the rest of the snapshot", [] {
      check("clear() succeeds", socstore::clear());
      check("unc gone from NVS", nvsKey("unc").empty());
    }));
  }

  printf("\n%s (%d failing boots, %d power cuts exercised)\n",
         failures ? "SOCSTORE RIN HARNESS: FAIL" : "SOCSTORE RIN HARNESS: PASS", failures, cuts);
  return failures ? 1 : 0;
}
