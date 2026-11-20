// The storage harness: the REAL src/Store.cpp, on the REAL littlefs the board
// runs (test/third_party/littlefs, v2.9.1), over an emulated copy of the
// board's 896 KB partition. scripts/run_host_tests.sh builds and runs it.
//
// ⚠️ WHY THIS EXISTS. On 2026-10-01 every crank on Luke's board ("Lukesmobile")
// was followed by a PANIC: saveCrank rewrote the 395 KB crank ring to change
// its 12-byte header, LittleFS ran out of free blocks doing it, and littlefs
// v2.9.1's "No more free space" message divides by cfg->block_count, which
// esp_littlefs leaves at 0 (lfs.c:689, fixed upstream in v2.9.2). Nothing on
// the host could see that: the vector suites do not run a filesystem. This
// does, with the board's configuration - including block_count = 0 at mount, so
// running out of space here is the same integer divide by zero, and kills the
// test the way it kills the board.
//
// Every scenario checks what Store SERVES against a model of what was written:
// the newest twelve waveforms byte for byte, the newest 512 summaries in order,
// the newest 10,000 log rows in order - across reboots, power cuts, migration
// from the pre-0.30 layout, and a downgrade-then-upgrade.
//
//   store_harness [scenario...]     (no argument: all of them)

#include <algorithm>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <new>
#include <string>
#include <vector>

#include "HarnessShim.h"
#include "LittleFS.h"
#include "Store.h"

#ifdef _WIN32
#include <windows.h>
#endif

namespace {

int g_fails = 0;
int g_checks = 0;

void check(bool ok, const char *what) {
  ++g_checks;
  if (!ok) {
    ++g_fails;
    std::printf("    FAIL  %s\n", what);
  }
}

void note(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void note(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  std::printf("    ");
  std::vprintf(fmt, ap);
  std::printf("\n");
  va_end(ap);
}

void onDivideByZero(int) {
  std::printf("\n    CRASH: integer divide by zero inside littlefs - on the board this is the\n"
              "           lfs_alloc PANIC: LittleFS ran out of free blocks.\n");
  std::fflush(stdout);
  std::_Exit(70);
}

#ifdef _WIN32
LONG WINAPI onSehFault(EXCEPTION_POINTERS *e) {
  if (e->ExceptionRecord->ExceptionCode == EXCEPTION_INT_DIVIDE_BY_ZERO) onDivideByZero(SIGFPE);
  std::printf("\n    CRASH: exception 0x%08lX\n", (unsigned long)e->ExceptionRecord->ExceptionCode);
  std::fflush(stdout);
  std::_Exit(71);
}
#endif

// ---- the reference model -----------------------------------------------------

uint32_t mix(uint32_t x) {
  x ^= x >> 16; x *= 0x7feb352dU; x ^= x >> 15; x *= 0x846ca68bU; x ^= x >> 16;
  return x;
}

/** Crank #seq's record, the same bytes every time it is asked for. */
void makeRecord(uint32_t seq, CrankRecord *r) {
  memset(r, 0, sizeof(*r));
  r->seq = seq;
  r->epoch_s = 1790000000u + seq * 3600u;
  r->points = kWaveformPoints;
  r->flags = (uint16_t)(seq & 0x3F);
  for (uint32_t i = 0; i < kWaveformPoints; ++i) {
    const uint32_t h = mix(seq * 0x9E3779B9u + i);
    r->wave[i].v_mv = (uint16_t)(9000 + (h & 0x0FFF));
    r->wave[i].i_da = (int16_t)(h >> 16);
  }
}

bool recordMatches(uint32_t seq, const CrankRecord &got) {
  static CrankRecord *want = (CrankRecord *)malloc(sizeof(CrankRecord));
  makeRecord(seq, want);
  return memcmp(want, &got, sizeof(CrankRecord)) == 0;
}

/** The log row whose epoch is `e`: everything in it follows from e. */
LogSample makeRow(uint32_t e) {
  LogSample s{};
  s.epoch_s = e;
  s.v_mv = (uint16_t)(11000 + e % 2000);
  s.i_da = (int16_t)((int32_t)(e % 300) - 150);
  s.t_cc = 2450;
  s.soc = 0xFFFF;
  return s;
}

struct Model {
  std::vector<uint32_t> metas;    // every seq whose SUMMARY is on flash, in order
  std::vector<uint32_t> waves;    // every seq whose WAVEFORM was saved, in order
  std::vector<uint32_t> rows;     // every log row's epoch, in order
};

CrankRecord *g_rec = (CrankRecord *)malloc(sizeof(CrankRecord));

// ---- driving Store -----------------------------------------------------------

void rebootStore() {
  shim::reboot();
  Store.~StoreClass();
  new (&Store) StoreClass();
}

bool bootStore() {
  rebootStore();
  return Store.begin();
}

bool saveCrank(Model &m, uint32_t seq) {
  makeRecord(seq, g_rec);
  shim::setInCrank(true);
  const bool ok = Store.saveCrank(*g_rec);
  shim::setInCrank(false);
  // The summary goes down first and can land without the waveform (a refusal,
  // a cut): record what is actually on flash, not what was asked for.
  CrankMeta newest{};
  if (Store.metaCount() && Store.loadMeta(0, &newest) && newest.seq == seq) m.metas.push_back(seq);
  if (Store.findSlotBySeq(seq) >= 0) m.waves.push_back(seq);
  return ok;
}

/** One log row through poll(), stamped with epoch `e`. Returns whether it landed. */
bool logRow(Model &m, uint32_t e) {
  const uint32_t before = Store.logRows();
  const LogSample want = makeRow(e);
  shim::setEpoch(e);
  shim::setSampler(want.v_mv / 1000.0f, want.i_da / 10.0f);
  shim::advanceMs(60001);
  Store.poll();
  // A full ring keeps logRows() at 10,000; the newest row is the evidence.
  LogSample last{};
  const uint32_t n = Store.logRows();
  const bool landed = n > 0 && Store.readLog(n - 1, &last, 1) == 1 && last.epoch_s == e
                      && (n > before || n == store::kMaxLogRows);
  if (landed) m.rows.push_back(e);
  return landed;
}

// ---- verifying what Store serves ----------------------------------------------

void verify(const Model &m, const char *when) {
  char what[200];
  // Waveforms: the newest twelve seqs, newest first, byte for byte.
  std::vector<uint32_t> want(m.waves.end() - std::min<size_t>(m.waves.size(), kMaxCranksOnDisk),
                             m.waves.end());
  uint32_t order[kMaxCranksOnDisk];
  const uint8_t n = Store.slotOrder(order);
  snprintf(what, sizeof(what), "%s: %u waveforms on flash, want %u", when, n, (unsigned)want.size());
  check(n == want.size() && Store.crankCount() == want.size(), what);
  bool bytes = n == want.size();
  for (uint8_t i = 0; bytes && i < n; ++i) {
    const uint32_t seq = want[want.size() - 1 - i];
    bytes = Store.loadCrankBySlot(order[i], g_rec) && recordMatches(seq, *g_rec)
            && Store.findSlotBySeq(seq) == (int)order[i];
  }
  snprintf(what, sizeof(what), "%s: every waveform served byte-for-byte, newest first", when);
  check(bytes, what);
  if (!want.empty()) {
    snprintf(what, sizeof(what), "%s: highestCrankSeq is the newest saved", when);
    check(Store.highestCrankSeq() == want.back(), what);
  }

  // Summaries: the newest 512, newest first.
  const size_t wantMeta = std::min<size_t>(m.metas.size(), kMaxCrankMetas);
  snprintf(what, sizeof(what), "%s: %u summaries, want %u", when, Store.metaCount(), (unsigned)wantMeta);
  check(Store.metaCount() == wantMeta, what);
  bool metas = true;
  for (size_t i = 0; metas && i < wantMeta; ++i) {
    CrankMeta cm{};
    metas = Store.loadMeta((uint16_t)i, &cm) && cm.seq == m.metas[m.metas.size() - 1 - i];
  }
  snprintf(what, sizeof(what), "%s: every summary in order", when);
  check(metas, what);

  // The log: the newest 10,000 rows, oldest first, every field.
  const size_t wantRows = std::min<size_t>(m.rows.size(), store::kMaxLogRows);
  snprintf(what, sizeof(what), "%s: %lu log rows, want %u", when, (unsigned long)Store.logRows(),
           (unsigned)wantRows);
  check(Store.logRows() == wantRows, what);
  std::vector<LogSample> buf(64);
  bool rows = true;
  size_t first = m.rows.size() - wantRows;
  for (uint32_t r = 0; rows && r < wantRows;) {
    const uint16_t got = Store.readLog(r, buf.data(), 64);
    if (!got) { rows = false; break; }
    for (uint16_t k = 0; rows && k < got; ++k) {
      const LogSample w = makeRow(m.rows[first + r + k]);
      rows = memcmp(&w, &buf[k], sizeof(LogSample)) == 0;
    }
    r += got;
  }
  snprintf(what, sizeof(what), "%s: every log row in order, every field", when);
  check(rows, what);
}

// ---- the legacy (pre-0.30) layout, as a board carries it today ----------------
//
// Three ring files, each a 12-byte header {magic, head, used} then fixed-size
// slots. The magics are Store.cpp's, folded with the struct sizes.
struct RingHeader { uint32_t magic, head, used; };
constexpr uint32_t kLegacyCrankMagic = (0x424243524e4bULL & 0xFFFFFFFF) ^ (uint32_t)sizeof(CrankRecord);
constexpr uint32_t kLegacyMetaMagic  = 0x4d455441u ^ (uint32_t)sizeof(CrankMeta);
constexpr uint32_t kLegacyLogMagic   = 0x424c4f47;

/** Legacy files holding `m`'s newest data, written the way the old Store left them. */
void writeLegacy(const Model &m, uint32_t logHead, uint32_t metaHead) {
  // cranks.bin: newest twelve, slot by slot in save order from slot 0.
  {
    const size_t n = std::min<size_t>(m.waves.size(), kMaxCranksOnDisk);
    std::vector<uint8_t> f(sizeof(RingHeader) + n * sizeof(CrankRecord));
    RingHeader h{kLegacyCrankMagic, (uint32_t)(n % kMaxCranksOnDisk), (uint32_t)n};
    memcpy(f.data(), &h, sizeof(h));
    for (size_t i = 0; i < n; ++i) {
      makeRecord(m.waves[m.waves.size() - n + i], g_rec);
      memcpy(&f[sizeof(h) + i * sizeof(CrankRecord)], g_rec, sizeof(CrankRecord));
    }
    if (n) shim::writeWholeFile("/cranks.bin", f.data(), f.size());
  }
  // crankmeta.bin: a ring of 512, oldest at (head - used).
  {
    const uint32_t used = (uint32_t)std::min<size_t>(m.metas.size(), kMaxCrankMetas);
    const uint32_t slots = used < kMaxCrankMetas ? used : kMaxCrankMetas;
    const uint32_t head = used < kMaxCrankMetas ? used : metaHead % kMaxCrankMetas;
    std::vector<uint8_t> f(sizeof(RingHeader) + slots * sizeof(CrankMeta), 0);
    RingHeader h{kLegacyMetaMagic, head % kMaxCrankMetas, used};
    memcpy(f.data(), &h, sizeof(h));
    for (uint32_t k = 0; k < used; ++k) {
      const uint32_t slot = (head + kMaxCrankMetas - used + k) % kMaxCrankMetas;
      makeRecord(m.metas[m.metas.size() - used + k], g_rec);
      memcpy(&f[sizeof(h) + slot * sizeof(CrankMeta)], g_rec, sizeof(CrankMeta));
    }
    if (used) shim::writeWholeFile("/crankmeta.bin", f.data(), f.size());
  }
  // log.bin: a ring of 10,000, oldest at (head - used).
  {
    const uint32_t cap = store::kMaxLogRows;
    const uint32_t used = (uint32_t)std::min<size_t>(m.rows.size(), cap);
    const uint32_t slots = used < cap ? used : cap;
    const uint32_t head = used < cap ? used : logHead % cap;
    std::vector<uint8_t> f(sizeof(RingHeader) + slots * sizeof(LogSample), 0);
    RingHeader h{kLegacyLogMagic, head % cap, used};
    memcpy(f.data(), &h, sizeof(h));
    for (uint32_t k = 0; k < used; ++k) {
      const uint32_t slot = (head + cap - used + k) % cap;
      const LogSample s = makeRow(m.rows[m.rows.size() - used + k]);
      memcpy(&f[sizeof(h) + slot * sizeof(LogSample)], &s, sizeof(s));
    }
    if (used) shim::writeWholeFile("/log.bin", f.data(), f.size());
  }
}

/** The board on 2026-10-01: twelve cranks, a full wrapped log, 40 summaries. */
Model boardModel() {
  Model m;
  for (uint32_t s = 1; s <= 40; ++s) { m.metas.push_back(s); m.waves.push_back(s); }
  for (uint32_t r = 0; r < 13127; ++r) m.rows.push_back(1789000000u + r * 60u);
  return m;
}

void legacyBoard(const Model &m) {
  shim::formatFlash();
  if (!LittleFS.begin(false)) { check(false, "format and mount"); return; }
  writeLegacy(m, 13127 % store::kMaxLogRows, 40);
  LittleFS.end();
}

bool exists(const char *p) { return LittleFS.exists(p); }

// =============================================================================
//  Scenarios
// =============================================================================

/** The board's state today, then one more crank. The pre-0.30 Store dies here. */
void scenarioBoard() {
  std::printf("== board: Lukesmobile's flash on 2026-10-01, then a crank\n");
  Model m = boardModel();
  legacyBoard(m);
  rebootStore();
  LittleFS.begin(false);
  note("legacy layout: %u of %u blocks free (the board reported 528 of 896 KB used)",
       shim::freeBlocks(), shim::kBlockCount);
  LittleFS.end();
  check(bootStore(), "Store.begin() on the board's flash");
  check(saveCrank(m, 41), "crank #41 saved");
  verify(m, "after the crank");
  note("%u blocks free afterwards", shim::freeBlocks());
}

/** Migration: everything the old layout held comes through, the old files go. */
void scenarioMigrate() {
  std::printf("== migrate: pre-0.30 rings -> per-slot waveforms and segment rings\n");
  Model m = boardModel();
  legacyBoard(m);
  shim::resetStats();
  shim::serialClear();
  const uint32_t errs = shim::coreErrors();
  check(bootStore(), "Store.begin() migrates");
  verify(m, "after migration");
  check(!exists("/cranks.bin") && !exists("/log.bin") && !exists("/crankmeta.bin"),
        "the legacy files are gone");
  check(shim::coreErrors() == errs, "no core error lines during the migration");
  note("migration: %llu erases, %u blocks free after",
       (unsigned long long)shim::stats().erases, shim::freeBlocks());
  check(bootStore(), "a second boot");
  verify(m, "after a second boot");
}

/** Months of a parked car: rows every minute, a few cranks a day, reboots. */
void scenarioSteady() {
  std::printf("== steady: 60 days of logging, 3 cranks a day, a reboot a day\n");
  shim::formatFlash();
  Model m;
  check(bootStore(), "Store.begin() on a blank partition");
  shim::resetStats();
  const uint32_t errs = shim::coreErrors();
  uint32_t e = 1790000000u, seq = 0;
  uint64_t rowErases = 0, crankErases = 0, rowsTimed = 0, cranksTimed = 0;
  uint32_t minFree = shim::kBlockCount;
  bool allLanded = true, floorFollows = true;
  for (int day = 0; day < 60; ++day) {
    for (int i = 0; i < 1440; ++i) {
      const uint64_t before = shim::stats().erases;
      allLanded &= logRow(m, e += 60);
      rowErases += shim::stats().erases - before;
      ++rowsTimed;
      if (i % 480 == 240) {
        const uint64_t b2 = shim::stats().erases;
        allLanded &= saveCrank(m, ++seq);
        floorFollows &= Store.seqFloor() >= seq;
        crankErases += shim::stats().erases - b2;
        ++cranksTimed;
        const uint32_t f = shim::freeBlocks();
        if (f < minFree) minFree = f;
      }
    }
    if (day % 7 == 6) verify(m, "weekly check");
    check(bootStore(), "daily reboot");
  }
  check(allLanded, "every row and every crank landed");
  check(floorFollows, "the NVS seq floor was at or above every crank's seq after its save (0.46.0)");
  verify(m, "after 60 days");
  check(shim::coreErrors() == errs, "no core error lines in 60 days");
  const double perRow = (double)rowErases / (double)rowsTimed;
  const double perCrank = (double)crankErases / (double)cranksTimed;
  note("%.2f erases per log row, %.1f per crank, worst block erased %u times, %u blocks free at the lowest",
       perRow, perCrank, shim::stats().maxBlockErases, minFree);
  check(perRow < 2.0, "under 2 block erases per log row (the old layout: ~45)");
  check(perCrank < 16.0, "under 16 block erases per crank (the old layout: ~110-200)");
  // 100,000 cycles is the usual NOR rating. Extrapolate the worst block's wear.
  const double years = 100000.0 / ((double)shim::stats().maxBlockErases / 60.0) / 365.0;
  note("at this rate the most-worn block reaches 100k cycles in %.0f years", years);
  check(years > 10.0, "the most-worn block lasts more than ten years at one row a minute");
}

/** Power lost at every Nth flash operation of a migration, then of normal use. */
void scenarioPowercut() {
  std::printf("== powercut: power lost mid-migration and mid-write, at many points\n");
  Model m = boardModel();
  legacyBoard(m);
  const std::vector<uint8_t> legacy = shim::image();
  // How long is a clean migration, in flash operations?
  shim::resetStats();
  check(bootStore(), "a clean migration, to size the sweep");
  const uint64_t total = shim::flashOps();
  const uint64_t step = total / 97 + 1;
  int trials = 0, survived = 0, fired = 0;
  for (uint64_t cut = 1; cut < total; cut += step) {
    shim::setImage(legacy);
    shim::resetStats();
    rebootStore();
    if (setjmp(shim::cutPoint()) == 0) {
      shim::armCut(cut);
      Store.begin();
      shim::disarmCut();
    } else {
      ++fired;   // the power really did go, part-way through
    }
    shim::disarmCut();
    ++trials;
    // Power back: an uninterrupted boot must finish the job with nothing lost.
    const int before = g_fails;
    if (!bootStore()) { check(false, "boot after the cut"); continue; }
    char when[64];
    snprintf(when, sizeof(when), "cut at op %llu of %llu", (unsigned long long)cut,
             (unsigned long long)total);
    verify(m, when);
    if (g_fails == before) ++survived;
  }
  note("%d of %d cut points: migration resumed and every crank, summary and row survived",
       survived, trials);
  check(fired == trials && trials > 50, "every armed cut fired mid-migration (a cut that never fires proves nothing)");

  // Normal use: cut inside crank saves and row writes.
  shim::setImage(legacy);
  check(bootStore(), "migrated baseline");
  std::vector<uint8_t> base = shim::image();
  int useTrials = 0, useOk = 0, useFired = 0;
  for (int t = 0; t < 120; ++t) {
    const bool crank = (t % 2) == 0;
    const uint32_t seq = 1000 + (uint32_t)t, epoch = 1800000000u + (uint32_t)t * 60;
    // Size the operation on a scratch run, then rerun it from the same image
    // with the power cut part-way through - a different point each trial.
    shim::setImage(base);
    check(bootStore(), "boot the baseline");
    Model sizing = m;
    shim::resetStats();
    if (crank) saveCrank(sizing, seq); else logRow(sizing, epoch);
    const uint64_t ops = shim::flashOps();
    shim::setImage(base);
    check(bootStore(), "boot the baseline again");
    const uint64_t cut = 1 + (ops * (uint64_t)(t / 2 + 1)) / 61;
    shim::resetStats();
    Model scratchModel = m;
    if (setjmp(shim::cutPoint()) == 0) {
      shim::armCut(cut);
      if (crank) saveCrank(scratchModel, seq); else logRow(scratchModel, epoch);
    } else {
      ++useFired;
    }
    shim::disarmCut();
    ++useTrials;
    // Power back. Each piece either landed whole or not at all, and the
    // summary never lands after its waveform. Nothing else may have moved.
    const int f0 = g_fails;
    check(bootStore(), "boot after a mid-write cut");
    Model after = m;
    if (crank) {
      CrankMeta newest{};
      const bool meta = Store.metaCount() && Store.loadMeta(0, &newest) && newest.seq == seq;
      const bool wave = Store.findSlotBySeq(seq) >= 0;
      check(!wave || meta, "a waveform is never on flash without its summary");
      // 0.46.0: the number was reserved in NVS before the first flash write,
      // so wherever the cut fell, the next boot numbers above it.
      check(Store.seqFloor() >= seq, "the seq floor covers the cut crank (reserved before any file)");
      if (meta) after.metas.push_back(seq);
      if (wave) after.waves.push_back(seq);
    } else {
      LogSample s{};
      const uint32_t n = Store.logRows();
      if (n && Store.readLog(n - 1, &s, 1) == 1 && s.epoch_s == epoch) after.rows.push_back(epoch);
    }
    verify(after, crank ? "after a cut inside saveCrank" : "after a cut inside a row write");
    if (g_fails == f0) ++useOk;
  }
  note("%d of %d cuts inside saves and row writes: all-or-nothing, nothing else disturbed", useOk, useTrials);
  check(useFired == useTrials, "every armed cut fired inside the save or the row write");
}

/** A nearly full partition: Store refuses the write, it does not crash. */
void scenarioFull() {
  std::printf("== full: a partition with almost nothing free\n");
  shim::formatFlash();
  Model m;
  check(bootStore(), "blank partition");
  for (uint32_t s = 1; s <= 12; ++s) saveCrank(m, s);
  for (uint32_t r = 0; r < 500; ++r) logRow(m, 1790000000u + r * 60);
  // Something else fills the flash - a stray file, a future feature.
  std::vector<uint8_t> junk(4096, 0x5A);
  uint32_t junkFiles = 0;
  while (shim::freeBlocks() > 12) {
    char p[32];
    snprintf(p, sizeof(p), "/junk%u", junkFiles++);
    shim::writeWholeFile(p, junk.data(), junk.size());
  }
  note("%u blocks free after the filler", shim::freeBlocks());
  check(bootStore(), "boot with the filler present");
  const bool saved = saveCrank(m, 13);
  check(!saved, "a waveform that does not fit is REFUSED, not attempted");
  check(Store.metaCount() == 13 || Store.metaCount() == 12, "the summary path still behaves");
  for (int i = 0; i < 200; ++i) logRow(m, 1800000000u + i * 60);
  note("%u blocks free at the end; the board is still running", shim::freeBlocks());
  for (uint32_t i = 0; i < junkFiles; ++i) {
    char p[32];
    snprintf(p, sizeof(p), "/junk%u", i);
    LittleFS.remove(p);
  }
  check(saveCrank(m, 14), "with the space back, waveforms save again");
}

/** A segment that ends in part of a record must not wedge the ring. */
void scenarioTorn() {
  std::printf("== torn: the newest log segment ends in half a row\n");
  shim::formatFlash();
  Model m;
  check(bootStore(), "blank partition");
  for (uint32_t r = 0; r < 500; ++r) logRow(m, 1790000000u + r * 60);
  // Find the segment holding the newest row (row 499 -> segment 1) and add 5
  // bytes - less than a 12-byte row - straight through littlefs.
  lfs_file_t f;
  check(lfs_file_open(shim::lfs(), &f, "/log/01", LFS_O_WRONLY | LFS_O_APPEND) == 0, "open the newest segment");
  const uint8_t junk[5] = {1, 2, 3, 4, 5};
  lfs_file_write(shim::lfs(), &f, junk, sizeof(junk));
  lfs_file_close(shim::lfs(), &f);
  check(bootStore(), "boot over the torn segment");
  verify(m, "after the boot (the half row is not served)");
  bool landed = true;
  for (uint32_t r = 0; r < 400; ++r) landed &= logRow(m, 1795000000u + r * 60);
  check(landed, "rows keep landing after the repair");
  verify(m, "after 400 more rows");
}

/** 0.30 migrates, gets rolled back to 0.29.x, which writes its own rings, then 0.30 again. */
void scenarioRollback() {
  std::printf("== rollback: migrated, downgraded, written by the old firmware, upgraded again\n");
  Model m = boardModel();
  legacyBoard(m);
  check(bootStore(), "first upgrade migrates");
  check(Store.seqFloor() >= 40, "the migration leaves an NVS seq floor (0.29.x then numbers above it)");
  // 0.29.x after the rollback sees no legacy files, starts empty rings, and -
  // seeded from the floor - records cranks 41..43 and 600 rows.
  Model older = m;
  Model newer;
  for (uint32_t s = 41; s <= 43; ++s) { newer.metas.push_back(s); newer.waves.push_back(s); }
  for (uint32_t r = 0; r < 600; ++r) newer.rows.push_back(1795000000u + r * 60u);
  LittleFS.begin(false);
  writeLegacy(newer, 600, 3);
  LittleFS.end();
  check(bootStore(), "upgrade again");
  for (uint32_t s : newer.metas) older.metas.push_back(s);
  for (uint32_t s : newer.waves) older.waves.push_back(s);
  for (uint32_t r : newer.rows) older.rows.push_back(r);
  verify(older, "after the re-upgrade (both eras, in order)");
}

/**
 * What the board numbers its next crank after a boot: Sampler::begin seeds
 * g_seq from the higher ring (highestMetaSeq folds the floor in), and
 * finishCrank takes store::nextSeq over that and the floor.
 */
uint32_t nextAfterBoot() {
  const uint32_t wave = Store.highestCrankSeq(), meta = Store.highestMetaSeq();
  return store::nextSeq(wave > meta ? wave : meta, Store.seqFloor());
}

/**
 * 0.46.0: the NVS crank-seq floor follows every saved crank, outlives a wiped
 * or moved LittleFS, leaves a gap - never a reuse - when the power goes
 * between it and the files, and `crank floor <n>` (raiseSeqFloor) repairs a
 * board whose NVS never had one. Board 1c8f5733cfae, 2026-11-05: a USB flash
 * moved LittleFS, numbering restarted at #1, and the phone dropped two starts.
 */
void scenarioFloor() {
  std::printf("== floor: the crank-seq floor follows every crank and outlives the store (0.46.0)\n");
  const uint32_t errs = shim::coreErrors();
  shim::eraseNvs();
  shim::formatFlash();
  Model m;
  check(bootStore(), "a blank partition and a blank NVS");
  check(Store.seqFloor() == 0 && nextAfterBoot() == 1, "nothing anywhere: the first crank is #1");
  bool follows = true, locked = true;
  for (uint32_t s = 1; s <= 30; ++s) {
    const uint32_t takes = shim::mutexTakes();
    saveCrank(m, s);
    follows &= Store.seqFloor() == s;
    locked &= shim::mutexTakes() > takes && !shim::mutexHeld();
  }
  check(follows, "the floor equals the seq of every crank just saved (#1-#30)");
  check(locked, "...each raise took the floor mutex and gave it back");
  verify(m, "after thirty cranks");
  check(bootStore(), "a reboot");
  check(Store.seqFloor() == 30 && nextAfterBoot() == 31, "the floor is read back from NVS (#30); next #31");
  const uint32_t w0 = shim::nvsWrites();
  check(Store.raiseSeqFloor(12) && Store.seqFloor() == 30, "raiseSeqFloor(12) under #30: true, the floor is NOT lowered");
  check(Store.raiseSeqFloor(30) && shim::nvsWrites() == w0, "...and neither it nor an equal value writes NVS");

  // A wiped or moved LittleFS (a USB flash to another table's offset): NVS keeps the floor.
  shim::formatFlash();
  check(bootStore(), "LittleFS formatted empty, NVS kept");
  check(Store.highestStoredSeq() == 0 && Store.metaCount() == 0, "nothing stored");
  check(nextAfterBoot() == 31, "numbering continues at #31, not #1");
  Model wiped;
  check(saveCrank(wiped, 31), "crank #31 saved on the wiped store");
  verify(wiped, "the first crank after the wipe");
  check(Store.seqFloor() == 31, "...and the floor follows it");

  // The power goes between the floor write and the files, at points all
  // through the save. NVS writes are not flash operations in this shim, so op
  // 1 is the first LittleFS write AFTER the floor. Each trial takes the next
  // seq from the same base image, so the rings stop at #31 every time.
  const std::vector<uint8_t> base = shim::image();
  shim::resetStats();
  {
    Model sizing = wiped;
    saveCrank(sizing, 999);
  }
  const uint64_t ops = shim::flashOps();
  // The sizing run raised the floor to #999; put NVS back to where the base
  // image's board had it (#31), the one way a floor goes down: an NVS erase.
  shim::eraseNvs();
  shim::setImage(base);
  check(bootStore() && Store.raiseSeqFloor(31) && Store.seqFloor() == 31, "NVS back at #31 after the sizing run");
  int trials = 0, fired = 0, gapOrLanded = 0, gaps = 0;
  for (uint32_t t = 0; t < 24; ++t) {
    const uint32_t seq = 32 + t;
    shim::setImage(base);
    check(bootStore(), "boot the base image");
    const uint64_t cut = t == 0 ? 1 : 1 + (ops * t) / 24;
    shim::resetStats();
    Model scratch = wiped;
    if (setjmp(shim::cutPoint()) == 0) {
      shim::armCut(cut);
      saveCrank(scratch, seq);
    } else {
      ++fired;
    }
    shim::disarmCut();
    ++trials;
    check(bootStore(), "boot after a cut inside the save");
    CrankMeta newest{};
    const bool landed = Store.metaCount() && Store.loadMeta(0, &newest) && newest.seq == seq;
    if (!landed) ++gaps;
    if (Store.seqFloor() == seq && nextAfterBoot() == seq + 1 && Store.highestStoredSeq() <= seq) ++gapOrLanded;
  }
  note("%d of %d cuts inside a crank save: the next crank is the cut one + 1 (%d left a gap, the rest landed)",
       gapOrLanded, trials, gaps);
  check(fired == trials, "every armed cut fired inside the save");
  check(gapOrLanded == trials, "after every cut the floor holds the cut crank's seq and the next is one above it");
  check(gaps > 0, "...and at least one cut left a gap (the floor written, no summary) - the case this exists for");

  // The repair: a board whose store was wiped and whose NVS never had a floor
  // (anything before 0.46.0 that never ran `crank clear`). The phone holds #1-#11.
  shim::eraseNvs();
  shim::formatFlash();
  check(bootStore(), "a wiped store and no floor (the 2026-11-05 board)");
  check(nextAfterBoot() == 1, "without a floor it would number #1 - the phone drops it");
  check(Store.raiseSeqFloor(11) && Store.seqFloor() == 11, "`crank floor 11`");
  check(nextAfterBoot() == 12, "...the next crank is #12");
  check(Store.raiseSeqFloor(5) && Store.seqFloor() == 11, "`crank floor 5` afterwards: true, floor stays #11 (never lowered)");
  check(bootStore() && Store.seqFloor() == 11 && nextAfterBoot() == 12, "...and it survives a reboot");
  Model repaired;
  check(saveCrank(repaired, 12), "crank #12 saved");
  check(Store.seqFloor() == 12 && nextAfterBoot() == 13, "the floor follows it: #12, next #13");
  check(!shim::mutexHeld() && shim::coreErrors() == errs, "the floor mutex is free and was never taken twice");
}

}  // namespace

// =============================================================================
//  0.30.1: a history transfer decides whole segments from their epoch bounds
// =============================================================================

/** What a phone gets from one BulkOp.Samples transfer, pumped as Ble.cpp pumps it. */
struct Xfer {
  bool refused = false;
  uint32_t counted = 0;               // the Probe's in_window: what the Header announces
  std::vector<LogSample> rows;        // what the Send pass emits
  uint64_t probeReadBytes = 0;        // flash the Probe alone read
};

/**
 * Both passes of a Samples transfer over the real Store. `decided` is 0.30.1
 * (runs decided from the segment bounds, reads capped at the latched count);
 * false is 0.30.0 (every row read, 64 at a time). `between` runs after the
 * Probe and before the Send: rows the board logs while the Header is in flight.
 */
Xfer pumpSamples(uint32_t since, uint32_t until, bool decided, Model *m = nullptr,
                 void (*between)(Model &) = nullptr) {
  Xfer x;
  const uint32_t total = Store.logRows();
  const uint32_t base = Store.logOldestRow();
  uint32_t row = 0, first = total;
  LogSample buf[64];
  const uint64_t r0 = shim::stats().readBytes;
  while (row < total) {                                   // ---- Probe
    if (decided) {
      bool all = false;
      const uint32_t run = Store.logRunDecided(base, row, total - row, since, until, &all);
      if (run) {
        if (all) { if (!x.counted) first = row; x.counted += run; }
        row += run;
        continue;
      }
    }
    const size_t want = decided ? std::min<uint32_t>(64u, total - row) : 64u;
    const size_t got = Store.readLogFrom(base, row, buf, want);
    if (!got) { if (row < total) { x.refused = true; return x; } break; }
    for (size_t i = 0; i < got; ++i)
      if (buf[i].epoch_s >= since && buf[i].epoch_s <= until) {
        if (!x.counted) first = row + (uint32_t)i;
        ++x.counted;
      }
    row += (uint32_t)got;
  }
  x.probeReadBytes = shim::stats().readBytes - r0;
  if (between && m) between(*m);
  row = first;
  while (row < total) {                                   // ---- Send
    if (decided) {
      bool all = false;
      const uint32_t run = Store.logRunDecided(base, row, total - row, since, until, &all);
      if (run && !all) { row += run; continue; }
    }
    const size_t want = decided ? std::min<uint32_t>(64u, total - row) : 64u;
    const size_t got = Store.readLogFrom(base, row, buf, want);
    if (!got) { if (row < total) { x.refused = true; return x; } break; }
    for (size_t i = 0; i < got; ++i)
      if (buf[i].epoch_s >= since && buf[i].epoch_s <= until) x.rows.push_back(buf[i]);
    row += (uint32_t)got;
  }
  return x;
}

/** The rows a phone must get: the ring's newest rows, filtered one by one. */
std::vector<uint32_t> expectedRows(const Model &m, uint32_t since, uint32_t until) {
  const size_t keep = std::min<size_t>(m.rows.size(), store::kMaxLogRows);
  std::vector<uint32_t> out;
  for (size_t i = m.rows.size() - keep; i < m.rows.size(); ++i)
    if (m.rows[i] >= since && m.rows[i] <= until) out.push_back(m.rows[i]);
  return out;
}

bool sameRows(const Xfer &x, const std::vector<uint32_t> &want) {
  if (x.refused || x.counted != want.size() || x.rows.size() != want.size()) return false;
  for (size_t i = 0; i < want.size(); ++i) {
    const LogSample w = makeRow(want[i]);
    if (memcmp(&w, &x.rows[i], sizeof(LogSample)) != 0) return false;
  }
  return true;
}

void logFive(Model &m)        { for (int i = 0; i < 5; ++i)   logRow(m, m.rows.back() + 60); }
void logFourHundred(Model &m) { for (int i = 0; i < 400; ++i) logRow(m, m.rows.back() + 60); }

void scenarioProbe() {
  std::printf("== probe: history transfers decided from segment epoch bounds (0.30.1)\n");
  shim::formatFlash();
  Model m;
  check(bootStore(), "Store.begin() on a blank partition");
  {
    // A short log first: two segments, nothing wrapped.
    bool ok = true;
    for (uint32_t i = 0; i < 500 && ok; ++i) ok = logRow(m, 1790000000u + 60u * i);
    check(ok, "500 rows logged");
    const uint32_t last = m.rows.back();
    const uint32_t wins[][2] = {{0, 0xFFFFFFFFu}, {last - 120, 0xFFFFFFFFu}, {last + 1, 0xFFFFFFFFu},
                                {1790000000u + 60u * 300, 1790000000u + 60u * 360}};
    bool all = true;
    for (const auto &w : wins) all = all && sameRows(pumpSamples(w[0], w[1], true), expectedRows(m, w[0], w[1]));
    check(all, "short log: every window gives exactly the rows a row-by-row filter gives");
  }

  // Wrap the ring, with the clock doing what clocks here do: two steps BACK (a
  // phone sync correcting a fast oscillator), a burst of unsynced rows stamped
  // 0, and a stretch of equal stamps (a boot loop).
  bool ok = true;
  uint32_t e = m.rows.back() + 60;
  for (uint32_t i = 0; i < 10400 && ok; ++i) {
    if (i == 3500) e -= 1800;
    if (i == 8200) e -= 900;
    uint32_t stamp = e;
    if (i >= 6000 && i < 6040) stamp = 0;
    if (i >= 7000 && i < 7030) stamp = 1790400000u;
    ok = logRow(m, stamp);
    e += 60;
  }
  check(ok, "10,400 more rows logged: the ring has wrapped");
  check(Store.logRows() == store::kMaxLogRows, "the ring holds 10,000 rows");

  const uint32_t last = m.rows.back();
  std::vector<std::pair<uint32_t, uint32_t>> wins = {
      {last - 120, 0xFFFFFFFFu},            // an incremental sync: the last two minutes
      {last + 1, 0xFFFFFFFFu},              // nothing new
      {0, 0xFFFFFFFFu},                     // everything, the unsynced rows included
      {last - 6 * 3600, 0xFFFFFFFFu},       // the app's reboot lookback
      {last - 3600 * 30, last - 3600 * 29}, // an hour in the middle
      {1790400000u, 1790400000u},           // exactly the boot-loop stamp
      {1, 1790400000u},                     // everything up to it, the unsynced rows excluded
  };
  uint32_t lcg = 12345;
  for (int i = 0; i < 40; ++i) {   // and forty windows nobody chose
    lcg = lcg * 1103515245u + 12345u;
    const uint32_t a = m.rows[m.rows.size() - 1 - (lcg >> 8) % 10000];
    lcg = lcg * 1103515245u + 12345u;
    const uint32_t b = a + (lcg >> 8) % 40000;
    wins.push_back({a, b});
  }
  bool exact = true, agree = true;
  for (const auto &w : wins) {
    const std::vector<uint32_t> want = expectedRows(m, w.first, w.second);
    exact = exact && sameRows(pumpSamples(w.first, w.second, true), want);
    agree = agree && pumpSamples(w.first, w.second, false).counted == want.size();
  }
  check(exact, "47 windows over a wrapped log with clock steps back: exactly the rows a row-by-row filter gives");
  check(agree, "...and the 0.30.0 full scan counts the same rows (the model is right)");

  const Xfer fast = pumpSamples(last - 120, 0xFFFFFFFFu, true);
  const Xfer slow = pumpSamples(last - 120, 0xFFFFFFFFu, false);
  note("incremental sync, Probe flash read: 0.30.0 %llu bytes, 0.30.1 %llu bytes",
       (unsigned long long)slow.probeReadBytes, (unsigned long long)fast.probeReadBytes);
  check(fast.probeReadBytes * 10 <= slow.probeReadBytes, "an incremental sync's Probe reads at least 10x less flash");

  // A reboot: the bounds are rebuilt by load(), so the first sync is fast too.
  const uint64_t b0 = shim::stats().readBytes;
  check(bootStore(), "a reboot");
  note("boot read %llu bytes of flash (bounds included)", (unsigned long long)(shim::stats().readBytes - b0));
  bool afterBoot = true;
  for (size_t i = 0; i < 7; ++i)
    afterBoot = afterBoot && sameRows(pumpSamples(wins[i].first, wins[i].second, true),
                                      expectedRows(m, wins[i].first, wins[i].second));
  check(afterBoot, "after a reboot: the same exact rows");
  const Xfer fastBoot = pumpSamples(last - 120, 0xFFFFFFFFu, true);
  check(fastBoot.probeReadBytes * 10 <= slow.probeReadBytes, "...and the first sync after it is as fast");

  // Rows logged between the Probe and the Send: the same rows, or a refusal - never a miscount.
  {
    const std::vector<uint32_t> want = expectedRows(m, last - 120, 0xFFFFFFFFu);
    const Xfer x = pumpSamples(last - 120, 0xFFFFFFFFu, true, &m, logFive);
    check(sameRows(x, want), "5 rows logged mid-transfer: the latched rows, exactly");
  }
  {
    const uint32_t l2 = m.rows.back();
    const std::vector<uint32_t> want = expectedRows(m, l2 - 120, 0xFFFFFFFFu);
    const Xfer x = pumpSamples(l2 - 120, 0xFFFFFFFFu, true, &m, logFourHundred);
    check(sameRows(x, want), "400 rows mid-transfer (a segment started, one dropped): the latched rows");
  }
  {
    const std::vector<uint32_t> want = expectedRows(m, 0, 0xFFFFFFFFu);
    const Xfer x = pumpSamples(0, 0xFFFFFFFFu, true, &m, logFive);
    check(x.refused || sameRows(x, want), "the whole log with rows landing mid-transfer: refused or exact");
  }

  // An emptied log answers with nothing, and a refilled one from fresh bounds.
  Store.clearLog();
  const Xfer none = pumpSamples(0, 0xFFFFFFFFu, true);
  check(!none.refused && none.counted == 0 && none.rows.empty(), "a cleared log: nothing, no refusal");
  Model fresh;
  ok = true;
  for (uint32_t i = 0; i < 700 && ok; ++i) ok = logRow(fresh, 1791000000u + 60u * i);
  check(ok && sameRows(pumpSamples(1791000000u + 60u * 650, 0xFFFFFFFFu, true),
                       expectedRows(fresh, 1791000000u + 60u * 650, 0xFFFFFFFFu)),
        "refilled after the clear: exact");
}

/**
 * 0.34.0 B5.2 (OCV-11): requestRow() through the REAL Store::poll - a row before
 * the cadence is due, never two in one epoch second, the cadence restarted,
 * the flash hold and the RAM queue honoured in order, nothing with the log off.
 */
void scenarioRequest() {
  std::printf("== request: a row at a parked load transition (requestRow, B5.2)\n");
  shim::formatFlash();
  check(bootStore(), "Store.begin() on a blank partition");
  const uint32_t E = 1792500000u;
  uint32_t e = E;
  auto newest = [](uint32_t *ep) {
    LogSample last{};
    const uint32_t n = Store.logRows();
    const bool got = n > 0 && Store.readLog(n - 1, &last, 1) == 1;
    if (ep) *ep = got ? last.epoch_s : 0;
    return n;
  };
  auto pass = [&](uint32_t ms) { shim::advanceMs(ms); e += (ms + 500) / 1000; shim::setEpoch(e); Store.poll(); };
  shim::setSampler(12.60f, -0.1f);
  shim::setEpoch(e);
  Store.setLogInterval(60);
  pass(1000);
  uint32_t ep = 0;
  check(newest(&ep) == 1, "the boot's first row (Store's own rule)");
  pass(5000);
  check(newest(nullptr) == 1, "5 s later, at a 60 s cadence: no row");
  Store.requestRow();
  check(Store.rowRequested(), "requestRow() marks one pending");
  pass(50);
  check(newest(&ep) == 2 && ep == e && !Store.rowRequested(), "requested: written on the next poll, at once (6 s after the last)");
  Store.requestRow();
  pass(500);
  check(newest(nullptr) == 2 && Store.rowRequested(), "requested 0.5 s after a row: waits (one row per epoch second)");
  pass(600);
  check(newest(&ep) == 3 && ep == e, "...written 1.1 s after the row before it");
  pass(58000);
  check(newest(nullptr) == 3, "the cadence restarted at the requested row: nothing 58 s later");
  pass(2000);
  check(newest(nullptr) == 4, "...the periodic row a full interval after it");

  Store.setFlashHold(true);
  Store.requestRow();
  pass(2000);
  check(newest(nullptr) == 4 && Store.heldRows() == 1, "flash held: the requested row goes to the RAM queue, not the flash");
  pass(60000);
  check(Store.heldRows() == 2, "...a periodic row joins the queue behind it");
  Store.requestRow();
  pass(2000);
  check(Store.heldRows() == 3, "...and a second request queues BEHIND the periodic row");
  Store.setFlashHold(false);
  uint32_t e1 = 0, e2 = 0, e3 = 0;
  pass(50);  newest(&e1);
  pass(50);  newest(&e2);
  pass(50);  newest(&e3);
  check(newest(nullptr) == 7 && Store.heldRows() == 0, "released: one queued row per pass, all three land");
  check(e1 < e2 && e2 < e3, "...oldest first, the order intact");
  Store.requestRow();
  pass(1100);
  check(newest(nullptr) == 8, "a request with nothing queued and no hold: written directly");

  Store.setLogInterval(0);
  Store.requestRow();
  pass(5000);
  check(newest(nullptr) == 8, "log off (interval 0): a request writes nothing");
  Store.setLogInterval(60);
}


// ---- 0.47.0: rows before the first SetTime of a power-loss boot -------------
// The REAL sequence from the chamber board 1c8f5733ce6a, 2026-11-17 (app
// OPEN_WORK E44): genuine -32.8 C rows every 10 s up to 18:32:33Z, power lost,
// a POWERON boot at 19:00:19.6Z (link_events: "up" at 1794942048 = 19:00:48Z
// with uptime 28.4 s, so SetTime arrived at uptime ~28,443 ms). The board
// restored its clock floor and logged three rows stamped 18:32:09, 18:32:19 and
// 18:32:29Z - interleaved, in the cloud, with the genuine 18:32:13/23/33 rows
// of the run before. Its next row after the sync is in the cloud at 19:00:51Z,
// which puts the three held rows at about 19:00:21, :31 and :41 - within the
// one second the phone's whole-second SetTime and the floor leave open.
void scenarioPresync() {
  std::printf("== presync: rows before the first SetTime are held and restamped from uptime (0.47.0)\n");
  shim::formatFlash();
  shim::setRtcSetByPhone(true);
  check(bootStore(), "Store.begin() on a blank partition");
  shim::setSampler(11.992f, -0.1f);
  Store.setLogInterval(10);
  auto newestEpochs = [](uint32_t n, std::vector<uint32_t> *out) {
    out->clear();
    const uint32_t rows = Store.logRows();
    for (uint32_t i = rows > n ? rows - n : 0; i < rows; ++i) {
      LogSample r{};
      if (Store.readLog(i, &r, 1) == 1) out->push_back(r.epoch_s);
    }
  };
  // The run before: genuine rows 18:31:53 .. 18:32:33Z, every 10 s.
  uint32_t e = 1794940313u;                   // 18:31:53Z
  shim::setEpoch(e);
  for (int i = 0; i < 5; ++i) { shim::advanceMs(i ? 10000 : 1000); if (i) e += 10; shim::setEpoch(e); Store.poll(); }
  std::vector<uint32_t> got;
  newestEpochs(5, &got);
  check(got.size() == 5 && got.front() == 1794940313u && got.back() == 1794940353u,
        "the run before: five genuine rows 18:31:53 .. 18:32:33Z on flash");
  const uint32_t before = Store.logRows();

  // Power lost at ~18:38; back at 19:00:19.6Z on the restored floor clock.
  shim::setRtcSetByPhone(false);
  check(bootStore(), "the POWERON boot mounts");
  shim::setSampler(12.004f, -9.4f);
  Store.setLogInterval(10);
  const uint32_t stale0 = 1794940328u;        // the floor clock at boot, so uptime 1.4 s reads 18:32:09
  uint32_t uptime = 0;
  auto at = [&](uint32_t ms) { shim::advanceMs(ms - uptime); uptime = ms; shim::setEpoch(stale0 + ms / 1000); Store.poll(); };
  at(1400);
  check(Store.preSyncHolding(), "a clock no phone set: the boot holds its rows");
  check(Store.logRows() == before, "...the boot's first row is NOT written with 18:32:09");
  at(11400);
  at(21400);
  check(Store.logRows() == before, "...nor the next two (18:32:19, 18:32:29 on the stale clock)");
  // SetTime: 19:00:48Z at uptime 28,443 ms.
  shim::advanceMs(28443 - uptime); uptime = 28443;
  Store.syncClock(1794942048u);
  check(!Store.preSyncHolding() && Store.preSyncRestamped() == 3, "the first SetTime restamps the three held rows");
  for (int i = 0; i < 3; ++i) { shim::advanceMs(20); uptime += 20; shim::setEpoch(1794942048u); Store.poll(); }
  newestEpochs(3, &got);
  // FLOOR of the true time (review R-F2), as epochNow() rounds after the sync.
  check(Store.logRows() == before + 3 && got.size() == 3 && got[0] == 1794942020u && got[1] == 1794942030u &&
        got[2] == 1794942040u, "...written one per pass at 19:00:20, 19:00:30, 19:00:40Z");
  check(got[0] > 1794940353u, "...after the run before, not interleaved with its 18:32 rows");
  // The next cadence row, on the synced clock: the cloud has it at 19:00:51Z.
  shim::advanceMs(31400 - uptime); uptime = 31400;
  shim::setEpoch(1794942048u + 3u);
  Store.poll();
  newestEpochs(1, &got);
  check(got.size() == 1 && got[0] == 1794942051u && got[0] > 1794942040u,
        "the next row (19:00:51Z here, as in the cloud) lands after the last restamped one");
  check(Store.preSyncDropped() == 0, "nothing thinned or dropped");

  // A long wait: 100 rows at 10 s before the SetTime. The buffer thins to keep
  // the span; the count of what was not kept is reported.
  shim::setRtcSetByPhone(false);
  check(bootStore(), "a second power-loss boot");
  Store.setLogInterval(10);
  const uint32_t n0 = Store.logRows();
  uptime = 0;
  const uint32_t stale1 = 1794900000u;
  for (uint32_t k = 0; k < 100; ++k) { shim::advanceMs(k ? 10000 : 1000); uptime += k ? 10000 : 1000; shim::setEpoch(stale1 + uptime / 1000); Store.poll(); }
  check(Store.logRows() == n0 && Store.preSyncHolding(), "100 rows held, none written on the stale clock");
  const uint32_t setE = 1794950000u;
  shim::advanceMs(5000); uptime += 5000;
  Store.syncClock(setE);
  const uint32_t kept = Store.preSyncRestamped();
  for (uint32_t i = 0; i < kept + 2; ++i) { shim::advanceMs(20); uptime += 20; shim::setEpoch(setE); Store.poll(); }
  newestEpochs(kept, &got);
  bool spaced = got.size() == kept && kept >= 32 && kept <= 64;
  for (size_t i = 1; spaced && i < got.size(); ++i) spaced = got[i] - got[i - 1] == 20u;
  check(spaced, "thinned once: every second row kept, 20 s apart, in order");
  check(kept + Store.preSyncDropped() == 100u, "...and every row is either restamped or counted as dropped");
  check(got.size() && got.front() == setE - 5 - 990 && got.back() == setE - 5 - (990 - (kept - 1) * 20),
        "...the first kept row is the boot's first, at its true time");

  // Reset before the SetTime: the held rows are RAM, and are gone (stated in PreSync.h).
  shim::setRtcSetByPhone(false);
  check(bootStore(), "a third power-loss boot");
  Store.setLogInterval(10);
  const uint32_t n1 = Store.logRows();
  for (int k = 0; k < 3; ++k) { shim::advanceMs(10000); shim::setEpoch(stale1); Store.poll(); }
  check(Store.preSyncHolding() && Store.logRows() == n1, "three rows held");
  shim::setRtcSetByPhone(false);
  check(bootStore(), "...a reset before any SetTime (still no phone clock)");
  check(Store.logRows() == n1, "...the held rows are lost, never written with the stale time");
  shim::setRtcSetByPhone(true);
}

int main(int argc, char **argv) {
  std::signal(SIGFPE, onDivideByZero);
#ifdef _WIN32
  SetUnhandledExceptionFilter(onSehFault);
#endif
  std::setvbuf(stdout, nullptr, _IONBF, 0);
  const std::map<std::string, void (*)()> all = {
      {"board", scenarioBoard},   {"migrate", scenarioMigrate},   {"steady", scenarioSteady},
      {"powercut", scenarioPowercut}, {"full", scenarioFull},     {"rollback", scenarioRollback},
      {"torn", scenarioTorn},     {"probe", scenarioProbe},   {"request", scenarioRequest},
      {"floor", scenarioFloor},   {"presync", scenarioPresync},
  };
  std::vector<std::string> run;
  for (int i = 1; i < argc; ++i) run.push_back(argv[i]);
  if (run.empty()) run = {"board", "migrate", "steady", "full", "torn", "rollback", "probe", "request", "powercut", "floor", "presync"};
  for (const auto &name : run) {
    auto it = all.find(name);
    if (it == all.end()) { std::printf("unknown scenario %s\n", name.c_str()); return 2; }
    it->second();
  }
  std::printf("\n%s (%d checks, %d failed)\n", g_fails ? "STORAGE HARNESS: FAIL" : "STORAGE HARNESS: PASS",
              g_checks, g_fails);
  return g_fails ? 1 : 0;
}
