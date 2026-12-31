// When the slow log may write flash, and what it holds while it may not
// (src/StorePolicy.h).
//
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/storepolicy_vectors.cpp -o /tmp/sp && /tmp/sp
//   (run from the repository root: the last section reads src/Store.cpp)
//
// ⚠️ THE DEFECT THIS EXISTS FOR (W2-011): a log row is a multi-second LittleFS
// rewrite, and main.cpp scheduled one at the moment the key turned. The
// starter then engaged while the erases ran and the sampler saw about one
// conversion per 46 ms - three of nine live cranks have provably lost
// conversions. The policy below is what "never write flash while a crank is
// plausible" has to mean, case by case.

#include "../src/StorePolicy.h"
#include <cstdio>
#include <cstring>
#include <string>

static int fails = 0;
static void boolv(const char* what, bool got, bool want) {
  if (got != want) fails++;
  std::printf("%-70s got %-5s want %-5s %s\n", what, got ? "true" : "false",
              want ? "true" : "false", got == want ? "ok" : "FAIL");
}
static void eq(const char* what, long long got, long long want) {
  if (got != want) fails++;
  std::printf("%-70s got %5lld want %5lld %s\n", what, got, want, got == want ? "ok" : "FAIL");
}
static std::string readAll(const char* path) {
  std::FILE* f = std::fopen(path, "rb");
  if (!f) return std::string();
  std::string all;
  char chunk[4096];
  size_t n;
  while ((n = std::fread(chunk, 1, sizeof(chunk), f)) > 0) all.append(chunk, n);
  std::fclose(f);
  return all;
}
static std::string functionBody(const char* path, const char* signature) {
  const std::string all = readAll(path);
  if (all.empty()) return std::string();
  const size_t at = all.find(signature);
  if (at == std::string::npos) return std::string();
  const size_t end = all.find("\n}\n", at);
  return end == std::string::npos ? std::string() : all.substr(at, end - at);
}

int main() {
  using car::State;
  using namespace store;
  const uint32_t never = 0xFFFFFFFFu;   // "never left a key state"

  std::puts("-- flashHold(state, msSinceLeftKeyOrCrank, msInKeyStates) ----------");
  boolv("KeyOn holds, whatever the history",             flashHold(State::KeyOn, never, 0), true);
  boolv("KeyOn holds at 0 ms in state",                  flashHold(State::KeyOn, 0, 0), true);
  boolv("Cranking holds",                                flashHold(State::Cranking, never, 100), true);
  boolv("Cranking holds 9 minutes in",                   flashHold(State::Cranking, never, 540000), true);
  // The retry window: a failed start is tried again within seconds, so the
  // flash stays held for kPostKeyHoldMs after leaving either key state.
  boolv("Charging 1 s after leaving KeyOn: still held",  flashHold(State::Charging, 1000, 0), true);
  boolv("Charging 4999 ms after: still held",            flashHold(State::Charging, 4999, 0), true);
  boolv("Charging 5000 ms after: released",              flashHold(State::Charging, 5000, 0), false);
  boolv("Charging 6 s after: released",                  flashHold(State::Charging, 6000, 0), false);
  boolv("Resting 2 s after a crank attempt: held",       flashHold(State::Resting, 2000, 0), true);
  boolv("Resting, never in a key state: not held",       flashHold(State::Resting, never, 0), false);
  boolv("ParkedActive, never in a key state: not held",  flashHold(State::ParkedActive, never, 0), false);
  boolv("Unknown (first seconds of boot), never: not held", flashHold(State::Unknown, never, 0), false);
  boolv("RunningNotCharging 10 s after: not held",       flashHold(State::RunningNotCharging, 10000, 0), false);
  // ⚠️ THE CAP. A stuck KeyOn classification (headlights on, parked) must not
  // hold the log for ever; after ten continuous minutes the rows are written.
  boolv("KeyOn for 599,999 ms: still held",              flashHold(State::KeyOn, never, 599999), true);
  boolv("KeyOn for 600,000 ms: the cap writes anyway",   flashHold(State::KeyOn, never, 600000), false);
  boolv("Cranking for 11 minutes (impossible, but capped)", flashHold(State::Cranking, never, 660000), false);
  // The cap only counts time IN the key states; it does not shorten the
  // post-key window.
  boolv("Charging 1 s after a 20-minute KeyOn: the 5 s still holds", flashHold(State::Charging, 1000, 1200000), true);
  eq("kPostKeyHoldMs", kPostKeyHoldMs, 5000);
  eq("kMaxHoldMs is ten minutes", kMaxHoldMs, 600000);

  std::puts("\n-- HeldRows: what RAM keeps while the flash is held -----------------");
  {
    HeldRows h;
    h.reset();
    LogSample s{};
    boolv("empty: pop fails", h.pop(&s), false);
    eq("empty count", h.count, 0);
    for (uint32_t k = 1; k <= 5; ++k) { LogSample r{}; r.epoch_s = k; h.push(r); }
    eq("five pushed, five held", h.count, 5);
    eq("nothing dropped", h.dropped, 0);
    boolv("pop yields the OLDEST first", h.pop(&s) && s.epoch_s == 1, true);
    boolv("then the next", h.pop(&s) && s.epoch_s == 2, true);
    eq("three left", h.count, 3);
    for (uint32_t k = 6; k <= 40; ++k) { LogSample r{}; r.epoch_s = k; h.push(r); }
    // 3 + 35 = 38 pushed into 32 slots: the 6 oldest (3,4,5,6,7,8) are gone.
    eq("full ring holds kHeldRows", h.count, kHeldRows);
    eq("the overflow is COUNTED, not silent", h.dropped, 6);
    boolv("the newest 32 are kept: oldest survivor is 9", h.pop(&s) && s.epoch_s == 9, true);
    uint32_t last = 0;
    while (h.pop(&s)) last = s.epoch_s;
    eq("drained to the newest pushed, 40", last, 40);
    eq("drained empty", h.count, 0);
    eq("dropped count survives a drain (Store reports then resets it)", h.dropped, 6);
    h.reset();
    eq("reset clears dropped", h.dropped, 0);
    eq("kHeldRows is 32", kHeldRows, 32);
    eq("a held row is the 12-byte LogSample", (long long)sizeof(LogSample), 12);
  }

  std::puts("\n-- estimatedEraseBlocks: the model behind 'saved in X ms (Y est.)' -");
  {
    // A full twelve-slot ring: 12 B header + 12 x 32,864 B = 394,380 B.
    const uint32_t ring = 12 + 12 * 32864;
    eq("header rewrite at 0 costs the whole file, 97 blocks", estimatedEraseBlocks(ring, 0, 12), 97);
    eq("slot 11 (last) costs its own 9 blocks", estimatedEraseBlocks(ring, 12 + 11 * 32864, 32864), 9);
    eq("slot 0 costs nearly everything, 97", estimatedEraseBlocks(ring, 12, 32864), 97);
    eq("slot 6 costs about half, 49", estimatedEraseBlocks(ring, 12 + 6 * 32864, 32864), 49);
    eq("appending a slot to a 1-slot file costs 9 blocks", estimatedEraseBlocks(12 + 32864, 12 + 32864, 32864), 9);
    eq("a 96 B meta at offset 12 of a 49 KB ring, 13 blocks", estimatedEraseBlocks(12 + 512 * 96, 12, 96), 13);
    eq("an empty file, zero-length write: 0", estimatedEraseBlocks(0, 0, 0), 0);
    eq("block size is the ESP32 sector", kFlashBlockBytes, 4096);
  }

  std::puts("\n-- the log ring under a transfer: where the oldest row is (W1-004) --");
  {
    // ⚠️ THE SAMPLES TRANSFER SPANS MANY loop() PASSES AND THE LOG KEEPS
    // WRITING UNDER IT. readLog() re-derives "oldest" from the header on every
    // call; once the ring has wrapped, every writeRow moves it by one, so the
    // transfer's row cursor silently skips a row (or, if it read the same
    // index twice, duplicates one). The pump latches logOldestSlot() at the
    // start and reads through readLogFrom(base, ...), which refuses - 0 rows,
    // FRAME_ERROR 4 "log ring moved under the transfer" - rather than serve a
    // row under the wrong index. The app retries once.
    const uint32_t cap = 10000;
    eq("empty ring: oldest is slot 0",                           logOldestSlot(0, 0, cap), 0);
    eq("37 rows, not wrapped: oldest is slot 0 whatever head",   logOldestSlot(37, 37, cap), 0);
    eq("9999 rows (one short of the wrap): still 0",             logOldestSlot(9999, 9999, cap), 0);
    eq("exactly full, head back at 0: oldest is 0",              logOldestSlot(0, cap, cap), 0);
    eq("full and one overwrite later: oldest is head, 1",        logOldestSlot(1, cap, cap), 1);
    eq("full, head 4000: oldest is 4000",                        logOldestSlot(4000, cap, cap), 4000);
    eq("full, head at the last slot: oldest is 9999",            logOldestSlot(9999, cap, cap), 9999);
    // Appends BEFORE the wrap do not move the oldest row: the transfer latched
    // rows_total, and every index it will read still means the same row.
    boolv("base 0, five rows appended before the wrap: holds",  logBaseHolds(0, 5, 5, cap), true);
    boolv("base 0, the ring fills to exactly cap: holds",       logBaseHolds(0, 0, cap, cap), true);
    // The first overwrite after the wrap is the first time an index changes
    // meaning - and the first time the pump must refuse.
    boolv("base 0, one row overwritten after the wrap: MOVED",  logBaseHolds(0, 1, cap, cap), false);
    boolv("base 4000 latched on a full ring, no write: holds",  logBaseHolds(4000, 4000, cap, cap), true);
    boolv("base 4000, one row written: MOVED",                  logBaseHolds(4000, 4001, cap, cap), false);
    boolv("base 4000, ring cleared (head 0, used 0): MOVED",    logBaseHolds(4000, 0, 0, cap), false);
    // A base that cannot be the oldest of this ring is refused outright.
    boolv("base 10000 (not a slot) never holds",                logBaseHolds(cap, 0, cap, cap), false);
    // The pure helper takes the real ring bound; pin the number the Store uses.
    eq("kMaxLogRows is the 10,000-row ring",                    kMaxLogRows, 10000);
  }

  std::puts("\n-- ...and which rows an append actually destroys -------------------");
  {
    // ⚠️ logBaseHolds REFUSED ON ANY HEAD MOVEMENT, AND A FULL RING MOVES ON
    // EVERY ROW. Once the 10,000-row ring has wrapped, one append during a
    // Samples transfer failed the rest of it - Probe or Send - and during the
    // 10 s rest/drive capture a transfer longer than ten seconds collided on
    // the attempt AND its single retry, so the samples download failed for the
    // whole capture. But an append overwrites relative rows 0..k-1 FROM THE
    // LATCH, which are the oldest; the rows at or past the cursor are intact as
    // long as k <= cursor. So the refusal is now exact: a read at `firstRow` is
    // served while the rows overwritten since the latch all lie behind it.
    const uint32_t cap = 10000;
    std::puts("   logRowsOverwritten(base, head, used, cap)");
    eq("full ring, base 4000, no append: 0 overwritten",           logRowsOverwritten(4000, 4000, cap, cap), 0);
    eq("full ring, base 4000, five appends (head 4005): 5",       logRowsOverwritten(4000, 4005, cap, cap), 5);
    eq("full ring, base 9999, three appends wrap to head 2: 3",   logRowsOverwritten(9999, 2, cap, cap), 3);
    eq("base 0, five rows appended BEFORE the wrap: 0",           logRowsOverwritten(0, 5, 5, cap), 0);
    eq("base 0, the ring fills to exactly cap: 0",                logRowsOverwritten(0, 0, cap, cap), 0);
    eq("base 0, one overwrite after the wrap: 1",                 logRowsOverwritten(0, 1, cap, cap), 1);
    std::puts("   logRowsIntactFrom(base, firstRow, head, used, cap)");
    // k = 5 appends: rows 0..4 are gone, row 5 onward are the rows they were.
    boolv("k=5, cursor at row 0: REFUSED (row 0 was overwritten)",    logRowsIntactFrom(4000, 0, 4005, cap, cap), false);
    boolv("k=5, cursor at row 4: REFUSED (row 4 was overwritten)",    logRowsIntactFrom(4000, 4, 4005, cap, cap), false);
    boolv("k=5, cursor at row 5: served (first intact row)",          logRowsIntactFrom(4000, 5, 4005, cap, cap), true);
    boolv("k=5, cursor at row 6: served",                             logRowsIntactFrom(4000, 6, 4005, cap, cap), true);
    boolv("k=5, cursor at row 9999 (the last latched row): served",   logRowsIntactFrom(4000, 9999, 4005, cap, cap), true);
    boolv("no append, cursor 0: served",                              logRowsIntactFrom(4000, 0, 4000, cap, cap), true);
    boolv("one overwrite after the wrap, cursor 0: REFUSED (as before)", logRowsIntactFrom(0, 0, 1, cap, cap), false);
    boolv("one overwrite after the wrap, cursor 1: served (NEW)",     logRowsIntactFrom(0, 1, 1, cap, cap), true);
    boolv("appends before the wrap never refuse (cursor 0)",          logRowsIntactFrom(0, 0, 5, 5, cap), true);
    boolv("wrap-around count: base 9999, head 2 (k=3), cursor 2: REFUSED", logRowsIntactFrom(9999, 2, 2, cap, cap), false);
    boolv("wrap-around count: base 9999, head 2 (k=3), cursor 3: served",  logRowsIntactFrom(9999, 3, 2, cap, cap), true);
    // The Send pass starts at the first in-window row the Probe found, so
    // overwrites of old out-of-window rows never matter: a sync asking for the
    // last hour of a week-long ring starts ~9,640 rows in, and ten seconds of
    // appends (one row) is nowhere near it.
    boolv("Send start 9640, one append during the Probe: served",     logRowsIntactFrom(0, 9640, 1, cap, cap), true);
    boolv("Send start 300, 250 appends (a long transfer): served",    logRowsIntactFrom(0, 300, 250, cap, cap), true);
    boolv("Send start 300, 300 appends: served (row 300 is the first intact)", logRowsIntactFrom(0, 300, 300, cap, cap), true);
    boolv("Send start 300, 301 appends: REFUSED - FRAME_ERROR 4, the real case", logRowsIntactFrom(0, 300, 301, cap, cap), false);
    // A ring cleared under the transfer: the base can no longer be a slot of a
    // not-yet-wrapped ring, and nothing the cursor names still exists.
    boolv("base 4000, ring cleared (head 0, used 0): REFUSED at any row", logRowsIntactFrom(4000, 50, 0, 0, cap), false);
    boolv("base 10000 (not a slot) never holds",                      logRowsIntactFrom(cap, 0, 0, cap, cap), false);
    // The old all-or-nothing rule survives as the k == 0 case of the new one.
    boolv("logBaseHolds true  <=> 0 rows overwritten (base 4000, head 4000)",
          logBaseHolds(4000, 4000, cap, cap) == (logRowsOverwritten(4000, 4000, cap, cap) == 0), true);
    boolv("logBaseHolds false <=> rows overwritten (base 4000, head 4001)",
          logBaseHolds(4000, 4001, cap, cap) == (logRowsOverwritten(4000, 4001, cap, cap) == 0), true);
  }

  {
    // 0.30.1: a run of log rows decided from its segment's epoch bounds alone.
    // The verdict must agree with filtering EVERY key the bounds allow - "all
    // in" only if each one passes, "all out" only if none does - or a history
    // transfer would count or skip a row differently from reading it.
    std::puts("-- windowVerdict(lo, hi, since, until) vs every key in [lo, hi] ---");
    long bad = 0, in = 0, out = 0, straddle = 0;
    for (uint32_t lo = 0; lo <= 12; ++lo)
      for (uint32_t hi = lo; hi <= 12; ++hi)
        for (uint32_t since = 0; since <= 13; ++since)
          for (uint32_t until = 0; until <= 13; ++until) {
            bool any = false, every = true;
            for (uint32_t k = lo; k <= hi; ++k) {
              const bool hit = k >= since && k <= until;
              any = any || hit;
              every = every && hit;
            }
            const RunVerdict v = windowVerdict(lo, hi, since, until);
            if (v == RunVerdict::AllIn)  { ++in;  if (!every) ++bad; }
            if (v == RunVerdict::AllOut) { ++out; if (any) ++bad; }
            if (v == RunVerdict::Straddles) {
              ++straddle;
              // Straddles is only ever "read them": it must never be chosen
              // where the answer was decidable AND the window is not empty.
              if (since <= until && (every || !any)) ++bad;
            }
          }
    eq("verdicts that contradict a key the bounds allow", bad, 0);
    boolv("all three verdicts occur", in > 0 && out > 0 && straddle > 0, true);
    using RV = RunVerdict;
    boolv("incremental sync: segment wholly older than since -> AllOut",
          windowVerdict(1790000000u, 1790020399u, 1790030000u, 0xFFFFFFFFu) == RV::AllOut, true);
    boolv("incremental sync: segment wholly newer -> AllIn",
          windowVerdict(1790030001u, 1790050000u, 1790030000u, 0xFFFFFFFFu) == RV::AllIn, true);
    boolv("a clock step back inside the segment straddles since -> read it",
          windowVerdict(1790029000u, 1790031000u, 1790030000u, 0xFFFFFFFFu) == RV::Straddles, true);
    boolv("unsynced rows (epoch 0) beside synced ones -> read it",
          windowVerdict(0u, 1790031000u, 1790030000u, 0xFFFFFFFFu) == RV::Straddles, true);
    boolv("since == 0 takes every row, epoch 0 included -> AllIn",
          windowVerdict(0u, 1790031000u, 0u, 0xFFFFFFFFu) == RV::AllIn, true);
    boolv("an empty window (since > until) -> AllOut",
          windowVerdict(5u, 9u, 10u, 3u) == RV::AllOut, true);
  }

  std::puts("\n-- 0.46.0: the crank-seq floor follows every crank (nextSeq, parseSeqFloor)");
  {
    // nextSeq(last, floor): one above the higher. The repair case first: a
    // wiped store (counter 0) under `crank floor 11` takes #12.
    eq("nextSeq(0, 0): a board with nothing anywhere starts at #1", nextSeq(0, 0), 1);
    eq("nextSeq(0, 11): wiped store, floor 11 -> #12 (the phone keeps it)", nextSeq(0, 11), 12);
    eq("nextSeq(11, 11): the floor follows the counter -> #12", nextSeq(11, 11), 12);
    eq("nextSeq(40, 11): a counter above the floor wins -> #41", nextSeq(40, 11), 41);
    eq("nextSeq(11, 50): a floor raised at run time wins -> #51", nextSeq(11, 50), 51);
    eq("nextSeq(31, 32): a cut after the floor, before the files -> #33 (a gap at 32, no reuse)",
       nextSeq(31, 32), 33);
    // seqSeed + nextSeq over every small case: never at or below any source.
    bool above = true;
    for (uint32_t w = 0; w < 20; ++w)
      for (uint32_t m = 0; m < 20; ++m)
        for (uint32_t f = 0; f < 20; ++f) {
          const uint32_t n = nextSeq(seqSeed(w, m, f), f);
          above &= n > w && n > m && n > f;
        }
    boolv("nextSeq(seqSeed(w, m, f), f) is above every ring and the floor (8000 cases)", above, true);

    eq("kMaxSeqFloor is 65,535: crankCount is a u16 on the wire", kMaxSeqFloor, 65535);
    uint32_t v = 7;
    boolv("parse '11' -> 11", parseSeqFloor("11", &v) && v == 11, true);
    boolv("parse '11  ' (trailing spaces) -> 11", parseSeqFloor("11  ", &v) && v == 11, true);
    boolv("parse '1' -> 1", parseSeqFloor("1", &v) && v == 1, true);
    boolv("parse '65535' (the ceiling) -> accepted", parseSeqFloor("65535", &v) && v == 65535, true);
    boolv("parse '65536' (would wrap the u16 crankCount) -> refused", parseSeqFloor("65536", &v), false);
    v = 7;
    const char *bad[] = {"", " 11", "0", "-1", "+11", "11x", "1 1", "0x0b", "1e3", "1000001",
                         "4294967295", "4294967307", "99999999999999999999", "eleven", "11.0"};
    bool refused = true;
    for (const char *b : bad) refused &= !parseSeqFloor(b, &v);
    boolv("parse refuses empty, 0, signs, hex, junk, decimals, over the ceiling and 2^32 wraps", refused, true);
    boolv("...and leaves *out alone when it refuses", v == 7, true);
    boolv("parse refuses a null string / null out", !parseSeqFloor(nullptr, &v) && !parseSeqFloor("11", nullptr), true);
  }

  std::puts("\n-- Store.cpp is Arduino-bound; pin what poll() must do -------------");
  {
    const std::string poll = functionBody("src/Store.cpp", "void StoreClass::poll()");
    boolv("src/Store.cpp poll() readable (run from the repo root)", !poll.empty(), true);
    boolv("poll() routes a row through the hold (held_.push)", poll.find("held_.push(") != std::string::npos, true);
    boolv("poll() flushes ONE held row per pass (held_.pop)", poll.find("held_.pop(") != std::string::npos, true);
    const std::string hold = functionBody("src/Store.cpp", "void StoreClass::setFlashHold(");
    boolv("setFlashHold exists", !hold.empty(), true);
    // "Never write flash while a crank is plausible" includes the NVS floor
    // save: smaller than a row rewrite, but the same SPI flash, and a page
    // erase when the NVS page fills. The hold must gate it too, so the FIRST
    // mention of the hold in poll() has to come before the floor save.
    const size_t firstHold = poll.find("!flash_hold_");
    const size_t floorSave = poll.find("clk::saveFloor(");
    boolv("poll() saves the clock floor only when the flash is not held",
          firstHold != std::string::npos && floorSave != std::string::npos && firstHold < floorSave, true);
    // A W2-026-era ring file (more than twelve slots) kept failing saves with
    // ENOSPC. RE-PINNED for 0.30: there is no ring file any more; the migration
    // that reads the old one carries at most twelve slots and then deletes it,
    // so an oversized file cannot outlive the first 0.30 boot.
    const std::string begin = functionBody("src/Store.cpp", "bool StoreClass::begin()");
    const std::string migw = functionBody("src/Store.cpp", "void StoreClass::migrateLegacyCranks()");
    boolv("the migration carries at most twelve slots of an oversized legacy ring",
          migw.find("if (slots > kMaxCranksOnDisk) slots = kMaxCranksOnDisk;") != std::string::npos, true);
    boolv("...and deletes the legacy file afterwards",
          migw.find("LittleFS.remove(src)") != std::string::npos, true);

    // saveCrank runs on the sampler task against a 10 s panic watchdog: it
    // must feed the watchdog between its writes and time itself. RE-PINNED for
    // 0.30: the erase ESTIMATE is gone with the ring rewrites it estimated; the
    // cost is now MEASURED by the storage harness (test/littlefs: under 16 block
    // erases a crank, asserted), which is stronger than a model in a log line.
    const std::string save = functionBody("src/Store.cpp", "bool StoreClass::saveCrank(");
    boolv("saveCrank feeds the task watchdog", save.find("esp_task_wdt_reset()") != std::string::npos, true);
    boolv("saveCrank reports 'saved in' with its own time",
          save.find("saved in") != std::string::npos && save.find("millis() - t0") != std::string::npos, true);
    boolv("...and writes the summary BEFORE the waveform (appendMeta, then saveWaveform)",
          save.find("appendMeta(c)") != std::string::npos && save.find("saveWaveform(c") != std::string::npos
          && save.find("appendMeta(c)") < save.find("saveWaveform(c"), true);
    // ⚠️ THE WAVEFORM WRITE IS GUARDED AND COMMITTED BY RENAME (FD1). Running
    // out of space is a PANIC on this core (FlashLayout.h), so the room check
    // must come before the temp file is opened, and the slot is replaced only
    // by the rename - never written in place.
    const std::string sw = functionBody("src/Store.cpp", "bool StoreClass::saveWaveform(");
    boolv("saveWaveform checks haveRoom BEFORE opening the temp file",
          sw.find("haveRoom(flash::kWaveformWriteBlocks)") != std::string::npos
          && sw.find("LittleFS.open(kWaveTmp, \"w\")") != std::string::npos
          && sw.find("haveRoom(flash::kWaveformWriteBlocks)") < sw.find("LittleFS.open(kWaveTmp, \"w\")"), true);
    boolv("...and commits by renaming the temp file over the slot",
          sw.find("LittleFS.rename(kWaveTmp, p)") != std::string::npos, true);
    // ⚠️ writeRow WROTE THE 12-BYTE ROW UNCHECKED AND ADVANCED THE HEADER
    // REGARDLESS (W2-100). A failed write - a full filesystem, a bad block -
    // still moved head/used, so the ring claimed a row whose bytes were stale
    // (the row that slot held a lap ago) or zero padding, and a later transfer
    // served it with a valid CRC. RE-PINNED for 0.30: the row goes through the
    // segment ring's append, which checks the length and moves total_ (the
    // ring's only position) strictly after a good write - and no header exists
    // to rewrite.
    const std::string wr = functionBody("src/Store.cpp", "void StoreClass::writeRow(");
    boolv("writeRow exists", !wr.empty(), true);
    boolv("writeRow appends through the segment ring (g_log.append)", wr.find("g_log.append(&s)") != std::string::npos, true);
    const std::string app = functionBody("src/Store.cpp", "uint32_t SegRing::appendMany(");
    const size_t apCheck = app.find("f.write(src + (size_t)done * g_.recBytes, bytes) == bytes");
    const size_t apBail  = app.find("if (!ok) break;");
    const size_t apMove  = app.find("total_ = a + take");
    boolv("the append checks the write's length (== bytes)", apCheck != std::string::npos, true);
    boolv("...and bails on failure BEFORE advancing the ring (total_)",
          apBail != std::string::npos && apMove != std::string::npos && apBail < apMove, true);
    boolv("...and checks haveRoom before starting a segment",
          app.find("haveRoom(flash::kSegmentStartBlocks)") != std::string::npos
          && app.find("haveRoom(flash::kSegmentStartBlocks)") < app.find("LittleFS.open(p, \"w\")"), true);
    boolv("no ring header is rewritten anywhere in Store.cpp (D4: the cause of FD1)",
          readAll("src/Store.cpp").find("writeHeader(") == std::string::npos, true);
    boolv("...and says so on the console, once per boot (not every row)",
          wr.find("LOG(") != std::string::npos && wr.find("log_row_fails_") != std::string::npos, true);
    // ⚠️ THE FLASH HOLD COVERED STORE'S WRITERS AND NOT SOCSTORE'S. Store::poll
    // rows and the clock floor stand down while a crank is plausible
    // (KeyOn/Cranking, W2-011), but socstore::poll's ten-minute saveNow() did
    // not: an NVS write - a page erase when the page fills - could land with
    // the starter about to engage. The periodic save now skips while held and
    // leaves its cadence armed, so the first pass after release saves.
    const std::string sp = functionBody("src/SocStore.cpp", "void poll(");
    boolv("socstore::poll exists", !sp.empty(), true);
    const size_t spHeld = sp.find("Store.flashHeld()");
    boolv("socstore::poll consults Store.flashHeld()", spHeld != std::string::npos, true);
    boolv("...and returns before saveNow() while held",
          spHeld != std::string::npos && sp.find("return;", spHeld) < sp.find("saveNow(t, nowEpoch)"), true);
    boolv("...without re-arming the cadence (no last_save_ms_ write on that path)",
          spHeld != std::string::npos
          && sp.substr(spHeld, sp.find("return;", spHeld) - spHeld).find("last_save_ms_") == std::string::npos, true);
    // The explicit save after learn() is not the periodic path and stays.
    const std::string sn = functionBody("src/SocStore.cpp", "bool saveNow(");
    boolv("saveNow itself is NOT gated (the explicit post-learn save stays)",
          !sn.empty() && sn.find("flashHeld") == std::string::npos, true);
    // clearCranks deletes the file the sampler may be writing (lead decision):
    // it waits, bounded, for Sampler.inCrank() to clear.
    const std::string clr = functionBody("src/Store.cpp", "void StoreClass::clearCranks(");
    boolv("clearCranks waits on Sampler.inCrank()", clr.find("Sampler.inCrank()") != std::string::npos, true);
    // ⚠️ THE CLEAR MUST EMPTY WHAT THE PHONE LISTS. BULK_LIST_CRANKS serves the
    // 512-entry summary ring (W1-043), and clearCranks removed only the twelve
    // waveform slots - so after `crank clear` the app still listed every crank.
    // Both rings go, under the same bounded wait. RE-PINNED for 0.30: the
    // summaries are segment files (g_meta.clear() removes every one) and the
    // waveforms are slot files, whose RAM map is emptied with them.
    boolv("clearCranks removes the summary ring too (g_meta.clear())",
          clr.find("g_meta.clear()") != std::string::npos, true);
    boolv("...and every waveform slot file, and the slot map",
          clr.find("slotPath(i, p, sizeof(p))") != std::string::npos
          && clr.find("slot_bits_ = 0") != std::string::npos, true);
    boolv("...both AFTER the floor is persisted",
          clr.find("putUInt(kSeqFloorKey") < clr.find("g_meta.clear()")
          && clr.find("putUInt(kSeqFloorKey") < clr.find("slot_bits_ = 0"), true);
    // ⚠️ AND SEQ MUST STAY MONOTONIC ACROSS THE CLEAR AND A REBOOT. With both
    // rings empty the next boot would seed g_seq = 0 and hand out #1 again; the
    // app inserts cranks by (device, seq) with INSERT OR IGNORE, so every new
    // crank would be dropped as a duplicate. The highest seq about to be
    // deleted is persisted to NVS as a floor BEFORE either file is removed, so
    // a torn clear cannot lose it, and the seed honours it via highestMetaSeq().
    const size_t floorWrite = clr.find("putUInt(kSeqFloorKey");
    const size_t firstRemove = clr.find("LittleFS.remove(");
    boolv("clearCranks persists the seq floor (putUInt(kSeqFloorKey ...))", floorWrite != std::string::npos, true);
    boolv("...BEFORE the first LittleFS.remove (a torn clear keeps the floor)",
          floorWrite != std::string::npos && firstRemove != std::string::npos && floorWrite < firstRemove, true);
    boolv("...through the pure seed rule (store::seqSeed)", clr.find("store::seqSeed(") != std::string::npos, true);
    boolv("...and REFUSES the clear when the floor cannot be written (no silent reseed)",
          clr.find("floor") != std::string::npos && clr.find("NOT cleared") != std::string::npos
          && clr.rfind("return;") > floorWrite, true);
    // 0.46.0: clearCranks folds the floor in UNDER the floor mutex, so a crank
    // the sampler reserved between the ring reads and the write is not undone.
    boolv("clearCranks writes the floor under FloorLock", clr.find("FloorLock lock;") != std::string::npos
          && clr.find("FloorLock lock;") < floorWrite, true);
    const std::string hms = functionBody("src/Store.cpp", "uint32_t StoreClass::highestMetaSeq(");
    boolv("highestMetaSeq honours the persisted floor (seq_floor_), so Sampler::begin needs no change",
          hms.find("seq_floor_") != std::string::npos && hms.find("store::seqSeed(") != std::string::npos, true);
    boolv("begin() restores the floor from NVS (getUInt(kSeqFloorKey ...))",
          begin.find("getUInt(kSeqFloorKey") != std::string::npos, true);
    // ⚠️ 0.46.0: THE FLOOR FOLLOWS EVERY CRANK. A wiped or moved LittleFS
    // (board 1c8f5733cfae, 2026-11-05) restarted the numbering at #1 because
    // the floor was only ever written by a clear. Pinned: the reservation, its
    // place before every file write, its lock and its never-lower rule.
    boolv("begin() reads the floor BEFORE the mount (a fresh or unmountable partition must not reseed 0)",
          begin.find("getUInt(kSeqFloorKey") < begin.find("LittleFS.begin(true)"), true);
    boolv("...and creates the floor mutex before either",
          begin.find("xSemaphoreCreateMutex()") < begin.find("getUInt(kSeqFloorKey"), true);
    boolv("saveCrank reserves the seq first: raiseSeqFloor(c.seq) before appendMeta and saveWaveform",
          save.find("raiseSeqFloor(c.seq)") != std::string::npos
          && save.find("raiseSeqFloor(c.seq)") < save.find("appendMeta(c)")
          && save.find("raiseSeqFloor(c.seq)") < save.find("saveWaveform(c"), true);
    boolv("...even when LittleFS is not mounted (before `if (!mounted_) return false;`)",
          save.find("raiseSeqFloor(c.seq)") < save.find("if (!mounted_) return false;"), true);
    boolv("...and a failed reservation is LOGged, not a refused save",
          save.find("could not be raised") != std::string::npos, true);
    const std::string rsf = functionBody("src/Store.cpp", "bool StoreClass::raiseSeqFloor(");
    boolv("raiseSeqFloor exists", !rsf.empty(), true);
    boolv("raiseSeqFloor takes the floor mutex before it compares",
          rsf.find("FloorLock lock;") != std::string::npos
          && rsf.find("FloorLock lock;") < rsf.find("n <= seq_floor_"), true);
    boolv("...returns before any write when n is not above the floor (never lowers)",
          rsf.find("if (n <= seq_floor_) return true;") != std::string::npos
          && rsf.find("if (n <= seq_floor_) return true;") < rsf.find("putUInt(kSeqFloorKey, n)"), true);
    boolv("...and sets the RAM floor only after the NVS write succeeded",
          rsf.find("putUInt(kSeqFloorKey, n)") < rsf.find("seq_floor_ = n;"), true);
    const std::string fin = functionBody("src/Sampler.cpp", "void finishCrank() {");
    boolv("finishCrank numbers above the floor too: store::nextSeq(g_seq, Store.seqFloor())",
          fin.find("g_seq               = store::nextSeq(g_seq, Store.seqFloor());") != std::string::npos
          && fin.find("++g_seq") == std::string::npos, true);
    boolv("...before Store.saveCrank(g_live)",
          fin.find("store::nextSeq(g_seq") < fin.find("Store.saveCrank(g_live);"), true);
    boolv("...and after the gate (a rejected start consumes no number)",
          fin.find("crank::gate(") < fin.find("store::nextSeq(g_seq"), true);
    // The seq seed and the header repair read every slot, through the pure
    // helpers the crankslots vectors pin.
    const std::string hs = functionBody("src/Store.cpp", "uint32_t StoreClass::highestCrankSeq(");
    boolv("highestCrankSeq takes the max over ALL slots (slots::highestSeq)",
          hs.find("slots::highestSeq(") != std::string::npos && hs.find("h.used") == std::string::npos, true);
    // RE-PINNED for 0.30: the v1-v4 conversion lives in migrateLegacyCranks.
    boolv("migration selects the NEWEST twelve (slots::migrationOrder)",
          migw.find("slots::migrationOrder(") != std::string::npos
          && migw.find("kOldCranksOnDisk") != std::string::npos, true);
    // The base-row latch for the samples pump (W1-004): the oldest slot comes
    // from the pure helper, and the latched read refuses when it has moved.
    const std::string oldest = functionBody("src/Store.cpp", "uint32_t StoreClass::logOldestRow()");
    boolv("logOldestRow exists", !oldest.empty(), true);
    boolv("logOldestRow derives the slot through store::logOldestSlot",
          oldest.find("logOldestSlot(") != std::string::npos, true);
    const std::string from = functionBody("src/Store.cpp", "size_t StoreClass::readLogFrom(");
    boolv("readLogFrom(base, firstRow, out, max) exists", !from.empty(), true);
    // RE-PINNED: this used to require logBaseHolds(), the all-or-nothing rule
    // that refused the rest of a transfer on ANY append to a full ring. The
    // rule changed by design (see the logRowsIntactFrom vectors above): refuse
    // only when a row the cursor has not yet consumed was overwritten.
    boolv("readLogFrom refuses (returns 0) only when a row at or past the cursor was overwritten",
          from.find("logRowsIntactFrom(") != std::string::npos && from.find("return 0;") != std::string::npos
          && from.find("logBaseHolds(") == std::string::npos, true);
    // The BLE pump's half: the Send pass starts at the FIRST in-window row the
    // Probe found, not at row 0, so an overwrite of an old out-of-window row
    // never refuses anything; FRAME_ERROR 4 is kept for the real case.
    const std::string pump = functionBody("lib/Ble/src/Ble.cpp", "static bool pumpBulk() {");
    boolv("lib/Ble/src/Ble.cpp pumpBulk() readable", !pump.empty(), true);
    boolv("the Probe records the first in-window row (first_in_window)",
          pump.find("first_in_window") != std::string::npos
          && pump.find("first_in_window") < pump.find("case BulkXfer::Phase::Header:"), true);
    boolv("...and the Send pass starts there, not at row 0",
          pump.find("g_xfer.row    = g_xfer.first_in_window;") != std::string::npos
          && pump.find("g_xfer.row    = 0;") == std::string::npos, true);
    boolv("FRAME_ERROR 4 is still sent for the real case (logStillAt)",
          pump.find("logStillAt(g_xfer.row)") != std::string::npos
          && functionBody("lib/Ble/src/Ble.cpp", "static bool logStillAt(").find("BULK_ERR_LOG_MOVED") != std::string::npos, true);
    const std::string rl = functionBody("src/Store.cpp", "uint16_t StoreClass::readLog(");
    boolv("readLog keeps its signature for today's callers", !rl.empty(), true);
    boolv("readLog and readLogFrom read rows through ONE helper (readLogAt)",
          rl.find("readLogAt(") != std::string::npos && from.find("readLogAt(") != std::string::npos, true);
  }

  std::puts("\n-- the clock floor on a sleep cycle's timed wake (review, 0.50.0) ---");
  {
    // Every boot saved the floor on its first poll, and a sleeping board boots once a minute: 1,440 NVS
    // entries a day, the figure Store.cpp's own comment rules out. On a timed wake it now waits for the lag.
    eq("the lag that is worth a write: 600 s, the awake cadence", store::kWakeFloorEveryS, 600);
    boolv("59 s behind (the wake after a save): not due", store::wakeFloorDue(59u), false);
    boolv("599 s: not due", store::wakeFloorDue(599u), false);
    boolv("600 s: due", store::wakeFloorDue(600u), true);
    boolv("unknown (no floor, or no clock): due", store::wakeFloorDue(UINT32_MAX), true);
    // One wake a minute for a day, the floor saved whenever it is due.
    uint32_t floorS = 0, saves = 0;
    for (uint32_t t = 60; t <= 86400u; t += 60) if (store::wakeFloorDue(t - floorS)) { floorS = t; ++saves; }
    eq("a day asleep at one wake a minute: 144 saves, not 1,440", saves, 144);
    const std::string mainc = readAll("src/main.cpp");
    const size_t tell = mainc.find("Store.setSleepWindow(SleepAuto.inWindow());"), pollAt = mainc.find("Store.poll();");
    boolv("main.cpp tells Store every pass, before Store.poll()", tell != std::string::npos && pollAt != std::string::npos && tell < pollAt, true);
  }

  std::printf("\n%s (%d failure%s)\n", fails ? "FAILED" : "all vectors pass", fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
