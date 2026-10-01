// Frame packing for a bulk transfer: every byte exactly once, and exactly as
// many frames as the header announced.
//   c++ -std=c++17 -O1 -Wall -o /tmp/bp test/bulkpack_vectors.cpp && /tmp/bp
//
// ⚠️ THIS DRIVES THE REAL STAGER (lib/Ble/src/BulkStage.h), THE ONE pumpBulk
// USES. It used to drive a private copy of the arithmetic - "A MODEL OF
// pumpBulk's Send phase, NOT THE CODE ITSELF" - which would have kept passing
// after the real code changed (W1-100). The scenarios and assertions are the
// originals; only the thing under test is now the shipped code. The loop below
// is the pump's Send phase verbatim: done -> stop, canEmit -> frame, else
// compact + append a batch.
//
// THE BUG. The scan reads the log 64 rows at a time and filters each batch to
// the requested time window, so `kept` varies per batch. The packer used to
// emit each batch's bytes and then START A NEW FRAME for the next batch - so a
// batch of 30 rows (360 B) produced two full 128-byte frames and a 104-byte
// remainder, and the following batch began another frame. That yields MORE
// frames than `chunks` announced, and the `chunk < chunks` guard then stopped
// early: THE TAIL OF THE LOG WAS SILENTLY TRUNCATED. Carrying the remainder
// into the next batch keeps every frame full but the last.
#include "../lib/Ble/src/BulkStage.h"
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <vector>
#include <string>

static int fails = 0;
static void eq(const char* what, long got, long want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-56s got %8ld want %8ld %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static void yes(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-56s %s\n", what, got ? "ok" : "FAIL");
}

using wire::Stager;
using wire::kBulkPayload;
constexpr size_t kPayload = kBulkPayload;
constexpr size_t kRow     = sizeof(LogSample);   // 12
constexpr size_t kBatch   = 64;                  // rows per Store::readLog

/**
 * Pack batches through the Stager exactly as pumpBulk's Send phase does and
 * return every frame's bytes. `batches` holds, per batch, the row count that
 * survived the window filter; row bytes are a running counter so the stream
 * can be checked for order, duplication and loss.
 */
static std::vector<std::vector<uint8_t>> pack(const std::vector<int>& batches, uint16_t chunks) {
  std::vector<std::vector<uint8_t>> frames;
  Stager st; st.reset();
  size_t  batch = 0;
  uint8_t next_byte = 0;
  uint16_t chunk = 0;

  for (;;) {
    const bool drained = batch >= batches.size();
    if (chunk >= chunks || st.done(drained)) break;
    if (st.canEmit(drained)) {
      uint8_t out[kPayload];
      const uint8_t len = st.emit(out);
      frames.emplace_back(out, out + len);
      ++chunk;
      continue;
    }
    // wantRows: compact the carried remainder, then append one batch.
    st.compact();
    const size_t kept = (size_t)batches[batch++];
    LogSample rows[kBatch];
    uint8_t* raw = reinterpret_cast<uint8_t*>(rows);
    for (size_t i = 0; i < kept * kRow; ++i) raw[i] = next_byte++;
    yes("a batch always fits after compact()", st.append(rows, (uint16_t)kept));
  }
  return frames;
}

static void checkStream(const std::vector<std::vector<uint8_t>>& frames, size_t bytes, uint16_t chunks) {
  eq("frames emitted == chunks announced", (long)frames.size(), (long)chunks);

  size_t total = 0;
  bool all_full_but_last = true;
  for (size_t i = 0; i < frames.size(); ++i) {
    total += frames[i].size();
    if (i + 1 < frames.size() && frames[i].size() != kPayload) all_full_but_last = false;
    if (frames[i].size() == 0 || frames[i].size() > kPayload) all_full_but_last = false;
  }
  eq("every byte sent exactly once", (long)total, (long)bytes);
  yes("every frame full except the last", all_full_but_last);

  // The stream must reassemble to the original byte sequence, in order.
  bool ordered = true;
  uint8_t expect = 0;
  for (const auto& f : frames)
    for (uint8_t b : f) { if (b != expect++) { ordered = false; break; } }
  yes("bytes arrive in order, nothing duplicated or dropped", ordered);
}

static void scenario(const char* name, const std::vector<int>& kept) {
  size_t rows = 0;
  for (int k : kept) rows += (size_t)k;
  const size_t bytes = rows * kRow;
  const uint16_t chunks = wire::chunksFor(bytes);

  std::printf("\n--- %s: %zu rows, %zu B, %u chunks announced ---\n", name, rows, bytes, chunks);
  checkStream(pack(kept, chunks), bytes, chunks);
}

/**
 * The same loop with 64-byte crank summaries (cross:FW-02): the metas
 * transfer packs records into the stage in batches of `per_batch`, two per
 * 128-byte frame, and an odd count must carry half a frame into the next
 * batch rather than restart one. Record bytes are the running counter again.
 */
static void metaScenario(const char* name, const std::vector<int>& per_batch) {
  size_t recs = 0;
  for (int k : per_batch) recs += (size_t)k;
  const size_t bytes = recs * wire::SIZE_CRANK_RECORD;
  const uint16_t chunks = wire::chunksFor(bytes);
  std::printf("\n--- %s: %zu records, %zu B, %u chunks announced ---\n", name, recs, bytes, chunks);

  std::vector<std::vector<uint8_t>> frames;
  Stager st; st.reset();
  size_t batch = 0; uint8_t next_byte = 0; uint16_t chunk = 0;
  for (;;) {
    const bool drained = batch >= per_batch.size();
    if (chunk >= chunks || st.done(drained)) break;
    if (st.canEmit(drained)) {
      uint8_t out[kPayload];
      const uint8_t len = st.emit(out);
      frames.emplace_back(out, out + len);
      ++chunk;
      continue;
    }
    st.compact();
    const int n = per_batch[batch++];
    for (int r = 0; r < n; ++r) {
      uint8_t rec[wire::SIZE_CRANK_RECORD];
      for (size_t i = 0; i < sizeof rec; ++i) rec[i] = next_byte++;
      yes("a 64-byte record fits after compact()", st.appendBytes(rec, sizeof rec));
    }
  }
  checkStream(frames, bytes, chunks);
}

// ⚠️ SOURCE-TEXT PINS ON Ble.cpp, because the bulk arms call Store and
// Bluedroid and cannot run here. Each names a call the transfer MUST make (or
// must not), so the next person who reintroduces the twelve-full-record scan or
// the index-based log read gets a failing suite rather than a slow phone. Read
// from the tree root (where the gate runs) or next to the test.
static std::string bleSource() {
  const char* paths[] = { "lib/Ble/src/Ble.cpp", "../lib/Ble/src/Ble.cpp" };
  for (const char* p : paths) {
    FILE* f = std::fopen(p, "rb");
    if (!f) continue;
    std::string s; char buf[4096]; size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) s.append(buf, n);
    std::fclose(f);
    return s;
  }
  return "";
}

int main() {
  std::printf("=== Ble.cpp's bulk arms, pinned as source text ===\n");
  {
    const std::string s = bleSource();
    yes("Ble.cpp was found and read", !s.empty());
    // FW-03: one ordering pass, one record (W1-019).
    yes("waveform: Store.findSlotBySeq() names the slot", s.find("Store.findSlotBySeq(") != std::string::npos);
    yes("waveform: ONE Store.loadCrankBySlot(), never a loadCrank(i) scan",
        s.find("Store.loadCrankBySlot(") != std::string::npos && s.find("Store.loadCrank(") == std::string::npos);
    yes("a refused record answers FRAME_ERROR BULK_ERR_RECORD_INVALID", s.find("BULK_ERR_RECORD_INVALID") != std::string::npos);
    // FW-03: the scratch is HELD for the transfer (W1-017), set AFTER arming
    // and released at every end.
    yes("Store.holdScratch() after sendBulkBuffer()",
        s.find("Store.holdScratch()") != std::string::npos
        && s.find("Store.holdScratch()") > s.find("sendBulkBuffer((const uint8_t *)"));
    yes("Store.releaseScratchHold() is called", s.find("Store.releaseScratchHold()") != std::string::npos);
    yes("Store.scratch() returning nullptr answers BULK_ERR_NO_SCRATCH", s.find("BULK_ERR_NO_SCRATCH") != std::string::npos);
    // W1-004: the samples scan reads under a latched base, and a moved ring is
    // FRAME_ERROR 4 rather than a silently skipped row.
    yes("samples: Store.logOldestRow() latched at arm", s.find("Store.logOldestRow()") != std::string::npos);
    yes("samples: Store.readLogFrom(), never Store.readLog() by bare index",
        s.find("Store.readLogFrom(") != std::string::npos && s.find("Store.readLog(") == std::string::npos);
    yes("a moved ring answers FRAME_ERROR BULK_ERR_LOG_MOVED", s.find("BULK_ERR_LOG_MOVED") != std::string::npos);
    yes("no bare error-code literals: every FRAME_ERROR uses a BULK_ERR_* name",
        s.find("const uint8_t code = 1;") == std::string::npos && s.find("const uint8_t code = 2;") == std::string::npos);
    // cross:FW-02 (W1-043): the 512-entry summary ring is served, through the
    // pump, with no 32 KB static and no single-pass walk.
    yes("ListCranks: Store.metaCount() decides the source", s.find("Store.metaCount()") != std::string::npos);
    yes("ListCranks: Store.loadMeta() reads the summary ring", s.find("Store.loadMeta(") != std::string::npos);
    yes("ListCranks: no static record buffer sized off the waveform ring",
        s.find("static uint8_t buf[SIZE_CRANK_RECORD") == std::string::npos
        && s.find("kMaxCrankMetas]") == std::string::npos);
    yes("ListCranks: the fallback walks the waveform ring by slotOrder() once, not loadCrankMeta(i)",
        s.find("Store.slotOrder(") != std::string::npos && s.find("Store.loadCrankMeta(") == std::string::npos);
    yes("ListCranks: metas per pass are budgeted by count", s.find("kMetasPerPass") != std::string::npos);
    yes("a summary whose waveform has left the ring loses kCflagWaveformStored",
        s.find("~kCflagWaveformStored") != std::string::npos);
  }

  std::printf("\n=== full batches: 768 B each, already frame-aligned ===\n");
  scenario("four full batches", {64, 64, 64, 64});

  std::printf("\n=== the case that truncated: filtered batches of varying size ===\n");
  scenario("ragged filter", {30, 64, 7, 64, 19});
  scenario("all small", {1, 1, 1, 1, 1});
  scenario("one row", {1});
  scenario("single partial batch", {30});
  scenario("empty middle batches", {64, 0, 0, 13});

  std::printf("\n=== degenerate ===\n");
  {
    const auto f = pack({}, 0);
    eq("no rows -> no frames", (long)f.size(), 0);
    const auto g = pack({0, 0}, 0);
    eq("rows all filtered out -> no frames", (long)g.size(), 0);
  }

  std::printf("\n=== 64-byte crank summaries through the same stager (cross:FW-02) ===\n");
  metaScenario("one record: half a frame", {1});
  metaScenario("three records in one batch: one full frame and a half", {3});
  metaScenario("odd batches carry half a frame across the boundary", {3, 5, 1, 7});
  metaScenario("twelve per batch (the room after compact), 512 records", std::vector<int>(42, 12));
  metaScenario("mixed with empties", {0, 2, 0, 0, 1, 0});

  std::printf("\n=== the stager's own bookkeeping ===\n");
  {
    Stager st; st.reset();
    eq("empty: staged 0", (long)st.staged(), 0);
    eq("empty: room is the whole stage", (long)st.room(), (long)wire::kStageBytes);
    yes("empty, not drained: wantRows", st.wantRows(false) && !st.canEmit(false) && !st.done(false));
    yes("empty, drained: done", st.done(true) && !st.canEmit(true) && !st.wantRows(true));
    uint8_t blob[200]; std::memset(blob, 0xAB, sizeof blob);
    yes("append 200", st.appendBytes(blob, 200));
    yes("200 staged, not drained: canEmit (a full frame is ready)", st.canEmit(false) && !st.wantRows(false));
    uint8_t out[kPayload];
    eq("emit returns 128", st.emit(out), 128);
    eq("72 left", (long)st.staged(), 72);
    yes("72 staged, not drained: wantRows, not canEmit", st.wantRows(false) && !st.canEmit(false));
    yes("72 staged, drained: canEmit (the last partial frame)", st.canEmit(true) && !st.done(true));
    eq("room before compact excludes the emitted prefix", (long)st.room(), (long)(wire::kStageBytes - 200));
    st.compact();
    eq("room after compact", (long)st.room(), (long)(wire::kStageBytes - 72));
    yes("after compact, at least one 64-row batch always fits", st.room() >= kBatch * kRow);
    yes("...and at least twelve 64-byte records", st.room() >= 12 * wire::SIZE_CRANK_RECORD);
    yes("an oversized append is refused whole", !st.appendBytes(blob, wire::kStageBytes));
    eq("...and changes nothing", (long)st.staged(), 72);
    eq("emit of the remainder returns 72", st.emit(out), 72);
    eq("emit when empty returns 0", st.emit(out), 0);
    // ⚠️ THE BOUNDARY ITSELF. Exactly one frame staged must go out now, not
    // wait for more rows: `staged > kBulkPayload` would hold a ready frame back
    // until the next batch landed, and with the stage sized at one batch plus
    // one frame that is the difference between "always fits" and "fits only
    // because the carry happened to be short". Pinned so the comparison cannot
    // be loosened by one character.
    st.reset();
    yes("append exactly 128", st.appendBytes(blob, kPayload));
    yes("exactly one frame staged, not drained: canEmit, not wantRows",
        st.canEmit(false) && !st.wantRows(false) && !st.done(false));
    yes("127 staged, not drained: wantRows (no full frame yet)",
        (st.reset(), st.appendBytes(blob, kPayload - 1), st.wantRows(false) && !st.canEmit(false)));
    eq("chunksFor(0) == 0", wire::chunksFor(0), 0);
    eq("chunksFor(128) == 1", wire::chunksFor(128), 1);
    eq("chunksFor(129) == 2", wire::chunksFor(129), 2);
    eq("chunksFor(32768) == 256 (one waveform)", wire::chunksFor(32768), 256);
  }

  std::printf("\n%s (%d failures)\n", fails ? "FAILED" : "all ok", fails);
  return fails ? 1 : 0;
}
