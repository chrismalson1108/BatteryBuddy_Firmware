// Frame packing for a bulk log transfer: every byte exactly once, and exactly
// as many frames as the header announced.
//   c++ -std=c++17 -O1 -Wall -o /tmp/bp test/bulkpack_vectors.cpp && /tmp/bp
//
// WARNING: THIS IS A MODEL OF pumpBulk's Send phase, NOT THE CODE ITSELF.
// The real packer lives in lib/Ble/src/Ble.cpp, which needs Arduino and cannot
// be built on the host. The arithmetic is reproduced here exactly; if the
// packer changes, change this with it. The bug it exists for was pure
// arithmetic, so a model catches it.
//
// THE BUG. The scan reads the log 64 rows at a time and filters each batch to
// the requested time window, so `kept` varies per batch. The packer used to
// emit each batch's bytes and then START A NEW FRAME for the next batch - so a
// batch of 30 rows (360 B) produced two full 128-byte frames and a 104-byte
// remainder, and the following batch began another frame. That yields MORE
// frames than `chunks` announced, and the `chunk < chunks` guard then stopped
// early: THE TAIL OF THE LOG WAS SILENTLY TRUNCATED. Carrying the remainder
// into the next batch keeps every frame full but the last.
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <vector>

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

constexpr size_t kPayload = 128;
constexpr size_t kRow     = 12;          // sizeof(LogSample)
constexpr size_t kBatch   = 64;          // rows per Store::readLog

/** Pack `kept_per_batch` batches of rows and return every frame's bytes. */
static std::vector<std::vector<uint8_t>> pack(const std::vector<int>& kept_per_batch,
                                              uint16_t chunks) {
  std::vector<std::vector<uint8_t>> frames;
  uint8_t stage[kBatch * kRow + kPayload];
  size_t  stage_len = 0, stage_off = 0;
  size_t  batch = 0;
  uint8_t next_byte = 0;
  uint16_t chunk = 0;

  for (;;) {
    const size_t staged  = stage_len - stage_off;
    const bool   drained = batch >= kept_per_batch.size();

    if (chunk >= chunks || (drained && staged == 0)) break;

    if (staged >= kPayload || (drained && staged > 0)) {
      const size_t len = staged > kPayload ? kPayload : staged;
      frames.emplace_back(stage + stage_off, stage + stage_off + len);
      stage_off += len;
      ++chunk;
      continue;
    }
    if (stage_off) { memmove(stage, stage + stage_off, staged); stage_len = staged; stage_off = 0; }
    const size_t kept = (size_t)kept_per_batch[batch++];
    for (size_t i = 0; i < kept * kRow; ++i) stage[stage_len + i] = next_byte++;
    stage_len += kept * kRow;
  }
  return frames;
}

static void scenario(const char* name, const std::vector<int>& kept) {
  size_t rows = 0;
  for (int k : kept) rows += (size_t)k;
  const size_t bytes = rows * kRow;
  const uint16_t chunks = (uint16_t)((bytes + kPayload - 1) / kPayload);

  std::printf("\n--- %s: %zu rows, %zu B, %u chunks announced ---\n", name, rows, bytes, chunks);
  const auto frames = pack(kept, chunks);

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

int main() {
  std::printf("=== full batches: 768 B each, already frame-aligned ===\n");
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

  std::printf("\n%s (%d failures)\n", fails ? "FAILED" : "all ok", fails);
  return fails ? 1 : 0;
}
