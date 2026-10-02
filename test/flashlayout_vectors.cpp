// FlashLayout.h: the 0.30 storage layout's budget and ring arithmetic.
//   c++ -std=c++17 -O1 -Wall -I src -o /tmp/fl test/flashlayout_vectors.cpp && /tmp/fl
//
// The budget is the reason the board stopped PANICking after every crank
// (FlashLayout.h, top): a full set of rings plus a waveform in flight must fit
// the 224-block partition with the reserve to spare. The static_asserts in the
// header enforce that at compile time; this pins the numbers they rest on, so a
// change to a record size or a capacity shows up here as a moved number.
//
// The ring arithmetic is checked against brute force: append N records to a
// model that keeps every one, and every logical slot must name the record the
// old single-file ring would have held there.
#include "../src/FlashLayout.h"

#include <cstdio>
#include <vector>

using namespace flash;

static int fails = 0;
static void eq(const char *what, unsigned long got, unsigned long want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-62s got %lu want %lu  %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static void yes(const char *what, bool ok) {
  if (!ok) fails++;
  std::printf("%-62s %s\n", what, ok ? "ok" : "FAIL");
}

/** Brute force: the ring's view, given every record appended so far is index 0..total-1. */
static void ringAgainstModel(const SegGeom &g, const char *name) {
  bool slotsOk = true, usedOk = true, floorOk = true;
  uint32_t floor = 0;
  const uint32_t laps = g.cap * 3 + g.perSeg * 2 + 7;
  for (uint32_t total = 1; total <= laps; ++total) {
    floor = floorAfter(g, total, floor);
    const uint32_t used = usedOf(g, total, floor);
    // A fresh ring keeps everything up to the cap - nothing is dropped early.
    if (used != (total < g.cap ? total : g.cap)) usedOk = false;
    // Starting a segment never drops a record the ring still serves.
    if (total - used < floor) floorOk = false;
    // Sample the slots (all of them for small totals, a stride after).
    const uint32_t stride = total < 64 ? 1 : 37;
    for (uint32_t slot = 0; slot < g.cap; slot += stride) {
      uint32_t abs = 0;
      const bool have = absOfSlot(g, total, used, slot, &abs);
      // The single-file ring held, at slot s, the newest index congruent to s.
      bool want = false;
      uint32_t wantAbs = 0;
      for (uint32_t back = 0; back < used; ++back) {
        const uint32_t a = total - 1 - back;
        if (a % g.cap == slot) { want = true; wantAbs = a; break; }
      }
      if (have != want || (have && abs != wantAbs)) slotsOk = false;
    }
  }
  char what[96];
  snprintf(what, sizeof(what), "%s: used() is min(total, cap) at every count", name);
  yes(what, usedOk);
  snprintf(what, sizeof(what), "%s: no served record is ever in a recycled segment", name);
  yes(what, floorOk);
  snprintf(what, sizeof(what), "%s: every slot names the record the old ring held", name);
  yes(what, slotsOk);
}

int main() {
  std::puts("-- the partition and the files --");
  eq("partition blocks (0xE0000 / 4096)", kPartitionBlocks, 224);
  eq("CrankRecord bytes", sizeof(CrankRecord), 32864);
  eq("a waveform slot file: magic + record", kSlotBytes, 32868);
  eq("...takes 9 blocks", kSlotBlocks, 9);
  eq("log segment: 340 rows of 12 B + header", segBytes(kLogGeom), 4088);
  eq("log segments (one spare beyond 10,000 rows)", kLogGeom.segs, 31);
  eq("summary segment: 42 of 96 B + header", segBytes(kMetaGeom), 4040);
  eq("summary segments (one spare beyond 512)", kMetaGeom.segs, 14);

  std::puts("\n-- the budget: every ring full, a waveform in flight --");
  eq("waveforms", kCrankBlocks, 108);
  eq("log", kLogBlocks, 31);
  eq("summaries", kMetaBlocks, 14);
  eq("worst case total", kWorstCaseBlocks, 179);
  yes("worst case fits the partition", kWorstCaseBlocks <= kPartitionBlocks);
  eq("blocks to spare in the worst case", kPartitionBlocks - kWorstCaseBlocks, 45);
  // The layout this replaced: a 97-block crank ring whose header rewrite
  // needed 97 MORE, beside a 30-block log - more than the partition had free.
  yes("the old 97-block header rewrite did NOT fit beside ring + log",
      97u > kPartitionBlocks - (97u + 30u + 4u));

  std::puts("\n-- fileBlocks: the CTZ bound --");
  eq("1 byte", fileBlocks(1), 1);
  eq("exactly a block", fileBlocks(4096), 1);
  eq("a block and a byte", fileBlocks(4097), 2);
  eq("the legacy 395 KB crank ring", fileBlocks(12 + 12 * 32864), 97);

  std::puts("\n-- the rings against a brute-force model --");
  ringAgainstModel(kLogGeom, "log");
  ringAgainstModel(kMetaGeom, "summaries");
  const SegGeom tiny = {4, 3, segsFor(7, 3), 7};   // awkward sizes: cap not a multiple of perSeg
  ringAgainstModel(tiny, "tiny ring (cap 7, 3 per segment)");

  std::puts("\n-- edges --");
  uint32_t abs = 123;
  yes("an empty ring holds nothing", !absOfSlot(kLogGeom, 0, 0, 0, &abs));
  yes("a slot past the cap holds nothing", !absOfSlot(kLogGeom, 50, 50, kLogGeom.cap, &abs));
  yes("used > total is refused", !absOfSlot(kLogGeom, 5, 6, 0, &abs));
  eq("segment of record 339 / 340", segOf(kLogGeom, 339) * 1000 + segOf(kLogGeom, 340), 1);
  eq("record 31 * 340 wraps to segment 0", segOf(kLogGeom, 31 * 340), 0);

  std::printf("\n%s\n", fails ? "FAILED" : "all ok");
  return fails ? 1 : 0;
}
