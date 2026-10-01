// Which waveform gets overwritten, and in what order they are read back.
//
//   c++ -std=c++17 -O1 -Wall -o /tmp/cs test/crankslots_vectors.cpp && /tmp/cs
//
// ⚠️ THE DEFECT THIS EXISTS FOR: the ring wrote at head and advanced, so the
// OLDEST waveform went first regardless of whether anyone had a copy. A crank
// the phone had never seen was overwritten while a crank already safe in the
// cloud sat in the next slot. That is silent and total - the measurement is
// gone from the device, the phone and the mirror at once.

#include "../src/CrankSlots.h"
#include <cstdio>

static int fails = 0;
static void eq(const char* what, uint32_t got, uint32_t want) {
  if (got != want) fails++;
  std::printf("%-62s got %5u  want %5u  %s\n", what, got, want, got == want ? "ok" : "FAIL");
}
static void boolv(const char* what, bool got, bool want) {
  if (got != want) fails++;
  std::printf("%-62s got %5s  want %5s  %s\n", what, got ? "true" : "false",
              want ? "true" : "false", got == want ? "ok" : "FAIL");
}

using slots::Entry;

int main() {
  std::printf("-- filling up ---------------------------------------------------\n");
  {
    Entry e[4] = { {1, true}, {2, true}, {0, false}, {0, false} };
    eq("an empty slot is taken before anything is overwritten",
       slots::pickSlot(e, 4, 0, nullptr), 2);
  }

  std::printf("\n-- THE DEFECT: full, nothing confirmed --------------------------\n");
  {
    // durableSeq 0 = the phone has never told us anything, or NVS was wiped.
    // Falls back to oldest-first, which is what it always did.
    Entry e[4] = { {10, true}, {11, true}, {8, true}, {9, true} };
    bool safe = true;
    eq("with nothing confirmed, the oldest goes", slots::pickSlot(e, 4, 0, &safe), 2);
    boolv("...and the caller is told the copy is being lost", safe, false);
  }

  std::printf("\n-- the policy that was deleted, and why ------------------------\n");
  {
    // ⚠️ THE ORIGINAL PLAN WAS TO PREFER OVERWRITING A CONFIRMED WAVEFORM.
    // It cannot do anything: "durable" means seq <= durableSeq and the oldest
    // slot holds the smallest seq, so if any slot is durable the oldest one
    // is. These cases pin that, so nobody re-adds the scan.
    Entry e[4] = { {10, true}, {11, true}, {8, true}, {9, true} };
    eq("nothing confirmed -> oldest (slot 2, seq 8)",
       slots::pickSlot(e, 4, 0, nullptr), 2);
    eq("some confirmed    -> the SAME slot", slots::pickSlot(e, 4, 10, nullptr), 2);
    eq("all confirmed     -> the SAME slot", slots::pickSlot(e, 4, 9999, nullptr), 2);
  }

  std::printf("\n-- what the watermark CAN do: say what is being lost ------------\n");
  {
    Entry e[3] = { {8, true}, {9, true}, {10, true} };
    bool safe = false;
    slots::pickSlot(e, 3, 8, &safe);
    boolv("overwriting a confirmed crank is reported as safe", safe, true);

    slots::pickSlot(e, 3, 7, &safe);
    boolv("overwriting an unconfirmed one is reported as a loss", safe, false);

    // ⚠️ A WATERMARK OF 0 IS "NOTHING CONFIRMED", NOT "ALL CONFIRMED". It is
    // the value on a device that has never been told and on one whose NVS was
    // wiped; reading it the other way would silence the warning exactly when
    // the device knows least.
    slots::pickSlot(e, 3, 0, &safe);
    boolv("a zero watermark reports a loss, not safety", safe, false);
  }

  std::printf("\n-- read order, which the slot choice breaks if it is ignored ----\n");
  {
    // After a durable reuse the newest crank sits in the MIDDLE of the ring.
    // Reading head-relative would present them out of order, which looks like
    // corruption rather than like a missing sort.
    Entry e[4] = { {10, true}, {11, true}, {14, true}, {9, true} };
    uint32_t order[4];
    eq("four entries ordered", slots::orderByAge(e, 4, order), 4);
    eq("newest first  (seq 14, slot 2)", order[0], 2);
    eq("then seq 11,  slot 1",           order[1], 1);
    eq("then seq 10,  slot 0",           order[2], 0);
    eq("oldest last   (seq 9, slot 3)",  order[3], 3);
  }
  {
    Entry e[4] = { {10, true}, {0, false}, {14, true}, {0, false} };
    uint32_t order[4];
    eq("empty slots are skipped, not ordered as seq 0",
       slots::orderByAge(e, 4, order), 2);
    eq("newest of the two", order[0], 2);
  }

  std::printf("\n-- seq -> slot, the lookup the waveform transfer uses (W1-019) --\n");
  {
    // ⚠️ THE TRANSFER USED TO LOAD ALL TWELVE 32.9 KB RECORDS TO FIND ONE SEQ,
    // re-sorting the ring before each: 156 file opens and 394 KB of flash reads
    // in a single loop() pass when the seq was not there - which is the normal
    // case once the app's history is deeper than the ring. The lookup now reads
    // twelve 96-byte metas and this decides which ONE record to load.
    Entry e[4] = { {10, true}, {0, false}, {14, true}, {9, true} };
    eq("a present seq returns its slot (14 -> slot 2)", (uint32_t)slots::findSeq(e, 4, 14), 2);
    eq("the oldest present seq too (9 -> slot 3)",      (uint32_t)slots::findSeq(e, 4, 9), 3);
    eq("an absent seq is -1, not a guess",              (uint32_t)slots::findSeq(e, 4, 11), (uint32_t)-1);
    // seq 0 is "never written"; an invalid slot also carries seq 0, so a
    // lookup for 0 must never match an empty slot and serve its bytes.
    eq("seq 0 is -1 even though an empty slot holds 0", (uint32_t)slots::findSeq(e, 4, 0), (uint32_t)-1);
    eq("no entries -> -1",                              (uint32_t)slots::findSeq(nullptr, 0, 14), (uint32_t)-1);
  }

  std::printf("\n-- degenerate inputs --------------------------------------------\n");
  {
    uint32_t order[1];
    eq("no entries orders nothing", slots::orderByAge(nullptr, 0, order), 0);
    eq("no entries picks slot 0 rather than reading memory",
       slots::pickSlot(nullptr, 0, 5, nullptr), 0);
    Entry one[1] = { {7, true} };
    eq("a single full slot is reused", slots::pickSlot(one, 1, 0, nullptr), 0);
  }

  std::printf("\n%s  (%d failure%s)\n", fails ? "FAILED" : "all vectors pass",
              fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
