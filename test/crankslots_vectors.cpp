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
#include "../src/StorePolicy.h"   // store::seqSeed - the seed rule the clear must honour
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
    // ⚠️ THE valid GATE ITSELF. Every invalid entry above carries seq 0, so a
    // findSeq that forgot `e[i].valid` still passed them all (a reviewer ran
    // the mutation). An invalid slot that happens to hold a non-zero seq - a
    // refused record whose bytes are still there - must not be found.
    Entry inv[3] = { {10, true}, {5, false}, {14, true} };
    eq("an INVALID slot holding seq 5 is not found (-1)",   (uint32_t)slots::findSeq(inv, 3, 5), (uint32_t)-1);
    eq("...while its valid neighbours are (14 -> slot 2)", (uint32_t)slots::findSeq(inv, 3, 14), 2);
  }

  std::printf("\n-- highest seq over ALL slots, not h.used of them (W2-025) -------\n");
  {
    // ⚠️ THE FIRST-EVER CRANK, TORN BETWEEN RECORD AND HEADER, RESEEDED THE
    // SEQUENCE AT 0. highestCrankSeq bounded its scan by the header's `used`,
    // which the brownout left at 0 while slot 0 held crank #1 - so the next
    // start became #1 again with a different waveform. The max is taken over
    // every slot that holds a record, and the header is repaired at mount.
    Entry e[4] = { {1, true}, {0, false}, {0, false}, {0, false} };
    eq("used==0 header, valid slot 0: highestSeq is still 1", slots::highestSeq(e, 4), 1);
    Entry f[4] = { {10, true}, {11, true}, {14, true}, {9, true} };
    eq("the max, wherever it sits (slot 2)", slots::highestSeq(f, 4), 14);
    Entry g[2] = { {0, false}, {0, false} };
    eq("an empty ring is 0", slots::highestSeq(g, 2), 0);
    eq("no entries is 0", slots::highestSeq(nullptr, 0), 0);
    eq("count of written slots (what h.used must equal)", slots::countValid(e, 4), 1);
    eq("count of written slots, full", slots::countValid(f, 4), 4);
  }

  std::printf("\n-- the seq the next crank continues from, across a clear ---------\n");
  {
    // ⚠️ A CLEAR THAT EMPTIES BOTH RINGS RESEEDS THE SEQUENCE AT 0. The app
    // keys cranks by (device, seq) and inserts with INSERT OR IGNORE, so after
    // `crank clear` and a reboot every new crank would be silently dropped as
    // a duplicate of one the phone already holds - the 2026-09 seq-reset bug
    // through a new door. clearCranks therefore persists the highest seq it is
    // about to delete as a FLOOR, written before either file is removed, and
    // the seed is the max of every source: both rings and the floor.
    eq("both rings empty, floor 17 (after a clear): seed 17",  store::seqSeed(0, 0, 17), 17);
    eq("waveform ring ahead of the floor: the ring wins",       store::seqSeed(21, 20, 17), 21);
    eq("summary ring ahead (torn save, W2-019): it wins",       store::seqSeed(20, 21, 17), 21);
    eq("floor ahead of both (the clear was recent): floor",     store::seqSeed(3, 4, 40), 40);
    eq("nothing anywhere: 0, the seed of a virgin board",       store::seqSeed(0, 0, 0), 0);
    eq("the floor to persist at a clear is the same max",       store::seqSeed(12, 12, 9), 12);
    // Monotonic: a second clear with nothing recorded since must not lower it.
    eq("second clear, rings empty, floor 12: still 12",         store::seqSeed(0, 0, 12), 12);
  }

  std::printf("\n-- which old-ring slots a migration carries forward (W2-026) -----\n");
  {
    // ⚠️ THE MIGRATION KEPT THE OLDEST RECORDS AND LEFT used > 12. A 30-record
    // v3 ring came through as 24 records in a 12-slot ring - slots 0-11 held
    // the OLDEST twelve, the newest sat in slots the reader never visits, and
    // every later waveform save failed for lack of space. The order below is
    // the NEWEST `keep` records of the old ring, oldest-first so the new ring
    // fills in time order.
    uint32_t out[32];
    eq("30 records, head 30, keep 12 -> 12 chosen",
       slots::migrationOrder(30, 30, 32, 12, out), 12);
    eq("...the oldest kept is old slot 18", out[0], 18);
    eq("...then 19", out[1], 19);
    eq("...the newest kept is old slot 29 (head - 1)", out[11], 29);
    eq("5 records, head 5, keep 12 -> all 5", slots::migrationOrder(5, 5, 32, 12, out), 5);
    eq("...from slot 0", out[0], 0);
    eq("...to slot 4", out[4], 4);
    // A ring that has wrapped: head 3 with 32 used means the newest is slot 2
    // and the oldest slot 3.
    eq("wrapped full ring, head 3, keep 12 -> 12", slots::migrationOrder(3, 32, 32, 12, out), 12);
    eq("...oldest kept is slot 23 (3 - 12 mod 32)", out[0], 23);
    eq("...then 24", out[1], 24);
    eq("...wraps to slot 0", out[9], 0);
    eq("...newest kept is slot 2", out[11], 2);
    eq("used 0 -> nothing", slots::migrationOrder(7, 0, 32, 12, out), 0);
    eq("used beyond cap is clamped to cap (a corrupt header)", slots::migrationOrder(0, 99, 32, 12, out), 12);
    eq("head beyond cap is taken modulo cap", slots::migrationOrder(34, 2, 32, 12, out), 2);
    eq("...so the slots are 0 and 1", out[0], 0);
    eq("no output buffer -> 0", slots::migrationOrder(30, 30, 32, 12, nullptr), 0);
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
