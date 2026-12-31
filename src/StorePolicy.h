// When the slow log may touch the flash, and what it holds in RAM while it may
// not. Pure, so test/storepolicy_vectors.cpp decides every case on the host:
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/storepolicy_vectors.cpp -o /tmp/sp && /tmp/sp
//
// ⚠️ A LOG ROW IS A MULTI-SECOND FLASH REWRITE, AND IT WAS SCHEDULED AT THE
// MOMENT THE KEY TURNED (W2-011). Every row rewrites the ring header at offset
// 0, and LittleFS's copy-on-write turns that into a rewrite of the whole file:
// 46 sector erases for a full log, 2-3 s at 60 ms a block. main.cpp switched
// the drive capture on at KeyOn, Store::poll wrote a row in the same pass, and
// the starter engaged while the erases were still going. The sampler saw about
// one conversion per 46 ms erase. Three of nine live cranks lost conversions
// that way, with no flag on the record; a 45 ms erase over the 16 ms inrush
// trough would understate r_int and nothing would say so.
//
// So: NEVER WRITE THE LOG WHILE A CRANK IS PLAUSIBLE. KeyOn and Cranking hold
// the flash, and so do the kPostKeyHoldMs after leaving either, because a
// failed start is retried within seconds. The rows are not dropped: Store keeps
// them in RAM (HeldRows) and flushes one per loop() pass once the hold lifts,
// so no single pass grows long. The crank RECORD is never held - saveCrank
// runs from the event itself, and that is the measurement nothing can recreate.
//
// ⚠️ WHAT THIS COSTS, STATED RATHER THAN HIDDEN (A04). Held rows live in RAM.
// A reset while the flash is held - a brownout on the crank, a watchdog panic -
// loses them: up to kHeldRows rows, or the whole KeyOn window plus five
// seconds, are then ABSENT from the log rather than mis-timed or written with
// the sampler starved. The crank record itself is on flash by then. That is the
// trade, and it is the right one: a gap in a 10 s chart against a hole in the
// one 256 us waveform the board exists to capture.
//
// ⚠️ AND THE HOLD HAS A CEILING, BECAUSE THE CLASSIFIER CAN STICK. flashHold is
// stateless per pass and recomputed from car::State, so a car parked with the
// headlights on - which the classifier may well call KeyOn for as long as the
// load lasts - would hold the log for ever. After kMaxHoldMs of continuous key
// states the rows are written anyway: ten minutes without the log is a chart
// gap; an evening without it is a lost rest.

#pragma once
#include <stdint.h>
#include "CarState.h"
#include "LogSample.h"

namespace store {

// How long after leaving KeyOn/Cranking the flash stays held. A driver who
// fails to start tries again within seconds; the data shows 5-6 s gaps.
constexpr uint32_t kPostKeyHoldMs = 5000;
// The ceiling on a continuous hold - see the note at the top.
constexpr uint32_t kMaxHoldMs = 600000;

/**
 * Whether Store::poll must stay off the flash this pass.
 *
 * `msSinceLeftKeyOrCrank` is the time since the car last LEFT KeyOn or
 * Cranking; a caller that has never seen either passes a large value
 * (UINT32_MAX), not 0 - 0 would read as "left it this instant" and hold the
 * first five seconds of every boot. `msInKeyStates` is how long the car has
 * been continuously in KeyOn/Cranking, for the ceiling; it is ignored outside
 * those states.
 */
inline bool flashHold(car::State st, uint32_t msSinceLeftKeyOrCrank, uint32_t msInKeyStates) {
  const bool keyState = (st == car::State::KeyOn) || (st == car::State::Cranking);
  if (keyState) return msInKeyStates < kMaxHoldMs;
  return msSinceLeftKeyOrCrank < kPostKeyHoldMs;
}

// How many rows RAM keeps while the flash is held. 32 x 12 B = 384 B. At the
// 10 s drive interval that is five minutes of rows; a KeyOn window is seconds,
// and a hold that reaches the ceiling has already dropped the older ones.
constexpr uint8_t kHeldRows = 32;

/**
 * The rows written while the flash was held, oldest first on the way out.
 *
 * When full it keeps the NEWEST kHeldRows and counts what it dropped, so the
 * chart that comes out of a long hold ends at the right moment and the console
 * can say how many rows went missing before it. Plain aggregate on purpose:
 * it is a member of a class that is constructed before main() on the board,
 * and reset() is what initialises it.
 */
struct HeldRows {
  LogSample rows[kHeldRows];
  uint8_t   head;      // next slot to write
  uint8_t   count;     // rows held, <= kHeldRows
  uint32_t  dropped;   // rows pushed out by newer ones since the last reset

  void reset() { head = 0; count = 0; dropped = 0; }

  void push(const LogSample &s) {
    rows[head] = s;
    head = (uint8_t)((head + 1) % kHeldRows);
    if (count < kHeldRows) ++count;
    else if (dropped != 0xFFFFFFFFu) ++dropped;   // the oldest was overwritten
  }

  /** The oldest held row, removed. False when nothing is held. */
  bool pop(LogSample *out) {
    if (!count || !out) return false;
    const uint8_t oldest = (uint8_t)((head + kHeldRows - count) % kHeldRows);
    *out = rows[oldest];
    --count;
    return true;
  }
};

/* ---- the log ring under a transfer (W1-004) ------------------------------ *
 * The slow log is a ring of kMaxLogRows 12-byte rows behind a {head, used}
 * header. Readers address rows OLDEST-FIRST: row 0 is the oldest, which is
 * slot 0 until the ring has wrapped and slot `head` (the next to be
 * overwritten) once it has.
 *
 * ⚠️ A SAMPLES TRANSFER SPANS MANY loop() PASSES, AND THE LOG WRITES UNDER
 * IT. Store::readLog re-derives the oldest slot from the header on every call,
 * so once the ring is full every writeRow moves row 0 by one slot and the
 * transfer's cursor - a row INDEX - now names the next row: one row is skipped
 * with no sign on the wire. (Before the wrap, appends land past rows_total and
 * move nothing; that case is harmless and these helpers say so.) The pump
 * therefore latches logOldestSlot() when the transfer starts and reads through
 * Store::readLogFrom(base, ...), which refuses - 0 rows - the moment a row the
 * cursor has not yet consumed has been overwritten (logRowsIntactFrom, below);
 * the BLE layer answers FRAME_ERROR 4, "log ring moved under the transfer",
 * and the app retries once from a fresh latch.
 *
 * Aliasing - head returning to `base` after exactly kMaxLogRows writes - would
 * need 10,000 rows inside one transfer, 27 hours at the fastest 10 s cadence
 * against a transfer of seconds. Not guarded, stated.
 * ------------------------------------------------------------------------- */

// Rows in the log ring. 10,000 x 12 B = 120 KB, about seven days at one row a
// minute; halved from 20,000 to make room for full-resolution crank records
// on the same 896 KB partition. Store.cpp sizes the file from this.
constexpr uint32_t kMaxLogRows = 10000;

/** The slot holding the OLDEST row: 0 until the ring has wrapped, then head. */
inline uint32_t logOldestSlot(uint32_t head, uint32_t used, uint32_t cap) {
  return (used >= cap) ? head : 0;
}

/**
 * Whether a transfer that latched `base` as the oldest slot may still read
 * rows by index. False the moment a row it could name has been overwritten,
 * and for a base that is not a slot of this ring at all.
 */
inline bool logBaseHolds(uint32_t base, uint32_t head, uint32_t used, uint32_t cap) {
  return base < cap && logOldestSlot(head, used, cap) == base;
}

/* ---- ...and which rows an append actually destroys ------------------------ *
 * ⚠️ logBaseHolds IS ALL-OR-NOTHING, AND A FULL RING MOVES ON EVERY ROW. Once
 * the 10,000-row ring has wrapped, each writeRow overwrites the oldest slot,
 * so one append during a Samples transfer refused the REST of it - Probe or
 * Send - and during the 10 s rest/drive capture a transfer longer than ten
 * seconds collided on the attempt AND its single retry.
 *
 * But k appends since the latch overwrite exactly the slots base..base+k-1,
 * which are relative rows 0..k-1 under the latched base. Every row at index
 * >= k is the row it was when the transfer latched. So a read starting at
 * `firstRow` is exact while k <= firstRow, and the refusal is now that and
 * only that. (The pump also starts its Send pass at the first in-window row
 * the Probe found, so overwrites of old out-of-window rows never matter.)
 *
 * logBaseHolds stays as the k == 0 case; the vectors pin the equivalence.
 * Aliasing after kMaxLogRows appends inside one transfer is still not
 * guarded, as above.
 * ------------------------------------------------------------------------- */

/**
 * How many latched rows (relative rows 0..k-1 under `base`) have been
 * overwritten since `base` was latched. 0 until the ring has wrapped: before
 * the wrap, appends land past every latched row. `base` must be a slot
 * (< cap); logRowsIntactFrom refuses one that is not.
 */
inline uint32_t logRowsOverwritten(uint32_t base, uint32_t head, uint32_t used, uint32_t cap) {
  if (used < cap || base >= cap) return 0;
  return (head + cap - base) % cap;
}

/**
 * Whether rows from `firstRow` onward, indexed under the latched `base`, are
 * still the rows they were at the latch. Before the wrap the oldest slot is
 * always 0, so a base that is not 0 means the ring was cleared or rebuilt
 * under the transfer and nothing the cursor names exists - refused.
 */
inline bool logRowsIntactFrom(uint32_t base, uint32_t firstRow,
                              uint32_t head, uint32_t used, uint32_t cap) {
  if (base >= cap) return false;
  if (used < cap) return base == 0;
  return logRowsOverwritten(base, head, used, cap) <= firstRow;
}

/* ---- deciding a run of log rows without reading them (0.30.1) ------------- *
 * A history request cannot announce its size until it knows how many rows fall
 * in [since, until], and it used to read all 10,000 rows to find out - 157
 * reads before the first frame, which timed the phone out (2026-10-02). Store
 * now keeps each log segment's lowest and highest epoch_s (SegRing::keyBounds),
 * and a run of rows inside one segment is decided from those alone when it can
 * be: every row in, or every row out. A run that straddles is read and filtered
 * row by row, as before, so this never decides a row differently from reading
 * it - it only skips reads whose answer is already known.
 *
 * ⚠️ NOT A SEARCH ON EPOCH ORDER. The rows are in write order, and the clock
 * can step BACK (a phone sync correcting a fast RC oscillator) or read 0 (no
 * sync since power-on), so epochs are not monotonic and a binary search would
 * drop rows exactly where the app's reboot lookback looks.
 * ------------------------------------------------------------------------- */
enum class RunVerdict : uint8_t { AllOut, AllIn, Straddles };

/** What keys bounded by [lo, hi] say about every one of them against [since, until]. */
constexpr RunVerdict windowVerdict(uint32_t lo, uint32_t hi, uint32_t since, uint32_t until) {
  return (since > until || hi < since || lo > until) ? RunVerdict::AllOut
       : (lo >= since && hi <= until)                ? RunVerdict::AllIn
       :                                               RunVerdict::Straddles;
}

/* ---- the crank sequence across a clear ------------------------------------ *
 * ⚠️ A CLEAR THAT EMPTIES BOTH RINGS RESEEDS THE SEQUENCE AT 0. Sampler::begin
 * continues crank numbering from the highest seq on flash; the app keys cranks
 * by (device, seq) and inserts with INSERT OR IGNORE. So `crank clear` (or
 * CMD_CLEAR_CRANKS, 0x08) followed by a reboot would hand out #1, #2, #3 again
 * for new events, and the phone would drop every one of them as a duplicate it
 * already holds - the 2026-09 seq-reset bug through a new door, and silent.
 *
 * So the highest seq a clear is about to delete is persisted as a FLOOR (NVS,
 * written BEFORE either file is removed, so a torn clear keeps it), and the
 * seed is the max of every source. Store::highestMetaSeq() folds the floor in,
 * so the existing seed in Sampler::begin needs no change.
 * ------------------------------------------------------------------------- */

/** The seq the next crank continues from: the highest of the two rings and the floor. */
inline uint32_t seqSeed(uint32_t waveformRingSeq, uint32_t summaryRingSeq, uint32_t floor) {
  uint32_t best = waveformRingSeq;
  if (summaryRingSeq > best) best = summaryRingSeq;
  if (floor > best) best = floor;
  return best;
}

/* ---- 0.46.0: the floor follows EVERY crank, not only a clear ------------- *
 * ⚠️ A WIPED OR MOVED LittleFS RESTARTED THE NUMBERING AT #1. The floor used to
 * be written only by clearCranks() and the 0.30 migration, so a store emptied
 * any other way - a USB flash that moves `spiffs` to another table's offset
 * (0x610000 <-> 0x310000), where LittleFS formats empty - seeded 0. Board
 * 1c8f5733cfae, 2026-11-05: the phone held #1-#11, the board numbered its next
 * two starts #1 and #2, and INSERT OR IGNORE on (device, seq) dropped both.
 *
 * So Store::saveCrank raises the NVS floor to the crank's seq BEFORE either
 * file is written (reserveSeq): the number is spent before the record exists,
 * the same order clearCranks uses. A cut between the two leaves a GAP (the
 * number is never handed out again), never a reuse. Only an NVS erase - the
 * whole flash - can restart the count, and `crank floor <n>` is the repair.
 * ------------------------------------------------------------------------- */

/* ---- the clock floor on a sleep cycle's timed wake (0.50.0, review) ---------- *
 * Store::poll saves the clock floor on the first poll of EVERY boot (W1-035: a
 * board in a boot loop must still move it). A sleeping board boots once a
 * minute, so that rule alone was a new NVS entry per wake, 1,440 a day - the
 * figure Store.cpp's own comment rules out. The RTC carries the time through a
 * deep sleep, so the floor only matters if the power is cut: on a timed wake it
 * is saved when it has fallen this far behind the clock, which is the cadence
 * of a board that never slept.
 * ------------------------------------------------------------------------- */
constexpr uint32_t kWakeFloorEveryS = 600;
/** On a timed wake: is the floor far enough behind to be worth a write? Unknown (UINT32_MAX) is. */
inline bool wakeFloorDue(uint32_t floorBehindS) { return floorBehindS >= kWakeFloorEveryS; }

/** The seq the next crank takes: one above the counter or the floor, whichever is higher. */
inline uint32_t nextSeq(uint32_t lastSeq, uint32_t floor) {
  return (floor > lastSeq ? floor : lastSeq) + 1u;
}

/**
 * The highest floor `crank floor <n>` may set. The floor only ever rises, so a
 * typo cannot be taken back, and a value near 2^32 would wrap the counter to
 * seq 0, which every loader refuses (crankMetaSane). 65,535 starts is
 * decades of driving; nothing real is near it.
 */
// ⚠️ 65,535, NOT A ROUND MILLION: crankCount goes to the app as a u16 (BleWire.h, bytes 24-25). A floor above it
// wraps the count the app compares against what it holds, and the app would refetch from 0 on every sync for ever
// - set by one typo, or by any BLE central through the unauthenticated remote console, undone only by an NVS erase.
constexpr uint32_t kMaxSeqFloor = 65535u;

/**
 * `crank floor <n>`'s argument: decimal digits only, trailing spaces allowed,
 * 1..kMaxSeqFloor. No sign, no hex, no trailing junk - strtoul would read
 * "-1" as 4294967295 and "11x" as 11. Returns false and leaves *out alone
 * on anything else.
 */
inline bool parseSeqFloor(const char *txt, uint32_t *out) {
  if (!txt || !out) return false;
  uint32_t v = 0;
  const char *p = txt;
  if (*p < '0' || *p > '9') return false;
  while (*p >= '0' && *p <= '9') {
    v = v * 10u + (uint32_t)(*p - '0');
    if (v > kMaxSeqFloor) return false;   // checked every digit, so it cannot overflow
    ++p;
  }
  while (*p == ' ' || *p == '\t') ++p;
  if (*p != '\0' || v == 0) return false;
  *out = v;
  return true;
}

// LittleFS's block size on this partition (partitions_wifi16.csv / the ESP32's
// 4 KB sectors). Only the estimate below reads it.
constexpr uint32_t kFlashBlockBytes = 4096;

/**
 * How many blocks an in-place write of `len` bytes at `off` into a file of
 * `fileBytes` costs, ESTIMATED.
 *
 * ⚠️ A MODEL, NOT A MEASUREMENT, AND THE LOG LINE SAYS "est." LittleFS files
 * are copy-on-write skip lists: a block holds pointers back to earlier blocks,
 * so changing block k means rewriting k and every block after it. An in-place
 * write therefore costs the blocks from the one containing `off` to the end of
 * the file (or of the write, if it grows the file) - a 96-byte header rewrite
 * at offset 0 of a full 395 KB ring is about 97 blocks, which is the whole
 * reason D4 exists. Metadata blocks and the allocator's own writes are not
 * counted. The number this produces is to be compared with Chris's "saved in
 * X ms" reading from the board, not quoted as a fact about the flash.
 */
inline uint32_t estimatedEraseBlocks(uint32_t fileBytes, uint32_t off, uint32_t len) {
  const uint32_t end   = (off + len > fileBytes) ? off + len : fileBytes;
  const uint32_t first = off / kFlashBlockBytes;
  const uint32_t last  = end ? (end - 1) / kFlashBlockBytes : 0;
  return end ? last - first + 1 : 0;
}

}  // namespace store
