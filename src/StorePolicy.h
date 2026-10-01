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

// LittleFS's block size on this partition (partitions_ota.csv / the ESP32's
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
