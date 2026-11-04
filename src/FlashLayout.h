// FlashLayout - what Store keeps on the 896 KB LittleFS partition, what each
// write costs, and the proof that the worst case fits. Pure: the host pins it
// (test/flashlayout_vectors.cpp) and the gnu++11 header check compiles it.
//
// ⚠️ WHY THERE IS A BUDGET AT ALL. Up to 0.29.x the cranks, the summaries and
// the log were each ONE ring file with a 12-byte header at offset 0, rewritten
// on every append. LittleFS cannot change bytes in place: a write into a file
// copies everything after it into fresh blocks first. So the header rewrite
// copied the whole 395 KB crank ring - about 97 blocks - and once the log
// filled, the partition had about 92. LittleFS ran out of space, and littlefs
// v2.9.1 (this core's) divides by zero formatting its "No more free space"
// message (lfs.c:689; fixed upstream in v2.9.2) - so every crank PANICked the
// board, on Lukesmobile on 2026-10-01, and the log rewrote 120 KB a minute.
//
// ⚠️ SO: NO WRITE COPIES MORE THAN ONE FILE, AND NO FILE IS BIG.
//   /crank/00 .. /crank/11   one waveform each (magic + CrankRecord), 9 blocks;
//                            saved as /crank/tmp then renamed over the slot,
//                            which is atomic and costs one waveform of space
//   /meta/00  .. /meta/13    the summary ring, 42 summaries per segment file
//   /log/00   .. /log/30     the slow log, 340 rows per segment file
// A segment is one block. An append copies at most that block; starting a
// segment truncates the oldest one, which frees exactly what it uses. Nothing
// is ever rewritten to change a counter: where a ring stands is read back from
// the segments' own headers at boot.
//
// ⚠️ AND RUNNING OUT IS STILL A CRASH, SO IT MUST NOT HAPPEN. Every write that
// can need a NEW block checks for it first (Store.cpp, haveRoom) and refuses
// rather than letting littlefs reach the divide. The static_asserts below are
// the reason a refusal should never be seen: the worst case leaves room.
#pragma once
#include <stdint.h>

#include "CrankRecord.h"
#include "LogSample.h"
#include "StorePolicy.h"   // store::kMaxLogRows

// How many crank WAVEFORMS the flash holds. ⚠️ PUBLIC BECAUSE THE BLE LAYER
// HAS TO AGREE WITH IT: it lived in Store.cpp's anonymous namespace while
// serviceBulk() hardcoded 16, so the transfer scanned half the ring. 12, down
// from 32, because a record is 32.9 KB at 8192 points - a dozen full-resolution
// cranks is a test session, and `crank csv` exports them before they are reused.
constexpr uint8_t kMaxCranksOnDisk = 12;

// How many crank SUMMARIES the history ring holds: 96 bytes each, so 512 of
// them - four to eight months of starts - cost less than two waveforms.
constexpr uint16_t kMaxCrankMetas = 512;

namespace flash {

constexpr uint32_t kBlockBytes      = 4096;                    // esp_littlefs block = flash sector
constexpr uint32_t kPartitionBlocks = 0xE0000u / kBlockBytes;  // partitions_wifi16.csv `spiffs`: 224

/**
 * Blocks a file of `bytes` takes, rounded UP. LittleFS keeps a file as a CTZ
 * skip list: block 0 is all data, every later block starts with a few
 * back-pointers. Counting 16 bytes of pointers per later block over-counts
 * (the mean is 8), which is the safe side for a budget.
 */
constexpr uint32_t fileBlocks(uint32_t bytes) {
  return bytes <= kBlockBytes ? 1u
                              : 1u + (bytes - kBlockBytes + (kBlockBytes - 16u) - 1u) / (kBlockBytes - 16u);
}

// ---- the waveform slots ------------------------------------------------------
constexpr uint32_t kSlotHeaderBytes = 4;   // the magic, so a file's layout is in the file
constexpr uint32_t kSlotBytes  = kSlotHeaderBytes + (uint32_t)sizeof(CrankRecord);
constexpr uint32_t kSlotBlocks = fileBlocks(kSlotBytes);

// ---- the segment rings -------------------------------------------------------
/** A ring of `cap` records kept as `segs` files of `perSeg` records each. */
struct SegGeom {
  uint32_t recBytes;
  uint32_t perSeg;
  uint32_t segs;
  uint32_t cap;
};
constexpr uint32_t kSegHeaderBytes = 8;    // magic, then the absolute index of record 0

constexpr uint32_t segsFor(uint32_t cap, uint32_t perSeg) {
  // One more than the cap needs: the segment being started truncates the
  // oldest, and the records it drops must all be older than the cap.
  return (cap + perSeg - 1u) / perSeg + 1u;
}
constexpr SegGeom kLogGeom  = {(uint32_t)sizeof(LogSample), 340u,
                               segsFor(store::kMaxLogRows, 340u), store::kMaxLogRows};
constexpr SegGeom kMetaGeom = {(uint32_t)sizeof(CrankMeta), 42u,
                               segsFor(kMaxCrankMetas, 42u), kMaxCrankMetas};

constexpr uint32_t segBytes(const SegGeom &g) { return kSegHeaderBytes + g.perSeg * g.recBytes; }

// ---- the budget ----------------------------------------------------------------
constexpr uint32_t kFsOverheadBlocks = 2u /* superblock + root pair */ + 3u * 2u /* three dir pairs */;
// In flight at once, at worst: a waveform being written beside the slot it
// replaces, and one segment's copy-on-write block.
constexpr uint32_t kTransientBlocks = kSlotBlocks + 1u;
// Kept free for littlefs itself - metadata compaction and block relocation
// need somewhere to go - and the margin every guarded write leaves behind.
constexpr uint32_t kReserveBlocks = 8u;

constexpr uint32_t kCrankBlocks = kMaxCranksOnDisk * kSlotBlocks;
constexpr uint32_t kLogBlocks   = kLogGeom.segs * fileBlocks(segBytes(kLogGeom));
constexpr uint32_t kMetaBlocks  = kMetaGeom.segs * fileBlocks(segBytes(kMetaGeom));
constexpr uint32_t kWorstCaseBlocks =
    kCrankBlocks + kLogBlocks + kMetaBlocks + kFsOverheadBlocks + kTransientBlocks + kReserveBlocks;

// What a guarded write must find free before it starts.
constexpr uint32_t kWaveformWriteBlocks = kSlotBlocks;   // the new copy, beside the old
constexpr uint32_t kSegmentStartBlocks  = 1u;            // a segment's first block

static_assert(segBytes(kLogGeom) <= kBlockBytes, "a log segment is one block");
static_assert(segBytes(kMetaGeom) <= kBlockBytes, "a summary segment is one block");
static_assert((kLogGeom.segs - 1u) * kLogGeom.perSeg >= kLogGeom.cap,
              "starting a log segment never drops a row the ring still owns");
static_assert((kMetaGeom.segs - 1u) * kMetaGeom.perSeg >= kMetaGeom.cap,
              "starting a summary segment never drops a summary the ring still owns");
static_assert(kSlotBlocks == 9, "a waveform slot is nine blocks - the budget below assumes it");
static_assert(kWorstCaseBlocks <= kPartitionBlocks,
              "the worst case - every ring full, a waveform in flight - must fit the partition");

// ---- ring arithmetic ------------------------------------------------------------
// A ring is `total` records ever appended (an absolute count that never wraps
// in practice: 2^32 rows at one every 10 s is 1,300 years) of which the newest
// `used` are kept. The rest of Store sees it as before - `cap` slots, a head
// and a used count - so StorePolicy's latch rules and the BLE pump are unchanged.

constexpr uint32_t segOf(const SegGeom &g, uint32_t abs) { return (abs / g.perSeg) % g.segs; }
constexpr uint32_t offOf(const SegGeom &g, uint32_t abs) { return abs % g.perSeg; }
constexpr uint32_t headOf(const SegGeom &g, uint32_t total) { return total % g.cap; }

/**
 * The absolute index of logical slot `slot`, or false when that slot holds
 * nothing (it is more than `used` back from the head). Slot s holds the newest
 * record whose index is congruent to s mod cap.
 */
inline bool absOfSlot(const SegGeom &g, uint32_t total, uint32_t used, uint32_t slot, uint32_t *abs) {
  if (slot >= g.cap || used == 0 || used > total || used > g.cap) return false;
  const uint32_t head = headOf(g, total);
  const uint32_t back = (head + g.cap - 1u - slot) % g.cap;   // 0 = the newest record
  if (back >= used) return false;
  *abs = total - 1u - back;
  return true;
}

/**
 * The oldest record still readable after `total` appends, given the oldest
 * the segments held before (`floor`). Starting the segment at `total - 1`
 * dropped everything older than the segs-1 segments behind it.
 */
constexpr uint32_t floorAfter(const SegGeom &g, uint32_t total, uint32_t floor) {
  return (total == 0u) ? floor
       : ((total - 1u) / g.perSeg < g.segs - 1u) ? floor
       : ((((total - 1u) / g.perSeg) - (g.segs - 1u)) * g.perSeg > floor
              ? (((total - 1u) / g.perSeg) - (g.segs - 1u)) * g.perSeg
              : floor);
}

/** How many records the ring serves: everything from `floor` up, at most `cap`. */
constexpr uint32_t usedOf(const SegGeom &g, uint32_t total, uint32_t floor) {
  return total - floor < g.cap ? total - floor : g.cap;
}

}  // namespace flash
