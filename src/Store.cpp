// Store - crank records and the slow log on LittleFS (see Store.h).

#include "Store.h"
#include "Ota.h"
#include "CrankSlots.h"
#include "CrankLayouts.h"
#include "LogCodec.h"
#include "Clock.h"

#include <LittleFS.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <math.h>
#include <Log.h>

#include "TempSense.h"

StoreClass Store;

namespace {

const char *const kRule    = "----------------------------------------";
const char *const kCrankFs = "/cranks.bin";
const char *const kLogFs   = "/log.bin";
// The crank HISTORY: summaries only, so months of them fit where a dozen
// waveforms do. See the note on Store::metaCount().
const char *const kMetaFs  = "/crankmeta.bin";

// Ring bounds. A log that can grow without limit fills the partition and then
// fails silently at the worst possible moment, so both files wrap. The log's
// bound lives in StorePolicy.h now, where the base-row latch helpers the
// samples pump uses are vector-tested against the same number.
constexpr uint32_t kMaxLogRows      = store::kMaxLogRows;

// Both files are ring buffers with a tiny header so the wrap position survives
// a reboot. Without the header, "which record is newest" would have to be
// inferred from timestamps that are zero until the app syncs the clock.
struct RingHeader {
  uint32_t magic;
  uint32_t head;      // next slot to write
  uint32_t used;      // how many slots hold data
};
// ⚠️ THE MAGIC CARRIES sizeof(CrankRecord) ON PURPOSE. The ring stores the
// struct as raw bytes, so ANY change to its layout makes every record already
// on flash garbage - and the failure is silent: the old bytes still parse, they
// just mean something else. Folding the size in means a struct change
// invalidates the ring automatically instead of relying on whoever edits
// Sampler.h remembering to bump a constant here. Adding epoch_s is exactly that
// change, and this is what stops the records written before it from being read
// back with their fields shifted.
constexpr uint32_t kCrankMagic =
    (0x424243524e4bULL & 0xFFFFFFFF) ^ (uint32_t)sizeof(CrankRecord);
// Same discipline as kCrankMagic: the magic carries the struct size, so any
// change to CrankMeta's layout invalidates the ring rather than reinterpreting
// old bytes under a new meaning.
constexpr uint32_t kMetaMagic = 0x4d455441u ^ (uint32_t)sizeof(CrankMeta);
// ⚠️ VALUE-IDENTICAL TO THE IMPLICIT TRUNCATION THIS REPLACES. "BBLOG" is five
// bytes and does not fit a uint32_t; the compiler was silently keeping the low
// four (0x424c4f47) and warning about it. Writing the masked value out changes
// nothing on disk - existing log rings stay readable - and stops a real
// overflow warning from being lost in the noise of an expected one.
constexpr uint32_t kLogMagic   = 0x424c4f47;   // low 32 bits of "BBLOG"

// The old layouts, their magics and the per-record conversions live in
// CrankLayouts.h, where the host can run them under AddressSanitizer - see the
// note at the top of that file for the 31 KB over-read that lived here.
const char *const kCrankTmp = "/cranks.mig";

bool readHeader(const char *path, RingHeader *h, uint32_t magic) {
  File f = LittleFS.open(path, "r");
  if (!f) return false;
  const bool ok = (f.read((uint8_t *)h, sizeof(*h)) == sizeof(*h)) && h->magic == magic;
  f.close();
  return ok;
}

bool writeHeader(const char *path, const RingHeader &h) {
  File f = LittleFS.open(path, "r+");
  if (!f) f = LittleFS.open(path, "w+");
  if (!f) return false;
  f.seek(0);
  const bool ok = f.write((const uint8_t *)&h, sizeof(h)) == sizeof(h);
  f.close();
  return ok;
}

}  // namespace

namespace {
// ⚠️ A SEPARATE NVS NAMESPACE FROM Calib. Sharing one would put a value written
// every ten minutes next to the calibration, on a store whose whole risk is a
// partial write losing the zero.
const char *const kClockNs  = "bbclock";
// The crank-seq floor clearCranks persists (see store::seqSeed). Same
// namespace as the watermarks, for the same reason they share the clock's: a
// fact about how far this device has got, written rarely. NVS keys are capped
// at 15 characters and a longer one fails silently (Calib.cpp) - this is 8.
const char *const kSeqFloorKey = "seqfloor";
Preferences clock_prefs;
bool clock_ns_open = false;

void openClockNs() {
  if (!clock_ns_open) clock_ns_open = clock_prefs.begin(kClockNs, false);
}
// Rewrites a v1 crank ring in the current layout. Returns false when there is
// nothing to migrate, which is the normal case on every boot after the first.
bool migrateCrankRing() {
  RingHeader old_h{};
  uint8_t from = 0;
  if      (readHeader(kCrankFs, &old_h, kCrankMagicV1)) from = 1;
  else if (readHeader(kCrankFs, &old_h, kCrankMagicV2)) from = 2;
  else if (readHeader(kCrankFs, &old_h, kCrankMagicV3)) from = 3;
  else if (readHeader(kCrankFs, &old_h, kCrankMagicV4)) from = 4;
  else return false;
  if (old_h.used == 0) return false;

  const size_t src_size = (from == 1) ? sizeof(CrankRecordV1)
                        : (from == 2) ? sizeof(CrankRecordV2)
                        : (from == 3) ? sizeof(CrankRecordV3)
                                      : sizeof(CrankRecordV4);
  LOG("Store: crank ring is layout v", from, "-", old_h.used,
      "records. Migrating rather than discarding them.");

  // Into a temp file, then swap. An in-place rewrite that loses power halfway
  // leaves a ring that is neither layout, on a board whose defining event is a
  // voltage collapse.
  LittleFS.remove(kCrankTmp);
  File out = LittleFS.open(kCrankTmp, "w+");
  File in  = LittleFS.open(kCrankFs, "r");
  if (!out || !in) {
    LOG("Store: could not open files for migration - ring left untouched");
    if (out) out.close();
    if (in) in.close();
    return false;
  }

  RingHeader nh{kCrankMagic, 0, 0};
  out.write((const uint8_t *)&nh, sizeof(nh));

  // One record at a time: a CrankRecordV1 is about 1 KB and two of them plus a
  // CrankRecord will not sit on this task's stack, so they are heap.
  CrankRecordV1 *v1  = (CrankRecordV1 *)malloc(sizeof(CrankRecordV1));
  CrankRecordV2 *v2s = (CrankRecordV2 *)malloc(sizeof(CrankRecordV2));
  CrankRecordV3 *v3s = (CrankRecordV3 *)malloc(sizeof(CrankRecordV3));
  CrankRecordV4 *v4s = (CrankRecordV4 *)malloc(sizeof(CrankRecordV4));
  CrankRecord   *v2  = (CrankRecord *)malloc(sizeof(CrankRecord));
  uint32_t moved = 0;
  if (v1 && v2s && v3s && v4s && v2) {
    // ⚠️ WALK THE OLD RING IN ITS OWN ORDER, NOT SLOT ORDER, AND KEEP ONLY ITS
    // NEWEST TWELVE. A ring that has wrapped holds its oldest record at
    // (head - used), not at slot 0, so a linear 0..31 pass would compact them
    // into the wrong sequence - and the result still reads as valid records,
    // just with the history shuffled. And the old rings were 32 deep where the
    // new one holds kMaxCranksOnDisk: the first version of this loop walked
    // from the oldest and wrote every record it met, so a 30-record v3 ring
    // came through as 24 records in a 12-slot file - the OLDEST twelve where
    // the reader looks, the newest in slots it never visits, `used` above the
    // ring's depth, and every later waveform save failing for lack of space
    // (W2-026). slots::migrationOrder picks the newest `keep`, oldest first,
    // and is pinned by the crankslots vectors.
    // ⚠️ THE OLD RING'S CAPACITY, NOT TODAY'S. Every build that wrote a v1-v4
    // ring had kMaxCranksOnDisk = 32; commit 7bb95dd cut it to 12 in the same
    // change that grew the record, because 32 x 32.9 KB does not fit the
    // partition. Using the CURRENT constant as the modulus reads a 32-slot ring
    // as though it had 12 slots: the starting slot is wrong the moment head or
    // used exceeds 12, and every file offset after it points at the middle of
    // some other record.
    uint32_t order[kMaxCranksOnDisk];
    const uint32_t n = slots::migrationOrder(old_h.head, old_h.used, kOldCranksOnDisk,
                                             kMaxCranksOnDisk, order);
    if (old_h.used > n)
      LOG("Store: the old ring holds", old_h.used, "records and the new one twelve -"
          " the", old_h.used - n, "oldest are left behind, the newest", n, "carried forward");
    for (uint32_t k = 0; k < n; ++k) {
      const uint32_t slot = order[k];
      const size_t off = sizeof(RingHeader) + (size_t)slot * src_size;
      if (!in.seek(off)) break;
      void *dst = (from == 1) ? (void *)v1 : (from == 2) ? (void *)v2s
                : (from == 3) ? (void *)v3s : (void *)v4s;
      if (in.read((uint8_t *)dst, src_size) != (int)src_size) break;

      // ⚠️ THE CONVERSION IS PURE AND LIVES IN CrankLayouts.h, because the copy
      // that used to be written out here read 31,744 bytes past a v1/v2 record
      // (W1-016) and nothing on the board could ever have told us. A migrated
      // record's summary fields stay at their zero/NaN defaults and the
      // console prints them as "not recorded": they were taken at 3906 SPS by
      // firmware that did not exist when these were captured.
      bool converted;
      if      (from == 1) converted = cranklayout::migrateV1(*v1, v2);
      else if (from == 2) converted = cranklayout::migrateV2(*v2s, v2);
      else                converted = cranklayout::migrateV34(
                              (from == 3) ? v3s : (const CrankRecordV3 *)v4s,
                              (from == 3) ? v3s->wave : v4s->wave,
                              (from == 3) ? 256 : 1024, v2);
      if (!converted) continue;                   // never-written slot

      out.seek(sizeof(RingHeader) + (size_t)moved * sizeof(CrankRecord));
      if (out.write((const uint8_t *)v2, sizeof(*v2)) != sizeof(*v2)) break;
      ++moved;
    }
  } else {
    LOG("Store: not enough heap to migrate the crank ring - left untouched");
  }
  free(v1); free(v2s); free(v3s); free(v4s); free(v2);
  in.close();

  if (!moved) { out.close(); LittleFS.remove(kCrankTmp); return false; }

  // moved <= kMaxCranksOnDisk by construction of the order above; the min is
  // the written-down guarantee that `used` can never again exceed the ring.
  nh.head = moved % kMaxCranksOnDisk;
  nh.used = moved < kMaxCranksOnDisk ? moved : kMaxCranksOnDisk;
  out.seek(0);
  out.write((const uint8_t *)&nh, sizeof(nh));
  out.close();

  LittleFS.remove(kCrankFs);
  if (!LittleFS.rename(kCrankTmp, kCrankFs)) {
    LOG("Store: migration rename FAILED - records are in", kCrankTmp);
    return false;
  }
  LOG("Store: migrated", moved, "crank records from layout v", from,
      "to the current one.");
  if (from == 1)
    LOG("       Their timestamps read 0 - captured before the clock fix.");
  if (from < 3)
    LOG("       Vmax/Imax and the phase times read 'not recorded' - the firmware"
        " that captured them did not measure those.");
  return true;
}

}  // namespace

bool StoreClass::begin() {
  // format-on-fail: a board with a fresh or corrupted partition should come up
  // logging rather than silently not logging.
  if (!LittleFS.begin(true)) {
    LOG("Store: LittleFS would not mount - crank records and the log will NOT");
    LOG("       persist. Everything still works in RAM until the next reboot.");
    mounted_ = false;
    return false;
  }
  mounted_ = true;

  RingHeader h{};
  if (!readHeader(kCrankFs, &h, kCrankMagic)) {
    // Before giving up and starting an empty ring, check whether what is there
    // is the PREVIOUS layout and can be carried forward.
    if (!migrateCrankRing()) {
      h = {kCrankMagic, 0, 0};
      writeHeader(kCrankFs, h);
    } else {
      readHeader(kCrankFs, &h, kCrankMagic);
    }
  }
  // ⚠️ `used` IS REPAIRED FROM THE SLOTS, BECAUSE A TEAR LEAVES IT WRONG.
  // saveCrank closes the record and then writes the header; a brownout
  // between the two leaves a record under a header that does not count it.
  // crankCount() is the phone's only "anything new?" signal and highestCrankSeq
  // used to be bounded by it, so the crank was both invisible and about to have
  // its seq reused (W2-025). Twelve 96-byte reads at mount settle it.
  {
    slots::Entry e[kMaxCranksOnDisk];
    CrankMeta m;
    for (uint32_t i = 0; i < kMaxCranksOnDisk; ++i)
      if (readSlotMeta(i, &m) && m.seq != 0) { e[i].seq = m.seq; e[i].valid = true; }
    const uint32_t written = slots::countValid(e, kMaxCranksOnDisk);
    if (written != h.used) {
      LOG("Store: crank ring header said", h.used, "records but", written,
          "slots hold one - repaired (a save was torn between record and header)");
      h.used = written;
      writeHeader(kCrankFs, h);
    }
    // ⚠️ THE REPAIR FIXES THE HEADER, NOT THE FILE. A ring migrated before
    // W2-026's fix could hold more than twelve slots; the bytes past slot 11
    // stay on the partition, LittleFS has that much less to write into, and a
    // save keeps failing with ENOSPC. No live board has one; if the line ever
    // prints, the remedy is the console's.
    File rf = LittleFS.open(kCrankFs, "r");
    if (rf) {
      const size_t twelve = sizeof(RingHeader) + (size_t)kMaxCranksOnDisk * sizeof(CrankRecord);
      if (rf.size() > twelve)
        LOG("Store: !! the crank ring file is larger than twelve slots (", (uint32_t)rf.size(),
            "B) - saves may fail for lack of space; `crank clear` recovers it");
      rf.close();
    }
  }
  RingHeader l{};
  if (!readHeader(kLogFs, &l, kLogMagic)) {
    l = {kLogMagic, 0, 0};
    writeHeader(kLogFs, l);
  }
  held_.reset();

  // ⚠️ THE CLOCK FLOOR IS clk::begin()'s, NOT STORE'S. Store used to restore
  // its own "last_epoch" into a RAM member here; clk::begin reads that legacy
  // key and "floor" and adopts the max as a floor (see Clock.cpp), so the
  // member went with the setEpochAtBoot rename. What Store still keeps in this
  // namespace are the durability watermarks.
  openClockNs();
  if (clock_ns_open) {
    acked_seq_   = clock_prefs.getUInt("acked", 0);
    durable_seq_ = clock_prefs.getUInt("durable", 0);
    // ⚠️ IF THESE ARE LOST, NOTHING IS DELETED THAT SHOULD NOT BE. Both
    // defaulting to 0 means no waveform qualifies as durable, so the ring
    // falls back to overwriting the oldest - the behaviour it had before any
    // of this existed. Losing the watermarks costs capacity, never data.
    // (Printed with the crank count at the end of begin().)
    // The floor a clearCranks() left behind, so the sequence continues past the
    // cranks it deleted rather than restarting at #1 (store::seqSeed).
    seq_floor_ = clock_prefs.getUInt(kSeqFloorKey, 0);
  } else {
    // ⚠️ SAID LOUDLY, BECAUSE THE FAILURE IS SILENT DOWNSTREAM. Without this
    // namespace the floor a clearCranks() left is unknown, so a board emptied by
    // a clear would number its next crank #1 - and the phone keys cranks by
    // (device, seq) with INSERT OR IGNORE, so it would drop every new crank as a
    // duplicate. 0.25.0's data has one boot where NVS failed to open.
    LOG("Store: WARNING - the 'bbclock' NVS namespace did not open: the crank-number floor, the "
        "acked and durable watermarks are unavailable this boot, and a cleared board may reuse crank numbers");
  }

  char v[80];
  snprintf(v, sizeof(v), "LittleFS mounted - %lu of %lu KB used",
           (unsigned long)(LittleFS.usedBytes() / 1024), (unsigned long)(LittleFS.totalBytes() / 1024));
  LOG.field("flash", v);
  if (durable_seq_)
    snprintf(v, sizeof(v), "%lu on disk - durable to #%lu, acked to #%lu", (unsigned long)h.used,
             (unsigned long)durable_seq_, (unsigned long)acked_seq_);
  else
    snprintf(v, sizeof(v), "%lu on disk", (unsigned long)h.used);
  LOG.field("cranks", v);
  if (seq_floor_)
    LOG.field("", "numbering continues above #", seq_floor_, "(the floor a clear left)");
  snprintf(v, sizeof(v), "%lu rows, one every %u s", (unsigned long)l.used, (unsigned)log_interval_s_);
  LOG.field("log", v);
  return true;
}

// ---------------------------------------------------------------------------
//  cranks
// ---------------------------------------------------------------------------

bool StoreClass::readSlotMeta(uint32_t slot, CrankMeta *out) const {
  if (!mounted_ || !out || slot >= kMaxCranksOnDisk) return false;
  File f = LittleFS.open(kCrankFs, "r");
  if (!f) return false;
  const size_t off = sizeof(RingHeader) + (size_t)slot * sizeof(CrankRecord);
  if (f.size() < off + sizeof(CrankMeta)) { f.close(); return false; }
  f.seek(off);
  const bool ok = f.read((uint8_t *)out, sizeof(*out)) == (int)sizeof(*out);
  f.close();
  return ok;
}

/**
 * Slot indices, newest crank first.
 *
 * ⚠️ DERIVED FROM seq, NOT FROM THE HEAD POINTER. Slot position stopped
 * meaning age the moment chooseWaveformSlot was allowed to pick a durable slot
 * out of the middle of the ring. Twelve 96-byte reads and an insertion sort is
 * nothing next to a 32 KB record read, and getting this wrong would present
 * the cranks out of order on the phone - which looks like corrupted data
 * rather than like a sort.
 */
uint8_t StoreClass::orderSlotsByAge(uint32_t *out) const {
  if (!mounted_ || !out) return 0;
  slots::Entry e[kMaxCranksOnDisk];
  CrankMeta m;
  for (uint32_t i = 0; i < kMaxCranksOnDisk; ++i)
    if (readSlotMeta(i, &m) && m.seq != 0) { e[i].seq = m.seq; e[i].valid = true; }
  return (uint8_t)slots::orderByAge(e, kMaxCranksOnDisk, out);
}

uint8_t StoreClass::slotOrder(uint32_t *out) const { return orderSlotsByAge(out); }

int StoreClass::findSlotBySeq(uint32_t seq) const {
  if (!mounted_ || seq == 0) return -1;
  // Twelve 96-byte reads, then the pure lookup - never a 32.9 KB record. The
  // decision is slots::findSeq so the host pins it (crankslots_vectors).
  slots::Entry e[kMaxCranksOnDisk];
  CrankMeta m;
  for (uint32_t i = 0; i < kMaxCranksOnDisk; ++i)
    if (readSlotMeta(i, &m) && m.seq != 0) { e[i].seq = m.seq; e[i].valid = true; }
  return slots::findSeq(e, kMaxCranksOnDisk, seq);
}

/* ---------------------------------------------------------------------- *
 * Durability watermarks
 *
 * Kept in the clock namespace rather than a third one: two uint32_ts do not
 * justify their own NVS partition entry, and they share the clock's lifetime
 * exactly - both are facts about how far this device has got, both are
 * worthless after a factory reset, and both are written rarely.
 * ---------------------------------------------------------------------- */
namespace {
constexpr const char *kAckedKey   = "acked";
constexpr const char *kDurableKey = "durable";
}  // namespace

bool StoreClass::setAckedSeq(uint32_t seq) {
  // ⚠️ FORWARD ONLY. A phone restored from a backup, or a second phone that
  // has synced less, must not wind this back.
  if (seq <= acked_seq_) return false;
  acked_seq_ = seq;
  if (clock_ns_open) clock_prefs.putUInt(kAckedKey, seq);
  return true;
}

bool StoreClass::setDurableSeq(uint32_t seq) {
  if (seq <= durable_seq_) return false;
  // ⚠️ DURABLE IMPLIES RECEIVED. A phone that confirms the cloud has a crank
  // has necessarily received it, and letting durable run ahead of acked would
  // make the pair describe an impossible state that later logic has to guess
  // about. Raise both rather than storing the contradiction.
  durable_seq_ = seq;
  if (acked_seq_ < seq) acked_seq_ = seq;
  if (clock_ns_open) {
    clock_prefs.putUInt(kDurableKey, durable_seq_);
    clock_prefs.putUInt(kAckedKey, acked_seq_);
  }
  LOG("Store: durable up to crank #", seq, "- waveforms at or below it may be reused");
  return true;
}

/**
 * Which waveform slot the next crank should take, and whether taking it
 * destroys the only copy of something.
 *
 * The decision itself is slots::pickSlot - pure, and tested on the host
 * because this is the one place in the reclaim that can lose a measurement.
 * See the long note at the top of CrankSlots.h for why the policy is plain
 * oldest-first and why a durability-aware preference was written and deleted.
 */
uint32_t StoreClass::chooseWaveformSlot() const {
  slots::Entry e[kMaxCranksOnDisk];
  CrankMeta m;
  for (uint32_t i = 0; i < kMaxCranksOnDisk; ++i) {
    if (readSlotMeta(i, &m) && m.seq != 0) { e[i].seq = m.seq; e[i].valid = true; }
  }

  bool safe = true;
  const uint32_t slot = slots::pickSlot(e, kMaxCranksOnDisk, durable_seq_, &safe);

  if (e[slot].valid && !safe) {
    LOG("Store: !! crank #", e[slot].seq,
        "is being overwritten and the phone has NOT confirmed it reached the cloud"
        " (durable up to", durable_seq_, "). Its summary is kept; the waveform is gone.");
  }
  return slot;
}

/**
 * Pad a ring file out to `off` so a record can be seeked to and written.
 *
 * ⚠️ THIS WAS `while (f.size() < off) f.write((uint8_t)0);` IN THREE PLACES AND
 * IT COULD SPIN FOR EVER. Arduino's File::write(uint8_t) reaches
 * VFSFileImpl::write, which is `fwrite(buf, 1, size, _f)` - that returns 0 on
 * ENOSPC or any write error, and File::size() re-stats the file, so on a failed
 * write the size does not advance and the condition never becomes false.
 * Nothing checked the return and nothing bounded the iteration.
 *
 * ⚠️ AND ONE OF THE THREE RUNS ON THE SAMPLER TASK. saveCrank and appendMeta are
 * reached from finishCrank(), which is called from samplerTask's own for(;;) -
 * so a stuck pad does not merely fail to write, it starves the highest-priority
 * task on the core that also runs loop(). That is a board which still advertises
 * over BLE (Bluedroid is pinned to core 0 and keeps the radio up) while
 * answering nothing, needs a power cycle, and leaves no log behind. Luke's
 * 2026-09-29 outage has exactly that shape: logging stopped at his crank at
 * 00:51 and resumed at 01:04 after precisely one reboot, which was his own
 * manual restart.
 *
 * Bounded, checked, and ~130x faster for writing a block instead of a byte.
 */
static bool padTo(File &f, size_t off) {
  static const uint8_t kZeros[256] = {0};
  f.seek(f.size());
  while (f.size() < off) {
    const size_t want = off - f.size();
    const size_t chunk = want < sizeof(kZeros) ? want : sizeof(kZeros);
    if (f.write(kZeros, chunk) != chunk) {
      // ⚠️ LOUD, BECAUSE THIS PATH SHOULD NEVER RUN. pickSlot fills slots
      // contiguously, so a short file means the slot index and the file length
      // have diverged - which is worth knowing about separately from the
      // write having failed.
      LOG("Store: pad write FAILED at", (unsigned long)f.size(), "of", (unsigned long)off);
      return false;
    }
  }
  return true;
}

bool StoreClass::saveCrank(const CrankRecord &c) {
  if (!mounted_) return false;
  RingHeader h{};
  if (!readHeader(kCrankFs, &h, kCrankMagic)) return false;

  // ⚠️ THIS RUNS ON THE SAMPLER TASK, AGAINST ITS 10 s PANIC WATCHDOG, AND IT
  // IS O(RING), NOT O(RECORD). Three in-place writes - the summary, the 32.9 KB
  // record, the header - and LittleFS rewrites every block from the written one
  // to the end of the file for each: 60-190 erases, 3-10 s, during which the
  // detector is blind and a re-crank after a failed start is simply missed
  // (W2-012). The watchdog is fed between the writes so a slow or worn flash
  // cannot turn a long save into a panic that also loses the crank, and the
  // whole thing is timed and logged so the D4 redesign (per-slot files, an
  // append-only log) gets a MEASUREMENT before anyone pulls it forward. The
  // erase count beside it is store::estimatedEraseBlocks's model, labelled est.
  const uint32_t t0 = millis();
  uint32_t erasesEst = 0;

  // ⚠️ THE SUMMARY GOES DOWN FIRST AND UNCONDITIONALLY. It is 96 bytes against
  // the waveform's 32 KB, it is what the history ring keeps for months, and if
  // the big write fails - a full filesystem, a bad block - the knowledge that
  // this crank happened must survive anyway.
  appendMeta(c, &erasesEst);
  esp_task_wdt_reset();

  const uint32_t slot = chooseWaveformSlot();

  File f = LittleFS.open(kCrankFs, "r+");
  if (!f) return false;
  const size_t off = sizeof(RingHeader) + (size_t)slot * sizeof(CrankRecord);
  erasesEst += store::estimatedEraseBlocks((uint32_t)f.size(), (uint32_t)off, (uint32_t)sizeof(c));
  // Pad out to the slot if the file is still short - LittleFS will not seek
  // past EOF on a write.
  if (f.size() < off && !padTo(f, off)) { f.close(); return false; }
  f.seek(off);
  const bool ok = f.write((const uint8_t *)&c, sizeof(c)) == sizeof(c);
  const uint32_t ringBytes = (uint32_t)f.size();
  f.close();
  esp_task_wdt_reset();
  if (!ok) { LOG("Store: crank write FAILED - the summary is on flash, the waveform is not"); return false; }

  // head is kept moving for compatibility with anything still reading it, but
  // ordering now comes from orderSlotsByAge - see the note there.
  h.head = (slot + 1) % kMaxCranksOnDisk;
  if (h.used < kMaxCranksOnDisk) ++h.used;
  erasesEst += store::estimatedEraseBlocks(ringBytes, 0, (uint32_t)sizeof(h));
  writeHeader(kCrankFs, h);
  esp_task_wdt_reset();
  LOG("Store: crank #", c.seq, "-> slot", slot, "(", h.used, "waveforms,",
      metaCount(), "summaries )");
  LOG("Store: crank #", c.seq, "saved in", millis() - t0, "ms (", erasesEst,
      "erasures est. - the D4 measurement, see StorePolicy.h)");
  return true;
}

/* ---------------------------------------------------------------------- *
 * The history ring: summaries only.
 * ---------------------------------------------------------------------- */
bool StoreClass::appendMeta(const CrankMeta &m, uint32_t *erasesEst) {
  if (!mounted_) return false;
  RingHeader h{};
  if (!readHeader(kMetaFs, &h, kMetaMagic)) {
    h = RingHeader{ kMetaMagic, 0, 0 };
    writeHeader(kMetaFs, h);
  }
  File f = LittleFS.open(kMetaFs, "r+");
  if (!f) f = LittleFS.open(kMetaFs, "w+");
  if (!f) return false;
  const size_t off = sizeof(RingHeader) + (size_t)h.head * sizeof(CrankMeta);
  if (erasesEst) {
    const uint32_t bytes = (uint32_t)f.size();
    *erasesEst += store::estimatedEraseBlocks(bytes, (uint32_t)off, (uint32_t)sizeof(m))
                + store::estimatedEraseBlocks(bytes, 0, (uint32_t)sizeof(h));
  }
  if (f.size() < off && !padTo(f, off)) { f.close(); return false; }
  f.seek(off);
  const bool ok = f.write((const uint8_t *)&m, sizeof(m)) == sizeof(m);
  f.close();
  if (!ok) { LOG("Store: crank summary write FAILED"); return false; }
  h.head = (h.head + 1) % kMaxCrankMetas;
  if (h.used < kMaxCrankMetas) ++h.used;
  writeHeader(kMetaFs, h);
  return true;
}

uint16_t StoreClass::metaCount() const {
  RingHeader h{};
  if (!mounted_ || !readHeader(kMetaFs, &h, kMetaMagic)) return 0;
  return (uint16_t)h.used;
}

/**
 * ⚠️ REFUSE, DO NOT CLAMP. `points` sizes every copy and every transfer of the
 * waveform; a record that claims more than kWaveformPoints is torn or erased
 * (0xFFFF), and a clamped count would stream a trace that is part record and
 * part whatever the heap held past the scratch buffer (W1-018). Said once,
 * loudly, per read - a corrupt slot is worth a line on the console every time
 * something asks for it, because the alternative is that it quietly vanishes
 * from the app's list.
 *
 * ⚠️ EVERY READER, BOTH RINGS. The summary ring is read by the same rule: a
 * CrankMeta that fails crankMetaSane() is a torn or erased entry whichever
 * file it came from, and the seed of the crank counter reads this ring (see
 * highestMetaSeq). `ring` names the file in the log line, because a "slot 3"
 * means a waveform slot of twelve or a summary slot of 512.
 */
static bool refuseInsane(const CrankMeta &m, uint32_t slot, const char *ring = "waveform") {
  if (crankMetaSane(m)) return false;
  LOG("Store: !!", ring, "slot", slot, "holds a record that fails validation (seq", m.seq,
      ", points", m.points, ") - REFUSED, not served");
  return true;
}

bool StoreClass::loadMeta(uint16_t i, CrankMeta *out) const {
  RingHeader h{};
  if (!mounted_ || !out || !readHeader(kMetaFs, &h, kMetaMagic)) return false;
  if (i >= h.used) return false;
  // This ring IS append-only, so head-relative ordering is correct here - the
  // caveat that applies to the waveform slots does not apply to it.
  const uint32_t slot = (h.head + kMaxCrankMetas - 1 - i) % kMaxCrankMetas;
  File f = LittleFS.open(kMetaFs, "r");
  if (!f) return false;
  f.seek(sizeof(RingHeader) + (size_t)slot * sizeof(CrankMeta));
  const bool ok = f.read((uint8_t *)out, sizeof(*out)) == (int)sizeof(*out);
  f.close();
  if (!ok) return false;
  // ⚠️ THE SUMMARY RING USED TO BE SERVED UNCHECKED. An erased newest entry
  // reads seq 0xFFFFFFFF and points 0xFFFF; served as the seed of the crank
  // counter, the next crank became #0 - a record every loader refuses, so the
  // crank happened and nothing could show it. Refused here, the entry costs
  // one summary and a console line, not a crank.
  return !refuseInsane(*out, slot, "summary");
}

bool StoreClass::hasWaveform(uint32_t seq) const { return findSlotBySeq(seq) >= 0; }

uint16_t StoreClass::crankCount() const {
  RingHeader h{};
  if (!mounted_ || !readHeader(kCrankFs, &h, kCrankMagic)) return 0;
  return (uint16_t)h.used;
}

bool StoreClass::loadCrankBySlot(uint32_t slot, CrankRecord *out) const {
  if (!mounted_ || !out || slot >= kMaxCranksOnDisk) return false;
  File f = LittleFS.open(kCrankFs, "r");
  if (!f) return false;
  const size_t off = sizeof(RingHeader) + (size_t)slot * sizeof(CrankRecord);
  if (f.size() < off + sizeof(CrankRecord)) { f.close(); return false; }
  f.seek(off);
  const bool ok = f.read((uint8_t *)out, sizeof(*out)) == sizeof(*out);
  f.close();
  if (!ok) return false;
  return !refuseInsane(*out, slot);
}

bool StoreClass::loadCrankMetaBySlot(uint32_t slot, CrankMeta *out) const {
  // The scalars are the first sizeof(CrankMeta) bytes of the record, because
  // CrankRecord derives from CrankMeta and adds only the trailing array.
  if (!readSlotMeta(slot, out)) return false;
  return !refuseInsane(*out, slot);
}

bool StoreClass::loadCrank(uint8_t i, CrankRecord *out) const {
  if (!mounted_ || !out) return false;
  // ⚠️ BY seq, NOT BY HEAD. chooseWaveformSlot can now take a durable slot out
  // of the middle of the ring, so slot position stopped meaning age.
  uint32_t order[kMaxCranksOnDisk];
  const uint8_t n = orderSlotsByAge(order);
  if (i >= n) return false;
  return loadCrankBySlot(order[i], out);
}

bool StoreClass::loadCrankMeta(uint8_t i, CrankMeta *out) const {
  if (!mounted_ || !out) return false;
  uint32_t order[kMaxCranksOnDisk];
  const uint8_t n = orderSlotsByAge(order);
  if (i >= n) return false;
  return loadCrankMetaBySlot(order[i], out);
}

CrankRecord *StoreClass::scratch() {
  // ⚠️ nullptr WHILE A TRANSFER HOLDS IT - see the note in Store.h. The
  // caller falls back to a summary; the alternative was a spliced trace.
  if (scratch_busy_) return nullptr;
  if (!scratch_) {
    scratch_ = (CrankRecord *)malloc(sizeof(CrankRecord));
    if (!scratch_)
      LOG("Store: could not allocate the", (uint32_t)(sizeof(CrankRecord) / 1024),
          "KB waveform scratch buffer - waveform reads will fail");
  }
  return scratch_;
}

uint32_t StoreClass::highestCrankSeq() const {
  if (!mounted_) return 0;
  // Every slot, twelve 96-byte reads, no header bound - see the note in
  // Store.h. (This used to call loadCrankMeta(i) for i < used, which re-sorted
  // the ring on every call: 144 reads to find a maximum.)
  slots::Entry e[kMaxCranksOnDisk];
  CrankMeta m;
  for (uint32_t i = 0; i < kMaxCranksOnDisk; ++i)
    if (readSlotMeta(i, &m) && m.seq != 0) { e[i].seq = m.seq; e[i].valid = true; }
  return slots::highestSeq(e, kMaxCranksOnDisk);
}

uint32_t StoreClass::highestMetaSeq() const {
  // The ring is append-only, so the newest entry is index 0 and holds the
  // highest seq - WHEN IT PASSES VALIDATION. loadMeta refuses an entry that
  // does not, so walk newest-first to the first one it accepts; a seq that
  // reached this line always went through crankMetaSane(). A ring whose every
  // entry is refused seeds nothing (0) unless a clear left a floor, and the
  // waveform ring's max still applies - see Sampler::begin.
  //
  // ⚠️ FOLDED WITH THE CLEAR FLOOR, SO AN EMPTIED RING NEVER SEEDS 0. After
  // clearCranks() both rings are empty and the only record of how far the
  // numbering got is the floor it persisted (store::seqSeed, StorePolicy.h).
  // Returning max(ring, floor) here is what lets Sampler::begin's existing
  // max over the two rings stay monotonic across a clear and a reboot. The
  // three outcomes are spelled out rather than folded into one expression so
  // the "nothing accepted, never cleared" case still visibly seeds 0.
  const uint16_t n = metaCount();
  CrankMeta m;
  for (uint16_t i = 0; i < n; ++i)
    if (loadMeta(i, &m)) return store::seqSeed(0, m.seq, seq_floor_);
  if (seq_floor_) return seq_floor_;   // emptied (or all refused) after a clear: the floor alone
  return 0;                            // nothing accepted and never cleared: seeds nothing
}

// How long clearCranks waits for a crank in progress before refusing. The
// capture window is about 2 s and the save after it 3-10 s on a full ring; a
// clear that arrives inside that is rare, and the clear can be re-sent.
constexpr uint32_t kClearCranksWaitMs = 3000;

void StoreClass::clearCranks() {
  if (!mounted_) return;
  // ⚠️ WAIT, BOUNDED, FOR A CRANK THAT IS RECORDING - THEN REFUSE RATHER THAN
  // RACE. Sampler::clearCranks() is a request the sampler task honours between
  // cranks; this side deletes the file that saveCrank, on that task, may be in
  // the middle of writing. g_in_crank stays set until saveCrank has returned,
  // so waiting on it is waiting on the write. If the crank outlasts the bound
  // the file is left alone and the console says so: a clear can be typed again,
  // a record destroyed in flight cannot be re-measured.
  uint32_t waited = 0;
  while (Sampler.inCrank() && waited < kClearCranksWaitMs) { delay(20); waited += 20; }
  if (Sampler.inCrank()) {
    LOG("Store: NOT cleared - a crank is still recording after", waited,
        "ms. Send the clear again once it has finished.");
    return;
  }

  // ⚠️ THE FLOOR GOES TO NVS FIRST, AND A CLEAR THAT CANNOT WRITE IT IS
  // REFUSED. Both rings are about to be emptied, and Sampler::begin seeds the
  // crank counter from them: with nothing left it would restart at #1, and the
  // app - which keys cranks by (device, seq) and inserts with INSERT OR IGNORE
  // - would drop every new crank as a duplicate of one it already holds. That
  // is the 2026-09 seq-reset bug, silent and total. The floor is the highest
  // seq about to be deleted (store::seqSeed, which highestMetaSeq already
  // folds the previous floor into), written before either file is touched so a
  // brownout mid-clear keeps it; a floor that will not write means the next
  // boot could not be trusted to number cranks, so nothing is deleted at all.
  const uint32_t newFloor = store::seqSeed(highestCrankSeq(), highestMetaSeq(), seq_floor_);
  if (!clock_ns_open || clock_prefs.putUInt(kSeqFloorKey, newFloor) != sizeof(uint32_t)) {
    LOG("Store: NOT cleared - the crank-seq floor #", newFloor, "could not be written to NVS,"
        " and a clear without it would renumber new cranks from #1 (the phone drops those).");
    return;
  }
  seq_floor_ = newFloor;

  // ⚠️ BOTH RINGS. BULK_LIST_CRANKS serves the 512-entry summary ring, so a
  // clear that removed only the twelve waveform slots left the phone listing
  // every crank afterwards, merely without their traces.
  LittleFS.remove(kCrankFs);
  writeHeader(kCrankFs, {kCrankMagic, 0, 0});
  LittleFS.remove(kMetaFs);
  writeHeader(kMetaFs, {kMetaMagic, 0, 0});
  LOG("Store: crank records on flash cleared (waveforms and summaries); numbering continues above #",
      newFloor);
}

// ---------------------------------------------------------------------------
//  slow log
// ---------------------------------------------------------------------------

void StoreClass::poll() {
  // ⚠️ STAY OFF THE FLASH WHILE AN UPDATE IS LANDING. Ota.h's busy() exists
  // for this and had no callers: the slow log writes LittleFS every 60 s and
  // the clock floor writes NVS every 10 minutes, both on the same SPI flash
  // the OTA image is streaming into. The driver serialises them so nothing
  // corrupts, but each write stalls the transfer while it completes, and an
  // erase is milliseconds - across a multi-minute update that is a lot of
  // stolen connection events for a log row nobody will miss.
  //
  // Skipping rather than queueing is deliberate: the log is a 60-second
  // sample of a resting car, and the update takes about that long times
  // seventy. Dropping those rows costs a gap in a chart. Crank records are
  // NOT skipped - saveCrank() is called from the event itself and a crank
  // during an update is exactly the measurement we cannot recreate.
  if (ota::busy()) return;

  // Keep the persisted floor moving even when nothing else is happening, so an
  // unexpected reboot loses minutes rather than however long the board has been
  // up. Ten minutes is a compromise against NVS write wear - the alternative,
  // saving on every log row, is 1440 writes a day for no real gain.
  // WARNING: THIS WRITES THROUGH clk::saveFloor NOW, NOT ITS OWN NVS KEY.
  // It used to put epochNow() into "last_epoch", which Clock::begin has never
  // read - it restores "floor", written only by clk::sync(). So this advance
  // was discarded on every cold boot and the clock came back at the time of
  // the last BLE sync. See the note above clk::saveFloor.
  //
  // ⚠️ AND ONCE ON THE FIRST SYNCED POLL OF EVERY BOOT (W1-035). A gate of
  // "600 s of uptime" never fires on a board that reboots more often than every
  // ten minutes - the exact fault the floor exists for - so a boot loop
  // restored the same floor on every boot and stamped every boot's rows from
  // it. The first poll with a clock advances the floor once (one NVS write per
  // boot; nvs_set_u32 does not erase for an unchanged value), then every 600 s.
  // The gate is the clock, not a Store member: ask clk::synced().
  //
  // ⚠️ AND NOT WHILE THE FLASH IS HELD. The floor is one 32 B NVS entry - far
  // smaller than the row rewrite the hold exists for - but it is the same SPI
  // flash, and when the NVS page fills it is a page erase, during KeyOn or the
  // crank. "Never write flash while a crank is plausible" has no footnote; the
  // save waits for the hold to lift, which is seconds.
  if (!flash_hold_ && clk::synced() &&
      (!floor_saved_this_boot_ || (millis() - last_clock_save_ms_) > 600000u)) {
    floor_saved_this_boot_ = true;
    last_clock_save_ms_ = millis();
    clk::saveFloor(epochNow());
  }

  if (!mounted_ || log_interval_s_ == 0) return;
  const uint32_t now = millis();

  // WARNING: ONE ROW AT THE FIRST POLL OF EVERY BOOT, UNCONDITIONALLY.
  // A REBOOT LOOP USED TO ERASE ITS OWN EVIDENCE. log_interval_s_ initialises
  // to 60 and last_log_ms_ to 0, and the 10 s drive interval is set only once
  // pollEstimators has classified the car - and does not survive a reset. So
  // NO BOOT THAT LIVED LESS THAN 60 SECONDS WROTE A SINGLE ROW. Luke's board
  // rebooted at least six times inside a few minutes on 2026-09-29 and left a
  // 100-second hole containing nothing, which reads as "the board was dead"
  // rather than "the board booted six times". Twelve bytes per boot buys the
  // difference, and a boot loop becomes a burst of near-identical timestamps.
  //
  // ⚠️ THE HOLD, AND ITS RELEASE, COME BEFORE THE CADENCE. While main.cpp says
  // a crank is plausible (store::flashHold, StorePolicy.h) a due row goes into
  // RAM and LittleFS is never opened. Once released, ONE held row is written
  // per pass - a row write can be a 46-erase file rewrite, and draining 32 of
  // them in one pass would stall loop() for a minute - and sampling resumes on
  // the next pass. The first-row-of-boot rule above still fires on the first
  // pass; if that pass is held, the row is the first one flushed.
  if (!flash_hold_ && held_.count) {
    LogSample held{};
    if (held_.pop(&held)) writeRow(held);
    if (!held_.count && held_.dropped) {
      LOG("Store: !!", held_.dropped, "log rows were DROPPED while the flash was held -"
          " the hold outlived the", (uint32_t)store::kHeldRows, "rows RAM keeps");
      held_.dropped = 0;
    }
    return;
  }

  if (!first_row_written_) {
    first_row_written_ = true;
  } else if (now - last_log_ms_ < (uint32_t)log_interval_s_ * 1000u) {
    return;
  }
  last_log_ms_ = now;

  LogSample s{};
  if (!buildRow(&s)) return;               // nothing worth writing yet
  if (flash_hold_) { held_.push(s); return; }
  writeRow(s);
}

void StoreClass::setFlashHold(bool held) {
  if (held == flash_hold_) return;
  flash_hold_ = held;
  if (!held && held_.count)
    LOG("Store: flash hold lifted -", (uint32_t)held_.count, "held log rows to flush, one per pass");
}

bool StoreClass::buildRow(LogSample *out) const {
  const Aggregates a = Sampler.snapshot();
  if (!isfinite(a.volts)) return false;
  const float t = TempSense.readCelsius();

  LogSample &s = *out;
  s.epoch_s = epochNow();
  s.v_mv = (uint16_t)fmaxf(0.0f, fminf(65535.0f, a.volts * 1000.0f));
  s.i_da = logcodec::encodeDeciAmps(a.amps);   // nearest, not truncated toward zero
  s.t_cc = logcodec::encodeCentiC(t);   // INT16_MIN when the sensor is not answering
  // Tenths of a percent, matching the app's decode. 0xFFFF stays "not
  // computed" whenever the estimator has no rest behind its number.
  s.soc  = logcodec::encodeSocPermille(soc_anchored_, soc_pct_);
  return true;
}

void StoreClass::writeRow(const LogSample &s) {
  RingHeader l{};
  if (!readHeader(kLogFs, &l, kLogMagic)) return;
  File f = LittleFS.open(kLogFs, "r+");
  if (!f) return;
  const size_t off = sizeof(RingHeader) + (size_t)l.head * sizeof(LogSample);
  if (f.size() < off && !padTo(f, off)) { f.close(); return; }
  f.seek(off);
  // ⚠️ CHECKED, AND A FAILED ROW DOES NOT MOVE THE RING (W2-100). The write
  // used to be unchecked with head/used advanced regardless, so a full
  // filesystem or a bad block left the ring claiming a row whose bytes were
  // the slot's previous lap (or zero padding) - served later with a valid
  // CRC. The saveCrank pattern: on a short write, leave head/used and the
  // header alone; the next row retries the same slot. Logged once per boot,
  // since poll() would otherwise repeat it every interval; `store` counts.
  const bool ok = f.write((const uint8_t *)&s, sizeof(s)) == sizeof(s);
  f.close();
  if (!ok) {
    if (log_row_fails_++ == 0)
      LOG("Store: log row write FAILED - the ring did not advance; further failures are counted in `store`");
    return;
  }

  l.head = (l.head + 1) % kMaxLogRows;
  if (l.used < kMaxLogRows) ++l.used;
  writeHeader(kLogFs, l);
}

uint32_t StoreClass::epochNow() const { return clk::epochNow(); }

void StoreClass::syncClock(uint32_t nowEpoch) {
  // ⚠️ UNCHANGED, STRAIGHT THROUGH. The phone's SetTime payload is its time
  // now; the clock wants now. No uptime is added or subtracted on the way, and
  // the parameter is named so that the old "epoch minus uptime" upstream
  // reads as the error it was (W2-020). The clock module measures drift against
  // its own estimate before adopting the value, refuses an implausible one, and
  // persists the floor through its monotonic guard - so nothing is saved here.
  clk::syncFromPhone(nowEpoch);
  last_clock_save_ms_ = millis();   // the sync just advanced the floor; restart the 10 min cadence
}

// How fast to log while the OCV windows are open, and for how long. 10 s over
// 70 minutes is 420 rows - enough to plot the recovery and to re-derive V0, V1
// and V2 from the raw data rather than trusting the board's arithmetic.
constexpr uint16_t kRestLogIntervalS = 10;

void StoreClass::setSoc(float pct, bool anchored) {
  soc_pct_      = pct;
  soc_anchored_ = anchored;
}

void StoreClass::setDriveCapture(bool on) {
  // The same interval and the same restore path; see beginRestCapture.
  if (on) beginRestCapture(); else endRestCapture();
}

void StoreClass::beginRestCapture() {
  if (rest_capture_) return;
  rest_capture_ = true;
  base_log_interval_s_ = log_interval_s_;
  if (log_interval_s_ > kRestLogIntervalS) log_interval_s_ = kRestLogIntervalS;
  LOG("Store: rest capture - logging every", log_interval_s_, "s for the OCV windows");
}

void StoreClass::endRestCapture() {
  if (!rest_capture_) return;
  rest_capture_ = false;
  log_interval_s_ = base_log_interval_s_;
  LOG("Store: rest capture ended - logging every", log_interval_s_, "s");
}

void StoreClass::setLogInterval(uint16_t seconds) {
  // ⚠️ DURING A REST CAPTURE THIS SETS WHAT WE GO BACK TO, not what we are
  // doing now. Otherwise `log every 300` mid-rest would be silently reverted
  // to 60 when the capture ended, and the user's setting would have vanished.
  if (rest_capture_) {
    base_log_interval_s_ = seconds;
    if (seconds < log_interval_s_) log_interval_s_ = seconds;
    return;
  }
  log_interval_s_ = seconds;
  base_log_interval_s_ = seconds;
}

uint32_t StoreClass::logRows() const {
  RingHeader l{};
  if (!mounted_ || !readHeader(kLogFs, &l, kLogMagic)) return 0;
  return l.used;
}

void StoreClass::clearLog() {
  if (!mounted_) return;
  LittleFS.remove(kLogFs);
  writeHeader(kLogFs, {kLogMagic, 0, 0});
  LOG("Store: log cleared");
}

size_t StoreClass::readLogAt(uint32_t oldest, uint32_t used, uint32_t first_row,
                             LogSample *out, size_t max) const {
  if (first_row >= used) return 0;
  File f = LittleFS.open(kLogFs, "r");
  if (!f) return 0;
  size_t n = 0;
  // Oldest first: row k lives at slot (oldest + k) mod the ring.
  while (n < max && (first_row + n) < used) {
    const uint32_t slot = (oldest + first_row + n) % kMaxLogRows;
    f.seek(sizeof(RingHeader) + (size_t)slot * sizeof(LogSample));
    if (f.read((uint8_t *)&out[n], sizeof(LogSample)) != sizeof(LogSample)) break;
    ++n;
  }
  f.close();
  return n;
}

uint16_t StoreClass::readLog(uint32_t first_row, LogSample *out, uint16_t max) const {
  RingHeader l{};
  if (!mounted_ || !out || !readHeader(kLogFs, &l, kLogMagic)) return 0;
  // ⚠️ RE-DERIVES THE OLDEST SLOT ON EVERY CALL, so two calls across a
  // writeRow on a full ring do not agree on what row k is (W1-004). Right for
  // a one-shot reader like printCsv; a transfer that spans passes latches
  // logOldestRow() and reads through readLogFrom().
  const uint32_t oldest = store::logOldestSlot(l.head, l.used, kMaxLogRows);
  return (uint16_t)readLogAt(oldest, l.used, first_row, out, max);
}

uint32_t StoreClass::logOldestRow() const {
  RingHeader l{};
  if (!mounted_ || !readHeader(kLogFs, &l, kLogMagic)) return 0;
  return store::logOldestSlot(l.head, l.used, kMaxLogRows);
}

size_t StoreClass::readLogFrom(uint32_t base, uint32_t first_row, LogSample *out, size_t max) const {
  RingHeader l{};
  if (!mounted_ || !out || !readHeader(kLogFs, &l, kLogMagic)) return 0;
  // ⚠️ REFUSE RATHER THAN RE-DERIVE - BUT ONLY WHEN A ROW STILL TO BE READ
  // WAS OVERWRITTEN. Rows are always addressed under the LATCHED base, so k
  // appends since the latch destroy relative rows 0..k-1 and nothing else.
  // This used to refuse on ANY movement of the oldest slot, which on a full
  // ring is every append: one row written during a transfer failed the rest
  // of it, and at the 10 s capture cadence a long transfer failed its retry
  // too. Now a read at `first_row` is served while k <= first_row
  // (store::logRowsIntactFrom). Zero rows is still the signal the BLE pump
  // turns into FRAME_ERROR 4; the alternative is a transfer that silently
  // serves a NEW row under an old index with every CRC valid.
  if (!store::logRowsIntactFrom(base, first_row, l.head, l.used, kMaxLogRows)) {
    LOG("Store: log ring overwrote row", first_row, "of a transfer latched at slot", base, "(",
        store::logRowsOverwritten(base, l.head, l.used, kMaxLogRows),
        "rows overwritten) - refused, the phone retries");
    return 0;
  }
  return readLogAt(base, l.used, first_row, out, max);
}

void StoreClass::printCsv(uint32_t max_rows) const {
  const uint32_t total = logRows();
  if (!total) { LOG("log is empty - 'log every <seconds>' to start it"); return; }
  const uint32_t want = (max_rows && max_rows < total) ? max_rows : total;
  const uint32_t from = total - want;

  LOG(kRule);
  LOG("Copy everything between the markers into a .csv and open it in Excel.");
  LOG("---8<--- BEGIN CSV ---8<---");
  LOG("epoch_s,seconds,volts,amps,temp_c");
  LogSample buf[32];
  uint32_t row = from;
  while (row < total) {
    const uint16_t n = readLog(row, buf, 32);
    if (!n) break;
    for (uint16_t i = 0; i < n; ++i) {
      char line[64];
      // An empty cell, not -327.68, when the row carries the "no sensor"
      // sentinel - a spreadsheet would otherwise plot it as a real reading.
      char tcell[12] = "";
      if (buf[i].t_cc != kLogTempNone) snprintf(tcell, sizeof(tcell), "%.2f", buf[i].t_cc / 100.0f);
      snprintf(line, sizeof(line), "%lu,%lu,%.2f,%.1f,%s",
               (unsigned long)buf[i].epoch_s,
               (unsigned long)((row + i) * log_interval_s_),
               buf[i].v_mv / 1000.0f, buf[i].i_da / 10.0f, tcell);
      LOG(line);
    }
    row += n;
  }
  LOG("---8<--- END CSV ---8<---");
  LOG(kRule);
}

void StoreClass::printStatus() const {
  LOG(kRule);
  if (!mounted_) { LOG("Store: NOT MOUNTED - nothing persists"); LOG(kRule); return; }
  LOG("Store: LittleFS", (uint32_t)(LittleFS.usedBytes() / 1024), "KB used of",
      (uint32_t)(LittleFS.totalBytes() / 1024), "KB");
  LOG("  cranks on flash", crankCount(), "of", kMaxCranksOnDisk, " summaries", metaCount(),
      "of", kMaxCrankMetas);
  if (seq_floor_) LOG("  crank numbering floor #", seq_floor_, "(left by a clear)");
  LOG("  log rows", logRows(), "of", kMaxLogRows, " every", log_interval_s_, "s");
  if (log_row_fails_) LOG("  !! log row writes FAILED this boot:", log_row_fails_, "(those rows were not kept)");
  if (flash_hold_ || held_.count)
    LOG("  flash", flash_hold_ ? "HELD (crank plausible)" : "released,",
        (uint32_t)held_.count, "rows waiting in RAM");
  const uint32_t e = epochNow();
  if (e) LOG("  clock synced, epoch now", e);
  else   LOG("  clock NOT synced - log rows carry epoch 0 until the app sets it");
  LOG(kRule);
}
