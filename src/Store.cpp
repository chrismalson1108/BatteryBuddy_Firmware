// Store - crank records and the slow log on LittleFS (see Store.h).
//
// ⚠️ THE LAYOUT IS FlashLayout.h's, AND SO IS THE REASON FOR IT. Read the note
// at the top of that file before changing how anything here touches the flash:
// on this core, LittleFS running out of free blocks is not an error Store gets
// back, it is a PANIC (littlefs v2.9.1, lfs.c:689). Every write below that can
// need a new block asks haveRoom() first, and none copies more than one small
// file. test/littlefs/store_harness.cpp runs this file on the real littlefs.

#include "Store.h"
#include "Ota.h"
#include "CrankSlots.h"
#include "CrankLayouts.h"
#include "FsOps.h"
#include "LogCodec.h"
#include "LogTrigger.h"   // requestRow(): a row at a parked load transition (0.34.0, B5.2)
#include "Clock.h"

#include <LittleFS.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <math.h>
#include <stddef.h>   // offsetof - the log ring is keyed on LogSample::epoch_s
#include <string.h>
#include <Log.h>

#include "TempSense.h"

StoreClass Store;

namespace {

const char *const kRule = "----------------------------------------";

// ---- the layout (FlashLayout.h) ---------------------------------------------
const char *const kWaveDir = "/crank";      // /crank/00 .. /crank/11, one waveform each
const char *const kWaveTmp = "/crank/tmp";  // a waveform being written; renamed over its slot
const char *const kLogDir  = "/log";        // /log/00 .. /log/30
const char *const kMetaDir = "/meta";       // /meta/00 .. /meta/13
// A migration in progress: the ring's total before it began, so a reset part
// way through is undone rather than appended twice (migrateLegacyRing).
const char *const kLogMig  = "/log/mig";
const char *const kMetaMig = "/meta/mig";

// ⚠️ EVERY MAGIC FOLDS IN ITS STRUCT'S SIZE. The files hold structs as raw
// bytes, so ANY change to a layout makes what is on flash garbage that still
// parses. Folding the size in makes a struct change invalidate the files
// instead of relying on whoever edits the struct to bump a constant here.
constexpr uint32_t kWaveMagic    = 0x57415645u ^ (uint32_t)sizeof(CrankRecord);   // "WAVE"
constexpr uint32_t kLogSegMagic  = 0x4c4f4753u ^ (uint32_t)sizeof(LogSample);     // "LOGS"
constexpr uint32_t kMetaSegMagic = 0x4d455453u ^ (uint32_t)sizeof(CrankMeta);     // "METS"

// ---- the pre-0.30 layout, read once by the migration -------------------------
// Three ring files, each a 12-byte header at offset 0 then fixed-size slots.
const char *const kLegacyCrankFs  = "/cranks.bin";
const char *const kLegacyCrankTmp = "/cranks.mig";   // left by a 0.2x migration whose rename failed
const char *const kLegacyLogFs    = "/log.bin";
const char *const kLegacyMetaFs   = "/crankmeta.bin";
struct LegacyHeader {
  uint32_t magic;
  uint32_t head;      // next slot to write
  uint32_t used;      // how many slots hold data
};
constexpr uint32_t kLegacyCrankMagic = (0x424243524e4bULL & 0xFFFFFFFF) ^ (uint32_t)sizeof(CrankRecord);
constexpr uint32_t kLegacyMetaMagic  = 0x4d455441u ^ (uint32_t)sizeof(CrankMeta);
constexpr uint32_t kLegacyLogMagic   = 0x424c4f47;   // low 32 bits of "BBLOG"
// The v1-v4 crank layouts and their conversions live in CrankLayouts.h.

bool readLegacyHeader(const char *path, LegacyHeader *h, uint32_t magic) {
  if (!LittleFS.exists(path)) return false;
  File f = LittleFS.open(path, "r");
  if (!f) return false;
  const bool ok = (f.read((uint8_t *)h, sizeof(*h)) == sizeof(*h)) && h->magic == magic;
  f.close();
  return ok;
}

// ---- space -----------------------------------------------------------------------
// What the last measurement said, for StoreClass::health(). Written wherever
// the free space is measured anyway, so reporting it costs no filesystem walk.
volatile uint32_t g_freeNow = 0;
volatile uint32_t g_freeMin = UINT32_MAX;
volatile uint32_t g_spaceRefusals = 0;
volatile bool     g_freeKnown = false;

uint32_t fsFreeBlocks() {
  const size_t total = LittleFS.totalBytes();
  const size_t used  = LittleFS.usedBytes();
  const uint32_t f = used >= total ? 0 : (uint32_t)((total - used) / flash::kBlockBytes);
  g_freeNow = f;
  if (f < g_freeMin) g_freeMin = f;
  g_freeKnown = true;
  return f;
}

/**
 * Is there room for a write that needs `blocks` new blocks, leaving the
 * reserve littlefs itself needs? ⚠️ ASKED BEFORE EVERY WRITE THAT CAN GROW
 * THE FILESYSTEM, BECAUSE THE ALTERNATIVE IS A PANIC: littlefs v2.9.1 divides by
 * zero formatting "No more free space" (FlashLayout.h). A refusal costs a row or
 * a waveform and says so; running out costs the board.
 */
bool haveRoom(uint32_t blocks) {
  const bool ok = fsFreeBlocks() >= blocks + flash::kReserveBlocks;
  if (!ok) ++g_spaceRefusals;
  return ok;
}

void ensureDir(const char *path) {
  if (!LittleFS.exists(path)) LittleFS.mkdir(path);
}

// ---- the segment rings: the summaries and the slow log -----------------------------
/**
 * A ring of fixed-size records kept as FlashLayout's segment files.
 *
 * ⚠️ NOTHING IS REWRITTEN TO RECORD WHERE THE RING STANDS. Each segment starts
 * with {magic, absolute index of its first record}; at boot load() reads those
 * headers and the file sizes, and the newest segment says how many records were
 * ever appended. An append opens one segment and appends to it - one block's
 * copy-on-write - and starting a segment truncates the one a lap ago, which
 * frees what it takes. The old layout rewrote a 12-byte header at offset 0 of a
 * 120 KB file for every row: 30 blocks of copy for 12 bytes of news.
 *
 * ⚠️ total_ MOVES ONLY AFTER THE BYTES ARE ON FLASH, so a reader on another
 * task (the summary ring is written by the sampler and read by the BLE pump)
 * never asks for a record that is not there yet. One aligned 32-bit store.
 */
class SegRing {
 public:
  // keyOff >= 0: keep, per segment, the lowest and highest uint32 found at
  // that byte offset in its records (the log's epoch_s) - see keyBounds().
  SegRing(const char *dir, uint32_t magic, const flash::SegGeom &g, int keyOff = -1)
      : dir_(dir), magic_(magic), g_(g), keyOff_(keyOff) {}

  void reset() { total_ = 0; floor_ = 0; }
  void load();
  uint32_t total() const { return total_; }
  uint32_t used() const { return flash::usedOf(g_, total_, floor_); }
  uint32_t head() const { return flash::headOf(g_, total_); }
  const flash::SegGeom &geom() const { return g_; }

  bool append(const void *rec) { return appendMany(rec, 1) == 1; }
  /** Appends up to n records, a segment per write. Returns how many landed. */
  uint32_t appendMany(const void *recs, uint32_t n);
  /** Up to n records from absolute index `abs`, consecutive. Returns how many. */
  uint32_t read(uint32_t abs, void *out, uint32_t n) const;
  void clear();
  /** Drop every record at or after `total` - undoing an interrupted migration. */
  void truncateTo(uint32_t total);

  /**
   * The lowest and highest key among the records segment `seg` holds, or false
   * when that is not known (an unkeyed ring, a segment load() could not read).
   *
   * ⚠️ THE ONE PROMISE: EVERY RECORD IN THE FILE HAS ITS KEY INSIDE [lo, hi].
   * Never narrower - so a caller may decide a whole segment from the bounds
   * without reading it - but possibly WIDER (a record cut off by a truncate, a
   * failed write that was counted before it was tried). Wider only costs a
   * read; narrower would hide a row. So the bounds are widened BEFORE a record
   * is written, reset only once a new lap has truncated the file, and dropped
   * to "unknown" rather than guessed.
   */
  bool keyBounds(uint32_t seg, uint32_t *lo, uint32_t *hi) const {
    if (keyOff_ < 0 || seg >= g_.segs || !kok_[seg]) return false;
    *lo = klo_[seg];
    *hi = khi_[seg];
    return true;
  }

 private:
  struct SegHeader {
    uint32_t magic;
    uint32_t base;
  };
  void segPath(uint32_t seg, char *out, size_t n) const {
    snprintf(out, n, "%s/%02u", dir_, (unsigned)seg);
  }
  uint32_t keyOf(const uint8_t *rec) const {
    uint32_t k;
    memcpy(&k, rec + keyOff_, sizeof(k));
    return k;
  }
  /** Fold `n` records into segment `seg`'s bounds, starting them when `fresh`. */
  void widen(uint32_t seg, const uint8_t *recs, uint32_t n, bool fresh) {
    if (keyOff_ < 0 || seg >= g_.segs || !n) return;
    if (!fresh && !kok_[seg]) return;   // unknown stays unknown: never guess a bound
    uint32_t lo = fresh ? keyOf(recs) : klo_[seg], hi = fresh ? lo : khi_[seg];
    for (uint32_t i = 0; i < n; ++i) {
      const uint32_t k = keyOf(recs + (size_t)i * g_.recBytes);
      if (k < lo) lo = k;
      if (k > hi) hi = k;
    }
    klo_[seg] = lo;
    khi_[seg] = hi;
    kok_[seg] = true;
  }
  /**
   * Read segment `seg`'s `n` records from `f` (just past the header) into its bounds.
   *
   * ⚠️ NOINLINE, AND CALLED ONLY FOR A KEYED RING - IT IS A STACK QUESTION. Its
   * 768-byte buffer, inlined, became part of load()'s frame (400 B -> 1200 B in
   * 0.30.1), and load() also runs for the UNKEYED summary ring on the SAMPLER
   * task's 4 KB stack: saveCrank -> appendMeta -> appendMany's "not the size
   * the ring expects" branch. That is the crank-save path, already the deepest
   * point on that task. Kept out of line, the buffer exists only while the log
   * ring - loop task only - is being read.
   */
  __attribute__((noinline)) void boundFromFile(uint32_t seg, File &f, uint32_t n);

  const char *dir_;
  uint32_t magic_;
  flash::SegGeom g_;
  volatile uint32_t total_ = 0;
  uint32_t floor_ = 0;   // the oldest record the segments still hold
  int keyOff_ = -1;
  uint32_t klo_[32] = {}, khi_[32] = {};
  bool kok_[32] = {};
};

static_assert(flash::kLogGeom.segs <= 32 && flash::kMetaGeom.segs <= 32, "load() sizes its table at 32");

void SegRing::boundFromFile(uint32_t seg, File &f, uint32_t n) {
  kok_[seg] = false;
  if (keyOff_ < 0 || !n) return;
  // A whole number of records per read, from one 768-byte buffer: one open and
  // a handful of sequential reads per segment, once per boot.
  uint8_t buf[768];
  const uint32_t per = (uint32_t)sizeof(buf) / g_.recBytes;
  if (!per) return;   // a record larger than the buffer: unknown, never a loop that cannot advance
  bool fresh = true;
  for (uint32_t done = 0; done < n;) {
    const uint32_t take = (n - done < per) ? n - done : per;
    const size_t bytes = (size_t)take * g_.recBytes;
    if (f.read(buf, bytes) != bytes) { kok_[seg] = false; return; }
    widen(seg, buf, take, fresh);
    fresh = false;
    done += take;
  }
}

void SegRing::load() {
  total_ = 0;
  floor_ = 0;
  for (uint32_t i = 0; i < 32; ++i) kok_[i] = false;
  uint32_t base[32], count[32];
  bool ok[32];
  bool any = false;
  uint32_t newest = 0;
  for (uint32_t i = 0; i < g_.segs; ++i) {
    ok[i] = false;
    char p[24];
    segPath(i, p, sizeof(p));
    if (!LittleFS.exists(p)) continue;
    File f = LittleFS.open(p, "r");
    if (!f) continue;
    SegHeader h{};
    const size_t sz = f.size();
    const bool hdr = f.read((uint8_t *)&h, sizeof(h)) == sizeof(h);
    const uint32_t n = hdr && sz >= sizeof(h) ? (uint32_t)((sz - sizeof(h)) / g_.recBytes) : 0;
    // Ours: our magic, and where its own header says it belongs. Decided once,
    // so the bounds and the ring can never disagree about which files count.
    const bool mine = hdr && h.magic == magic_ && sz >= sizeof(h) && h.base % g_.perSeg == 0
                      && flash::segOf(g_, h.base) == i && n <= g_.perSeg;
    // The keys of its records, read now while the file is open - keyed rings only
    // (see boundFromFile: the summary ring never pays for the buffer).
    if (mine && keyOff_ >= 0) boundFromFile(i, f, n);
    f.close();
    if (!mine) continue;
    // ⚠️ A PART-RECORD TAIL IS CUT OFF HERE, OR THE RING WEDGES. Appends check
    // that the file is exactly the size total_ implies; a tail that is not a
    // whole record would fail that check on every append, for ever. Our own
    // appends commit whole (one write, one close), so this is for a file we
    // did not write that way - and it costs nothing to make it impossible.
    if ((sz - sizeof(h)) % g_.recBytes != 0)
      fsops::truncate(p, (uint32_t)(sizeof(h) + (size_t)n * g_.recBytes));
    ok[i] = true;
    base[i] = h.base;
    count[i] = n;
    if (!any || h.base > base[newest]) newest = i;
    any = true;
  }
  if (!any) return;
  total_ = base[newest] + count[newest];
  // Walk back over full segments with the expected bases; the first gap is the floor.
  uint32_t fl = base[newest];
  for (uint32_t k = 1; k < g_.segs && fl >= g_.perSeg; ++k) {
    const uint32_t b = fl - g_.perSeg;
    const uint32_t i = flash::segOf(g_, b);
    if (!ok[i] || base[i] != b || count[i] != g_.perSeg) break;
    fl = b;
  }
  floor_ = fl;
}

uint32_t SegRing::appendMany(const void *recs, uint32_t n) {
  const uint8_t *src = (const uint8_t *)recs;
  uint32_t done = 0;
  while (done < n) {
    const uint32_t a = total_;
    const uint32_t off = flash::offOf(g_, a);
    uint32_t take = g_.perSeg - off;
    if (take > n - done) take = n - done;
    char p[24];
    segPath(flash::segOf(g_, a), p, sizeof(p));
    File f;
    if (off == 0) {
      // A segment's first record is the only append that can need a NEW block.
      if (!haveRoom(flash::kSegmentStartBlocks)) break;
      f = LittleFS.open(p, "w");           // truncates the lap this segment last held
      if (!f) break;
      // The old lap is gone now; the bounds start again from what this write adds.
      widen(flash::segOf(g_, a), src + (size_t)done * g_.recBytes, take, true);
      const SegHeader h{magic_, a};
      if (f.write((const uint8_t *)&h, sizeof(h)) != sizeof(h)) { f.close(); break; }
    } else {
      // Mid-segment, the file holds exactly `off` records of this lap - load()
      // derived total_ from that size. Anything else is a ring we have lost
      // track of: re-read it from flash rather than append into the wrong place.
      if (LittleFS.exists(p)) f = LittleFS.open(p, "a");
      if (!f || f.size() != flash::kSegHeaderBytes + (size_t)off * g_.recBytes) {
        if (f) f.close();
        LOG("Store: !!", dir_, "segment", p, "is not the size the ring expects - re-reading the ring");
        load();
        break;
      }
      // Before the write: if it lands only in part, the bounds are merely wide.
      widen(flash::segOf(g_, a), src + (size_t)done * g_.recBytes, take, false);
    }
    const size_t bytes = (size_t)take * g_.recBytes;
    const bool ok = f.write(src + (size_t)done * g_.recBytes, bytes) == bytes;
    f.close();
    if (!ok) break;
    total_ = a + take;
    floor_ = flash::floorAfter(g_, a + take, floor_);
    done += take;
  }
  return done;
}

uint32_t SegRing::read(uint32_t abs, void *out, uint32_t n) const {
  const uint32_t total = total_;
  const uint32_t oldest = total - flash::usedOf(g_, total, floor_);
  uint8_t *dst = (uint8_t *)out;
  uint32_t got = 0;
  while (got < n) {
    const uint32_t a = abs + got;
    if (a < oldest || a >= total) break;
    const uint32_t off = flash::offOf(g_, a);
    uint32_t take = g_.perSeg - off;
    if (take > n - got) take = n - got;
    if (take > total - a) take = total - a;
    char p[24];
    segPath(flash::segOf(g_, a), p, sizeof(p));
    if (!LittleFS.exists(p)) break;
    File f = LittleFS.open(p, "r");
    if (!f) break;
    SegHeader h{};
    bool ok = f.read((uint8_t *)&h, sizeof(h)) == sizeof(h) && h.magic == magic_ && h.base == a - off;
    ok = ok && f.seek(flash::kSegHeaderBytes + off * g_.recBytes);
    const size_t bytes = (size_t)take * g_.recBytes;
    ok = ok && f.read(dst + (size_t)got * g_.recBytes, bytes) == bytes;
    f.close();
    if (!ok) break;
    got += take;
  }
  return got;
}

void SegRing::clear() {
  for (uint32_t i = 0; i < g_.segs; ++i) {
    char p[24];
    segPath(i, p, sizeof(p));
    if (LittleFS.exists(p)) LittleFS.remove(p);
  }
  total_ = 0;
  floor_ = 0;
  for (uint32_t i = 0; i < 32; ++i) kok_[i] = false;
}

void SegRing::truncateTo(uint32_t t) {
  if (t >= total_) return;
  for (uint32_t i = 0; i < g_.segs; ++i) {
    char p[24];
    segPath(i, p, sizeof(p));
    if (!LittleFS.exists(p)) continue;
    File f = LittleFS.open(p, "r");
    if (!f) continue;
    SegHeader h{};
    const bool hdr = f.read((uint8_t *)&h, sizeof(h)) == sizeof(h) && h.magic == magic_;
    f.close();
    if (!hdr) continue;
    if (h.base >= t) LittleFS.remove(p);
    else if (t - h.base < g_.perSeg)
      fsops::truncate(p, flash::kSegHeaderBytes + (t - h.base) * g_.recBytes);
  }
  load();
}

static_assert(sizeof(LogSample) <= 768, "boundFromFile reads whole log rows into a 768-byte buffer");
SegRing g_log(kLogDir, kLogSegMagic, flash::kLogGeom, (int)offsetof(LogSample, epoch_s));
SegRing g_meta(kMetaDir, kMetaSegMagic, flash::kMetaGeom);

// ---- the waveform slots ----------------------------------------------------------
void slotPath(uint32_t slot, char *out, size_t n) { snprintf(out, n, "%s/%02u", kWaveDir, (unsigned)slot); }

// esp_littlefs refuses a rename while either path is open (vfs_littlefs_rename
// checks its fd table) - a BLE read of the slot being replaced. Reads are one
// open-read-close inside a single call, so a short retry always outlasts one.
constexpr int kRenameTries = 25;
constexpr uint32_t kRenameRetryMs = 20;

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

// ⚠️ THE FLOOR HAS WRITERS ON TWO TASKS FROM 0.46.0 (Store::raiseSeqFloor):
// saveCrank on the sampler task, clearCranks and `crank floor` on loopTask.
// Each is read-compare-write; unserialised, a lower value can land last and
// the floor goes DOWN. A mutex, created by begin() before the sampler task
// exists, never g_mux: an NVS write cannot run inside a critical section.
// Held only for one compare and one NVS write, never across a LittleFS walk.
SemaphoreHandle_t g_floor_mux = nullptr;
struct FloorLock {
  FloorLock()  { if (g_floor_mux) xSemaphoreTake(g_floor_mux, portMAX_DELAY); }
  ~FloorLock() { if (g_floor_mux) xSemaphoreGive(g_floor_mux); }
};
}  // namespace

bool StoreClass::begin() {
  // Before the mount, which can fail: saveCrank reserves its seq even with
  // LittleFS down, and the console's `crank floor` works without it.
  if (!g_floor_mux) {
    g_floor_mux = xSemaphoreCreateMutex();
    if (!g_floor_mux) LOG("Store: WARNING - no mutex for the crank-seq floor; its writes are unserialised this boot");
  }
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
    // The floor - the last crank saved (0.46.0), or what a clearCranks() or
    // the 0.30 migration left - so the sequence continues past it rather than
    // restarting at #1 (store::seqSeed). Read BEFORE the mount: a partition
    // that will not mount, or mounts freshly formatted, must not reseed 0.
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

  // format-on-fail: a board with a fresh or corrupted partition should come up
  // logging rather than silently not logging.
  if (!LittleFS.begin(true)) {
    LOG("Store: LittleFS would not mount - crank records and the log will NOT");
    LOG("       persist. Everything still works in RAM until the next reboot.");
    mounted_ = false;
    return false;
  }
  mounted_ = true;

  ensureDir(kWaveDir);
  ensureDir(kLogDir);
  ensureDir(kMetaDir);
  // A waveform whose save a reset cut short: never renamed, so never served.
  if (LittleFS.exists(kWaveTmp)) LittleFS.remove(kWaveTmp);

  // Where each ring stands is read back from the segments themselves.
  g_meta.load();
  g_log.load();
  scanSlots();
  held_.reset();
  row_requested_ = false;
  // The pre-sync decision is taken on the first poll (clk::begin() has run by
  // then; main.cpp calls it before Store.begin(), but the decision does not
  // need to depend on that order).
  presync_decided_ = false;

  migrateLegacy();

  char v[96];
  snprintf(v, sizeof(v), "LittleFS - %lu of %lu KB used, %lu blocks free",
           (unsigned long)(LittleFS.usedBytes() / 1024), (unsigned long)(LittleFS.totalBytes() / 1024),
           (unsigned long)freeBlocks());
  LOG.field("flash", v);
  if (durable_seq_)
    snprintf(v, sizeof(v), "%u waveforms, %u summaries - durable to #%lu, acked to #%lu",
             (unsigned)crankCount(), (unsigned)metaCount(), (unsigned long)durable_seq_,
             (unsigned long)acked_seq_);
  else
    snprintf(v, sizeof(v), "%u waveforms, %u summaries", (unsigned)crankCount(), (unsigned)metaCount());
  LOG.field("cranks", v);
  if (seq_floor_)
    LOG.field("", "numbering continues above #", (uint32_t)seq_floor_, "(the floor kept in NVS)");
  snprintf(v, sizeof(v), "%lu rows, one every %u s", (unsigned long)logRows(), (unsigned)log_interval_s_);
  LOG.field("log", v);
  return true;
}

uint32_t StoreClass::freeBlocks() const { return mounted_ ? fsFreeBlocks() : 0; }

static uint8_t sat8(uint32_t v) { return v > 255 ? 255 : (uint8_t)v; }

StoreHealth StoreClass::health() const {
  StoreHealth h{};
  h.valid = mounted_ && g_freeKnown;
  if (!h.valid) return h;
  h.freeBlocks     = sat8(g_freeNow);
  h.freeMinBlocks  = sat8(g_freeMin);
  h.wavesStored    = (uint8_t)crankCount();
  h.lastSaveResult = last_save_;
  h.savesRefused   = sat8(g_spaceRefusals);
  return h;
}

// ---------------------------------------------------------------------------
//  the pre-0.30 layout, migrated once
// ---------------------------------------------------------------------------

/**
 * Carry the three legacy ring files into the new layout, then delete them.
 *
 * ⚠️ IT HAS TO FIT WHERE THE OLD LAYOUT DID NOT. The board this was written for
 * had 92 free blocks and a 97-block crank ring; copying the ring whole needs
 * 108 more. So the summaries and the log go first (each about the size of the
 * file it replaces, which is deleted straight after), and the waveforms move
 * one at a time from the END of the old ring, each followed by cutting it off
 * that file (fsops::truncate) - so the old and new copies never coexist beyond
 * one waveform.
 *
 * ⚠️ AND A RESET ANYWHERE IN IT MUST NOT LOSE OR DUPLICATE ANYTHING. Waveforms:
 * a slot that already holds a record's seq is skipped, and the old file is only
 * cut after its record is safely renamed into place. Rings: a marker holds the
 * ring's total before the copy began, and an interrupted copy is undone to it
 * and redone. test/littlefs/store_harness.cpp cuts the power at a hundred points.
 */
void StoreClass::migrateLegacy() {
  const bool meta = LittleFS.exists(kLegacyMetaFs);
  const bool log  = LittleFS.exists(kLegacyLogFs);
  const bool wave = LittleFS.exists(kLegacyCrankFs) || LittleFS.exists(kLegacyCrankTmp);
  // A marker whose legacy file is already gone: the migration finished and a
  // reset beat the marker's own deletion. Nothing to undo; just tidy it.
  if (!meta && LittleFS.exists(kMetaMig)) LittleFS.remove(kMetaMig);
  if (!log && LittleFS.exists(kLogMig)) LittleFS.remove(kLogMig);
  if (!meta && !log && !wave) return;

  const uint32_t t0 = millis();
  LOG.field("migrating", "the pre-0.30 layout to per-slot waveforms and segment rings");
  if (meta) migrateLegacyRing(kLegacyMetaFs, kLegacyMetaMagic, kMetaMig, &g_meta, true);
  if (log)  migrateLegacyRing(kLegacyLogFs, kLegacyLogMagic, kLogMig, &g_log, false);
  if (wave) migrateLegacyCranks();

  // ⚠️ THE MIGRATION LEAVES A SEQ FLOOR, FOR THE FIRMWARE A ROLLBACK RETURNS TO.
  // If this image fails its first boots, the bootloader reverts to 0.29.x, which
  // finds none of its files and would number the next crank #1 - which the
  // phone drops as a duplicate. 0.29.x seeds from this floor when its rings are
  // empty (highestMetaSeq), so its next crank continues the sequence.
  raiseSeqFloor(store::seqSeed(highestCrankSeq(), highestMetaSeq(), seq_floor_));
  LOG.field("", "done in", millis() - t0, "ms");
}

void StoreClass::migrateLegacyRing(const char *path, uint32_t magic, const char *marker,
                                   void *ringPtr, bool summaries) {
  SegRing &ring = *static_cast<SegRing *>(ringPtr);
  const flash::SegGeom &g = ring.geom();

  // An earlier attempt that a reset interrupted: undo what it appended.
  if (LittleFS.exists(marker)) {
    File m = LittleFS.open(marker, "r");
    uint32_t before = 0;
    const bool ok = m && m.read((uint8_t *)&before, sizeof(before)) == sizeof(before);
    if (m) m.close();
    if (ok) ring.truncateTo(before);
  } else {
    const uint32_t before = ring.total();
    File m = LittleFS.open(marker, "w");
    if (m) {
      m.write((const uint8_t *)&before, sizeof(before));
      m.close();
    }
  }

  LegacyHeader h{};
  const bool readable = readLegacyHeader(path, &h, magic) && h.used <= g.cap && h.head < g.cap;
  uint32_t moved = 0;
  if (readable && h.used) {
    uint8_t *buf = (uint8_t *)malloc(flash::kBlockBytes);
    File f = LittleFS.open(path, "r");
    if (buf && f) {
      const uint32_t oldest = (h.head + g.cap - h.used) % g.cap;
      uint32_t k = 0;
      while (k < h.used) {
        // A run that is contiguous in the old file and fits one new segment.
        const uint32_t slot = (oldest + k) % g.cap;
        uint32_t take = g.perSeg - flash::offOf(g, ring.total());
        if (take > h.used - k) take = h.used - k;
        if (take > g.cap - slot) take = g.cap - slot;
        if (!f.seek(sizeof(LegacyHeader) + slot * g.recBytes)) break;
        if (f.read(buf, (size_t)take * g.recBytes) != (size_t)take * g.recBytes) break;
        uint32_t keep = take;
        if (summaries) {
          // The old reader refused a summary that fails crankMetaSane; carrying
          // one forward would only move the refusal. Drop it here.
          keep = 0;
          for (uint32_t i = 0; i < take; ++i) {
            const CrankMeta *m = (const CrankMeta *)(buf + i * g.recBytes);
            if (!crankMetaSane(*m)) continue;
            if (keep != i) memmove(buf + keep * g.recBytes, m, g.recBytes);
            ++keep;
          }
        }
        if (ring.appendMany(buf, keep) != keep) {
          LOG("Store: !! migration ran out of room in", path, "- the oldest", h.used - k,
              "records of it were not carried over");
          break;
        }
        moved += take;
        k += take;
        esp_task_wdt_reset();
      }
    }
    if (f) f.close();
    free(buf);
  } else if (!readable) {
    LOG("Store:", path, "is not a ring this firmware can read - dropped");
  }
  LittleFS.remove(path);
  LittleFS.remove(marker);
  char v[96];
  snprintf(v, sizeof(v), "%s: %lu %s carried over", path, (unsigned long)moved, summaries ? "summaries" : "log rows");
  LOG.field("", v);
}

void StoreClass::migrateLegacyCranks() {
  const char *src = LittleFS.exists(kLegacyCrankFs) ? kLegacyCrankFs : kLegacyCrankTmp;
  CrankRecord *rec = scratch();
  if (!rec) {
    LOG("Store: !! no heap for the waveform migration - the old crank ring stays until next boot");
    return;
  }
  LegacyHeader h{};
  uint32_t moved = 0, seen = 0;
  if (readLegacyHeader(src, &h, kLegacyCrankMagic)) {
    // The current record layout: move each waveform from the END of the old
    // file, then cut it off, so the copies never coexist beyond one record.
    File f = LittleFS.open(src, "r");
    uint32_t slots = 0;
    if (f) {
      const size_t sz = f.size();
      f.close();
      slots = sz > sizeof(LegacyHeader) ? (uint32_t)((sz - sizeof(LegacyHeader)) / sizeof(CrankRecord)) : 0;
      if (slots > kMaxCranksOnDisk) slots = kMaxCranksOnDisk;
    }
    for (int32_t k = (int32_t)slots - 1; k >= 0; --k) {
      const size_t off = sizeof(LegacyHeader) + (size_t)k * sizeof(CrankRecord);
      File in = LittleFS.open(src, "r");
      const bool ok = in && in.seek(off) && in.read((uint8_t *)rec, sizeof(*rec)) == sizeof(*rec);
      if (in) in.close();
      if (ok && crankMetaSane(*rec)) {
        ++seen;
        if (carryWaveform(*rec)) ++moved;
      }
      fsops::truncate(src, (uint32_t)off);
      esp_task_wdt_reset();
    }
  } else {
    // v1-v4: small records, a 32-slot ring. Convert the newest twelve, oldest
    // first; the old file is at most 128 KB, so no cutting is needed.
    LegacyHeader old_h{};
    uint8_t from = 0;
    if      (readLegacyHeader(src, &old_h, kCrankMagicV1)) from = 1;
    else if (readLegacyHeader(src, &old_h, kCrankMagicV2)) from = 2;
    else if (readLegacyHeader(src, &old_h, kCrankMagicV3)) from = 3;
    else if (readLegacyHeader(src, &old_h, kCrankMagicV4)) from = 4;
    if (from && old_h.used) {
      const size_t src_size = (from == 1) ? sizeof(CrankRecordV1)
                            : (from == 2) ? sizeof(CrankRecordV2)
                            : (from == 3) ? sizeof(CrankRecordV3)
                                          : sizeof(CrankRecordV4);
      void *old = malloc(src_size);
      File in = LittleFS.open(src, "r");
      if (old && in) {
        // ⚠️ THE OLD RING'S CAPACITY, NOT TODAY'S, AND ITS OWN ORDER. Every build
        // that wrote a v1-v4 ring had 32 slots; slots::migrationOrder walks it
        // from (head - used) and keeps the newest twelve, oldest first (W2-026).
        uint32_t order[kMaxCranksOnDisk];
        const uint32_t n = slots::migrationOrder(old_h.head, old_h.used, kOldCranksOnDisk,
                                                 kMaxCranksOnDisk, order);
        for (uint32_t k = 0; k < n; ++k) {
          if (!in.seek(sizeof(LegacyHeader) + (size_t)order[k] * src_size)) break;
          if (in.read((uint8_t *)old, src_size) != src_size) break;
          // The conversions are pure and live in CrankLayouts.h (W1-016).
          bool converted;
          if      (from == 1) converted = cranklayout::migrateV1(*(const CrankRecordV1 *)old, rec);
          else if (from == 2) converted = cranklayout::migrateV2(*(const CrankRecordV2 *)old, rec);
          else if (from == 3) converted = cranklayout::migrateV34((const CrankRecordV3 *)old,
                                              ((const CrankRecordV3 *)old)->wave, 256, rec);
          else                converted = cranklayout::migrateV34((const CrankRecordV3 *)old,
                                              ((const CrankRecordV4 *)old)->wave, 1024, rec);
          if (!converted) continue;   // a never-written slot
          ++seen;
          if (carryWaveform(*rec)) ++moved;
        }
      }
      if (in) in.close();
      free(old);
      if (from < 3)
        LOG.field("", "v1/v2 waveforms read 'not recorded' for Vmax/Imax and the phase times");
    } else if (!from) {
      LOG("Store:", src, "is not a crank ring this firmware can read - dropped");
    }
  }
  LittleFS.remove(src);
  if (LittleFS.exists(kLegacyCrankTmp)) LittleFS.remove(kLegacyCrankTmp);
  char v[96];
  snprintf(v, sizeof(v), "%s: %lu of %lu waveforms carried over", src, (unsigned long)moved,
           (unsigned long)seen);
  LOG.field("", v);
}

/**
 * One migrated waveform into the slots - unless it is already there (a reset
 * part way through the migration) or older than every waveform kept (the new
 * slots already hold twelve newer ones, after a rollback and a re-upgrade).
 */
bool StoreClass::carryWaveform(const CrankRecord &rec) {
  if (findSlotBySeq(rec.seq) >= 0) return true;
  if (crankCount() >= kMaxCranksOnDisk) {
    uint32_t oldest = 0xFFFFFFFFu;
    CrankMeta m;
    for (uint32_t i = 0; i < kMaxCranksOnDisk; ++i)
      if (readSlotMeta(i, &m) && m.seq < oldest) oldest = m.seq;
    if (rec.seq < oldest) return false;
  }
  return saveWaveform(rec, nullptr);
}

// ---------------------------------------------------------------------------
//  cranks
// ---------------------------------------------------------------------------

void StoreClass::scanSlots() {
  uint16_t bits = 0;
  for (uint32_t i = 0; i < kMaxCranksOnDisk; ++i) {
    char p[20];
    slotPath(i, p, sizeof(p));
    if (!LittleFS.exists(p)) continue;
    File f = LittleFS.open(p, "r");
    if (!f) continue;
    uint32_t magic = 0;
    CrankMeta m{};
    const bool ok = f.size() == flash::kSlotBytes && f.read((uint8_t *)&magic, 4) == 4 &&
                    magic == kWaveMagic && f.read((uint8_t *)&m, sizeof(m)) == sizeof(m) && crankMetaSane(m);
    f.close();
    // A slot file that is not a valid waveform of this layout is left alone and
    // treated as empty: the next save renames over it.
    if (ok) bits |= (uint16_t)(1u << i);
  }
  slot_bits_ = bits;
}

bool StoreClass::readSlotMeta(uint32_t slot, CrankMeta *out) const {
  if (!mounted_ || !out || slot >= kMaxCranksOnDisk || !(slot_bits_ & (1u << slot))) return false;
  char p[20];
  slotPath(slot, p, sizeof(p));
  File f = LittleFS.open(p, "r");
  if (!f) return false;
  uint32_t magic = 0;
  const bool ok = f.read((uint8_t *)&magic, 4) == 4 && magic == kWaveMagic &&
                  f.read((uint8_t *)out, sizeof(*out)) == sizeof(*out);
  f.close();
  return ok;
}

/**
 * Slot indices, newest crank first.
 *
 * ⚠️ DERIVED FROM seq, NOT FROM A HEAD POINTER. Slot position stopped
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
 * Write one waveform into the slot chooseWaveformSlot picks.
 *
 * ⚠️ THE RENAME IS THE COMMIT. The record goes to /crank/tmp in full, then one
 * rename replaces the slot: a reset before it leaves the old waveform intact
 * (and a tmp file begin() deletes), a reset after it leaves the new one. The
 * old in-place write had a window where the slot was neither.
 *
 * ⚠️ AND IT COSTS ONE WAVEFORM OF SPACE, CHECKED FIRST. Nine new blocks beside
 * the nine it replaces, freed by the rename. Without that room it refuses -
 * the PANIC this file was rewritten to end is what happens otherwise.
 */
bool StoreClass::saveWaveform(const CrankRecord &c, uint32_t *slotOut) {
  // Room first: choosing the slot announces which crank is about to be
  // overwritten, and a refused save must not announce a loss that never happened.
  if (!haveRoom(flash::kWaveformWriteBlocks)) {
    ++waveform_refusals_;
    LOG("Store: !! crank #", c.seq, "waveform NOT saved - only", fsFreeBlocks(),
        "flash blocks free and a waveform needs", flash::kWaveformWriteBlocks + flash::kReserveBlocks,
        "(the summary is kept)");
    return false;
  }
  const uint32_t slot = chooseWaveformSlot();
  File f = LittleFS.open(kWaveTmp, "w");
  if (!f) { LOG("Store: crank write FAILED - could not create", kWaveTmp); return false; }
  const uint32_t magic = kWaveMagic;
  bool ok = f.write((const uint8_t *)&magic, sizeof(magic)) == sizeof(magic);
  ok = ok && f.write((const uint8_t *)&c, sizeof(c)) == sizeof(c);
  f.close();
  esp_task_wdt_reset();
  if (ok) {
    // The write is only committed by the close; read the size back to see it was.
    File chk = LittleFS.open(kWaveTmp, "r");
    ok = chk && chk.size() == flash::kSlotBytes;
    if (chk) chk.close();
  }
  if (!ok) {
    LittleFS.remove(kWaveTmp);
    LOG("Store: crank write FAILED - the summary is on flash, the waveform is not");
    return false;
  }
  char p[20];
  slotPath(slot, p, sizeof(p));
  bool moved = false;
  for (int i = 0; i < kRenameTries && !(moved = LittleFS.rename(kWaveTmp, p)); ++i) {
    delay(kRenameRetryMs);
    esp_task_wdt_reset();
  }
  if (!moved) {
    LittleFS.remove(kWaveTmp);
    LOG("Store: crank write FAILED - slot", slot, "stayed open for",
        (uint32_t)(kRenameTries * kRenameRetryMs), "ms; the summary is on flash, the waveform is not");
    return false;
  }
  slot_bits_ = (uint16_t)(slot_bits_ | (1u << slot));
  if (slotOut) *slotOut = slot;
  return true;
}

bool StoreClass::saveCrank(const CrankRecord &c) {
  // ⚠️ THE NUMBER IS RESERVED BEFORE ANYTHING IS WRITTEN, MOUNTED OR NOT
  // (0.46.0). The NVS floor goes up to this crank's seq FIRST - the order
  // clearCranks uses - so a cut before either file lands leaves a gap at this
  // seq, never a reuse, and a LittleFS that is later wiped or moved by a USB
  // flash to another table's offset continues above it instead of restarting
  // at #1 (store::nextSeq). Board 1c8f5733cfae lost two starts to exactly that
  // on 2026-11-05: the phone drops a repeated (device, seq) as a duplicate.
  //
  // WHY HERE, ON THE SAMPLER TASK. The seq is assigned in finishCrank on this
  // task and saveCrank is the next thing it does; the BLE task never touches
  // flash, and loopTask would see the crank only after the save. It is part of
  // the save the flash hold exempts (StorePolicy.h): the crank is over, and
  // the LittleFS writes below are seconds of the same flash.
  // COST: one 32 B NVS entry per kept start (nvs_set_u32 writes nothing when
  // the value is unchanged, and the floor only rises). The SOC store and the
  // clock floor already write ~300 entries a day to the same 20 KB partition;
  // a few starts a day add about 1 %. Time: one entry, plus a 4 KB page erase
  // when a page fills (about one start in a hundred) - milliseconds, against
  // the 10 s watchdog and the dozen LittleFS erases that follow.
  // A FAILED WRITE DOES NOT STOP THE SAVE: the crank is the measurement. It is
  // said, because the board then relies on the rings alone for this number.
  if (!raiseSeqFloor(c.seq))
    LOG("Store: !! crank #", c.seq, "- the NVS seq floor could not be raised to it (still #", (uint32_t)seq_floor_,
        "); a wiped store would number from there");
  if (!mounted_) return false;
  // ⚠️ THIS RUNS ON THE SAMPLER TASK, AGAINST ITS 10 s PANIC WATCHDOG. It used
  // to be O(ring): three in-place writes, each copying to the end of its file -
  // 110 to 200 erases and 3-10 s, the detector blind throughout (W2-012). Now it
  // is one summary append and one 9-block file: about a dozen erases.
  const uint32_t t0 = millis();

  // ⚠️ THE SUMMARY GOES DOWN FIRST AND UNCONDITIONALLY. It is 96 bytes against
  // the waveform's 32 KB, it is what the history ring keeps for months, and if
  // the big write fails - no room, a bad block - the knowledge that this crank
  // happened must survive anyway.
  const bool metaOk = appendMeta(c);
  esp_task_wdt_reset();

  uint32_t slot = 0;
  const uint32_t refusedBefore = waveform_refusals_;
  if (!saveWaveform(c, &slot)) {
    last_save_ = waveform_refusals_ != refusedBefore ? kSaveRefusedSpace : kSaveWriteFailed;
    return false;
  }
  last_save_ = metaOk ? kSaveOk : kSaveSummaryRefused;
  fsFreeBlocks();   // re-measure once, so the phone sees what this save cost
  LOG("Store: crank #", c.seq, "-> slot", slot, "(", crankCount(), "waveforms,", metaCount(),
      "summaries ) saved in", millis() - t0, "ms");
  return true;
}

/* ---------------------------------------------------------------------- *
 * The history ring: summaries only.
 * ---------------------------------------------------------------------- */
bool StoreClass::appendMeta(const CrankMeta &m) {
  if (!mounted_) return false;
  if (g_meta.append(&m)) return true;
  LOG("Store: crank summary write FAILED (", fsFreeBlocks(), "blocks free )");
  return false;
}

uint16_t StoreClass::metaCount() const { return mounted_ ? (uint16_t)g_meta.used() : 0; }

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
 * means a waveform slot of twelve or a summary of 512.
 */
static bool refuseInsane(const CrankMeta &m, uint32_t slot, const char *ring = "waveform") {
  if (crankMetaSane(m)) return false;
  LOG("Store: !!", ring, "slot", slot, "holds a record that fails validation (seq", m.seq,
      ", points", m.points, ") - REFUSED, not served");
  return true;
}

bool StoreClass::loadMeta(uint16_t i, CrankMeta *out) const {
  if (!mounted_ || !out) return false;
  // Newest first. The ring is append-only, so position is age.
  const uint32_t total = g_meta.total();
  if (i >= g_meta.used()) return false;
  const uint32_t abs = total - 1u - i;
  if (g_meta.read(abs, out, 1) != 1) return false;
  // ⚠️ THE SUMMARY RING USED TO BE SERVED UNCHECKED. An erased newest entry
  // reads seq 0xFFFFFFFF and points 0xFFFF; served as the seed of the crank
  // counter, the next crank became #0 - a record every loader refuses, so the
  // crank happened and nothing could show it. Refused here, the entry costs
  // one summary and a console line, not a crank.
  return !refuseInsane(*out, abs % kMaxCrankMetas, "summary");
}

bool StoreClass::hasWaveform(uint32_t seq) const { return findSlotBySeq(seq) >= 0; }

uint16_t StoreClass::crankCount() const {
  if (!mounted_) return 0;
  uint16_t n = 0;
  for (uint16_t b = slot_bits_; b; b &= (uint16_t)(b - 1)) ++n;
  return n;
}

bool StoreClass::loadCrankBySlot(uint32_t slot, CrankRecord *out) const {
  if (!mounted_ || !out || slot >= kMaxCranksOnDisk || !(slot_bits_ & (1u << slot))) return false;
  char p[20];
  slotPath(slot, p, sizeof(p));
  File f = LittleFS.open(p, "r");
  if (!f) return false;
  uint32_t magic = 0;
  const bool ok = f.size() == flash::kSlotBytes && f.read((uint8_t *)&magic, 4) == 4 &&
                  magic == kWaveMagic && f.read((uint8_t *)out, sizeof(*out)) == sizeof(*out);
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
  // ⚠️ BY seq, NOT BY SLOT. chooseWaveformSlot can take a durable slot out of
  // the middle of the ring, so slot position does not mean age.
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
  // Every slot, twelve 96-byte reads - see the note in Store.h.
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
  // entry is refused seeds nothing (0) unless a floor exists, and the
  // waveform ring's max still applies - see Sampler::begin.
  //
  // ⚠️ FOLDED WITH THE NVS FLOOR, SO AN EMPTIED RING NEVER SEEDS 0. After
  // clearCranks() both rings are empty and the only record of how far the
  // numbering got is the floor it persisted (store::seqSeed, StorePolicy.h).
  // Returning max(ring, floor) here is what lets Sampler::begin's existing
  // max over the two rings stay monotonic across a clear and a reboot.
  const uint16_t n = metaCount();
  CrankMeta m;
  for (uint16_t i = 0; i < n; ++i)
    if (loadMeta(i, &m)) return store::seqSeed(0, m.seq, seq_floor_);
  if (seq_floor_) return seq_floor_;   // emptied (or all refused): the floor alone
  return 0;                            // nothing accepted and no floor: seeds nothing
}

uint32_t StoreClass::highestMetaRingSeq() const {
  // The same walk as highestMetaSeq, without the floor: for `crank floor`,
  // which prints the two apart. Never used to seed the counter.
  const uint16_t n = metaCount();
  CrankMeta m;
  for (uint16_t i = 0; i < n; ++i)
    if (loadMeta(i, &m)) return m.seq;
  return 0;
}

uint32_t StoreClass::highestStoredSeq() const {
  return store::seqSeed(highestCrankSeq(), highestMetaRingSeq(), 0);
}

bool StoreClass::raiseSeqFloor(uint32_t n) {
  FloorLock lock;
  if (n <= seq_floor_) return true;   // never lowered; an equal value is not rewritten
  if (!clock_ns_open || clock_prefs.putUInt(kSeqFloorKey, n) != sizeof(uint32_t)) return false;
  seq_floor_ = n;
  return true;
}

// How long clearCranks waits for a crank in progress before refusing. The
// capture window is about 2 s and the save after it now well under one.
constexpr uint32_t kClearCranksWaitMs = 3000;

void StoreClass::clearCranks() {
  if (!mounted_) return;
  // ⚠️ WAIT, BOUNDED, FOR A CRANK THAT IS RECORDING - THEN REFUSE RATHER THAN
  // RACE. Sampler::clearCranks() is a request the sampler task honours between
  // cranks; this side deletes the files that saveCrank, on that task, may be in
  // the middle of writing. g_in_crank stays set until saveCrank has returned,
  // so waiting on it is waiting on the write. If the crank outlasts the bound
  // the files are left alone and the console says so: a clear can be typed
  // again, a record destroyed in flight cannot be re-measured.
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
  // folds the previous floor into), written before any file is touched so a
  // brownout mid-clear keeps it; a floor that will not write means the next
  // boot could not be trusted to number cranks, so nothing is deleted at all.
  // The rings are read OUTSIDE the floor lock (flash reads), then folded with
  // the floor under it, so a crank the sampler reserved meanwhile is kept.
  const uint32_t waveSeq = highestCrankSeq(), metaSeq = highestMetaSeq();
  uint32_t newFloor = 0;
  {
    FloorLock lock;
    newFloor = store::seqSeed(waveSeq, metaSeq, seq_floor_);
    if (!clock_ns_open || clock_prefs.putUInt(kSeqFloorKey, newFloor) != sizeof(uint32_t)) {
      LOG("Store: NOT cleared - the crank-seq floor #", newFloor, "could not be written to NVS,"
          " and a clear without it would renumber new cranks from #1 (the phone drops those).");
      return;
    }
    seq_floor_ = newFloor;
  }

  // ⚠️ BOTH RINGS. BULK_LIST_CRANKS serves the 512-entry summary ring, so a
  // clear that removed only the twelve waveform slots left the phone listing
  // every crank afterwards, merely without their traces.
  slot_bits_ = 0;
  for (uint32_t i = 0; i < kMaxCranksOnDisk; ++i) {
    char p[20];
    slotPath(i, p, sizeof(p));
    if (LittleFS.exists(p)) LittleFS.remove(p);
  }
  if (LittleFS.exists(kWaveTmp)) LittleFS.remove(kWaveTmp);
  g_meta.clear();
  last_save_ = kSaveNone;
  fsFreeBlocks();   // the phone's storage line should show the space the clear gave back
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
  // ⚠️ AND NOT WHILE THE FLASH IS HELD. The floor is one 32 B NVS entry, but it
  // is the same SPI flash, and when the NVS page fills it is a page erase,
  // during KeyOn or the crank. "Never write flash while a crank is plausible"
  // has no footnote; the save waits for the hold to lift, which is seconds.
  if (!flash_hold_ && clk::synced() &&
      (!floor_saved_this_boot_ || (millis() - last_clock_save_ms_) > 600000u)) {
    floor_saved_this_boot_ = true;
    last_clock_save_ms_ = millis();
    clk::saveFloor(epochNow());
  }

  if (!mounted_ || log_interval_s_ == 0) return;
  const uint32_t now = millis();

  // Whether this boot's rows wait for the phone's first SetTime (PreSync.h).
  // Once per boot, before the first row is built.
  if (!presync_decided_) decidePreSync();

  // ⚠️ A REQUESTED ROW (0.34.0, B5.2): main.cpp asks for one at every parked
  // load transition (src/LogTrigger.h), so a wake shorter than the cadence is
  // never lost between two rows. Written REGARDLESS OF log_interval_s_ but
  // through the same two gates as every row: while the flash is held it goes to
  // the RAM queue, and while rows are still queued it goes BEHIND them (one
  // write per pass, oldest first, the order intact). Never in the same epoch
  // second as the row before it - the cloud keeps one row per second - so it
  // waits up to 1 s for that. It restarts the cadence: the next periodic row
  // is a full interval later, not a second later.
  if (logtrigger::requestedRowDue(row_requested_, first_row_written_, now - last_log_ms_)) {
    row_requested_ = false;
    LogSample s{};
    if (buildRow(&s)) {
      first_row_written_ = true;
      last_log_ms_ = now;
      if (placeRow(s, true)) return;       // written now: nothing else this pass
    }
  }

  // ⚠️ PRE-SYNC ROWS FIRST, THEN THE FLASH-HOLD QUEUE (0.47.0). Rows held for
  // the first SetTime are older than anything in held_, and the log stays in
  // time order only if they reach the flash first. One per pass, like held_.
  if (!flash_hold_ && presync_.pending()) {
    LogSample r{};
    if (presync_.pop(&r)) writeRow(r);
    if (!presync_.pending()) {
      LOG("Store: pre-sync rows restamped and written:", presync_.restamped,
          "- thinned or unstampable, NOT kept:", presync_.dropped);
      releasePreSync();
    }
    return;
  }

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
  // per pass, so no single loop() pass grows long, and sampling resumes on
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
  placeRow(s);
}

bool StoreClass::placeRow(const LogSample &s, bool requested) {
  // Held for the first SetTime: its stamp is the stale clock's (PreSync.h). A
  // requested (load-transition) row is never thinned there.
  if (presync_.holding) { presync_.push(millis(), s, requested); return false; }
  // Behind the flash hold, or behind restamped rows still to be written.
  if (flash_hold_ || held_.count || presync_.pending()) { held_.push(s); return false; }
  writeRow(s);
  return true;
}

void StoreClass::releasePreSync() {
  // The 1 KB goes back as soon as nothing is pending; the counters stay for
  // `store` and Status bytes 16-19.
  free(presync_rows_);
  presync_rows_ = nullptr;
  presync_.rows = nullptr;
  presync_.cap = 0;
  presync_.count = 0;
  presync_.next = 0;
}

void StoreClass::decidePreSync() {
  presync_decided_ = true;
  presync_.init(nullptr, 0, false);
  if (!presync::mustHold(clk::rtcSetByPhone())) return;
  presync_rows_ = (presync::Row *)malloc(sizeof(presync::Row) * presync::kRows);
  if (!presync_rows_) {
    // ⚠️ SAID, NOT SILENT: without the 1 KB the rows go out with the stale
    // clock exactly as before 0.47.0, and the console says so.
    LOG("Store: !! no RAM for the pre-sync row buffer - rows before the app's SetTime"
        " carry the restored clock's time, as before 0.47.0");
    return;
  }
  presync_.init(presync_rows_, presync::kRows, true);
  LOG("Store: clock not set by a phone this boot - log rows held in RAM (up to",
      (uint32_t)presync::kRows, ", then thinned) and restamped at the first SetTime");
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
  // The one published value (0.34.0): poll()'s median, NaN on a failed read,
  // while stuck, or while the window cannot say - never a fresh bus read here.
  const float t = TempSense.cachedCelsius();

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
  // ⚠️ CHECKED, AND A FAILED ROW DOES NOT MOVE THE RING (W2-100). An append
  // either lands whole or leaves the ring where it was; the next row tries
  // again. Logged once per boot, since poll() would otherwise repeat it every
  // interval; `store` counts.
  if (g_log.append(&s)) return;
  if (log_row_fails_++ == 0)
    LOG("Store: log row write FAILED (", fsFreeBlocks(),
        "blocks free ) - the ring did not advance; further failures are counted in `store`");
}

uint32_t StoreClass::epochNow() const { return clk::epochNow(); }

void StoreClass::noteSetTimeArrival(uint32_t ms) {
  settime_ms_ = ms;
  settime_ms_valid_ = true;
}

void StoreClass::syncClock(uint32_t nowEpoch) {
  // ⚠️ UNCHANGED, STRAIGHT THROUGH. The phone's SetTime payload is its time
  // now; the clock wants now. No uptime is added or subtracted on the way, and
  // the parameter is named so that the old "epoch minus uptime" upstream
  // reads as the error it was (W2-020). The clock module measures drift against
  // its own estimate before adopting the value, refuses an implausible one, and
  // persists the floor through its monotonic guard - so nothing is saved here.
  const bool adopted = clk::syncFromPhone(nowEpoch);
  last_clock_save_ms_ = millis();   // the sync just advanced the floor; restart the 10 min cadence
  // ⚠️ THE ROWS HELD SINCE BOOT GET THEIR TRUE TIME HERE, from uptime, not
  // from the stale clock they were sampled under (PreSync.h). Only an ADOPTED
  // time: a refused SetTime leaves them held for the next one. millis() is
  // read now, on loopTask, a pass after the phone's write arrived.
  if (adopted && presync_.holding) {
    // The uptime the SetTime WRITE arrived at (Ble's callback stamps it), not
    // this pass's: the phone's epoch is its time at the write. Falls back to
    // now when no arrival was noted.
    const uint32_t atMs = settime_ms_valid_ ? settime_ms_ : millis();
    const uint8_t n = presync_.restamp(nowEpoch, atMs);
    LOG("Store: first SetTime of the boot -", (uint32_t)n, "held log rows restamped from uptime;",
        presync_.dropped, "thinned/dropped");
    if (!n) releasePreSync();   // nothing to write: the buffer is not needed again this boot
  }
  settime_ms_valid_ = false;
}

// How fast to log while the OCV windows are open, and for how long. 10 s over
// 70 minutes is 420 rows - enough to plot the recovery and to re-derive V0, V1
// and V2 from the raw data rather than trusting the board's arithmetic.
// The same number rate-limits the load-transition rows (LogTrigger.h), so it lives there.
constexpr uint16_t kRestLogIntervalS = logtrigger::kRestLogIntervalS;

void StoreClass::requestRow() { row_requested_ = true; }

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

uint32_t StoreClass::logRows() const { return mounted_ ? g_log.used() : 0; }

void StoreClass::clearLog() {
  if (!mounted_) return;
  g_log.clear();
  LOG("Store: log cleared");
}

size_t StoreClass::readLogAt(uint32_t oldest, uint32_t used, uint32_t first_row,
                             LogSample *out, size_t max) const {
  if (first_row >= used) return 0;
  const uint32_t total = g_log.total();
  const uint32_t have  = g_log.used();
  size_t n = 0;
  // Oldest first: row k is logical slot (oldest + k) mod the ring. Consecutive
  // slots are consecutive records, so each step reads a run, not a row.
  while (n < max && (first_row + n) < used) {
    const uint32_t slot = (uint32_t)((oldest + first_row + n) % store::kMaxLogRows);
    uint32_t abs;
    if (!flash::absOfSlot(flash::kLogGeom, total, have, slot, &abs)) break;
    uint32_t run = (uint32_t)(max - n);
    if (run > used - (first_row + n)) run = used - (first_row + (uint32_t)n);
    if (run > total - abs) run = total - abs;
    const uint32_t got = g_log.read(abs, &out[n], run);
    n += got;
    if (got < run) break;
  }
  return n;
}

uint16_t StoreClass::readLog(uint32_t first_row, LogSample *out, uint16_t max) const {
  if (!mounted_ || !out) return 0;
  // ⚠️ RE-DERIVES THE OLDEST SLOT ON EVERY CALL, so two calls across a
  // writeRow on a full ring do not agree on what row k is (W1-004). Right for
  // a one-shot reader like printCsv; a transfer that spans passes latches
  // logOldestRow() and reads through readLogFrom().
  const uint32_t oldest = store::logOldestSlot(g_log.head(), g_log.used(), store::kMaxLogRows);
  return (uint16_t)readLogAt(oldest, g_log.used(), first_row, out, max);
}

uint32_t StoreClass::logOldestRow() const {
  if (!mounted_) return 0;
  return store::logOldestSlot(g_log.head(), g_log.used(), store::kMaxLogRows);
}

size_t StoreClass::readLogFrom(uint32_t base, uint32_t first_row, LogSample *out, size_t max) const {
  if (!mounted_ || !out) return 0;
  const uint32_t head = g_log.head(), used = g_log.used();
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
  if (!store::logRowsIntactFrom(base, first_row, head, used, store::kMaxLogRows)) {
    LOG("Store: log ring overwrote row", first_row, "of a transfer latched at slot", base, "(",
        store::logRowsOverwritten(base, head, used, store::kMaxLogRows),
        "rows overwritten) - refused, the phone retries");
    return 0;
  }
  return readLogAt(base, used, first_row, out, max);
}

uint32_t StoreClass::logRunDecided(uint32_t base, uint32_t first_row, uint32_t max,
                                   uint32_t since, uint32_t until, bool *all) const {
  if (!mounted_ || !all || !max) return 0;
  const uint32_t total = g_log.total(), used = g_log.used();
  if (first_row >= used) return 0;
  // The same intact test readLogFrom applies: a run it would refuse is not decided here.
  if (!store::logRowsIntactFrom(base, first_row, g_log.head(), used, store::kMaxLogRows)) return 0;
  uint32_t abs;
  if (!flash::absOfSlot(flash::kLogGeom, total, used, (base + first_row) % store::kMaxLogRows, &abs))
    return 0;
  // Consecutive relative rows are consecutive records, so the run is the rest of this segment.
  uint32_t run = flash::kLogGeom.perSeg - flash::offOf(flash::kLogGeom, abs);
  if (run > max) run = max;
  if (run > used - first_row) run = used - first_row;
  if (run > total - abs) run = total - abs;
  uint32_t lo, hi;
  if (!run || !g_log.keyBounds(flash::segOf(flash::kLogGeom, abs), &lo, &hi)) return 0;
  const store::RunVerdict v = store::windowVerdict(lo, hi, since, until);
  if (v == store::RunVerdict::Straddles) return 0;
  *all = (v == store::RunVerdict::AllIn);
  return run;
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
      (uint32_t)(LittleFS.totalBytes() / 1024), "KB -", freeBlocks(), "blocks free (a waveform needs",
      flash::kWaveformWriteBlocks + flash::kReserveBlocks, ")");
  LOG("  waveforms", crankCount(), "of", kMaxCranksOnDisk, " summaries", metaCount(),
      "of", kMaxCrankMetas);
  if (seq_floor_) LOG("  crank numbering floor #", (uint32_t)seq_floor_, "(kept in NVS)");
  LOG("  log rows", logRows(), "of", store::kMaxLogRows, " every", log_interval_s_, "s");
  if (log_row_fails_) LOG("  !! log row writes FAILED this boot:", log_row_fails_, "(those rows were not kept)");
  if (presync_.holding)
    LOG("  pre-sync: HOLDING", (uint32_t)presync_.count, "rows for the first SetTime (1 kept in",
        (uint32_t)presync_.stride, "),", presync_.dropped, "thinned so far");
  else if (presync_.restamped || presync_.dropped)
    LOG("  pre-sync: restamped", presync_.restamped, "rows,", presync_.dropped, "thinned/dropped,",
        (uint32_t)presync_.pending(), "still to write");
  if (waveform_refusals_)
    LOG("  !! waveforms REFUSED for lack of space this boot:", waveform_refusals_);
  if (flash_hold_ || held_.count)
    LOG("  flash", flash_hold_ ? "HELD (crank plausible)" : "released,",
        (uint32_t)held_.count, "rows waiting in RAM");
  const uint32_t e = epochNow();
  if (e) LOG("  clock synced, epoch now", e);
  else   LOG("  clock NOT synced - log rows carry epoch 0 until the app sets it");
  LOG(kRule);
}
