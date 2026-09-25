// Store - crank records and the slow log on LittleFS (see Store.h).

#include "Store.h"
#include "Ota.h"
#include "CrankSlots.h"
#include "Clock.h"

#include <LittleFS.h>
#include <Preferences.h>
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
// fails silently at the worst possible moment, so both files wrap.
// 10000 x 12 B = 120 KB, ~7 days at one row a minute. Halved to make room for
// full-resolution crank records on the same 896 KB partition.
constexpr uint32_t kMaxLogRows      = 10000;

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

// ⚠️ THE LAYOUT THIS RING HELD BEFORE epoch_s WAS ADDED. Records are stored as
// raw struct bytes, so widening CrankRecord shifts every field after the
// insertion point - and the magic now folds sizeof(CrankRecord) in precisely so
// that stale bytes are never read back as the new shape. But "never read back"
// must not mean "silently destroyed": a board that has been on a car has crank
// records on it that cannot be re-measured, and the first build to carry this
// change would have reset the ring on boot and thrown four real cranks away.
//
// Field order is a copy of the old struct. It is declared rather than computed
// so the compiler works out the offsets; hand-counting them is how a migration
// puts i_peak where r_int should be and produces plausible wrong numbers.
struct CrankRecordV1 {
  uint32_t seq;
  uint32_t uptime_ms;
  float    v_rest;
  float    v_min;
  float    i_peak;
  uint32_t duration_ms;
  float    r_int;
  uint16_t cca_est;
  float    temp_c;
  uint16_t sample_count;
  uint16_t flags;
  uint16_t points;
  // ⚠️ 256 HARDCODED, LIKE V3 BELOW. This said kWaveformPoints, which WAS 256
  // when it was written and is 1024 now - so the snapshot silently grew to
  // 4192 bytes and stopped describing the layout it exists to describe. Its
  // magic is derived from sizeof(), so the ring on a real board would have
  // matched nothing, been read as an unrecognisable layout, and reset itself:
  // four cranks off a vehicle deleted because a constant changed elsewhere.
  WaveformPoint wave[256];
};
// The layout as it stood between adding epoch_s and adding the summary fields.
// ⚠️ ONE SNAPSHOT PER SHIPPED LAYOUT, KEPT FOR EVER. A board in a car is not
// reflashed in lockstep with this repo, so any of these may be what is actually
// on its flash. CrankRecord now carries reserved[] precisely so this list stops
// growing - the next field comes out of the reserve and costs no migration.
struct CrankRecordV2 {
  uint32_t seq;
  uint32_t uptime_ms;
  uint32_t epoch_s;
  float    v_rest;
  float    v_min;
  float    i_peak;
  uint32_t duration_ms;
  float    r_int;
  uint16_t cca_est;
  float    temp_c;
  uint16_t sample_count;
  uint16_t flags;
  uint16_t points;
  // ⚠️ 256 HARDCODED, LIKE V3 BELOW. This said kWaveformPoints, which WAS 256
  // when it was written and is 1024 now - so the snapshot silently grew to
  // 4192 bytes and stopped describing the layout it exists to describe. Its
  // magic is derived from sizeof(), so the ring on a real board would have
  // matched nothing, been read as an unrecognisable layout, and reset itself:
  // four cranks off a vehicle deleted because a constant changed elsewhere.
  WaveformPoint wave[256];
};
// The layout as it stood with the summary fields but only 256 waveform points.
// ⚠️ ITS wave[] IS A DIFFERENT LENGTH FROM THE CURRENT ONE, which is why this
// snapshot hardcodes 256 rather than using kWaveformPoints - that constant is
// now 1024, and writing it here would silently make this struct describe the
// new layout while claiming to describe the old one.
struct CrankRecordV3 {
  uint32_t seq, uptime_ms, epoch_s;
  float    v_rest, v_min, v_max, i_peak, i_max;
  uint32_t duration_ms, t_vmin_ms, t_ipeak_ms, t_recover_ms, t_catch_ms;
  float    r_int;
  uint16_t cca_est;
  float    temp_c;
  uint16_t sample_count, flags, points;
  uint16_t bucket_ms, pre_points;
  uint8_t  reserved[20];
  WaveformPoint wave[256];
};
// The 1024-point layout from f55fd5b. It was on git for under an hour and
// probably never reached a board, but a snapshot is ten lines and the
// alternative is a silent ring reset on whoever did pull it.
struct CrankRecordV4 {
  uint32_t seq, uptime_ms, epoch_s;
  float    v_rest, v_min, v_max, i_peak, i_max;
  uint32_t duration_ms, t_vmin_ms, t_ipeak_ms, t_recover_ms, t_catch_ms;
  float    r_int;
  uint16_t cca_est;
  float    temp_c;
  uint16_t sample_count, flags, points, bucket_ms, pre_points;
  uint8_t  reserved[20];
  WaveformPoint wave[1024];
};
// ⚠️ THE RING DEPTH EVERY OLD LAYOUT WAS WRITTEN WITH. v1 through v4 all used
// 32 slots; only the current layout uses kMaxCranksOnDisk (12). A migration
// reads the OLD file, so it must use the OLD geometry.
constexpr uint32_t kOldCranksOnDisk = 32;
constexpr uint32_t kCrankMagicV1 = 0x43524e4b;   // the pre-epoch_s magic
constexpr uint32_t kCrankMagicV2 = 0x43524e4b ^ (uint32_t)sizeof(CrankRecordV2);
constexpr uint32_t kCrankMagicV3 = 0x43524e4b ^ (uint32_t)sizeof(CrankRecordV3);
constexpr uint32_t kCrankMagicV4 = 0x43524e4b ^ (uint32_t)sizeof(CrankRecordV4);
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
const char *const kClockKey = "last_epoch";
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
    // ⚠️ WALK THE OLD RING IN ITS OWN ORDER, NOT SLOT ORDER. A ring that has
    // wrapped holds its oldest record at (head - used), not at slot 0, so a
    // linear 0..31 pass would compact them into the wrong sequence - and the
    // result still reads as 32 valid records, just with the history shuffled.
    // Only matters once a board has taken more than 32 cranks, which is exactly
    // when the history is worth having.
    // ⚠️ THE OLD RING'S CAPACITY, NOT TODAY'S. Every build that wrote a v1-v4
    // ring had kMaxCranksOnDisk = 32; commit 7bb95dd cut it to 12 in the same
    // change that grew the record, because 32 x 32.9 KB does not fit the
    // partition. Using the CURRENT constant as the modulus reads a 32-slot ring
    // as though it had 12 slots: the starting slot is wrong the moment head or
    // used exceeds 12, and every file offset after it points at the middle of
    // some other record. It survives on a nearly-empty ring by arithmetic
    // accident, which is the worst way for it to survive - it would have looked
    // fine on the bench and scrambled a full one in the field.
    const uint32_t old_cap = kOldCranksOnDisk;
    const uint32_t first = (old_h.head + old_cap - old_h.used) % old_cap;
    for (uint32_t k = 0; k < old_h.used && k < old_cap; ++k) {
      const uint32_t slot = (first + k) % old_cap;
      const size_t off = sizeof(RingHeader) + (size_t)slot * src_size;
      if (!in.seek(off)) break;
      void *dst = (from == 1) ? (void *)v1 : (from == 2) ? (void *)v2s
                : (from == 3) ? (void *)v3s : (void *)v4s;
      if (in.read((uint8_t *)dst, src_size) != (int)src_size) break;

      memset(v2, 0, sizeof(*v2));
      if (from == 1) {
        if (v1->seq == 0) continue;               // never-written slot
        v2->seq          = v1->seq;
        v2->uptime_ms    = v1->uptime_ms;
        // ⚠️ 0, NOT back-dated from the clock we happen to hold now. The
        // contract is explicit that 0 means "no time sync at capture", and
        // inventing a time for a record captured under a board whose clock read
        // 2066 would put a confident wrong date on a real measurement.
        v2->epoch_s      = 0;
        v2->v_rest       = v1->v_rest;
        v2->v_min        = v1->v_min;
        v2->i_peak       = v1->i_peak;
        v2->duration_ms  = v1->duration_ms;
        v2->r_int        = v1->r_int;
        v2->cca_est      = v1->cca_est;
        v2->temp_c       = v1->temp_c;
        v2->sample_count = v1->sample_count;
        v2->flags        = v1->flags;
        v2->points       = (v1->points > kWaveformPoints) ? kWaveformPoints : v1->points;
        memcpy(v2->wave, v1->wave, sizeof(v2->wave));
      } else if (from == 3 || from == 4) {
        // v3 and v4 differ only in wave[]'s length, so one branch serves both
        // by reading the scalars through the base-compatible prefix.
        const CrankRecordV3 *src = (from == 3) ? v3s : (const CrankRecordV3 *)v4s;
        const WaveformPoint *sw  = (from == 3) ? v3s->wave : v4s->wave;
        const uint16_t swn       = (from == 3) ? 256 : 1024;
        (void)src;
        const CrankRecordV3 *v3x = src;
        if (v3x->seq == 0) continue;
        // Straight field copy - the only difference is wave[]'s length, and a
        // 256-point record keeps its own `points` and its own bucket_ms, so it
        // still renders on exactly the axis it was captured on.
        v2->seq          = v3x->seq;
        v2->uptime_ms    = v3x->uptime_ms;
        v2->epoch_s      = v3x->epoch_s;
        v2->v_rest       = v3x->v_rest;
        v2->v_min        = v3x->v_min;
        v2->v_max        = v3x->v_max;
        v2->i_peak       = v3x->i_peak;
        v2->i_max        = v3x->i_max;
        v2->duration_ms  = v3x->duration_ms;
        v2->t_vmin_ms    = v3x->t_vmin_ms;
        v2->t_ipeak_ms   = v3x->t_ipeak_ms;
        v2->t_recover_ms = v3x->t_recover_ms;
        v2->t_catch_ms   = v3x->t_catch_ms;
        v2->r_int        = v3x->r_int;
        v2->cca_est      = v3x->cca_est;
        v2->temp_c       = v3x->temp_c;
        v2->sample_count = v3x->sample_count;
        v2->flags        = v3x->flags;
        v2->bucket_us    = (uint32_t)v3x->bucket_ms * 1000u;
        v2->pre_points   = v3x->pre_points;
        v2->points       = (v3x->points > swn) ? swn : v3x->points;
        memcpy(v2->wave, sw, (size_t)swn * sizeof(WaveformPoint));
      } else {
        if (v2s->seq == 0) continue;
        v2->seq          = v2s->seq;
        v2->uptime_ms    = v2s->uptime_ms;
        v2->epoch_s      = v2s->epoch_s;
        v2->v_rest       = v2s->v_rest;
        v2->v_min        = v2s->v_min;
        v2->i_peak       = v2s->i_peak;
        v2->duration_ms  = v2s->duration_ms;
        v2->r_int        = v2s->r_int;
        v2->cca_est      = v2s->cca_est;
        v2->temp_c       = v2s->temp_c;
        v2->sample_count = v2s->sample_count;
        v2->flags        = v2s->flags;
        v2->points       = (v2s->points > kWaveformPoints) ? kWaveformPoints : v2s->points;
        memcpy(v2->wave, v2s->wave, sizeof(v2->wave));
      }
      // ⚠️ THE SUMMARY FIELDS STAY AT THEIR ZERO/NaN DEFAULTS FOR A MIGRATED
      // RECORD, AND THE CONSOLE PRINTS THEM AS "not recorded". They were taken
      // at 3906 SPS by firmware that did not exist when these were captured, so
      // the only alternative is to derive them from the 8 ms waveform and
      // present a quantised guess in the same column as a real measurement.
      if (from < 3) {
        v2->v_max = NAN;
        // ⚠️ THE v1/v2 RECORDS PREDATE THE CURRENT-SIGN FIX, AND COPYING THEIR
        // i_peak / r_int / cca_est FORWARD PRESENTS THEM AS MEASUREMENTS. They
        // are finite and plausible, so no isfinite() guard downstream can ever
        // catch them: the board printed "Rint 87.87 mOhm, CCA est 10 A" for a
        // battery whose real figure is about 12 mOhm. i_peak latched the most
        // negative sample and discharge read positive then, so what it actually
        // measured was the peak ALTERNATOR CHARGE - which is a real reading, of
        // the other thing, and is moved to i_max where it belongs.
        v2->i_max     = v2->i_peak;
        v2->i_peak    = NAN;
        v2->i_at_vmin = NAN;
        v2->r_int     = NAN;
        v2->cca_est   = 0;
        v2->flags    |= kCflagPreSignFix;
      }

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

  nh.head = moved % kMaxCranksOnDisk;
  nh.used = moved;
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
  RingHeader l{};
  if (!readHeader(kLogFs, &l, kLogMagic)) {
    l = {kLogMagic, 0, 0};
    writeHeader(kLogFs, l);
  }

  // ⚠️ RESTORE THE CLOCK AS A FLOOR. epoch_at_boot_ was a plain RAM member, so
  // every reboot put the device back to epoch 0 - and the app's samples table
  // is PRIMARY KEY (device_id, epoch_s) with INSERT OR IGNORE, so EVERY log row
  // written before the next sync collapsed onto one another and all but the
  // first was thrown away. There is no RTC here, so the time cannot be
  // recovered exactly; what can be guaranteed is that it never goes BACKWARDS
  // and is never 0 once the board has been synced even once. The next SetTime
  // from the app corrects it to the real thing.
  openClockNs();
  if (clock_ns_open) {
    const uint32_t last = clock_prefs.getUInt(kClockKey, 0);
    if (last) {
      epoch_at_boot_ = last;
      LOG("Store: clock restored to a floor of", last,
          "- timestamps are at least this recent until the app re-syncs");
    }
    acked_seq_   = clock_prefs.getUInt("acked", 0);
    durable_seq_ = clock_prefs.getUInt("durable", 0);
    // ⚠️ IF THESE ARE LOST, NOTHING IS DELETED THAT SHOULD NOT BE. Both
    // defaulting to 0 means no waveform qualifies as durable, so the ring
    // falls back to overwriting the oldest - the behaviour it had before any
    // of this existed. Losing the watermarks costs capacity, never data.
    if (durable_seq_)
      LOG("Store: durable up to crank #", durable_seq_, ", acked to #", acked_seq_);
  }

  LOG("Store: LittleFS mounted,", (uint32_t)(LittleFS.totalBytes() / 1024), "KB total,",
      (uint32_t)(LittleFS.usedBytes() / 1024), "KB used");
  LOG("  cranks on disk", h.used, " log rows", l.used,
      " logging every", log_interval_s_, "s");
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
uint32_t StoreClass::chooseWaveformSlot(const RingHeader &h) const {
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
  (void)h;
  return slot;
}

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
uint8_t StoreClass::orderSlotsByAge(uint32_t *slots) const {
  RingHeader h{};
  if (!mounted_ || !slots || !readHeader(kCrankFs, &h, kCrankMagic)) return 0;

  uint32_t seqs[kMaxCranksOnDisk];
  uint8_t n = 0;
  CrankMeta m;
  for (uint32_t slot = 0; slot < kMaxCranksOnDisk && n < h.used + 1; ++slot) {
    if (!readSlotMeta(slot, &m) || m.seq == 0) continue;
    // Insertion sort, descending by seq.
    uint8_t i = n++;
    while (i > 0 && seqs[i - 1] < m.seq) { seqs[i] = seqs[i - 1]; slots[i] = slots[i - 1]; --i; }
    seqs[i] = m.seq; slots[i] = slot;
  }
  return n;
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
 * Which waveform slot the next crank should take.
 *
 * ⚠️ SLOT POSITION NO LONGER IMPLIES AGE, AND THAT IS THE WHOLE MECHANISM.
 * The ring used to write at head and advance, so the oldest record was always
 * the next victim - which meant a crank the phone had never seen was
 * overwritten while a crank already safely in the cloud sat beside it. Order
 * is now derived by sorting on seq (there are only twelve, at 96 bytes each),
 * which frees the slot choice to be about DURABILITY instead of position.
 *
 * In order: an empty slot, then the oldest slot whose crank is durable, then -
 * only if nothing is durable - the oldest slot of all, loudly. That last case
 * is a real loss and the log says so, but refusing the write instead would
 * discard the NEW crank to protect an older one, which is worse: the newest
 * measurement is the one that describes the battery today.
 */
uint32_t StoreClass::chooseWaveformSlot(const RingHeader &h) const {
  if (h.used < kMaxCranksOnDisk) return h.used;      // still filling

  uint32_t oldestSlot = 0, oldestSeq = 0xFFFFFFFFu;
  uint32_t durableSlot = 0, durableSeq = 0xFFFFFFFFu;
  bool haveDurable = false;

  CrankMeta m;
  for (uint32_t slot = 0; slot < kMaxCranksOnDisk; ++slot) {
    if (!readSlotMeta(slot, &m)) continue;
    if (m.seq < oldestSeq) { oldestSeq = m.seq; oldestSlot = slot; }
    if (m.seq <= durable_seq_ && m.seq < durableSeq) {
      durableSeq = m.seq; durableSlot = slot; haveDurable = true;
    }
  }

  if (haveDurable) return durableSlot;

  LOG("Store: !! overwriting crank #", oldestSeq,
      "- its waveform is NOT confirmed in the cloud (durable up to", durable_seq_,
      "). The summary is kept in the history ring.");
  return oldestSlot;
}

bool StoreClass::saveCrank(const CrankRecord &c) {
  if (!mounted_) return false;
  RingHeader h{};
  if (!readHeader(kCrankFs, &h, kCrankMagic)) return false;

  // ⚠️ THE SUMMARY GOES DOWN FIRST AND UNCONDITIONALLY. It is 96 bytes against
  // the waveform's 32 KB, it is what the history ring keeps for months, and if
  // the big write fails - a full filesystem, a bad block - the knowledge that
  // this crank happened must survive anyway.
  appendMeta(c);

  const uint32_t slot = chooseWaveformSlot(h);

  File f = LittleFS.open(kCrankFs, "r+");
  if (!f) return false;
  const size_t off = sizeof(RingHeader) + (size_t)slot * sizeof(CrankRecord);
  // Pad out to the slot if the file is still short - LittleFS will not seek
  // past EOF on a write.
  if (f.size() < off) { f.seek(f.size()); while (f.size() < off) f.write((uint8_t)0); }
  f.seek(off);
  const bool ok = f.write((const uint8_t *)&c, sizeof(c)) == sizeof(c);
  f.close();
  if (!ok) { LOG("Store: crank write FAILED - the summary is on flash, the waveform is not"); return false; }

  // head is kept moving for compatibility with anything still reading it, but
  // ordering now comes from orderSlotsByAge - see the note there.
  h.head = (slot + 1) % kMaxCranksOnDisk;
  if (h.used < kMaxCranksOnDisk) ++h.used;
  writeHeader(kCrankFs, h);
  LOG("Store: crank #", c.seq, "-> slot", slot, "(", h.used, "waveforms,",
      metaCount(), "summaries )");
  return true;
}

/* ---------------------------------------------------------------------- *
 * The history ring: summaries only.
 * ---------------------------------------------------------------------- */
bool StoreClass::appendMeta(const CrankMeta &m) {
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
  if (f.size() < off) { f.seek(f.size()); while (f.size() < off) f.write((uint8_t)0); }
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
  return ok;
}

bool StoreClass::hasWaveform(uint32_t seq) const {
  CrankMeta m;
  for (uint32_t slot = 0; slot < kMaxCranksOnDisk; ++slot)
    if (readSlotMeta(slot, &m) && m.seq == seq) return true;
  return false;
}

uint16_t StoreClass::crankCount() const {
  RingHeader h{};
  if (!mounted_ || !readHeader(kCrankFs, &h, kCrankMagic)) return 0;
  return (uint16_t)h.used;
}

bool StoreClass::loadCrank(uint8_t i, CrankRecord *out) const {
  if (!mounted_ || !out) return false;
  // ⚠️ BY seq, NOT BY HEAD. chooseWaveformSlot can now take a durable slot out
  // of the middle of the ring, so slot position stopped meaning age.
  uint32_t order[kMaxCranksOnDisk];
  const uint8_t n = orderSlotsByAge(order);
  if (i >= n) return false;
  const uint32_t slot = order[i];
  File f = LittleFS.open(kCrankFs, "r");
  if (!f) return false;
  f.seek(sizeof(RingHeader) + (size_t)slot * sizeof(CrankRecord));
  const bool ok = f.read((uint8_t *)out, sizeof(*out)) == sizeof(*out);
  f.close();
  return ok;
}

CrankRecord *StoreClass::scratch() {
  if (!scratch_) {
    scratch_ = (CrankRecord *)malloc(sizeof(CrankRecord));
    if (!scratch_)
      LOG("Store: could not allocate the", (uint32_t)(sizeof(CrankRecord) / 1024),
          "KB waveform scratch buffer - waveform reads will fail");
  }
  return scratch_;
}

bool StoreClass::loadCrankMeta(uint8_t i, CrankMeta *out) const {
  if (!mounted_ || !out) return false;
  uint32_t order[kMaxCranksOnDisk];
  const uint8_t n = orderSlotsByAge(order);
  if (i >= n) return false;
  const uint32_t slot = order[i];
  File f = LittleFS.open(kCrankFs, "r");
  if (!f) return false;
  // The scalars are the first sizeof(CrankMeta) bytes of the record, because
  // CrankRecord derives from CrankMeta and adds only the trailing array.
  f.seek(sizeof(RingHeader) + (size_t)slot * sizeof(CrankRecord));
  const bool ok = f.read((uint8_t *)out, sizeof(*out)) == (int)sizeof(*out);
  f.close();
  return ok;
}

uint32_t StoreClass::highestCrankSeq() const {
  RingHeader h{};
  if (!mounted_ || !readHeader(kCrankFs, &h, kCrankMagic)) return 0;
  uint32_t best = 0;
  CrankMeta m;                     // 96 B, not 32.9 KB - see loadCrankMeta
  for (uint8_t i = 0; i < h.used && i < kMaxCranksOnDisk; ++i)
    if (loadCrankMeta(i, &m) && m.seq > best) best = m.seq;
  return best;
}

void StoreClass::clearCranks() {
  if (!mounted_) return;
  LittleFS.remove(kCrankFs);
  writeHeader(kCrankFs, {kCrankMagic, 0, 0});
  LOG("Store: crank records on flash cleared");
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
  if (epoch_at_boot_ && clock_ns_open &&
      (millis() - last_clock_save_ms_) > 600000u) {
    last_clock_save_ms_ = millis();
    clock_prefs.putUInt(kClockKey, epochNow());
  }

  if (!mounted_ || log_interval_s_ == 0) return;
  const uint32_t now = millis();
  if (now - last_log_ms_ < (uint32_t)log_interval_s_ * 1000u) return;
  last_log_ms_ = now;

  const Aggregates a = Sampler.snapshot();
  if (!isfinite(a.volts)) return;          // nothing worth writing yet
  const float t = TempSense.readCelsius();

  LogSample s{};
  s.epoch_s = epochNow();
  s.v_mv = (uint16_t)fmaxf(0.0f, fminf(65535.0f, a.volts * 1000.0f));
  s.i_da = (int16_t)fmaxf(-32768.0f, fminf(32767.0f, a.amps * 10.0f));
  s.t_cc = isfinite(t) ? (int16_t)lroundf(t * 100.0f) : 0;
  s.soc  = 0xFFFF;                         // "not computed" - NOT zero percent

  RingHeader l{};
  if (!readHeader(kLogFs, &l, kLogMagic)) return;
  File f = LittleFS.open(kLogFs, "r+");
  if (!f) return;
  const size_t off = sizeof(RingHeader) + (size_t)l.head * sizeof(LogSample);
  if (f.size() < off) { f.seek(f.size()); while (f.size() < off) f.write((uint8_t)0); }
  f.seek(off);
  f.write((const uint8_t *)&s, sizeof(s));
  f.close();

  l.head = (l.head + 1) % kMaxLogRows;
  if (l.used < kMaxLogRows) ++l.used;
  writeHeader(kLogFs, l);
}

uint32_t StoreClass::epochNow() const { return clk::epochNow(); }

void StoreClass::setEpochAtBoot(uint32_t e) {
  // The clock module measures drift against its own estimate before adopting
  // the phone's value, so this is a sync rather than an overwrite.
  clk::syncFromPhone(e);
  (void)epoch_at_boot_;  // retained only so the old NVS floor still loads

  epoch_at_boot_ = e;
  openClockNs();
  if (clock_ns_open && e) {
    clock_prefs.putUInt(kClockKey, epochNow());
    last_clock_save_ms_ = millis();
  }
}

void StoreClass::setLogInterval(uint16_t seconds) {
  log_interval_s_ = seconds;
  LOG("Store: logging every", seconds, seconds ? "s" : "s (logging OFF)");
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

uint16_t StoreClass::readLog(uint32_t first_row, LogSample *out, uint16_t max) const {
  RingHeader l{};
  if (!mounted_ || !out || !readHeader(kLogFs, &l, kLogMagic)) return 0;
  if (first_row >= l.used) return 0;
  File f = LittleFS.open(kLogFs, "r");
  if (!f) return 0;
  uint16_t n = 0;
  // Oldest first: when the ring has wrapped, row 0 is the slot after head.
  const uint32_t oldest = (l.used == kMaxLogRows) ? l.head : 0;
  while (n < max && (first_row + n) < l.used) {
    const uint32_t slot = (oldest + first_row + n) % kMaxLogRows;
    f.seek(sizeof(RingHeader) + (size_t)slot * sizeof(LogSample));
    if (f.read((uint8_t *)&out[n], sizeof(LogSample)) != sizeof(LogSample)) break;
    ++n;
  }
  f.close();
  return n;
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
      snprintf(line, sizeof(line), "%lu,%lu,%.2f,%.1f,%.2f",
               (unsigned long)buf[i].epoch_s,
               (unsigned long)((row + i) * log_interval_s_),
               buf[i].v_mv / 1000.0f, buf[i].i_da / 10.0f, buf[i].t_cc / 100.0f);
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
  LOG("  cranks on flash", crankCount(), "of", kMaxCranksOnDisk);
  LOG("  log rows", logRows(), "of", kMaxLogRows, " every", log_interval_s_, "s");
  const uint32_t e = epochNow();
  if (e) LOG("  clock synced, epoch now", e);
  else   LOG("  clock NOT synced - log rows carry epoch 0 until the app sets it");
  LOG(kRule);
}
