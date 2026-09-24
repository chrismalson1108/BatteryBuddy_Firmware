// Store - crank records and the slow log on LittleFS (see Store.h).

#include "Store.h"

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

// Ring bounds. A log that can grow without limit fills the partition and then
// fails silently at the worst possible moment, so both files wrap.
constexpr uint32_t kMaxLogRows      = 20000;     // 240 KB, ~14 days at 1/min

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
constexpr uint32_t kLogMagic   = 0x42424c4f47;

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
    h = {kCrankMagic, 0, 0};
    writeHeader(kCrankFs, h);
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

bool StoreClass::saveCrank(const CrankRecord &c) {
  if (!mounted_) return false;
  RingHeader h{};
  if (!readHeader(kCrankFs, &h, kCrankMagic)) return false;

  File f = LittleFS.open(kCrankFs, "r+");
  if (!f) return false;
  const size_t off = sizeof(RingHeader) + (size_t)h.head * sizeof(CrankRecord);
  // Pad out to the slot if the file is still short - LittleFS will not seek
  // past EOF on a write.
  if (f.size() < off) { f.seek(f.size()); while (f.size() < off) f.write((uint8_t)0); }
  f.seek(off);
  const bool ok = f.write((const uint8_t *)&c, sizeof(c)) == sizeof(c);
  f.close();
  if (!ok) { LOG("Store: crank write FAILED - the record is only in RAM"); return false; }

  h.head = (h.head + 1) % kMaxCranksOnDisk;
  if (h.used < kMaxCranksOnDisk) ++h.used;
  writeHeader(kCrankFs, h);
  LOG("Store: crank #", c.seq, "saved to flash (", h.used, "on disk )");
  return true;
}

uint16_t StoreClass::crankCount() const {
  RingHeader h{};
  if (!mounted_ || !readHeader(kCrankFs, &h, kCrankMagic)) return 0;
  return (uint16_t)h.used;
}

bool StoreClass::loadCrank(uint8_t i, CrankRecord *out) const {
  RingHeader h{};
  if (!mounted_ || !out || !readHeader(kCrankFs, &h, kCrankMagic)) return false;
  if (i >= h.used) return false;
  const uint32_t slot = (h.head + kMaxCranksOnDisk - 1 - i) % kMaxCranksOnDisk;
  File f = LittleFS.open(kCrankFs, "r");
  if (!f) return false;
  f.seek(sizeof(RingHeader) + (size_t)slot * sizeof(CrankRecord));
  const bool ok = f.read((uint8_t *)out, sizeof(*out)) == sizeof(*out);
  f.close();
  return ok;
}

uint32_t StoreClass::highestCrankSeq() const {
  RingHeader h{};
  if (!mounted_ || !readHeader(kCrankFs, &h, kCrankMagic)) return 0;
  uint32_t best = 0;
  CrankRecord c;
  for (uint8_t i = 0; i < h.used && i < kMaxCranksOnDisk; ++i)
    if (loadCrank(i, &c) && c.seq > best) best = c.seq;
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

void StoreClass::setEpochAtBoot(uint32_t e) {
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
