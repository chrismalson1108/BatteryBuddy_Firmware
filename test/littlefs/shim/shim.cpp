// Host implementations behind the shims - see LittleFS.h and HarnessShim.h.
// <sys/types.h> for off_t only. NOT <unistd.h>: under build.sh's
// -Dtruncate=bb_vfs_truncate, glibc's `truncate(...) __THROW __nonnull` would
// become a noexcept, nonnull declaration of the function defined below, and g++
// rejects the mismatch.
#include <sys/types.h>

#include <algorithm>
#include <cstdarg>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "Arduino.h"
#include "Clock.h"
#include "FsOps.h"
#include "HarnessShim.h"
#include "LittleFS.h"
#include "Ota.h"
#include "Preferences.h"
#include "Sampler.h"
#include "TempSense.h"
#include "esp_task_wdt.h"

namespace {

// ---- the clock, the sensors, the console ----------------------------------
uint32_t g_ms = 0;
uint32_t g_epoch = 0;
bool g_synced = false;
float g_volts = 12.6f, g_amps = -0.05f;
bool g_in_crank = false;
std::string g_serial;
uint32_t g_core_errors = 0;
uint32_t g_wdt_feeds = 0;
const bool g_verbose = getenv("BB_HARNESS_VERBOSE") != nullptr;

void serialOut(const char *s, size_t n) {
  g_serial.append(s, n);
  if (g_verbose) fwrite(s, 1, n, stdout);
  // Bounded: a long run writes megabytes of console. Keep the tail.
  if (g_serial.size() > (8u << 20)) g_serial.erase(0, g_serial.size() - (4u << 20));
}

void coreError(const char *fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  const int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n > 0) serialOut(buf, (size_t)n < sizeof(buf) ? (size_t)n : sizeof(buf) - 1);
  serialOut("\r\n", 2);
  ++g_core_errors;
}

// ---- the emulated flash ----------------------------------------------------
std::vector<uint8_t> g_flash(shim::kBlockSize * shim::kBlockCount, 0xFF);
std::vector<uint32_t> g_block_erases(shim::kBlockCount, 0);
shim::FlashStats g_stats;
uint64_t g_ops = 0;
uint64_t g_cut_at = 0;   // 0 = no cut armed
std::jmp_buf g_cut;

void maybeCut() {
  ++g_ops;
  if (g_cut_at && g_ops >= g_cut_at) {
    g_cut_at = 0;
    std::longjmp(g_cut, 1);
  }
}

int bdRead(const lfs_config *, lfs_block_t b, lfs_off_t off, void *buf, lfs_size_t n) {
  if (b >= shim::kBlockCount || off + n > shim::kBlockSize) return LFS_ERR_IO;
  memcpy(buf, &g_flash[(size_t)b * shim::kBlockSize + off], n);
  g_stats.readBytes += n;
  return 0;
}

int bdProg(const lfs_config *, lfs_block_t b, lfs_off_t off, const void *buf, lfs_size_t n) {
  if (b >= shim::kBlockCount || off + n > shim::kBlockSize) return LFS_ERR_IO;
  maybeCut();
  // NOR semantics: programming can only clear bits. A layer that programs over
  // data it did not erase gets the AND of the two, as the real part gives it.
  uint8_t *d = &g_flash[(size_t)b * shim::kBlockSize + off];
  const uint8_t *s = (const uint8_t *)buf;
  for (lfs_size_t i = 0; i < n; ++i) d[i] &= s[i];
  g_stats.progBytes += n;
  return 0;
}

int bdErase(const lfs_config *, lfs_block_t b) {
  if (b >= shim::kBlockCount) return LFS_ERR_IO;
  maybeCut();
  memset(&g_flash[(size_t)b * shim::kBlockSize], 0xFF, shim::kBlockSize);
  ++g_stats.erases;
  if (++g_block_erases[b] > g_stats.maxBlockErases) g_stats.maxBlockErases = g_block_erases[b];
  return 0;
}

int bdSync(const lfs_config *) { return 0; }

// esp_littlefs's configuration on this core (framework-arduinoespressif32
// 2.0.17, tools/sdk/esp32/.../sdkconfig.h): READ/WRITE 128, CACHE 512,
// LOOKAHEAD 128, BLOCK_CYCLES 512, OBJ_NAME_LEN 64.
lfs_config makeConfig(lfs_size_t blockCount) {
  lfs_config c{};
  c.read = bdRead;
  c.prog = bdProg;
  c.erase = bdErase;
  c.sync = bdSync;
  c.read_size = 128;
  c.prog_size = 128;
  c.block_size = shim::kBlockSize;
  c.block_count = blockCount;
  c.cache_size = 512;
  c.lookahead_size = 128;
  c.block_cycles = 512;
  c.name_max = 64;
  return c;
}
// Formatting needs the real count; MOUNTING uses 0, "read it from the
// superblock" - which is what leaves cfg->block_count at 0 on the board.
const lfs_config g_cfg_format = makeConfig(shim::kBlockCount);
const lfs_config g_cfg_mount  = makeConfig(0);

lfs_t g_lfs;
bool g_mounted = false;
uint32_t g_gen = 1;                       // bumped by every reset
std::multiset<std::string> g_open_paths;  // what esp_littlefs's fd table would hold

// ---- NVS --------------------------------------------------------------------
std::map<std::string, std::map<std::string, uint32_t>> g_nvs;
uint32_t g_nvs_writes = 0;

// ---- the floor mutex --------------------------------------------------------
int g_mutex_obj = 0;
uint32_t g_mutex_takes = 0;
int g_mutex_depth = 0;

}  // namespace

// ============================================================================
//  Arduino
// ============================================================================
SerialShim Serial;
uint32_t millis() { return g_ms; }
void delay(uint32_t ms) { g_ms += ms; }

size_t SerialShim::write(const uint8_t *b, size_t n) { serialOut((const char *)b, n); return n; }
size_t Print::print(const char *s) { return write(reinterpret_cast<const uint8_t *>(s), strlen(s)); }
size_t Print::print(char c) { return write(reinterpret_cast<const uint8_t *>(&c), 1); }
#define BB_PRINT_FMT(T, F)                                         \
  size_t Print::print(T v) {                                       \
    char b[48];                                                    \
    const int n = snprintf(b, sizeof(b), F, v);                    \
    return write(reinterpret_cast<const uint8_t *>(b), (size_t)n); \
  }
BB_PRINT_FMT(int, "%d")
BB_PRINT_FMT(unsigned, "%u")
BB_PRINT_FMT(long, "%ld")
BB_PRINT_FMT(unsigned long, "%lu")
BB_PRINT_FMT(long long, "%lld")
BB_PRINT_FMT(unsigned long long, "%llu")
BB_PRINT_FMT(double, "%.2f")
#undef BB_PRINT_FMT

void esp_task_wdt_reset() { ++g_wdt_feeds; }

// ============================================================================
//  Store's neighbours
// ============================================================================
SamplerClass Sampler;
Aggregates SamplerClass::snapshot() const {
  Aggregates a{};
  a.volts = g_volts;
  a.amps = g_amps;
  a.v_mean = g_volts;
  return a;
}
bool SamplerClass::inCrank() const { return g_in_crank; }

TempSenseClass TempSense;
float TempSenseClass::cachedCelsius() const { return 24.5f; }

bool ota::busy() { return false; }

void clk::begin() {}
uint32_t clk::epochNow() { return g_epoch; }
bool clk::synced() { return g_synced; }
void clk::saveFloor(uint32_t) {}
static bool g_rtc_phone = true;
bool clk::syncFromPhone(uint32_t e) { g_epoch = e; g_synced = true; g_rtc_phone = true; return true; }
bool clk::rtcSetByPhone() { return g_rtc_phone; }

// ============================================================================
//  Preferences
// ============================================================================
bool Preferences::begin(const char *ns, bool) { ns_ = ns; g_nvs[ns_]; return true; }
bool Preferences::isKey(const char *k) { return g_nvs[ns_].count(k) != 0; }
bool Preferences::remove(const char *k) { return g_nvs[ns_].erase(k) != 0; }
uint32_t Preferences::getUInt(const char *k, uint32_t def) {
  auto &m = g_nvs[ns_];
  auto it = m.find(k);
  return it == m.end() ? def : it->second;
}
size_t Preferences::putUInt(const char *k, uint32_t v) { g_nvs[ns_][k] = v; ++g_nvs_writes; return 4; }

void shim::eraseNvs() { g_nvs.clear(); }
uint32_t shim::nvsWrites() { return g_nvs_writes; }

// ============================================================================
//  FreeRTOS mutex
// ============================================================================
SemaphoreHandle_t xSemaphoreCreateMutex() { return &g_mutex_obj; }
int xSemaphoreTake(SemaphoreHandle_t, uint32_t) {
  // Not recursive on the board: a nested take would deadlock there, so it is a
  // harness failure here.
  if (g_mutex_depth++) { coreError("[E] floor mutex taken twice (deadlock on the board)"); }
  ++g_mutex_takes;
  return pdTRUE;
}
int xSemaphoreGive(SemaphoreHandle_t) { if (g_mutex_depth) --g_mutex_depth; return pdTRUE; }
uint32_t shim::mutexTakes() { return g_mutex_takes; }
bool shim::mutexHeld() { return g_mutex_depth != 0; }

// ============================================================================
//  LittleFS
// ============================================================================
namespace fs {

struct FileImpl {
  lfs_file_t f{};
  lfs_dir_t d{};
  bool isDir = false;
  std::string path;
  std::string name;
  bool open = false;
  bool wrote = false;
  uint32_t gen = 0;

  void doClose() {
    if (!open) return;
    open = false;
    if (gen != g_gen) return;   // abandoned by a reset: littlefs never saw a close
    if (isDir) { lfs_dir_close(&g_lfs, &d); return; }
    lfs_file_close(&g_lfs, &f);
    auto it = g_open_paths.find(path);
    if (it != g_open_paths.end()) g_open_paths.erase(it);
    if (wrote) {
      // CONFIG_LITTLEFS_USE_MTIME: esp_littlefs stamps the file on close.
      const uint32_t t = g_epoch;
      lfs_setattr(&g_lfs, path.c_str(), 't', &t, sizeof(t));
    }
  }
  ~FileImpl() { doClose(); }
};

File::operator bool() const { return p_ && p_->open && p_->gen == g_gen; }

size_t File::read(uint8_t *buf, size_t n) {
  if (!*this) return 0;
  const lfs_ssize_t r = lfs_file_read(&g_lfs, &p_->f, buf, (lfs_size_t)n);
  return r < 0 ? 0 : (size_t)r;
}

size_t File::write(const uint8_t *buf, size_t n) {
  if (!*this) return 0;
  const lfs_ssize_t r = lfs_file_write(&g_lfs, &p_->f, buf, (lfs_size_t)n);
  if (r > 0) p_->wrote = true;
  return r < 0 ? 0 : (size_t)r;
}

bool File::seek(uint32_t pos) {
  if (!*this) return false;
  return lfs_file_seek(&g_lfs, &p_->f, (lfs_soff_t)pos, LFS_SEEK_SET) >= 0;
}

size_t File::size() const {
  if (!*this) return 0;
  const lfs_soff_t s = lfs_file_size(&g_lfs, &p_->f);
  return s < 0 ? 0 : (size_t)s;
}

size_t File::position() const {
  if (!*this) return 0;
  const lfs_soff_t s = lfs_file_tell(&g_lfs, &p_->f);
  return s < 0 ? 0 : (size_t)s;
}

void File::close() {
  if (p_) p_->doClose();
  p_.reset();
}

bool File::isDirectory() const { return *this && p_->isDir; }

File File::openNextFile(const char *mode) {
  if (!isDirectory()) return File();
  lfs_info info;
  while (lfs_dir_read(&g_lfs, &p_->d, &info) > 0) {
    if (!strcmp(info.name, ".") || !strcmp(info.name, "..")) continue;
    std::string child = p_->path;
    if (child.empty() || child.back() != '/') child += '/';
    child += info.name;
    return LittleFS.open(child.c_str(), mode);
  }
  return File();
}

const char *File::name() const { return p_ ? p_->name.c_str() : ""; }
const char *File::path() const { return p_ ? p_->path.c_str() : ""; }

bool LittleFSFS::begin(bool formatOnFail) {
  if (g_mounted) return true;
  int err = lfs_mount(&g_lfs, &g_cfg_mount);
  if (err && formatOnFail) {
    lfs_format(&g_lfs, &g_cfg_format);
    err = lfs_mount(&g_lfs, &g_cfg_mount);
  }
  g_mounted = (err == 0);
  return g_mounted;
}

void LittleFSFS::end() {
  if (g_mounted) lfs_unmount(&g_lfs);
  g_mounted = false;
}

File LittleFSFS::open(const char *path, const char *mode) {
  if (!g_mounted || !path || path[0] != '/') return File();
  lfs_info info;
  const bool exists = lfs_stat(&g_lfs, path, &info) == 0;
  if (mode[0] == 'r' && !exists) {
    // arduino-esp32 2.0.17 VFSImpl::open, verbatim in substance.
    coreError("[E][vfs_api.cpp:104] open(): /littlefs%s does not exist, no permits for creation", path);
    return File();
  }
  const char *slash = strrchr(path, '/');
  const std::string base = slash ? slash + 1 : path;
  if (exists && info.type == LFS_TYPE_DIR) {
    auto d = std::make_shared<FileImpl>();
    if (lfs_dir_open(&g_lfs, &d->d, path) != 0) return File();
    d->isDir = true;
    d->path = path;
    d->name = base;
    d->open = true;
    d->gen = g_gen;
    return File(d);
  }
  int flags = 0;
  const bool plus = strchr(mode, '+') != nullptr;
  switch (mode[0]) {
    case 'r': flags = plus ? LFS_O_RDWR : LFS_O_RDONLY; break;
    case 'w': flags = (plus ? LFS_O_RDWR : LFS_O_WRONLY) | LFS_O_CREAT | LFS_O_TRUNC; break;
    case 'a': flags = (plus ? LFS_O_RDWR : LFS_O_WRONLY) | LFS_O_CREAT | LFS_O_APPEND; break;
    default: return File();
  }
  auto p = std::make_shared<FileImpl>();
  if (lfs_file_open(&g_lfs, &p->f, path, flags) != 0) return File();
  p->path = path;
  p->name = base;
  p->open = true;
  p->gen = g_gen;
  g_open_paths.insert(path);
  return File(p);
}

bool LittleFSFS::exists(const char *path) {
  lfs_info info;
  return g_mounted && lfs_stat(&g_lfs, path, &info) == 0;
}

bool LittleFSFS::remove(const char *path) {
  if (!g_mounted) return false;
  if (g_open_paths.count(path)) {
    coreError("[E][esp_littlefs.c] Failed to unlink path \"%s\". Has open FD.", path);
    return false;
  }
  return lfs_remove(&g_lfs, path) == 0;
}

bool LittleFSFS::rename(const char *from, const char *to) {
  if (!g_mounted) return false;
  if (g_open_paths.count(from) || g_open_paths.count(to)) {
    coreError("[E][esp_littlefs.c] Cannot rename; src \"%s\" or dst \"%s\" is open.", from, to);
    return false;
  }
  return lfs_rename(&g_lfs, from, to) == 0;
}

bool LittleFSFS::mkdir(const char *path) { return g_mounted && lfs_mkdir(&g_lfs, path) == 0; }
bool LittleFSFS::rmdir(const char *path) { return g_mounted && lfs_remove(&g_lfs, path) == 0; }
size_t LittleFSFS::totalBytes() { return (size_t)shim::kBlockSize * shim::kBlockCount; }
size_t LittleFSFS::usedBytes() {
  if (!g_mounted) return 0;
  const lfs_ssize_t n = lfs_fs_size(&g_lfs);
  return n < 0 ? 0 : (size_t)n * shim::kBlockSize;
}

}  // namespace fs

fs::LittleFSFS LittleFS;

// The board's fsops::truncate goes through the VFS (vfs_littlefs_truncate):
// open, lfs_file_truncate, close.
bool fsops::truncate(const char *path, uint32_t size) {
  if (!g_mounted) return false;
  lfs_file_t f;
  if (lfs_file_open(&g_lfs, &f, path, LFS_O_RDWR) != 0) return false;
  const int err = lfs_file_truncate(&g_lfs, &f, size);
  const int cerr = lfs_file_close(&g_lfs, &f);
  return err == 0 && cerr == 0;
}

// POSIX truncate() on a "/littlefs/..." path, as the board's VFS routes it.
// build.sh compiles everything with -Dtruncate=bb_vfs_truncate, so code that
// calls ::truncate directly - not only through fsops - reaches the emulated
// flash here instead of the host's own disk.
extern "C" int bb_vfs_truncate(const char *path, off_t len) {
  static const char kMount[] = "/littlefs";
  if (!path || strncmp(path, kMount, sizeof(kMount) - 1) != 0) return -1;
  return fsops::truncate(path + sizeof(kMount) - 1, (uint32_t)len) ? 0 : -1;
}

// ============================================================================
//  The harness's control panel
// ============================================================================
namespace shim {

void eraseFlash() {
  std::fill(g_flash.begin(), g_flash.end(), 0xFF);
  g_mounted = false;
  ++g_gen;
  g_open_paths.clear();
}

void formatFlash() {
  eraseFlash();
  lfs_format(&g_lfs, &g_cfg_format);
}

void reboot() {
  // Nothing is unmounted or closed: a reset does not get to.
  memset(&g_lfs, 0, sizeof(g_lfs));
  g_mounted = false;
  ++g_gen;
  g_open_paths.clear();
  g_in_crank = false;
}

void advanceMs(uint32_t ms) { g_ms += ms; }
void setEpoch(uint32_t e) { g_epoch = e; }
void setSynced(bool s) { g_synced = s; }
void setRtcSetByPhone(bool p) { g_rtc_phone = p; }
void setSampler(float v, float a) { g_volts = v; g_amps = a; }
void setInCrank(bool c) { g_in_crank = c; }
const std::string &serialText() { return g_serial; }
void serialClear() { g_serial.clear(); }
uint32_t coreErrors() { return g_core_errors; }
uint32_t wdtFeeds() { return g_wdt_feeds; }
FlashStats stats() { return g_stats; }
void resetStats() { g_stats = FlashStats{}; g_ops = 0; std::fill(g_block_erases.begin(), g_block_erases.end(), 0); }

uint32_t freeBlocks() {
  if (!g_mounted) return 0;
  const lfs_ssize_t used = lfs_fs_size(&g_lfs);
  return used < 0 ? 0 : kBlockCount - (uint32_t)used;
}

std::jmp_buf &cutPoint() { return g_cut; }
void armCut(uint64_t afterOps) { g_cut_at = g_ops + afterOps; }
void disarmCut() { g_cut_at = 0; }
uint64_t flashOps() { return g_ops; }

std::vector<uint8_t> image() { return g_flash; }
void setImage(const std::vector<uint8_t> &img) { g_flash = img; reboot(); }

lfs_t *lfs() { return &g_lfs; }

bool writeWholeFile(const char *path, const void *data, size_t n) {
  lfs_file_t f;
  if (lfs_file_open(&g_lfs, &f, path, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC) != 0) return false;
  const lfs_ssize_t w = lfs_file_write(&g_lfs, &f, data, (lfs_size_t)n);
  return lfs_file_close(&g_lfs, &f) == 0 && w == (lfs_ssize_t)n;
}

}  // namespace shim
