// Host stand-in for arduino-esp32 2.0.17's LittleFS / fs::File, running the
// REAL littlefs (test/third_party/littlefs, v2.9.1 - the version the board's
// core bundles) on an emulated 896 KB flash. Part of the storage harness.
//
// What it reproduces from the board, because each one changes what Store sees:
//  - open("r"/"r+") of a missing file logs the core's "[E][vfs_api.cpp] ...
//    does not exist" line and returns an invalid File (VFSImpl::open);
//  - remove() and rename() REFUSE when a path involved is open (esp_littlefs
//    vfs_littlefs_unlink/rename check esp_littlefs_get_fd_by_name);
//  - every close of a written file also sets the mtime attribute
//    (CONFIG_LITTLEFS_USE_MTIME=1), an extra metadata commit;
//  - the mount config has block_count = 0, as esp_littlefs's does, so
//    littlefs v2.9.1's "No more free space" message divides by zero exactly
//    as lfs.c:689 does on the board. Running out of space CRASHES the harness.
#pragma once
#include <memory>
#include "Arduino.h"

namespace fs {

struct FileImpl;

class File {
 public:
  File() = default;
  explicit File(std::shared_ptr<FileImpl> p) : p_(std::move(p)) {}
  operator bool() const;   // non-explicit, as Arduino's is
  size_t read(uint8_t *buf, size_t n);
  size_t write(const uint8_t *buf, size_t n);
  size_t write(uint8_t b) { return write(&b, 1); }
  bool seek(uint32_t pos);
  size_t size() const;
  size_t position() const;
  void close();
  // Directories, as arduino-esp32 2.0.x has them: open("/dir") gives a File
  // that isDirectory(); openNextFile() opens each entry in turn; name() is the
  // entry's own name (2.0.x: the basename, not the path).
  bool isDirectory() const;
  File openNextFile(const char *mode = "r");
  const char *name() const;
  const char *path() const;

 private:
  std::shared_ptr<FileImpl> p_;
};

class LittleFSFS {
 public:
  bool begin(bool formatOnFail = false);
  void end();
  File open(const char *path, const char *mode = "r");
  bool exists(const char *path);
  bool remove(const char *path);
  bool rename(const char *from, const char *to);
  bool mkdir(const char *path);
  bool rmdir(const char *path);
  size_t totalBytes();
  size_t usedBytes();
};

}  // namespace fs

using fs::File;
extern fs::LittleFSFS LittleFS;
