// FsOps - the LittleFS operation Arduino's fs::FS does not offer.
//
// ⚠️ TRUNCATE IS WHAT MAKES THE 0.30 MIGRATION FIT. The old crank ring is one
// 395 KB file and its replacement is twelve 33 KB files; copying the ring
// whole needs a second 395 KB the partition does not have once the log is
// full. Moving one record out and then cutting it off the end of the old file
// (Store.cpp, migrateLegacyCranks) needs one record's worth. The VFS has
// truncate (esp_littlefs vfs_littlefs_truncate -> lfs_file_truncate), which
// releases the cut blocks without copying anything.
//
// Device: FsOps.cpp, through the VFS. Host harness: test/littlefs/shim/shim.cpp.
#pragma once
#include <stdint.h>

namespace fsops {

/** Cut (or extend) a file on the LittleFS partition. `path` as LittleFS.open() takes it. */
bool truncate(const char *path, uint32_t size);

}  // namespace fsops
