// FsOps - see FsOps.h.

#include "FsOps.h"

#include <stdio.h>
#include <sys/types.h>
#include <unistd.h>

namespace fsops {

bool truncate(const char *path, uint32_t size) {
  // LittleFS.begin()'s default base path; Store mounts with the default.
  char full[64];
  const int n = snprintf(full, sizeof(full), "/littlefs%s", path);
  if (n <= 0 || (size_t)n >= sizeof(full)) return false;
  return ::truncate(full, (off_t)size) == 0;
}

}  // namespace fsops
