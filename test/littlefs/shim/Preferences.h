// Host stand-in for Preferences (NVS): an in-memory map that survives the
// harness's simulated reboots, as NVS survives the board's.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

class Preferences {
 public:
  bool begin(const char *ns, bool readOnly = false);
  void end() {}
  bool isKey(const char *key);
  bool remove(const char *key);
  uint32_t getUInt(const char *key, uint32_t def = 0);
  size_t putUInt(const char *key, uint32_t v);

 private:
  std::string ns_;
};
