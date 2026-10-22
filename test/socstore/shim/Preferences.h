// Host stand-in for Preferences (NVS), for the SocStore harness. Each key is
// written atomically, as NVS writes are; the store lives in a file so it
// survives the harness's reboots (one process per boot), and a power cut can be
// injected straight after any single write (see rin_harness.cpp).
#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string>

class Preferences {
 public:
  bool begin(const char *ns, bool readOnly = false);
  void end() {}
  bool clear();
  bool remove(const char *key);
  bool isKey(const char *key);
  uint32_t getUInt(const char *key, uint32_t def = 0);
  size_t putUInt(const char *key, uint32_t v);
  float getFloat(const char *key, float def = NAN);
  size_t putFloat(const char *key, float v);
  double getDouble(const char *key, double def = NAN);
  size_t putDouble(const char *key, double v);
  uint8_t getUChar(const char *key, uint8_t def = 0);
  size_t putUChar(const char *key, uint8_t v);
  size_t getBytes(const char *key, void *buf, size_t maxLen);
  size_t putBytes(const char *key, const void *buf, size_t len);

 private:
  std::string ns_;
};
