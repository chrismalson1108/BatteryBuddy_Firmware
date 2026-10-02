// Host stand-in for <Arduino.h> - only what Store.cpp and lib/Log use.
// Part of the LittleFS storage harness (test/littlefs/store_harness.cpp).
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#define IRAM_ATTR

uint32_t millis();            // the harness's clock: shim::advanceMs()
void delay(uint32_t ms);      // advances that clock; never sleeps

// Serial: captured into a buffer the harness reads (shim::serialText), and
// echoed to stdout only when BB_HARNESS_VERBOSE is set.
class SerialShim {
 public:
  void begin(unsigned long) {}
  void setTxBufferSize(size_t) {}
  size_t write(const uint8_t *b, size_t n);
  size_t print(const char *s);
  size_t print(char c);
  size_t print(int v);
  size_t print(unsigned v);
  size_t print(long v);
  size_t print(unsigned long v);
  size_t print(long long v);
  size_t print(unsigned long long v);
  size_t print(double v);     // two decimals, as Arduino's Print does
  size_t println() { return print("\r\n"); }
};
extern SerialShim Serial;
