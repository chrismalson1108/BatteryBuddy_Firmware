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

// FreeRTOS's task handle, for Log's capture tee: one task here, never null.
typedef void *TaskHandle_t;
inline TaskHandle_t xTaskGetCurrentTaskHandle() { return reinterpret_cast<TaskHandle_t>(1); }

// FreeRTOS's mutex, for Store's crank-seq floor (0.46.0): one task here, so a
// take always succeeds. Counted, so the harness can see the floor writes ran
// under it and that every take was given back (shim::floorLocks()).
typedef void *SemaphoreHandle_t;
#define portMAX_DELAY 0xFFFFFFFFu
#define pdTRUE 1
SemaphoreHandle_t xSemaphoreCreateMutex();
int xSemaphoreTake(SemaphoreHandle_t m, uint32_t ticks);
int xSemaphoreGive(SemaphoreHandle_t m);

// Print: the formatting half, as Arduino's Print - lib/Log's LogOut (0.36.0)
// derives from it, so every print() ends in a write() the sink can tee.
class Print {
 public:
  virtual ~Print() {}
  virtual size_t write(uint8_t c) { return write(&c, 1); }
  virtual size_t write(const uint8_t *b, size_t n) = 0;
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

// Serial: captured into a buffer the harness reads (shim::serialText), and
// echoed to stdout only when BB_HARNESS_VERBOSE is set.
class SerialShim : public Print {
 public:
  void begin(unsigned long) {}
  void setTxBufferSize(size_t) {}
  using Print::write;
  size_t write(const uint8_t *b, size_t n) override;
};
extern SerialShim Serial;
