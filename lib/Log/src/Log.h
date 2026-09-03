// Log.h - tiny variadic Serial logger.
//
//   LOG("button -> led_state", g_led_state, "(broadcast)");  ->  button -> led_state 1 (broadcast)
//   LOG("my id", Hex(my_id));                                 ->  my id 0x3AC9F17C
//   LOG("esp_now_init failed");                               ->  esp_now_init failed
//   LOG();                                                    ->  (blank line)
//
// Pass any mix of text / numbers / bool. Each value is formatted from its own
// type (no printf format strings); items are space-separated and the line ends
// with a newline.

#pragma once
#include <Arduino.h>

// Wrap a 32-bit value to log it as zero-padded hex:  LOG("id", Hex(id))
struct Hex {
  uint32_t value;
  explicit Hex(uint32_t v) : value(v) {}
};

class Log {
 public:
  // optional convenience - forwards to Serial.begin(), with a roomier TX buffer so a burst of
  // log lines drains in the background instead of blocking the caller (a mesh task) on the UART.
  void begin(unsigned long baud = 115200) {
    Serial.setTxBufferSize(2048);   // must precede begin(); default is 256
    Serial.begin(baud);
  }

  // LOG(...) : the call operator, so the global instance reads like a function.
  // Every line is prefixed with [<millis>] so the log reads as a timeline.
  template <typename... Args>
  void operator()(const Args &...args) const {
    if (sizeof...(args) == 0) { Serial.println(); return; }   // LOG() -> blank separator line
    char ts[16];
    snprintf(ts, sizeof(ts), "[%9lu] ", (unsigned long)millis());
    Serial.print(ts);
    write(args...);
    Serial.println();
  }

 private:
  // ---- format one value, picking a sensible representation for its type ----
  static void one(bool v)      { Serial.print(v ? "true" : "false"); }
  static void one(uint8_t v)   { Serial.print((unsigned)v); }  // plain print() would treat it as a char
  static void one(int8_t v)    { Serial.print((int)v); }
  static void one(Hex h) {
    char buf[11];
    snprintf(buf, sizeof(buf), "0x%08lX", (unsigned long)h.value);
    Serial.print(buf);
  }
  template <typename T>
  static void one(const T &v)  { Serial.print(v); }

  // ---- walk the argument list, a space between items ----
  static void write() {}
  template <typename T, typename... Rest>
  static void write(const T &first, const Rest &...rest) {
    one(first);
    if (sizeof...(rest) > 0) Serial.print(' ');
    write(rest...);
  }
};

extern Log LOG;   // single shared instance (defined in Log.cpp)
