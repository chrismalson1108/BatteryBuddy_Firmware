#include "Log.h"

#include <ctype.h>
#include <stdarg.h>
#include <time.h>

Log LOG;

void Log::section(const char *title) const {
  // A blank line, then "[  stamp] == TITLE ====...", ending in column 76 so it
  // fits an 80-column terminal. Built whole and sent as ONE write, like a
  // LogBlock, so the sampler or a BLE callback cannot split the rule.
  constexpr int kEnd = 2 + 76;   // the leading CRLF, then 76 columns
  char buf[96];
  int n = snprintf(buf, sizeof(buf), "\r\n[%9lu] == ", (unsigned long)millis());
  if (n < 0) return;
  for (const char *t = title; *t && n < kEnd - 2; ++t) buf[n++] = (char)toupper((unsigned char)*t);
  buf[n++] = ' ';
  while (n < kEnd) buf[n++] = '=';
  buf[n++] = '\r';
  buf[n++] = '\n';
  Serial.write(reinterpret_cast<const uint8_t *>(buf), (size_t)n);
}

void Log::one(Utc u) {
  if (u.epoch == 0) { Serial.print("never"); return; }
  const time_t t = (time_t)u.epoch;
  struct tm tm;
  gmtime_r(&t, &tm);
  char buf[64];   // 21 used; the compiler cannot bound struct tm's fields
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d UTC",
           tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min);
  Serial.print(buf);
}

void LogBlock::append(bool stamped, const char *fmt, va_list ap) {
  char *const  p    = buf_ + len_;
  const size_t room = sizeof(buf_) - len_;

  // The same bytes LOG() sends: the stamp, the text, then println()'s CRLF.
  size_t used = 0;
  if (stamped) {
    const int s = snprintf(p, room, "[%9lu] ", (unsigned long)millis());
    if (s < 0 || (size_t)s + 3 > room) return;   // no room even for the stamp
    used = (size_t)s;
  } else if (room < 3) {
    return;
  }

  // Two bytes held back for the CRLF; vsnprintf's NUL lands where '\r' goes.
  const int n = vsnprintf(p + used, room - used - 2, fmt, ap);
  // n is the length the text WANTED. If that did not fit, forget the line:
  // len_ is not advanced, so the partial bytes are overwritten by the next one.
  if (n < 0 || used + (size_t)n + 2 >= room) return;

  used += (size_t)n;
  p[used++] = '\r';
  p[used++] = '\n';
  len_ += used;
}

void LogBlock::line(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  append(true, fmt, ap);
  va_end(ap);
}

void LogBlock::text(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  append(false, fmt, ap);
  va_end(ap);
}

void LogBlock::print() {
  if (len_) Serial.write(reinterpret_cast<const uint8_t *>(buf_), len_);
  len_ = 0;
}
