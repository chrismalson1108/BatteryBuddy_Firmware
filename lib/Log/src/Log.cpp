#include "Log.h"

#include <stdarg.h>

Log LOG;

void LogBlock::line(const char *fmt, ...) {
  char *const  p    = buf_ + len_;
  const size_t room = sizeof(buf_) - len_;

  // The same bytes LOG() sends: the stamp, the text, then println()'s CRLF.
  const int s = snprintf(p, room, "[%9lu] ", (unsigned long)millis());
  if (s < 0 || (size_t)s + 3 > room) return;   // no room even for the stamp
  size_t used = (size_t)s;

  va_list ap;
  va_start(ap, fmt);
  // Two bytes held back for the CRLF; vsnprintf's NUL lands where '\r' goes.
  const int n = vsnprintf(p + used, room - used - 2, fmt, ap);
  va_end(ap);
  // n is the length the text WANTED. If that did not fit, forget the line:
  // len_ is not advanced, so the partial bytes are overwritten by the next one.
  if (n < 0 || used + (size_t)n + 2 >= room) return;

  used += (size_t)n;
  p[used++] = '\r';
  p[used++] = '\n';
  len_ += used;
}

void LogBlock::print() {
  if (len_) Serial.write(reinterpret_cast<const uint8_t *>(buf_), len_);
  len_ = 0;
}
