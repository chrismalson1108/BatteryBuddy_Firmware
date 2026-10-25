#include "Log.h"

#include <ctype.h>
#include <stdarg.h>

Log LOG;

// ---- the sink and its capture tee (0.36.0) --------------------------------
// The capture is touched by one task only: the owner writes buf/len through
// append(); every other task reads s_owner, sees it is not theirs, and goes
// straight to Serial. s_owner is set after begin() and cleared before
// finish(), so no other task can ever reach the buffer.
static logcap::Capture        s_capture;
static volatile TaskHandle_t  s_owner = nullptr;

static inline void tee(const uint8_t *b, size_t n) {
  if (s_owner != nullptr && s_owner == xTaskGetCurrentTaskHandle()) s_capture.append(b, n);
}

size_t LogOut::write(uint8_t c) {
  tee(&c, 1);
  return Serial.write(c);
}
size_t LogOut::write(const uint8_t *buf, size_t n) {
  tee(buf, n);
  return Serial.write(buf, n);
}

LogOut g_log_out;

void Log::beginCapture(char *buf, size_t cap) {
  s_owner = nullptr;
  s_capture.begin(buf, cap);
  s_owner = xTaskGetCurrentTaskHandle();
}

size_t Log::endCapture(bool *truncated) {
  if (s_owner != xTaskGetCurrentTaskHandle()) { if (truncated) *truncated = false; return 0; }
  s_owner = nullptr;
  return s_capture.finish(truncated);
}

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
  logOut().write(reinterpret_cast<const uint8_t *>(buf), (size_t)n);
}

// Days since 1970-01-01 to a civil date (Howard Hinnant's civil_from_days), so
// Utc needs no libc time functions and formats identically on every target.
static void civilFromDays(uint32_t days, unsigned *y, unsigned *m, unsigned *d) {
  const uint32_t z = days + 719468;           // shift the epoch to 0000-03-01
  const uint32_t era = z / 146097;
  const uint32_t doe = z - era * 146097;      // [0, 146096]
  const uint32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  const uint32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  const uint32_t mp = (5 * doy + 2) / 153;
  *d = doy - (153 * mp + 2) / 5 + 1;
  *m = mp < 10 ? mp + 3 : mp - 9;
  *y = yoe + era * 400 + (*m <= 2 ? 1 : 0);
}

void Log::one(Utc u) {
  if (u.epoch == 0) { logOut().print("never"); return; }
  unsigned y, m, d;
  civilFromDays(u.epoch / 86400u, &y, &m, &d);
  const uint32_t s = u.epoch % 86400u;
  char buf[48];   // 21 used; the compiler cannot bound the fields
  snprintf(buf, sizeof(buf), "%04u-%02u-%02u %02lu:%02lu UTC", y, m, d,
           (unsigned long)(s / 3600u), (unsigned long)(s / 60u % 60u));
  logOut().print(buf);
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
  if (len_) logOut().write(reinterpret_cast<const uint8_t *>(buf_), len_);
  len_ = 0;
}
