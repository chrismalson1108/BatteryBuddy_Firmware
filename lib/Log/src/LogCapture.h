// LogCapture.h - the buffer half of LOG's capture tee (0.36.0), Arduino-free
// so the host can pin it (test/remoteconsole_vectors.cpp).
//
// LOG.beginCapture(buf, cap) makes every byte the CALLING task sends through
// LOG / LOG.field / LOG.section / LogBlock land here as well as on Serial -
// byte for byte, stamps and CRLFs included. Serial is not changed and not
// slowed: the tee is a memcpy. It exists for the remote console: a command
// typed in the app runs Console's own dispatch, and the app gets the text a
// serial terminal would have shown.
//
// ⚠️ A CAPTURE IS BOUNDED AND SAYS SO WHEN IT IS CUT. Past `cap`, the text is
// cut and kTruncMarker is put at the end, room for it taken back from the text,
// so the app never shows a cut table as if it were whole. Output that fits is
// never touched: the marker's room is reserved only once the text overflows.
// The bulk exports (`log csv`, `crank csv`, `crank dump`) are tens of KB and
// are refused before they run (RemoteConsole.h); this is the net for anything
// else that grows.
//
//   g++ -std=gnu++11 -fsyntax-only -x c++ - <<< '#include "lib/Log/src/LogCapture.h"'

#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace logcap {

constexpr char   kTruncMarker[]  = "\r\n...[output truncated -- use serial for bulk exports]\r\n";
constexpr size_t kTruncMarkerLen = sizeof(kTruncMarker) - 1;

class Capture {
 public:
  /** Start capturing into buf (cap bytes, not NUL-terminated). */
  void begin(char *buf, size_t cap) {
    buf_ = buf; cap_ = buf ? cap : 0; len_ = 0; truncated_ = false;
  }
  bool active() const { return buf_ != nullptr; }

  void append(const uint8_t *p, size_t n) {
    if (!buf_ || truncated_ || n == 0) return;
    if (n <= cap_ - len_) { memcpy(buf_ + len_, p, n); len_ += n; return; }
    // It does not fit: keep what fits UNDER the marker, then stop for good.
    truncated_ = true;
    const size_t limit = cap_ > kTruncMarkerLen ? cap_ - kTruncMarkerLen : 0;
    if (len_ < limit) {
      const size_t k = (n < limit - len_) ? n : limit - len_;
      memcpy(buf_ + len_, p, k);
      len_ += k;
    } else {
      len_ = limit;   // backs off over text already kept, to make the marker's room
    }
  }

  /** Stop, append the marker if the text was cut, and return the length. */
  size_t finish(bool *truncated) {
    if (truncated_ && buf_ && cap_ >= kTruncMarkerLen) {
      memcpy(buf_ + len_, kTruncMarker, kTruncMarkerLen);
      len_ += kTruncMarkerLen;
    }
    if (truncated) *truncated = truncated_;
    const size_t n = len_;
    buf_ = nullptr; cap_ = 0; len_ = 0; truncated_ = false;
    return n;
  }

 private:
  char  *buf_       = nullptr;
  size_t cap_       = 0;
  size_t len_       = 0;
  bool   truncated_ = false;
};

}  // namespace logcap
