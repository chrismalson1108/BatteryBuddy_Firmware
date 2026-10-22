// Host stand-in for lib/Log, for the SocStore harness: every LOG line is
// appended to harnessLog() so the harness can assert what the board printed.
#pragma once
#include <Arduino.h>
#include <sstream>
#include <string>

struct Hex { uint32_t value; explicit Hex(uint32_t v) : value(v) {} };
struct Utc { uint32_t epoch; explicit Utc(uint32_t e) : epoch(e) {} };
inline std::ostream &operator<<(std::ostream &o, Hex h) { return o << h.value; }
inline std::ostream &operator<<(std::ostream &o, Utc u) { return o << "utc:" << u.epoch; }

std::string &harnessLog();

struct HarnessLog {
  template <class... A> void operator()(const A &...a) {
    std::ostringstream s;
    using swallow = int[];
    (void)swallow{0, ((s << a << ' '), 0)...};
    harnessLog() += s.str() + "\n";
  }
  template <class... A> void field(const A &...a) { (*this)(a...); }
  void section(const char *) {}
};
extern HarnessLog LOG;
