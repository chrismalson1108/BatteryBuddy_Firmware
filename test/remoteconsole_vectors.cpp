// The remote console (0.36.0): LOG's capture tee, the console-only refusals,
// CHR_CONSOLE_OUT's frames, and the Arduino-bound wiring pinned as source text.
//
//   c++ -std=c++17 -O1 -Wall -Wextra -o /tmp/rcv test/remoteconsole_vectors.cpp && /tmp/rcv
//   (run from the repository root: it reads src/, lib/Ble/src/ and lib/Log/src/)
//
// ⚠️ THE DENYLIST IS CHECKED AGAINST CONSOLE'S OWN TOKENIZER, NOT AGAINST A
// FEW SPELLINGS. dispatch() splits at the first space and skips the spaces
// after it, so "zero  force" and "zero force " ARE a forced zero at the serial
// prompt. wouldRun() below is a copy of that parse for the two console-only
// commands, and every line over a small alphabet that it would run must be
// refused by rcon::check. If Console's parse changes, change wouldRun with it.

#include "../lib/Log/src/LogCapture.h"
#include "../lib/Ble/src/RemoteConsole.h"
#include "../lib/Ble/src/Opcodes.h"
#include <cctype>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <strings.h>
#include <vector>

static int fails = 0;
static void yes(const char* what, bool ok) {
  if (!ok) fails++;
  std::printf("%-96s %s\n", what, ok ? "ok" : "FAIL");
}
static std::string readAll(const char* path) {
  std::ifstream f(path, std::ios::binary);
  std::stringstream ss; ss << f.rdbuf();
  return ss.str();
}
static bool has(const std::string& s, const char* n) { return s.find(n) != std::string::npos; }
static size_t count(const std::string& s, const char* n) {
  size_t c = 0;
  for (size_t at = s.find(n); at != std::string::npos; at = s.find(n, at + 1)) ++c;
  return c;
}
static bool before(const std::string& s, const char* a, const char* b) {
  const size_t i = s.find(a), j = s.find(b);
  return i != std::string::npos && j != std::string::npos && i < j;
}
static std::string between(const std::string& s, const char* from, const char* to) {
  const size_t a = s.find(from);
  if (a == std::string::npos) return std::string();
  const size_t b = s.find(to, a + std::strlen(from));
  return b == std::string::npos ? std::string() : s.substr(a, b - a);
}
// The body of a function, from its signature line to the matching brace.
static std::string functionBody(const std::string& s, const char* sig) {
  const size_t a = s.find(sig);
  if (a == std::string::npos) return std::string();
  size_t i = s.find('{', a), depth = 0;
  for (; i < s.size(); ++i) {
    if (s[i] == '{') ++depth;
    else if (s[i] == '}' && --depth == 0) return s.substr(a, i - a + 1);
  }
  return std::string();
}
// Code without // comments (good enough for these files: no "//" inside a string we test).
static std::string codeOnly(const std::string& s) {
  std::string o; o.reserve(s.size());
  for (size_t i = 0; i < s.size(); ++i) {
    if (s[i] == '/' && i + 1 < s.size() && s[i + 1] == '/') { while (i < s.size() && s[i] != '\n') ++i; }
    if (i < s.size()) o += s[i];
  }
  return o;
}
// Every LOG(...) statement in s with its string literals removed - what it PASSES, not what it says.
static std::vector<std::string> logArgs(const std::string& s) {
  std::vector<std::string> out;
  for (size_t at = s.find("LOG("); at != std::string::npos; at = s.find("LOG(", at + 1)) {
    const size_t end = s.find(");", at);
    std::string a, call = s.substr(at, end - at);
    bool inStr = false;
    for (size_t i = 0; i < call.size(); ++i) {
      if (call[i] == '"' && (i == 0 || call[i - 1] != '\\')) { inStr = !inStr; continue; }
      if (!inStr) a += call[i];
    }
    out.push_back(a);
  }
  return out;
}
static bool anyLogPasses(const std::string& s, const char* ident) {
  for (const std::string& a : logArgs(s)) {
    for (size_t at = a.find(ident); at != std::string::npos; at = a.find(ident, at + 1)) {
      const char after = at + std::strlen(ident) < a.size() ? a[at + std::strlen(ident)] : ' ';
      const char prev  = at ? a[at - 1] : ' ';
      const bool word  = !(std::isalnum((unsigned char)after) || after == '_') && !(std::isalnum((unsigned char)prev) || prev == '_');
      if (word) return true;
    }
  }
  return false;
}
static rcon::Verdict chk(const std::string& line) {
  return rcon::check(reinterpret_cast<const uint8_t*>(line.data()), line.size());
}

// Console::dispatch's parse, for `crash erase`, `zero force` and (0.47.0) `park adcduty` only.
static bool wouldRunConsoleOnly(const std::string& in) {
  std::vector<char> b(in.begin(), in.end()); b.push_back('\0');
  char* line = b.data();
  char* arg = std::strchr(line, ' ');
  if (arg) { *arg = '\0'; ++arg; while (*arg == ' ') ++arg; }
  if (strcasecmp(line, "crash") == 0) return arg && strcasecmp(arg, "erase") == 0;
  // parkstore::console: "<sub> [value]" split at the first space; adcduty runs with on|off.
  if (strcasecmp(line, "park") == 0) {
    if (!arg) return false;
    char* v = std::strchr(arg, ' ');
    if (v) { *v = '\0'; ++v; while (*v == ' ') ++v; }
    return strcasecmp(arg, "adcduty") == 0 && v && (strcasecmp(v, "on") == 0 || strcasecmp(v, "off") == 0);
  }
  if (strcasecmp(line, "zero") == 0) {
    char* nv = arg ? std::strchr(arg, ' ') : nullptr;
    if (nv) { *nv = '\0'; ++nv; while (*nv == ' ') ++nv; }
    if (arg && strcasecmp(arg, "measure") == 0) return false;
    const bool force = arg && strcasecmp(arg, "force") == 0;
    if ((arg && *arg && !force) || (nv && *nv)) return false;   // usage
    return force;
  }
  return false;
}

int main() {
  std::puts("-- LogCapture: the tee's buffer -------------------------------------------");
  {
    char buf[64];
    logcap::Capture c;
    yes("inactive before begin", !c.active());
    c.begin(buf, sizeof buf);
    yes("active after begin", c.active());
    const char* a = "[      100] hello\r\n";
    c.append(reinterpret_cast<const uint8_t*>(a), std::strlen(a));
    bool t = true;
    const size_t n = c.finish(&t);
    yes("output that fits is returned whole, unmarked", n == std::strlen(a) && !t && std::memcmp(buf, a, n) == 0);
    yes("inactive after finish", !c.active());

    // exactly cap: still not truncated (the marker's room is taken only on overflow)
    char ex[logcap::kTruncMarkerLen + 20];
    std::string full(sizeof ex, 'x');
    c.begin(ex, sizeof ex);
    c.append(reinterpret_cast<const uint8_t*>(full.data()), full.size());
    yes("output of exactly cap bytes is whole and unmarked", c.finish(&t) == sizeof ex && !t);

    // overflow in one append
    char big[200];
    std::string lots(500, 'y');
    c.begin(big, sizeof big);
    c.append(reinterpret_cast<const uint8_t*>(lots.data()), lots.size());
    const size_t m = c.finish(&t);
    yes("an overflow is cut to exactly cap, and flagged", m == sizeof big && t);
    yes("...ending in the marker",
        std::memcmp(big + m - logcap::kTruncMarkerLen, logcap::kTruncMarker, logcap::kTruncMarkerLen) == 0);
    yes("...after the kept text", big[0] == 'y' && big[m - logcap::kTruncMarkerLen - 1] == 'y');

    // overflow across appends: text already kept past the marker's room is backed off
    c.begin(big, sizeof big);
    std::string almost(sizeof big - 2, 'z');
    c.append(reinterpret_cast<const uint8_t*>(almost.data()), almost.size());
    c.append(reinterpret_cast<const uint8_t*>("abcdef"), 6);
    c.append(reinterpret_cast<const uint8_t*>("more"), 4);   // ignored once cut
    const size_t m2 = c.finish(&t);
    yes("a cut across appends still ends exactly at cap in the marker",
        m2 == sizeof big && t
        && std::memcmp(big + m2 - logcap::kTruncMarkerLen, logcap::kTruncMarker, logcap::kTruncMarkerLen) == 0);

    yes("the marker says why", std::strcmp(logcap::kTruncMarker,
        "\r\n...[output truncated -- use serial for bulk exports]\r\n") == 0);
    c.begin(big, sizeof big);
    yes("an empty capture is length 0", c.finish(&t) == 0 && !t);
    c.append(reinterpret_cast<const uint8_t*>("x"), 1);
    yes("append with no capture begun writes nothing", c.finish(&t) == 0);
  }

  std::puts("\n-- rcon::check: the denylist ---------------------------------------------");
  {
    yes("kConsoleOnly is exactly { crash erase, zero force, park adcduty }",
        sizeof(rcon::kConsoleOnly) / sizeof(rcon::kConsoleOnly[0]) == 3
        && std::strcmp(rcon::kConsoleOnly[0], "crash erase") == 0 && std::strcmp(rcon::kConsoleOnly[1], "zero force") == 0
        && std::strcmp(rcon::kConsoleOnly[2], "park adcduty") == 0);
    yes("kSerialOnlyExports is { log csv, crank csv, crank dump }",
        sizeof(rcon::kSerialOnlyExports) / sizeof(rcon::kSerialOnlyExports[0]) == 3
        && std::strcmp(rcon::kSerialOnlyExports[0], "log csv") == 0
        && std::strcmp(rcon::kSerialOnlyExports[1], "crank csv") == 0
        && std::strcmp(rcon::kSerialOnlyExports[2], "crank dump") == 0);
    const char* refused[] = { "crash erase", "CRASH ERASE", "Crash Erase", "  crash   erase  ", "crash erase now",
                              "zero force", "ZERO FORCE", "zero  force", "zero force ", " zero force", "zero force 2",
                              "park adcduty on", "PARK ADCDUTY ON", "park  adcduty off", "park adcduty" };
    for (const char* l : refused) {
      char what[96]; std::snprintf(what, sizeof what, "'%s' -> ConsoleOnly", l);
      yes(what, chk(l) == rcon::Verdict::ConsoleOnly);
    }
    const char* serial[] = { "log csv", "LOG CSV", "log csv 100", "crank csv", "crank dump", "crank dump 0", "crank  dump 3" };
    for (const char* l : serial) {
      char what[96]; std::snprintf(what, sizeof what, "'%s' -> SerialOnly", l);
      yes(what, chk(l) == rcon::Verdict::SerialOnly);
    }
    const char* run[] = { "help", "?", "cal", "cal volts 12.6", "zero", "zero measure", "zero measure 2048", "crash",
                          "crash erasee", "zero forced", "zeroforce", "log", "log every 60", "crank", "crank list",
                          "crank clear", "temp conf", "wifi psk hunter22", "sampler stop", "ble",
                          "crank floor", "crank floor 11", "CRANK  FLOOR 11",
                          "park", "park light 3", "park silent off", "park silent 7", "park decline 5", "park reset",
                          "park adcdutyx on" };
    for (const char* l : run) {
      char what[96]; std::snprintf(what, sizeof what, "'%s' -> Run", l);
      yes(what, chk(l) == rcon::Verdict::Run);
    }
    yes("'' and '   ' -> Empty", chk("") == rcon::Verdict::Empty && chk("   ") == rcon::Verdict::Empty);
    yes("'help\\n' -> NotPrintable (no CR/LF)", chk("help\n") == rcon::Verdict::NotPrintable);
    yes("'zero\\0force' -> NotPrintable (a NUL cannot shorten what runs)",
        chk(std::string("zero\0force", 10)) == rcon::Verdict::NotPrintable);
    yes("'crash\\terase' -> NotPrintable", chk("crash\terase") == rcon::Verdict::NotPrintable);
    yes("a byte above 0x7e -> NotPrintable", chk("cal \x80") == rcon::Verdict::NotPrintable);
    yes("127 bytes run; 128 are TooLong (never cut)",
        chk(std::string(127, 'a')) == rcon::Verdict::Run && chk(std::string(128, 'a')) == rcon::Verdict::TooLong);
    yes("startsWithWords: tabs separate words too", rcon::startsWithWords("zero\t force", 11, "zero force"));
  }

  std::puts("\n-- the denylist against Console's own parse (exhaustive, 5 tokens) -------");
  {
    const char* tok[] = { "zero", "ZERO", "force", "Force", "crash", "erase", "ERASE", "x", " ", "  ",
                          "park", "adcduty", "ADCDUTY", "on", "off" };
    const int T = sizeof tok / sizeof tok[0];
    size_t lines = 0, wouldRun = 0, leaked = 0;
    std::string firstLeak;
    for (int len = 1; len <= 5; ++len) {
      std::vector<int> ix(len, 0);
      while (true) {
        std::string l;
        for (int k = 0; k < len; ++k) l += tok[ix[k]];
        ++lines;
        if (wouldRunConsoleOnly(l)) {
          ++wouldRun;
          if (chk(l) == rcon::Verdict::Run) { if (!leaked++) firstLeak = l; }
        }
        int k = len - 1;
        while (k >= 0 && ++ix[k] == T) ix[k--] = 0;
        if (k < 0) break;
      }
    }
    char what[128];
    std::snprintf(what, sizeof what, "%zu lines, %zu that dispatch() would run as crash erase / zero force / park adcduty: none reach Console",
                  lines, wouldRun);
    yes(what, wouldRun > 10 && leaked == 0);
    if (leaked) std::printf("    first leak: '%s'\n", firstLeak.c_str());
  }

  std::puts("\n-- refusals, audit prefix, frames ---------------------------------------");
  {
    yes("the console-only refusal says why",
        std::strcmp(rcon::refusalText(rcon::Verdict::ConsoleOnly),
                    "refused: not available over the remote console (console-only by design, see Console.cpp)\r\n") == 0);
    bool allCrlf = true;
    const rcon::Verdict vs[] = { rcon::Verdict::Empty, rcon::Verdict::TooLong, rcon::Verdict::NotPrintable,
                                 rcon::Verdict::ConsoleOnly, rcon::Verdict::SerialOnly };
    for (rcon::Verdict v : vs) {
      const char* t = rcon::refusalText(v);
      const size_t n = std::strlen(t);
      if (n < 3 || n > rcon::kOutBytes || std::strcmp(t + n - 2, "\r\n") != 0) allCrlf = false;
    }
    yes("every refusal (and busy) is a CRLF line that fits the reply buffer",
        allCrlf && std::strlen(rcon::kBusyText) < rcon::kOutBytes);
    yes("Run has no refusal text", rcon::refusalText(rcon::Verdict::Run)[0] == '\0');

    char w[32];
    rcon::auditPrefix("wifi psk hunter22", 17, w, sizeof w);
    yes("audit: 'wifi psk hunter22' logs as 'wifi psk' (never the password)", std::strcmp(w, "wifi psk") == 0);
    rcon::auditPrefix("wifi token 0123456789abcdef", 27, w, sizeof w);
    yes("audit: 'wifi token <hex>' logs as 'wifi token'", std::strcmp(w, "wifi token") == 0);
    rcon::auditPrefix("  cal   volts 12.6", 18, w, sizeof w);
    yes("audit: '  cal   volts 12.6' -> 'cal volts'", std::strcmp(w, "cal volts") == 0);
    rcon::auditPrefix("help", 4, w, sizeof w);
    yes("audit: 'help' -> 'help'", std::strcmp(w, "help") == 0);
    rcon::auditPrefix("a\x01" "b c", 5, w, sizeof w);
    yes("audit: a control byte prints as '?'", std::strcmp(w, "a?b c") == 0);
    char tiny[6];
    rcon::auditPrefix("sampler stop", 12, tiny, sizeof tiny);
    yes("audit: bounded by cap, NUL-terminated", std::strcmp(tiny, "sampl") == 0);
    char one[1];
    yes("audit: cap 1 -> empty string", rcon::auditPrefix("help", 4, one, 1) == 0 && one[0] == '\0');

    uint8_t f[rcon::kFrameMax];
    const size_t n = rcon::packFrame(3, rcon::kFlagLast | rcon::kFlagTruncated, "ok\r\n", 4, f);
    const uint8_t want[] = { 0x03, 0x03, 'o', 'k', '\r', '\n' };
    yes("frame: [seq][flags][text] = 03 03 6f6b0d0a", n == 6 && std::memcmp(f, want, 6) == 0);
    yes("frame: an empty LAST frame is two bytes",
        rcon::packFrame(0, rcon::kFlagLast, "", 0, f) == 2 && f[0] == 0 && f[1] == rcon::kFlagLast);
    std::string big(300, 'q');
    yes("frame: text is capped at kChunk (128)", rcon::packFrame(0, 0, big.data(), big.size(), f) == 130);
    yes("flags: LAST 0x01, TRUNCATED 0x02, REFUSED 0x04",
        rcon::kFlagLast == 0x01 && rcon::kFlagTruncated == 0x02 && rcon::kFlagRefused == 0x04);
    yes("frameCount: 0->1, 1->1, 128->1, 129->2, 4096->32",
        rcon::frameCount(0) == 1 && rcon::frameCount(1) == 1 && rcon::frameCount(128) == 1
        && rcon::frameCount(129) == 2 && rcon::frameCount(4096) == 32);
    yes("a full reply's seq fits a byte (32 frames)", rcon::frameCount(rcon::kOutBytes) <= 255);
    yes("a frame (130 B + 3 B ATT) fits iOS's usual 185-byte MTU", rcon::kFrameMax + 3 <= 185);
    yes("kFramesPerPass x delay(12) stays under kBulkBudgetMs (150)", rcon::kFramesPerPass * 12 <= 150);
    yes("CMD_CONSOLE_LINE is 0x19", CMD_CONSOLE_LINE == 0x19);
  }

  // 0.46.0: `crank floor [n]` is FOR the remote console. On a board whose crank
  // store was wiped, the person types `crank floor 11` in the app so new starts
  // begin at #12 and the phone keeps them. It only raises a number and
  // destroys nothing, so it must never be on either refusal list.
  std::puts("\n-- crank floor (0.46.0): over the remote console, parsed by Console -----");
  {
    for (const char* d : rcon::kConsoleOnly)
      yes("'crank floor' is not a console-only prefix", !rcon::startsWithWords("crank floor 11", 14, d));
    for (const char* d : rcon::kSerialOnlyExports)
      yes("'crank floor' is not a serial-only export prefix", !rcon::startsWithWords("crank floor 11", 14, d));
    const std::string conC = readAll("src/Console.cpp");
    const std::string disp = functionBody(conC, "void ConsoleClass::dispatch(char *line) {");
    yes("dispatch: bare `crank floor` reads (crankFloor(nullptr)) before the argument split",
        before(disp, "if (is(arg, \"floor\")) { crankFloor(nullptr); return; }", "char *num = strchr(arg, ' ');"));
    yes("dispatch: `crank floor <n>` passes the number (a trailing space alone reads)",
        has(disp, "if (is(arg, \"floor\") && num) { crankFloor(*num ? num : nullptr); return; }"));
    const std::string cf = functionBody(conC, "void crankFloor(const char *txt) {");
    yes("crankFloor parses with store::parseSeqFloor (digits only, 1..kMaxSeqFloor)", has(cf, "store::parseSeqFloor(txt, &n)"));
    yes("...never lowers: n <= the floor writes nothing", before(cf, "if (n <= was)", "Store.raiseSeqFloor(n)"));
    yes("...refuses the write while the flash is held or a crank records",
        before(cf, "Store.flashHeld() || Sampler.inCrank()", "Store.raiseSeqFloor(n)"));
    yes("...says when the NVS write failed", has(cf, "NOT raised"));
    yes("...prints floor, highest stored and next (store::nextSeq over Sampler.lastSeq())",
        has(cf, "Store.highestStoredSeq()") && has(cf, "store::nextSeq(Sampler.lastSeq(), floor)"));
    yes("help lists `crank floor [n]`", has(functionBody(conC, "void ConsoleClass::help() const {"), "crank floor [n]"));
  }

  std::puts("\n-- sizing: `help` fits the reply buffer, stamps and CRLFs included -------");
  {
    const std::string con = readAll("src/Console.cpp");
    const std::string help = functionBody(con, "void ConsoleClass::help() const {");
    size_t bytes = 0, lines = 0;
    for (size_t at = help.find("LOG("); at != std::string::npos; at = help.find("LOG(", at + 1)) {
      const size_t end = help.find(");\n", at);
      const std::string call = help.substr(at, end - at);
      size_t text = 0;
      if (has(call, "kRule")) text = 40;
      for (size_t q = call.find('"'); q != std::string::npos; ) {
        const size_t r = call.find('"', q + 1);
        text += r - q - 1;
        q = call.find('"', r + 1);
      }
      bytes += 12 + text + 2;   // "[%9lu] " + text + CRLF
      ++lines;
    }
    char what[128];
    std::snprintf(what, sizeof what, "help(): %zu lines, %zu bytes as captured, of kOutBytes %zu", lines, bytes, rcon::kOutBytes);
    yes(what, lines > 30 && bytes < rcon::kOutBytes);
  }

  std::puts("\n-- wiring (source text) ---------------------------------------------------");
  {
    const std::string logH = codeOnly(readAll("lib/Log/src/Log.h"));
    const std::string logC = codeOnly(readAll("lib/Log/src/Log.cpp"));
    const std::string conH = readAll("src/Console.h");
    const std::string conC = readAll("src/Console.cpp");
    const std::string ble  = readAll("lib/Ble/src/Ble.cpp");
    yes("sources readable", !logH.empty() && !logC.empty() && !conH.empty() && !conC.empty() && !ble.empty());

    // Every byte of LOG goes through logOut(): nothing in Log.h/.cpp prints to Serial directly.
    yes("Log.h / Log.cpp: no Serial.print / println anywhere",
        !has(logH, "Serial.print") && !has(logC, "Serial.print"));
    yes("Log.cpp: Serial.write only in the two LogOut::write forwards, each after its tee",
        count(logC, "Serial.write(") == 2 && count(logH, "Serial.write(") == 0
        && before(functionBody(logC, "size_t LogOut::write(uint8_t c) {"), "tee(&c, 1);", "Serial.write(c)")
        && before(functionBody(logC, "size_t LogOut::write(const uint8_t *buf, size_t n) {"), "tee(buf, n);", "Serial.write(buf, n)"));
    yes("the tee captures only the task that began the capture",
        has(logC, "if (s_owner != nullptr && s_owner == xTaskGetCurrentTaskHandle()) s_capture.append(b, n);"));
    const std::string bc = functionBody(logC, "void Log::beginCapture(char *buf, size_t cap) {");
    const std::string ec = functionBody(logC, "size_t Log::endCapture(bool *truncated) {");
    yes("beginCapture sets the owner AFTER the buffer; endCapture clears it BEFORE finish",
        before(bc, "s_capture.begin(buf, cap);", "s_owner = xTaskGetCurrentTaskHandle();")
        && before(ec, "s_owner = nullptr;", "s_capture.finish(truncated)"));

    yes("Console.h: dispatch() is still private", has(conH, "private:\n  void dispatch(char *line);"));
    const std::string rr = functionBody(conC, "size_t ConsoleClass::runRemote(char *line, char *out, size_t cap, bool *truncated) {");
    yes("runRemote: beginCapture, dispatch(line), endCapture - in that order",
        before(rr, "LOG.beginCapture(out, cap);", "dispatch(line);") && before(rr, "dispatch(line);", "LOG.endCapture(truncated)"));
    yes("Console.cpp keeps both console-only comments",
        has(conC, "CONSOLE ONLY, NEVER BEHIND A BLE OPCODE") && has(conC, "`zero force` is console-only on purpose"));

    const std::string cs = between(ble, "case CMD_CONSOLE_LINE: {", "break;");
    yes("onWrite's CMD_CONSOLE_LINE only copies, under the spinlock (no Console., no runRemote)",
        !cs.empty() && has(cs, "portENTER_CRITICAL(&g_con_mux);") && has(cs, "memcpy(g_con_line, arg, arglen);")
        && !has(cs, "Console.") && !has(cs, "runRemote"));
    yes("...and its one LOG passes the length, never the bytes",
        count(cs, "LOG(") == 1 && !anyLogPasses(cs, "arg") && !anyLogPasses(cs, "g_con_line") && anyLogPasses(cs, "arglen"));
    yes("...and refuses past 127 bytes rather than cutting", has(cs, "} else if (arglen > rcon::kMaxLine) {"));
    yes("runRemote is called exactly once in Ble.cpp", count(ble, "Console.runRemote(") == 1);
    const std::string sc = functionBody(ble, "static void serviceConsole() {");
    yes("serviceConsole: rcon::check decides before runRemote, which is only on Verdict::Run",
        before(sc, "rcon::check(", "Console.runRemote(")
        && before(sc, "if (v != rcon::Verdict::Run) {", "Console.runRemote(")
        && has(between(sc, "if (v != rcon::Verdict::Run) {", "} else {"), "startConsoleRefusal(rcon::refusalText(v));"));
    yes("serviceConsole: LP_Console around runRemote, LP_BlePending after",
        before(sc, "crash::loopPhase(crash::LP_Console);", "Console.runRemote(")
        && before(sc, "Console.runRemote(", "crash::loopPhase(crash::LP_BlePending);"));
    yes("serviceConsole: no LOG passes the line - only the audit prefix `who`",
        !anyLogPasses(sc, "line") && !anyLogPasses(sc, "g_con_line") && anyLogPasses(sc, "who")
        && has(sc, "rcon::auditPrefix(line, n, who, sizeof who);"));
    yes("serviceConsole: the line copies are wiped (volatile), not memset",
        has(sc, "rcon::wipe(line, sizeof line);") && has(sc, "rcon::wipe(g_con_line, sizeof g_con_line);"));
    yes("serviceConsole is serviced from servicePending", has(functionBody(ble, "static void servicePending() {"), "serviceConsole();"));
    const std::string pc = functionBody(ble, "static void pumpConsoleOut() {");
    yes("pumpConsoleOut: at most kFramesPerPass, LoopNotifyScope(BP_NotifyConsole) before notify, delay(12) after",
        has(pc, "i < rcon::kFramesPerPass") && before(pc, "crash::LoopNotifyScope scope(crash::BP_NotifyConsole);", "g_console_out->notify();")
        && before(pc, "g_console_out->notify();", "delay(12);"));
    const std::string poll = functionBody(ble, "void Ble::poll() {");
    yes("Ble::poll pumps the reply only while connected, and drops it on a disconnect",
        before(poll, "if (!g_connected) {", "pumpConsoleOut();")
        && has(between(poll, "if (!g_connected) {", "return;"), "if (g_con_out_active) endConsoleReply();"));
    yes("CHR_CONSOLE_OUT is b0a7000e, NOTIFY, declared after everything else (and after the WiFi pair)",
        has(ble, "CHR_CONSOLE_OUT  = BB_UUID(\"000e\");")
        && has(ble, "createCharacteristic(CHR_CONSOLE_OUT, BLECharacteristic::PROPERTY_NOTIFY);")
        && before(ble, "g_wifi_scan = svc->createCharacteristic(", "createCharacteristic(CHR_CONSOLE_OUT,"));
    yes("onConnect clears the console's queue and asks loopTask to drop the old reply",
        has(ble, "g_con_pending = g_con_busy = g_con_too_long = false;") && has(ble, "g_con_reset = true;"));
  }

  std::printf("\n%s (%d failures)\n", fails ? "FAILED" : "all ok", fails);
  return fails ? 1 : 0;
}
