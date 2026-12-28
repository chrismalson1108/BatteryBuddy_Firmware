// The remote console's policy and wire shape (0.36.0), in one Arduino-free
// header so the host can pin it (test/remoteconsole_vectors.cpp).
//
// IN:  CMD_CONSOLE_LINE (0x19) on CHR_COMMAND - [19][argLen][ASCII line][crc16].
//      The line is a console command exactly as typed at the serial prompt,
//      1-127 printable ASCII bytes (0x20-0x7e), no CR/LF, no NUL.
// OUT: CHR_CONSOLE_OUT (b0a7000e, NOTIFY) - one response per line, as frames
//      [seq u8][flags u8][text 0..128 bytes]. seq starts at 0 for each
//      response; FLAG_LAST marks its final frame (a command that prints
//      nothing still gets one empty LAST frame). The text is the bytes Serial
//      got - "[   millis] " stamps and CRLFs included.
//
// ⚠️ THE CONSOLE IS NOT A SIDE DOOR. Three commands were made console-only on
// purpose, and a free-text terminal over BLE would undo all three by typing them:
//   - `crash erase` (Console.cpp): the core dump is the evidence of the last
//     death, and the GATT server is unauthenticated - only a cable may erase it.
//   - `zero force` (Console.cpp): an operator at a serial cable can see the
//     bench; a phone in a car park cannot. There is NO BLE path to it at all:
//     the draft opcode 0x18 was removed before 0.36.0 merged and is refused.
//   - `park adcduty` (0.47.0, ParkStore.cpp): ADC STANDBY duty cycling, which
//     made a real ADS131M02 return all-zero counts (CarState.h, 2026-09-25)
//     and is unproven on hardware. It is turned on at a bench, by a cable,
//     never from a phone in a car park.
// They are kConsoleOnly below, refused BEFORE Console sees the line. Matching
// is word by word, case-insensitive, on spaces AND tabs, from the first word:
// "ZERO   force", " zero force " and "zero force now" are all refused, which
// is wider than what dispatch() would run - the safe direction.
//
// The bulk exports are kSerialOnlyExports: tens of KB at 115200 baud, built
// for CHR_BULK_DATA, and they would only come back cut at kOutBytes.
//
//   g++ -std=gnu++11 -fsyntax-only -I lib/Ble/src -x c++ - <<< '#include "RemoteConsole.h"'

#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace rcon {

constexpr uint8_t kMaxLine      = 127;    // argLen above this is refused, never cut
constexpr size_t  kOutBytes     = 4096;   // the capture buffer: `help` is ~3.7 KB with its stamps
constexpr uint8_t kChunk        = 128;    // text bytes per frame - kBulkPayload's size, inside iOS's MTU
constexpr size_t  kFrameMax     = 2 + kChunk;
constexpr uint8_t kFramesPerPass = 8;     // x delay(12): under kBulkBudgetMs per loop() pass

constexpr uint8_t kFlagLast      = 0x01;  // the final frame of this response
constexpr uint8_t kFlagTruncated = 0x02;  // the output passed kOutBytes; the text ends in LogCapture's marker
constexpr uint8_t kFlagRefused   = 0x04;  // the line was NOT run; the text says why

// ⚠️ CONSOLE-ONLY BY DESIGN - see the header comment. Audit or extend here.
constexpr const char *kConsoleOnly[] = {
  "crash erase",
  "zero force",
  "park adcduty",
};
// Unbounded exports: serial (or CHR_BULK_DATA) only.
constexpr const char *kSerialOnlyExports[] = {
  "log csv",
  "crank csv",
  "crank dump",
};

enum class Verdict : uint8_t { Run, Empty, TooLong, NotPrintable, ConsoleOnly, SerialOnly };

inline char lower(char c) { return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c; }
inline bool space(char c) { return c == ' ' || c == '\t'; }

/**
 * Does the line START with the words of `entry`? Word by word, any run of
 * spaces/tabs between words, case-insensitive; the line may go on after.
 */
inline bool startsWithWords(const char *line, size_t n, const char *entry) {
  size_t i = 0;
  const char *e = entry;
  while (*e) {
    while (i < n && space(line[i])) ++i;          // to the line's next word
    while (*e == ' ') ++e;                         // to the entry's next word
    if (!*e) break;
    while (*e && *e != ' ') {                      // the words must match whole
      if (i >= n || lower(line[i]) != lower(*e)) return false;
      ++i; ++e;
    }
    if (i < n && !space(line[i])) return false;    // "zeroforce", "zero forced"
  }
  return true;
}

inline Verdict check(const uint8_t *p, size_t n) {
  if (n > kMaxLine) return Verdict::TooLong;
  bool any = false;
  for (size_t i = 0; i < n; ++i) {
    if (p[i] < 0x20 || p[i] > 0x7e) return Verdict::NotPrintable;
    if (p[i] != ' ') any = true;
  }
  if (!any) return Verdict::Empty;
  const char *s = reinterpret_cast<const char *>(p);
  for (const char *d : kConsoleOnly)       if (startsWithWords(s, n, d)) return Verdict::ConsoleOnly;
  for (const char *d : kSerialOnlyExports) if (startsWithWords(s, n, d)) return Verdict::SerialOnly;
  return Verdict::Run;
}

/** The text a refused line gets back, CRLF-terminated like a LOG line. */
inline const char *refusalText(Verdict v) {
  switch (v) {
    case Verdict::Empty:        return "refused: empty line\r\n";
    case Verdict::TooLong:      return "refused: longer than 127 bytes - not run (a cut command could run something else)\r\n";
    case Verdict::NotPrintable: return "refused: only printable ASCII (0x20-0x7e), no CR/LF - not run\r\n";
    case Verdict::ConsoleOnly:  return "refused: not available over the remote console (console-only by design, see Console.cpp)\r\n";
    case Verdict::SerialOnly:   return "refused: bulk export - use serial for log csv / crank csv / crank dump\r\n";
    case Verdict::Run:          break;
  }
  return "";
}
constexpr const char kBusyText[] =
    "refused: busy - a line arrived while another was still queued; it was NOT run. "
    "Wait for the LAST frame before sending the next line.\r\n";

inline const char *verdictName(Verdict v) {
  switch (v) {
    case Verdict::Run:          return "run";
    case Verdict::Empty:        return "empty";
    case Verdict::TooLong:      return "too long";
    case Verdict::NotPrintable: return "not printable";
    case Verdict::ConsoleOnly:  return "console-only";
    case Verdict::SerialOnly:   return "serial-only export";
  }
  return "?";
}

/**
 * At most the first TWO words of the line, for the serial log - never the
 * rest. `wifi psk <password>` and `wifi token <hex>` are console commands,
 * and the line that carried them must not put them in a log. Anything not
 * printable becomes '?'. Always NUL-terminated (cap >= 1).
 */
inline size_t auditPrefix(const char *line, size_t n, char *out, size_t cap) {
  if (!cap) return 0;
  size_t i = 0, o = 0;
  int words = 0;
  while (i < n && space(line[i])) ++i;
  while (i < n && words < 2) {
    while (i < n && !space(line[i]) && o + 1 < cap) {
      const char c = line[i++];
      out[o++] = (c >= 0x20 && c <= 0x7e) ? c : '?';
    }
    while (i < n && !space(line[i])) ++i;          // a word longer than out: skip its rest
    ++words;
    while (i < n && space(line[i])) ++i;
    if (i < n && words < 2 && o + 1 < cap) out[o++] = ' ';
  }
  out[o] = '\0';
  return o;
}

/** One CHR_CONSOLE_OUT frame; returns its length (2 + len, len <= kChunk). */
inline size_t packFrame(uint8_t seq, uint8_t flags, const char *text, size_t len, uint8_t *out) {
  if (len > kChunk) len = kChunk;
  out[0] = seq;
  out[1] = flags;
  if (len) memcpy(out + 2, text, len);
  return 2 + len;
}

/** Frames a response of `len` text bytes takes: at least one (the empty LAST). */
inline size_t frameCount(size_t len) { return len == 0 ? 1 : (len + kChunk - 1) / kChunk; }

/** A wipe the optimiser may not drop - the line may have been a WiFi password. */
inline void wipe(void *p, size_t n) {
  volatile uint8_t *b = static_cast<volatile uint8_t *>(p);
  while (n--) *b++ = 0;
}

}  // namespace rcon
