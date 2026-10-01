// When the slow log may write flash, and what it holds while it may not
// (src/StorePolicy.h).
//
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/storepolicy_vectors.cpp -o /tmp/sp && /tmp/sp
//   (run from the repository root: the last section reads src/Store.cpp)
//
// ⚠️ THE DEFECT THIS EXISTS FOR (W2-011): a log row is a multi-second LittleFS
// rewrite, and main.cpp scheduled one at the moment the key turned. The
// starter then engaged while the erases ran and the sampler saw about one
// conversion per 46 ms - three of nine live cranks have provably lost
// conversions. The policy below is what "never write flash while a crank is
// plausible" has to mean, case by case.

#include "../src/StorePolicy.h"
#include <cstdio>
#include <cstring>
#include <string>

static int fails = 0;
static void boolv(const char* what, bool got, bool want) {
  if (got != want) fails++;
  std::printf("%-70s got %-5s want %-5s %s\n", what, got ? "true" : "false",
              want ? "true" : "false", got == want ? "ok" : "FAIL");
}
static void eq(const char* what, long long got, long long want) {
  if (got != want) fails++;
  std::printf("%-70s got %5lld want %5lld %s\n", what, got, want, got == want ? "ok" : "FAIL");
}
static std::string functionBody(const char* path, const char* signature) {
  std::FILE* f = std::fopen(path, "rb");
  if (!f) return std::string();
  std::string all;
  char chunk[4096];
  size_t n;
  while ((n = std::fread(chunk, 1, sizeof(chunk), f)) > 0) all.append(chunk, n);
  std::fclose(f);
  const size_t at = all.find(signature);
  if (at == std::string::npos) return std::string();
  const size_t end = all.find("\n}\n", at);
  return end == std::string::npos ? std::string() : all.substr(at, end - at);
}

int main() {
  using car::State;
  using namespace store;
  const uint32_t never = 0xFFFFFFFFu;   // "never left a key state"

  std::puts("-- flashHold(state, msSinceLeftKeyOrCrank, msInKeyStates) ----------");
  boolv("KeyOn holds, whatever the history",             flashHold(State::KeyOn, never, 0), true);
  boolv("KeyOn holds at 0 ms in state",                  flashHold(State::KeyOn, 0, 0), true);
  boolv("Cranking holds",                                flashHold(State::Cranking, never, 100), true);
  boolv("Cranking holds 9 minutes in",                   flashHold(State::Cranking, never, 540000), true);
  // The retry window: a failed start is tried again within seconds, so the
  // flash stays held for kPostKeyHoldMs after leaving either key state.
  boolv("Charging 1 s after leaving KeyOn: still held",  flashHold(State::Charging, 1000, 0), true);
  boolv("Charging 4999 ms after: still held",            flashHold(State::Charging, 4999, 0), true);
  boolv("Charging 5000 ms after: released",              flashHold(State::Charging, 5000, 0), false);
  boolv("Charging 6 s after: released",                  flashHold(State::Charging, 6000, 0), false);
  boolv("Resting 2 s after a crank attempt: held",       flashHold(State::Resting, 2000, 0), true);
  boolv("Resting, never in a key state: not held",       flashHold(State::Resting, never, 0), false);
  boolv("ParkedActive, never in a key state: not held",  flashHold(State::ParkedActive, never, 0), false);
  boolv("Unknown (first seconds of boot), never: not held", flashHold(State::Unknown, never, 0), false);
  boolv("RunningNotCharging 10 s after: not held",       flashHold(State::RunningNotCharging, 10000, 0), false);
  // ⚠️ THE CAP. A stuck KeyOn classification (headlights on, parked) must not
  // hold the log for ever; after ten continuous minutes the rows are written.
  boolv("KeyOn for 599,999 ms: still held",              flashHold(State::KeyOn, never, 599999), true);
  boolv("KeyOn for 600,000 ms: the cap writes anyway",   flashHold(State::KeyOn, never, 600000), false);
  boolv("Cranking for 11 minutes (impossible, but capped)", flashHold(State::Cranking, never, 660000), false);
  // The cap only counts time IN the key states; it does not shorten the
  // post-key window.
  boolv("Charging 1 s after a 20-minute KeyOn: the 5 s still holds", flashHold(State::Charging, 1000, 1200000), true);
  eq("kPostKeyHoldMs", kPostKeyHoldMs, 5000);
  eq("kMaxHoldMs is ten minutes", kMaxHoldMs, 600000);

  std::puts("\n-- HeldRows: what RAM keeps while the flash is held -----------------");
  {
    HeldRows h;
    h.reset();
    LogSample s{};
    boolv("empty: pop fails", h.pop(&s), false);
    eq("empty count", h.count, 0);
    for (uint32_t k = 1; k <= 5; ++k) { LogSample r{}; r.epoch_s = k; h.push(r); }
    eq("five pushed, five held", h.count, 5);
    eq("nothing dropped", h.dropped, 0);
    boolv("pop yields the OLDEST first", h.pop(&s) && s.epoch_s == 1, true);
    boolv("then the next", h.pop(&s) && s.epoch_s == 2, true);
    eq("three left", h.count, 3);
    for (uint32_t k = 6; k <= 40; ++k) { LogSample r{}; r.epoch_s = k; h.push(r); }
    // 3 + 35 = 38 pushed into 32 slots: the 6 oldest (3,4,5,6,7,8) are gone.
    eq("full ring holds kHeldRows", h.count, kHeldRows);
    eq("the overflow is COUNTED, not silent", h.dropped, 6);
    boolv("the newest 32 are kept: oldest survivor is 9", h.pop(&s) && s.epoch_s == 9, true);
    uint32_t last = 0;
    while (h.pop(&s)) last = s.epoch_s;
    eq("drained to the newest pushed, 40", last, 40);
    eq("drained empty", h.count, 0);
    eq("dropped count survives a drain (Store reports then resets it)", h.dropped, 6);
    h.reset();
    eq("reset clears dropped", h.dropped, 0);
    eq("kHeldRows is 32", kHeldRows, 32);
    eq("a held row is the 12-byte LogSample", (long long)sizeof(LogSample), 12);
  }

  std::puts("\n-- Store.cpp is Arduino-bound; pin what poll() must do -------------");
  {
    const std::string poll = functionBody("src/Store.cpp", "void StoreClass::poll()");
    boolv("src/Store.cpp poll() readable (run from the repo root)", !poll.empty(), true);
    boolv("poll() routes a row through the hold (held_.push)", poll.find("held_.push(") != std::string::npos, true);
    boolv("poll() flushes ONE held row per pass (held_.pop)", poll.find("held_.pop(") != std::string::npos, true);
    const std::string hold = functionBody("src/Store.cpp", "void StoreClass::setFlashHold(");
    boolv("setFlashHold exists", !hold.empty(), true);
  }

  std::printf("\n%s (%d failure%s)\n", fails ? "FAILED" : "all vectors pass", fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
