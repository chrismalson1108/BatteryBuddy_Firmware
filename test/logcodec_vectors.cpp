// How a measurement becomes a LogSample field (src/LogCodec.h).
//
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/logcodec_vectors.cpp -o /tmp/lc && /tmp/lc
//   (run from the repository root: the last section reads src/Store.cpp)

#include "../src/LogCodec.h"
#include <cstdio>
#include <string>

static int fails = 0;
static void eq(const char* what, long long got, long long want) {
  if (got != want) fails++;
  std::printf("%-66s got %7lld want %7lld %s\n", what, got, want, got == want ? "ok" : "FAIL");
}
static void boolv(const char* what, bool got, bool want) {
  if (got != want) fails++;
  std::printf("%-66s got %7s want %7s %s\n", what, got ? "true" : "false",
              want ? "true" : "false", got == want ? "ok" : "FAIL");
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
  using namespace logcodec;

  std::puts("-- encodeCentiC: the temperature field and its 'no sensor' sentinel --");
  // ⚠️ THE DEFECT (cross:X-07): a missing sensor was written as 0, which is
  // also 0.00 C. The sentinel is telemetry's INT16_MIN; the app reads it as null.
  eq("NaN (no sensor) -> INT16_MIN, not 0", encodeCentiC(NAN), -32768);
  eq("+inf -> INT16_MIN (not a reading either)", encodeCentiC(INFINITY), -32768);
  eq("0.00 C -> 0 (a real reading of freezing)", encodeCentiC(0.0f), 0);
  eq("21.37 C -> 2137", encodeCentiC(21.37f), 2137);
  eq("-12.5 C -> -1250", encodeCentiC(-12.5f), -1250);
  eq("21.374 rounds to 2137", encodeCentiC(21.374f), 2137);
  eq("21.376 rounds to 2138", encodeCentiC(21.376f), 2138);
  eq("-0.004 rounds to 0, not -0", encodeCentiC(-0.004f), 0);
  eq("327.67 C clamps to 32767", encodeCentiC(400.0f), 32767);
  // The sentinel is reserved: a (physically impossible) -400 C clamps to
  // -32767, one above it, so no finite input can ever read as "no sensor".
  eq("-400 C clamps to -32767, never to the sentinel", encodeCentiC(-400.0f), -32767);
  eq("kLogTempNone is INT16_MIN", kLogTempNone, -32768);

  std::puts("\n-- Store.cpp is Arduino-bound; pin that the row uses the codec --------");
  {
    const std::string row = functionBody("src/Store.cpp", "bool StoreClass::buildRow(");
    boolv("src/Store.cpp buildRow readable (run from the repo root)", !row.empty(), true);
    boolv("t_cc comes from logcodec::encodeCentiC", row.find("logcodec::encodeCentiC(") != std::string::npos, true);
    boolv("...and the old ': 0' fallback for a missing temperature is gone",
          row.find(": 0;") == std::string::npos, true);
  }

  std::printf("\n%s (%d failure%s)\n", fails ? "FAILED" : "all vectors pass", fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
