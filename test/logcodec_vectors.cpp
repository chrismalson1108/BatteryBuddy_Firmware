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

  std::puts("-- encodeDeciAmps: round to nearest, not truncate toward zero (D7) ----");
  // ⚠️ THE DEFECT (W1-111, appA:FW-01): the row's current was `(int16_t)(a*10)`,
  // which truncates toward zero - everything in -0.099..+0.099 A became 0, and
  // the forensics measured the toward-zero bias across 6,000 parked rows. The
  // field stays deci-amps (D7 keeps the 12-byte row); rounding narrows the dead
  // band to +/-0.05 A and removes the bias. It is still a 0.1 A chart sample,
  // never a parasitic-draw or zero-offset source.
  eq("0.097 A -> 1 (truncation gave 0)", encodeDeciAmps(0.097f), 1);
  eq("-0.097 A -> -1 (truncation gave 0)", encodeDeciAmps(-0.097f), -1);
  eq("0.04 A -> 0", encodeDeciAmps(0.04f), 0);
  eq("-0.04 A -> 0", encodeDeciAmps(-0.04f), 0);
  eq("0.05 A -> 1 (half away from zero, lroundf)", encodeDeciAmps(0.05f), 1);
  eq("-0.05 A -> -1", encodeDeciAmps(-0.05f), -1);
  eq("0.149 A -> 1", encodeDeciAmps(0.149f), 1);
  eq("0.151 A -> 2", encodeDeciAmps(0.151f), 2);
  eq("12.34 A -> 123", encodeDeciAmps(12.34f), 123);
  eq("-310.26 A -> -3103", encodeDeciAmps(-310.26f), -3103);
  eq("NaN -> 0", encodeDeciAmps(NAN), 0);
  eq("+inf -> 0 (not 32767: not a reading)", encodeDeciAmps(INFINITY), 0);
  eq("1e6 A clamps to 32767", encodeDeciAmps(1e6f), 32767);
  eq("-1e6 A clamps to -32768", encodeDeciAmps(-1e6f), -32768);
  eq("3276.74 A -> 32767 (the top of the range)", encodeDeciAmps(3276.74f), 32767);

  std::puts("\n-- encodeCentiC: the temperature field and its 'no sensor' sentinel --");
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

  std::puts("\n-- encodeSocPermille: the soc field, tenths of a percent --------------");
  // ⚠️ THIS CONVERSION RAN IN NO TEST ON EITHER SIDE (re-audit round 2). It
  // was inline in Store::buildRow, and test/wire_vectors.cpp built its
  // logSamplesSoc rows from hand-written permille, so a *100 for *10 kept
  // every suite green. The golden rows are now built through this function.
  eq("not anchored -> 0xFFFF (not computed), whatever the number", encodeSocPermille(false, 50.0f), 0xFFFF);
  eq("anchored NaN -> 0xFFFF", encodeSocPermille(true, NAN), 0xFFFF);
  eq("anchored +inf -> 0xFFFF", encodeSocPermille(true, INFINITY), 0xFFFF);
  eq("0 % -> 0 (a real reading, not 'not computed')", encodeSocPermille(true, 0.0f), 0);
  eq("12.5 % -> 125", encodeSocPermille(true, 12.5f), 125);
  eq("50 % -> 500", encodeSocPermille(true, 50.0f), 500);
  eq("95.5 % -> 955", encodeSocPermille(true, 95.5f), 955);
  eq("100 % -> 1000", encodeSocPermille(true, 100.0f), 1000);
  eq("rounds to nearest: 66.66 % -> 667", encodeSocPermille(true, 66.66f), 667);
  eq("rounds to nearest: 33.34 % -> 333", encodeSocPermille(true, 33.34f), 333);
  eq("-3 % clamps to 0", encodeSocPermille(true, -3.0f), 0);
  eq("104 % clamps to 1000", encodeSocPermille(true, 104.0f), 1000);
  eq("no finite input reaches the sentinel", encodeSocPermille(true, 1e9f), 1000);

  std::puts("\n-- Store.cpp is Arduino-bound; pin that the row uses the codec --------");
  {
    const std::string row = functionBody("src/Store.cpp", "bool StoreClass::buildRow(");
    boolv("src/Store.cpp buildRow readable (run from the repo root)", !row.empty(), true);
    boolv("t_cc comes from logcodec::encodeCentiC", row.find("logcodec::encodeCentiC(") != std::string::npos, true);
    boolv("...and the old ': 0' fallback for a missing temperature is gone",
          row.find(": 0;") == std::string::npos, true);
    boolv("i_da comes from logcodec::encodeDeciAmps", row.find("logcodec::encodeDeciAmps(") != std::string::npos, true);
    boolv("...and the truncating `a.amps * 10.0f` cast is gone", row.find("a.amps * 10.0f") == std::string::npos, true);
    boolv("soc comes from logcodec::encodeSocPermille(soc_anchored_, soc_pct_)",
          row.find("logcodec::encodeSocPermille(soc_anchored_, soc_pct_)") != std::string::npos, true);
    boolv("...and the inline `* 10.0f` permille arithmetic is gone", row.find("* 10.0f") == std::string::npos, true);
  }

  std::printf("\n%s (%d failure%s)\n", fails ? "FAILED" : "all vectors pass", fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
