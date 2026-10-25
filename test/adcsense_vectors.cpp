// The current zero's temperature correction and its hold (0.34.0, plan B3.6;
// AdcSense::updateZeroForTempAt had no test before - O13). The arithmetic is
// src/ZeroTemp.h, which AdcSense.cpp calls; AdcSense itself includes Arduino
// and SPI, so its wiring is pinned as source text at the end.
//
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/adcsense_vectors.cpp -o /tmp/av && /tmp/av
//   (run from the repository root: it reads src/AdcSense.cpp)

#include "../src/ZeroTemp.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

static int fails = 0;
static void eqi(const char* what, long got, long want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-74s got %ld want %ld %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static void yes(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-74s %s\n", what, got ? "ok" : "FAIL");
}
static std::string readAll(const char* path) {
  std::FILE* f = std::fopen(path, "rb");
  if (!f) return std::string();
  std::string all;
  char chunk[4096];
  size_t n;
  while ((n = std::fread(chunk, 1, sizeof(chunk), f)) > 0) all.append(chunk, n);
  std::fclose(f);
  return all;
}
static std::string functionBody(const std::string& all, const char* signature) {
  const size_t at = all.find(signature);
  if (at == std::string::npos) return std::string();
  const size_t end = all.find("\n}\n", at);
  return end == std::string::npos ? std::string() : all.substr(at, end - at);
}
static bool has(const std::string& s, const char* needle) { return s.find(needle) != std::string::npos; }
static bool before(const std::string& s, const char* a, const char* b) {
  const size_t ia = s.find(a), ib = s.find(b);
  return ia != std::string::npos && ib != std::string::npos && ia < ib;
}

int main() {
  // The plan's sequence: tc = 77 counts/degC (733a's measured 11.0 mA/degC / 143.05 uA per count),
  // stamp T0 = 25 degC, stored zero z = -726 (config028's). One pass after another, each fed the last.
  const int32_t z = -726;
  const float tc = 77.0f, t0 = 25.0f;
  std::puts("-- the plan's sequence (tc 77, T0 25), one pass after another -----------------");
  int32_t now = z;   // boot: AdcSense sets zeroNow_ = z before the first correction
  zerotemp::Next n = zerotemp::next(z, tc, t0, 35.0f, now);
  eqi("T = 35: z + 770", n.zeroNow - z, 770);
  yes("...not held", !n.held);
  now = n.zeroNow;
  n = zerotemp::next(z, tc, t0, NAN, now);
  eqi("NaN next: z + 770, HELD (it used to snap to z: a 770-count, 110 mA step)", n.zeroNow - z, 770);
  yes("...held", n.held);
  now = n.zeroNow;
  n = zerotemp::next(z, tc, t0, 20.0f, now);
  eqi("T = 20: z - 385", n.zeroNow - z, -385);
  yes("...not held", !n.held);
  now = n.zeroNow;
  n = zerotemp::next(z, tc, t0, 140.0f, now);
  eqi("T = 140 (finite rubbish, past 130): holds z - 385", n.zeroNow - z, -385);
  yes("...held", n.held);

  std::puts("\n-- the edges of `usable`, and the correction switched off --------------------");
  yes("-45 and 130 are usable (the bounds are inclusive, as before)", zerotemp::usable(-45.0f) && zerotemp::usable(130.0f));
  yes("-45.01, 130.01, +-Inf and NaN are not",
      !zerotemp::usable(-45.01f) && !zerotemp::usable(130.01f) && !zerotemp::usable(INFINITY)
      && !zerotemp::usable(-INFINITY) && !zerotemp::usable(NAN));
  eqi("T = -45 corrects: z + round(-70 x 77) = z - 5390", zerotemp::next(z, tc, t0, -45.0f, z).zeroNow - z, -5390);
  eqi("itc 0 (the default): z whatever T is, never held", zerotemp::next(z, 0.0f, t0, NAN, z + 999).zeroNow, z);
  yes("...and not reported as held", !zerotemp::next(z, 0.0f, t0, NAN, z + 999).held);
  eqi("no stamp (T0 NaN): z, not held", zerotemp::next(z, tc, NAN, 35.0f, z + 999).zeroNow, z);
  eqi("a sensor dead from boot holds z itself (prev = z)", zerotemp::next(z, tc, t0, NAN, z).zeroNow, z);
  eqi("rounding: T = 25.006 -> round(0.462) = 0", zerotemp::next(z, tc, t0, 25.006f, z).zeroNow - z, 0);
  eqi("rounding: T = 25.007 -> round(0.539) = 1", zerotemp::next(z, tc, t0, 25.007f, z).zeroNow - z, 1);
  eqi("a negative tempco (the sign is per part): -65.7 at 35 C -> z - 657",
      zerotemp::next(z, -65.7f, t0, 35.0f, z).zeroNow - z, -657);

  std::puts("\n-- held seconds: counted between consecutive held passes ----------------------");
  uint32_t ms = 0;
  ms = zerotemp::accumulate(ms, false, true, 1000);
  eqi("the first held pass adds nothing (the hold starts there)", (long)ms, 0);
  ms = zerotemp::accumulate(ms, true, true, 1000);
  ms = zerotemp::accumulate(ms, true, true, 1500);
  eqi("two more held passes, 1.0 s and 1.5 s apart: 2500 ms", (long)ms, 2500);
  ms = zerotemp::accumulate(ms, true, false, 4000);
  eqi("the pass that ends the hold adds nothing", (long)ms, 2500);
  ms = zerotemp::accumulate(ms, false, false, 4000);
  eqi("unheld passes add nothing", (long)ms, 2500);
  eqi("saturates instead of wrapping", (long)(zerotemp::accumulate(UINT32_MAX - 5u, true, true, 100u) == UINT32_MAX), 1);

  std::puts("\n-- wiring (source text): AdcSense.cpp ------------------------------------------");
  const std::string adc = readAll("src/AdcSense.cpp");
  yes("src/AdcSense.cpp readable", !adc.empty());
  const std::string at = functionBody(adc, "void AdcSenseClass::updateZeroForTempAt(float now) {");
  yes("updateZeroForTempAt found", !at.empty());
  yes("...it is zerotemp::next with the stored zero, itc, stamp, the temperature and zeroNow_",
      has(at, "zerotemp::next(Calib.currentZeroCounts(), Calib.currentTcCountsPerC(),")
      && has(at, "Calib.currentZeroTempC(), now, zeroNow_);") && has(at, "zeroNow_     = n.zeroNow;"));
  yes("...and counts the held time with zerotemp::accumulate",
      has(at, "zerotemp::accumulate(zeroHeldMs_, zeroHolding_, n.held, ms - zeroLastMs_)"));
  yes("...and no longer snaps to the stamp (`zeroNow_ = z;` is gone)", !has(at, "zeroNow_ = z;"));
  yes("correctionOn is zerotemp::correctionOn", has(adc, "return zerotemp::correctionOn(Calib.currentTcCountsPerC(), Calib.currentZeroTempC());"));
  const std::string cfg = functionBody(adc, "bool AdcSenseClass::configure(");
  yes("configure(): zeroNow_ = the stored zero BEFORE the first correction (the boot hold value)",
      before(cfg, "zeroNow_ = Calib.currentZeroCounts();", "updateZeroForTemp();"));
  const std::string zc = functionBody(adc, "bool AdcSenseClass::zeroCurrent(uint16_t n, calpol::ZeroMode mode) {");
  yes("a new zero resets zeroNow_ to it (no stale hold across a re-zero)",
      has(zc, "zeroNow_ = Calib.currentZeroCounts();"));

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
