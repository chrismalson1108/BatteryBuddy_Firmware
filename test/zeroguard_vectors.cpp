// When is a current zero an offset, and when is it current?
//   c++ -std=c++17 -O1 -Wall -I src -o /tmp/zg test/zeroguard_vectors.cpp && /tmp/zg
//
// The rows below are the bench of 2026-10-01: a shunt on a desk, nothing on its
// lugs, so every one of these zeros is an OFFSET. The 0.28.0 band (2000 counts)
// refused all three, and the board read about 0.3 A for ever. They must store.
#include "../src/ZeroGuard.h"
#include <cstdint>
#include <cstdio>

using namespace zeroguard;

int main() {
  int fails = 0;
  auto check = [&](const char *what, Verdict got, Verdict want) {
    const bool ok = got == want;
    if (!ok) fails++;
    std::printf("%-58s got %d want %d  %s\n", what, (int)got, (int)want, ok ? "ok" : "FAIL");
  };

  // The three zeros the bench board refused under 0.28.0.
  check("bench 3226 counts (refused in 0.28.0)", judge(3226, false), Verdict::Accept);
  check("bench 3472 counts (refused in 0.28.0)", judge(3472, false), Verdict::Accept);
  check("bench 3226 counts, sign flipped",       judge(-3226, false), Verdict::Accept);
  check("first floating zero 1011",              judge(1011, false), Verdict::Accept);
  check("ADC alone ~870",                        judge(870, false), Verdict::Accept);

  // The band edge, both signs.
  check("+4000 is inside",   judge(4000, false),  Verdict::Accept);
  check("-4000 is inside",   judge(-4000, false), Verdict::Accept);
  check("+4001 is refused",  judge(4001, false),  Verdict::Refuse);
  check("-4001 is refused",  judge(-4001, false), Verdict::Refuse);

  // What the guard exists for: a load on the shunt. 1 A through 100 uOhm x10
  // = 1 mV = ~6990 counts; a dome light (~0.7 A) is ~4900.
  check("1 A load (6990) refused",            judge(6990, false), Verdict::Refuse);
  check("dome light 0.7 A (4900) refused",    judge(4900, false), Verdict::Refuse);

  // `zero force` widens the band to the ceiling, and no further.
  check("1 A load, forced",                    judge(6990, true),   Verdict::AcceptForced);
  check("force inside the band is plain",      judge(3000, true),   Verdict::Accept);
  check("+14000 forced is at the ceiling",     judge(14000, true),  Verdict::AcceptForced);
  check("+14001 forced is refused",            judge(14001, true),  Verdict::RefuseCeiling);
  check("-20000 forced is refused",            judge(-20000, true), Verdict::RefuseCeiling);
  check("-20000 unforced names the ceiling",   judge(-20000, false), Verdict::RefuseCeiling);

  // 0.38.0 bench override (BLE 0x1B, no shunt installed): band AND ceiling
  // waived, any count stored. Chris's no-shunt bench read -1146.997 A apparent
  // on 0.37.0; at ~6990 counts/A that is about -8,017,500 counts, near the
  // ADS131M02's 24-bit rail (+/-8,388,608).
  check("override: 0 counts",                   judge(0, false, true),        Verdict::AcceptBenchOverride);
  check("override: inside the band",            judge(3226, false, true),     Verdict::AcceptBenchOverride);
  check("override: 1 A load, unforced",         judge(6990, false, true),     Verdict::AcceptBenchOverride);
  check("override: +14001, one past the ceiling", judge(14001, false, true),  Verdict::AcceptBenchOverride);
  check("override: -20000, forced too",         judge(-20000, true, true),    Verdict::AcceptBenchOverride);
  check("override: -1146.997 A apparent (-8017509)", judge(-8017509, false, true), Verdict::AcceptBenchOverride);
  check("override: the 24-bit rail (-8388608)", judge(-8388608, false, true), Verdict::AcceptBenchOverride);
  check("override: INT32_MIN (no magnitude overflow)", judge(INT32_MIN, false, true), Verdict::AcceptBenchOverride);
  check("override: INT32_MAX",                  judge(INT32_MAX, true, true), Verdict::AcceptBenchOverride);
  check("same -8017509 without it: RefuseCeiling", judge(-8017509, true),     Verdict::RefuseCeiling);
  check("default third arg is false (2-arg callers unchanged)", judge(14001, true), Verdict::RefuseCeiling);
  bool neverCeiling = true;
  for (int64_t c = -9000000; c <= 9000000; c += 997)
    if (judge((int32_t)c, false, true) == Verdict::RefuseCeiling || judge((int32_t)c, true, true) == Verdict::RefuseCeiling)
      neverCeiling = false;
  std::printf("%-58s %s\n", "override never reaches RefuseCeiling (-9e6..9e6 sweep)", neverCeiling ? "ok" : "FAIL");
  if (!neverCeiling) fails++;

  // Which verdicts write NVS.
  if (!stores(Verdict::Accept) || !stores(Verdict::AcceptForced) || !stores(Verdict::AcceptBenchOverride)
      || stores(Verdict::Refuse) || stores(Verdict::RefuseCeiling)) {
    std::printf("stores() mapping wrong  FAIL\n"); fails++;
  } else {
    std::printf("stores() mapping                                           ok\n");
  }

  std::printf("%s\n", fails ? "FAILED" : "all ok");
  return fails ? 1 : 0;
}
