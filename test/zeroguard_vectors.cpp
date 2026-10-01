// When is a current zero an offset, and when is it current?
//   c++ -std=c++17 -O1 -Wall -I src -o /tmp/zg test/zeroguard_vectors.cpp && /tmp/zg
//
// The rows below are the bench of 2026-10-01: a shunt on a desk, nothing on its
// lugs, so every one of these zeros is an OFFSET. The 0.28.0 band (2000 counts)
// refused all three, and the board read about 0.3 A for ever. They must store.
#include "../src/ZeroGuard.h"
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

  // Which verdicts write NVS.
  if (!stores(Verdict::Accept) || !stores(Verdict::AcceptForced)
      || stores(Verdict::Refuse) || stores(Verdict::RefuseCeiling)) {
    std::printf("stores() mapping wrong  FAIL\n"); fails++;
  } else {
    std::printf("stores() mapping                                           ok\n");
  }

  std::printf("%s\n", fails ? "FAILED" : "all ok");
  return fails ? 1 : 0;
}
