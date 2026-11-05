// SamplerBudget.h - the bound that keeps core 1 for loopTask (0.45.3, stage C).
//   g++ -std=gnu++17 -I src test/samplerbudget_vectors.cpp -o /tmp/sb && /tmp/sb
#include <cstdio>
#include "SamplerBudget.h"

static int fails = 0;
static void boolv(const char *what, bool got, bool want = true) {
  const bool ok = got == want;
  if (!ok) ++fails;
  std::printf("%s %s\n", ok ? "ok  " : "FAIL", what);
}

int main() {
  using namespace sbudget;
  std::puts("-- blocked() --");
  boolv("a 2 us wait took a pending notification: not blocked", blocked(2), false);
  boolv("a wait of kBlockedUs counts as blocked", blocked(kBlockedUs));
  boolv("a 100 us wait for DRDY blocked", blocked(100));

  std::puts("-- overBudget() --");
  boolv("1999 us since the last block: still within", overBudget(1999, 0), false);
  boolv("2000 us since the last block: yield", overBudget(2000, 0));
  boolv("across micros() wrapping (0xFFFFFF00 -> 0x700): 2048 us, yield", overBudget(0x700u, 0xFFFFFF00u));
  boolv("across the wrap, 512 us: within", overBudget(0x100u, 0xFFFFFF00u), false);
  boolv("the bound is 2 ms and the yield at least one whole tick",
        kMaxBusyUs == 2000 && kYieldTicks >= 2);

  std::puts("-- PassStats --");
  PassStats p;
  boolv("empty: mean 0, no division", p.meanUs() == 0 && p.passes == 0);
  p.add(100, true); p.add(140, false); p.add(60, true);
  boolv("three passes: mean 100, max 140, one never blocked",
        p.passes == 3 && p.meanUs() == 100 && p.maxUs == 140 && p.unblocked == 1);
  PassStats q;
  for (int i = 0; i < 1000000; ++i) q.add(4000, false);
  boolv("a million 4 ms passes do not overflow the sum", q.meanUs() == 4000 && q.unblocked == 1000000);

  std::printf("\n%s (%d failures)\n", fails ? "FAILED" : "all ok", fails);
  return fails ? 1 : 0;
}
