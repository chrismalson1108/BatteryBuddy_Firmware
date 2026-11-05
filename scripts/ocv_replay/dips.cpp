// Every bin the dip filter replaced in the real rests: when, how deep, what replaced it.
//   g++ -std=gnu++17 -O1 -I src scripts/ocv_replay/dips.cpp -o /tmp/dips && /tmp/dips rests.csv
#include "RestDespike.h"
#include <cstdio>
#include <cstdlib>
#include <vector>
int main(int argc, char** argv) {
  FILE* f = std::fopen(argv[1], "r"); char line[256]; long epoch = 0;
  despike::Filter flt; std::vector<despike::Bin> in;
  auto report = [&]() {
    // out() sees each bin once; a replaced one has a different sum than the one pushed
    size_t i = 0;
    for (const despike::Bin& b : in) {
      flt.push(b, [&](const despike::Bin& o, double) {
        for (const despike::Bin& x : in) if (x.tMs == o.tMs && x.sum != o.sum)
          std::printf("%ld  t=%6.1f min  measured %.4f  replaced by %.4f  (%+.1f mV)\n", epoch, o.tMs / 60000.0, x.mean(), o.mean(), (x.mean() - o.mean()) * 1000);
      });
      ++i;
    }
    std::printf("%ld  removed %u bins\n", epoch, flt.removedBins());
    flt.reset(); in.clear();
  };
  while (std::fgets(line, sizeof line, f)) {
    if (line[0] == 'R') { if (!in.empty()) report(); char dev[32]; float gt; long rs; std::sscanf(line, "R,%31[^,],%ld,%f,%ld", dev, &epoch, &gt, &rs); continue; }
    unsigned ms; float v; int wt; std::sscanf(line, "S,%u,%f,%d", &ms, &v, &wt);
    if (ms < 300000u) continue;                     // the filter starts after the settle
    despike::Bin b; b.tMs = ms - ms % despike::kBinMs; b.sum = (double)v * wt; b.n = wt; in.push_back(b);
  }
  report();
}
