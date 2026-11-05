// The same rests through origin/main's OcvWindows.h (before this change): what it published, when.
// Build it against main's headers, NOT src/: put `git show origin/main:src/OcvWindows.h` and
// `git show origin/main:src/Estimate.h` in a directory of their own and pass that as -I.
#include "OcvWindows.h"
#include <cstdio>
int main(int, char** argv) {
  FILE* f = std::fopen(argv[1], "r"); char line[256]; ocvw::Windows w; int lm = 0; long ep = 0;
  while (std::fgets(line, sizeof line, f)) {
    if (line[0] == 'R') { if (ep) std::printf("\n"); char dev[32]; float gt; long rs; std::sscanf(line, "R,%31[^,],%ld,%f,%ld", dev, &ep, &gt, &rs); w.reset(); lm = 0; std::printf("%ld gt %.4f:", ep, gt); continue; }
    unsigned ms; float v; int wt; std::sscanf(line, "S,%u,%f,%d", &ms, &v, &wt);
    for (int k = 0; k < wt; k++) { w.add(ms, v); const ocvw::Result r = w.evaluate(v);
      if ((int)r.method != lm && r.method != ocvw::Method::None) { std::printf(" m%d@%umin=%.4f", (int)r.method, ms / 60000, r.volts); lm = (int)r.method; } }
  }
  std::printf("\n");
}
