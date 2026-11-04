// Replays real logged rests through the REAL src/OcvWindows.h, as main.cpp drives it.
// Each logged row is fed `weight` times at its own timestamp (weight = seconds to the next
// row), so a window mean is the time-weighted mean the board's loop-rate stream gives,
// and the dip filter sees one 10 s bin per logged row - the log's own granularity.
//   g++ -std=gnu++17 -O1 -I src scripts/ocv_replay/replay.cpp -o /tmp/replay && /tmp/replay rests.csv > replay_results.csv
#include "OcvWindows.h"
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

struct S { uint32_t ms; float v; int w; };
struct Rest { std::string dev; long epoch; float gt; long restS; std::vector<S> s; };

static double g_maxPct; static int g_fallback;
struct Pub { int method, horizon; float volts, unc, v0, v1, v2; uint32_t atMs; };

static std::vector<Pub> run(const Rest& r, bool despike, uint32_t* removed, float hv[ocvw::kHorizons], float hu[ocvw::kHorizons]) {
  ocvw::Windows w;
  w.setDespike(despike);
  std::vector<Pub> pubs;
  int lastM = 0, lastH = -1;
  for (int h = 0; h < ocvw::kHorizons; h++) hv[h] = hu[h] = NAN;
  for (const S& x : r.s) {
    for (int k = 0; k < x.w; k++) {
      const uint32_t ms = x.ms;                                // every copy in the row's own 10 s bin
      w.add(ms, x.v);
      const ocvw::Result o = w.evaluate(x.v);
      if (o.method == ocvw::Method::None) continue;
      if ((int)o.method != lastM || (int)o.horizon != lastH) {
        pubs.push_back({(int)o.method, (int)o.horizon, o.volts, o.uncertainty, o.v0, o.v1, o.v2, ms});
        lastM = (int)o.method; lastH = o.horizon;
      }
    }
  }
  for (int h = 1; h < ocvw::kHorizons; h++) { float p, u; if (w.project((uint8_t)h, &p, &u)) { hv[h] = p; hu[h] = u; } }
  const ocvw::Result f = w.evaluate(NAN);
  (void)f;
  *removed = w.despikedBins();
  g_maxPct = 0; g_fallback = 0;
  for (int h = 0; h < ocvw::kHorizons; h++) for (int k = 0; k < 3; k++) if (w.samples(h, k)) {
    const double pct = 100.0 * w.replaced(h, k) / w.samples(h, k);
    if (pct > g_maxPct) g_maxPct = pct;
    if (pct > despike::kMaxReplacedPct) g_fallback++;
  }
  return pubs;
}

int main(int argc, char** argv) {
  FILE* f = std::fopen(argv[1], "r");
  std::vector<Rest> rests;
  char line[256];
  while (std::fgets(line, sizeof line, f)) {
    if (line[0] == 'R') {
      Rest r; char dev[32]; std::sscanf(line, "R,%31[^,],%ld,%f,%ld", dev, &r.epoch, &r.gt, &r.restS); r.dev = dev; rests.push_back(r);
    } else if (line[0] == 'S') {
      S s; unsigned ms; std::sscanf(line, "S,%u,%f,%d", &ms, &s.v, &s.w); s.ms = ms; rests.back().s.push_back(s);
    }
  }
  std::printf("dev,epoch,gt,rest_h,pipeline,removed_bins,max_replaced_pct,windows_raw_fallback,h65_method,h65_volts,h65_err_mV,P2h,P4h,P6h,P8h,P10h,U2h,U4h,U6h,U8h,U10h,first_pub,publishes\n");
  for (const Rest& r : rests) {
    for (int d = 0; d < 2; d++) {
      uint32_t removed = 0; float hv[ocvw::kHorizons], hu[ocvw::kHorizons];
      const std::vector<Pub> pubs = run(r, d == 1, &removed, hv, hu);
      // the 65-minute result as published (method 1 or 3), if any
      int m65 = 0; float v65 = NAN;
      for (const Pub& p : pubs) if (p.method == 1 || p.method == 3) { m65 = p.method; v65 = p.volts; }
      std::printf("%s,%ld,%.4f,%.2f,%s,%u,%.1f,%d,%d,%.4f,%.1f", r.dev.c_str(), r.epoch, r.gt, r.restS / 3600.0, d ? "new" : "old", removed, g_maxPct, g_fallback, m65, v65, (v65 - r.gt) * 1000);
      for (int h = 1; h < ocvw::kHorizons; h++) std::printf(",%.1f", (hv[h] - r.gt) * 1000);
      for (int h = 1; h < ocvw::kHorizons; h++) std::printf(",%.1f", hu[h] * 1000);
      std::printf(",%s,", pubs.empty() ? "none" : (std::to_string(pubs[0].atMs / 60000) + "min").c_str());
      for (const Pub& p : pubs) std::printf("m%d/h%d@%umin=%.4f ", p.method, p.horizon, p.atMs / 60000, p.volts);
      std::printf("\n");
    }
  }
}
