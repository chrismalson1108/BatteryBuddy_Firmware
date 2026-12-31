// Crank diagnostics (0.50.0): the starter circuit, the commutator, cranking speed
// and compression balance, read off a start's stored waveform.
//   c++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib -o /tmp/cdv test/crankdiag_vectors.cpp && /tmp/cdv
//   (run from the repository root: it reads test/fixtures)
//
// Two kinds of input:
//   - the five REAL stored waveforms in test/fixtures (four healthy starts on two
//     cars, and 733a #79, the +1200 A rail fault). IN-SAMPLE: the thresholds were
//     set looking at these, so they show no false alarm, not accuracy;
//   - FAULTS THAT WERE MADE UP: injected into real start #75, or built from
//     nothing. No faulty start has been recorded, so nothing here shows that a
//     real arcing solenoid or a worn commutator looks like these.

#include "../src/CrankDiag.h"
#include "../src/CrankRecord.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using crankdiag::Result;

static int fails = 0;
static void yes(const char* what, bool ok) {
  if (!ok) fails++;
  std::printf("%-98s %s\n", what, ok ? "ok" : "FAIL");
}
static std::string readAll(const char* path) {
  std::ifstream f(path, std::ios::binary);
  std::stringstream s; s << f.rdbuf();
  std::string t = s.str(), out;
  for (char ch : t) if (ch != '\r') out += ch;
  return out;
}
static bool has(const std::string& s, const char* what) { return s.find(what) != std::string::npos; }

typedef std::vector<WaveformPoint> Wave;

// test/fixtures/crank_<dev>_<seq>.csv: a stored waveform (t_us, mv, da), as crankanalysis_vectors.cpp reads it.
static Wave loadWave(const char* name, uint16_t* pre) {
  Wave w;
  *pre = 0;
  const std::string paths[] = { std::string("test/fixtures/") + name, std::string("../test/fixtures/") + name };
  for (const std::string& p : paths) {
    FILE* f = std::fopen(p.c_str(), "r");
    if (!f) continue;
    char line[256];
    while (std::fgets(line, sizeof line, f)) {
      if (line[0] == '#' || line[0] == 't') continue;
      int t, mv, da;
      if (std::sscanf(line, "%d,%d,%d", &t, &mv, &da) != 3) continue;
      WaveformPoint q; q.v_mv = (uint16_t)mv; q.i_da = (int16_t)da;
      w.push_back(q);
      if (t < 0) ++*pre;
    }
    std::fclose(f);
    break;
  }
  return w;
}
static Result run(const Wave& w, uint16_t pre, uint32_t us = 256) { return crankdiag::analyse(w.data(), (uint16_t)w.size(), pre, us); }
static int at(uint16_t pre, double ms, uint32_t us = 256) { return (int)pre + (int)std::lround(ms * 1000.0 / us); }

static uint32_t g_rng = 99;
static double rnd() { g_rng = g_rng * 1664525u + 1013904223u; return (g_rng >> 8) / 16777216.0 - 0.5; }

/**
 * A made-up crank: 250 ms of key-on, an inrush, then `strokes` compression strokes
 * `periodMs` apart whose swing is `swingA` x factor[j % nf], then the starter lets go.
 */
static Wave makeCrank(uint16_t* pre, int strokes, double periodMs, const double* factor, int nf,
                      uint32_t us = 256, double noiseA = 2.0, double swingA = 60.0, double baseA = 140.0) {
  Wave w;
  *pre = (uint16_t)(250000 / us);
  const double dt = us / 1000.0;
  auto put = [&](double amps) {
    amps += noiseA * 2.0 * rnd();
    WaveformPoint q; q.i_da = (int16_t)std::lround(-amps * 10.0); q.v_mv = (uint16_t)std::lround(12600.0 - amps * 5.0);
    w.push_back(q);
  };
  for (int k = 0; k < *pre; ++k) put(6.0);
  for (double t = 0; t < 4.0; t += dt) put(6.0 + (800.0 - 6.0) * t / 4.0);              // the solenoid closes
  const double lead = 150.0;                                                         // the inrush dies away
  const double total = lead + strokes * periodMs;
  for (double t = 0; t < total; t += dt) {
    double a = baseA + (800.0 - baseA) * std::exp(-t / 35.0);
    if (t >= lead) {
      const int j = (int)((t - lead) / periodMs);
      const double ph = (t - lead) / periodMs - j;
      a += swingA * factor[j % nf] * 0.5 * (1.0 - std::cos(2.0 * 3.14159265358979 * ph));
    }
    put(a);
  }
  for (double t = 0; t < 120.0; t += dt) put(25.0);                                     // released: ignition and pump only
  return w;
}

int main() {
  std::puts("-- the real starts (test/fixtures): one closure each, nothing called a fault -----------------------");
  {
    uint16_t pre = 0;
    Wave w = loadWave("crank_733a_75.csv", &pre);
    yes("733a #75 loaded: 5447 points, 976 before the trigger", w.size() == 5447 && pre == 976);
    Result r = run(w, pre);
    yes("#75: a starter's inrush, 820 A, 4 ms before the trigger", r.valid && std::fabs(r.inrushA - 820.1f) < 0.2f && r.inrushMs == -4);
    yes("#75: one turn of the key, no restrike, no dropout", r.attempts == 1 && r.restrikes == 0 && r.dropouts == 0 && r.resolved);
    yes("#75: the starter let go 578 ms after the trigger", r.releaseMs > 560 && r.releaseMs < 590);
    yes("#75: three compression strokes, 122 ms apart (492 a minute; 246 rpm if it has 4 cylinders)",
        r.strokes == 3 && std::fabs(r.strokeMs - 122.0f) < 3.0f && std::fabs(crankdiag::strokesPerMinute(r) - 492.0f) < 12.0f);
    yes("#75: too few strokes to judge compression, and it says so", r.judged == 0 && r.weakestPct == 0 && (r.flags & crankdiag::kFlagFewStrokes) && !(r.flags & crankdiag::kFlagUneven));
    yes("#75: no fault flag", (r.flags & (crankdiag::kFlagRestrike | crankdiag::kFlagDropouts | crankdiag::kFlagUneven | crankdiag::kFlagNotResolved)) == 0);
    yes("#75: the first stroke is the big one (pushed from standstill): 177 % of the median", r.barCount == 3 && r.bars[0] > 150 && r.bars[1] == 100 && r.bars[2] < 100);
    std::printf("    #75: level %.0f A, strokes at %d, %d, %d ms, swings %u %u %u %%\n", r.levelA, (int)r.barMs[0], (int)r.barMs[1], (int)r.barMs[2], r.bars[0], r.bars[1], r.bars[2]);

    w = loadWave("crank_733a_1.csv", &pre); r = run(w, pre);
    yes("733a #1: one turn, no restrike, no dropout, 2 strokes", r.valid && r.attempts == 1 && r.restrikes == 0 && r.dropouts == 0 && r.strokes == 2 && r.flags == crankdiag::kFlagFewStrokes);
    w = loadWave("crank_7402_9.csv", &pre); r = run(w, pre);
    yes("7402 #9: one turn, no restrike, no dropout, 4 strokes 148 ms apart", r.valid && r.attempts == 1 && r.restrikes == 0 && r.dropouts == 0 && r.strokes == 4 && std::fabs(r.strokeMs - 148.5f) < 3.0f && r.flags == crankdiag::kFlagFewStrokes);
    w = loadWave("crank_7402_4.csv", &pre); r = run(w, pre, 1024);
    yes("7402 #4 (1.024 ms a point): the key was turned TWICE, 1.1 s apart - two attempts, not a restrike", r.valid && r.attempts == 2 && r.restrikes == 0);
    yes("...its strokes are read off the longer, second attempt: 5 of them, 137 ms apart", r.strokes == 5 && std::fabs(r.strokeMs - 136.7f) < 3.0f && r.barMs[0] > 2000);
    yes("...and dropouts were not looked for: the record is too coarse", !r.resolved && r.dropouts == 0 && (r.flags & crankdiag::kFlagNotResolved));
    w = loadWave("crank_733a_79.csv", &pre); r = run(w, pre, 2048);
    yes("733a #79 (+1200 A INTO the battery, the rail fault): not a start, nothing reported", !r.valid && r.flags == 0 && r.attempts == 0);
  }

  std::puts("\n-- a chattering or arcing solenoid, INJECTED into real start #75 -----------------------------------------");
  {
    uint16_t pre = 0;
    const Wave real = loadWave("crank_733a_75.csv", &pre);
    // The circuit opens for `gapMs`, then closes on a turning motor: a smaller inrush that dies away.
    auto open = [&](Wave& w, double fromMs, double gapMs) {
      const int a = at(pre, fromMs), b = at(pre, fromMs + gapMs);
      for (int k = a; k < b; ++k) w[k].i_da = (int16_t)(-250 + (int)(20 * rnd()));
      for (int k = b; k < b + at(0, 30.0); ++k) {
        const double extra = 3000.0 * std::exp(-(k - b) * 0.256 / 8.0);
        w[k].i_da = (int16_t)(w[k].i_da - (int)extra);
      }
    };
    Wave w = real; open(w, 200.0, 40.0);
    Result r = run(w, pre);
    yes("the circuit opens for 40 ms and closes again: one restrike, still one turn of the key", r.valid && r.restrikes == 1 && r.attempts == 1 && (r.flags & crankdiag::kFlagRestrike));
    w = real; open(w, 150.0, 25.0); open(w, 260.0, 25.0); open(w, 370.0, 25.0);
    r = run(w, pre);
    yes("three times: three restrikes", r.restrikes == 3 && r.attempts == 1);
    w = real; open(w, 200.0, 1.0);
    r = run(w, pre);
    yes("open for only 1 ms: not a restrike (under 2 ms)", r.restrikes == 0);
    yes("...it is counted as a dropout instead", r.dropouts == 1);
    w = real;
    for (int k = at(pre, 300.0); k < at(pre, 300.0) + 40; ++k) w[k].i_da = (int16_t)(w[k].i_da * 0.5);
    r = run(w, pre);
    yes("the current halves for 10 ms and comes back: neither (it never opened, and it is too long for a dropout)", r.restrikes == 0 && r.dropouts == 0);
  }

  std::puts("\n-- commutator dropouts, INJECTED into real start #75 ---------------------------------------------------");
  {
    uint16_t pre = 0;
    const Wave real = loadWave("crank_733a_75.csv", &pre);
    auto notch = [&](Wave& w, double everyMs, int samples, double depth) {
      int count = 0;
      for (double t = 120.0; t < 520.0; t += everyMs) {
        const int a = at(pre, t);
        for (int k = a; k < a + samples; ++k) w[k].i_da = (int16_t)(w[k].i_da * depth);
        ++count;
      }
      return count;
    };
    Wave w = real; int n = notch(w, 15.0, 2, 0.4);
    Result r = run(w, pre);
    yes("a 0.5 ms notch to 40 % every 15 ms: every one counted", r.dropouts == n && n == 27 && (r.flags & crankdiag::kFlagDropouts));
    yes("...and none of it called a restrike or another turn of the key", r.restrikes == 0 && r.attempts == 1);
    w = real; n = notch(w, 40.0, 1, 0.5);
    r = run(w, pre);
    yes("one conversion at 50 % every 40 ms: counted", r.dropouts == n && n == 10);
    w = real; notch(w, 15.0, 2, 0.7);
    r = run(w, pre);
    yes("the same 27 notches only down to 70 %: one or two register, no fault called (the limit: a notch must lose 40 %)",
        r.dropouts <= 2 && !(r.flags & crankdiag::kFlagDropouts));
    w = real; n = notch(w, 250.0, 2, 0.4);
    r = run(w, pre);
    yes("two notches in the whole start: counted, not called a fault (fewer than three)", r.dropouts == 2 && n == 2 && !(r.flags & crankdiag::kFlagDropouts));
    g_rng = 4; w = real;
    for (WaveformPoint& p : w) p.i_da = (int16_t)(p.i_da + (int)(80 * rnd()));
    r = run(w, pre);
    yes("8 A of noise on every point of the real start: still no dropout, no restrike, 3 strokes", r.dropouts == 0 && r.restrikes == 0 && r.strokes == 3);
  }

  std::puts("\n-- cranking speed and compression, on MADE-UP long cranks -------------------------------------------------");
  {
    uint16_t pre = 0;
    const double even[] = { 1.0 };
    g_rng = 11;
    Wave w = makeCrank(&pre, 12, 120.0, even, 1);
    Result r = run(w, pre);
    yes("12 even strokes 120 ms apart: 12 found, 120 ms (500 a minute; 250 rpm on 4 cylinders)", r.valid && r.strokes == 12 && std::fabs(r.strokeMs - 120.0f) < 2.0f);
    yes("...10 judged (the first and last left out), the weakest within 10 % of the median, nothing flagged", r.judged == 10 && r.weakestPct >= 90 && r.weakStride == 0 && r.flags == 0);
    yes("...one closure, no dropout", r.attempts == 1 && r.restrikes == 0 && r.dropouts == 0);
    const double weak4[] = { 1.0, 1.0, 0.5, 1.0 };
    w = makeCrank(&pre, 12, 120.0, weak4, 4); r = run(w, pre);
    yes("one cylinder of four at half the swing: the weakest stroke is about 50 %, and it is flagged", r.strokes == 12 && r.weakestPct >= 42 && r.weakestPct <= 58 && (r.flags & crankdiag::kFlagUneven));
    yes("...every fourth stroke: one weak cylinder of four", r.weakStride == 4);
    yes("...the bars show it: strokes 3, 7 and 11 low, the rest near 100 %", r.barCount == 12 && r.bars[2] < 60 && r.bars[6] < 60 && r.bars[10] < 60 && r.bars[4] > 85 && r.bars[5] > 85);
    const double weak6[] = { 1.0, 1.0, 1.0, 0.5, 1.0, 1.0 };
    w = makeCrank(&pre, 15, 100.0, weak6, 6); r = run(w, pre);
    yes("one of six, 15 strokes 100 ms apart: every sixth, 100 ms", r.strokes == 15 && r.weakStride == 6 && std::fabs(r.strokeMs - 100.0f) < 2.0f && (r.flags & crankdiag::kFlagUneven));
    const double one[] = { 1.0, 1.0, 1.0, 1.0, 0.5, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0 };
    w = makeCrank(&pre, 12, 120.0, one, 12); r = run(w, pre);
    yes("one weak stroke that never repeats: flagged, but no cylinder count claimed", (r.flags & crankdiag::kFlagUneven) && r.weakStride == 0);
    const double mild[] = { 1.0, 1.0, 0.85, 1.0 };
    w = makeCrank(&pre, 12, 120.0, mild, 4); r = run(w, pre);
    yes("one cylinder 15 % down: reported (85 %), NOT flagged (the line is 75 %)", r.weakestPct >= 78 && r.weakestPct <= 92 && !(r.flags & crankdiag::kFlagUneven) && r.weakStride == 0);
    w = makeCrank(&pre, 7, 120.0, weak4, 4); r = run(w, pre);
    yes("the same weak cylinder in a 7-stroke crank: NOT judged (eight are needed)", r.strokes == 7 && r.judged == 0 && r.weakestPct == 0 && (r.flags & crankdiag::kFlagFewStrokes) && !(r.flags & crankdiag::kFlagUneven));
    w = makeCrank(&pre, 12, 240.0, even, 1, 512); r = run(w, pre, 512);
    yes("a 3 s crank stored at 512 us a point: strokes still read (240 ms), dropouts not looked for",
        r.strokes == 12 && std::fabs(r.strokeMs - 240.0f) < 3.0f && !r.resolved && (r.flags & crankdiag::kFlagNotResolved));
    g_rng = 21; w = makeCrank(&pre, 12, 120.0, even, 1, 256, 12.0); r = run(w, pre);
    yes("the even crank under 12 A of noise: still 12 strokes, none flagged", r.strokes == 12 && !(r.flags & crankdiag::kFlagUneven) && r.dropouts == 0);
  }

  std::puts("\n-- what is not a start ------------------------------------------------------------------------------");
  {
    Wave w(2000);
    for (WaveformPoint& p : w) { p.v_mv = 12600; p.i_da = -60; }
    yes("6 A for half a second: not a start", !run(w, 976).valid);
    for (WaveformPoint& p : w) { p.v_mv = 12000; p.i_da = -1200; }
    yes("120 A steady: not a starter (under 150 A)", !run(w, 976).valid);
    yes("no points, a null pointer, a zero width: nothing, and no crash",
        !crankdiag::analyse(w.data(), 0, 0, 256).valid && !crankdiag::analyse(nullptr, 100, 0, 256).valid && !crankdiag::analyse(w.data(), 2000, 0, 0).valid);
    for (size_t k = 0; k < w.size(); ++k) w[k].i_da = (int16_t)(k == 1000 ? -9000 : -60);
    yes("one 900 A sample in a flat record: an inrush with nothing after it, and no stroke", run(w, 976).strokes == 0 && run(w, 976).restrikes == 0);
  }

  std::puts("\n-- the eight bytes kept with each crank record --------------------------------------------------------");
  {
    uint16_t pre = 0;
    const double weak4[] = { 1.0, 1.0, 0.5, 1.0 };
    g_rng = 11;
    const Wave w = makeCrank(&pre, 12, 120.0, weak4, 4);
    const Result r = run(w, pre);
    uint8_t b[crankdiag::kStoredBytes];
    crankdiag::store(r, b);
    const Result q = crankdiag::load(b);
    yes("stored and read back: the counts, the period to 0.1 ms, the weakest stroke, the stride, the flags",
        q.valid && q.attempts == r.attempts && q.restrikes == r.restrikes && q.dropouts == r.dropouts && q.strokes == r.strokes
        && std::fabs(q.strokeMs - r.strokeMs) < 0.06f && q.weakestPct == r.weakestPct && q.weakStride == r.weakStride && q.flags == r.flags && q.resolved);
    yes("the bars are not kept", q.barCount == 0);
    uint8_t zero[crankdiag::kStoredBytes] = { 0 };
    yes("eight zero bytes (a record from before 0.50.0): nothing recorded", !crankdiag::load(zero).valid);
    crankdiag::store(crankdiag::none(), b);
    yes("a record that was not a start stores eight zeros", std::memcmp(b, zero, sizeof b) == 0);
    Result big = r; big.attempts = 40; big.restrikes = 99; big.strokeMs = 9000.0f;
    crankdiag::store(big, b);
    yes("counts past 15 and a period past 6.5 s saturate", crankdiag::load(b).attempts == 15 && crankdiag::load(b).restrikes == 15 && std::fabs(crankdiag::load(b).strokeMs - 6553.5f) < 0.01f);
    yes("it is CrankMeta's own spare room: eight bytes, and the record keeps its 96", sizeof(((CrankMeta*)0)->reserved) == crankdiag::kStoredBytes && sizeof(CrankMeta) == 96);
  }

  std::puts("\n-- wiring (source text) -----------------------------------------------------------------------------");
  {
    const std::string smp = readAll("src/Sampler.cpp"), sh = readAll("scripts/run_host_tests.sh");
    yes("Sampler.cpp and run_host_tests.sh readable", !smp.empty() && !sh.empty());
    // RE-PINNED (fourth review, 0.50.0): this pinned the call that RETURNED the result by value, into a local of
    // finishCrank() - where it sat on the sampler task's 4 KB stack through Store.saveCrank(), the deepest point
    // of that stack, on a path 0.30.2 already had to take a buffer off.
    yes("the sampler analyses the record it has just finished, on its own static scratch, INTO a static result, and keeps the eight bytes in it",
        has(smp, "crankdiag::analyseInto(g_live.wave, g_live.points, g_live.pre_points, g_live.bucket_us, &g_diag_work, &g_diag_now);")
        && has(smp, "static crankdiag::Work g_diag_work;") && has(smp, "static crankdiag::Result g_diag_now;")
        && has(smp, "crankdiag::store(g_diag_now, g_live.reserved);"));
    const size_t fc = smp.find("void finishCrank() {");
    const std::string fin = fc == std::string::npos ? std::string() : smp.substr(fc, smp.find("\n}\n", fc) - fc);
    yes("...and finishCrank() holds no crankdiag::Result of its own", !fin.empty() && !has(fin, "crankdiag::Result ") && !has(fin, "= crankdiag::analyse("));
    {
      uint16_t pre = 0;
      const Wave w = loadWave("crank_733a_1.csv", &pre);
      crankdiag::Work wk1, wk2;
      const Result byValue = crankdiag::analyse(w.data(), (uint16_t)w.size(), pre, 256, &wk1);
      Result into; std::memset(&into, 0xA5, sizeof into);
      crankdiag::analyseInto(w.data(), (uint16_t)w.size(), pre, 256, &wk2, &into);
      yes("analyseInto() fills the caller's result exactly as analyse() returns it, on a real start",
          !w.empty() && byValue.valid && std::memcmp(&byValue, &into, sizeof into) == 0);
      Result bad; std::memset(&bad, 0xA5, sizeof bad);
      crankdiag::analyseInto(nullptr, 100, 0, 256, &wk2, &bad);
      yes("...and leaves a clean 'nothing found' in it when there is nothing to analyse", !bad.valid && bad.flags == 0 && bad.releaseMs == INT32_MIN);
    }
    yes("CrankDiag.h is in the gnu++11 header check", has(sh, "src/CrankDiag.h"));
  }

  std::printf("\n%s\n", fails ? "CRANKDIAG VECTORS: FAIL" : "CRANKDIAG VECTORS: PASS");
  return fails ? 1 : 0;
}
