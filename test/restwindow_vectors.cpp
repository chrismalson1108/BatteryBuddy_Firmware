// The crank baseline, asserted against FOUR REAL CRANKS Luke recorded on
// 2026-09-29 (device 441d644f733a, firmware 0.23.0). Not reasoned about - the
// pre-trigger samples below were read back out of the database.
//   c++ -std=c++17 -O1 -Wall -o /tmp/rw test/restwindow_vectors.cpp && /tmp/rw
//
// WHAT THIS EXISTS TO STOP. v_rest used to be a 3.01 s EMA. Cranks 1 and 2 are
// SIX SECONDS apart, so crank 2's baseline was still decaying from crank 1 and
// published 12.534 V where the terminal was actually at 12.425 V. 109 mV of
// filter lag, straight into dV/dI and therefore into state of health. The three
// clean starts must stay put - a fix that moved them would be a new defect.
#include "../src/RestWindow.h"
#include <cstdio>
#include <cmath>

static int fails = 0;
static void near(const char* what, double got, double want, double tol) {
  const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%-58s got %9.4f want %9.4f %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static void yes(const char* what, bool got, bool want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-58s got %-5s want %-5s %s\n", what, got ? "true" : "false",
              want ? "true" : "false", ok ? "ok" : "FAIL");
}

// crank seq1: the 128 oldest pre-trigger samples, as recorded.
static const WaveformPoint kPre1[128] = {{12706,-3}, {12705,-2}, {12705,-2}, {12706,-1}, {12709,-2}, {12710,-3}, {12711,-3}, {12711,-2}, {12711,-2}, {12711,-3}, {12711,-3}, {12711,-3}, {12711,-1}, {12711,-2}, {12711,-2}, {12711,-2}, {12711,-3}, {12711,-3}, {12711,-2}, {12711,-4}, {12711,-4}, {12711,-3}, {12711,-2}, {12711,-2}, {12711,-2}, {12711,-3}, {12711,-2}, {12711,-2}, {12711,-3}, {12711,-1}, {12711,-2}, {12711,-3}, {12711,-2}, {12711,-2}, {12711,-3}, {12711,-3}, {12711,-3}, {12711,-3}, {12711,-2}, {12711,-2}, {12710,-3}, {12710,-3}, {12711,-3}, {12711,-2}, {12711,-3}, {12711,-2}, {12711,-2}, {12711,-2}, {12711,-2}, {12711,-3}, {12711,-3}, {12711,-2}, {12711,-3}, {12711,-2}, {12711,-3}, {12711,-2}, {12711,-2}, {12711,-3}, {12711,-2}, {12711,-3}, {12711,-3}, {12711,-3}, {12711,-3}, {12711,-2}, {12711,-2}, {12711,-3}, {12711,-2}, {12711,-2}, {12711,-1}, {12711,-2}, {12711,-2}, {12711,-2}, {12711,-1}, {12711,-2}, {12711,-2}, {12711,-2}, {12711,-2}, {12711,-2}, {12711,-2}, {12711,-3}, {12711,-2}, {12711,-3}, {12711,-3}, {12711,-3}, {12711,-3}, {12711,-3}, {12711,-3}, {12711,-2}, {12711,-2}, {12711,-2}, {12711,-3}, {12711,-2}, {12711,-2}, {12711,-3}, {12711,-3}, {12711,-2}, {12711,-2}, {12711,-2}, {12711,-3}, {12711,-2}, {12711,-2}, {12710,-2}, {12706,-3}, {12705,-2}, {12706,-2}, {12706,-2}, {12706,-1}, {12706,-3}, {12706,-2}, {12706,-2}, {12706,-3}, {12705,-3}, {12706,-2}, {12706,-2}, {12706,-2}, {12706,-2}, {12706,-2}, {12706,-3}, {12705,-2}, {12705,-2}, {12705,-2}, {12709,-3}, {12710,-3}, {12710,-2}, {12711,-3}, {12711,-3}, {12711,-2}, {12711,-1}};

// crank seq2: the 128 oldest pre-trigger samples, as recorded.
static const WaveformPoint kPre2[128] = {{12419,-143}, {12419,-142}, {12424,-133}, {12429,-121}, {12432,-116}, {12432,-115}, {12433,-114}, {12432,-117}, {12427,-127}, {12427,-129}, {12429,-124}, {12428,-126}, {12427,-127}, {12427,-127}, {12427,-128}, {12428,-125}, {12428,-126}, {12427,-128}, {12428,-126}, {12428,-125}, {12426,-128}, {12424,-133}, {12424,-133}, {12426,-128}, {12423,-134}, {12423,-134}, {12426,-126}, {12426,-126}, {12429,-122}, {12432,-116}, {12433,-114}, {12433,-113}, {12430,-120}, {12429,-122}, {12430,-121}, {12430,-123}, {12428,-125}, {12424,-134}, {12422,-136}, {12422,-135}, {12418,-144}, {12421,-141}, {12428,-123}, {12431,-117}, {12432,-116}, {12432,-114}, {12431,-116}, {12430,-120}, {12425,-129}, {12422,-128}, {12421,-124}, {12421,-126}, {12422,-125}, {12421,-126}, {12423,-124}, {12425,-118}, {12420,-128}, {12419,-132}, {12422,-125}, {12420,-127}, {12419,-133}, {12419,-133}, {12421,-128}, {12422,-127}, {12418,-134}, {12415,-131}, {12415,-125}, {12417,-122}, {12420,-115}, {12422,-114}, {12427,-114}, {12425,-114}, {12416,-124}, {12415,-126}, {12417,-121}, {12416,-124}, {12415,-132}, {12416,-136}, {12420,-136}, {12421,-137}, {12420,-141}, {12426,-130}, {12431,-117}, {12432,-115}, {12432,-115}, {12431,-117}, {12430,-120}, {12429,-122}, {12425,-131}, {12425,-132}, {12426,-128}, {12427,-126}, {12427,-128}, {12428,-124}, {12431,-117}, {12430,-119}, {12424,-132}, {12425,-131}, {12426,-129}, {12424,-133}, {12423,-133}, {12425,-128}, {12426,-126}, {12425,-129}, {12422,-134}, {12424,-132}, {12428,-122}, {12431,-116}, {12432,-115}, {12433,-115}, {12433,-114}, {12431,-117}, {12426,-128}, {12427,-129}, {12428,-124}, {12424,-131}, {12422,-137}, {12422,-137}, {12422,-138}, {12423,-134}, {12424,-131}, {12428,-123}, {12432,-115}, {12432,-115}, {12431,-117}, {12429,-121}, {12429,-121}, {12428,-123}};

// crank seq3: the 128 oldest pre-trigger samples, as recorded.
static const WaveformPoint kPre3[128] = {{12733,0}, {12733,-1}, {12734,-1}, {12733,-1}, {12733,-1}, {12733,0}, {12731,0}, {12728,-1}, {12728,0}, {12728,0}, {12728,0}, {12728,0}, {12728,0}, {12728,-1}, {12728,0}, {12728,0}, {12728,0}, {12728,-1}, {12728,0}, {12728,0}, {12728,-1}, {12729,0}, {12728,0}, {12727,0}, {12727,-1}, {12729,-1}, {12732,-1}, {12733,-2}, {12733,-2}, {12733,0}, {12733,0}, {12733,0}, {12733,0}, {12734,-2}, {12733,-1}, {12733,-1}, {12733,-1}, {12733,-1}, {12733,-1}, {12733,-1}, {12733,-1}, {12734,-1}, {12733,-1}, {12734,-1}, {12733,-1}, {12733,-1}, {12734,-1}, {12733,-1}, {12733,0}, {12734,-1}, {12733,-1}, {12733,-1}, {12733,-1}, {12733,-1}, {12733,-1}, {12733,-2}, {12733,-1}, {12733,0}, {12734,-1}, {12733,-1}, {12733,-1}, {12734,-1}, {12733,-1}, {12734,-2}, {12734,-1}, {12733,-1}, {12734,-1}, {12733,0}, {12733,0}, {12733,0}, {12733,-1}, {12733,-1}, {12733,0}, {12733,-1}, {12734,-1}, {12734,-1}, {12733,-1}, {12733,-2}, {12733,-1}, {12733,-2}, {12734,-1}, {12733,-1}, {12733,0}, {12733,-1}, {12733,-2}, {12733,-2}, {12733,-2}, {12733,-1}, {12734,0}, {12734,0}, {12734,0}, {12734,-1}, {12734,-1}, {12734,-1}, {12733,-2}, {12733,-2}, {12733,-1}, {12733,-2}, {12733,-1}, {12733,-1}, {12733,-1}, {12733,-2}, {12733,-1}, {12733,-1}, {12733,-2}, {12733,-2}, {12733,-1}, {12733,-2}, {12733,-2}, {12733,-2}, {12733,-2}, {12733,-1}, {12733,-2}, {12733,-2}, {12727,-12}, {12695,-77}, {12709,-56}, {12727,-9}, {12728,-7}, {12728,-8}, {12729,-6}, {12730,-4}, {12731,-3}, {12730,-1}, {12727,-1}, {12726,-1}, {12726,-2}, {12726,-4}};

// crank seq4: the 128 oldest pre-trigger samples, as recorded.
static const WaveformPoint kPre4[128] = {{12394,-14}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-16}, {12394,-15}, {12393,-15}, {12390,-15}, {12389,-15}, {12389,-14}, {12389,-15}, {12389,-15}, {12389,-15}, {12389,-15}, {12389,-15}, {12389,-15}, {12389,-14}, {12389,-15}, {12389,-14}, {12389,-14}, {12389,-15}, {12389,-15}, {12389,-14}, {12387,-14}, {12387,-15}, {12389,-14}, {12392,-16}, {12394,-16}, {12394,-16}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12395,-15}, {12395,-16}, {12394,-16}, {12394,-15}, {12394,-14}, {12394,-14}, {12395,-15}, {12395,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12395,-16}, {12395,-15}, {12395,-15}, {12394,-16}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-16}, {12394,-15}, {12394,-15}, {12394,-16}, {12394,-15}, {12394,-15}, {12395,-15}, {12395,-14}, {12395,-14}, {12395,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12395,-14}, {12394,-14}, {12394,-15}, {12394,-15}, {12395,-15}, {12394,-15}, {12394,-15}, {12395,-15}, {12395,-14}, {12395,-13}, {12394,-14}, {12394,-14}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-14}, {12394,-14}, {12394,-15}, {12395,-14}, {12395,-15}, {12394,-15}, {12394,-16}, {12394,-16}, {12394,-16}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-15}, {12394,-14}, {12394,-16}, {12394,-15}, {12394,-14}, {12394,-15}, {12394,-16}, {12394,-16}, {12394,-16}, {12394,-15}, {12394,-15}, {12394,-15}, {12393,-15}, {12390,-14}, {12388,-15}, {12389,-15}};

int main() {
  std::printf("--- what the pre-trigger window says the terminal was doing ---\n");
  float a = NAN;

  // seq1: EMA published 12.6940 V, flags 6
  a = NAN;
  near("seq1 rest from pre-window", restFromPreWindow(kPre1, 128, &a), 12.7102, 0.002);
  near("seq1 mean current over that window", a, -0.241, 0.02);
  yes ("seq1 load gate fires", std::fabs(a) > kMaxRestAmps, false);

  // seq2: EMA published 12.5337 V, flags 14
  a = NAN;
  near("seq2 rest from pre-window", restFromPreWindow(kPre2, 128, &a), 12.4274, 0.002);
  near("seq2 mean current over that window", a, -12.581, 0.02);
  yes ("seq2 load gate fires", std::fabs(a) > kMaxRestAmps, true);

  // seq3: EMA published 12.7205 V, flags 6
  a = NAN;
  near("seq3 rest from pre-window", restFromPreWindow(kPre3, 128, &a), 12.7300, 0.002);
  near("seq3 mean current over that window", a, -0.047, 0.02);
  yes ("seq3 load gate fires", std::fabs(a) > kMaxRestAmps, false);

  // seq4: EMA published 12.3805 V, flags 6
  a = NAN;
  near("seq4 rest from pre-window", restFromPreWindow(kPre4, 128, &a), 12.3908, 0.002);
  near("seq4 mean current over that window", a, -1.488, 0.02);
  yes ("seq4 load gate fires", std::fabs(a) > kMaxRestAmps, false);

  std::printf("\n--- the correction, and its consequence for dV/dI ---\n");
  a = NAN;
  const float seq2Rest = restFromPreWindow(kPre2, 128, &a);
  near("seq2 correction against the 3.01 s EMA, mV",
       (seq2Rest - 12.5337f) * 1000.0f, -106.3, 3.0);
  // r_int = (v_rest - v_min) / |i_at_vmin|, the same arithmetic finishCrank does.
  near("seq2 r_int, mOhm, was 4.877 on the EMA baseline",
       (seq2Rest - 8.361f) / 855.6f * 1000.0f,
       4.753, 0.02);

  std::printf("\n--- it refuses rather than guessing when there is no history ---\n");
  yes("no history at all -> NAN", std::isnan(restFromPreWindow(kPre1, 0, &a)), true);
  yes("too few points -> NAN",    std::isnan(restFromPreWindow(kPre1, 63, &a)), true);
  yes("null array -> NAN",        std::isnan(restFromPreWindow(nullptr, 128, &a)), true);
  a = 1234.0f;
  restFromPreWindow(kPre1, 0, &a);
  yes("and it clears outAmps when it refuses", std::isnan(a), true);

  std::printf("\n--- the load gate itself, at its edge (the predicate finishCrank calls) ---\n");
  // ⚠️ THE SEQ1-4 LINES ABOVE COMPARE AGAINST kMaxRestAmps INSIDE THE TEST, so
  // they could not fail if finishCrank's own comparison drifted - from > to >=,
  // from fabsf to a signed test, or to a different constant. These call the
  // same restWindowLoaded() finishCrank calls. Mutation: kMaxRestAmps 5.0 ->
  // 5.2 fails the 5.1 A lines; dropping fabsf fails the -5.1 A line.
  yes("4.9 A over the window  -> not loaded", restWindowLoaded(4.9f), false);
  yes("5.1 A over the window  -> loaded",     restWindowLoaded(5.1f), true);
  yes("-4.9 A (a draw)        -> not loaded", restWindowLoaded(-4.9f), false);
  yes("-5.1 A (a draw)        -> loaded",     restWindowLoaded(-5.1f), true);
  yes("-12.581 A (seq2, the re-crank) -> loaded", restWindowLoaded(-12.581f), true);
  // NAN is what restFromPreWindow reports when there was too little history to
  // judge. The REST_UNCERTAIN settle-timer test still applies to that crank;
  // this gate simply has no evidence, and does not invent any.
  yes("NAN (no history)       -> not loaded", restWindowLoaded(NAN), false);

  std::printf("\n%s (%d failures)\n", fails ? "FAILED" : "all ok", fails);
  return fails ? 1 : 0;
}