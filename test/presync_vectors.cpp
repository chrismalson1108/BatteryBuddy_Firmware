// src/PreSync.h on a host: rows sampled before a boot's first SetTime, held and
// restamped from uptime (0.47.0, app OPEN_WORK E45 F2).
//   c++ -std=gnu++17 -O1 -Wall -I src -o /tmp/ps test/presync_vectors.cpp && /tmp/ps
//
// The storage harness (test/littlefs, scenario "presync") runs the same logic
// inside the real Store.cpp on the real chamber-board sequence; this suite pins
// the arithmetic and the thinning on their own.
#include "../src/PreSync.h"
#include <cstdio>
#include <cstring>
#include <vector>

static int fails = 0;
static void eq(const char* what, long long got, long long want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-72s got %lld want %lld %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static void yes(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-72s %s\n", what, got ? "ok" : "FAIL");
}

static LogSample row(uint32_t staleEpoch, uint16_t mv) {
  LogSample s{};
  s.epoch_s = staleEpoch; s.v_mv = mv; s.i_da = -94; s.t_cc = 731; s.soc = 0xFFFF;
  return s;
}

int main() {
  using namespace presync;

  std::puts("-- mustHold: which boots wait for the first SetTime --------------------");
  yes("an RTC a phone set (soft reset of a synced board): rows written at once", !mustHold(true));
  yes("anything else (floor restore, never set, soft reset of an unsynced boot): held", mustHold(false));

  std::puts("\n-- restampEpoch: true = SetTime - (uptime at SetTime - uptime at row) ----");
  // ce6a 2026-11-17: SetTime 1794942048 (19:00:48Z) at uptime 28,443 ms.
  eq("ce6a row at uptime 1,400 ms -> 19:00:21Z", restampEpoch(1794942048u, 28443u, 1400u), 1794942021);
  eq("ce6a row at uptime 11,400 ms -> 19:00:31Z", restampEpoch(1794942048u, 28443u, 11400u), 1794942031);
  eq("ce6a row at uptime 21,400 ms -> 19:00:41Z", restampEpoch(1794942048u, 28443u, 21400u), 1794942041);
  eq("rounds to nearest: 1,499 ms ago is 1 s", restampEpoch(1800000000u, 10000u, 8501u), 1799999999);
  eq("rounds to nearest: 1,500 ms ago is 2 s", restampEpoch(1800000000u, 10000u, 8500u), 1799999998);
  eq("a row at the SetTime instant keeps the SetTime epoch", restampEpoch(1800000000u, 5000u, 5000u), 1800000000);
  eq("millis() wrapped between row and SetTime: still 10 s", restampEpoch(1800000000u, 4000u, 0xFFFFFFFFu - 5999u), 1799999990);
  eq("an uptime older than 2020 would be: 0, never a pre-2020 time", restampEpoch(kEpochMin + 5u, 10000u, 0u), 0);
  eq("exactly 2020-01-01 is a time", restampEpoch(kEpochMin + 10u, 10000u, 0u), (long long)kEpochMin);

  std::puts("\n-- Buffer: hold, restamp, hand out oldest first ------------------------");
  {
    Row store[kRows];
    Buffer b{};
    b.init(store, kRows, true);
    yes("init(hold) holds", b.holding);
    b.push(1400, row(1794940329u, 12004));
    b.push(11400, row(1794940339u, 12004));
    b.push(21400, row(1794940349u, 12004));
    eq("three held, none pending before the SetTime", b.pending(), 0);
    LogSample out{};
    yes("pop() refuses before the SetTime", !b.pop(&out));
    eq("restamp() makes all three pending", b.restamp(1794942048u, 28443u), 3);
    yes("...and stops holding", !b.holding);
    b.push(31400, row(1, 1));
    eq("a push after the restamp is not held (Store writes it normally)", b.count, 3);
    uint32_t e[3] = {};
    for (int i = 0; i < 3; ++i) { b.pop(&out); e[i] = out.epoch_s; }
    yes("oldest first, true times 19:00:21/31/41Z", e[0] == 1794942021u && e[1] == 1794942031u && e[2] == 1794942041u);
    yes("the readings themselves are untouched", out.v_mv == 12004 && out.i_da == -94 && out.t_cc == 731);
    eq("restamped counter", b.restamped, 3);
    eq("nothing dropped", b.dropped, 0);
    yes("drained: nothing pending", b.pending() == 0 && !b.pop(&out));
    eq("a second restamp() is a no-op", b.restamp(1900000000u, 99999u), 0);
  }
  {
    Row store[kRows];
    Buffer b{};
    b.init(store, kRows, false);
    b.push(1000, row(5, 1));
    yes("init(no hold): push holds nothing", b.count == 0 && !b.holding);
    b.init(nullptr, kRows, true);
    yes("no storage (malloc failed): never holds", !b.holding);
  }

  std::puts("\n-- thinning: more than kRows rows before the SetTime -------------------");
  {
    Row store[kRows];
    Buffer b{};
    b.init(store, kRows, true);
    for (uint32_t k = 0; k < 64; ++k) b.push(1000 + 10000 * k, row(k, (uint16_t)k));
    eq("64 rows: full, nothing thinned yet", b.dropped, 0);
    b.push(1000 + 10000 * 64, row(64, 64));
    eq("the 65th: thinned to every other row, 32 kept + the new one", b.count, 33);
    eq("...32 counted as dropped", b.dropped, 32);
    for (uint32_t k = 65; k < 100; ++k) b.push(1000 + 10000 * k, row(k, (uint16_t)k));
    eq("100 rows offered: 50 kept", b.count, 50);
    eq("...50 dropped, every one counted", b.dropped, 50);
    const uint8_t n = b.restamp(1800000000u, 1000 + 10000 * 99 + 5000);
    bool even = true;
    LogSample out{}, prev{};
    for (uint8_t i = 0; i < n; ++i) {
      b.pop(&out);
      if (out.v_mv != 2 * i) even = false;
      if (i && out.epoch_s - prev.epoch_s != 20) even = false;
      prev = out;
    }
    yes("kept rows are the even ones (0, 2, ... 98), 20 s apart, in order", even);
    yes("the boot's first row is always kept", b.rows[0].s.v_mv == 0);
  }
  {
    Row store[kRows];
    Buffer b{};
    b.init(store, kRows, true);
    for (uint32_t k = 0; k < 64 + 64 + 1; ++k) b.push(10000 * k, row(k, (uint16_t)k));
    yes("thinned twice: stride 4, spacing uniform",
        b.stride == 4 && b.rows[1].s.v_mv == 4 && b.rows[b.count - 1].s.v_mv == 128);
  }

  std::puts("\n-- restamp(): strictly increasing, pre-2020 rows dropped ----------------");
  {
    Row store[kRows];
    Buffer b{};
    b.init(store, kRows, true);
    b.push(10000, row(0, 1));
    b.push(10600, row(0, 2));   // a requested row 0.6 s later: rounds to the same second
    b.push(20000, row(0, 3));
    b.restamp(1800000000u, 30000u);
    LogSample a{}, c{}, d{};
    b.pop(&a); b.pop(&c); b.pop(&d);
    yes("two rows 0.6 s apart become one second apart, never one epoch second",
        a.epoch_s == 1799999980u && c.epoch_s == 1799999981u && d.epoch_s == 1799999990u);
  }
  {
    Row store[kRows];
    Buffer b{};
    b.init(store, kRows, true);
    b.push(0, row(0, 1));
    b.push(9000, row(0, 2));
    eq("a row whose true time would precede 2020 is dropped", b.restamp(kEpochMin + 5u, 10000u), 1);
    eq("...and counted", b.dropped, 1);
  }

  std::printf("\n%s (%d failure%s)\n", fails ? "FAILED" : "all vectors pass", fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
