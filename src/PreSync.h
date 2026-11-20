// PreSync - slow-log rows sampled before this boot's clock has been set by a
// phone, held in RAM and restamped from uptime when the first SetTime lands.
//
// No Arduino, so test/presync_vectors.cpp runs it on a host:
//   g++ -std=gnu++11 -fsyntax-only -I src -x c++ - <<< '#include "PreSync.h"'
//
// ⚠️ WHY THIS EXISTS (app OPEN_WORK E44 / E45 F2). Store::buildRow stamped
// every row with epochNow(), and after a power loss clk::begin() restores the
// NVS floor - the newest time the board is SURE has passed, saved every ten
// minutes - so the clock comes back minutes to hours BEHIND. Every row until
// the phone's SetTime carried that stale time, LogSample has no flag to say
// so, and the cloud keeps one row per (device, epoch second): the stale rows
// either landed inside an earlier, genuine stretch of the log or collided
// with it. Real cases: the chamber board 1c8f5733ce6a, 2026-11-17 - three
// rows of the 19:00:19Z boot (12.004 V, 7.3 C, -9.4 A) stamped 18:32:09/19/29,
// interleaved with the -32.8 C rows of the run before; the Corolla 1c8f5733ce4a
// 2026-11-10 23:15-23:27Z, 75 rows offset 4936 s; the Camry 1c8f5733cfae
// 2026-11-10 21:22-21:41Z and 2026-11-16 18:24:10Z. A wrong time that looks
// right is the worst kind of wrong, so these rows are no longer written with
// it: they wait in RAM, and SetTime gives each its true time,
//
//   true epoch = SetTime epoch - (uptime at SetTime - uptime at the row)
//
// which needs no trust in the stale clock at all.
//
// WHICH BOOTS HOLD (mustHold): every boot whose RTC was not set by a phone -
// a floor restore after a power loss, a board never synced, AND a soft reset
// (watchdog, panic, reboot command) inside such a boot, because the RTC then
// carries the same stale clock through the reset. Clock.cpp knows which from
// an RTC_NOINIT marker that only an accepted SetTime writes. A soft reset of a
// board whose RTC a phone did set keeps writing rows at once: its clock is as
// good as between any two syncs (31-55 s fast over a day, E44), and holding
// there would cost the boot-loop evidence the first-row rule exists for
// (Store::poll, W1-035) for no gain in time.
//
// ⚠️ WHAT IT COSTS, STATED RATHER THAN HIDDEN.
//  - Power lost, or a reset, BEFORE the first SetTime of the boot: the held
//    rows are gone. They are RAM. Before this they were written with a stale
//    time; now they are ABSENT, which a chart shows as a gap instead of as
//    plausible readings at the wrong hour. A boot loop on a never-synced clock
//    leaves no rows at all (it used to leave a burst at the floor time).
//  - More than kRows rows before the SetTime: the buffer THINS rather than
//    stopping - every other held row is dropped and from then on only every
//    second (then fourth, ...) row is kept, so the held rows still span the
//    whole wait at a coarser spacing. Each dropped row is counted; the count
//    is on the console (`store`) and in Status bytes 18-19.
//  - Thinning treats a load-transition row (Store::requestRow) like any other,
//    so a short parked wake inside a long wait can be thinned away.
//  - Crank records are NOT restamped here: a crank keeps the stale epoch it
//    was captured with, plus its uptime_ms on the wire. Not this change.
//  - Restamped rows are made strictly increasing, one second apart at least:
//    two rows less than a second apart in uptime (a requested row right after
//    a cadence row) would otherwise share an epoch second, and the cloud keeps
//    one row per second. The later one moves forward by the shortfall, at most
//    one second.
//
// RAM: kRows x 16 B = 1 KB, malloc'd only on a boot that holds and freed once
// the last restamped row is on flash, so a board whose clock survived a reset
// pays nothing and a holding board stops paying minutes after its first sync.

#pragma once
#include <stdint.h>
#include "LogSample.h"

namespace presync {

// Rows held before thinning starts. At the 60 s parked cadence that is just
// over an hour at full resolution; at the 10 s drive/rest cadence, ten and a
// half minutes (the Corolla's 75 stale rows were twelve minutes at 10 s: they
// would have been thinned once, to 20 s spacing).
constexpr uint8_t kRows = 64;

// 2020-01-01T00:00:00Z. A restamped time before this is not a time (it is the
// arithmetic of an uptime older than the SetTime epoch), and the row is dropped
// rather than written with 0, the log's "never synced" sentinel.
constexpr uint32_t kEpochMin = 1577836800u;

// Does a boot whose RTC carries a phone-set clock need to hold? No - see the
// header. Every other boot does.
inline bool mustHold(bool rtcSetByPhone) { return !rtcSetByPhone; }

/**
 * The true epoch of a row sampled at uptime `msAtRow`, given that the phone's
 * SetTime `setEpoch` was applied at uptime `msAtSet`. Rounded to the nearest
 * second. Unsigned arithmetic, so a millis() wrap between the two (49.7 days)
 * still gives the right difference. 0 when the result would precede 2020.
 */
inline uint32_t restampEpoch(uint32_t setEpoch, uint32_t msAtSet, uint32_t msAtRow) {
  const uint32_t agoMs = msAtSet - msAtRow;
  const uint32_t agoS  = agoMs / 1000u + ((agoMs % 1000u) >= 500u ? 1u : 0u);
  if (agoS >= setEpoch || setEpoch - agoS < kEpochMin) return 0;
  return setEpoch - agoS;
}

struct Row {
  uint32_t  ms;   // millis() when the row was sampled
  LogSample s;    // epoch_s is the stale clock's until restamp()
};

/**
 * The held rows. Plain aggregate over caller-owned storage (Store mallocs it
 * on a holding boot); init() is what initialises it.
 *
 * Phases: HOLDING (push accepts rows) -> restamp() -> FLUSHING (pop hands them
 * out oldest first, restamped) -> empty. A buffer that never held is Idle.
 */
struct Buffer {
  Row      *rows;
  uint8_t   cap;
  uint8_t   count;      // rows held
  uint8_t   next;       // FLUSHING: the next row pop() returns
  bool      holding;    // accepting rows; false once restamped
  bool      stamped;    // restamp() ran: pop() may hand rows out
  uint16_t  stride;     // keep one row in `stride` (thinning); 1 = every row
  uint16_t  skip;       // rows still to skip before the next kept one
  uint32_t  dropped;    // thinned (or unstampable) rows this boot
  uint32_t  restamped;  // rows given a true time this boot

  void init(Row *storage, uint8_t capacity, bool hold) {
    rows = storage; cap = storage ? (uint8_t)(capacity & 0xFEu) : 0;   // even: see push()
    count = 0; next = 0; holding = hold && storage && capacity >= 2; stamped = false;
    stride = 1; skip = 0; dropped = 0; restamped = 0;
  }

  /** Rows restamped and not yet handed out. */
  uint8_t pending() const { return stamped ? (uint8_t)(count - next) : 0; }

  /** Holds one row. Call only while `holding`. */
  void push(uint32_t ms, const LogSample &s) {
    if (!holding) return;
    if (skip) { --skip; if (dropped != 0xFFFFFFFFu) ++dropped; return; }
    if (count == cap) {
      // Thin: keep the even-indexed rows (the boot's first row among them),
      // so the spacing doubles and the span is kept.
      // cap is even (init), so the last kept row is cap-2 old spacings in and
      // the row arriving now, at cap, is exactly one NEW spacing after it: it
      // is kept, and the spacing stays uniform.
      const uint8_t kept = (uint8_t)(cap / 2);
      for (uint8_t i = 1; i < kept; ++i) rows[i] = rows[2 * i];
      const uint32_t lost = (uint32_t)(cap - kept);
      dropped = (dropped > 0xFFFFFFFFu - lost) ? 0xFFFFFFFFu : dropped + lost;
      count = kept;
      if (stride < 0x8000u) stride = (uint16_t)(stride * 2u);
    }
    rows[count].ms = ms;
    rows[count].s  = s;
    ++count;
    skip = (uint16_t)(stride - 1u);
  }

  /**
   * Gives every held row its true time and stops holding. Strictly increasing
   * by at least a second (see the header); a row whose time would precede 2020
   * is dropped. Returns how many rows are now pending.
   */
  uint8_t restamp(uint32_t setEpoch, uint32_t msAtSet) {
    if (!holding) return pending();
    holding = false;
    stamped = true;
    uint8_t w = 0;
    uint32_t prev = 0;
    for (uint8_t i = 0; i < count; ++i) {
      uint32_t e = restampEpoch(setEpoch, msAtSet, rows[i].ms);
      if (e == 0) { if (dropped != 0xFFFFFFFFu) ++dropped; continue; }
      if (prev && e <= prev) e = prev + 1u;
      prev = e;
      rows[w] = rows[i];
      rows[w].s.epoch_s = e;
      ++w;
    }
    count = w;
    next = 0;
    restamped += w;
    return count;
  }

  /** The oldest restamped row not yet handed out. False when none. */
  bool pop(LogSample *out) {
    if (!out || !pending()) return false;
    *out = rows[next++].s;
    return true;
  }
};

}  // namespace presync
