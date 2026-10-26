// ZeroGuard - when is a measured current zero an OFFSET, and when is it current?
//
// Pure (no Arduino), so the host suite can pin it: test/zeroguard_vectors.cpp.
//
// A zero is the mean of 256 frames taken with "no current flowing". If somebody
// zeroes with a load on the shunt, the load becomes the zero and every reading
// after that is wrong by it, silently, for ever. So a zero that is too big to be
// an offset is refused. The question is how big an offset can honestly be.
//
// !! THE FIRST BAND COUNTED ONLY THE AMPLIFIER, AND REFUSED EVERY REAL ZERO ON
// THE ONLY BOARD MEASURED. It was 2000 counts, from the MAX40056U's worst case
// of +/-20 uV through gain 10 = +/-1398 counts, with some margin. The ADC adds
// its own offset in the same counts, and nothing budgeted for it. Bench,
// 2026-10-01 (docs/bench on branch bench/2026-10-01-028-usb-flash), shunt sitting
// on a desk with its battery-side lug tied to GND, nothing on the lugs:
//
//   ADC inputs AIN0P-AIN0N shorted       ~870 counts   (the ADC alone)
//   whole chain, averaged                ~3000 counts  (about 0.43 mV at the ADC)
//   three refused zeros                  3226, 3472, 3226 counts
//
// No current can flow through a bar on a desk, so those are offsets, and the
// guard refused all three. The board then read about 0.3 A forever and the
// coulomb counter integrated it.
//
// THE BAND IS NOW 4000 counts (0.57 mV at the ADC, 0.57 A apparent through
// 100 uOhm): the highest offset measured plus ~15 %. It still refuses what it
// exists to refuse - a headlamp, a dome light, a running ECU, anything over
// about half an amp - but it no longer refuses this board's own front end.
// It is set from ONE board. If a second board measures higher, raise it with
// the measurement written here, not on a guess.
//
// `zero force` (console only, never BLE) stores a zero outside the band, for a
// bench where the operator can SEE that nothing is connected. It still has a
// hard ceiling: past kForceCeilingCounts (2.0 A apparent) no front-end fault
// short of a broken part explains it, so even a forced zero is refused.
//
// !! A THIRD WAY PAST THIS GUARD, AND IT CHECKS NOTHING (0.38.0). The bench
// override (judge()'s `benchOverride`, calpol::ZeroMode::BenchOverride, BLE
// ZeroCurrentBenchOverride 0x1B) waives the band AND the ceiling: any count
// at all is stored. It exists for one case - a board with NO SHUNT INSTALLED,
// where AIN0 floats and the ADC sits near its rail (-1146.997 A apparent on
// Chris's bench, 0.37.0). There is no offset to judge there: the whole
// channel is noise, every number the guard could compare is meaningless, and
// the zero it stores is bogus until a real shunt goes in and the board is
// zeroed again. On an installed board it would store real current as zero
// with nothing to stop it, which is everything this file exists to prevent.
//
// It is reachable over BLE, unlike `force`. 0.36.0 removed a BLE `zero force`
// (0x18, now retired and refused) because "an operator at a serial cable can
// see the bench; a phone cannot" - the app's Developer Mode gate does not stop
// any other central in range. Chris was told that history and on 2026-10-26
// chose a BLE bypass anyway, for this no-shunt bench case: a deliberate,
// informed reversal, with 0x18 left retired and untouched.

#pragma once
#include <stdint.h>

namespace zeroguard {

// MAX40056U: +/-20 uV max, gain 10, 143.05 nV per count -> 1398 counts.
constexpr int32_t kAmpWorstCaseCounts = 1398;

// Measured 2026-10-01 on the bench board - see the header comment.
constexpr int32_t kMeasuredMaxOffsetCounts = 3472;

// The band a normal zero (console `zero` or the app's ZeroCurrent) must fall in.
constexpr int32_t kMaxPlausibleZeroCounts = 4000;

// The band even `zero force` must fall in: 14000 counts = 2.0 mV = 2.0 A apparent.
constexpr int32_t kForceCeilingCounts = 14000;

enum class Verdict : uint8_t {
  Accept,        // inside the normal band
  AcceptForced,  // outside the band, inside the ceiling, and forced
  Refuse,        // outside the band and not forced
  RefuseCeiling, // outside even the forced ceiling
  AcceptBenchOverride, // anything at all: band and ceiling waived (no shunt installed)
};

inline int32_t magnitude(int32_t c) { return c < 0 ? -c : c; }

inline Verdict judge(int32_t counts, bool force, bool benchOverride = false) {
  if (benchOverride) return Verdict::AcceptBenchOverride;
  const int32_t m = magnitude(counts);
  if (m <= kMaxPlausibleZeroCounts) return Verdict::Accept;
  if (m > kForceCeilingCounts)      return Verdict::RefuseCeiling;
  return force ? Verdict::AcceptForced : Verdict::Refuse;
}

inline bool stores(Verdict v) {
  return v == Verdict::Accept || v == Verdict::AcceptForced || v == Verdict::AcceptBenchOverride;
}

static_assert(kMaxPlausibleZeroCounts > kMeasuredMaxOffsetCounts,
              "the band must admit the offset actually measured on hardware");
static_assert(kMaxPlausibleZeroCounts > kAmpWorstCaseCounts,
              "the band must at least admit the amplifier's datasheet worst case");
static_assert(kForceCeilingCounts > kMaxPlausibleZeroCounts,
              "force must widen the band, not narrow it");

}  // namespace zeroguard
