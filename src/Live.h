// The latest estimates, shared between the loop that computes them and the BLE
// layer that reports them.
//
// ⚠️ A PLAIN SHARED BLOCK RATHER THAN THE BLE LAYER REACHING INTO THE
// ESTIMATORS. Ble.cpp is a library under lib/ and has no business knowing that
// a coulomb tracker exists; and the estimators run on the loop task while
// packTelemetry runs from the BLE callback, so anything richer than
// "write whole values, read whole values" invites a torn read across tasks.
// Each field is a single 32-bit word, written in one store and read in one
// load, which on Xtensa is atomic. For the ESTIMATES, NaN is the "not computed"
// marker and there is no separate validity flag to fall out of step with the
// value. The RAW state below is different: its accumulators are legitimately
// zero before the first pass, so it DOES carry a flags byte - see RawState.

#pragma once
#include <math.h>
#include <stdint.h>

namespace live {

struct Estimates {
  float   socPct   = NAN;   // continuous coulomb count, corrected by OCV
  float   sohPct   = NAN;   // from the most recent qualifying crank
  float   r0Ohm    = NAN;   // temperature-normalised internal resistance
  uint8_t carState = 0;     // car::State
};

/* ------------------------------------------------------------------ *
 * RawState.flags - byte 2 of the RAW_STATE packet.
 *
 * ⚠️ THE BOARD USED TO PUBLISH A VIRGIN STRUCT AS A MEASUREMENT. With the ADC
 * silent at boot pollEstimators returned before writing anything, and the
 * struct initialiser below - NaN gains, zero accumulators, ratedCca NaN - went
 * out on the wire and into estimator_state as if it had been computed. Nothing
 * in the packet said otherwise, because "there is no validity flag" was a
 * design choice made for the estimates, where NaN carries that meaning, and
 * copied to accumulators, where zero is a real value.
 *
 * Bit 1 announces a SEMANTIC change in parkRestAs (net rather than rectified,
 * cross:X-09). It is set from the initialiser, not from code, so a 0.28 frame
 * never has byte 2 == 0: the app reads a zero byte 2 as "firmware before 0.28,
 * flags unknown" (B02) and 0.22-0.27 boards really do send 0 there.
 * ------------------------------------------------------------------ */
constexpr uint8_t kRawEstimatorsRan = 0x01;   // first pass with finite volts this boot
constexpr uint8_t kRawParkRestIsNet = 0x02;   // parkRestAs is a signed net integral

/* ------------------------------------------------------------------ *
 * The RAW inputs those estimates were computed from.
 *
 * ⚠️ THE BOARD REPORTED ANSWERS AND THREW AWAY THE QUESTIONS. Everything
 * above is a conclusion: a percentage, a normalised resistance. Once those are
 * all that leaves the device, no later version of the maths can ever be run
 * over recorded history - a change to the temperature curve or the efficiency
 * model applies going forward only, and two methods can never be compared on
 * the same real data. On a project whose deliverable IS the algorithm, that is
 * the wrong way round.
 *
 * Chris: "we should be doing that with everything that we calculate... so we
 * can always download and use this data to alter our algorithms."
 *
 * So these are the accumulators themselves, unnormalised and undivided:
 * amp-seconds in and out, the learned gain table, and the rested voltage the
 * anchor came from with the temperature it was measured at.
 *
 * ⚠️ SAME WHOLE-WORD RULE AS ABOVE, NOW BACKED BY A SEQLOCK FOR THE PAIRS.
 * Written by the loop task, read from the BLE callback. Every field is one
 * 32-bit word, so no single field tears. But some fields are only meaningful
 * TOGETHER: parkRestAs is divided by parkRestSeconds, and at the startPark
 * pass both are zeroed in consecutive stores. A read landing between them
 * pairs the previous park's amp-seconds with the new park's seconds, and the
 * app stores the result. So the writer brackets each publish block with
 * `seq++` (odd while writing, even when done) and readers use snapshotRaw(),
 * which copies the whole struct only when seq was even before and unchanged
 * after. The gain arrays were already tolerant of a torn read - a gain moves
 * by 10% of its error per learn and any mixture of two adjacent generations is
 * still a usable table - and now they get the same protection for free.
 * ------------------------------------------------------------------ */
struct RawState {
  /** Byte 2 on the wire: kRaw* bits. Never 0 on 0.28+ - see above. */
  uint8_t  flags = kRawParkRestIsNet;
  /** Byte 3 on the wire: car::State, 0 = Unknown (= what older firmware sends). */
  uint8_t  carState = 0;
  float    tripChgAs = 0.0f;   // amp-seconds INTO the battery this trip
  float    tripDsgAs = 0.0f;   // amp-seconds OUT, kept negative
  // Since the engine last stopped. parkAs is everything that flowed (what SOC
  // needs); parkRestAs counts only genuinely quiescent passes (what a
  // parasitic fault shows up in). ⚠️ BOTH ARE SIGNED NET INTEGRALS from 0.28
  // (negative = net draw): before that only the discharge passes were summed,
  // so zero-mean noise read as a draw. kRawParkRestIsNet says which.
  float    parkAs = 0.0f;
  uint32_t parkSeconds = 0;
  float    parkRestAs = 0.0f;
  uint32_t parkRestSeconds = 0;
  uint8_t  parkOpen = 0;
  float    gainsChg[4] = { NAN, NAN, NAN, NAN };
  float    gainsDsg[4] = { NAN, NAN, NAN, NAN };
  float    lastOcvVolts = NAN; // the rested terminal voltage the anchor used
  float    lastOcvTempC = NAN; // and the temperature it was measured at
  uint32_t lastOcvEpoch = 0;   // 0 = never, or no clock at the time
  uint32_t lastOcvRestedS = 0; // how long it had been resting
  uint32_t stateSavedAt = 0;   // epoch of the last NVS snapshot
  uint32_t reboots = 0;        // how many times this board has come up
  float    ratedCca = NAN;     // the CCA the tracker was commissioned with
  /**
   * Bytes 73-74 on the wire: the amp-hours the coulomb counter is actually
   * scaled to - the commissioned rated Ah, or CCA/10 when none was given
   * (cross:X-03). 0 = not reported. The app used rated_ah and the board used
   * CCA/10, a 25-42 % disagreement in percent-per-amp-hour on every live
   * battery; publishing the figure in use is how that stays visible.
   */
  uint16_t capacityAh = 0;
  /** Bytes 100-103: esp_get_minimum_free_heap_size(), 0 = not reported. */
  uint32_t minFreeHeap = 0;
  /* ---- how the last OCV was arrived at, and from what ------------------- *
   * ⚠️ THE METHOD IS PART OF THE MEASUREMENT. An OCV extrapolated from three
   * 20-minute windows and one read after a 12-hour rest are different claims
   * with different errors, and storing the number without saying which makes
   * them indistinguishable afterwards - which is exactly when it matters,
   * because the whole point of keeping both is measuring one against the
   * other.
   * ----------------------------------------------------------------------- */
  uint8_t  ocvMethod = 0;      // ocvw::Method
  float    ocvV0 = NAN, ocvV1 = NAN, ocvV2 = NAN;
  /** The extrapolation, kept even after a 12-hour reading supersedes it. */
  float    ocvExtrapolated = NAN;
  uint8_t  anchored = 0;
  /**
   * The board's OWN rest timer, and whether it is running.
   *
   * ⚠️ NOT lastOcvRestedS. That one is the rest BEHIND the last reading, so it
   * is zero until a reading exists - which makes it useless as the one thing
   * somebody standing next to a parked car actually wants: how far through the
   * 65 minutes the CDR extrapolation needs. The app had no way to show that at
   * all, and inferred it from its own timer, which only advances while the
   * phone is connected.
   *
   * Resets to zero the moment the car leaves Resting, and on every reboot -
   * which is exactly the behaviour that has to be visible, because 14 reboots
   * in one session is why no reading ever landed.
   */
  uint8_t  resting = 0;
  uint32_t restedS = 0;
  /**
   * The seqlock. NOT ON THE WIRE. Odd while the loop task is inside a publish
   * block, even otherwise; advances by two per completed write. The writer
   * does `rs.seq++;` before its first store and `rs.seq++;` after its last.
   */
  volatile uint32_t seq = 0;
};

inline RawState& raw() {
  static RawState r;
  return r;
}

/**
 * Copy the shared RawState into `out`, all-or-nothing.
 *
 * Succeeds only when seq was even before the copy and unchanged after it, so
 * no write began, ended or straddled the copy. Three attempts, then false with
 * `out` untouched - the caller keeps its previous frame rather than publishing
 * a mixture of two generations. Three is enough because a publish block is a
 * few dozen stores and the BLE task's copy is a few hundred bytes; a writer
 * that is STILL inside the block after three tries is not contention, it is
 * the loop task having been pre-empted mid-write, and the right answer is to
 * try again on the next read rather than spin on the BLE task.
 *
 * ⚠️ volatile ORDERS NOTHING ACROSS CORES. The two tasks can be on different
 * cores, so the seq reads are fenced from the copy with __sync_synchronize();
 * without the fences the compiler, or the pipeline, may hoist the second seq
 * read above the copy and the check proves nothing.
 */
inline bool snapshotRaw(RawState* out) {
  const RawState& r = raw();
  for (int attempt = 0; attempt < 3; ++attempt) {
    const uint32_t before = r.seq;
    if (before & 1u) continue;             // a write is in progress
    __sync_synchronize();
    RawState copy = r;
    __sync_synchronize();
    if (r.seq != before) continue;         // a write began or ended under us
    *out = copy;
    return true;
  }
  return false;
}

/** The one instance. */
inline Estimates& get() {
  static Estimates e;
  return e;
}

}  // namespace live
