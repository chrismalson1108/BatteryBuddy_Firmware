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
// 0.30.0: RawState bytes 75, 93-95 and 121 carry the board's storage health
// (Store::health). Clear = older firmware, or Store not mounted - the app shows nothing.
constexpr uint8_t kRawStoreHealth   = 0x04;
// 0.31.0 (audit item 17): the most recent crank that passed the SOH gate read a
// temperature-normalised R25 more than rintrend::kJumpPct ABOVE the board's
// persisted Rin baseline - a sharp internal-resistance rise, the early sign of
// a failing cell or connection. Latched until the next gated crank, persisted
// across reboots (SocStore). Clear = no jump, or firmware before 0.31. The
// size of the step is on the console only: RawState has no spare byte left.
constexpr uint8_t kRawRinJump       = 0x08;
// 0.33.0: the board's temperature sensor is held STUCK (src/TempStuck.h) - its
// raw reading has not moved one LSB for 30 min of engine running or 3 h at any
// time, so every temperature is withheld (telemetry and log rows carry the
// INT16_MIN "no reading" value, crank records go out without TEMP_VALID) until
// it moves. This bit is WHY the temperature is null; without it the app cannot
// tell a frozen sensor from a disconnected one. Clear = live, or firmware
// before 0.33. A spare bit: no byte moves, an older app ignores it, and the
// app's contract.ts RawFlag must add TEMP_STUCK: 1 << 4 to read it.
constexpr uint8_t kRawTempStuck     = 0x10;
// 0.34.0 (B2.6, plan 4.1): the reading in lastOcv* did NOT re-anchor the coulomb
// counter - its temperature was not measured (NaN: stuck, failed, absent), or it
// was a 65-minute result while the counter already had an anchor
// (est::ocvAnchorDecision, src/OcvAnchor.h). The reading is still published;
// this bit says the percentage did not move to it. Set with the reading and
// held until the next one replaces it. After a reboot lastOcv* is empty until
// the last reading is RESTORED from NVS (B5.2, src/OcvSnapshot.h, once the app
// has synced the clock), and a restored reading ALWAYS carries this bit
// (amendment C9: it did not anchor this boot's counter, whatever it did
// before). Clear = the reading anchored this boot, or firmware before 0.34.
// The app's contract.ts RawFlag.OCV_UNANCHORED = 1 << 5 reads it (B1.4).
constexpr uint8_t kRawOcvUnanchored = 0x20;
// 0.34.0 (B4.7, plan 4.1): the current plausibility guard (src/CurrentGuard.h)
// has refused more than 1 s of current since the last anchor - a rail, a
// negative rail with no voltage collapse, or a charge the battery could not
// accept - so the count since that anchor has holes in it (none of it was
// integrated, and its time was not filled). The blanked conversions after a
// start do not count. Persisted with the anchor (SocStore key refs), cleared by
// the next anchor. Clear = no refusal, or firmware before 0.34. The app's
// contract.ts RawFlag.CURRENT_REFUSED = 1 << 6 reads it (B1.4).
constexpr uint8_t kRawCurrentRefused = 0x40;
// Bit 7 is the last free bit: the next flag after that needs a RawState frame
// growth, app first.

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
 * beginRawWrite()/endRawWrite() (seq odd while writing, even when done, with
 * a fence inside each mark) and readers use snapshotRaw(), which copies the
 * whole struct only when seq was even before and unchanged after. The gain arrays were already tolerant of a torn read - a gain moves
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
  /* ---- 0.30.0: storage health, valid when flags has kRawStoreHealth ------ *
   * The crash after every crank (docs/CRASH_2026-10-01_LFS_NOSPC.md) was the
   * filesystem filling up, and nothing on the wire could have said so. These
   * are Store::health(), in RawState's spare bytes so the frame size and every
   * older app's decode are unchanged. Blocks are 4 KB; the partition has 224.
   * ----------------------------------------------------------------------- */
  uint8_t  fsFreeBlocks = 0;     // byte 121: free now (saturating at 255)
  uint8_t  fsFreeMinBlocks = 0;  // byte 75: the lowest seen this boot
  uint8_t  wavesStored = 0;      // byte 93: waveform slot files holding a record
  uint8_t  lastSaveResult = 0;   // byte 94: store::SaveResult of the last crank save
  uint8_t  savesRefused = 0;     // byte 95: writes refused for lack of space this boot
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
  /**
   * Byte 1 on the wire, with the two fields below (0.34.0, B2.6):
   *   anchored | anchorKind << 1 | anchorAgeCode << 2
   * packRawState writes 0x00 EXACTLY when anchored is 0, whatever the other
   * two hold (C8): every app before 0.34 reads the whole byte as a bool
   * (codec.ts `byte !== 0`), so a non-zero byte with bit 0 clear would read as
   * anchored there.
   */
  uint8_t  anchored = 0;
  /** 1 = a TrueRested (12 h) anchor taken this boot; 0 = 65-minute or restored (C8). */
  uint8_t  anchorKind = 0;
  /** soc::anchorAgeCode: 1-31 h, then 4 h steps to 155 h (62), 63 = older or unknown. */
  uint8_t  anchorAgeCode = 0;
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
   * NOT ON THE WIRE (0.34.0, B4.7) - for the console's `soc` only, which reads
   * RawState through snapshotRaw(): the guard's refusals since the anchor
   * (amp-seconds, non-blanked seconds) and the self-current the counter
   * subtracts (0 = none: not measured, or not shown to bypass the shunt, C15).
   * packRawState never reads them.
   */
  float    guardRefusedAs = 0.0f;
  float    guardRefusedS  = 0.0f;
  float    selfCurrentA   = 0.0f;
  /**
   * The seqlock. NOT ON THE WIRE. Odd while the loop task is inside a publish
   * block, even otherwise; advances by two per completed write.
   *
   * ⚠️ THE WRITER MUST BRACKET EVERY PUBLISH BLOCK WITH beginRawWrite() AND
   * endRawWrite() - NEVER A BARE `seq++`. volatile orders only volatile
   * accesses against each other; it says nothing about the ORDINARY stores to
   * parkRestAs, parkRestSeconds and the rest, which the compiler may legally
   * sink below or hoist above a bare `seq++`. With the writer on the loop task
   * and the reader on the BLE task - different cores - a reader could then see
   * seq even and unchanged while one store of a pair had landed and the other
   * had not: the exact tear the lock exists to prevent. The helpers put a full
   * fence on the inside of each increment. In a snapshot (see snapshotRaw) this
   * field is zeroed and means nothing.
   */
  volatile uint32_t seq = 0;
};

inline RawState& raw() {
  static RawState r;
  return r;
}

/* ------------------------------------------------------------------ *
 * The writer side of the seqlock. Use these, in this order, around EVERY
 * block of stores into live::raw():
 *
 *     live::RawState& rs = live::raw();
 *     live::beginRawWrite(rs);
 *     rs.parkRestAs = 0.0f;         // ... the block's stores ...
 *     rs.parkRestSeconds = 0;
 *     live::endRawWrite(rs);
 *
 * beginRawWrite takes seq odd and then fences, so no store of the block can
 * be hoisted above the "write in progress" mark; endRawWrite fences and then
 * takes seq even, so no store can sink below the "done" mark. On the ESP32
 * __sync_synchronize() is a `memw`, a full barrier for both the compiler and
 * the Xtensa pipeline. Never nest them (seq would read even mid-write), and
 * never return between them.
 * ------------------------------------------------------------------ */
inline void beginRawWrite(RawState& r) {
  r.seq++;                 // odd: a write is in progress
  __sync_synchronize();    // ...and nothing of it may be seen before this mark
}

inline void endRawWrite(RawState& r) {
  __sync_synchronize();    // every store of the block has landed...
  r.seq++;                 // ...before the even "done" mark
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
 * ⚠️ volatile ORDERS NOTHING ACROSS CORES, ON EITHER SIDE. Here the seq reads
 * are fenced from the copy with __sync_synchronize(); without the fences the
 * compiler, or the pipeline, may hoist the second seq read above the copy and
 * the check proves nothing. The reader's fences are only half the lock: they
 * assume the writer used beginRawWrite()/endRawWrite(), whose fences keep the
 * block's stores inside the odd window. A writer doing a bare `seq++` defeats
 * this function no matter how it is fenced.
 *
 * `out->seq` is zeroed: the snapshot is a value, not a generation, and two
 * snapshots' seq fields must never be compared.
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
    copy.seq = 0;                          // not a generation counter to the caller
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
