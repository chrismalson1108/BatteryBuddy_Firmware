// The frame-boundary arithmetic of a streamed bulk transfer, as a pure struct.
//
// ⚠️ THIS WAS INLINE IN pumpBulk's SEND PHASE AND TESTED ONLY BY A MODEL OF
// ITSELF. test/bulkpack_vectors.cpp said so in its header: "A MODEL OF
// pumpBulk's Send phase, NOT THE CODE ITSELF." The bug it exists for - frames
// restarting at a batch boundary, so the stream had MORE frames than the header
// announced and the `chunk < chunks` guard silently truncated the tail of the
// log - was pure arithmetic, and a model catches it; but a model also keeps
// passing after the real code changes (W1-100). The real code is now here,
// Ble.cpp drives it, and the same suite drives this.
//
// WARNING: ONE FRAME'S WORTH OF HEADROOM ON TOP OF A BATCH, BECAUSE FRAMES MUST
// NOT RESTART AT A BATCH BOUNDARY. A 64-row batch is 768 B, exactly six 128-byte
// frames - but the window filter means `kept` varies, so a batch of 30 rows is
// 360 B: two full frames and a 104-byte remainder. Emitting that remainder and
// then starting the next batch on a fresh frame produces more frames than the
// header announced. Leftover bytes are carried into the next batch instead, so
// every frame is full except the last.
//
// The pump's Send phase is exactly this, in this order, once per iteration:
//
//   if (chunk >= chunks || st.done(drained))  -> End
//   else if (st.canEmit(drained))             -> len = st.emit(frame); send; ++chunk
//   else /* st.wantRows(drained) */           -> st.compact(); read a batch; st.append(...)
//
// `drained` is the caller's "no more rows will be appended". The three
// predicates partition every state, so the pump never spins.
//
// No Arduino; gnu++11:
//   g++ -std=gnu++11 -fsyntax-only -I src -I lib/Ble/src -x c++ - <<< '#include "BulkStage.h"'

#pragma once
#include <stdint.h>
#include <string.h>
#include "BleWire.h"                    // kBulkPayload
#include "../../../src/LogSample.h"

namespace wire {

/** One readLog batch plus one frame of carry: 64 x 12 + 128 = 896 bytes. */
constexpr size_t kStageBytes = 64 * sizeof(LogSample) + kBulkPayload;

struct Stager {
  uint8_t stage[kStageBytes];
  size_t  len;    // bytes written
  size_t  off;    // bytes already emitted

  void reset() { len = 0; off = 0; }

  /** Bytes staged and not yet emitted. */
  size_t staged() const { return len - off; }
  /** Bytes append() can take right now. compact() first to reclaim the emitted prefix. */
  size_t room() const { return kStageBytes - len; }

  /** A frame can go: a full one, or the last partial one once nothing more is coming. */
  bool canEmit(bool drained) const { return staged() >= kBulkPayload || (drained && staged() > 0); }
  /** Nothing staged and nothing coming: the transfer is complete. */
  bool done(bool drained) const { return drained && staged() == 0; }
  /** Less than a frame staged and more rows exist: fetch before emitting. */
  bool wantRows(bool drained) const { return !drained && staged() < kBulkPayload; }

  /**
   * Copy the next frame's payload (at most kBulkPayload bytes) into `out` and
   * advance. Returns its length; 0 if nothing is staged.
   */
  uint8_t emit(uint8_t *out) {
    const size_t s = staged();
    const uint8_t n = (uint8_t)(s > kBulkPayload ? kBulkPayload : s);
    if (n) memcpy(out, stage + off, n);
    off += n;
    return n;
  }

  /** Move the carried remainder to the front so a whole batch fits after it. */
  void compact() {
    if (!off) return;
    const size_t s = staged();
    if (s) memmove(stage, stage + off, s);
    len = s;
    off = 0;
  }

  /** Append raw bytes. False, and nothing appended, when they do not fit. */
  bool appendBytes(const uint8_t *b, size_t n) {
    if (n > room()) return false;
    if (n) memcpy(stage + len, b, n);
    len += n;
    return true;
  }

  /** Append log rows as their on-flash bytes - the struct IS the wire. */
  bool append(const LogSample *rows, uint16_t n) {
    return appendBytes(reinterpret_cast<const uint8_t *>(rows), (size_t)n * sizeof(LogSample));
  }
};

/** Frames a transfer of `bytes` announces: ceil(bytes / kBulkPayload). */
inline uint16_t chunksFor(size_t bytes) {
  return (uint16_t)((bytes + kBulkPayload - 1) / kBulkPayload);
}

}  // namespace wire
