// live::RawState's seqlock and the 0.28 fields, on the host.
//   c++ -std=c++17 -O1 -Wall -o /tmp/seqv test/seqlock_vectors.cpp && /tmp/seqv
//
// ⚠️ WHY A LOCK AT ALL, WHEN EVERY FIELD IS ONE WORD. The whole-word rule in
// Live.h makes each FIELD consistent; it says nothing about PAIRS. At the
// startPark pass main.cpp zeroes parkRestAs and parkRestSeconds in consecutive
// stores, and publishRawState runs on the BLE task: a read landing between the
// two stores pairs the previous park's amp-seconds with the new park's seconds.
// The app divides one by the other. The seqlock makes the copy all-or-nothing:
// the writer takes seq odd, writes, takes it even; the reader copies only when
// seq was even before AND unchanged after.
//
// ⚠️ THE WRITER MUST USE beginRawWrite()/endRawWrite(), NOT A BARE seq++. seq
// is volatile, and volatile orders only volatile accesses against each other:
// the compiler may legally sink or hoist the ORDINARY stores to parkRestAs and
// parkRestSeconds across a bare `seq++`, and the loop task and the BLE task run
// on different cores. The helpers fence both sides. This suite drives its
// simulated writer through them so the protocol is pinned by name - a writer
// that bypasses them has nothing here to compile against - and, because a
// fence cannot be observed single-threaded, pins the fences themselves as
// source text.

#include "../src/Live.h"
#include <cstdio>
#include <cmath>
#include <cstring>
#include <string>

// ⚠️ A SOURCE-TEXT PIN, because __sync_synchronize() has no observable effect
// on one host thread: without it the helpers could be reduced to bare seq++
// and every behavioural check below would still pass. Reads the header from
// the tree root (where fw_gate.sh runs every suite) or next to the test.
static bool helperBodyHasFence(const char* name) {
  const char* paths[] = { "src/Live.h", "../src/Live.h" };
  for (const char* p : paths) {
    FILE* f = std::fopen(p, "rb");
    if (!f) continue;
    std::string text;
    char buf[4096];
    size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) text.append(buf, n);
    std::fclose(f);
    const std::string sig = std::string("inline void ") + name + "(RawState& ";
    const size_t at = text.find(sig);
    if (at == std::string::npos) return false;
    const size_t open = text.find('{', at);
    const size_t close = text.find('}', open);
    if (open == std::string::npos || close == std::string::npos) return false;
    const std::string body = text.substr(open, close - open);
    return body.find("__sync_synchronize()") != std::string::npos
        && body.find("seq++") != std::string::npos;
  }
  std::puts("  (could not open src/Live.h - run from the tree root)");
  return false;
}

static int fails = 0;
static void ok(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-62s %s\n", what, got ? "ok" : "FAIL");
}
static void eq(const char* what, long got, long want) {
  if (got != want) fails++;
  std::printf("%-62s got %8ld  want %8ld  %s\n", what, got, want, got == want ? "ok" : "FAIL");
}

int main() {
  std::puts("-- the wire constants and the 0.28 defaults --");
  eq("ESTIMATORS_RAN is byte-2 bit 0", live::kRawEstimatorsRan, 0x01);
  eq("PARK_REST_IS_NET is byte-2 bit 1", live::kRawParkRestIsNet, 0x02);
  {
    // ⚠️ B02: a 0.28 frame must NEVER carry byte 2 == 0. The app decodes a
    // zero byte 2 as "firmware before 0.28, flags unknown" and would file the
    // park figure as rectified. So the default is the park-semantics bit set,
    // from the struct initialiser, before any estimator pass.
    live::RawState fresh;
    eq("a fresh RawState already announces net park semantics",
       fresh.flags, live::kRawParkRestIsNet);
    eq("...and has not yet run the estimators", fresh.flags & live::kRawEstimatorsRan, 0);
    eq("carState defaults to Unknown (0 = null on the wire)", fresh.carState, 0);
    eq("capacityAh defaults to 0 (= not reported)", fresh.capacityAh, 0);
    eq("minFreeHeap defaults to 0 (= not reported)", (long)fresh.minFreeHeap, 0);
    eq("seq starts even (no write in progress)", (long)(fresh.seq & 1u), 0);
  }

  std::puts("\n-- the snapshot copies only a quiet, unchanged struct --");
  {
    live::RawState& w = live::raw();
    w = live::RawState{};
    w.parkRestAs = -5400.0f;
    w.parkRestSeconds = 36000;
    w.capacityAh = 50;
    w.carState = 1;
    w.minFreeHeap = 123456;

    live::RawState out;
    out.parkRestAs = 1.0f; out.parkRestSeconds = 1; out.capacityAh = 1;   // poison
    ok("seq even: the copy succeeds", live::snapshotRaw(&out));
    ok("...and the pair that gets divided arrived together",
       out.parkRestAs == -5400.0f && out.parkRestSeconds == 36000);
    eq("...capacityAh copied", out.capacityAh, 50);
    eq("...carState copied", out.carState, 1);
    eq("...minFreeHeap copied", (long)out.minFreeHeap, 123456);
    eq("...flags copied", out.flags, live::kRawParkRestIsNet);
  }
  {
    // The writer protocol: beginRawWrite (seq odd, fence) ... stores ... fence,
    // endRawWrite (seq even). Simulate a reader landing inside that window: the
    // writer has started and not finished, so seq is odd on every retry and the
    // reader must give up rather than hand back a half-written struct.
    live::RawState& w = live::raw();
    w = live::RawState{};
    live::beginRawWrite(w);                // writer entered
    eq("beginRawWrite leaves seq ODD (write in progress)", (long)(w.seq & 1u), 1);
    w.parkRestAs = 0.0f;                   // ...started zeroing for a new park
    live::RawState out;
    out.parkRestSeconds = 7;
    ok("seq odd: the copy is REFUSED", !live::snapshotRaw(&out));
    eq("...and the caller's struct was not touched", out.parkRestSeconds, 7);
    w.parkRestSeconds = 0;
    live::endRawWrite(w);                  // writer left
    eq("endRawWrite leaves seq EVEN (quiet)", (long)(w.seq & 1u), 0);
    ok("seq even again: the copy succeeds", live::snapshotRaw(&out));
    ok("...with both halves of the pair from the SAME generation",
       out.parkRestAs == 0.0f && out.parkRestSeconds == 0);
  }
  {
    // One full write cycle leaves seq even and incremented by two, which is
    // what lets the reader detect a write that began AND ended during its copy.
    live::RawState& w = live::raw();
    const uint32_t before = w.seq;
    live::beginRawWrite(w); w.restedS = 65; live::endRawWrite(w);
    eq("a complete write advances seq by exactly two", (long)(w.seq - before), 2);
    eq("...and leaves it even", (long)(w.seq & 1u), 0);
  }
  {
    // A write that began AND ended while the reader held a stale `before` is
    // the straddle case: seq is even again but not the value the reader saw.
    // snapshotRaw compares against `before`, so the simulated full cycle must
    // move seq to a DIFFERENT even value - a writer that did seq += 2 in one
    // step would also satisfy "+2", so pin that both halves exist and each
    // moves seq by exactly one.
    live::RawState& w = live::raw();
    const uint32_t s0 = w.seq;
    live::beginRawWrite(w);
    eq("beginRawWrite advances seq by exactly one", (long)(w.seq - s0), 1);
    live::endRawWrite(w);
    eq("endRawWrite advances seq by exactly one more", (long)(w.seq - s0), 2);
  }

  std::puts("\n-- the writer helpers carry the fences (source-text pin) --");
  // volatile orders nothing for the neighbouring plain stores, so a helper
  // reduced to a bare seq++ would compile, pass every check above, and leave
  // the torn pair exactly as it was. Pin the fence by name.
  ok("beginRawWrite() body contains __sync_synchronize()", helperBodyHasFence("beginRawWrite"));
  ok("endRawWrite() body contains __sync_synchronize()", helperBodyHasFence("endRawWrite"));

  std::puts("\n-- seq is not on the wire --");
  // Nothing to assert at the byte level here (the packer lives in Ble.cpp);
  // what this pins is that seq is a plain field the packer can simply skip.
  ok("seq is a 32-bit word", sizeof(live::raw().seq) == 4);
  {
    // The copy handed to the caller is NOT a generation counter: snapshotRaw
    // zeroes out->seq so nobody later compares two snapshots' seq fields and
    // reads a difference (or its absence) as meaning something.
    live::RawState& w = live::raw();
    live::beginRawWrite(w); w.restedS = 66; live::endRawWrite(w);
    live::RawState out;
    out.seq = 12345;
    ok("snapshot succeeds", live::snapshotRaw(&out));
    eq("...and out->seq is zeroed, not the writer's counter", (long)out.seq, 0);
  }

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
