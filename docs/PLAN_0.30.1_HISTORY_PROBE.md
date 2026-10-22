# 0.30.1 - the history download answers in time

Written 2026-10-02, before the change.

## What the field data says

After Lukesmobile took 0.30.0 (2026-10-02 ~03:45 UTC), every history download
("Downloading history", BulkOp.Samples) failed with **timed out** - 3 of 3 - and
no log rows have reached the cloud since 01:09. "Timed out", not "stalled",
means the phone received NO frame within its 15 s first-frame limit. The
Millennium Falcon on 0.29.1 fails the same way intermittently (6 times on
2026-10-02), so the cause predates 0.30 and 0.30 made it worse.

## Why

`BULK_SAMPLES` cannot send its Header until it knows how many rows are in the
window, so the Probe pass reads the ENTIRE log - up to 10,000 rows, 64 per
`readLogFrom` - before the first frame leaves. That is 157 reads whatever the
window is, even when the phone wants only the last minute. In 0.30's segmented
log each read is a path lookup, an open, a header read, a seek, a read and a
close, so the scan is slower than 0.29's single-file one.

The Send pass has the same shape: rows outside the window between
`first_in_window` and the end are read and discarded, with no frame going out,
so a log with a backward clock step in it can stall the transfer too.

## What is NOT the fix: a binary search on epoch

The rows are in write order, not epoch order. `clk::syncFromPhone` can step the
clock BACK (the RC oscillator runs up to ~30 min/day fast and the phone
corrects it), and rows written before the first sync are stamped 0. The app's
reboot lookback asks for the last few hours on purpose. A search assuming order
would silently drop rows exactly in those cases.

## The fix: per-segment epoch bounds

The log is 31 segment files of 340 rows. Store keeps, in RAM, the lowest and
highest `epoch_s` of the rows in each segment:

- **computed at boot** in `SegRing::load()` (one streaming read per segment,
  ~124 KB once), so the first sync after a reset is fast too;
- **widened before every append** and reset when a segment starts a new lap,
  so the bounds always contain every row in the file. Bounds that are too wide
  are always safe - they only send a segment down the slow path;
- **unknown** after a failed read, which also means the slow path.

`Store.logRunDecided(base, row, max, since, until, &all)` answers for the run
of rows from `row` to the end of its segment: all inside the window, all
outside, or "read them" (a straddling segment, unknown bounds, rows no longer
intact). The Probe counts a decided run without reading it; the Send skips a
run that is all outside. Everything else is the existing 64-row read, so the
per-row filter stays the ground truth and the count and the rows sent cannot
disagree. The rows written to flash, the wire format and the app are unchanged.

An incremental sync then reads one or two segments instead of 31.

## Tests (before merging)

- `storepolicy_vectors`: `windowVerdict` against brute force over every key in
  small ranges.
- Storage harness, new `probe` scenario, on the real `Store.cpp` and littlefs:
  a wrapped 10,000-row log with backward clock steps and unsynced (epoch 0)
  rows; for many windows, the new Probe+Send must give exactly the rows a
  brute-force filter of the model gives, in order, and the same count as the
  old full scan; the same after a reboot (bounds rebuilt by `load()`); rows
  appended between Probe and Send must give the same rows or a refusal, never a
  mismatched count; and the flash bytes read by an incremental sync must fall
  by at least 10x.
- Every existing host suite and scenario, and `pio run` with no warnings.

## Results (storage harness, real Store.cpp on littlefs v2.9.1)

- Incremental sync (the last two minutes of a full, wrapped log), flash read by
  the Probe: **0.30.0 5,676,928 bytes; 0.30.1 23,808 bytes** - 238x less. The
  0.30.0 figure is far more than the 120 KB of rows because every 64-row read
  repeats the path lookups and metadata reads of an open.
- 47 windows over a wrapped log with two backward clock steps, 40 unsynced
  (epoch 0) rows and a burst of equal stamps: the rows sent are exactly a
  row-by-row filter of what was logged, and the 0.30.0 scan counts the same.
- After a reboot the same, and the first sync is as fast (bounds rebuilt at
  boot). Boot reads 1,316,864 bytes against 1,209,344 without the bounds:
  about 107 KB more, once.
- Rows logged between Probe and Send: 5 and 400 (a segment started and one
  dropped) give exactly the latched rows; the whole log under appends is
  refused or exact.
- Control: the same scenario with the bounds switched off passes every
  correctness check and fails both speed checks.
- Host suites all pass (2146 harness checks); `pio run` 0 warnings,
  1,372,437 B (87.3 %), RAM +584 B.

## Not in this change

`BULK_LIST_CRANKS` has the same shape - its Probe reads every one of up to 512
summaries, one file open each, at 16 per loop pass - but the ring holds tens of
summaries today, not 512, and it is written from the sampler task, so bounds
there need their own concurrency story. Recorded here so it is done before the
summary ring fills (a few months at three cranks a day).

## 0.30.2 - the follow-up review's one should-fix

A read-only review after the 0.30.1 merge found no correctness problem and
one stack problem: `boundFromFile`'s 768-byte buffer was inlined into
`SegRing::load()`, growing its frame from 400 B to 1200 B (`entry a1, 0x4b0`
in firmware.elf) - for BOTH rings, though only the log uses it. `load()` also
runs for the summary ring on the sampler task's 4 KB stack, through
`saveCrank -> appendMeta -> appendMany`'s size-mismatch branch, which is the
crank-save path. 0.30.2 marks `boundFromFile` noinline and calls it only for
a keyed ring: `load()` is back to `entry a1, 0x190` (400 B), and the 848 B
frame exists only while the log ring is read, on the loop task. Also: a
record larger than the buffer leaves the bounds unknown instead of looping,
pinned by a static_assert, and "is this segment ours" is decided once.

