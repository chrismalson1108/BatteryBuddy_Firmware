// Store - crank records and the slow log, kept on flash so a brownout during
// the event does not take the record of it with them.
//
// ⚠️ NOT NVS, AND THE REASON MATTERS. NVS is 20 KB in this partition table
// (partitions_wifi16.csv), it is a key-value config store with wear levelling, and
// it is ALREADY shared between Calib, the clock floor, the SOC store and the OTA
// counter. (It used to say "the BLE bonding database" here: there is no
// bonding - nothing in lib/Ble pairs, encrypts or stores a key - and a comment
// that names a protection that does not exist is how it gets assumed.) A crank
// record with its waveform is 32.9 KB; a slow log at one row a minute is 17 KB
// a day. Putting either in NVS would crowd out the calibration, on a store that
// was never meant to hold a log.
//
// The same partition table already carries a 896 KB `spiffs` partition that
// nothing has ever used. LittleFS is mounted on it here - LittleFS rather than
// SPIFFS because it is power-fail safe, which is the entire point on a board
// whose defining event is a voltage collapse.
//
//   void setup() { Store.begin(); }
//
// Three rings, none of which can grow without bound - laid out, budgeted and
// justified in FlashLayout.h (read it before touching how this writes):
//   /crank/00..11   one CrankRecord each - twelve waveforms, oldest reused
//   /meta/NN        96-byte CrankMeta summaries, 512 of them - the crank HISTORY
//   /log/NN         12-byte LogSample rows, matching the app's LOG_SAMPLE
// Boards from before 0.30 carry /cranks.bin, /crankmeta.bin and /log.bin;
// begin() migrates them once and deletes them.

#pragma once
#include <Arduino.h>
#include "Sampler.h"
#include "LogSample.h"    // the 12-byte row, pure so the host suites can build one
#include "StorePolicy.h"  // when the log may write flash, and what it holds meanwhile
#include "PreSync.h"      // rows sampled before this boot's first SetTime, restamped from uptime (0.47.0)
#include "FlashLayout.h"  // kMaxCranksOnDisk, kMaxCrankMetas, and what fits the partition


/**
 * The storage health the board reports to the phone (RawState bytes 75, 93-95
 * and 121 under live::kRawStoreHealth). Added because the 2026-10-01 PANIC
 * was a full flash that nothing on the wire could show. Every number comes
 * from a measurement Store already makes (the free-space checks before each
 * write, and once after each crank save) - health() never walks the
 * filesystem, so it is safe to call at the 2 Hz telemetry rate.
 */
enum StoreSaveResult : uint8_t {
  kSaveNone           = 0,   // no crank saved since boot
  kSaveOk             = 1,
  kSaveRefusedSpace   = 2,   // the waveform was refused for lack of space (summary kept)
  kSaveWriteFailed    = 3,   // the waveform write itself failed
  kSaveSummaryRefused = 4,   // the waveform saved, its 96-byte summary did not
};
struct StoreHealth {
  bool    valid;          // mounted and measured at least once
  uint8_t freeBlocks;     // free 4 KB blocks at the last measurement, saturates at 255
  uint8_t freeMinBlocks;  // the lowest seen since boot
  uint8_t wavesStored;    // waveform files on flash, of kMaxCranksOnDisk
  uint8_t lastSaveResult; // StoreSaveResult
  uint8_t savesRefused;   // writes refused for lack of space since boot, saturates at 255
};

class StoreClass {
 public:
  bool begin();
  bool mounted() const { return mounted_; }
  /** Free LittleFS blocks right now (a filesystem walk - not for every loop pass). */
  uint32_t freeBlocks() const;
  /** The cached storage health for the phone - see StoreHealth. Never touches flash. */
  StoreHealth health() const;

  // ---- cranks --------------------------------------------------------------
  bool saveCrank(const CrankRecord &c);
  uint16_t crankCount() const;
  // Newest first. Returns false if there is no record at that index.
  bool loadCrank(uint8_t index_from_newest, CrankRecord *out) const;

  // ⚠️ READS ONLY THE SCALARS - USE THIS WHEREVER THE WAVEFORM IS NOT NEEDED.
  // A CrankRecord is 32.9 KB at 8192 points, and declaring one on the BLE or
  // console task stack (4 KB) overflows it. CrankMeta is the base class, so its
  // fields are the first 96 bytes of the stored record and can be read alone.
  bool loadCrankMeta(uint8_t index_from_newest, CrankMeta *out) const;

  /* ---- the same ring, addressed by SLOT, for a caller that walks it ------ *
   * ⚠️ EVERY age-indexed load above SORTS THE RING FIRST - twelve 96-byte
   * reads and twelve file opens - so a loop of twelve loadCrank(i) calls did
   * 156 opens, and the waveform transfer, which only wanted the one record
   * holding a seq, read all twelve 32.9 KB records to find it (W1-019). A
   * caller that needs the whole ring takes the order ONCE with slotOrder() and
   * loads by slot; a caller that needs one seq asks findSlotBySeq() and loads
   * that one slot.
   *
   * ⚠️ THE ORDER IS ONLY GOOD WITHIN ONE CALL. finishCrank, on the sampler
   * task, can rewrite a slot between two loop() passes - so compute the order
   * and consume it inside the same serviceBulk/print call, never cache it in a
   * member. A stale order presents the wrong crank under the right seq, which
   * is worse than a missed one.
   *
   * Every loader REFUSES a record that fails crankMetaSane() (CrankRecord.h):
   * a `points` above kWaveformPoints or a seq of 0 is a torn or erased slot,
   * and clamping it would serve part record, part neighbouring heap as a
   * measurement. It logs, returns false, and the BLE layer answers FRAME_ERROR
   * code 3 ("record failed validation") rather than a trace.
   * ----------------------------------------------------------------------- */
  /** Slot indices, newest seq first. Returns how many hold a record. */
  uint8_t slotOrder(uint32_t *out) const;
  bool loadCrankBySlot(uint32_t slot, CrankRecord *out) const;
  bool loadCrankMetaBySlot(uint32_t slot, CrankMeta *out) const;
  /** The slot holding `seq`, or -1. Reads the twelve metas, never a waveform. */
  int findSlotBySeq(uint32_t seq) const;

  // ⚠️ ONE SHARED 32.9 KB SCRATCH RECORD, ON THE HEAP, FOR EVERY READER THAT
  // NEEDS A WAVEFORM. A CrankRecord cannot be a local (4 KB task stacks) and
  // cannot be a static either - three of them overflowed dram0_0_seg, which
  // holds far less than the chip's 320 KB of RAM suggests. Returns nullptr if
  // the heap cannot give it up, and every caller must check rather than assume.
  //
  // ⚠️ IT IS NOT RE-ENTRANT, AND THIS COMMENT USED TO SAY IT DID NOT NEED TO
  // BE. "The console dump and the BLE waveform transfer are both brief" was
  // true when a transfer was one call; it now streams across ~22 loop()
  // passes, and Console.poll() runs in each of them. A `crank dump` typed
  // during a download loaded a second crank into the SAME buffer, and the
  // remaining frames went out with the other crank's samples - every CRC
  // valid, every frame a splice of two measurements (W1-017). So the transfer
  // HOLDS the buffer: holdScratch() after the transfer is armed, and scratch()
  // returns nullptr to anyone else until releaseScratchHold() at the
  // transfer's end, cancel or disconnect. The console already treats nullptr
  // as "summary only" and now says why.
  //
  // ⚠️ ALLOCATED ONCE AND NEVER FREED, ON PURPOSE. Freeing it at the end of
  // each transfer and re-mallocing 32 KB on a heap Bluedroid is fragmenting is
  // exactly how the next malloc fails; the one-time cost is the honest one.
  CrankRecord *scratch();
  bool scratchBusy() const { return scratch_busy_; }
  void holdScratch()        { scratch_busy_ = true; }
  void releaseScratchHold() { scratch_busy_ = false; }
  /**
   * Delete every crank on flash: the twelve waveforms AND the 512-entry
   * summary ring the phone's listing is served from. Waits, bounded, for a
   * crank in progress and refuses rather than races. Persists the highest seq
   * it deletes as a floor BEFORE removing anything - see highestMetaSeq() -
   * and refuses the clear if that floor cannot be written.
   */
  void clearCranks();

  // Highest seq in the WAVEFORM ring. The Sampler seeds its counter from the
  // max of this and highestMetaSeq() so sequence numbers stay monotonic ACROSS
  // REBOOTS - see the warning in Sampler::begin().
  // ⚠️ OVER EVERY SLOT, NOT THE HEADER'S `used` OF THEM. The first-ever crank,
  // torn between the record write and the header write by a brownout, left
  // slot 0 holding #1 under a header saying used = 0; the scan stopped at
  // used and the next start became #1 again (W2-025). begin() also repairs
  // `used` from the slots at mount, so crankCount() tells the phone the truth.
  uint32_t highestCrankSeq() const;
  // Highest seq in the SUMMARY ring - the one written FIRST in saveCrank, so a
  // crank whose 32.9 KB waveform write failed or was cut short by a reset is
  // still counted and its seq is never reused (W2-019).
  // ⚠️ ONLY FROM AN ENTRY THAT PASSED crankMetaSane(). The newest entry
  // unchecked would have seeded 0xFFFFFFFF from one erased summary; the next
  // crank's ++seq wrapped to 0 and was written as a record every loader
  // refuses. Walks newest-first to the first accepted entry; 0 when none.
  // ⚠️ AND NEVER BELOW THE CLEAR FLOOR. clearCranks() empties BOTH rings, so
  // without this the next boot would seed 0 and reuse #1 for a new crank the
  // phone then drops as a duplicate (see store::seqSeed in StorePolicy.h). The
  // floor is kept in NVS - the highest seq a clear deleted and, from 0.46.0,
  // the seq of every crank saved (seqFloor()); this returns
  // store::seqSeed(0, ring, floor), so Sampler::begin's max over the two rings
  // honours it without knowing it exists.
  uint32_t highestMetaSeq() const;
  /**
   * The crank-seq floor kept in NVS (key `seqfloor`); 0 when none was ever
   * written. From 0.46.0 it follows EVERY saved crank (saveCrank raises it to
   * the crank's seq before writing either file), as well as clearCranks(), the
   * 0.30 migration and `crank floor <n>`. So it survives anything short of an
   * NVS erase: a wiped or moved LittleFS seeds from it and numbering continues
   * above the last crank this board ever recorded (store::nextSeq).
   */
  uint32_t seqFloor() const { return seq_floor_; }
  /**
   * Raise the floor to `n` - NEVER lower it. True when the floor is at least n
   * afterwards (already, or the NVS write landed); false when it is below n and
   * the write failed or NVS is not open, which the caller must say.
   *
   * ⚠️ ONE WRITER AT A TIME. saveCrank calls it on the SAMPLER task and the
   * console (`crank floor`) and clearCranks on loopTask; two unlocked
   * read-compare-writes could land the lower value last and LOWER the floor.
   * A FreeRTOS mutex (not g_mux: an NVS write cannot sit in a critical
   * section) serialises the compare and the write.
   */
  bool raiseSeqFloor(uint32_t n);
  /** The highest seq in either ring, the floor NOT folded in (`crank floor` prints both). */
  uint32_t highestStoredSeq() const;

  /* ---- the crank HISTORY, separate from the waveforms ------------------- *
   * ⚠️ A CRANK IS TWO VERY DIFFERENT THINGS STUCK TOGETHER: a 96-byte summary
   * and a 32 KB waveform, so the waveform is 340x the size of the fact that a
   * start happened. The record ring holds twelve because twelve is what fits;
   * at two to four starts a day that is three to six days of memory, and a
   * week away from the car loses the earliest ones for good.
   *
   * The summaries alone are cheap. This ring holds kMaxCrankMetas of them in
   * 49 KB - months rather than days - so losing a waveform to the wrap stops
   * meaning losing the knowledge that the crank happened, what its resistance
   * was, or how cold it was. That is most of the value at 0.3% of the size.
   * ----------------------------------------------------------------------- */
  uint16_t metaCount() const;
  /**
   * Newest first, from the history ring. REFUSES an entry that fails
   * crankMetaSane(), like every other loader: an erased or torn summary (seq
   * 0xFFFFFFFF, points 0xFFFF) is logged and returns false, never served - and
   * never seeds the crank counter (see highestMetaSeq).
   */
  bool loadMeta(uint16_t index_from_newest, CrankMeta *out) const;
  /** Is the full waveform for this seq still on the device? */
  bool hasWaveform(uint32_t seq) const;

  /* ---- durability, which is the phone's to declare ---------------------- *
   * ⚠️ THE DEVICE CANNOT SEE SUPABASE. It has no WiFi; there are two hops -
   * device to phone, phone to cloud - and it can only observe the first. So
   * the phone tells it, and the two facts are kept SEPARATE:
   *
   *   ackedSeq    the phone has received this crank
   *   durableSeq  the phone has confirmed the cloud has it
   *
   * Only the second authorises reuse. Freeing a waveform on the ack alone
   * means a phone that is reinstalled, or never gets signal, takes the only
   * copy with it - and the failure is silent and total.
   *
   * ⚠️ BOTH ONLY EVER MOVE FORWARD. A phone that has just been restored from
   * a backup, or a second phone that has synced less, would otherwise wind the
   * watermark back and re-protect waveforms that are already safe - harmless -
   * or, if it moved durableSeq back, make the device think data was lost that
   * is not. Monotonic is the honest reading of "somebody confirmed this".
   * ----------------------------------------------------------------------- */
  bool setAckedSeq(uint32_t seq);
  bool setDurableSeq(uint32_t seq);
  // ackedSeq is RECORDED FOR DIAGNOSTICS ONLY; only durable_seq_ gates reclaim
  // (chooseWaveformSlot never reads acked_seq_). It is kept because "the phone
  // has it but the cloud does not" is the state worth seeing on the console
  // when a waveform is about to be overwritten.
  uint32_t ackedSeq() const   { return acked_seq_; }
  uint32_t durableSeq() const { return durable_seq_; }

  // ---- slow log ------------------------------------------------------------
  // Call from loop(); writes a row every intervalSeconds.
  void poll();

  /**
   * Keep poll() off the flash while a crank is plausible.
   *
   * ⚠️ main.cpp DECIDES, EVERY PASS, FROM store::flashHold() - see StorePolicy.h
   * for the policy and for what it costs. While held, poll() still samples on
   * its cadence but appends the row to a RAM ring (store::kHeldRows) instead of
   * opening LittleFS; when released it writes ONE held row per pass, oldest
   * first, so no single loop() pass grows long, then resumes. saveCrank() is
   * never held: the crank is the measurement, the row is the chart.
   */
  void setFlashHold(bool held);
  bool flashHeld() const { return flash_hold_; }
  /**
   * Write one row on the next poll(), whatever log_interval_s_ says (0.34.0,
   * B5.2): main.cpp calls it at every parked load transition (LogTrigger.h).
   * The flash hold and the RAM queue still apply, a row never shares an epoch
   * second with the one before it, and the row format is unchanged. With the
   * log off (interval 0) nothing is written.
   */
  void requestRow();
  bool rowRequested() const { return row_requested_; }
  /** Rows waiting in RAM for the hold to lift - for the console's `store`. */
  uint8_t heldRows() const { return held_.count; }
  void setLogInterval(uint16_t seconds);
  uint16_t logInterval() const { return log_interval_s_; }

  /* ---- the OCV recovery curve, at a resolution worth plotting ----------- *
   * ⚠️ THE WORRY WAS THAT OCV WOULD BE LOGGED AT CRANK RATE AND FILL THE
   * FLASH. It is the opposite. Only a crank is a waveform - 8192 points, 32 KB
   * an event. An OCV stores five numbers: V0, V1, V2, the fit and the method.
   * Coulomb counting stores two accumulators and eight gains, overwritten.
   * The only continuous stream is this log at one row a minute, 17 KB a day.
   *
   * Which leaves a 65-minute recovery described by SIXTY-FIVE POINTS, and the
   * interesting part - the fast rise in the first ten minutes, where the fit
   * is most sensitive - by ten. That is too coarse to plot the curve the CDR
   * plots, or to check the windows against the raw data afterwards.
   *
   * So the log runs FASTER during a rest, not slower: 10 s for the first 70
   * minutes, which is 390 points and 4.6 KB. One crank waveform is seven times
   * that. It reverts on its own, so the ring still spans a week.
   * ----------------------------------------------------------------------- */
  void beginRestCapture();
  void endRestCapture();
  bool restCapturing() const { return rest_capture_; }

  /**
   * ⚠️ A DRIVE DESERVES THE SAME RESOLUTION AS A REST, and for the same
   * reason. At one row a minute a fifteen-minute drive is fifteen points -
   * enough to say the alternator was up, not enough to see it cycling, to find
   * where the load spiked, or to colour a route by what the battery was doing.
   * A drive is minutes rather than days, so the cost is bounded the way the
   * OCV window's is: 15 minutes at 10 s is 90 rows, 1 KB.
   *
   * Shares the machinery with the rest capture because they are the same
   * thing - log faster while something is happening - and two flags racing
   * over one interval is how it would end up stuck fast.
   */
  void setDriveCapture(bool on);

  /**
   * The state of charge to stamp on the next log rows, from main's estimator.
   *
   * WARNING: THE SENTINEL IS LOAD-BEARING. s.soc was hardcoded 0xFFFF - "not
   * computed", NOT zero percent - so the history chart has never had a charge
   * curve for any real board: 0 non-NULL rows across 2,665 on one and 5,279 on
   * another, against 169 of 169 on the simulator. Pushing the value in keeps
   * Store free of the estimator, and passing `anchored` keeps the distinction
   * the sentinel exists for: an UNANCHORED number is a guess with no rest
   * behind it and must still be written as 0xFFFF, not as a percentage.
   */
  void setSoc(float pct, bool anchored);
  uint32_t logRows() const;
  void clearLog();

  // Reads rows into a caller buffer, oldest first. Returns how many were read.
  // ⚠️ FOR A ONE-SHOT READER. It re-derives which slot is oldest on every
  // call, so a reader that spans loop() passes on a full ring sees row k mean
  // a different row after each writeRow (W1-004). Such a reader uses the pair
  // below.
  uint16_t readLog(uint32_t first_row, LogSample *out, uint16_t max) const;

  /* ---- the same rows, read under a LATCHED base (W1-004) ------------------ *
   * The samples transfer streams across ~20 passes while poll() keeps writing.
   * It takes logOldestRow() once when it starts and reads with readLogFrom():
   *
   *   const uint32_t base = Store.logOldestRow();        // at BULK_SAMPLES
   *   ... per pass:
   *   const size_t got = Store.readLogFrom(base, row, buf, 64);
   *   if (!got && row < rows_total) -> FRAME_ERROR 4, the ring moved; the app
   *                                     retries once from a fresh latch
   *   if (!got)                     -> the end of the log, as readLog()
   *
   * readLogFrom returns 0 the moment a row at or past `row` has been
   * overwritten since the latch - k appends destroy relative rows 0..k-1, so
   * that is k > row - rather than re-deriving and silently serving a newer row
   * under the old index. Rows behind the cursor may be overwritten freely; on
   * a full ring that is every append. It decides through
   * store::logRowsIntactFrom (StorePolicy.h), which the storepolicy vectors
   * pin: appends before the wrap hold, and after it a read holds while the
   * overwrites stay behind the cursor.
   * ----------------------------------------------------------------------- */
  uint32_t logOldestRow() const;
  size_t readLogFrom(uint32_t base, uint32_t first_row, LogSample *out, size_t max) const;

  /**
   * A run of rows a transfer can decide WITHOUT reading them (0.30.1).
   *
   * From relative row `first_row` under the latched `base`, the rows up to the
   * end of their segment (at most `max`) - when that segment's epoch bounds say
   * every one of them is inside [since, until] (*all = true) or none is
   * (*all = false). Returns that many rows, or 0 when it cannot decide without
   * reading: a segment that straddles the window, bounds not known, or rows
   * that are no longer intact. On 0 the caller reads with readLogFrom, which is
   * also what reports the end of the log or a ring that moved - so the two
   * passes keep exactly the refusals they had. Never touches flash.
   * See store::windowVerdict.
   */
  uint32_t logRunDecided(uint32_t base, uint32_t first_row, uint32_t max,
                         uint32_t since, uint32_t until, bool *all) const;

  // Dumps the log to the console as CSV, for pasting straight into Excel.
  void printCsv(uint32_t max_rows = 0) const;

  void printStatus() const;

  // The device's wall clock, set by the app's SetTime command. 0 = never synced.
  // ⚠️ BOTH DELEGATE TO clk:: AND MUST NOT GO BACK TO millis(). The old
  // epochNow body was the epoch at boot plus millis()/1000, and millis() is UPTIME
  // - it does not advance while the board sleeps. The power work makes sleeping
  // the normal state of a parked car, so that arithmetic would compress every
  // overnight rest into the few seconds the board happened to be awake, which
  // is exactly the measurement the OCV windows depend on. See Clock.h.
  //
  // ⚠️ `nowEpoch` IS THE PHONE'S TIME NOW, PASSED THROUGH UNCHANGED. This was
  // setEpochAtBoot(uint32_t e), and the name made Ble.cpp compute
  // `epoch - millis()/1000` to feed it - the epoch at boot - which this method
  // then handed to the clock as NOW. Every SetTime set the clock back by the
  // uptime (W2-020). The rename is the fix's load-bearing part: the old
  // arithmetic no longer reads as correct against a parameter named nowEpoch.
  void syncClock(uint32_t nowEpoch);
  uint32_t epochNow() const;
  /**
   * millis() when the SetTime write arrived (0.47.0, review R-F2): Ble's write
   * callback stamps it and servicePending passes it in just before syncClock,
   * so the held rows are restamped against the moment the phone's epoch was
   * true, not a loop pass later.
   */
  void noteSetTimeArrival(uint32_t ms);

  /**
   * Pre-sync rows (0.47.0, PreSync.h): rows sampled before the first SetTime of
   * a boot whose RTC no phone set, held in RAM and restamped from uptime.
   * Reported on the console (`store`) and in Status bytes 16-19 (BleWire.h).
   */
  bool     preSyncHolding()   const { return presync_.holding; }
  uint32_t preSyncRestamped() const { return presync_.restamped; }
  uint32_t preSyncDropped()   const { return presync_.dropped; }

 private:
  bool     mounted_        = false;
  uint16_t log_interval_s_ = 60;
  // ⚠️ THE CONFIGURED INTERVAL IS REMEMBERED SEPARATELY. `log every N` on the
  // console is the user's setting; a rest must not silently become it, and
  // must not clobber a change made during the rest either.
  uint16_t base_log_interval_s_ = 60;
  bool     rest_capture_ = false;
  float soc_pct_ = NAN;
  bool  soc_anchored_ = false;
  uint32_t last_log_ms_    = 0;
  bool     first_row_written_ = false;   // see the note in Store::poll
  bool     floor_saved_this_boot_ = false;   // the first synced poll advances the floor once
  bool     flash_hold_ = false;          // see setFlashHold
  bool     row_requested_ = false;       // see requestRow (B5.2)
  store::HeldRows held_{};               // rows sampled while held; reset in begin()
  // Pre-sync rows (PreSync.h). Decided on the first poll of the boot, storage
  // malloc'd only on a holding boot and freed when the last row is on flash.
  presync::Buffer presync_{};
  presync::Row   *presync_rows_ = nullptr;
  bool            presync_decided_ = false;
  /** Decides, once per boot, whether rows wait for the first SetTime. */
  void decidePreSync();
  /** Frees the pre-sync storage once nothing is pending (counters kept). */
  void releasePreSync();
  /** Where a freshly built row goes: held for SetTime, queued behind held rows, or written (true). */
  bool placeRow(const LogSample &s, bool requested = false);
  uint32_t        settime_ms_ = 0;          // noteSetTimeArrival
  bool            settime_ms_valid_ = false;
  /** Sample one row now. False when there is nothing worth writing. */
  bool buildRow(LogSample *out) const;
  /** The LittleFS write of one row - the part the hold keeps off the flash. */
  void writeRow(const LogSample &s);
  /** Rows first_row.. from a ring whose oldest slot is `oldest`; both readers use it. */
  size_t readLogAt(uint32_t oldest, uint32_t used, uint32_t first_row, LogSample *out, size_t max) const;
  uint32_t last_clock_save_ms_ = 0;
  CrankRecord *scratch_ = nullptr;
  bool scratch_busy_ = false;    // a BLE transfer is streaming out of scratch_
  uint32_t acked_seq_   = 0;     // diagnostics only - see ackedSeq()
  uint32_t durable_seq_ = 0;
  // The NVS floor - see seqFloor(). Read by the sampler (finishCrank) while
  // loopTask may raise it: one aligned 32-bit store, so a reader sees the old
  // value or the new one. Written only under the floor mutex (raiseSeqFloor).
  volatile uint32_t seq_floor_ = 0;
  /** The summary ring's highest accepted seq, WITHOUT the floor; 0 when none. */
  uint32_t highestMetaRingSeq() const;
  uint32_t log_row_fails_ = 0;   // writeRow short writes this boot; the first is LOGged (W2-100)
  uint32_t waveform_refusals_ = 0;   // waveforms refused for lack of space this boot
  volatile uint8_t last_save_ = kSaveNone;   // StoreSaveResult of the last saveCrank
  // Which /crank/NN files hold a valid waveform. Set by scanSlots() at boot and
  // by saveWaveform() on the sampler task; read by the loaders on loop(). One
  // 16-bit store, so a reader sees the slot before or after, never half.
  volatile uint16_t slot_bits_ = 0;
  void scanSlots();
  /** The waveform alone, into the slot chooseWaveformSlot picks. See its note. */
  bool saveWaveform(const CrankRecord &c, uint32_t *slotOut);
  /** The pre-0.30 files, once (see the note on its definition). */
  void migrateLegacy();
  void migrateLegacyRing(const char *path, uint32_t magic, const char *marker, void *ring, bool summaries);
  void migrateLegacyCranks();
  bool carryWaveform(const CrankRecord &rec);
  /**
   * Which slot the next waveform should take. See the note on its definition.
   *
   * ⚠️ TAKES NOTHING. It used to take `const struct RingHeader &`, which
   * FORWARD-DECLARES a ::RingHeader at global scope - a different type from
   * the RingHeader in Store.cpp's anonymous namespace. Every use in the .cpp
   * then failed with "reference to 'RingHeader' is ambiguous", which names the
   * type rather than the declaration that invented a second one. It never
   * needed the header anyway; it reads the slots itself.
   */
  uint32_t chooseWaveformSlot() const;
  /** Read a record's scalars from a SLOT index, not an age index. */
  bool readSlotMeta(uint32_t slot, CrankMeta *out) const;
  bool appendMeta(const CrankMeta &m);
  /** Slot indices ordered newest-seq first. Returns how many were filled. */
  uint8_t orderSlotsByAge(uint32_t *out) const;
};

extern StoreClass Store;
