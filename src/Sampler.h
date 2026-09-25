// Sampler - continuous acquisition, running aggregates, and crank capture.
//
// ⚠️ THIS EXISTS BECAUSE poll() THREW AWAY 3905 OF EVERY 3906 SAMPLES. The ADC
// produces 3906 conversions a second and the bring-up firmware read ONE of them
// per second and discarded the rest. A crank dip bottoms out for 15-20 ms, so
// at 1 Hz you would have to be extraordinarily lucky to land a sample inside
// the event this product exists to measure. You would see 12.6 V, then 12.4 V a
// second later, and nothing in between.
//
//   void setup() { Sampler.begin(); }
//
// HOW IT RUNS. DRDY (GPIO4) falls at fCLKIN/2/OSR = 3906 Hz. That edge raises an
// interrupt which notifies a task pinned to core 1; the task does the SPI read.
// The read must not happen in the ISR - a 12-byte transfer at 2 MHz is ~48 us
// and SPI takes a mutex - so the ISR only notifies. Core 1 is chosen because the
// BLE stack lives on core 0, and a radio that stalls the sampler would put
// gaps in the one recording that has to be continuous.
//
// ⚠️ THE SAMPLER OWNS THE ADC WHILE IT RUNS. Nothing else may touch SPI or call
// AdcSense::sample() concurrently. The bring-up diagnostics (selftest, bridge,
// bitbang, probe) need the bus to themselves, so they stop() first and start()
// after. Console::dispatch does that for them.

#pragma once
#include <Arduino.h>

// Points kept per crank, fixed by the app's device contract
// (src/device/contract.ts, WAVEFORM_POINTS). The device samples the crank at
// full rate and decimates to this many points, PRESERVING THE VOLTAGE MINIMUM
// in each bucket so the dip survives decimation - a mean would average the
// trough away, which is the one feature the whole record is about.
// ⚠️ 256 UNTIL 2026-09-24, AND IT WAS THE ONLY THING LIMITING CRANK RESOLUTION.
// Not the ADC: at 3906 SPS a 16 ms inrush edge is ~62 conversions, and the
// sample rate has never been the constraint. Not the app either - its
// decodeWaveform is `bytes.length / 4` and WAVEFORM_POINTS is referenced
// nowhere outside the simulator, so nothing on the wire cared. It was this
// constant and the RAM behind it.
//
// At 1024 the buffer spans 1.02 s before the width has to double, so a 1.6 s
// crank is stored at 2 ms per point instead of 8. Costs 4192 B per record:
// 32.8 KB for the RAM ring of 8 (of 266 KB free) and 131 KB on a 896 KB
// LittleFS partition holding 16 KB. 2048 would give 1 ms and is affordable
// too, at 65 KB of RAM - a fifth of the chip - which is more than this is
// worth next to a BLE stack that allocates from the same heap.
constexpr uint16_t kWaveformPoints = 8192;

// How many crank events are held in RAM. The contract reports this to the app
// as DeviceInfo.crankCapacity.
// The RAM ring holds CrankMeta (96 B), not CrankRecord (32.9 KB), so 8 of them
// cost 768 bytes. See CrankMeta for why the waveform is not in here.
constexpr uint8_t kCrankCapacity = 8;

// How close to the pre-crank rest voltage counts as recovered. Shared by the
// state machine's own close condition and by t_recover_ms, so the number the
// record reports is the number the firmware actually acted on.
constexpr float kRecoverBandV = 0.4f;

// Current must cross this far POSITIVE (into the battery) to call the engine
// caught, having first drawn at least kCatchFromA out. Two thresholds rather
// than a zero crossing because the current rings either side of zero as the
// starter disengages, and a bare sign test fires on the first wobble.
constexpr float kCatchAmps  = 5.0f;
constexpr float kCatchFromA = 50.0f;

// ⚠️ THE DETECTOR IS ~80 ms LATE BY CONSTRUCTION, SO THE RECORD MUST START
// BEFORE IT FIRES. A crank is recognised by the 80 ms fast average falling
// below the 3 s average, which cannot happen until the event is already about
// 80 ms old - so the first stored point was never the start of anything. Chris's
// crank #1 opens at 10.958 V and 58.9 A, already under load, and its "rest"
// voltage of 12.00 V came from the slow EMA rather than from any sample in the
// record. These buckets run CONTINUOUSLY, whether or not a crank is happening,
// and are copied into the front of the waveform when one triggers.
//
// 64 x 4 ms = 256 ms of history: comfortably past the detector's own latency,
// with real quiet in front of it. Costs 256 bytes of RAM.
// ⚠️ 977 BUCKETS, AND THE WIRE FIELD IS SCALED TO SUIT - DO NOT READ THIS AS A
// COUNT THAT FITS A BYTE. An earlier version of this comment said the opposite:
// it capped the ring at 250 because pre_points is a u8 in byte 41. The ring was
// then raised to 977 to cover the detector's ~80 ms latency at one conversion
// per point, and the two paragraphs contradicted each other until the wire
// caught up. packCrank now sends pre_points/4 (cap 1020), so the constraint is
// 1020 buckets, not 255, and the app multiplies back. Changing either side
// without the other shifts every timestamp on the trace.
// 250 conversions = 64 ms at one-per-point. ⚠️ THAT IS SHORTER THAN THE
// DETECTOR'S OWN ~80 ms LATENCY, so it is sized in TIME and not in points:
// 977 x 256 us = 250 ms, which is what the pre-trigger has to cover to hold the
// start of a fall the detector has not noticed yet. 3.9 KB of RAM.
constexpr uint16_t kPreBuckets   = 977;

// ⚠️ BUCKETS ARE COUNTED IN CONVERSIONS, NOT MICROSECONDS. The ADC period is
// exactly 256 us (8 MHz / 2 / OSR 1024 = 3906.25 SPS), so a bucket of N
// conversions is exactly N x 256 us and the stored time axis has no rounding in
// it at all. A microsecond target could only ever be met by overshooting to the
// next conversion, which is how every timestamp came out 2.4% short.
constexpr uint32_t kAdcPeriodUs    = 256;
// ⚠️ ONE CONVERSION PER STORED POINT: THE RECORD IS THE RAW DATA. With 8192
// points that is 2.097 s captured with NO decimation at all - every sample the
// ADC produced, which is the natural stopping point. Going finer is impossible
// and going wider only buys duration, which compression already handles.
constexpr uint16_t kBucketSampInit = 1;    // 1 x 256 us, unfiltered

// One decimated waveform point. 4 bytes, matching SIZE.WAVEFORM_SAMPLE.
struct WaveformPoint {
  uint16_t v_mv;    // millivolts at the battery
  int16_t  i_da;    // deci-amps, signed; + = into the battery
};

// Matches the CrankEvent the app decodes (SIZE.CRANK_RECORD = 44 bytes on the
// wire). Held here in native units; BleLink does the byte packing.
// ⚠️ THE SCALARS AND THE WAVEFORM ARE SEPARATE TYPES BECAUSE THE RAM RING DOES
// NOT NEED THE WAVEFORM. At 8192 points a full record is 32.9 KB, so a ring of
// 8 would be 263 KB and the linker refuses it - dram0_0_seg holds far less
// static data than the chip's 320 KB of RAM suggests. It does not need to:
// finishCrank writes to flash FIRST, and every reader tries Store.loadCrank()
// before falling back to RAM. So the ring keeps the summary of the last few
// cranks in 96 bytes each and the waveform lives in one live buffer plus flash.
//
// ⚠️ A RAM-RING RECORD THEREFORE HAS points == 0 AND NO wave[]. That is only
// ever reached when LittleFS did not mount, and the console says so rather than
// drawing an empty trace.
struct CrankMeta {
  uint32_t seq;
  uint32_t uptime_ms;
  // ⚠️ WHEN THE CRANK HAPPENED, STAMPED AT CAPTURE. This did not exist, and
  // packCrank filled the wire field with Store.epochNow() AT TRANSFER TIME
  // instead - so every record in one download carried the same second, which
  // was the moment the phone asked for them rather than the moment the engine
  // turned. The app's baselineFromCranks sorts on that field to find the
  // EARLIEST cranks as its lifetime health anchor; with every key identical the
  // sort is a no-op and it anchored on the NEWEST instead, which is the most
  // worn. 0 means the board had never been time-synced when this was captured,
  // which is what the contract's "0 = no time sync at capture" already promises
  // - it is deliberately NOT back-dated from a later sync.
  uint32_t epoch_s;
  float    v_rest;        // V immediately before the dip
  float    v_min;         // V at the bottom
  float    v_max;         // V at the top - the alternator, once the engine caught
  float    i_peak;        // A, most negative = the biggest draw
  float    i_max;         // A, most positive = the biggest charge
  // ⚠️ THE CURRENT FROM THE SAME CONVERSION AS v_min, AND r_int MUST USE THIS.
  // r_int was (v_rest - v_min) / |i_peak| with v_min and i_peak latched by two
  // INDEPENDENT argmin tests - so the numerator and the denominator came from
  // different instants, under three separate comments in this repo asserting
  // that they came from the same one. A dV/dI built from a mismatched pair is
  // exactly the fiction the simultaneous-sampling ADC exists to prevent; the
  // board was undoing its own hardware in software.
  float    i_at_vmin;
  uint32_t duration_ms;
  // ⚠️ THE FOUR TIMES BELOW ARE TAKEN AT FULL RATE AND CANNOT BE RECOVERED FROM
  // wave[]. The stored waveform is decimated to 8 ms buckets, so reading "when
  // did the voltage bottom out" off it quantises a 16 ms inrush to the nearest
  // 8 ms and reads the bucket's minimum rather than the sample's. These are
  // stamped from the 256 us sample that actually set each extreme.
  // ⚠️ SIGNED, BECAUSE THE DIP CAN START BEFORE THE TRIGGER DOES. The detector
  // needs ~80 ms of fall to fire, and the pre-trigger ring now holds 250 ms of
  // history, so the voltage minimum genuinely can sit at a negative time. As
  // unsigned these wrapped to ~4.29e9 ms and printed as 49 days.
  int32_t  t_vmin_ms;     // trigger -> the voltage minimum
  int32_t  t_ipeak_ms;    // trigger -> the peak draw
  int32_t  t_recover_ms;  // trigger -> voltage back within kRecoverBandV of rest; 0 = never
  int32_t  t_catch_ms;    // trigger -> current reversed, i.e. the engine caught; 0 = never
  float    r_int;         // ohms, dV/dI from SIMULTANEOUS samples
  uint16_t cca_est;
  float    temp_c;
  uint16_t sample_count;  // raw samples that went into the record
  uint16_t flags;
  uint16_t points;        // valid entries in wave[]
  // ⚠️ SPACE FOR THE NEXT FIELD, SO THE NEXT FIELD IS FREE. The flash ring
  // stores this struct as raw bytes and its magic folds sizeof() in, so every
  // widening invalidates every record already on a board - twice now, and both
  // times the records were real cranks off a real vehicle that had to be
  // migrated rather than lost. Taking the next field out of here keeps sizeof
  // constant, so it costs a default value and no migration at all.
  // ⚠️ THE WAVEFORM'S TIME AXIS, ON THE WIRE. Without these the reader has to
  // GUESS, and the app was guessing wrong: decodeWaveform spreads the points
  // evenly across duration_ms (tMs = i*duration/(n-1)), but the points are
  // fixed-width buckets and duration_ms runs past the last one, so every
  // waveform was stretched by a few percent. With a pre-trigger region and a
  // bucket width that adapts, guessing stops being approximately right and
  // becomes simply wrong.
  //
  // Point i is at  (i - pre_points) * bucket_ms  milliseconds from the trigger,
  // so the pre-trigger region has NEGATIVE times - which is what it is.
  // ⚠️ MICROSECONDS, AND EXACT. This was bucket_ms, derived from a microsecond
  // TARGET that closeBucket never actually hit: it closed on the first sample
  // past the boundary, so a 8000 us target became 8192 us - a whole number of
  // 256 us conversions - and every timestamp in the dump was 2.4% short. The
  // width is now counted in CONVERSIONS, so it is an exact multiple of the ADC
  // period and there is nothing left to round.
  uint32_t bucket_us;
  uint16_t pre_points;    // how many leading points precede the trigger
  uint8_t  reserved[14];   // i_at_vmin and bucket_us came out of here
};

struct CrankRecord : CrankMeta {
  WaveformPoint wave[kWaveformPoints];
};

// Crank flag bits, from the contract's CFlag.
constexpr uint16_t kCflagCurrentClipped = 1 << 0;
constexpr uint16_t kCflagWaveformStored = 1 << 1;
constexpr uint16_t kCflagTempValid      = 1 << 2;
constexpr uint16_t kCflagRestUncertain  = 1 << 3;
constexpr uint16_t kCflagNoStart        = 1 << 4;
// ⚠️ CAPTURED BEFORE THE CURRENT-SIGN FIX (4bf5b0c). Set by the ring migration
// on a v1/v2 record. Those were taken while discharge read POSITIVE, so i_peak
// - which latches the most NEGATIVE sample - measured the alternator charging
// rather than the starter, and r_int and cca_est were derived from it. The
// numbers are not mis-signed, they are measurements of the wrong thing, so
// negating them does not repair them. The app's CFlag does not define this bit
// and will ignore it, which is the right behaviour for an old client.
constexpr uint16_t kCflagPreSignFix     = 1 << 5;

// A consistent snapshot of everything the slow consumers want. Taken under a
// critical section so volts and amps always come from the SAME conversion -
// which is the entire reason this board has a simultaneous-sampling ADC, and
// what makes a dV/dI internal-resistance number meaningful rather than a
// division of two readings taken at different instants.
struct Aggregates {
  float    volts;         // most recent
  float    amps;
  float    v_min, v_max;  // since the window was last reset
  float    i_min, i_max;
  float    v_mean;
  double   net_as;        // coulomb counter, amp-SECONDS since anchored
  uint32_t samples;       // conversions folded in since reset
  uint32_t dropped;       // conversions the task did not get to in time
  bool     cranking;
};

class SamplerClass {
 public:
  // Creates the task and attaches the DRDY interrupt. Call after
  // AdcSense.configure() has proved the part answers.
  bool begin();

  // The diagnostics need the SPI bus to themselves. stop() blocks until the
  // task has actually parked, so a caller can assume exclusive access when it
  // returns.
  void stop();
  void start();
  bool running() const { return running_; }

  Aggregates snapshot() const;

  // Mean volts and amps since the LAST call, then resets the accumulator - so
  // each caller gets the average over its own reporting interval.
  //
  // ⚠️ TELEMETRY MUST USE THIS, NOT snapshot(). snapshot().amps is the single
  // most recent conversion, and one conversion carries the full 5.35 uVrms of
  // the ADC's noise - which through a 100 uOhm shunt is 5.35 mA rms and about
  // 35 mA peak to peak. Pushed at 2 Hz that reads as a current that will not
  // sit still, when the underlying measurement is fine. Averaging the 1953
  // conversions between pushes divides the noise by sqrt(1953) = 44, taking it
  // to 0.12 mA rms. The samples are already being taken; throwing 1952 of them
  // away and sending the last one is the whole of the problem.
  void intervalMean(float *volts, float *amps, uint32_t *n);
  void resetWindow();          // clears min/max/mean, keeps the coulomb counter
  void anchorCoulomb(double amp_seconds = 0.0);

  // ---- crank capture -------------------------------------------------------
  // TOTAL cranks recorded since boot, not the ring depth. The app compares it
  // against what it already holds to decide whether to fetch, so it has to keep
  // counting past the point the ring starts overwriting.
  uint16_t crankCount() const;
  uint8_t  cranksStored() const;   // how many are actually retrievable
  // Newest first; index 0 is the most recent. Returns nullptr past the end.
  // ⚠️ SUMMARY ONLY - no waveform. Read a waveform through Store.loadCrank().
  const CrankMeta *crank(uint8_t index_from_newest) const;
  void clearCranks();

  // A crank is a FAST FALL: the 80 ms average dropping more than dipVolts()
  // below the 3 s average, while the voltage is under triggerVolts(). That
  // ceiling only says "the engine is not already running"; it is not a
  // description of how deep a crank goes, because that depends on the battery,
  // the starter and the weather.
  void setTrigger(float v_trigger, float v_release, uint32_t hold_ms);
  void setDipVolts(float v);

  // Drop the rest tracker onto the present reading. The contract's
  // Command.ForceOcv; the app's diagnostics screen has always offered the
  // button and the firmware had no case for the opcode, so it logged
  // "unhandled command" and the button did nothing.
  void forceOcv();

  // Command.ZeroCoulomb carries a u16 soc_permille - "anchor AT this state of
  // charge" - which the firmware used to discard. Nothing computes SoC yet, so
  // this is recorded rather than acted on, and reported so the value the app
  // sent is visible instead of silently dropped.
  void setSocAnchorPermille(uint16_t permille);
  uint16_t socAnchorPermille() const { return soc_anchor_permille_; }
  float triggerVolts() const { return v_trigger_; }
  float dipVolts()     const { return dip_v_; }

  // The deepest dip below the tracked rest voltage seen since the window was
  // reset, whether or not it triggered. This is the number that says why a
  // crank was missed, and it did not exist the first time one was.
  float deepestDipV() const;
  float restVolts() const;

  void printStatus() const;
  // Full detail for one crank, including its waveform, between CSV markers.
  void printCrank(uint8_t index_from_newest) const;
  // One row per stored crank - the summary table for the report.
  void printCrankCsv() const;

 private:
  volatile bool running_ = false;
  float    v_trigger_ = 12.6f;   // a ceiling, below any charging voltage
  float    dip_v_     = 0.4f;    // fall of the fast average below the slow one
  float    v_release_ = 12.0f;
  uint32_t hold_ms_   = 500;
  uint16_t soc_anchor_permille_ = 0;
};

extern SamplerClass Sampler;
