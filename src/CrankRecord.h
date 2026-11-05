// The crank record: its geometry, its flash layout and its flag bits, kept free
// of Arduino so the host suites can include it:
//   g++ -std=gnu++11 -fsyntax-only -I src -x c++ - <<< '#include "CrankRecord.h"'
//
// ⚠️ THIS WAS IN Sampler.h, WHICH INCLUDES Arduino.h, SO NOTHING ON THE HOST
// COULD SEE A CrankMeta. Every pure helper that reads one - the crank gate, the
// plateau resistance, the wire packer - was therefore untestable by
// construction, and the struct whose sizeof() is folded into the flash ring's
// magic had no compile-time guard at all. Sampler.h includes this file, so
// every existing include path still sees exactly the same names.
//
// Same reason RestWindow.h and CrankSlots.h are pure.

#pragma once
#include <stdint.h>
#include <math.h>
#include "RestWindow.h"   // WaveformPoint

// Points kept per crank, fixed by the app's device contract
// (src/device/contract.ts, WAVEFORM_POINTS). The device samples the crank at
// full rate and decimates to this many points, PRESERVING THE VOLTAGE MINIMUM
// in each bucket so the dip survives decimation - a mean would average the
// trough away, which is the one feature the whole record is about.
// ⚠️ 256 UNTIL 2026-09-24, AND IT WAS THE ONLY THING LIMITING CRANK RESOLUTION.
// Not the ADC: at 3906 SPS a 16 ms inrush edge was ~62 conversions, and the
// sample rate was not the constraint on the stored trace. Not the app either - its
// decodeWaveform is `bytes.length / 4` and WAVEFORM_POINTS is referenced
// nowhere outside the simulator, so nothing on the wire cared. It was this
// constant and the RAM behind it.
//
// At 8192 points of 256 us each (kBucketSampInit x kAdcPeriodUs) the buffer
// spans 8192 x 256 us = 2.097 s before the width has to double.
// ⚠️ WHAT IT COSTS, RECOMPUTED FOR 8192 - this paragraph was written at 1024
// points and kept quoting 4192 B and a 32.8 KB RAM ring long after both were
// false. A record is 96 + 8192 x 4 = 32,864 B (the static_assert below holds
// it to that). RAM: ONE live record, g_live in Sampler.cpp, plus Store's one
// heap scratch copy for reads - the ring of kCrankCapacity holds 96-byte
// summaries, never waveforms. Flash: kMaxCranksOnDisk (12) x 32,864 B =
// 394,368 B of the 917,504 B LittleFS partition (0xE0000 in
// partitions_wifi16.csv), beside the sample log.
constexpr uint16_t kWaveformPoints = 8192;

// How many crank events are held in RAM. The contract reports this to the app
// as DeviceInfo.crankCapacity.
// The RAM ring holds CrankMeta (96 B), not CrankRecord (32,864 B), so 8 of
// them cost 768 bytes. See CrankMeta for why the waveform is not in here.
constexpr uint8_t kCrankCapacity = 8;

// ⚠️ THE DETECTOR IS ~80 ms LATE BY CONSTRUCTION, SO THE RECORD MUST START
// BEFORE IT FIRES. A crank is recognised by the 80 ms fast average falling
// below the 3 s average, which cannot happen until the event is already about
// 80 ms old - so the first stored point was never the start of anything. Chris's
// crank #1 opens at 10.958 V and 58.9 A, already under load, and its "rest"
// voltage of 12.00 V came from the slow EMA rather than from any sample in the
// record. These buckets run CONTINUOUSLY, whether or not a crank is happening,
// and are copied into the front of the waveform when one triggers.
//
// It began as 64 x 4 ms buckets (256 ms for 256 bytes of RAM); it is now 977
// single-conversion buckets, for the reasons below.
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

// ⚠️ THE ADC'S RATE IS WRITTEN, NOT INHERITED (0.43.0). AdcSense::configure()
// writes kAdcClockReg to the part's CLOCK register (it was left at the reset
// default, OSR 1024) and refuses to come online if it does not read back: the
// time axis below is computed from these numbers, never measured, so a part
// left at another OSR would stretch every trace by the ratio.
//
// ⚠️ WHY OSR 512 AND NOT 256. A frame is 96 SCLKs at kSpiHz 2 MHz = 48 us of
// clock alone, polled byte by byte on core 1 - and the ISR, the wake, the CRC
// and the float and soft-double arithmetic of a pass come on top of that. At
// OSR 256's 64 us all of it has at most 16 us, with nothing left for loopTask
// (priority 1, same core, 10 s watchdog). 128 us is the finest step with
// headroom; NEVER MEASURED ON A BOARD. kFastAlpha and kZeroFramesFast derive
// from the period. The rest EMA steps once per 256 us point (see Sampler.cpp).
constexpr uint16_t kAdcClockReg     = 0x030A;   // CH1_EN | CH0_EN | OSR 010b | PWR high-resolution
constexpr uint32_t kAdcOsr          = 128u << ((kAdcClockReg >> 2) & 7u);
constexpr uint32_t kAdcPeriodUs     = kAdcOsr / 4u;   // 8 MHz CLKIN / 2 / 512 = 7812.5 SPS, exactly 128 us
constexpr uint16_t kAdcSampleRateHz = (uint16_t)(1000000u / kAdcPeriodUs);   // DeviceInfo.sampleRateHz, a whole u16
// ⚠️ BUCKETS ARE COUNTED IN CONVERSIONS, NOT MICROSECONDS, so a bucket of N
// conversions is exactly N x kAdcPeriodUs and the stored time axis has no
// rounding in it at all. A microsecond target could only ever be met by
// overshooting to the next conversion, which is how every timestamp came out
// 2.4% short.
// ⚠️ TWO CONVERSIONS PER STORED POINT, HOLDING THE STORED WIDTH AT 256 us. One
// per point would make the 977-point pre-ring 125 ms instead of 250, and it
// cannot simply grow: pre_points caps at 1020 on the wire (BleWire.h byte 41).
// v_rest comes from the EARLIEST quarter of that history, and on the four real
// starts in test/fixtures a 125 ms history reads 43-69 mV lower (the fuel pump
// and ECU are already awake), 0.9-1.4 % off r_int. It would buy no
// stored resolution on any crank seen so far: all 90 started cranks in
// crank_events ran 993 ms or longer, past the 8192 x 128 us = 1.049 s buffer once
// the history is counted, so the first compression lands them back on 256 us
// anyway. v_min, i_at_vmin, i_peak and the t_ times are what gain: past the
// trigger they are judged on every conversion, and a bucket keeps its lowest
// voltage and that conversion's current, so the trough still survives before it.
constexpr uint16_t kBucketSampInit = 2;    // 2 x 128 us = 256 us
static_assert((uint32_t)kBucketSampInit * kAdcPeriodUs == 256,
              "kPreBuckets, the wire's byte 40-41 units and the rest window all assume a 256 us point");

// One decimated waveform point (WaveformPoint, RestWindow.h) is 4 bytes,
// matching SIZE.WAVEFORM_SAMPLE. CrankMeta is the source of the CrankEvent the
// app decodes - SIZE.CRANK_RECORD, 64 bytes on the wire since it grew from 44 -
// held here in native units; packCrank in lib/Ble/src/Ble.cpp does the byte
// packing, and not every field here is on the wire.
// ⚠️ THE SCALARS AND THE WAVEFORM ARE SEPARATE TYPES BECAUSE THE RAM RING DOES
// NOT NEED THE WAVEFORM. At 8192 points a full record is 32,864 B, so a ring of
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
  float    v_rest;        // the quiet pre-trigger mean - see restFromPreWindow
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
  // wave[]. Once a long crank has compressed, a stored point is a bucket of
  // several conversions (8 ms on the old fixed layout), so reading "when did
  // the voltage bottom out" off it quantises a 16 ms inrush to the bucket and
  // reads the bucket's minimum rather than the sample's. These are stamped
  // from the 256 us sample that actually set each extreme.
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
  // ⚠️ CONVERSIONS THE CRANK NEVER SAW, AND THE RECORD USED TO BE SILENT ABOUT
  // THEM. The sampler task can be starved - by a flash write, by the BLE stack,
  // by anything at a higher priority on its core - and a conversion it does not
  // read in time is simply gone. The waveform closes over the gap as though it
  // were not there, so a record missing the inrush edge looked exactly like a
  // complete one, and its v_min and dV/dI were whatever survived. Counted by
  // samplerTask from the gap between consecutive conversions (lostConversions
  // below) over the WHOLE span the record covers - the pre-trigger history
  // included, see PreLossRing - saturating at 65535, and announced by
  // kCflagSamplesLost, which is set only when the count is above 0.
  // ⚠️ SO 0 IS AMBIGUOUS ON ITS OWN: a record that lost nothing and a record
  // written before the field existed both read count 0, flag clear. Neither
  // the count nor the flag can tell them apart; the firmware version that
  // wrote the record can.
  uint16_t lost_samples;
  // ⚠️ A SECOND, LABELLED RESISTANCE, NOT A REPLACEMENT FOR r_int. Ohms, from
  // the starter's PLATEAU 150-400 ms after the trigger rather than the inrush
  // dip - see crank::plateauResistance in CrankAnalysis.h. Stored on flash and
  // printed by `crank dump` / `crank csv` for the report; it is NOT on the
  // wire (the 64-byte record has no spare byte) and it does NOT feed state of
  // health. NAN when the crank did not give enough plateau to compute it; 0.0
  // on a record written before the field existed, which means "not recorded".
  float    r_plateau;
  uint8_t  reserved[8];   // i_at_vmin, bucket_us, lost_samples and r_plateau came out of here
};

struct CrankRecord : CrankMeta {
  WaveformPoint wave[kWaveformPoints];
};

// ⚠️ THE FLASH FORMAT, ENFORCED BY THE COMPILER. Store.cpp folds
// sizeof(CrankMeta) into kMetaMagic and sizeof(CrankRecord) into kCrankMagic,
// so a field added in the wrong place - or a reorder that changes the padding -
// compiles, flashes, and then reads every ring already on a board as a foreign
// layout and resets it: real cranks off a real vehicle, deleted by a header
// edit. A new field comes out of reserved[], and these two lines prove it did.
static_assert(sizeof(CrankMeta) == 96, "flash ring magic folds sizeof in");
static_assert(sizeof(CrankRecord) == 96 + 4 * (uint32_t)kWaveformPoints,
              "CrankRecord must be CrankMeta followed by the waveform, unpadded");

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
// ⚠️ THE CRANK LOST CONVERSIONS WHILE IT WAS BEING RECORDED (lost_samples > 0).
// Its waveform has a hole the trace does not show, and its v_min, i_at_vmin and
// therefore r_int may be from either side of it rather than from the dip. On
// the wire as CFlag.SAMPLES_LOST. Neither the app (JS build 45) nor est::sohGate
// (0.44.0) refuses a crank for it: every crank since capture rev 2 carries it, so
// refusing it stopped health altogether (FD2). Bit 6 is the first free one - bit 5
// is kCflagPreSignFix.
constexpr uint16_t kCflagSamplesLost    = 1 << 6;

/* ---- the 0.34.0 stamps: crank flags bits 7-15 (plan 4.1, B4.7 SOH-4 / TEM-8) ------------------------- *
 * Spare bits of the u16 the record and the wire already carry (CrankRecord bytes 38-39), so no offset
 * moves, the flash layout is unchanged and a record written before 0.34.0 reads zeros there. The app reads
 * them only when CAPTURE_REV is non-zero (codec.ts captureRevFromFlags): a zero revision means "not
 * stamped", never "rested under 8 h, nothing lost". kSohRejectCflags (Estimate.h, bits 0/3/4) is not
 * touched by any of them.
 * ------------------------------------------------------------------------------------------------------ */
// Bit 7: 8 h or more since the engine last ran, on a synced clock (crank::rest8h below).
constexpr uint16_t kCflagRest8h          = 1 << 7;
constexpr uint8_t  kCflagCaptureRevShift = 8;     // bits 8-11
constexpr uint16_t kCflagCaptureRevMask  = 0x0F00;
constexpr uint8_t  kCflagLostLog2Shift   = 12;    // bits 12-15
constexpr uint16_t kCflagLostLog2Mask    = 0xF000;
/**
 * The capture revision this firmware stamps (plan 4.3): 1 before 0.29.0, 2 for 0.29-0.30, 3 for 0.31-0.33,
 * 4 from 0.34.0 (the crank temperature is the cached median, TEM-3), 5 from 0.43.0 (OSR 512: a wider digital
 * filter passband under v_min, i_at_vmin and i_peak, and min-of-two buckets).
 *
 * ⚠️ BUMP IT ON ANY CHANGE TO WHAT A RECORD MEASURES: the trigger, the buckets, how v_rest / v_min /
 * i_at_vmin are chosen, the r_int arithmetic, or the crank temperature source. The app splits resistance
 * trends at every revision boundary (APP_R_SEGMENT, the board's r_int one segment per revision); a change
 * shipped under the old number pools two different measurements as one. CLAUDE.md carries the same rule.
 */
constexpr uint8_t  kCaptureRev           = 5;

/** LOST_LOG2 (bits 12-15): 0 if no conversion was lost, else min(15, 1 + floor(log2 lost)). */
inline uint8_t lostLog2(uint32_t lost) {
  if (lost == 0) return 0;
  uint8_t b = 0;
  while (lost >>= 1) ++b;
  return (uint8_t)(b + 1u > 15u ? 15u : b + 1u);
}

/** The record's flags with bits 7-15 replaced by the stamps; bits 0-6 are kept as they are. */
inline uint16_t stampFlags(uint16_t flags, bool rest8h, uint8_t captureRev, uint32_t lost) {
  return (uint16_t)((flags & 0x007Fu) | (rest8h ? kCflagRest8h : 0u)
                    | ((uint16_t)(captureRev & 0x0Fu) << kCflagCaptureRevShift)
                    | ((uint16_t)lostLog2(lost) << kCflagLostLog2Shift));
}

namespace crank {

// The CDR's resistance condition: a rest of more than 8 hours (the app's REST_8H_S).
constexpr uint32_t kRest8hS  = 8u * 3600u;
// Engine evidence that began less than this before a crank is the start itself - key-on, a fuel pump
// priming, the crank's own Cranking classification - not a run before the rest (the app's restClass
// ignores the same last 120 s before a crank).
constexpr uint32_t kKeyOnS   = 120u;
// Evidence closer together than this is one episode (a drive with idle dips is one run, not many).
constexpr uint32_t kJoinS    = 120u;
// While an episode lasts, the engine epoch is queued for NVS at most this often, so a reboot mid-drive
// loses at most this much of it - and a value RESTORED from NVS is moved later by kPersistLagS (this plus
// the join) before it is trusted, so the loss can only make REST_8H rarer.
constexpr uint32_t kPersistEveryS = 600u;
constexpr uint32_t kPersistLagS   = kPersistEveryS + kJoinS;
// What NVS holds for "unknown" (engine activity seen on an unsynced clock). Distinct from 0, an ABSENT key;
// both restore as unknown (engineRestoreValue below).
constexpr uint32_t kEngineUnknown = 0xFFFFFFFFu;
// |I| at or above this in an estimator pass is engine evidence beside ENGINE_RUNNING (C16; the app's
// RESTART_AMPS): a smart-alternator car at 12.8-13.0 V never classifies as Charging, but it moves current.
// ⚠️ A REST_8H GUARD: raising it lets more driving pass as rest, so more starts are stamped rested.
constexpr float kEngineEvidenceAmps = 5.0f;

/**
 * The epoch main.cpp hands EngineClock::note(), and the sampler stamps a crank's end with: the clock only
 * when it has been SYNCED THIS BOOT, otherwise 0 (unsynced, so the evidence makes the reference unknown).
 *
 * ⚠️ NON-ZERO IS NOT SYNCED. After a reset clk::begin() restores the NVS floor (or carries the RTC through a
 * soft reset), so the clock reads plausibly while it lacks every second the board was unpowered. A drive
 * stamped on it lands hours early; after the phone's SetTime the next start would be measured against that
 * stale stamp and called rested (B4.7 review: a 12 h power cut, a 30-min drive before the sync and a
 * restart an hour later came out REST_8H). The app's log rows from the same drive carry the same early
 * stamps, so nothing downstream could contradict the bit.
 */
inline uint32_t engineEvidenceEpoch(bool clockSyncedThisBoot, uint32_t epochNow) {
  return clockSyncedThisBoot ? epochNow : 0u;
}

/**
 * The value EngineClock::restore() gets at boot, from NVS eng_ep and the newest crank on flash (0 = none).
 *
 * ⚠️ ONLY A RECORDED eng_ep AT LEAST AS NEW AS THE NEWEST CRANK. A crank's epoch is when a run STARTED, not
 * when it ended - the drive after it can last hours - so it can never stand in for the reference. Absent
 * (0: the first 0.34.0 boot over 0.33.0 NVS, or after clear()), an explicit unknown, or an eng_ep older than
 * the newest crank (the run that crank began has an unknown end, e.g. a reboot before its first write) all
 * restore UNKNOWN, and REST_8H stays clear until the engine is next seen on a synced clock.
 */
inline uint32_t engineRestoreValue(uint32_t savedEngEp, uint32_t newestCrankEpoch) {
  if (savedEngEp == 0u || savedEngEp == kEngineUnknown) return 0u;
  return savedEngEp >= newestCrankEpoch ? savedEngEp : 0u;
}

/**
 * REST_8H for a crank stamped `crankEpoch`, against `refEpoch` - the latest engine evidence before the
 * crank, already moved LATER by the clock residual when it was noted (EngineClock::note). `nowAllowanceS`
 * is how far this clock may be AHEAD now (soc::clockAllowanceS of the time since the last sync).
 *
 * Set only when the clock is synced, both epochs are known (0 = unknown: no evidence since a reboot with
 * no NVS value, or engine activity seen while the clock was unsynced), and the elapsed time is at least
 * 8 h AFTER taking the allowance off. Every unknown is "not established", never "rested": the app reads
 * a set bit as rested unless its own log shows the engine ran (restClass.ts), so this bit must not
 * over-claim.
 */
inline bool rest8h(uint32_t crankEpoch, uint32_t refEpoch, bool clockSynced, uint32_t nowAllowanceS) {
  if (!clockSynced || crankEpoch == 0u || refEpoch == 0u || crankEpoch <= refEpoch) return false;
  const uint32_t el = crankEpoch - refEpoch;
  return el >= nowAllowanceS && el - nowAllowanceS >= kRest8hS;
}

/**
 * When did the engine last run? (amendment C16: max(last crank end, last ENGINE_RUNNING), plus any
 * |I| >= 5 A pass, the app's RESTART_AMPS - a smart-alternator car at 12.8-13.0 V never classifies as
 * Charging, but it cranks and it moves current.)
 *
 * main.cpp feeds note() every estimator pass (and every finished crank's end); the sampler reads
 * refForCrankNow() through one 32-bit word published each pass. 0 everywhere means unknown.
 *
 * ⚠️ ACTIVITY ON AN UNSYNCED CLOCK MAKES THE REFERENCE UNKNOWN. A drive the board saw before the phone set
 * its clock cannot be stamped, and keeping the older stamp would make the next start look rested.
 */
struct EngineClock {
  uint32_t lastActive    = 0;   // newest evidence, moved LATER by its clock residual; 0 = unknown
  uint32_t prevEnd       = 0;   // lastActive of the run before the current one
  // The same two moments on the RAW clock, for the episode tests only. ⚠️ NOT the adjusted stamps: a
  // "young" episode sends a crank to the OLDER prevEnd, so judging youth on a stamp moved later would
  // call more episodes young and claim more rests - the loosening direction.
  uint32_t lastActiveRaw   = 0;
  uint32_t episodeStartRaw = 0;
  uint32_t lastQueued    = 0;   // the value last queued for NVS
  uint32_t queuedAt      = 0;   // the raw epoch it was queued at
  bool     dirty         = false;

  /** Restore from NVS: the saved value moved later by the persistence lag. 0 and kEngineUnknown are unknown. */
  void restore(uint32_t saved) {
    lastActive = prevEnd = (saved && saved != kEngineUnknown) ? saved + kPersistLagS : 0u;
    lastActiveRaw = episodeStartRaw = 0u;
    lastQueued = saved; queuedAt = 0u; dirty = false;
  }

  /**
   * One pass: `active` is engine evidence now, `nowEpoch` the clock (0 = unsynced), `readAllowanceS` how
   * far the clock may be BEHIND (soc::clockAllowanceReadS) - the stamp is moved later by it.
   */
  void note(bool active, uint32_t nowEpoch, uint32_t readAllowanceS) {
    if (!active) {
      // An episode that has ended is queued once more, so NVS holds its end.
      if (lastActive && nowEpoch && lastActiveRaw && nowEpoch > lastActiveRaw + kJoinS && lastQueued != lastActive)
        dirty = true;
      return;
    }
    if (nowEpoch == 0u) {   // evidence we cannot date: the reference is unknown until the next dated one
      if (lastActive || prevEnd || lastQueued) dirty = true;
      lastActive = prevEnd = lastActiveRaw = episodeStartRaw = 0u;
      return;
    }
    if (lastActiveRaw == 0u || nowEpoch > lastActiveRaw + kJoinS) { prevEnd = lastActive; episodeStartRaw = nowEpoch; }
    lastActiveRaw = nowEpoch;
    const uint32_t stamp = nowEpoch + readAllowanceS;
    if (stamp > lastActive) lastActive = stamp;
    if (lastQueued != lastActive && (queuedAt == 0u || nowEpoch >= queuedAt + kPersistEveryS)) dirty = true;
  }

  /** The value to queue for NVS when dirty (kEngineUnknown for unknown); call markQueued after handing it over. */
  uint32_t persistValue() const { return lastActive ? lastActive : kEngineUnknown; }
  void markQueued(uint32_t nowEpoch) { lastQueued = lastActive; queuedAt = nowEpoch; dirty = false; }

  /**
   * The reference a crank triggered at `nowEpoch` would be judged against: the previous run's end while
   * the current evidence is a YOUNG episode - it began within kKeyOnS and is still going, so it is the
   * start itself - otherwise the newest evidence.
   */
  uint32_t refForCrankNow(uint32_t nowEpoch) const {
    const bool young = nowEpoch != 0u && lastActiveRaw != 0u
                       && nowEpoch <= lastActiveRaw + kJoinS && nowEpoch <= episodeStartRaw + kKeyOnS;
    return young ? prevEnd : lastActive;
  }
};

}  // namespace crank

/**
 * How many conversions went missing in a gap of `dt_us` between two that
 * arrived.
 *
 * The ADC converts every kAdcPeriodUs exactly, so a gap of N periods means N-1
 * conversions were never read. ⚠️ UP TO TWO PERIODS IS CALLED JITTER, NOT A
 * LOSS: the task is woken by a notification, and a conversion read late makes
 * one gap long and the next short with nothing missed. That ceiling is the
 * shared contract's (dt <= 2 x period -> 0), and its cost is stated rather than
 * hidden: a SINGLE missed conversion lands at about 256 us and is counted only
 * when it lands past it. Anything longer is counted in whole periods.
 */
inline uint32_t lostConversions(uint32_t dt_us) {
  if (dt_us <= 2u * kAdcPeriodUs) return 0;
  return dt_us / kAdcPeriodUs - 1u;
}

/**
 * ⚠️ THE ADC CAN GO BACK TO OSR 1024 BEHIND THE FIRMWARE'S BACK, AND NOTHING ELSE
 * WOULD SAY SO. A power-on or pin reset of the part alone restores CLOCK while
 * the ESP32 runs on. Its frames still pass CRC, so the zero-frame watchdog stays
 * quiet, and a steady 256 us gap sits exactly on lostConversions' jitter ceiling -
 * while every time axis reads 2x short. A run of late gaps is what makes it worth
 * asking the part: this says when to read CLOCK, not that it has changed, so a
 * sampler merely running behind costs one register read per run.
 */
struct RateWatch {
  static constexpr uint32_t kLateUs = kAdcPeriodUs + kAdcPeriodUs / 2u;
  static constexpr uint8_t  kRun    = 64;
  uint8_t run = 0;

  bool note(uint32_t dt_us) {
    if (dt_us <= kLateUs) { run = 0; return false; }
    if (++run < kRun) return false;
    run = 0;
    return true;
  }
};

// The ceiling every running loss count saturates at. Far above the u16 the
// record stores, so a sum of several saturated terms cannot wrap.
constexpr uint32_t kLostCountCeiling = 0x00FFFFFFu;
inline uint32_t addLost(uint32_t sum, uint32_t more) {
  return (more > kLostCountCeiling - sum) ? kLostCountCeiling : sum + more;
}

/**
 * Lost conversions per pre-trigger bucket, kept in step with Sampler's g_pre.
 *
 * ⚠️ THE TROUGH IS IN THE PRE-TRIGGER HISTORY, SO ITS LOSSES MUST BE TOO. The
 * detector needs about 60 conversions (~8 ms) of v_fast falling before it
 * fires, and on every genuine crank recorded so far t_vmin is -1 to -7 ms -
 * inside the history seedFromPreRing copies into the front of the record. The
 * first version of SAMPLES_LOST counted only from the trigger on, so a stall
 * over the inrush trough - the one loss that understates r_int - produced a
 * record with lost_samples 0 and no flag: a wrong number with a false
 * assurance attached. So losses are kept per pre-ring bucket while no crank is
 * recording, and the trigger seeds the crank's count with every loss inside
 * the window the record actually holds.
 *
 * Fed exactly as the ring is: addGap() once per conversion that arrived
 * (BEFORE that conversion's bucket can close, so the gap that ENDS at a
 * conversion belongs to that conversion's bucket - including the trigger
 * conversion's own), closeBucket() wherever a point is pushed into g_pre, and
 * reset() wherever g_pre is emptied. A gap is attributed to the bucket of the
 * conversion that ended it, so a gap ending at the record's oldest point is
 * counted even though part of its hole lies before the record: it errs toward
 * the flag, never away from it.
 */
struct PreLossRing {
  uint16_t lost[kPreBuckets];   // saturated at 65535 per bucket
  uint16_t head;                // next bucket to write
  uint16_t used;                // closed buckets held, <= kPreBuckets
  uint32_t open;                // losses in the bucket still being filled

  void reset() { head = 0; used = 0; open = 0; }

  void addGap(uint32_t dt_us) { open = addLost(open, lostConversions(dt_us)); }

  void closeBucket() {
    lost[head] = (uint16_t)(open > 65535u ? 65535u : open);
    head = (uint16_t)((head + 1) % kPreBuckets);
    if (used < kPreBuckets) ++used;
    open = 0;
  }

  // Losses in the newest `points` closed buckets plus the open one - the
  // window seedFromPreRing copies, and the bucket the record continues.
  uint32_t seed(uint16_t points) const {
    const uint16_t n = points < used ? points : used;
    uint32_t sum = open;
    for (uint16_t k = 1; k <= n; ++k)
      sum = addLost(sum, lost[(uint16_t)((head + kPreBuckets - k) % kPreBuckets)]);
    return sum;
  }
};

/**
 * Whether a CrankMeta read back off flash can describe a real record.
 *
 * ⚠️ `points` SIZES EVERY COPY AND EVERY TRANSFER OF THE WAVEFORM, AND FLASH
 * HANDS BACK WHATEVER IS THERE. An erased slot reads 0xFFFF; a torn write
 * reads anything. A reader that trusted it would copy or send up to 4 x 65535
 * bytes from a buffer holding 4 x kWaveformPoints - past the end of the
 * shared scratch record and into whatever the heap put next to it. A record
 * that fails this is refused, never clamped: a clamped count would serve a
 * waveform that is part real and part neighbouring memory as though it were
 * a measurement. seq 0 is a slot that was never written - seq starts at 1.
 */
inline bool crankMetaSane(const CrankMeta &m) {
  return m.points <= kWaveformPoints && m.seq != 0;
}
