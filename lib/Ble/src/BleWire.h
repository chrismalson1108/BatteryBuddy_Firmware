// The byte layouts of the BLE contract, as pure functions.
//
// ⚠️ THIS IS THE FIRMWARE HALF OF A CONTRACT WRITTEN TWICE. The other half is
// BatteryBuddy/src/device/contract.ts + codec.ts. Every offset below is quoted
// from there; test/wire_vectors.cpp packs fixed inputs through these functions
// and compares the bytes with the hex the app's tests pin, so a moved field
// fails a host suite in seconds instead of decoding as plausible garbage on a
// phone. Change an offset here and the suite fails - which is the point: then
// change the app, the fixture and the comment, in that order, in one change.
//
// ⚠️ NO ARDUINO. Ble.cpp cannot be compiled on a host, which is why nothing
// tested it for a year (W2-039). Everything here depends only on <stdint.h>,
// <string.h>, <math.h> and the project's other pure headers, and compiles as
// gnu++11 - the board's standard - which scripts/run_host_tests.sh checks:
//   g++ -std=gnu++11 -fsyntax-only -I src -I lib/Ble/src -x c++ - <<< '#include "BleWire.h"'
//
// Ble.cpp gathers the live values (Calib, Sampler, ESP.*) into the *Inputs
// structs and calls the packer; the packer never reaches for a global. That is
// what lets the same bytes be produced on a laptop.
//
// Byte order is LITTLE-ENDIAN throughout - the ESP32's native order and the
// app's DataView default - so nothing is swapped on either side.
//
// ⚠️ NAMED BleWire.h, NOT Wire.h, BECAUSE Wire.h IS ARDUINO'S I2C LIBRARY. With
// lib_ldf_mode = deep+ every file that includes Ble.h gets lib/Ble/src on its
// include path, so a Wire.h here shadowed <Wire.h> for Console.cpp and the
// temperature sensor's driver: "'Wire' was not declared in this scope" at the
// I2C scan, found by the ESP32 build and invisible to every host suite. The
// plan named it Wire.h; the collision decided otherwise.

#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "Opcodes.h"
#include "../../../src/CrankRecord.h"   // CrankMeta, kCflag*
#include "../../../src/Live.h"          // live::RawState
#include "../../../src/CarState.h"      // car::State, car::telemetryFlags
#include "../../../src/CalibPolicy.h"   // calpol::itcWire, Config bytes 36-37 (0.34.0)
#include "../../../src/CrankDiag.h"     // crankdiag::Result - the diagnostics frame (0.50.0)
#include "../../../src/ChargeDiag.h"    // chargediag::Drive

namespace wire {

// ⚠️ 2 SINCE THE CRANK RECORD GREW FROM 44 TO 64 BYTES. The app reads this out
// of DeviceInfo and picks the record layout from it, so an older app talking to
// this board still parses telemetry and simply sees the shorter record it knows
// - the version byte is the whole mechanism that makes the change safe.
constexpr uint8_t  CONTRACT_VERSION = 2;

// ⚠️ THE 44-BYTE RECORD HAD NO ROOM LEFT AND THE FIRMWARE WAS MEASURING MORE
// THAN IT COULD SEND. v_max, i_max, i_at_vmin and the four phase times are all
// taken at 3906 SPS and none of them fit, so the phone could show a dip depth
// and a duration and nothing about the shape of the event. 64 bytes carries
// them; bytes 40-41 keep the time axis they already had.
constexpr size_t   SIZE_CRANK_RECORD = 64;
// CrankRecord bytes 28-31 (r_int, micro-ohms): "not measured". Never 0 - see
// packCrank. The app (codec.ts decodeCrankEvent) must read it as "no value".
constexpr uint32_t kRintNotMeasured  = 0xFFFFFFFFu;
constexpr uint16_t SIZE_DEVICE_INFO  = 32;
constexpr uint16_t SIZE_TELEMETRY    = 28;
constexpr uint16_t SIZE_CONFIG       = 40;
constexpr uint16_t SIZE_STATUS       = 40;
constexpr uint16_t SIZE_OTA_STATUS   = 12;
// The raw estimator accumulators. 80 bytes, well inside one MTU-247 read, so
// the phone gets a consistent snapshot in a single ATT transaction rather than
// stitching one together across several.
// ⚠️ APPEND ONLY, AND EVERY EXISTING OFFSET STAYS PUT. 80 before firmware
// 0.11.0, 96 before 0.17.0, 104 before 0.21.0, 124 since - the park
// accumulators were added at the end. The app's decoder keys on LENGTH and
// accepts all four, so a newer app reads an older board fine. Moving a field
// instead of appending one misreads everything after it, which is a CRC
// failure if you are lucky and plausible garbage if you are not.
//
// ⚠️ COMPATIBILITY RUNS ONE WAY ONLY, AND IT DECIDES THE DEPLOY ORDER. AN
// OLDER APP CANNOT READ A NEWER BOARD: the CRC is sealed at SIZE-2, so it
// moves every time the frame grows. A build expecting 104 bytes reads the
// checksum at offset 102, which on a 124-byte frame is padding - it computes
// 0x5987 against a stored 0x0000 and throws. Measured, not assumed. SO THE APP
// OTA MUST SHIP BEFORE A FIRMWARE THAT GROWS THIS FRAME IS FLASHED. 0.28 does
// not grow it: its new fields (bytes 2, 3, 73-74, 100-103) fill holes that
// every firmware since 0.21 has sent as zero and the app reads 0 as "not
// reported".
constexpr uint16_t SIZE_RAW_STATE    = 124;

// Payload bytes per bulk frame. 128 fits inside the 182-byte ATT payload iOS
// negotiates at MTU 185, with the 8-byte header and 2-byte CRC on top. Going
// wider would work on Android's 247 and silently truncate on an iPhone.
constexpr uint8_t  kBulkPayload = 128;
constexpr size_t   SIZE_BULK_FRAME_MAX = 8 + kBulkPayload + 2;

// Telemetry flag bits (contract.ts TFlag).
constexpr uint8_t TF_ENGINE_RUNNING    = 1 << 0;
constexpr uint8_t TF_AT_REST           = 1 << 1;
constexpr uint8_t TF_CHARGING          = 1 << 2;
constexpr uint8_t TF_CRANK_IN_PROGRESS = 1 << 3;
constexpr uint8_t TF_SOC_VALID         = 1 << 4;
constexpr uint8_t TF_SOH_VALID         = 1 << 5;
constexpr uint8_t TF_TIME_SYNCED       = 1 << 6;
constexpr uint8_t TF_CONFIG_VALID      = 1 << 7;
// The classifier's copy of the first four (CarState.h) must be the wire's.
static_assert(car::kTfEngineRunning   == TF_ENGINE_RUNNING,    "CarState.h kTfEngineRunning drifted from TFlag");
static_assert(car::kTfAtRest          == TF_AT_REST,           "CarState.h kTfAtRest drifted from TFlag");
static_assert(car::kTfCharging        == TF_CHARGING,          "CarState.h kTfCharging drifted from TFlag");
static_assert(car::kTfCrankInProgress == TF_CRANK_IN_PROGRESS, "CarState.h kTfCrankInProgress drifted from TFlag");

// ---- little-endian writers. The ESP32 is LE, so these are just stores, but
// writing them out keeps the wire format visible at every call site. ---------
inline void put_u8 (uint8_t *b, size_t o, uint8_t v)  { b[o] = v; }
inline void put_u16(uint8_t *b, size_t o, uint16_t v) { memcpy(b + o, &v, 2); }
inline void put_i16(uint8_t *b, size_t o, int16_t v)  { memcpy(b + o, &v, 2); }
inline void put_u32(uint8_t *b, size_t o, uint32_t v) { memcpy(b + o, &v, 4); }
inline void put_f32(uint8_t *b, size_t o, float v)    { memcpy(b + o, &v, 4); }
inline void put_i32(uint8_t *b, size_t o, int32_t v)  { memcpy(b + o, &v, 4); }

// ---------------------------------------------------------------------------
//  ⚠️ EVERY FIXED-SIZE FRAME ENDS IN A CRC AND THE APP CHECKS IT.
//
//  codec.ts wraps every encode in seal(), which writes crc16 over
//  bytes[0 .. len-2) into the LAST TWO BYTES, little-endian; checkFrame() on the
//  way in recomputes it and throws on mismatch. Leaving those bytes zero is not
//  a soft failure - the app refuses the whole characteristic. The first build
//  of Ble.cpp did exactly that, and the phone reported
//  "DeviceInfo: CRC mismatch (computed 0xb099, frame says 0x0)" while happily
//  seeing the board in the scan list: discovered, named correctly, and unable
//  to complete a single read.
//
//  CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR -
//  the same algorithm the ADS131M02 uses on its own frames, which is a
//  coincidence worth not being confused by. Check value: "123456789" -> 0x29B1.
// ---------------------------------------------------------------------------
inline uint16_t crc16_ccitt(const uint8_t *d, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; ++i) {
    crc ^= (uint16_t)d[i] << 8;
    for (uint8_t b = 0; b < 8; ++b)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

// Writes the trailing CRC. Call this on EVERY frame before it leaves.
inline void seal(uint8_t *b, size_t len) {
  const uint16_t c = crc16_ccitt(b, len - 2);
  memcpy(b + len - 2, &c, 2);
}

// Saturating conversion to the contract's micro-units. A NaN reading must not
// become a large negative integer that the app renders as a real measurement.
// It becomes 0 here, which is only safe on the fields where 0 is not a
// believable reading of their own (a 0 V rest, a 0 V trough). Where 0 IS a
// believable reading, the field carries a reserved "not measured" value
// instead - INT32_MIN on the v2 tail, kRintNotMeasured on r_int - the same way
// t_recover_ms / t_catch_ms = 0 means "never happened".
inline int32_t micros_of(float v) {
  if (!isfinite(v)) return 0;
  const double u = (double)v * 1e6;
  if (u >  2147483000.0) return  2147483000;
  if (u < -2147483000.0) return -2147483000;
  // ⚠️ ROUND, DO NOT TRUNCATE. A cast floors, and a float never lands exactly
  // on a decimal: 12.330f is 12.3299999237, so `(int32_t)(v*1e6)` sent
  // 12329999 uV and every micro-unit field on the wire was biased one LSB LOW,
  // always in the same direction. Sub-LSB per field, but it is a free
  // correctness win and it makes the firmware/app round-trip test exact
  // instead of approximately right.
  return (int32_t)llround(u);
}

// r_int (ohms) to CrankRecord bytes 28-31 (micro-ohms, unsigned). Non-finite
// or <= 0 is kRintNotMeasured; a finite value never reaches it.
inline uint32_t rint_micros(float r) {
  if (!isfinite(r) || r <= 0.0f) return kRintNotMeasured;
  const double u = (double)r * 1e6;
  if (u >= (double)(kRintNotMeasured - 1u)) return kRintNotMeasured - 1u;
  return (uint32_t)llround(u);
}

// ---------------------------------------------------------------------------
//  CrankRecord, 64 bytes (codec.ts decodeCrankEvent).
// ---------------------------------------------------------------------------
// Native floats become the contract's micro-units here and nowhere else.
// Scalars only - the waveform goes out in its own bulk transfer, so a
// CrankMeta from the RAM ring packs exactly as well as a flash record.
// lost_samples, r_plateau and points are NOT on the wire (no spare byte); the
// loss is announced by kCflagSamplesLost in the flags.
inline void packCrank(const CrankMeta &c, uint8_t *b) {
  memset(b, 0, SIZE_CRANK_RECORD);
  put_u32(b, 0,  c.seq);
  put_u32(b, 4,  c.uptime_ms);
  // ⚠️ THE CRANK'S CAPTURE TIME, NOT epochNow(). This read Store.epochNow() -
  // the clock at the moment of the DOWNLOAD - so every record in one transfer
  // carried the same second and the app's "sort by time, take the earliest"
  // health anchor silently became "take the newest".
  put_u32(b, 8,  c.epoch_s);
  put_i32(b, 12, micros_of(c.v_rest));
  put_i32(b, 16, micros_of(c.v_min));
  put_i32(b, 20, micros_of(c.i_peak));
  put_u32(b, 24, c.duration_ms);
  // Same rounding as micros_of, for the same reason - this one is the headline
  // measurement, so a systematic downward bias is the worst place for it.
  // ⚠️ A NaN r_int IS 0xFFFFFFFF (kRintNotMeasured), NOT 0. dipResistance()
  // returns NaN when the dip has no usable dI or dV - e.g. the current amp
  // clipped at the 1200 A rail on both samples (kCflagCurrentClipped). This
  // packed 0, and 0 ohms reached the app and Supabase as a real-looking
  // measurement of a battery that cannot have one (device 441d644f733a, crank
  // seq 80). 4294.97 ohms is not a value any 12 V battery can produce, and a
  // finite value is clamped below the sentinel so it cannot collide with one:
  // <= 0 is not a resistance (and a cast of -1 would BE 0xFFFFFFFF), and
  // anything past the field's range saturates at 0xFFFFFFFE instead of wrapping
  // to a small plausible number.
  put_u32(b, 28, rint_micros(c.r_int));
  put_u16(b, 32, c.cca_est);
  put_i16(b, 34, (c.flags & kCflagTempValid) ? (int16_t)lroundf(c.temp_c * 100.0f) : 0);
  put_u16(b, 36, c.sample_count);
  put_u16(b, 38, c.flags);
  // ⚠️ BYTES 40-41 WERE DEAD SPACE AND THE APP WAS GUESSING WHAT THEY MEANT BY
  // NOT HAVING THEM. decodeWaveform spreads the points evenly across
  // duration_ms, which was approximately right while every record used one
  // fixed 8 ms bucket and is simply wrong now that the width adapts and the
  // record starts before the trigger. Point i is at
  // (i - pre_points) * bucket_ms ms from the trigger.
  // A reader that gets 0 here is talking to firmware older than this and must
  // fall back to the old estimate - which is exactly what 0 meant before.
  // ⚠️ UNITS OF 64 us, NOT MILLISECONDS. Buckets are counted in ADC conversions
  // now, so the width is a multiple of 256 us and 1.024 ms does not fit a
  // whole-millisecond field - it would round to 1 and put a 2.4% stretch back
  // into the chart, which is the exact defect this pair of bytes was added to
  // remove. 64 us divides every possible width exactly; 255 caps at 16.3 ms,
  // far past anything the 30 s record cap can produce.
  const uint32_t bw64 = c.bucket_us / 64u;
  put_u8(b, 40, (uint8_t)(bw64 > 255 ? 255 : bw64));
  // ⚠️ UNITS OF FOUR POINTS, BECAUSE 977 DOES NOT FIT A BYTE. kPreBuckets was
  // raised 250 -> 977 to cover the detector's ~80 ms latency at one conversion
  // per point, straight past the u8 this field is - and the comment in
  // CrankRecord.h that records the constraint is the one that was then
  // violated. Saturating at 255 told the app there were 255 points of history
  // when there were 977, shifting EVERY time on the trace by (977-255) x
  // 0.256 ms = 185 ms: the dip would draw 185 ms late and the trigger line
  // would sit inside the crank. Four-point units cap at 1020 and cost at most
  // 3 points of rounding, which is 0.77 ms - smaller than one stored sample
  // was before today.
  put_u8(b, 41, (uint8_t)((c.pre_points / 4 > 255) ? 255 : c.pre_points / 4));
  // ---- contract v2: what the 44-byte frame had no room for ----------------
  // NaN travels as INT32_MIN, which no real reading can reach: the micro-volt
  // and micro-amp fields saturate at +/-2147483000 in micros_of(). A migrated
  // record genuinely has no v_max, and 0 would read as zero volts.
  put_i32(b, 42, isfinite(c.v_max)     ? micros_of(c.v_max)     : INT32_MIN);
  put_i32(b, 46, isfinite(c.i_max)     ? micros_of(c.i_max)     : INT32_MIN);
  put_i32(b, 50, isfinite(c.i_at_vmin) ? micros_of(c.i_at_vmin) : INT32_MIN);
  // Milliseconds, signed: the voltage minimum can sit BEFORE the trigger,
  // because the detector needs ~80 ms of fall to notice one.
  put_i16(b, 54, (int16_t)c.t_vmin_ms);
  put_i16(b, 56, (int16_t)c.t_ipeak_ms);
  put_i16(b, 58, (int16_t)c.t_recover_ms);
  put_i16(b, 60, (int16_t)c.t_catch_ms);
  seal(b, SIZE_CRANK_RECORD);
}

// ---------------------------------------------------------------------------
//  DeviceInfo, 32 bytes, static for the life of a boot (codec.ts offsets).
// ---------------------------------------------------------------------------
struct DeviceInfoInputs {
  uint8_t  fwMajor, fwMinor, fwPatch;   // ⚠️ FROM Version.h, NOT LITERALS - see there
  uint8_t  flashMb;                     // ESP.getFlashChipSize() / 1 MiB; 0 = not reported
  uint8_t  mac[6];                      // the deviceId
  uint16_t sampleRateHz;
  uint16_t crankCapacity;               // kCrankCapacity, the RAM ring
  // The crash report, bytes 16-29: crash::packDeathReport (src/CrashReport.h)
  // writes these 14; all zero reads as "firmware before 0.29" on the phone.
  uint8_t  death[14];
};

inline void packDeviceInfo(const DeviceInfoInputs &in, uint8_t *b) {
  memset(b, 0, SIZE_DEVICE_INFO);
  put_u8 (b, 0, CONTRACT_VERSION);
  put_u8 (b, 1, 1);                      // hardware "V1"
  put_u8 (b, 2, in.fwMajor); put_u8(b, 3, in.fwMinor); put_u8(b, 4, in.fwPatch);
  // ⚠️ BYTE 5 WAS SPARE AND THE ANSWER WAS UNREACHABLE. The only way to learn
  // a board's flash size was a USB cable and esptool. It is one byte, it was
  // already in the packet, and older boards still report smaller modules. The
  // app reads 0 as "not reported", never 0 MB.
  put_u8 (b, 5, in.flashMb);
  memcpy(b + 6, in.mac, 6);              // deviceId, 6 bytes
  put_u16(b, 12, in.sampleRateHz);
  put_u16(b, 14, in.crankCapacity);
  // ⚠️ BYTES 16-29 WERE SPARE AND NOW CARRY WHY THE BOARD LAST RESET. Every
  // firmware before 0.29 sent zeros here and the app read only 0-15 (codec.ts
  // decodeDeviceInfo), so an old app ignores them and a new app reads byte 17
  // == 0 as "not reported" - the kFlagPresent bit is set unconditionally on
  // 0.29+ (the published 0.28.0 has no crash report). Static for the boot, read on every connect: the right cadence for
  // a last-death record. Layout in CrashReport.h (crash::Report); the CRC at
  // 30-31 does not move.
  memcpy(b + 16, in.death, 14);
  seal(b, SIZE_DEVICE_INFO);             // CRC at 30..31
}

// ---------------------------------------------------------------------------
//  Telemetry, 28 bytes, notified at the stream rate (codec.ts decodeTelemetry).
// ---------------------------------------------------------------------------
struct TelemetryInputs {
  uint8_t  flags;        // telemetryFlags() below
  uint32_t uptimeMs;
  float    volts, amps;  // the interval MEAN, not one conversion; NaN = not measured
  float    tempC;        // NaN = no sensor
  float    socPct, sohPct;   // NaN = not valid (and the flag bit is clear)
  double   netAs;        // coulomb counter, amp-seconds
  uint16_t crankCount;
};

/**
 * The flag byte from the car classifier (cross:X-05, W2-080).
 *
 * ⚠️ ENGINE_RUNNING WITHOUT CHARGING IS A DEAD ALTERNATOR, AND THE WIRE COULD
 * NEVER SAY IT. Both bits were derived from `volts > 13.2`, so they were always
 * set together, and AT_REST was set whenever they were not - mid-crank, and
 * while running on the battery with the alternator gone, which the app then
 * reported as a current-sensor fault. The classifier knows all of this; its
 * mapping is car::telemetryFlags (pinned by carstate_vectors). The voltage
 * fallback survives ONLY for Unknown - the first seconds after boot, before the
 * classifier has seen a sample - and the Sampler's own crank-in-progress bit is
 * OR-ed in as it always was, so the wire is identical to 0.27 during a crank.
 *
 * ⚠️ AT_REST MEANS "ENGINE OFF", NOT "ENGINE OFF AND DRAWING NOTHING". It used
 * to carry `&& fabsf(ma) < 0.5f`, derived from the very current it is packed
 * alongside - which made both of the app's current-fault rules UNSATISFIABLE
 * BY CONSTRUCTION. alerts.ts asks `atRest && t.amps > 2` for a sensor fault and
 * `atRest && drain > threshold` for parasitic drain, and neither can ever be
 * true if the flag itself requires |amps| < 0.5.
 *
 * ⚠️ SOC_VALID / SOH_VALID ARE THE APP'S PERMISSION TO SHOW A NUMBER AT ALL, so
 * they follow the estimate rather than being set optimistically. The coulomb
 * tracker refuses to report until it has been anchored to a real OCV, and no
 * SOH exists until a crank has passed the CDR's gates - so NaN there is the
 * normal state of a freshly powered board, not a failure.
 */
inline uint8_t telemetryFlags(uint8_t carState, float volts, bool cranking,
                              bool socValid, bool sohValid, bool timeSynced, bool configValid) {
  uint8_t flags = 0;
  const bool known = carState >= (uint8_t)car::State::Resting
                  && carState <= (uint8_t)car::State::RunningNotCharging;
  if (known) {
    flags |= car::telemetryFlags((car::State)carState);
  } else if (isfinite(volts)) {
    // Unknown (or a byte this build does not name): today's voltage fallback,
    // on the classifier's own charging threshold rather than a second literal.
    flags |= (volts > car::Thresholds().chargingVolts) ? (uint8_t)(TF_CHARGING | TF_ENGINE_RUNNING) : TF_AT_REST;
  }
  if (cranking)    flags |= TF_CRANK_IN_PROGRESS;
  if (socValid)    flags |= TF_SOC_VALID;
  if (sohValid)    flags |= TF_SOH_VALID;
  if (timeSynced)  flags |= TF_TIME_SYNCED;
  if (configValid) flags |= TF_CONFIG_VALID;
  return flags;
}

inline void packTelemetry(const TelemetryInputs &in, uint8_t *b) {
  memset(b, 0, SIZE_TELEMETRY);
  put_u8 (b, 0, CONTRACT_VERSION);
  put_u8 (b, 1, in.flags);
  put_u32(b, 2, in.uptimeMs);
  // ⚠️ A MISSING SENSOR IS NOT 0.000 V. micros_of() maps NaN to 0, which on a
  // battery monitor reads as a flat dead battery - and with no ADC attached
  // (a bare dev kit on a bench, which is a real workflow) that is what the app
  // displayed. INT32_MIN is outside the +/-2147483000 the converter saturates
  // at, so it cannot collide with a reading; the app renders it as "no data".
  put_i32(b, 6,  isfinite(in.volts) ? micros_of(in.volts) : INT32_MIN);
  put_i32(b, 10, isfinite(in.amps)  ? micros_of(in.amps)  : INT32_MIN);
  // ⚠️ A FAILED TEMPERATURE READ IS NOT 0 DEGREES. Telemetry's flag byte is u8
  // and all eight bits are spoken for, so there is no TEMP_VALID bit to set the
  // way a crank record has one. Packing 0 made a dead sensor indistinguishable
  // from a battery at freezing - on a product whose resistance readings are
  // temperature-normalised, so a wrong temperature silently biases the health
  // number rather than showing up as a missing one. INT16_MIN is -327.68 C,
  // outside anything a battery can be, and the app maps it to null.
  put_i16(b, 14, isfinite(in.tempC) ? (int16_t)lroundf(in.tempC * 100.0f) : (int16_t)INT16_MIN);
  // Permille, matching the contract's socRaw/1000 on the app side.
  put_u16(b, 16, isfinite(in.socPct) ? (uint16_t)lroundf(in.socPct * 10.0f) : 0);
  put_u16(b, 18, isfinite(in.sohPct) ? (uint16_t)lroundf(in.sohPct * 10.0f) : 0);
  put_i32(b, 20, (int32_t)lround(in.netAs / 3.6));     // netAh in milli-Ah
  put_u16(b, 24, in.crankCount);
  seal(b, SIZE_TELEMETRY);                             // CRC at 26..27
}

// ---------------------------------------------------------------------------
//  Config, 40 bytes (codec.ts decodeConfig). Reported; bytes 1-11 accepted.
// ---------------------------------------------------------------------------
struct ConfigInputs {
  // The commissioning the app itself wrote (bytes 1-11).
  uint8_t  chemistry;
  uint16_t ratedCca, ratedAh, reserveMin;
  uint32_t installedAt;                 // 0 = uncommissioned
  // ⚠️ THE CALIBRATION FIELDS ARE REPORTED, NEVER ACCEPTED. See ConfigCallbacks.
  float    shuntOhms;                   // Calib.shuntOhms()
  float    voltGain, voltOffset;        // Calib.voltGain(), Calib.voltOffset()
  uint32_t calibratedAt;
  bool     voltsCalibrated, hasZero, complete;
  float    zeroTempC;                   // Calib.currentZeroTempC(); NaN = no temperature at the zero
  // ADC frame-integrity provenance (FW-08, bytes 30-37).
  bool     adcCrcProven, adcCrcEnforced;
  uint8_t  reinits;                     // AdcSense.reinits(), already saturating
  uint32_t crcBad;                      // AdcSense.crcBadCount(); saturates to u16 here
  int32_t  zeroCounts;                  // Calib.currentZeroCounts(); clamps to i16 here
  // Calibration provenance (0.34.0, B3.6; allocation 4.1). Ble.cpp sets
  // itcReported on every 0.34 board; false packs the 0.28-0.33 shape exactly
  // (bytes 36-37 zero, byte 28 bits 3-5 and byte 30 bit 2 clear), which is
  // what keeps every existing golden byte-identical.
  bool     itcReported;
  float    itcCountsPerC;               // Calib.currentTcCountsPerC(); 0 = no correction
  bool     shuntVerified, zeroForced, selfCurrentSet;
  // Auto zero (0.49.0, src/AutoZero.h): byte 28 bits 6-7 and byte 30 bits 3-4, all
  // four spare and 0 until now. Sent only with itcReported, like bits 3-5.
  bool     zeroAuto;     // the stored zero was taken from the car's own rest
  bool     itcAuto;      // the tempco in bytes 36-37 was fitted from rest
  bool     autoZeroOn;   // auto zero is switched on
  bool     restLoad;     // the last known rest read more discharge than the zero allows
};

/**
 * Byte 29: the temperature the current zero was taken at, as a signed byte.
 * The offset drifts with temperature - datasheet ~5 mA/degC; measured
 * 9.4-11.0 mA/degC on the two boards - so how far the board is from its zero
 * temperature bounds how much a parasitic reading can be trusted.
 *
 * ⚠️ NaN -> 0x80 (-128), THE SENTINEL THE APP ALREADY DECODES AS "UNKNOWN".
 * The clamp used to run first - fminf(127, NaN) is NaN, lroundf(NaN) is
 * implementation-defined and on Xtensa came out as 127 - so a zero taken with
 * the sensor unplugged showed "stored at 127 C" (W1-044). The finite clamp is
 * -127..127, not -128, so a genuine reading can never alias the sentinel.
 * 0.22-0.27 boards keep sending 0x7f for this case until flashed.
 */
inline uint8_t configZeroTempByte(float zc) {
  if (!isfinite(zc)) return 0x80;
  return (uint8_t)(int8_t)lroundf(fmaxf(-127.0f, fminf(127.0f, zc)));
}

inline void packConfig(const ConfigInputs &in, uint8_t *b) {
  memset(b, 0, SIZE_CONFIG);
  put_u8 (b, 0, CONTRACT_VERSION);
  put_u8 (b, 1, in.chemistry);
  put_u16(b, 2, in.ratedCca);
  put_u16(b, 4, in.ratedAh);
  put_u16(b, 6, in.reserveMin);
  put_u32(b, 8, in.installedAt);
  put_u32(b, 12, (uint32_t)lroundf(in.shuntOhms * 1e6f));
  put_i32(b, 16, (int32_t)lroundf((in.voltGain - 1.0f) * 1e6f));
  put_i32(b, 20, (int32_t)lroundf(in.voltOffset * 1e6f));
  // ⚠️ CALIBRATION PROVENANCE, NOT JUST THE VALUES. The numbers were already
  // reported and there was no way to tell a board that had been measured from
  // one running the compiled-in defaults - and the defaults produce entirely
  // plausible readings, which is the worst kind of wrong. Byte 28 is the flag
  // set the app gates commissioning on; bytes 24-27 say when.
  put_u32(b, 24, in.calibratedAt);
  // Bits 3-5 (0.34.0, B3.6): SHUNT_VERIFIED (`cal shunt --ref`), ZERO_FORCED
  // (the zero rests on `zero force`: past the offset band, or - B5.2 - stored
  // unstamped with no usable board temperature), SELF_CURRENT_SET (a measured self-current whose path test confirmed it
  // bypasses the shunt, C15). Meaningful only with byte 30 bit 2.
  const bool p = in.itcReported;
  put_u8 (b, 28, (uint8_t)((in.voltsCalibrated ? 0x01 : 0)
                         | (in.hasZero         ? 0x02 : 0)
                         | (in.complete        ? 0x04 : 0)
                         | (p && in.shuntVerified  ? 0x08 : 0)
                         | (p && in.zeroForced     ? 0x10 : 0)
                         | (p && in.selfCurrentSet ? 0x20 : 0)
                         // Bits 6-7 (0.49.0): ZERO_AUTO - the zero was SET at rest, so the rest
                         // reading says nothing about the car's standing draw - and ITC_AUTO.
                         | (p && in.zeroAuto       ? 0x40 : 0)
                         | (p && in.itcAuto        ? 0x80 : 0)));
  put_u8 (b, 29, configZeroTempByte(in.zeroTempC));
  // ---- bytes 30-37, zero on every firmware before 0.28 (FW-08) --------------
  // ⚠️ BIT 7 OF BYTE 30 SAYS "THESE BYTES MEAN SOMETHING". A 0.22-0.27 board
  // sends 0x00 here and the app must read its 0 crcBad as "not reported", never
  // as "zero bad frames" - so the presence bit is set unconditionally on 0.28+,
  // even when nothing is proven, and the app reads 31-37 only when it is set.
  // Whether frame-CRC enforcement is armed, and how many frames failed it, is
  // the difference between a CRC-verified reading and an unverified one, and
  // until now it lived on a serial console nobody was watching (W1-056).
  // Bit 2 (0.34.0, B3.6), ITC_REPORTED: bytes 36-37 and byte 28 bits 3-5 mean
  // something. Set by every 0.34 board, so an app reads "itc 0" from a board
  // that said so, never from one that sent nothing.
  // Bits 3-4 (0.49.0): AUTO_ZERO_ON, and REST_LOAD - at the last known rest the
  // car drew more than the zero allows, and it was NOT absorbed.
  put_u8 (b, 30, (uint8_t)(0x80 | (in.adcCrcProven ? 0x01 : 0) | (in.adcCrcEnforced ? 0x02 : 0)
                               | (p ? 0x04 : 0) | (p && in.autoZeroOn ? 0x08 : 0) | (p && in.restLoad ? 0x10 : 0)));
  put_u8 (b, 31, in.reinits);
  put_u16(b, 32, (uint16_t)(in.crcBad > 0xFFFFu ? 0xFFFFu : in.crcBad));
  // The zero in ADC counts, clamped: the worst-case offset is about +/-2000
  // counts and fits an int16 with room, so a clamp here means the sensor is
  // reading real current, not offset - and Calib refuses such a zero, EXCEPT
  // a bench override (0.38.0, BLE 0x1B, no shunt installed): that stores any
  // count, so -32768/32767 here can be a clamped no-shunt zero (ZERO_FORCED
  // beside it). The packing is unchanged; the clamp is the only signal.
  const int32_t zc = in.zeroCounts > 32767 ? 32767 : (in.zeroCounts < -32768 ? -32768 : in.zeroCounts);
  put_i16(b, 34, (int16_t)zc);
  // 36-37 (0.34.0, B3.6): the current-offset tempco, int16 in 0.1 count/degC
  // (calpol::itcWire: round(itc x 10), clamped). The measured itc is about 77
  // counts/degC (11.0 mA/degC / 143.05 uA per count); Calib bounds it to
  // +/-1000, inside the int16's +/-3276.7. THE LAST CONFIG SPARE BYTES.
  put_i16(b, 36, p ? calpol::itcWire(in.itcCountsPerC) : (int16_t)0);
  seal(b, SIZE_CONFIG);
}

// ---------------------------------------------------------------------------
//  Status, 40 bytes (codec.ts decodeStatus).
// ---------------------------------------------------------------------------
struct StatusInputs {
  uint16_t resetReason;   // esp_reset_reason(); bytes 28-29
  uint32_t uptimeMs;
  uint32_t freeHeap;
};

inline void packStatus(const StatusInputs &in, uint8_t *b) {
  memset(b, 0, SIZE_STATUS);
  put_u8 (b, 0, CONTRACT_VERSION);
  put_u8 (b, 1, 0);                      // WifiState::Disabled - no WiFi
  put_u8 (b, 3, 0);                      // ssidLen
  // WARNING: THE RESET REASON, AND IT COSTS NO WIRE BYTES. This field is a
  // u16 the firmware had always written as 0 and the app had always decoded,
  // so carrying esp_reset_reason() here reaches the cloud with no contract
  // change and no app update - the app stores it as devices.last_error_code
  // since build 36. Status is otherwise FULL: bytes 0-39 are version, wifi,
  // rssi, ssidLen, ssid[20], ip, this, uptime, free heap and the CRC.
  //
  // WARNING: AND IT IS THE ONLY THING THAT NAMES THE CAUSE. Every hypothesis
  // about why this board resets has been inference from timing. 1 = POWERON,
  // 3 = SW, 4 = PANIC, 5 = INT_WDT, 6 = TASK_WDT, 7 = WDT, 9 = BROWNOUT -
  // and those are different faults with different fixes.
  put_u16(b, 28, in.resetReason);
  put_u32(b, 30, in.uptimeMs);
  put_u32(b, 34, in.freeHeap);
  seal(b, SIZE_STATUS);                  // CRC at 38..39
}

// ---------------------------------------------------------------------------
//  WiFi link, 84 bytes - CHR_WIFI (b0a7000c), READ | NOTIFY. 0.35.0, wifi16
//  builds ONLY: it does not exist on older 4 MB firmware, and its presence is
//  how the app knows the board can take WiFi at all and which channel it asks.
//
//   0      version (1)              28-31  IPv4 of the last association,
//   1      build variant (1=wifi16)        first octet in the low byte (as Status)
//   2      state  (wifipol::State)  32-35  bytes in the running app slot - the
//   3      result (wifipol::Result)        largest OTA image this board takes
//   4      flags  (WLF_*)           36-39  free heap when the last attempt started
//   5      rssi i8, last assoc.     40-43  lowest free heap seen during it
//   6-7    last HTTP status         44-45  radio-on time of it, deciseconds
//   8-11   s since last attempt     46     hold (wifipol::Hold)
//   12-15  s since last success     47     SSID length, 0..32
//   16-19  successes this boot      48-79  SSID, zero padded
//   20-23  failures this boot       80-81  reserved, 0
//   24-25  consecutive failures     82-83  CRC-16/CCITT-FALSE
//   26-27  s to next attempt (0xFFFF none)
//
//  Ages are 0xFFFFFFFF for "not this boot". The password and the token are
//  NEVER on this frame or any other read: a BLE central can set them, not read
//  them back.
// ---------------------------------------------------------------------------
constexpr uint16_t SIZE_WIFI_LINK     = 84;
constexpr uint8_t  WIFI_LINK_VERSION  = 1;
constexpr uint8_t  kVariantWifi16     = 1;
constexpr uint32_t kWifiAgeNever      = 0xFFFFFFFFu;
constexpr uint16_t kWifiNextNone      = 0xFFFF;

constexpr uint8_t WLF_SSID_SET     = 1 << 0;   // an SSID is stored
constexpr uint8_t WLF_TOKEN_SET    = 1 << 1;   // an uplink token is stored
constexpr uint8_t WLF_TEST_PENDING = 1 << 2;   // the app asked for an attempt; not finished
constexpr uint8_t WLF_SCAN_READY   = 1 << 3;   // CHR_WIFI_SCAN holds a finished scan
constexpr uint8_t WLF_ASSOCIATED   = 1 << 4;   // the radio is associated right now
constexpr uint8_t WLF_UPLINK_BUILD = 1 << 5;   // always set: this image carries the uplink

struct WifiLinkInputs {
  uint8_t  variant;
  uint8_t  state, result, flags;
  int8_t   rssi;
  uint16_t lastHttp;
  uint32_t lastAttemptAgeS, lastSuccessAgeS;
  uint32_t okCount, failCount;
  uint16_t consecutiveFails, nextAttemptInS;
  uint32_t ip, appSlotBytes, heapBefore, heapMin;
  uint16_t lastDurationDs;
  uint8_t  hold;
  uint8_t  ssidLen;
  uint8_t  ssid[32];
};

inline void packWifiLink(const WifiLinkInputs &in, uint8_t *b) {
  memset(b, 0, SIZE_WIFI_LINK);
  put_u8 (b, 0, WIFI_LINK_VERSION);
  put_u8 (b, 1, in.variant);
  put_u8 (b, 2, in.state);
  put_u8 (b, 3, in.result);
  put_u8 (b, 4, in.flags);
  put_u8 (b, 5, (uint8_t)in.rssi);
  put_u16(b, 6, in.lastHttp);
  put_u32(b, 8, in.lastAttemptAgeS);
  put_u32(b, 12, in.lastSuccessAgeS);
  put_u32(b, 16, in.okCount);
  put_u32(b, 20, in.failCount);
  put_u16(b, 24, in.consecutiveFails);
  put_u16(b, 26, in.nextAttemptInS);
  put_u32(b, 28, in.ip);
  put_u32(b, 32, in.appSlotBytes);
  put_u32(b, 36, in.heapBefore);
  put_u32(b, 40, in.heapMin);
  put_u16(b, 44, in.lastDurationDs);
  put_u8 (b, 46, in.hold);
  const uint8_t n = in.ssidLen > 32 ? 32 : in.ssidLen;
  put_u8 (b, 47, n);
  memcpy(b + 48, in.ssid, n);
  seal(b, SIZE_WIFI_LINK);               // CRC at 82..83
}

// ---------------------------------------------------------------------------
//  Diagnostics, 110 bytes - CHR_DIAG (b0a70010), READ. 0.50.0. Its presence is
//  how the app knows the board has them. docs/APP_DIAGNOSTICS_INTEGRATION.md.
//
//   0      version (1)
//   1      flags (DGF_*): bit 0 the start block is valid, bit 1 its bars too,
//          bit 2 the last finished drive is valid, bit 3 a drive is in progress
//   2-5    crank seq (u32): the start that bytes 6-27 describe
//   6      what it found (crankdiag::kFlag*)
//   7      turns of the key       8  restrikes      9  dropouts     10  strokes
//   11-12  time between strokes, 0.1 ms (u16; 0: fewer than two)
//   13     the weakest stroke, % of the median (0: not judged)
//   14     strokes from one weak one to the next (0: no repeat)
//   15     bars that follow (0..12)
//   16-27  each stroke's swing, % of the median (255: that or more)
//   28-67  the last finished drive      68-107  the drive in progress
//   108-109 CRC-16/CCITT-FALSE
//
//  A DRIVE BLOCK, 40 bytes (offsets from its start):
//   0-3    crank seq that began it (0: the board did not see the start)
//   4-5    s charging (13.2 V or more)     6-7  s running without charging
//   8-9    from the start's record to 13.4 V, 0.1 s (0xFFFF: never, or not seen)
//   10-11  mean voltage while charging, mV (0: none)      12-13  highest, mV
//   14-15  s charging under 13.4 V     16-17  s at 14.8 V or more
//   18-19  s at 15.0 V or more
//   20     mean board temperature while charging, degC, i8 (-128: none)
//   21     what it found (chargediag::kFlag*, bits 0-4). Bit 5 is not a finding: the
//          board restarted during this drive and the block holds only what came
//          after. Bytes 28-35 are then "not measured" (0x7FFF, 0x7FFF, 0x7FFF, 0)
//          and bit 4 is never set.
//   22-23  ripple, median peak-to-peak while charging, mV (0xFFFF: too few windows)
//   24-25  ripple current, the same, 0.1 A (0xFFFF)
//   26-27  ripple voltage while running without charging, mV (0xFFFF)
//   28-29  amps into the battery 10 s after charging began, 0.1 A, i16
//          (0x7FFF: the drive did not get that far)
//   30-31  ...60 s      32-33  ...300 s
//   34-35  amp-hours in the first 300 s of charging, 0.01 Ah, i16
//   36-37  s sagging: under 13.0 V with more than 10 A out, 10 s or more at a time
//   38-39  the lowest voltage in a sag, mV (0: none)
// ---------------------------------------------------------------------------
constexpr uint16_t SIZE_DIAG       = 110;
constexpr uint16_t SIZE_DIAG_DRIVE = 40;
constexpr uint8_t  DIAG_VERSION    = 1;
constexpr uint8_t  DGF_CRANK = 1 << 0, DGF_BARS = 1 << 1, DGF_LAST_DRIVE = 1 << 2, DGF_DRIVE_OPEN = 1 << 3;

struct DiagInputs {
  bool              crankValid;
  uint32_t          crankSeq;
  crankdiag::Result crank;
  chargediag::Drive last, current;    // .valid says whether each is there
};

/** A float to an unsigned field: NaN and negatives are `none`, anything past the top saturates. */
inline uint16_t diagU16(float x, float scale, uint16_t none) {
  if (!isfinite(x) || x < 0.0f) return none;
  const float v = x * scale + 0.5f;
  return v >= 65534.0f ? (uint16_t)65534 : (uint16_t)v;
}
inline int16_t diagI16(float x, float scale, int16_t none) {
  if (!isfinite(x)) return none;
  const float v = x * scale;
  if (v >= 32766.0f) return 32766;
  if (v <= -32767.0f) return -32767;
  return (int16_t)lroundf(v);
}

inline void packDiagDrive(const chargediag::Drive &d, uint8_t *b) {
  memset(b, 0, SIZE_DIAG_DRIVE);
  if (!d.valid) return;
  put_u32(b, 0, d.seq);
  put_u16(b, 4, diagU16(d.chargeS, 1.0f, 0));
  put_u16(b, 6, diagU16(d.notChargeS, 1.0f, 0));
  put_u16(b, 8, diagU16(d.toGoodS, 10.0f, 0xFFFF));
  put_u16(b, 10, diagU16(d.meanV, 1000.0f, 0));
  put_u16(b, 12, diagU16(d.maxV, 1000.0f, 0));
  put_u16(b, 14, diagU16(d.underS, 1.0f, 0));
  put_u16(b, 16, diagU16(d.highS, 1.0f, 0));
  put_u16(b, 18, diagU16(d.overS, 1.0f, 0));
  put_u8 (b, 20, (uint8_t)(int8_t)(isfinite(d.tempC) ? lroundf(fmaxf(-127.0f, fminf(127.0f, d.tempC))) : -128));
  put_u8 (b, 21, d.flags);
  put_u16(b, 22, diagU16(d.rippleV, 1000.0f, 0xFFFF));
  put_u16(b, 24, diagU16(d.rippleA, 10.0f, 0xFFFF));
  put_u16(b, 26, diagU16(d.rippleNotV, 1000.0f, 0xFFFF));
  put_i16(b, 28, diagI16(d.i10, 10.0f, 0x7FFF));
  put_i16(b, 30, diagI16(d.i60, 10.0f, 0x7FFF));
  put_i16(b, 32, diagI16(d.i300, 10.0f, 0x7FFF));
  put_i16(b, 34, diagI16(d.ah300, 100.0f, 0));
  put_u16(b, 36, diagU16(d.sagS, 1.0f, 0));
  put_u16(b, 38, diagU16(d.sagMinV, 1000.0f, 0));
}

inline void packDiag(const DiagInputs &in, uint8_t *b) {
  memset(b, 0, SIZE_DIAG);
  const bool crank = in.crankValid && in.crank.valid;
  const bool bars = crank && in.crank.barCount > 0;
  put_u8 (b, 0, DIAG_VERSION);
  put_u8 (b, 1, (uint8_t)((crank ? DGF_CRANK : 0) | (bars ? DGF_BARS : 0)
                        | (in.last.valid ? DGF_LAST_DRIVE : 0) | (in.current.valid ? DGF_DRIVE_OPEN : 0)));
  if (crank) {
    put_u32(b, 2, in.crankSeq);
    put_u8 (b, 6, in.crank.flags);
    put_u8 (b, 7, in.crank.attempts);
    put_u8 (b, 8, in.crank.restrikes);
    put_u8 (b, 9, in.crank.dropouts);
    put_u8 (b, 10, in.crank.strokes);
    put_u16(b, 11, diagU16(in.crank.strokeMs, 10.0f, 0));
    put_u8 (b, 13, in.crank.weakestPct);
    put_u8 (b, 14, in.crank.weakStride);
    const uint8_t n = in.crank.barCount > crankdiag::kBars ? crankdiag::kBars : in.crank.barCount;
    put_u8 (b, 15, n);
    for (uint8_t j = 0; j < n; ++j) put_u8(b, 16 + j, in.crank.bars[j]);
  }
  packDiagDrive(in.last, b + 28);
  packDiagDrive(in.current, b + 68);
  seal(b, SIZE_DIAG);
}

// ---------------------------------------------------------------------------
//  Sleep state, 26 bytes - CHR_SLEEP (b0a7000f), READ. 0.48.0. Its presence is
//  how the app knows the board can sleep. docs/APP_SLEEP_INTEGRATION.md.
//
//   0     version (1)
//   1     state: 0 awake, 1 sleep window, 2 armed (sleepcycle::State)
//   2     flags: SLF_*
//   3     why the last sleep ended (sleepcycle::Wake)
//   4-5   quiet hours before it sleeps       6-7  wake period, s
//   8     time on per wake, s                9    wake threshold, mV
//   10-13 seconds until it sleeps; 0xFFFFFFFF = nothing scheduled
//   14-17 seconds asleep in the last cycle   18-21 timed wakes in it
//   22    what it is waiting on (sleepcycle::Hold)
//   23    reserved, 0
//   24-25 CRC-16/CCITT-FALSE
// ---------------------------------------------------------------------------
constexpr uint16_t SIZE_SLEEP_STATE    = 26;
constexpr uint8_t  SLEEP_STATE_VERSION = 1;
constexpr uint8_t  SLF_AUTO_ON = 1 << 0;   // automatic sleep is on
constexpr uint8_t  SLF_FORCED  = 1 << 1;   // the last cycle was a bench one (`force`)

struct SleepStateInputs {
  uint8_t  state;
  bool     autoOn, forced;
  uint8_t  lastWake;
  uint16_t afterH, periodS;
  uint8_t  windowS, deltaMv;
  uint32_t sleepsInS, sleptS, wakes;
  uint8_t  hold;
};

inline void packSleepState(const SleepStateInputs &in, uint8_t *b) {
  memset(b, 0, SIZE_SLEEP_STATE);
  put_u8 (b, 0, SLEEP_STATE_VERSION);
  put_u8 (b, 1, in.state);
  put_u8 (b, 2, (uint8_t)((in.autoOn ? SLF_AUTO_ON : 0) | (in.forced ? SLF_FORCED : 0)));
  put_u8 (b, 3, in.lastWake);
  put_u16(b, 4, in.afterH);
  put_u16(b, 6, in.periodS);
  put_u8 (b, 8, in.windowS);
  put_u8 (b, 9, in.deltaMv);
  put_u32(b, 10, in.sleepsInS);
  put_u32(b, 14, in.sleptS);
  put_u32(b, 18, in.wakes);
  put_u8 (b, 22, in.hold);
  seal(b, SIZE_SLEEP_STATE);
}

// ---------------------------------------------------------------------------
//  WiFi scan, 184 bytes - CHR_WIFI_SCAN (b0a7000d), READ. 0.35.0, wifi16 only.
//
//   0     version (1)
//   1     scan state: 0 never scanned, 1 scanning, 2 done, 3 failed
//   2     entries packed below
//   3     networks seen (named ones, after de-duplication), which may be more
//   4..   entries, back to back: [rssi i8][auth u8][ssidLen u8][ssid ssidLen]
//         strongest first, one per SSID, hidden networks left out; auth is
//         ESP-IDF's wifi_auth_mode_t verbatim (0 open, 1 WEP, 2 WPA, 3 WPA2,
//         4 WPA/WPA2, 5 WPA2-Enterprise, 6 WPA3, 7 WPA2/WPA3, 8 WAPI)
//   ..181 zero padding
//   182-183 CRC-16/CCITT-FALSE
//
//  184 = one ATT read at iOS's MTU of 185, so no long read is ever needed; a
//  typical engine-bay scan of 5-8 named networks fits whole.
// ---------------------------------------------------------------------------
constexpr uint16_t SIZE_WIFI_SCAN    = 184;
constexpr uint8_t  WIFI_SCAN_VERSION = 1;
constexpr uint8_t  kScanNever = 0, kScanRunning = 1, kScanDone = 2, kScanFailed = 3;

struct WifiScanItem {
  int8_t  rssi;
  uint8_t auth;
  uint8_t ssidLen;
  const uint8_t *ssid;
};

/** Packs items in order until the next would not fit. Returns how many were packed. */
inline uint8_t packWifiScan(uint8_t scanState, const WifiScanItem *items, uint8_t n,
                            uint8_t seen, uint8_t *b) {
  memset(b, 0, SIZE_WIFI_SCAN);
  put_u8(b, 0, WIFI_SCAN_VERSION);
  put_u8(b, 1, scanState);
  put_u8(b, 3, seen);
  size_t o = 4;
  uint8_t packed = 0;
  for (uint8_t i = 0; i < n; ++i) {
    const uint8_t l = items[i].ssidLen > 32 ? 32 : items[i].ssidLen;
    if (l == 0 || !items[i].ssid) continue;
    if (o + 3u + l > (size_t)SIZE_WIFI_SCAN - 2u) break;
    put_u8(b, o, (uint8_t)items[i].rssi);
    put_u8(b, o + 1, items[i].auth);
    put_u8(b, o + 2, l);
    memcpy(b + o + 3, items[i].ssid, l);
    o += 3u + l;
    ++packed;
  }
  put_u8(b, 2, packed);
  seal(b, SIZE_WIFI_SCAN);               // CRC at 182..183
  return packed;
}

// ---------------------------------------------------------------------------
//  RawState, 124 bytes (codec.ts decodeRawState).
//
//  ⚠️ FLOATS ARE WRITTEN AS RAW WORDS, NOT ROUNDED TO A FIXED-POINT UNIT like
//  the telemetry packet does. Telemetry is for display, where deci-amps are
//  plenty; this is the input to somebody re-deriving an algorithm two months
//  from now, and quantising it here would silently bound the precision of every
//  future analysis to whatever seemed sufficient today.
//
//  The caller hands in a SNAPSHOT (live::snapshotRaw), never live::raw()
//  itself: the struct is written on the loop task in blocks whose fields are
//  only meaningful together, and a packer reading the live struct could pair
//  the previous park's amp-seconds with the new park's seconds (W2-016).
// ---------------------------------------------------------------------------
/**
 * RawState byte 1 (0.34.0, B2.6, plan 4.1): anchored | kind << 1 | ageCode << 2.
 *
 * ⚠️ 0x00 EXACTLY WHEN UNANCHORED (C8). Firmware before 0.34 wrote the bool
 * into the whole byte and every app before 0.34 reads `byte !== 0` as
 * anchored, so kind or age bits left over from an old anchor must never reach
 * the wire with bit 0 clear. With bit 0 set an older app still reads
 * "anchored" correctly; a 0.34 app reads bit 0, the kind and the age.
 */
inline uint8_t rawStateAnchorByte(const live::RawState &r) {
  if (!r.anchored) return 0;
  return (uint8_t)(0x01u | ((r.anchorKind & 0x01u) << 1) | ((r.anchorAgeCode & 0x3Fu) << 2));
}

inline void packRawState(const live::RawState &r, uint8_t *b) {
  memset(b, 0, SIZE_RAW_STATE);
  put_u8 (b, 0, 1);                 // packet version
  put_u8 (b, 1, rawStateAnchorByte(r));
  // Bytes 2 and 3 were padding on 0.21-0.27 and always 0. The app reads byte
  // 2 == 0 as "firmware before 0.28, flags unknown" (B02) - Live.h's
  // initialiser keeps a 0.28 byte 2 non-zero - and byte 3 == 0 as Unknown.
  put_u8 (b, 2, r.flags);
  put_u8 (b, 3, r.carState);
  put_f32(b, 4,  r.tripChgAs);
  put_f32(b, 8,  r.tripDsgAs);
  for (int i = 0; i < 4; i++) {
    put_f32(b, 12 + i * 4, r.gainsChg[i]);
    put_f32(b, 28 + i * 4, r.gainsDsg[i]);
  }
  put_f32(b, 44, r.lastOcvVolts);
  put_f32(b, 48, r.lastOcvTempC);
  put_u32(b, 52, r.lastOcvEpoch);
  put_u32(b, 56, r.lastOcvRestedS);
  put_u32(b, 60, r.stateSavedAt);
  put_u32(b, 64, r.reboots);
  put_f32(b, 68, r.ratedCca);
  // The OCV provenance, in the space reserved for exactly this.
  put_u8 (b, 72, r.ocvMethod);
  // 73-74: the amp-hours the coulomb counter is scaled to (cross:X-03); 0 =
  // not reported, which is what 0.21-0.27 sent.
  put_u16(b, 73, r.capacityAh);
  // 75, 93-95, 121: storage health (0.30.0), meaningful only with flags bit
  // kRawStoreHealth. All five were padding and always 0 before, so an older
  // app ignores them and an older board reads as "not reported".
  put_u8 (b, 75, r.fsFreeMinBlocks);
  put_f32(b, 76, r.ocvV0);
  put_f32(b, 80, r.ocvV1);
  put_f32(b, 84, r.ocvV2);
  put_f32(b, 88, r.ocvExtrapolated);
  put_u8 (b, 92, r.resting);
  put_u8 (b, 93, r.wavesStored);
  put_u8 (b, 94, r.lastSaveResult);
  put_u8 (b, 95, r.savesRefused);
  put_u32(b, 96, r.restedS);
  // 100-103 were a hole between restedS and parkAs (FW-03): the heap low-water
  // mark, so "did the board run out of memory" is answerable from the data.
  put_u32(b, 100, r.minFreeHeap);
  // The park accumulators, 0.21.0 onward. See the SIZE_RAW_STATE note.
  put_f32(b, 104, r.parkAs);
  put_u32(b, 108, r.parkSeconds);
  put_f32(b, 112, r.parkRestAs);
  put_u32(b, 116, r.parkRestSeconds);
  put_u8 (b, 120, r.parkOpen);
  put_u8 (b, 121, r.fsFreeBlocks);
  // r.seq - the seqlock - is deliberately NOT written anywhere.
  seal(b, SIZE_RAW_STATE);
}

// ---------------------------------------------------------------------------
//  OTA status, 12 bytes, NO CRC (codec.ts decodeOtaStatus).
//
//   0    state (ota::State)   2-5  received   10  error length
//   1    reserved             6-9  total      11  reserved
//
//  ⚠️ THE ERROR STRING IS NOT IN THE PACKET. ota::Status carries 48 bytes of
//  it, and the phone only needs to know THAT it failed. Putting 48 bytes of
//  text in a notification that fires throughout the transfer quadruples a
//  packet for something that changes once. The state byte carries Failed and
//  the console log carries the sentence.
// ---------------------------------------------------------------------------
struct OtaStatusInputs {
  uint8_t  state;
  uint32_t received, total;
  uint8_t  errLen;
};

inline void packOtaStatus(const OtaStatusInputs &in, uint8_t *b) {
  memset(b, 0, SIZE_OTA_STATUS);
  put_u8 (b, 0, in.state);
  put_u32(b, 2, in.received);
  put_u32(b, 6, in.total);
  put_u8 (b, 10, in.errLen);
}

// ---------------------------------------------------------------------------
//  Bulk frames (codec.ts encodeBulkFrame / decodeBulkFrame):
//    [type u8][xferId u16][chunk u16][total u16][len u8][payload][crc16 u16]
//  Returns the frame length, 10 + len. `out` must hold SIZE_BULK_FRAME_MAX.
// ---------------------------------------------------------------------------
inline size_t packBulkFrame(uint8_t type, uint16_t xferId, uint16_t chunk, uint16_t total,
                            const uint8_t *payload, uint8_t len, uint8_t *out) {
  if (len > kBulkPayload) len = kBulkPayload;
  put_u8 (out, 0, type);
  put_u16(out, 1, xferId);
  put_u16(out, 3, chunk);
  put_u16(out, 5, total);
  put_u8 (out, 7, len);
  if (len && payload) memcpy(out + 8, payload, len);
  const uint16_t c = crc16_ccitt(out, 8 + len);
  memcpy(out + 8 + len, &c, 2);
  return (size_t)8 + len + 2;
}

/**
 * A CHR_BULK_CTRL write: [op u8][u32 args...][crc16].
 *
 * ⚠️ NO LENGTH BYTE, UNLIKE A COMMAND FRAME. encodeBulkRequest puts the first
 * argument at byte 1 (vector bulkReqListCranks = 01 f0000000 1024); a command
 * frame has argLen at byte 1 and its argument at byte 2. The two
 * characteristics genuinely differ - do not "fix" one to match the other.
 * Samples sends TWO arguments, sinceEpoch and untilEpoch; a shorter request
 * leaves the missing ones 0. Returns false only for an empty write.
 */
inline bool parseBulkRequest(const uint8_t *p, size_t n, uint8_t *op, uint32_t *a0, uint32_t *a1) {
  if (!p || n == 0) return false;
  *op = p[0];
  *a0 = 0; *a1 = 0;
  if (n >= 7)  memcpy(a0, p + 1, 4);
  if (n >= 11) memcpy(a1, p + 5, 4);
  return true;
}

}  // namespace wire
