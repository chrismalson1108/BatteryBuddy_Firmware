#include "Ble.h"

#include "../../../src/CarState.h"
#include "../../../src/Live.h"
#include "../../../src/Version.h"
#include "../../../src/Ota.h"

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <esp_bt_device.h>
#include <esp_system.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include <Log.h>
#include <Fault.h>

#include "../../../src/Sampler.h"
#include "../../../src/TempSense.h"
#include "../../../src/Calib.h"
#include "../../../src/AdcSense.h"
#include "../../../src/Store.h"

// ---------------------------------------------------------------------------
//  The contract. Quoted from BatteryBuddy/src/device/contract.ts.
//    const B = (n) => `b0a7${n}-9e1f-4b3a-8c2d-1f4e5a6b7c8d`;
// ---------------------------------------------------------------------------
#define BB_UUID(n) "b0a7" n "-9e1f-4b3a-8c2d-1f4e5a6b7c8d"
static constexpr const char *SVC_UUID         = BB_UUID("0001");
static constexpr const char *CHR_DEVICE_INFO  = BB_UUID("0002");   // READ
static constexpr const char *CHR_TELEMETRY    = BB_UUID("0003");   // NOTIFY
static constexpr const char *CHR_CONFIG       = BB_UUID("0004");   // READ|WRITE
static constexpr const char *CHR_COMMAND      = BB_UUID("0005");   // WRITE
static constexpr const char *CHR_BULK_CTRL    = BB_UUID("0006");   // WRITE
static constexpr const char *CHR_BULK_DATA    = BB_UUID("0007");   // NOTIFY
static constexpr const char *CHR_STATUS       = BB_UUID("0008");   // READ|NOTIFY
static constexpr const char *CHR_OTA_DATA     = BB_UUID("0009");   // WRITE
static constexpr const char *CHR_OTA_STATUS   = BB_UUID("000a");   // READ|NOTIFY
static constexpr const char *CHR_RAW_STATE    = BB_UUID("000b");   // READ

// ⚠️ OTA DATA IS ITS OWN CHARACTERISTIC AND NOT AN OPCODE ON CHR_COMMAND.
// A command frame is opcode + argLen + arg + crc16, and argLen is ONE BYTE -
// so the largest payload it can carry is 255 and the frame overhead is paid on
// every chunk. A 1.2 MB image is thousands of chunks; at 244 bytes each that
// is already ~5000 round trips, and squeezing them through the command
// characteristic would both slow it down and put megabytes of firmware through
// the same path that carries SetTime.

// ⚠️ 2 SINCE THE CRANK RECORD GREW FROM 44 TO 64 BYTES. The app reads this out
// of DeviceInfo and picks the record layout from it, so an older app talking to
// this board still parses telemetry and simply sees the shorter record it knows
// - the version byte is the whole mechanism that makes the change safe.
static constexpr uint8_t  CONTRACT_VERSION = 2;

// ⚠️ THE 44-BYTE RECORD HAD NO ROOM LEFT AND THE FIRMWARE WAS MEASURING MORE
// THAN IT COULD SEND. v_max, i_max, i_at_vmin and the four phase times are all
// taken at 3906 SPS and none of them fit, so the phone could show a dip depth
// and a duration and nothing about the shape of the event. 64 bytes carries
// them; bytes 40-41 keep the time axis they already had.
static constexpr size_t SIZE_CRANK_RECORD = 64;
static constexpr uint16_t SIZE_DEVICE_INFO = 32;
static constexpr uint16_t SIZE_TELEMETRY   = 28;
static constexpr uint16_t SIZE_CONFIG      = 40;
static constexpr uint16_t SIZE_STATUS      = 40;
// The raw estimator accumulators. 80 bytes, well inside one MTU-247 read, so
// the phone gets a consistent snapshot in a single ATT transaction rather than
// stitching one together across several.
// ⚠️ GREW FROM 80 TO 96 FOR THE OCV PROVENANCE. The app checks the length, so
// an older app talking to this board gets a short-read and returns null rather
// than decoding 96 bytes as 80 and reporting nonsense - which is why
// decodeRawState checks rather than trusts.
// ⚠️ 96 -> 104 AT FIRMWARE 0.17.0, for the board's own rest timer. The decoder
// keys on LENGTH and accepts 80, 96 and 104, so an older app reading a newer
// board takes the prefix it understands and a newer app reading an older board
// gets nulls. Never renumber an existing offset; only append.
// ⚠️ APPEND ONLY, AND EVERY EXISTING OFFSET STAYS PUT. 80 before firmware
// 0.11.0, 96 before 0.17.0, 104 before 0.21.0, 124 since - the park
// accumulators were added at the end. Moving a field instead of appending one
// misreads everything after it, which is a CRC failure if you are lucky and
// plausible garbage if you are not.
//
// ⚠️ COMPATIBILITY RUNS ONE WAY ONLY, AND IT DECIDES THE DEPLOY ORDER. A NEWER
// APP READS AN OLDER BOARD FINE - decodeRawState accepts all four lengths. AN
// OLDER APP CANNOT READ A NEWER BOARD: the CRC is sealed at SIZE-2, so it
// moves every time the frame grows. A build expecting 104 bytes reads the
// checksum at offset 102, which on a 124-byte frame is padding - it computes
// 0x5987 against a stored 0x0000 and throws. Measured, not assumed.
//
// SO THE APP OTA MUST SHIP BEFORE THIS FIRMWARE IS FLASHED. Flashing first
// leaves the phone unable to decode RawState at all: readRawState is wrapped
// in a try/catch so nothing crashes, but the estimator series, the OCV
// provenance and the park accumulators all silently stop being recorded, which
// looks exactly like a board that has nothing to say.
static constexpr uint16_t SIZE_RAW_STATE   = 124;

// Telemetry flag bits (TFlag).
static constexpr uint8_t TF_ENGINE_RUNNING    = 1 << 0;
static constexpr uint8_t TF_AT_REST           = 1 << 1;
static constexpr uint8_t TF_CHARGING          = 1 << 2;
static constexpr uint8_t TF_CRANK_IN_PROGRESS = 1 << 3;
static constexpr uint8_t TF_SOC_VALID         = 1 << 4;
static constexpr uint8_t TF_SOH_VALID         = 1 << 5;
static constexpr uint8_t TF_TIME_SYNCED       = 1 << 6;
static constexpr uint8_t TF_CONFIG_VALID      = 1 << 7;

// Command opcodes.
enum : uint8_t {
  CMD_SET_TIME = 0x01, CMD_ZERO_COULOMB = 0x02, CMD_FORCE_OCV = 0x03,
  CMD_REBOOT = 0x04, CMD_FACTORY_RESET = 0x05, CMD_CLEAR_CRANKS = 0x08,
  CMD_SET_STREAM_RATE = 0x09,
  // OTA control. The IMAGE travels on CHR_OTA_DATA; only begin/finish/abort
  // come through here, so they inherit the command frame's CRC seal - which
  // matters most for BEGIN, whose length and checksum decide how the whole
  // transfer is validated.
  CMD_OTA_BEGIN = 0x0A, CMD_OTA_FINISH = 0x0B, CMD_OTA_ABORT = 0x0C,
  // The phone telling the device how far its data has actually got. See
  // Store::setDurableSeq - the device cannot see the cloud, so it is told.
  CMD_SET_ACKED_SEQ = 0x0D, CMD_SET_DURABLE_SEQ = 0x0E,
  // 0x0F is ForgetWifi on the app side and is deliberately not handled here.
  CMD_ZERO_CURRENT = 0x10,
};

static BLEServer         *g_server     = nullptr;
static BLECharacteristic *g_telemetry  = nullptr;
static BLECharacteristic *g_status     = nullptr;
static volatile bool      g_connected  = false;
static volatile bool      g_need_adv   = false;
static BLECharacteristic *g_bulk        = nullptr;
static BLECharacteristic *g_ota_status  = nullptr;
static BLECharacteristic *g_raw_state   = nullptr;
static void notifyOtaStatus();   // defined with the OTA block, below
static uint32_t           g_epoch_at_boot = 0;   // 0 = never synced

// A bulk request is PARKED here and serviced from poll(), never run inside the
// write callback. A transfer is dozens of notifies; doing that on the BLE
// stack's own callback thread starves the very connection it is sending over.
static volatile uint8_t  g_bulk_op   = 0;
static volatile uint32_t g_bulk_a0   = 0;
static volatile uint32_t g_bulk_a1   = 0;   // Samples: untilEpoch. Was never read.
static volatile uint16_t g_xfer_id   = 0;

/* -------------------------------------------------------------------------- *
 * WARNING: A BULK TRANSFER MUST NOT RUN TO COMPLETION INSIDE ONE loop() PASS.
 *
 * serviceBulk() is called from Ble::poll(), which is the FIRST STATEMENT of
 * loop() (main.cpp) - so everything below runs on loopTask, which
 * enableLoopWDT() subscribes to a 10 s PANIC watchdog. sendBulkFrame ends in
 * delay(12), and Arduino's delay() is a bare vTaskDelay: it yields, but it does
 * NOT feed the task watchdog.
 *
 * The arithmetic that follows from that: 10 s / 12 ms = 833 frames = 106,368
 * bytes. sizeof(LogSample) is 12, so the ceiling is 8,864 log rows against a
 * kMaxLogRows of 10,000 - and one crank waveform is 32,768 bytes, which is 258
 * frames and 3.1 s of frozen loop() every time the app asks for a trace.
 *
 * WARNING: AND IT WOULD HAVE BECOME SELF-SUSTAINING. The app refetches the
 * whole log from row 0 whenever it sees the reboot counter advance, so once the
 * ring passed about 89% full each panic would have caused the refetch that
 * caused the next panic. Nothing would have recovered it in the field.
 *
 * WARNING: FEEDING THE WATCHDOG HERE WOULD NOT HAVE BEEN A FIX. It is legal -
 * this really is loopTask - but it converts a reboot into a multi-minute stall
 * of coulomb counting, car state, temperature, the LED and Store::poll, which
 * is the same outage wearing a quieter face. The transfer is resumable instead:
 * each poll spends at most kBulkBudgetMs and returns, so loop() keeps running
 * at its normal cadence for the whole transfer.
 * -------------------------------------------------------------------------- */
/** Payload bytes per bulk frame. BulkXfer::stage is sized against it. */
constexpr uint8_t kBulkPayload = 128;

constexpr uint32_t kBulkBudgetMs = 150;

struct BulkXfer {
  enum class Phase : uint8_t { Idle, Probe, Header, Send, End };
  Phase phase = Phase::Idle;
  bool  samples = false;          // false: a flat buffer; true: the log scan

  // Flat-buffer transfers (the crank list, one waveform).
  const uint8_t *data = nullptr;
  size_t         len  = 0;

  // Log scan.
  uint32_t since = 0, until = 0, rows_total = 0, row = 0, in_window = 0;
  // WARNING: ONE FRAME'S WORTH OF HEADROOM ON TOP OF A BATCH, BECAUSE FRAMES
  // MUST NOT RESTART AT A BATCH BOUNDARY. A 64-row batch is 768 B, exactly six
  // 128-byte frames - but the window filter means `kept` varies, so a batch of
  // 30 rows is 360 B: two full frames and a 104-byte remainder. Emitting that
  // remainder and then starting the next batch on a fresh frame produces MORE
  // frames than the header announced, and the `chunk < chunks` guard then
  // silently truncated the tail of the log. Leftover bytes are carried into the
  // next batch instead, so every frame is full except the last.
  uint8_t  stage[64 * sizeof(LogSample) + kBulkPayload];
  size_t   stage_len = 0, stage_off = 0;

  uint16_t chunks = 0, chunk = 0;

  void reset() { phase = Phase::Idle; data = nullptr; len = 0; stage_len = 0; stage_off = 0; }
};
static BulkXfer g_xfer;
/** Set by the BLE task on BULK_ABORT; honoured by loopTask in pumpBulk. */
static volatile bool g_bulk_cancel = false;
/** Set by the BLE task on CMD_ZERO_CURRENT; performed by loopTask in poll(). */
static volatile bool g_zero_request = false;

enum : uint8_t { BULK_LIST_CRANKS = 0x01, BULK_CRANK_WAVEFORM = 0x02,
                 BULK_SAMPLES = 0x03, BULK_ACK = 0x10, BULK_ABORT = 0x1f };
enum : uint8_t { FRAME_HEADER = 0x01, FRAME_CHUNK = 0x02, FRAME_END = 0x03,
                 FRAME_ERROR = 0xff };

// 128 fits inside the 182-byte ATT payload iOS negotiates at MTU 185, with the
// 8-byte header and 2-byte CRC on top. Going wider would work on Android's 247
// and silently truncate on an iPhone.


Ble BLE;

// ---- little-endian writers. The ESP32 is LE, so these are just stores, but
// writing them out keeps the wire format visible at every call site. ---------
static inline void put_u8 (uint8_t *b, size_t o, uint8_t v)  { b[o] = v; }
static inline void put_u16(uint8_t *b, size_t o, uint16_t v) { memcpy(b + o, &v, 2); }
static inline void put_i16(uint8_t *b, size_t o, int16_t v)  { memcpy(b + o, &v, 2); }
static inline void put_u32(uint8_t *b, size_t o, uint32_t v) { memcpy(b + o, &v, 4); }
static inline void put_f32(uint8_t *b, size_t o, float v)    { memcpy(b + o, &v, 4); }
static inline void put_i32(uint8_t *b, size_t o, int32_t v)  { memcpy(b + o, &v, 4); }

// ---------------------------------------------------------------------------
//  ⚠️ EVERY FIXED-SIZE FRAME ENDS IN A CRC AND THE APP CHECKS IT.
//
//  codec.ts wraps every encode in seal(), which writes crc16 over
//  bytes[0 .. len-2) into the LAST TWO BYTES, little-endian; checkFrame() on the
//  way in recomputes it and throws on mismatch. Leaving those bytes zero is not
//  a soft failure - the app refuses the whole characteristic. The first build
//  of this file did exactly that, and the phone reported
//  "DeviceInfo: CRC mismatch (computed 0xb099, frame says 0x0)" while happily
//  seeing the board in the scan list: discovered, named correctly, and unable
//  to complete a single read.
//
//  CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR -
//  the same algorithm the ADS131M02 uses on its own frames, which is a
//  coincidence worth not being confused by.
// ---------------------------------------------------------------------------
static uint16_t crc16_ccitt(const uint8_t *d, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; ++i) {
    crc ^= (uint16_t)d[i] << 8;
    for (uint8_t b = 0; b < 8; ++b)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

// Writes the trailing CRC. Call this on EVERY frame before it leaves.
static void seal(uint8_t *b, size_t len) {
  const uint16_t c = crc16_ccitt(b, len - 2);
  memcpy(b + len - 2, &c, 2);
}

// Saturating conversion to the contract's micro-units. A NaN reading must not
// become a large negative integer that the app renders as a real measurement.
static int32_t micros_of(float v) {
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

// Packs a CrankRecord into the app's 44-byte wire form (codec.ts
// decodeCrankEvent). Native floats become the contract's micro-units here and
// nowhere else.
// Scalars only - the waveform goes out in its own bulk transfer, so a
// CrankMeta from the RAM ring packs exactly as well as a flash record.
static void packCrank(const CrankMeta &c, uint8_t *b) {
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
  put_u32(b, 28, isfinite(c.r_int) ? (uint32_t)llround((double)c.r_int * 1e6) : 0);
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
  // Sampler.h that records the constraint is the one I wrote and then violated.
  // Saturating at 255 told the app there were 255 points of history when there
  // were 977, shifting EVERY time on the trace by (977-255) x 0.256 ms = 185 ms:
  // the dip would draw 185 ms late and the trigger line would sit inside the
  // crank. Four-point units cap at 1020 and cost at most 3 points of rounding,
  // which is 0.77 ms - smaller than one stored sample was before today.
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

// ---- commissioning ---------------------------------------------------------
// ⚠️ CHR_CONFIG WAS CREATED WITH PROPERTY_WRITE AND NO CALLBACK. The BLE stack
// accepts such a write, stores the bytes in the characteristic's own value and
// tells the app it succeeded - so commission.tsx wrote the battery's chemistry,
// rated CCA, rated Ah and install date, got no error, and the device learned
// nothing. Worse, the next publishConfig() overwrote those bytes, so even the
// read-back stopped agreeing with what the app had just sent.
struct Commissioning {
  uint8_t  chemistry   = 0;
  uint16_t rated_cca   = 0;
  uint16_t rated_ah    = 0;
  uint16_t reserve_min = 0;
  uint32_t installed_at = 0;
};
static Commissioning g_comm;
static Preferences   g_comm_prefs;
static bool          g_comm_ns = false;

static void loadCommissioning() {
  g_comm_ns = g_comm_prefs.begin("bbcomm", false);
  if (!g_comm_ns) return;
  g_comm.chemistry    = g_comm_prefs.getUChar("chem", 0);
  g_comm.rated_cca    = g_comm_prefs.getUShort("cca", 0);
  g_comm.rated_ah     = g_comm_prefs.getUShort("ah", 0);
  g_comm.reserve_min  = g_comm_prefs.getUShort("rc", 0);
  g_comm.installed_at = g_comm_prefs.getUInt("inst", 0);
  if (g_comm.installed_at)
    LOG("BLE: commissioned battery -", g_comm.rated_cca, "CCA,", g_comm.rated_ah,
        "Ah, installed", g_comm.installed_at);
}

static void saveCommissioning() {
  if (!g_comm_ns) return;
  g_comm_prefs.putUChar ("chem", g_comm.chemistry);
  g_comm_prefs.putUShort("cca",  g_comm.rated_cca);
  g_comm_prefs.putUShort("ah",   g_comm.rated_ah);
  g_comm_prefs.putUShort("rc",   g_comm.reserve_min);
  g_comm_prefs.putUInt  ("inst", g_comm.installed_at);
}

static BLECharacteristic *g_config_chr = nullptr;

static void publishConfig() {
  // ⚠️ Holds the characteristic pointer rather than looking the service up by
  // UUID: begin() calls this BEFORE svc->start(), and getServiceByUUID does not
  // find an unstarted service - so a lookup here would silently publish
  // nothing and the app's first read would throw "Empty read from ...".
  BLECharacteristic *chr = g_config_chr;
  if (!chr) return;
  uint8_t b[SIZE_CONFIG] = {0};
  put_u8 (b, 0, CONTRACT_VERSION);
  put_u8 (b, 1, g_comm.chemistry);
  put_u16(b, 2, g_comm.rated_cca);
  put_u16(b, 4, g_comm.rated_ah);
  put_u16(b, 6, g_comm.reserve_min);
  put_u32(b, 8, g_comm.installed_at);      // 0 = uncommissioned
  // ⚠️ THE CALIBRATION FIELDS ARE REPORTED, NEVER ACCEPTED. See ConfigCallbacks.
  put_u32(b, 12, (uint32_t)lroundf(Calib.shuntOhms() * 1e6f));
  put_i32(b, 16, (int32_t)lroundf((Calib.voltGain() - 1.0f) * 1e6f));
  put_i32(b, 20, (int32_t)lroundf(Calib.voltOffset() * 1e6f));
  // ⚠️ CALIBRATION PROVENANCE, NOT JUST THE VALUES. The numbers were already
  // reported and there was no way to tell a board that had been measured from
  // one running the compiled-in defaults - and the defaults produce entirely
  // plausible readings, which is the worst kind of wrong. Byte 28 is the flag
  // set the app gates commissioning on; bytes 24-27 say when.
  put_u32(b, 24, Calib.calibratedAt());
  put_u8 (b, 28, (uint8_t)((Calib.voltsCalibrated() ? 0x01 : 0)
                         | (Calib.hasZero()         ? 0x02 : 0)
                         | (Calib.complete()        ? 0x04 : 0)));
  // Zero temperature as a signed byte: the offset drifts 5 mA per degree C, so
  // how far the board is from its zero temperature bounds how much a parasitic
  // reading can be trusted.
  put_u8 (b, 29, (uint8_t)(int8_t)lroundf(fmaxf(-128.0f, fminf(127.0f, Calib.currentZeroTempC()))));
  put_u16(b, 30, 0);
  put_u16(b, 32, 0);
  seal(b, SIZE_CONFIG);
  chr->setValue(b, SIZE_CONFIG);
}

class ConfigCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *chr) override {
    std::string v = chr->getValue();
    if (v.size() < SIZE_CONFIG) { publishConfig(); return; }
    const uint8_t *p = reinterpret_cast<const uint8_t *>(v.data());
    uint16_t want; memcpy(&want, p + SIZE_CONFIG - 2, 2);
    if (crc16_ccitt(p, SIZE_CONFIG - 2) != want) {
      LOG("BLE: config CRC mismatch - write ignored");
      publishConfig();
      return;
    }
    memcpy(&g_comm.chemistry,   p + 1, 1);
    memcpy(&g_comm.rated_cca,   p + 2, 2);
    memcpy(&g_comm.rated_ah,    p + 4, 2);
    memcpy(&g_comm.reserve_min, p + 6, 2);
    memcpy(&g_comm.installed_at, p + 8, 4);
    saveCommissioning();
    LOG("BLE: commissioned -", g_comm.rated_cca, "CCA,", g_comm.rated_ah,
        "Ah, chemistry", g_comm.chemistry);
    // ⚠️ shuntMicroOhm, vGain, vOffset, iGain and iOffset are DELIBERATELY NOT
    // taken from this write. They are measured on the bench with `cal` against
    // a known load and a meter; a phone cannot verify any of them, and a wrong
    // shunt silently rescales every current the board will ever report. The
    // device is the authority on its own calibration, the app on the battery's
    // nameplate. Re-publishing immediately means the app's read-back shows
    // exactly which half was taken instead of implying all of it was.
    publishConfig();
  }
};

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) override {
    g_connected = true;
    LOG("BLE: app connected");
  }
  void onDisconnect(BLEServer *) override {
    g_connected = false;
    g_need_adv  = true;
    LOG("BLE: app disconnected");
  }
};

class BulkCtrlCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *chr) override {
    std::string v = chr->getValue();
    if (v.empty()) return;
    const uint8_t *p = reinterpret_cast<const uint8_t *>(v.data());
    const uint8_t op = p[0];
    if (op == BULK_ACK) return;          // flow control; we pace ourselves
    // WARNING: A FLAG, NOT A reset() CALL. This runs on the BLE host task and
    // the cursor is owned by loopTask; touching it from here is exactly the
    // two-writers race the rest of this file is careful about. Abort must still
    // drop a transfer already in flight, not just a queued request - the cursor
    // is what the app is actually waiting on - so loopTask does it on the next
    // pump, which is at most one loop() pass away.
    if (op == BULK_ABORT) { g_bulk_op = 0; g_bulk_cancel = true; return; }
    // encodeBulkRequest is [op u8][u32...][crc16] with NO length byte, so the
    // first argument really is at p+1 here - unlike CommandCallbacks, which has
    // one. Samples sends TWO: sinceEpoch and untilEpoch. Only the first was
    // ever captured, and the responder then ignored that one too.
    uint32_t a0 = 0, a1 = 0;
    if (v.size() >= 7)  memcpy(&a0, p + 1, 4);
    if (v.size() >= 11) memcpy(&a1, p + 5, 4);
    g_bulk_a0 = a0;
    g_bulk_a1 = a1;
    g_bulk_op = op;                      // poll() picks it up
  }
};

class CommandCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *chr) override {
    std::string v = chr->getValue();
    // ⚠️ THE ARGUMENT STARTS AT BYTE 2, NOT BYTE 1, AND READING IT AT BYTE 1
    // SILENTLY POISONED EVERY TIMESTAMP ON THE BOARD. encodeCommand (codec.ts)
    // emits [opcode u8][argLen u8][arg...][crc16 u16]; the canonical vector
    // settles it - cmdSetTime = 01 04 0097f162 0b53, where 04 is the LENGTH.
    // Reading from p+1 fed the length byte in as the low byte of the epoch, so
    // a 2026 sync set the clock to 0xf1970004 - November 2065 - and that clock
    // then stamped every crank record and every slow-log row. The app sends
    // SetTime on EVERY connect, so this fired on every single session.
    //
    // ⚠️ DO NOT "FIX" BulkCtrlCallbacks TO MATCH. A bulk request has NO length
    // byte (vector bulkReqListCranks = 01 f0000000 1024), so its p+1 is
    // correct. The two characteristics genuinely differ - which is exactly why
    // this one read as fine for so long.
    const size_t n = v.size();
    if (n < 4) return;                       // opcode + argLen + crc16
    const uint8_t *p = reinterpret_cast<const uint8_t *>(v.data());

    // A corrupt SetTime is what we just spent a day undoing, so the frame is
    // checked before it is believed. The app seals every command with the same
    // CRC-16/CCITT-FALSE this file uses outbound.
    uint16_t want; memcpy(&want, p + n - 2, 2);
    if (crc16_ccitt(p, n - 2) != want) {
      LOG("BLE: command CRC mismatch - frame ignored, opcode", p[0]);
      return;
    }

    const uint8_t  op     = p[0];
    const uint8_t  arglen = p[1];
    const uint8_t *arg    = p + 2;
    if (n < (size_t)2 + arglen + 2) {        // argLen lied about the frame
      LOG("BLE: command", op, "argLen", arglen, "does not fit the frame");
      return;
    }

    switch (op) {
      case CMD_SET_TIME:
        if (arglen >= 4) {
          uint32_t epoch; memcpy(&epoch, arg, 4);
          g_epoch_at_boot = epoch - (millis() / 1000u);
          Store.setEpochAtBoot(g_epoch_at_boot);
          LOG("BLE: time synced, epoch", epoch);
        }
        break;
      case CMD_ZERO_COULOMB: {
        // The contract gives this a u16 soc_permille: "anchor the coulomb
        // counter AT this state of charge", not "anchor at zero". The app's
        // diagnostics button sends 1000 (= 100%). Ignoring the argument threw
        // the only piece of information in the command away.
        uint16_t permille = 0;
        if (arglen >= 2) memcpy(&permille, arg, 2);
        Sampler.anchorCoulomb(0.0);
        Sampler.setSocAnchorPermille(permille);
        LOG("BLE: coulomb counter anchored at", permille, "permille");
        break;
      }
      case CMD_FORCE_OCV:
        // Drop the rest tracker back onto the present terminal voltage so the
        // next crank is measured against a fresh reference instead of a stale
        // 3 s average. Previously fell through to "unhandled command" while the
        // app's diagnostics screen offered the button.
        Sampler.forceOcv();
        LOG("BLE: rest voltage re-anchored to the present reading");
        break;
      case CMD_CLEAR_CRANKS:
        Sampler.clearCranks();
        Store.clearCranks();
        break;
      case CMD_SET_STREAM_RATE:
        if (arglen >= 2) { uint16_t ms; memcpy(&ms, arg, 2); BLE.setStreamRateMs(ms); }
        break;
      case CMD_OTA_BEGIN: {
        // total(4) + crc32(4). Both come from the release row, so the image
        // is validated against what was PUBLISHED rather than against
        // whatever arrived.
        if (arglen < 8) { LOG("BLE: ota begin needs 8 bytes, got", arglen); break; }
        uint32_t total, crc;
        memcpy(&total, arg, 4);
        memcpy(&crc, arg + 4, 4);
        LOG("BLE: ota begin,", total, "bytes, crc32", crc);
        // ota::begin rejects a size that cannot fit the inactive partition,
        // so an oversized image is refused here rather than after a
        // multi-minute transfer.
        if (!ota::begin(total, crc)) LOG("BLE: ota begin REFUSED -", ota::status().error);
        notifyOtaStatus();
        break;
      }
      case CMD_OTA_FINISH:
        // ⚠️ THIS REBOOTS ON SUCCESS AND THE CALL DOES NOT RETURN. The status
        // notify has to go out FIRST or the app never learns the transfer
        // completed - it just sees the link drop, which is indistinguishable
        // from a failure at the last chunk.
        LOG("BLE: ota finish requested");
        if (ota::finish()) {
          notifyOtaStatus();
          delay(200);            // let the notification leave the radio
          esp_restart();
        } else {
          LOG("BLE: ota finish FAILED -", ota::status().error);
          notifyOtaStatus();
        }
        break;
      case CMD_SET_ACKED_SEQ:
        if (arglen >= 4) {
          uint32_t seq; memcpy(&seq, arg, 4);
          Store.setAckedSeq(seq);
        }
        break;
      case CMD_SET_DURABLE_SEQ:
        // ⚠️ THIS IS THE ONLY THING THAT LETS A WAVEFORM BE OVERWRITTEN WHILE
        // AN OLDER ONE SURVIVES, so it is the one command where a wrong value
        // costs data. Store::setDurableSeq refuses to move backwards and the
        // frame is CRC-sealed; between them a corrupted or replayed write
        // cannot free anything it should not.
        if (arglen >= 4) {
          uint32_t seq; memcpy(&seq, arg, 4);
          Store.setDurableSeq(seq);
        }
        break;
      case CMD_OTA_ABORT:
        // Nothing to undo: the partial image is in the inactive partition and
        // the boot pointer was never moved.
        ota::abort("aborted by the app");
        notifyOtaStatus();
        break;
      // ⚠️ IT WILL OFTEN REFUSE, AND THAT IS THE POINT. Calib::setCurrentZero
      // rejects anything past the amplifier's worst-case offset because that is
      // real current through the shunt, not offset - which on a board bolted
      // in-line at a battery terminal is the normal state of affairs. The
      // caller cannot be told directly (commands are fire-and-forget), so it
      // must re-read Config and look at `zeroed`. The app does.
      // WARNING: A REQUEST, NOT THE WORK. This runs on the BLE host task, and
      // Sampler.h states the rule outright - the sampler owns the ADC while it
      // runs. Every console path honours it with Sampler.stop() first
      // (Console.cpp:212); this one called zeroCurrent(64) straight from the
      // callback. waitDrdy is a busy-spin with a 5000 us timeout, so worst case
      // was 64 x 5 ms = 320 ms of spinning on the BLE host task - and the
      // ADS131M02's frame protocol is STATEFUL, a NULL frame being how you
      // clock the conversion out, so two readers do not merely collide, they
      // consume each other's data. The zero that got stored would have been
      // measured from corrupted frames, on the one calibration that has never
      // been established on real hardware.
      //
      // Commands are fire-and-forget and the app re-reads Config to learn
      // whether the zero took, so doing it one poll later changes nothing the
      // app can observe.
      case CMD_ZERO_CURRENT:
        g_zero_request = true;
        LOG("BLE: zero current requested - queued for loop()");
        break;

      case CMD_REBOOT:
        LOG("BLE: reboot requested");
        delay(100);
        esp_restart();
        break;
      default:
        LOG("BLE: unhandled command", op);
        break;
    }
  }
};

/* ---------------------------------------------------------------------- *
 * OTA over BLE
 *
 * The receiving half - ota::begin/write/finish, with three rollback layers -
 * was written before this and had NO CALLER. This is the caller.
 *
 * SHAPE: control on CHR_COMMAND (CRC-sealed), image bytes on CHR_OTA_DATA,
 * progress on CHR_OTA_STATUS (notify). Twelve bytes of status:
 *
 *   0    state (ota::State)   2-5  received   10  error length
 *   1    reserved             6-9  total      11  reserved
 *
 * ⚠️ THE ERROR STRING IS NOT IN THE PACKET. ota::Status carries 48 bytes of
 * it, and the phone only needs to know THAT it failed. Putting 48 bytes of
 * text in a notification that fires throughout the transfer quadruples a
 * packet for something that changes once. The state byte carries Failed and
 * the console log carries the sentence.
 * ---------------------------------------------------------------------- */
static constexpr uint16_t SIZE_OTA_STATUS = 12;

static void notifyOtaStatus() {
  if (!g_ota_status) return;
  const ota::Status &st = ota::status();
  uint8_t b[SIZE_OTA_STATUS] = {0};
  put_u8 (b, 0, static_cast<uint8_t>(st.state));
  put_u32(b, 2, st.received);
  put_u32(b, 6, st.total);
  put_u8 (b, 10, static_cast<uint8_t>(strnlen(st.error, sizeof(st.error))));
  g_ota_status->setValue(b, SIZE_OTA_STATUS);
  if (g_connected) g_ota_status->notify();
}

class OtaDataCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    std::string v = c->getValue();
    if (v.size() < 4) return;                     // offset(4) + payload
    const uint8_t *p = reinterpret_cast<const uint8_t *>(v.data());
    uint32_t offset; memcpy(&offset, p, 4);
    const size_t len = v.size() - 4;

    // A bare offset with no payload is not an error - it is how the app asks
    // where we think we are after a write it is unsure about.
    if (len == 0) { notifyOtaStatus(); return; }

    // ⚠️ A REPEATED CHUNK IS NOT A FAILURE. ota::write refuses anything but
    // the exact next offset, deliberately, because a silently mis-assembled
    // image is a valid-looking binary that does not run. But BLE retries, and
    // a write that lands entirely BEHIND us is a duplicate, not a gap -
    // aborting on it would kill transfers that are going perfectly well. Ack
    // it by re-reporting progress instead.
    const uint32_t have = ota::status().received;
    if (offset + len <= have) { notifyOtaStatus(); return; }

    if (!ota::write(offset, p + 4, len)) {
      // A genuine gap. Report, and let the app rewind to `received`. The
      // partial image is only in the INACTIVE partition, so the running
      // firmware is untouched whatever happens next.
      notifyOtaStatus();
      return;
    }

    // ⚠️ NOT EVERY CHUNK. One notify per 244-byte write is ~5000
    // notifications for one image, each competing with the writes themselves
    // for connection events - it measurably slows the transfer it is
    // reporting on. Every 32 chunks is ~8 KB, fine enough for a progress bar.
    static uint16_t since = 0;
    if (++since >= 32) { since = 0; notifyOtaStatus(); }
  }
};

/* ---------------------------------------------------------------------- *
 * The raw estimator state.
 *
 * ⚠️ A READ, NOT A NOTIFY. These move slowly - amp-seconds accumulate over a
 * drive, a gain changes once per trip - and pushing them at the telemetry rate
 * would spend the radio on numbers nobody is watching live. The phone reads
 * them once per sync, which is exactly when it is about to store them.
 *
 * ⚠️ FLOATS ARE WRITTEN AS RAW WORDS, NOT ROUNDED TO A FIXED-POINT UNIT like
 * the telemetry packet does. Telemetry is for display, where deci-amps are
 * plenty; this is the input to somebody re-deriving an algorithm two months
 * from now, and quantising it here would silently bound the precision of every
 * future analysis to whatever seemed sufficient today.
 * ---------------------------------------------------------------------- */
static void publishRawState() {
  if (!g_raw_state) return;
  const live::RawState &r = live::raw();
  uint8_t b[SIZE_RAW_STATE] = {0};
  put_u8 (b, 0, 1);                 // packet version
  put_u8 (b, 1, r.anchored);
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
  put_f32(b, 76, r.ocvV0);
  put_f32(b, 80, r.ocvV1);
  put_f32(b, 84, r.ocvV2);
  put_f32(b, 88, r.ocvExtrapolated);
  put_u8 (b, 92, r.resting);
  put_u32(b, 96, r.restedS);
  // The park accumulators, 0.21.0 onward. See the SIZE_RAW_STATE note.
  put_f32(b, 104, r.parkAs);
  put_u32(b, 108, r.parkSeconds);
  put_f32(b, 112, r.parkRestAs);
  put_u32(b, 116, r.parkRestSeconds);
  put_u8 (b, 120, r.parkOpen);
  put_u16(b, SIZE_RAW_STATE - 2, crc16_ccitt(b, SIZE_RAW_STATE - 2));
  g_raw_state->setValue(b, SIZE_RAW_STATE);
}

/**
 * ⚠️ REPACK ON EVERY READ. setValue() caches; without this the phone gets
 * whatever the accumulators were when the service was created at boot, which
 * for a board that has been awake for a week is a snapshot of nothing. The
 * cost is ~80 bytes of packing on a characteristic read once per sync.
 */
class RawStateCallbacks : public BLECharacteristicCallbacks {
  void onRead(BLECharacteristic *) override { publishRawState(); }
};

uint16_t Ble::ratedCca()  const { return g_comm.rated_cca; }
uint16_t Ble::ratedAh()   const { return g_comm.rated_ah; }
uint8_t  Ble::chemistry() const { return g_comm.chemistry; }
bool     Ble::commissioned() const { return g_comm.rated_cca > 0; }

void Ble::startAdvertising() {
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  // ⚠️ THE SERVICE UUID MUST BE IN THE ADVERTISEMENT. bleTransport.ts calls
  // startDeviceScan([GATT.SERVICE], ...) - a scan filtered on this exact UUID.
  // Without it the app never sees the board, however healthy it is.
  adv->addServiceUUID(SVC_UUID);
  adv->setScanResponse(true);
  adv->setMinPreferred(0x06);
  adv->setMaxPreferred(0x12);
  applyAdvertisingRate();
  BLEDevice::startAdvertising();
}

/**
 * Advertise fast when the phone is plausibly nearby, slowly when it is not.
 *
 * ⚠️ SLOWLY, NEVER OFF. Turning advertising off is the obvious saving and it is
 * a trap: this board has no second radio, no button routed to a GPIO and no
 * other wake path, so a board that stops advertising cannot be asked to start
 * again. It would be unreachable until the next power cycle - on a device
 * bolted to a battery terminal.
 *
 * ⚠️ AND THE SAVING IS REAL, WHICH IS WHY IT IS WORTH THE COMPLEXITY. An ESP32
 * advertising on three channels burns roughly 130 mA for ~1.5 ms per event:
 *   100 ms interval -> ~4.5% duty -> about 7 mA
 *   2000 ms         -> ~0.2% duty -> about 1.1 mA
 * Against a 13 mA parked budget, fast advertising alone costs about as much as
 * the entire ADC. A car that sits for a week is not being looked at, and 2 s
 * costs a few seconds of connect latency when somebody finally walks up to it.
 *
 * The intervals are in 0.625 ms units, which is the BLE spec's own unit and the
 * reason these numbers look arbitrary.
 */
void Ble::applyAdvertisingRate() {
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  const car::State st = (car::State)live::get().carState;
  uint16_t minU, maxU;
  switch (st) {
    case car::State::Charging:
    case car::State::Cranking:
    case car::State::KeyOn:
    case car::State::RunningNotCharging:
      // Somebody is at the car. Connect in well under a second.
      minU = 160; maxU = 240;          // 100-150 ms
      break;
    case car::State::ParkedActive:
      minU = 800; maxU = 1200;         // 500-750 ms
      break;
    default:                            // Resting, Unknown
      minU = 3200; maxU = 4000;        // 2.0-2.5 s
      break;
  }
  adv->setMinInterval(minU);
  adv->setMaxInterval(maxU);
}

void Ble::begin() {
  // ⚠️ THE NAME MUST START WITH "BBUD-". It is the app's fallback scan filter
  // (ADV_NAME_PREFIX) for when iOS serves a cached advertisement with the
  // service UUID missing - which iOS does, aggressively.
  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_BT);
  snprintf(name_, sizeof(name_), "BBUD-%02X%02X", mac[4], mac[5]);

  BLEDevice::init(name_);
  BLEDevice::setMTU(247);          // telemetry is 28 B; the 23 B default is short

  g_server = BLEDevice::createServer();
  if (!g_server) {
    Fault.set(FaultId::Ble, true);
    LOG("BLE: createServer() failed");
    return;
  }
  g_server->setCallbacks(new ServerCallbacks());

  // numHandles must cover 9 characteristics + their descriptors. The default
  // of 15 is not enough and the later createCharacteristic calls fail SILENTLY,
  // leaving the app connected to a service with missing characteristics.
  //
  // ⚠️ RAISED 40 -> 48 WHEN OTA ADDED TWO. The arithmetic is 2 handles per
  // characteristic plus 1 per descriptor plus 1 for the service: 9*2 + 5 + 1 =
  // 24, so 40 would still have fitted. It is raised anyway because the failure
  // is silent and the characteristics that would go missing are the LAST ones
  // declared - which are now the OTA pair, i.e. exactly the ones whose absence
  // looks like "this board does not support updates" rather than like a bug.
  BLEService *svc = g_server->createService(BLEUUID(SVC_UUID), 48, 0);

  svc->createCharacteristic(CHR_DEVICE_INFO, BLECharacteristic::PROPERTY_READ);

  g_telemetry = svc->createCharacteristic(
      CHR_TELEMETRY, BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
  g_telemetry->addDescriptor(new BLE2902());

  BLECharacteristic *cfg = svc->createCharacteristic(
      CHR_CONFIG, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE);
  cfg->setCallbacks(new ConfigCallbacks());
  g_config_chr = cfg;

  BLECharacteristic *cmd = svc->createCharacteristic(
      CHR_COMMAND, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  cmd->setCallbacks(new CommandCallbacks());

  BLECharacteristic *bctl = svc->createCharacteristic(
      CHR_BULK_CTRL, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  bctl->setCallbacks(new BulkCtrlCallbacks());
  g_bulk = svc->createCharacteristic(CHR_BULK_DATA, BLECharacteristic::PROPERTY_NOTIFY);
  g_bulk->addDescriptor(new BLE2902());

  g_status = svc->createCharacteristic(
      CHR_STATUS, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  g_status->addDescriptor(new BLE2902());

  // ⚠️ WRITE, NOT WRITE_NR, FOR THE IMAGE. Write-without-response is faster
  // and silently lossy: a dropped chunk leaves a gap, ota::write refuses
  // every subsequent offset, and the transfer stalls at a number the app has
  // to discover by polling. With response, iOS paces itself to one write per
  // connection event - about 16 KB/s, so ~75 s for a 1.2 MB image. That is
  // the right trade for something whose failure mode is a board in an engine
  // bay.
  BLECharacteristic *otad = svc->createCharacteristic(
      CHR_OTA_DATA, BLECharacteristic::PROPERTY_WRITE);
  otad->setCallbacks(new OtaDataCallbacks());

  g_ota_status = svc->createCharacteristic(
      CHR_OTA_STATUS, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  g_ota_status->addDescriptor(new BLE2902());

  g_raw_state = svc->createCharacteristic(
      CHR_RAW_STATE, BLECharacteristic::PROPERTY_READ);
  g_raw_state->setCallbacks(new RawStateCallbacks());
  publishRawState();

  // ---- DeviceInfo, static for the life of a boot (codec.ts offsets) --------
  {
    uint8_t b[SIZE_DEVICE_INFO] = {0};
    put_u8 (b, 0, CONTRACT_VERSION);
    put_u8 (b, 1, 1);                      // hardware "V1"
    // ⚠️ FROM Version.h, NOT LITERALS. These were three hardcoded bytes that
    // nobody ever incremented, so every build since the first reported 0.3.0
    // and the app dutifully showed it - asserting that two different binaries
    // were the same one.
    put_u8 (b, 2, fwver::kMajor); put_u8(b, 3, fwver::kMinor); put_u8(b, 4, fwver::kPatch);
    memcpy(b + 6, mac, 6);                 // deviceId, 6 bytes
    // ⚠️ BYTE 5 WAS SPARE AND THE ANSWER WAS UNREACHABLE. Whether this DevKit
    // carries 4, 8 or 16 MB decides whether WiFi can ever be added - the image
    // with WiFi+TLS is 1.888 MB against a 1.5 MB slot on a 4 MB part - and the
    // only way to find out was a USB cable and esptool. It is one byte, it was
    // already in the packet, and the module is socketed so it can change
    // without touching the PCB.
    put_u8 (b, 5, (uint8_t)(ESP.getFlashChipSize() / (1024u * 1024u)));
    put_u16(b, 12, 3906);                  // sampleRateHz
    put_u16(b, 14, kCrankCapacity);        // crankCapacity
    seal(b, SIZE_DEVICE_INFO);             // CRC at 30..31
    svc->getCharacteristic(CHR_DEVICE_INFO)->setValue(b, SIZE_DEVICE_INFO);
  }

  // ---- Config. Reports the real shunt so the app is not guessing, and the
  // commissioning fields the app itself set. ------------------------------
  loadCommissioning();
  publishConfig();

  // ---- Status. Declared but never populated in the first build, and an
  // empty read throws "Empty read from ..." in bleTransport.readChar(). ------
  {
    uint8_t b[SIZE_STATUS] = {0};
    put_u8 (b, 0, CONTRACT_VERSION);
    put_u8 (b, 1, 0);                      // WifiState::Disabled - no WiFi yet
    put_u8 (b, 3, 0);                      // ssidLen
    // WARNING: THE RESET REASON, AND IT COSTS NO WIRE BYTES. This field is a
    // u16 the firmware has always written as 0 and the app has always decoded,
    // so carrying esp_reset_reason() here reaches the cloud with no contract
    // change and no app update - the app stores it as devices.last_error_code
    // since build 36. Status is otherwise FULL: bytes 0-39 are version, wifi,
    // rssi, ssidLen, ssid[20], ip, this, uptime, free heap and the CRC, and
    // RawState is not an option because its CRC is sealed at SIZE-2 so growing
    // it would strand every older app.
    //
    // WARNING: AND IT IS THE ONLY THING THAT NAMES THE CAUSE. Every hypothesis
    // about why this board resets has been inference from timing. 1 = POWERON,
    // 3 = SW, 4 = PANIC, 5 = INT_WDT, 6 = TASK_WDT, 7 = WDT, 9 = BROWNOUT -
    // and those are different faults with different fixes. It was already being
    // captured at boot (main.cpp) and thrown away to a serial console nobody
    // is sitting in front of, in a car.
    put_u16(b, 28, (uint16_t)esp_reset_reason());
    put_u32(b, 30, millis());
    put_u32(b, 34, (uint32_t)esp_get_free_heap_size());
    seal(b, SIZE_STATUS);                  // CRC at 38..39
    g_status->setValue(b, SIZE_STATUS);
  }

  svc->start();
  startAdvertising();
  Fault.set(FaultId::Ble, false);
  LOG("BLE: advertising as", name_, "service b0a70001-...");
  LOG("     the app scans for that exact UUID and for the BBUD- name prefix");
}

void Ble::notifyTelemetry() {
  if (!g_telemetry) return;

  const Aggregates a = Sampler.snapshot();
  // ⚠️ The MEAN since the last push, not a.volts/a.amps - those are the single
  // most recent conversion and carry the ADC's whole 35 mA peak-to-peak noise
  // through a 100 uOhm shunt. See Sampler::intervalMean.
  float mv = a.volts, ma = a.amps; uint32_t mn = 0;
  Sampler.intervalMean(&mv, &ma, &mn);
  const float t = TempSense.readCelsius();

  uint8_t flags = 0;
  if (a.cranking)                       flags |= TF_CRANK_IN_PROGRESS;
  if (isfinite(mv) && mv > 13.2f) flags |= TF_CHARGING | TF_ENGINE_RUNNING;
  // ⚠️ AT_REST MEANS "ENGINE OFF", NOT "ENGINE OFF AND DRAWING NOTHING". It
  // used to carry `&& fabsf(ma) < 0.5f`, derived from the very current it is
  // packed alongside - which made both of the app's current-fault rules
  // UNSATISFIABLE BY CONSTRUCTION. alerts.ts asks `atRest && t.amps > 2` for a
  // sensor fault and `atRest && drain > threshold` for parasitic drain, and
  // neither can ever be true if the flag itself requires |amps| < 0.5. The two
  // alerts that exist to catch a car being drained overnight could not fire.
  else if (isfinite(mv))                flags |= TF_AT_REST;
  if (g_epoch_at_boot)                  flags |= TF_TIME_SYNCED;
  // ⚠️ THESE BITS ARE THE APP'S PERMISSION TO SHOW A NUMBER AT ALL, so they
  // follow the estimate rather than being set optimistically. The coulomb
  // tracker refuses to report until it has been anchored to a real OCV, and no
  // SOH exists until a crank has passed the CDR's gates - so NaN here is the
  // normal state of a freshly powered board, not a failure.
  const live::Estimates& est = live::get();
  if (isfinite(est.socPct)) flags |= TF_SOC_VALID;
  if (isfinite(est.sohPct)) flags |= TF_SOH_VALID;

  uint8_t b[SIZE_TELEMETRY] = {0};
  put_u8 (b, 0, CONTRACT_VERSION);
  put_u8 (b, 1, flags);
  put_u32(b, 2, millis());
  // ⚠️ A MISSING SENSOR IS NOT 0.000 V. micros_of() maps NaN to 0, which on a
  // battery monitor reads as a flat dead battery - and with no ADC attached
  // (a bare dev kit on a bench, which is a real workflow) that is what the app
  // displayed. INT32_MIN is outside the +/-2147483000 the converter saturates
  // at, so it cannot collide with a reading; the app renders it as "no data".
  put_i32(b, 6,  isfinite(mv) ? micros_of(mv) : INT32_MIN);
  put_i32(b, 10, isfinite(ma) ? micros_of(ma) : INT32_MIN);
  // ⚠️ A FAILED TEMPERATURE READ IS NOT 0 DEGREES. Telemetry's flag byte is u8
  // and all eight bits are spoken for, so there is no TEMP_VALID bit to set the
  // way a crank record has one. Packing 0 made a dead sensor indistinguishable
  // from a battery at freezing - on a product whose resistance readings are
  // temperature-normalised, so a wrong temperature silently biases the health
  // number rather than showing up as a missing one. INT16_MIN is -327.68 C,
  // outside anything a battery can be, and the app maps it to null.
  put_i16(b, 14, isfinite(t) ? (int16_t)lroundf(t * 100.0f) : (int16_t)INT16_MIN);
  // Permille, matching the contract's socRaw/1000 on the app side.
  put_u16(b, 16, isfinite(est.socPct) ? (uint16_t)lroundf(est.socPct * 10.0f) : 0);
  put_u16(b, 18, isfinite(est.sohPct) ? (uint16_t)lroundf(est.sohPct * 10.0f) : 0);
  put_i32(b, 20, (int32_t)lround(a.net_as / 3.6));     // netAh in milli-Ah
  put_u16(b, 24, Sampler.crankCount());
  seal(b, SIZE_TELEMETRY);                             // CRC at 26..27

  g_telemetry->setValue(b, SIZE_TELEMETRY);
  if (g_connected) g_telemetry->notify();
}

// One bulk frame out. Layout from codec.ts encodeBulkFrame:
//   [type u8][xferId u16][chunk u16][total u16][len u8][payload][crc16 u16]
static void sendBulkFrame(uint8_t type, uint16_t chunk, uint16_t total,
                          const uint8_t *payload, uint8_t len) {
  if (!g_bulk || !g_connected) return;
  uint8_t f[8 + kBulkPayload + 2];
  put_u8 (f, 0, type);
  put_u16(f, 1, g_xfer_id);
  put_u16(f, 3, chunk);
  put_u16(f, 5, total);
  put_u8 (f, 7, len);
  if (len && payload) memcpy(f + 8, payload, len);
  const uint16_t c = crc16_ccitt(f, 8 + len);
  memcpy(f + 8 + len, &c, 2);
  g_bulk->setValue(f, 8 + len + 2);
  g_bulk->notify();
  // Pace the stack. Without this the notify queue overruns and the app sees
  // gaps, which it reports as "incomplete - missing chunk N".
  delay(12);
}

/**
 * Arm a flat-buffer transfer. The bytes are NOT copied, so `data` must outlive
 * the transfer - every caller passes a static buffer or Store.scratch().
 *
 * WARNING: THIS USED TO SEND THE WHOLE BUFFER IN ONE CALL. See the note above
 * kBulkBudgetMs for why that was a reboot waiting to happen.
 */
static void sendBulkBuffer(const uint8_t *data, size_t n) {
  ++g_xfer_id;
  g_xfer.reset();
  g_xfer.samples = false;
  g_xfer.data    = data;
  g_xfer.len     = n;
  g_xfer.chunks  = (uint16_t)((n + kBulkPayload - 1) / kBulkPayload);
  g_xfer.chunk   = 0;
  g_xfer.phase   = BulkXfer::Phase::Header;
}

/**
 * Move one transfer forward by at most kBulkBudgetMs, then return to loop().
 *
 * Returns true while a transfer is still in flight. Every exit from this
 * function is a point where loop() gets to run - Store::poll, the car state,
 * the coulomb counter, the LED and the task watchdog all keep their cadence
 * through a transfer that used to freeze them for seconds.
 */
static bool pumpBulk() {
  if (g_bulk_cancel) {
    g_bulk_cancel = false;
    if (g_xfer.phase != BulkXfer::Phase::Idle) LOG("BLE: bulk transfer aborted by the app");
    g_xfer.reset();
    return false;
  }
  if (g_xfer.phase == BulkXfer::Phase::Idle) return false;
  // A disconnect mid-transfer: drop the cursor rather than notifying into a
  // closed link for the rest of the log.
  if (!g_connected) { g_xfer.reset(); return false; }

  const uint32_t started = millis();
  // Unsigned subtraction, so the 49.7-day millis() wrap needs no special case.
  const auto spent = [&]() { return (uint32_t)(millis() - started) >= kBulkBudgetMs; };

  while (!spent()) {
    switch (g_xfer.phase) {

      case BulkXfer::Phase::Probe: {
        // Count what falls inside the window before announcing the chunk total:
        // the app sizes its progress and its end-of-transfer check on it.
        LogSample probe[64];
        if (g_xfer.row >= g_xfer.rows_total) {
          g_xfer.chunks = (uint16_t)((g_xfer.in_window * sizeof(LogSample)
                                      + kBulkPayload - 1) / kBulkPayload);
          g_xfer.row    = 0;
          g_xfer.chunk  = 0;
          g_xfer.phase  = BulkXfer::Phase::Header;
          break;
        }
        const uint16_t got = Store.readLog(g_xfer.row, probe, 64);
        if (!got) { g_xfer.row = g_xfer.rows_total; break; }
        for (uint16_t i = 0; i < got; ++i)
          if (probe[i].epoch_s >= g_xfer.since && probe[i].epoch_s <= g_xfer.until)
            ++g_xfer.in_window;
        g_xfer.row += got;
        break;
      }

      case BulkXfer::Phase::Header:
        sendBulkFrame(FRAME_HEADER, 0, g_xfer.chunks, nullptr, 0);
        g_xfer.phase = BulkXfer::Phase::Send;
        break;

      case BulkXfer::Phase::Send: {
        if (!g_xfer.samples) {
          if (g_xfer.chunk >= g_xfer.chunks) { g_xfer.phase = BulkXfer::Phase::End; break; }
          const size_t off = (size_t)g_xfer.chunk * kBulkPayload;
          const uint8_t len = (uint8_t)((g_xfer.len - off > kBulkPayload)
                                        ? kBulkPayload : (g_xfer.len - off));
          sendBulkFrame(FRAME_CHUNK, g_xfer.chunk, g_xfer.chunks, g_xfer.data + off, len);
          ++g_xfer.chunk;
          break;
        }
        // Log scan. Emit only FULL frames while more rows remain; the
        // remainder is carried forward so frames never restart at a batch
        // boundary. Once the scan is done, flush whatever is left.
        {
          const size_t staged = g_xfer.stage_len - g_xfer.stage_off;
          const bool   drained = g_xfer.row >= g_xfer.rows_total;

          if (g_xfer.chunk >= g_xfer.chunks || (drained && staged == 0)) {
            g_xfer.phase = BulkXfer::Phase::End;
            break;
          }
          if (staged >= kBulkPayload || (drained && staged > 0)) {
            const uint8_t len = (uint8_t)(staged > kBulkPayload ? kBulkPayload : staged);
            sendBulkFrame(FRAME_CHUNK, g_xfer.chunk, g_xfer.chunks,
                          g_xfer.stage + g_xfer.stage_off, len);
            g_xfer.stage_off += len;
            ++g_xfer.chunk;
            break;
          }
          // Compact the carried remainder to the front, then append a batch.
          if (g_xfer.stage_off) {
            memmove(g_xfer.stage, g_xfer.stage + g_xfer.stage_off, staged);
            g_xfer.stage_len = staged;
            g_xfer.stage_off = 0;
          }
          LogSample rows[64];
          const uint16_t got = Store.readLog(g_xfer.row, rows, 64);
          if (!got) { g_xfer.row = g_xfer.rows_total; break; }
          uint16_t kept = 0;
          for (uint16_t i = 0; i < got; ++i)
            if (rows[i].epoch_s >= g_xfer.since && rows[i].epoch_s <= g_xfer.until)
              rows[kept++] = rows[i];
          g_xfer.row += got;
          if (kept) {
            memcpy(g_xfer.stage + g_xfer.stage_len, rows, kept * sizeof(LogSample));
            g_xfer.stage_len += kept * sizeof(LogSample);
          }
        }
        break;
      }

      case BulkXfer::Phase::End:
        sendBulkFrame(FRAME_END, g_xfer.chunks, g_xfer.chunks, nullptr, 0);
        LOG("BLE: bulk transfer done -", (uint32_t)g_xfer.chunks, "chunks");
        g_xfer.reset();
        return false;

      case BulkXfer::Phase::Idle:
        return false;
    }
  }
  return true;
}

static void serviceBulk() {
  // WARNING: PUMP BEFORE ANYTHING ELSE, AND DO NOT START A SECOND TRANSFER
  // WHILE ONE IS IN FLIGHT. The app serialises its requests, but a retry after
  // a timeout does not know that, and two interleaved transfers would share one
  // xferId and one chunk counter - which the app decodes as a corrupt stream
  // rather than as two streams.
  if (pumpBulk()) return;

  const uint8_t op = g_bulk_op;
  if (!op) return;
  g_bulk_op = 0;

  if (op == BULK_LIST_CRANKS) {
    // ⚠️ THIS SCANNED 16 SLOTS WHILE THE RING HOLDS 32, AND EMITTED THE NEWEST
    // FIRST. The app syncs with `since = max(seq it already has)`, so emitting
    // newest-first advanced that watermark straight past every older record it
    // had not seen - which then became unreachable for ever, because the next
    // request asks for seq greater than the watermark. A phone that paired
    // after the sixteenth crank could never download the first sixteen.
    // Oldest-first makes repeated syncs walk forward instead of skipping, and
    // the buffer now covers the whole ring so one transfer is normally enough.
    static uint8_t buf[SIZE_CRANK_RECORD * kMaxCranksOnDisk];
    // Walk the ring BACKWARDS - loadCrank(0) is the newest, so the highest
    // index is the oldest. One CrankRecord is about 1 KB because of its
    // waveform, so they are loaded one at a time; an array of 32 would be 34 KB
    // of stack on a task that has 4 KB.
    const uint8_t stored = Store.crankCount() ? (uint8_t)Store.crankCount()
                                              : Sampler.cranksStored();
    size_t n = 0;
    for (int16_t i = (int16_t)stored - 1; i >= 0 && n + SIZE_CRANK_RECORD <= sizeof(buf); --i) {
      // ⚠️ CrankMeta, NOT CrankRecord. A full record is 32.9 KB and this task
      // has a 4 KB stack; the listing needs only the scalars anyway.
      CrankMeta c;
      if (!Store.loadCrankMeta((uint8_t)i, &c)) {
        const CrankMeta *r = Sampler.crank((uint8_t)i);
        if (!r) continue;
        c = *r;
      }
      if (c.seq <= g_bulk_a0) continue;      // the app already has this one
      packCrank(c, buf + n);
      n += SIZE_CRANK_RECORD;
    }
    LOG("BLE: bulk ListCranks ->", (uint32_t)(n / SIZE_CRANK_RECORD), "records (oldest first,"
        " newer than seq", g_bulk_a0, ")");
    sendBulkBuffer(buf, n);
    return;
  }

  if (op == BULK_CRANK_WAVEFORM) {
    // The shared heap scratch: 32.9 KB fits neither this task's stack nor a
    // third static record in dram0_0_seg.
    CrankRecord *cp = Store.scratch();
    if (!cp) {
      LOG("BLE: no scratch buffer for the waveform");
      const uint8_t code = 2;
      ++g_xfer_id;
      sendBulkFrame(FRAME_ERROR, 0, 0, &code, 1);
      return;
    }
    CrankRecord &c = *cp;
    bool found = false;
    // The flash ring is deeper than the RAM ring, so this bound has to be the
    // bigger of the two or a waveform the app can SEE in the list comes back
    // "no crank with that seq" - and the app then tells the user the event was
    // "recorded before the app connected", a cause it never observed.
    for (uint8_t i = 0; i < kMaxCranksOnDisk; ++i) {
      if (Store.loadCrank(i, &c) && c.seq == g_bulk_a0) { found = true; break; }
      // ⚠️ NO RAM FALLBACK HERE. The ring holds CrankMeta, which has no
      // waveform at all, so serving one from it would send an empty trace and
      // the app would draw a flat line rather than reporting a failure.
    }
    if (!found) {
      LOG("BLE: bulk waveform - no crank with seq", g_bulk_a0);
      const uint8_t code = 1;
      ++g_xfer_id;
      sendBulkFrame(FRAME_ERROR, 0, 0, &code, 1);
      return;
    }
    LOG("BLE: bulk waveform for crank #", c.seq, "-", c.points, "points");
    sendBulkBuffer((const uint8_t *)c.wave, (size_t)c.points * sizeof(WaveformPoint));
    return;
  }

  if (op == BULK_SAMPLES) {
    // WARNING: THE RANGE ARGUMENTS WERE PARSED AND THEN IGNORED - every request
    // streamed the ENTIRE log from row 0, up to 20000 rows, over a link that
    // paces at 12 ms per 128-byte frame. Rows are written in time order, so the
    // window is a pair of bounds on the same scan.
    //
    // WARNING: AND THE SCAN IS NOW RESUMABLE, IN BOTH PASSES. See the note
    // above kBulkBudgetMs. The probe pass has no delay() in it, but it is still
    // one fseek and one 768-byte fread per 64 rows across the whole ring, so it
    // is bounded on the same budget rather than being assumed cheap.
    g_xfer.reset();
    g_xfer.samples    = true;
    g_xfer.since      = g_bulk_a0;
    g_xfer.until      = g_bulk_a1 ? g_bulk_a1 : 0xFFFFFFFFu;
    g_xfer.rows_total = Store.logRows();
    g_xfer.row        = 0;
    g_xfer.in_window  = 0;
    g_xfer.phase      = BulkXfer::Phase::Probe;
    ++g_xfer_id;
    return;
  }

  LOG("BLE: unhandled bulk op", op);
}

void Ble::poll() {
  if (g_need_adv) {
    g_need_adv = false;
    startAdvertising();
    LOG("BLE: advertising again");
  }
  if (!g_connected) return;

  // The queued zero, done where the sampler can be stopped first. Before the
  // bulk pump, because it is short and the app is waiting on a Config re-read.
  if (g_zero_request) {
    g_zero_request = false;
    const bool was = Sampler.running();
    if (was) Sampler.stop();
    const bool ok = AdcSense.zeroCurrent(64);
    if (was) Sampler.start();
    LOG("BLE: zero current ->", ok ? "stored" : "REFUSED (load still on the shunt?)");
  }

  serviceBulk();
  if (stream_ms_ == 0) return;

  const uint32_t now = millis();
  if (now - last_push_ms_ < stream_ms_) return;
  last_push_ms_ = now;
  notifyTelemetry();

  if (g_status) {
    uint8_t b[SIZE_STATUS] = {0};
    put_u8 (b, 0, CONTRACT_VERSION);
    put_u8 (b, 1, 0);
    // The same reset reason as the boot-time copy above. Without it here the
    // value would survive exactly one telemetry push and then read 0 for ever,
    // which is indistinguishable from a clean power-on.
    put_u16(b, 28, (uint16_t)esp_reset_reason());
    put_u32(b, 30, millis());
    put_u32(b, 34, (uint32_t)esp_get_free_heap_size());
    seal(b, SIZE_STATUS);
    g_status->setValue(b, SIZE_STATUS);
  }
}

void Ble::setStreamRateMs(uint16_t ms) {
  stream_ms_ = ms;
  LOG("BLE: telemetry rate", ms ? ms : 0, ms ? "ms" : "ms (streaming stopped)");
}

bool Ble::isConnected() const { return g_connected; }

void Ble::printStatus() const {
  LOG("----------------------------------------");
  LOG("BLE:", g_connected ? "connected" : "advertising", " as", name_);
  LOG("  service   b0a70001-9e1f-4b3a-8c2d-1f4e5a6b7c8d");
  LOG("  telemetry b0a70003-... notify, 28 bytes, every", stream_ms_, "ms");
  LOG("  free heap", (uint32_t)esp_get_free_heap_size());
  LOG("----------------------------------------");
}
