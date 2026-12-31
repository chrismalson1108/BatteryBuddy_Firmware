#include "Ble.h"
#include "Opcodes.h"     // CMD_* / BULK_* / FRAME_* / BULK_ERR_*, pinned by test/opcodes_vectors.cpp
#include "BleWire.h"     // the packers and SIZE_*/TF_* - pure, pinned by test/wire_vectors.cpp
#include "BulkStage.h"   // the frame-boundary carry of a streamed transfer, pinned by test/bulkpack_vectors.cpp
#include "CalCmd.h"      // the 0x13-0x17 calibration args, decoded and refused - pinned by test/opcodes_vectors.cpp
#include "RemoteConsole.h"   // CMD_CONSOLE_LINE's refusals and CHR_CONSOLE_OUT's frames - test/remoteconsole_vectors.cpp

#include "../../../src/CarState.h"
#include "../../../src/ParkSleep.h"   // park::advFor - the advertising table, pinned by test/parksleep_vectors.cpp (0.47.0)
#include "../../../src/Live.h"
#include "../../../src/Version.h"
#include "../../../src/Ota.h"
#include "../../../src/CrashReport.h"   // crash::BleScope on every callback (but onStatus) and notify; the DeviceInfo report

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
#include "../../../src/Console.h"   // Console.runRemote, the remote console (0.36.0)
#include "../../../src/Store.h"
#include "../../../src/Clock.h"   // clk::secondsSinceSync, for TF_TIME_SYNCED
#include "../../../src/SleepAuto.h"  // CHR_SLEEP and the 0x1D/0x1E opcodes (0.48.0)
#include "../../../src/ZeroStore.h"   // auto zero's two Config bits (0.49.0)
#include "../../../src/DiagStore.h"   // CHR_DIAG (0.50.0)
#include "../../../src/WifiLink.h"   // wifi16 builds: the uplink behind CHR_WIFI and the WiFi opcodes (0.35.0)
#if BB_WIFI
#include <esp_bt.h>                  // the BLE-only controller, see Ble::begin
#endif

// ⚠️ THE BYTE LAYOUTS ARE NOT IN THIS FILE ANY MORE. Everything that decides
// where a field sits on the wire is in BleWire.h, with no Arduino include, so a
// host suite can pack the same bytes the board does and compare them with the
// hex the app pins (W2-039). This file gathers the live values and calls the
// packers; it must not grow a put_* of its own.
using namespace wire;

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
#if BB_WIFI
// 0.35.0, wifi16 builds ONLY - their presence is how the app knows the board
// can take WiFi (BleWire.h packWifiLink / packWifiScan for the layouts).
static constexpr const char *CHR_WIFI         = BB_UUID("000c");   // READ|NOTIFY, 84 B
static constexpr const char *CHR_WIFI_SCAN    = BB_UUID("000d");   // READ, 184 B
#endif
// 0.36.0, both builds: the remote console's reply (RemoteConsole.h for the frame).
static constexpr const char *CHR_CONSOLE_OUT  = BB_UUID("000e");   // NOTIFY, 2 + <= 128 B

// 0.48.0: the sleep cycle's state and settings (BleWire.h packSleepState).
static constexpr const char *CHR_SLEEP        = BB_UUID("000f");   // READ, 26 B
static constexpr const char *CHR_DIAG         = BB_UUID("0010");   // READ, 110 B (0.50.0)

// ⚠️ OTA DATA IS ITS OWN CHARACTERISTIC AND NOT AN OPCODE ON CHR_COMMAND.
// A command frame is opcode + argLen + arg + crc16, and argLen is ONE BYTE -
// so the largest payload it can carry is 255 and the frame overhead is paid on
// every chunk. A 1.2 MB image is thousands of chunks; at 244 bytes each that
// is already ~5000 round trips, and squeezing them through the command
// characteristic would both slow it down and put megabytes of firmware through
// the same path that carries SetTime.
//
// CONTRACT_VERSION, the SIZE_* of every packet and the TF_* bits live in
// BleWire.h, beside the packers that use them.

static BLEServer         *g_server     = nullptr;
static BLECharacteristic *g_telemetry  = nullptr;
static BLECharacteristic *g_status     = nullptr;
static volatile bool      g_connected  = false;
// millis() of the last connect or disconnect; 0 = none since boot (park::Inputs.sinceLinkS).
static volatile uint32_t  g_link_ms    = 0;
// 0.47.0 park sleep: what main.cpp's park::Tracker said this pass, and what the
// advertiser is actually running. See applyAdvertisingRate().
static park::Tier         g_park_tier  = park::Tier::Awake;
static bool               g_park_watch = false;
// The advertiser's state machine (park::AdvGate, pure, test/parksleep_vectors.cpp).
// loopTask only. It learns what the controller actually did from the GAP
// completion events below - BLEAdvertising::start() returns void and swallows
// every error, so calling it proves nothing.
static park::AdvGate      g_adv;
// GAP completion events, written on the Bluedroid BTC task by onGap(), read on
// loopTask under g_adv_mux. Only the newest matters: kind 1 start ok, 2 start
// failed, 3 stopped. seq moves on every event.
static portMUX_TYPE       g_adv_mux    = portMUX_INITIALIZER_UNLOCKED;
static uint32_t           g_adv_ev_seq = 0;
static uint8_t            g_adv_ev_kind = 0;
static uint32_t           g_adv_ev_seen = 0;   // loopTask's copy of seq
static uint32_t           g_adv_on_ms = 0;     // millis() of the newest start it confirmed (0.48.0)
// 0.48.0, the sleep cycle: loopTask only. The scan response is replaced (name +
// manufacturer data) only once there is something to say, so a board that has
// not slept advertises exactly what it always did.
static bool               g_sleep_window = false;
static uint8_t            g_sleep_mfr[8] = {};
static size_t             g_sleep_mfr_n  = 0;
static bool               g_scan_rsp_custom = false;
static bool               g_adv_ready    = false;   // begin() has a stack to configure
static bool               g_sleep_stale  = false;   // CHR_SLEEP's value is out of date: refresh it next pass
static volatile bool      g_linked       = false;   // onConnect ran at least once this boot
static volatile bool      g_need_adv   = false; // a disconnect the gate has not been told about
static BLECharacteristic *g_bulk        = nullptr;
static BLECharacteristic *g_ota_status  = nullptr;
static BLECharacteristic *g_raw_state   = nullptr;
#if BB_WIFI
static BLECharacteristic *g_wifi        = nullptr;
static BLECharacteristic *g_wifi_scan   = nullptr;
#endif
static BLECharacteristic *g_console_out = nullptr;
static BLECharacteristic *g_sleep       = nullptr;
static BLECharacteristic *g_diag        = nullptr;
static void notifyOtaStatus();   // defined with the OTA block, below

/* -------------------------------------------------------------------------- *
 * THE PENDING-REQUEST BLOCK. A GATT callback runs on the Bluedroid host task;
 * everything here is PERFORMED on loopTask, in servicePending() from Ble::poll.
 *
 * WARNING: NO FLASH WORK ON THE BLUEDROID TASK, AND NOTHING THAT WAITS. On
 * arduino-esp32 2.0.17 the task watchdog watches IDLE0 and the sampler task;
 * Bluedroid runs on core 0 ABOVE IDLE0's priority, so a callback that keeps
 * core 0 busy for 10 s panics the board, and every flash erase or write - an
 * NVS page compaction, a LittleFS block - stalls the OTHER core's tasks for
 * its duration (the instruction cache is off while the flash is being written).
 * Five command paths used to do exactly that inside onWrite: SetTime wrote the
 * clock floor to NVS on EVERY connect, ClearCranks deleted a LittleFS file that
 * the sampler task may have been writing, the two watermarks and the
 * commissioning wrote NVS too (W1-021, W2-015). This block takes all of it
 * off the Bluedroid task: a callback only records the request. That is
 * hygiene - no flash or NVS work, and nothing that waits, on the BT host.
 *
 * ⚠️ IT IS NOT THE FIX FOR THE ~13 s RESETS. This comment once named the
 * SetTime/NVS path as the likely cause; the investigation refuted that -
 * the resets also follow the app's periodic sync, which sends no SetTime and
 * writes no NVS. Their cause is unproven. Read
 * docs/RESET_INVESTIGATION_2026-10-01.md before attributing a reset to any
 * path here.
 *
 * Protocol: the VALUE is written before the FLAG (both volatile; the reader
 * reads the flag, then the value). Two requests of the same kind before a
 * poll collapse to the last one, which is correct for every one of them -
 * the watermarks are monotonic, the clock wants the latest epoch, the rest are
 * idempotent. Serviced BEFORE the connected check in poll(), so a SetTime
 * followed by an immediate disconnect is still applied.
 * -------------------------------------------------------------------------- */
static volatile bool     g_time_request         = false;
static volatile uint32_t g_time_epoch           = 0;
static volatile bool     g_clear_cranks_request = false;
static volatile bool     g_acked_request        = false;
static volatile uint32_t g_acked_val            = 0;
static volatile bool     g_durable_request      = false;
static volatile uint32_t g_durable_val          = 0;
static volatile bool     g_comm_dirty           = false;   // commissioning changed in RAM; save it
static volatile bool     g_reboot_request       = false;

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
constexpr uint32_t kBulkBudgetMs = 150;

/**
 * How many crank summaries one pumpBulk() call may read. loadMeta is one file
 * open and one 96-byte read; sixteen is well inside kBulkBudgetMs and keeps a
 * 512-entry walk from ever being one loop() pass (W1-043). Measure on the board
 * before raising it.
 */
constexpr uint8_t kMetasPerPass = 16;

struct BulkXfer {
  enum class Phase : uint8_t { Idle, Probe, Header, Send, End };
  /**
   * Flat     a buffer that already exists (one waveform out of Store.scratch)
   * Samples  the slow log, scanned 64 rows a pass through the Stager
   * Metas    crank summaries, read one at a time and packed through the same
   *          Stager - 64-byte records, two per frame, the odd one carried.
   */
  enum class Kind : uint8_t { Flat, Samples, Metas };
  Phase phase = Phase::Idle;
  Kind  kind  = Kind::Flat;

  // Flat-buffer transfers (the crank list, one waveform).
  const uint8_t *data = nullptr;
  size_t         len  = 0;

  // Log scan. `base` is the ring's oldest row LATCHED when the transfer was
  // armed (Store::logOldestRow); every read goes through readLogFrom(base, ..)
  // so a row overwritten under a ~20-pass transfer before the cursor reached
  // it is refused (FRAME_ERROR 4) rather than silently served as a different
  // row under the old index (W1-004).
  // ⚠️ first_in_window: the Probe's first row inside [since, until]. The Send
  // pass starts THERE, not at row 0. On a full ring every append overwrites
  // the oldest rows, which a "last hour" sync never wanted; starting at row 0
  // made the Send pass read them and refuse the whole transfer because rows
  // nobody asked for had changed. readLogFrom refuses only when appends since
  // the latch exceed the row being read, so from first_in_window onward an
  // overwrite of an old out-of-window row can never fail a transfer.
  uint32_t since = 0, until = 0, rows_total = 0, row = 0, in_window = 0, base = 0;
  uint32_t first_in_window = 0;
  // A waveform transfer streams straight out of Store.scratch() for ~22
  // passes, so it HOLDS the buffer (Store.holdScratch) until it ends - any end.
  bool holds_scratch = false;

  /* ---- Metas (cross:FW-02) ------------------------------------------------ *
   * ⚠️ THE 512-ENTRY SUMMARY RING WAS WRITE-ONLY. saveCrank appended to it on
   * every crank and nothing ever read it back over BLE: ListCranks walked the
   * twelve-slot WAVEFORM ring, so a phone that missed more than twelve starts
   * never saw the older ones, and because it advances its watermark to the
   * newest seq it received they became unreachable for ever (W1-043). The
   * listing now walks the summary ring, oldest first, through the resumable
   * pump: n_entries latched at arm, idx the cursor, `since` the watermark.
   * No 32 KB static (512 x 64 B would not fit dram0_0_seg) and never one pass.
   *
   * from_summary false is the fallback for a ring that holds nothing - a board
   * that never wrote a summary - which lists the waveform ring by slot order
   * taken ONCE at arm (W1-019), or the RAM ring when nothing is mounted.
   * ----------------------------------------------------------------------- */
  bool     from_summary = false;
  uint16_t n_entries = 0, idx = 0;
  uint8_t  reads_this_pass = 0;
  /** Summary mode: newest seq at arm. A different newest later = the ring moved. */
  uint32_t newest_seq = 0;
  /** Summary mode: which seqs still have a waveform in the twelve slots. */
  uint32_t wave_seqs[kMaxCranksOnDisk]; uint8_t n_wave = 0;
  /** Fallback mode: the waveform ring's slot order, newest first. */
  uint32_t order[kMaxCranksOnDisk];     uint8_t n_order = 0;
  // The frame-boundary carry: frames must not restart at a batch boundary, or
  // the stream has more frames than the header announced and the tail is lost.
  // The arithmetic is BulkStage.h's, where the host suite drives it.
  wire::Stager st;

  uint16_t chunks = 0, chunk = 0;

  void reset() {
    phase = Phase::Idle; kind = Kind::Flat; data = nullptr; len = 0; st.reset(); holds_scratch = false;
    from_summary = false; n_entries = 0; idx = 0; newest_seq = 0; n_wave = 0; n_order = 0;
  }
};
static BulkXfer g_xfer;

/**
 * Every way a transfer ends goes through here: End frame, abort, disconnect,
 * refused read. ⚠️ THE SCRATCH HOLD IS RELEASED HERE AND NOWHERE ELSE, so the
 * three exits cannot disagree about it. Freeing the buffer is NOT done -
 * re-mallocing 32 KB on a heap Bluedroid is fragmenting is how the next
 * malloc fails (W1-020); the one-time allocation stays, only the hold lifts.
 */
static void endTransfer() {
  if (g_xfer.holds_scratch) Store.releaseScratchHold();
  g_xfer.reset();
  crash::bulkReq(0);   // nothing in flight; the request's time stamp is kept (CrashReport.h)
}
/** Set by the BLE task on BULK_ABORT; honoured by loopTask in pumpBulk. */
static volatile bool g_bulk_cancel = false;
/**
 * The queued zero: ONE pending slot, written by the BLE task on ZeroCurrent 0x10
 * (Strict), ZeroCurrentNoTemp 0x1A (AllowNoTemp, 0.37.0) or
 * ZeroCurrentBenchOverride 0x1B (BenchOverride, 0.38.0) through queueZero(), and
 * taken by loopTask in poll() through takeZero(). Every zero opcode OVERWRITES
 * it with calpol::latestQueuedZero(what it held, the new request) - the LAST
 * request wins, never the widest (Chris, 2026-10-26). Mode first, then the flag.
 * Force is never written here.
 * ⚠️ BOTH HALVES UNDER g_zero_mux. Without it a request written while loopTask
 * was between clearing the flag and reading the mode ran in this pass AND the
 * next - two stored zeros for one request, an unchecked one included.
 */
static portMUX_TYPE              g_zero_mux          = portMUX_INITIALIZER_UNLOCKED;
static volatile bool             g_zero_pending      = false;                      // under g_zero_mux
static volatile calpol::ZeroMode g_zero_pending_mode = calpol::ZeroMode::Strict;   // under g_zero_mux
static void queueZero(calpol::ZeroMode m) {
  portENTER_CRITICAL(&g_zero_mux);
  g_zero_pending_mode = calpol::latestQueuedZero(g_zero_pending_mode, m);   // mode first...
  g_zero_pending      = true;                                               // ...then the flag
  portEXIT_CRITICAL(&g_zero_mux);
}
/** The queued zero's mode, taken and cleared in one step; false if none. The
 *  slot's mode goes back to Strict, so a flag set without a mode is never wide. */
static bool takeZero(calpol::ZeroMode *out) {
  portENTER_CRITICAL(&g_zero_mux);
  const bool pending = g_zero_pending;
  *out = g_zero_pending_mode;
  g_zero_pending      = false;
  g_zero_pending_mode = calpol::ZeroMode::Strict;
  portEXIT_CRITICAL(&g_zero_mux);
  return pending;
}
/**
 * The calibration commands, 0x13-0x17 (0.36.0). Set by the BLE task, performed
 * by loopTask in servicePending() - Calib's setters write NVS and calibrateVolts
 * reads ADC frames, neither of which this task may do. ONE SLOT PER OPCODE, so
 * a cal volts and a cal shunt written in the same breath both land; a second
 * write of the same opcode before the pass replaces the first (last value
 * wins, as for SetAckedSeq). Value first, then the flag.
 */
static constexpr uint8_t kCalSlots = CMD_CAL_RESET - CMD_CAL_VOLTS + 1;
static volatile bool  g_cal_request[kCalSlots] = {};
static volatile float g_cal_value[kCalSlots]   = {};
static volatile bool  g_cal_flag[kCalSlots]    = {};
/**
 * CalTemp 0x1C (0.39.0) has its OWN slot, like the zero requests: it is not
 * contiguous with 0x13-0x17 - 0x18 after them is retired for ever - so
 * `op - CMD_CAL_VOLTS` would index past kCalSlots. Value first, then the flag.
 */
static volatile bool  g_cal_temp_request = false;
static volatile float g_cal_temp_value   = 0.0f;

/*
 * The remote console (0.36.0): CMD_CONSOLE_LINE in, CHR_CONSOLE_OUT out.
 *
 * ⚠️ THE LINE IS COPIED HERE AND RUN ON loopTask. A console command reads the
 * ADC, writes NVS, stops the sampler, erases LittleFS files - nothing the
 * Bluedroid task may do - and some run for seconds (`probe` holds the loop
 * 48 s, under dispatch()'s own LoopWdtPause). So onWrite copies the bytes
 * under g_con_mux and servicePending() runs them, like every other command.
 *
 * ONE LINE QUEUED, ONE REPLY IN FLIGHT. A line written while the previous
 * reply is still going out waits (g_con_pending); a line written while one is
 * already waiting is dropped and answered once with rcon::kBusyText, after the
 * waiting line's own reply - the app sends the next line after FLAG_LAST.
 * A line over 127 bytes cannot be copied and is answered with a refusal; it
 * was written before any line still waiting, so it is answered first.
 *
 * The bytes are never logged (the line may be `wifi psk <password>`): the
 * serial log gets the first two words, rcon::auditPrefix.
 */
static portMUX_TYPE  g_con_mux = portMUX_INITIALIZER_UNLOCKED;
static char          g_con_line[rcon::kMaxLine + 1];   // under g_con_mux
static uint8_t       g_con_line_len = 0;               // under g_con_mux
static bool          g_con_pending  = false;           // under g_con_mux: a line waits in g_con_line
static bool          g_con_busy     = false;           // under g_con_mux: a line was dropped behind it
static bool          g_con_too_long = false;           // under g_con_mux: a line over 127 bytes was refused
static volatile bool g_con_reset    = false;           // onConnect: drop the last session's reply
// The reply - loopTask only.
static char    g_con_out[rcon::kOutBytes];
static size_t  g_con_out_len    = 0;
static size_t  g_con_out_off    = 0;
static uint8_t g_con_out_seq    = 0;
static uint8_t g_con_out_flags  = 0;    // TRUNCATED / REFUSED, on every frame of this reply
static bool    g_con_out_active = false;


Ble BLE;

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
  if (g_comm.rated_cca || g_comm.installed_at)
    LOG.field("battery", g_comm.rated_cca, "CCA,", g_comm.rated_ah, "Ah - installed",
              Utc(g_comm.installed_at));
  else
    LOG.field("battery", "not commissioned yet - set it up in the app");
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
  // ⚠️ THE CALIBRATION FIELDS ARE REPORTED, NEVER ACCEPTED. See ConfigCallbacks.
  // The layout, the byte-29 sentinel and the ADC provenance in 30-37 are
  // packConfig's (BleWire.h); this only gathers what the board knows right now.
  ConfigInputs in = {};
  in.chemistry       = g_comm.chemistry;
  in.ratedCca        = g_comm.rated_cca;
  in.ratedAh         = g_comm.rated_ah;
  in.reserveMin      = g_comm.reserve_min;
  in.installedAt     = g_comm.installed_at;      // 0 = uncommissioned
  in.shuntOhms       = Calib.shuntOhms();
  in.voltGain        = Calib.voltGain();
  in.voltOffset      = Calib.voltOffset();
  in.calibratedAt    = Calib.calibratedAt();
  in.voltsCalibrated = Calib.voltsCalibrated();
  in.hasZero         = Calib.hasZero();
  in.complete        = Calib.complete();
  in.zeroTempC       = Calib.currentZeroTempC();
  in.adcCrcProven    = AdcSense.crcProven();
  in.adcCrcEnforced  = AdcSense.crcEnforced();
  in.reinits         = AdcSense.reinits();
  in.crcBad          = AdcSense.crcBadCount();
  in.zeroCounts      = Calib.currentZeroCounts();
  in.itcReported     = true;                     // 0.34.0: byte 30 bit 2, always
  in.itcCountsPerC   = Calib.currentTcCountsPerC();
  in.shuntVerified   = Calib.shuntVerified();
  in.zeroForced      = Calib.zeroForced();
  in.selfCurrentSet  = Calib.selfCurrentSet();
  in.zeroAuto        = Calib.zeroAuto();         // 0.49.0: byte 28 bits 6-7, byte 30 bits 3-4
  in.itcAuto         = Calib.itcAuto();
  in.autoZeroOn      = zerostore::config().enabled;
  in.restLoad        = zerostore::restLoad();
  uint8_t b[SIZE_CONFIG];
  packConfig(in, b);
  chr->setValue(b, SIZE_CONFIG);
}

/* -------------------------------------------------------------------------- *
 * ⚠️ EVERY CALLBACK BELOW OPENS WITH A crash::BleScope, AND EVERY notify() ON
 * loopTask WITH A crash::LoopNotifyScope. The callbacks run on the Bluedroid
 * host task (core 0), the telemetry/status/bulk notifies on loopTask (core 1),
 * concurrently - so the two kinds of scope write two different crumb bytes.
 * One byte saved and restored by both tasks was left stale by the first
 * overlap (loop-enter, callback-enter, loop-exit, callback-exit) and every
 * later death then read "loopTask in notify()". A watchdog death while a
 * callback is busy is reported with the phase it set, and the guard restores
 * the previous phase on every return path - a callback that returned from six
 * places with a bare store at the top would leave a stale phase behind and the
 * report would name the wrong callback for the next death. notifyOtaStatus is
 * only ever called from inside a callback, so it nests on the host task's
 * byte. The one exception is NotifyStatusCallbacks::onStatus, which notify()
 * invokes on the CALLER's task - loopTask for telemetry and bulk - so it holds
 * no scope at all (see the class). test/wire_vectors.cpp pins the guard as the
 * first statement of each callback, the scope kind at every notify site, and
 * the absence of any scope in onStatus.
 * -------------------------------------------------------------------------- */
class ConfigCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *chr) override {
    crash::BleScope scope(crash::BP_ConfigWrite);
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
    g_comm_dirty = true;             // NVS write on loopTask - see the pending block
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

/** W1-024: how many notifies the stack refused this connection, and whether one was logged. */
static volatile uint32_t g_notify_fail_count = 0;
static volatile bool     g_notify_fail_logged = false;

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) override {
    crash::BleScope scope(crash::BP_OnConnect);
    g_connected = true;
    g_linked = true;
    g_link_ms = millis();
    // The crumbs' clock for "how long after the connect did it die": every
    // sync starts within a second of this, and the deaths come ~11 s later.
    crash::connected(true);
    // ⚠️ A REQUEST PARKED BY THE LAST SESSION MUST NOT BE SERVICED AGAINST THIS
    // ONE. The phone writes BULK_CTRL (a WRITE_NR, accepted at once) and the
    // link drops before loopTask's next serviceBulk(); on reconnect the stale
    // op would start streaming the OLD window to a session that never asked
    // (W1-028). Cleared here, and the cancel latch with it - g_bulk_cancel
    // left true from an abort that nothing consumed would kill this session's
    // first transfer. The zero request likewise: the app re-reads Config to
    // learn whether a zero took, and a zero nobody is waiting on is noise.
    g_bulk_op = 0;
    g_bulk_cancel = false;
    calpol::ZeroMode dropped;
    takeZero(&dropped);   // a zero nobody is waiting on is noise
    for (uint8_t i = 0; i < kCalSlots; ++i) g_cal_request[i] = false;   // the same: nobody is waiting on it
    g_cal_temp_request = false;
    // The console's line and reply belong to the session that wrote them.
    portENTER_CRITICAL(&g_con_mux);
    g_con_pending = g_con_busy = g_con_too_long = false;
    rcon::wipe(g_con_line, sizeof g_con_line);
    g_con_line_len = 0;
    portEXIT_CRITICAL(&g_con_mux);
    g_con_reset = true;                      // loopTask drops a reply still going out
    g_notify_fail_count = 0;
    g_notify_fail_logged = false;
    LOG("BLE: app connected");
  }
  void onDisconnect(BLEServer *) override {
    crash::BleScope scope(crash::BP_OnDisconnect);
    g_connected = false;
    g_link_ms = millis();
    crash::connected(false);
    g_need_adv  = true;
    // The parked request dies with the session. ⚠️ NOT g_bulk_cancel = true:
    // it is consumed by pumpBulk, which does not run while disconnected, so it
    // would stay latched and abort the NEXT session's first transfer. pumpBulk
    // already drops an in-flight cursor on !g_connected.
    g_bulk_op = 0;
    LOG("BLE: app disconnected");
  }
};

/**
 * W1-024: the stack can refuse a notify (no client, CCCD not enabled, GATT
 * error) and the firmware never knew - a dropped telemetry push or bulk frame
 * was invisible except as a gap the app reported. Observability only: count
 * every non-success and LOG the first per connection, so a log that says
 * "notify refused" sits beside the app's "missing chunk N". No wire change.
 */
class NotifyStatusCallbacks : public BLECharacteristicCallbacks {
 public:
  explicit NotifyStatusCallbacks(const char *what) : what_(what) {}
  // ⚠️ NO crash SCOPE HERE, ON PURPOSE. BLECharacteristic::notify() calls this
  // synchronously on the task that called notify - loopTask for telemetry and
  // bulk, the host task for OTA status - so a BleScope here made loopTask a
  // second writer of the host task's crumb byte and the cross-core overlap the
  // two-byte split removed came back in a smaller window (host callback enter,
  // this enter on loopTask, host exit, this exit: blePhase stale until the next
  // reboot, and a later death names a callback that was not running). The
  // enclosing LoopNotifyScope or BleScope(BP_NotifyOta) already names the site,
  // and a counter increment cannot stall. BP_OnStatus (10) stays in the enum
  // and the name table so the wire and the app's copied tables are unchanged.
  void onStatus(BLECharacteristic *, Status s, uint32_t code) override {
    if (s == SUCCESS_NOTIFY || s == SUCCESS_INDICATE) return;
    ++g_notify_fail_count;
    if (g_notify_fail_logged) return;
    g_notify_fail_logged = true;
    LOG("BLE: !! notify refused on", what_, "- status", (int)s, "code", code,
        "(first this connection; later ones are counted, not logged)");
  }
 private:
  const char *what_;
};

class BulkCtrlCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *chr) override {
    crash::BleScope scope(crash::BP_BulkCtrlWrite);
    std::string v = chr->getValue();
    const uint8_t *p = reinterpret_cast<const uint8_t *>(v.data());
    uint8_t op = 0; uint32_t a0 = 0, a1 = 0;
    if (!parseBulkRequest(p, v.size(), &op, &a0, &a1)) return;
    // ⚠️ RESERVED, DISCARDED. The sender paces itself (delay(12) per frame);
    // the app stopped sending ACKs in build 38 and the End-frame gap check is
    // the integrity net. Flow control would be a contract change on both sides.
    if (op == BULK_ACK) return;
    // WARNING: A FLAG, NOT A reset() CALL. This runs on the BLE host task and
    // the cursor is owned by loopTask; touching it from here is exactly the
    // two-writers race the rest of this file is careful about. Abort must still
    // drop a transfer already in flight, not just a queued request - the cursor
    // is what the app is actually waiting on - so loopTask does it on the next
    // pump, which is at most one loop() pass away.
    if (op == BULK_ABORT) { g_bulk_op = 0; g_bulk_cancel = true; return; }
    // encodeBulkRequest is [op u8][u32...][crc16] with NO length byte, so the
    // first argument really is at p+1 - unlike CommandCallbacks, which has
    // one (parseBulkRequest, BleWire.h). Samples sends TWO: sinceEpoch and
    // untilEpoch. Only the first was ever captured, and the responder then
    // ignored that one too.
    g_bulk_a0 = a0;
    g_bulk_a1 = a1;
    g_bulk_op = op;                      // poll() picks it up
    // The moment a sync's work is ARMED - the clock the deaths are measured
    // against in the crash report (every sync starts with a bulk request).
    crash::bulkReq(op);
  }
};

class CommandCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *chr) override {
    crash::BleScope scope(crash::BP_CommandWrite);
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
        // ⚠️ THE PHONE'S EPOCH GOES THROUGH UNCHANGED. This computed
        // `epoch - millis()/1000` - the epoch at boot - and handed it to a
        // Store method named setEpochAtBoot, which gave it to the clock as NOW.
        // Every SetTime set the clock BACK by the board's uptime; cranks and log
        // rows were stamped hours into the past and some were inserted as
        // fabricated history (W2-020). Store::syncClock(nowEpoch) is the whole
        // fix: nothing is added or subtracted. And it is a REQUEST: the clock
        // module writes the NVS floor, which is not this task's to touch.
        if (arglen >= 4) {
          uint32_t epoch; memcpy(&epoch, arg, 4);
          g_time_epoch = epoch;         // value first...
          g_time_request = true;        // ...then the flag
          LOG("BLE: time sync requested, epoch", epoch);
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
        // Two rings on two tasks: the sampler clears its own on its next pass
        // (Sampler::clearCranks is itself a request), Store deletes both files
        // after waiting, bounded, for a crank in progress - and that wait is
        // a delay() loop, which is exactly what must not run here (W2-015).
        g_clear_cranks_request = true;
        LOG("BLE: clear cranks requested - queued for loop()");
        break;
      case CMD_SET_STREAM_RATE:
        if (arglen >= 2) { uint16_t ms; memcpy(&ms, arg, 2); BLE.setStreamRateMs(ms); }
        break;
      case CMD_OTA_BEGIN: {
        crash::BleScope otaScope(crash::BP_CmdOtaBegin);   // Update.begin erases on the host task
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
      case CMD_OTA_FINISH: {
        crash::BleScope otaScope(crash::BP_CmdOtaFinish);  // verify + arm + restart, on the host task
        // ⚠️ ota::finish() VERIFIES AND ARMS; IT DOES NOT REBOOT (W1-037). It
        // used to - so the notify below was unreachable and the app only ever
        // saw the link drop, indistinguishable from a failure at the last
        // chunk. Now the status notify goes out FIRST, carrying state Ready,
        // and THIS is the restart. delay(200) lets the notification leave the
        // radio; it holds the BLE host task, not loopTask, and the board is
        // about to reboot anyway - the one wait this callback is allowed.
        // finish() itself stays here by design: the image bytes arrive on
        // this task (OtaDataCallbacks), and the final Update.end(true) is the
        // tail of that same stream.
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
      }
      case CMD_SET_ACKED_SEQ:
        if (arglen >= 4) {
          uint32_t seq; memcpy(&seq, arg, 4);
          g_acked_val     = seq;        // monotonic in Store, so last-write-wins is right
          g_acked_request = true;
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
          g_durable_val     = seq;
          g_durable_request = true;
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
        queueZero(calpol::ZeroMode::Strict);
        LOG("BLE: zero current requested - queued for loop()");
        break;
      // 0.37.0: the same zero with the no-temperature refusal waived, and ONLY
      // that one - the offset band still refuses (calpol::ZeroMode::AllowNoTemp;
      // `zero force`'s band override has no BLE path). Queued for the same reasons.
      case CMD_ZERO_CURRENT_NO_TEMP:
        queueZero(calpol::ZeroMode::AllowNoTemp);
        LOG("BLE: zero current (no temperature needed) requested - queued for loop()");
        break;
      // 0.38.0: the bench override - band, 2 A ceiling and temperature ALL
      // waived, any reading stored (calpol::ZeroMode::BenchOverride), for a
      // board with no shunt installed. Developer Mode only, Chris's 2026-10-26
      // decision; NOT the retired 0x18 below, which stays refused. Queued for
      // the same reasons as ZeroCurrent.
      case CMD_ZERO_CURRENT_BENCH_OVERRIDE:
        queueZero(calpol::ZeroMode::BenchOverride);
        LOG("BLE: zero current BENCH OVERRIDE (nothing checked) requested - queued for loop()");
        break;

      // The console's `cal ...` (0.36.0), for the app's Developer Mode. Queued
      // like ZeroCurrent above, for the same reasons: NVS writes and ADC frames
      // belong to loopTask. calcmd::parse refuses a wrong argLen, a NaN/inf, or
      // a flag byte other than 0/1; the RANGE checks are Calib's and
      // AdcSense's own, shared with the console.
      // CalTemp 0x1C (0.39.0) shares the parse and the log lines - one call
      // site instead of two, ~300 B - but NOT
      // the slot arithmetic: `op - CMD_CAL_VOLTS` is out of range for it (0x18
      // between is retired for ever), so it is stored in its own slot first.
      case CMD_CAL_VOLTS:
      case CMD_CAL_SHUNT:
      case CMD_CAL_SELF:
      case CMD_CAL_ITC:
      case CMD_CAL_RESET:
      case CMD_CAL_TEMP: {
        calcmd::Request req;
        const calcmd::Parse pr = calcmd::parse(op, arg, arglen, &req);
        if (pr != calcmd::Parse::Ok) {
          LOG("BLE: calibration command", op, "refused -", calcmd::name(pr), "(argLen", arglen, ")");
          break;
        }
        if (op == CMD_CAL_TEMP) {
          g_cal_temp_value   = req.value;   // value first...
          g_cal_temp_request = true;        // ...then the flag
        } else {
          const uint8_t i = op - CMD_CAL_VOLTS;   // 0x13-0x17 only: CalTemp took the branch above
          g_cal_value[i]   = req.value;   // value first...
          g_cal_flag[i]    = req.flag;
          g_cal_request[i] = true;        // ...then the flag
        }
        LOG("BLE: calibration command", op, "requested - queued for loop()");
        break;
      }

      // ⚠️ REFUSED, ALWAYS. `zero force` is console-only (Console.cpp); the
      // draft opcode that reached it over BLE was removed before 0.36.0 merged.
      // A named refusal, not "unhandled", so an app built against the draft is
      // visible in the log for what it is. Nothing is queued.
      case CMD_RETIRED_ZERO_FORCE:
        LOG("BLE: zero force is console-only - opcode 0x18 refused, nothing done");
        break;

      // The remote console: COPIED, never run here - see the block at g_con_mux.
      // No refusal is decided here but the length (a line that cannot be
      // copied whole is never cut); rcon::check runs on loopTask.
      case CMD_CONSOLE_LINE: {
        portENTER_CRITICAL(&g_con_mux);
        if (g_con_pending) {
          g_con_busy = true;
        } else if (arglen > rcon::kMaxLine) {
          g_con_too_long = true;
        } else {
          memcpy(g_con_line, arg, arglen);
          g_con_line_len = arglen;
          g_con_pending  = true;
        }
        portEXIT_CRITICAL(&g_con_mux);
        LOG("BLE: console line,", arglen, "bytes - queued for loop()");   // never the bytes
        break;
      }

      // ⚠️ DECLARED, LOGGED, NOT IMPLEMENTED - AND NOT "UNHANDLED". The opcode is
      // in the contract and the simulator answers it (it reboots), so the next
      // screen that adds the button would have worked against the simulator
      // and been logged as an unknown byte here. A named refusal is the
      // honest answer until the product decides what a factory reset erases
      // (socstore::clear() also wipes the reboot counter the app keys sync
      // on). Recorded in the app repo's OPEN_WORK.md; lead amendment A09.
      case CMD_FACTORY_RESET:
        LOG("BLE: factory reset is not implemented on this firmware - ignored");
        break;

      // 0.48.0: the sleep cycle. Queued by SleepAuto, applied by loopTask: the
      // settings are an NVS write, and a sleep ends this very task.
      case CMD_SET_SLEEP_CONFIG:
        if (SleepAuto.queueConfig(arg, arglen)) LOG("BLE: sleep settings received - queued for loop()");
        else LOG("BLE: SetSleepConfig refused - 7 bytes, each field in range (docs/APP_SLEEP_INTEGRATION.md)");
        break;
      case CMD_SLEEP_NOW:
        SleepAuto.queueNow();
        LOG("BLE: sleep now requested - queued for loop()");
        break;

      case CMD_REBOOT:
        // Performed by loopTask on its next pass, after the pending block has
        // been serviced - a SetTime written in the same breath is not lost.
        LOG("BLE: reboot requested - queued for loop()");
        g_reboot_request = true;
        break;
#if BB_WIFI
      // ⚠️ COPIED AND QUEUED, NEVER APPLIED HERE (0.35.0). Each wifi::queue*
      // copies under a spinlock and returns; loopTask writes NVS and starts
      // radio work on its next poll. The same rule as every other command on
      // this task: no flash work and nothing that waits on the Bluedroid task.
      // ⚠️ AND NOTHING SECRET IS LOGGED: not the password, not the token.
      case CMD_START_WIFI_PROV:
        wifi::queueScan();
        LOG("BLE: WiFi scan requested - queued for loop()");
        break;
      case CMD_SET_WIFI:
        if (wifi::queueCredentials(arg, arglen)) LOG("BLE: WiFi network received - queued for loop()");
        else LOG("BLE: SetWifi refused - SSID 1-32 bytes, password empty/8-63 printable/64 hex, no trailing bytes");
        break;
      case CMD_FORGET_WIFI:
        wifi::queueForget();
        LOG("BLE: forget WiFi requested - queued for loop()");
        break;
      case CMD_SET_UPLINK_TOKEN:
        if (wifi::queueToken(arg, arglen)) LOG("BLE: uplink token received - queued for loop()");
        else LOG("BLE: SetUplinkToken refused - it must be 32 bytes, not all zero; got", arglen);
        break;
      case CMD_WIFI_TEST_NOW:
        wifi::queueTest();
        LOG("BLE: WiFi test requested - queued for loop()");
        break;
#endif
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
static void notifyOtaStatus() {
  if (!g_ota_status) return;
  const ota::Status &st = ota::status();
  OtaStatusInputs in = {};
  in.state    = static_cast<uint8_t>(st.state);
  in.received = st.received;
  in.total    = st.total;
  in.errLen   = static_cast<uint8_t>(strnlen(st.error, sizeof(st.error)));
  uint8_t b[SIZE_OTA_STATUS];
  packOtaStatus(in, b);
  g_ota_status->setValue(b, SIZE_OTA_STATUS);
  if (g_connected) {
    crash::BleScope scope(crash::BP_NotifyOta);   // nests inside the command/data callback's scope
    g_ota_status->notify();
  }
}

class OtaDataCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    crash::BleScope scope(crash::BP_OtaDataWrite);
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
  // ⚠️ A SNAPSHOT, NOT THE LIVE STRUCT. The loop task writes RawState in blocks
  // whose fields are only meaningful together (parkRestAs / parkRestSeconds
  // are divided); a read landing between two stores paired one park's
  // amp-seconds with the next park's seconds and the app stored it as raw
  // truth (W2-016). snapshotRaw copies only when the seqlock was even before
  // and unchanged after; three tries, then the previous frame stands rather
  // than a mixture of two generations - the phone re-reads next sync.
  live::RawState snap;
  if (!live::snapshotRaw(&snap)) return;
  uint8_t b[SIZE_RAW_STATE];
  packRawState(snap, b);
  g_raw_state->setValue(b, SIZE_RAW_STATE);
}

/**
 * ⚠️ REPACK ON EVERY READ. setValue() caches; without this the phone gets
 * whatever the accumulators were when the service was created at boot, which
 * for a board that has been awake for a week is a snapshot of nothing. The
 * cost is ~80 bytes of packing on a characteristic read once per sync.
 */
class RawStateCallbacks : public BLECharacteristicCallbacks {
  void onRead(BLECharacteristic *) override {
    crash::BleScope scope(crash::BP_RawStateRead);
    publishRawState();
  }
};

/**
 * Status: version, no WiFi, the reset reason, uptime and free heap.
 *
 * WARNING: THE RESET REASON IS THE ONLY THING THAT NAMES THE CAUSE of a
 * reboot, and it costs no wire bytes - bytes 28-29 were a u16 the firmware had
 * always written as 0 (BleWire.h packStatus). It was captured at boot (main.cpp)
 * and thrown away to a serial console nobody is sitting in front of, in a car.
 */
static void publishStatus() {
  if (!g_status) return;
  StatusInputs in = {};
  in.resetReason = (uint16_t)esp_reset_reason();
  in.uptimeMs    = millis();
  in.freeHeap    = (uint32_t)esp_get_free_heap_size();
  uint8_t b[SIZE_STATUS];
  packStatus(in, b);
  g_status->setValue(b, SIZE_STATUS);
}

/** loopTask (and begin()): what CHR_DIAG says, refreshed with CHR_SLEEP. */
static void publishDiag() {
  if (!g_diag) return;
  uint8_t b[SIZE_DIAG];
  diagstore::pack(b);
  g_diag->setValue(b, SIZE_DIAG);
}

/** loopTask (and begin()): what CHR_SLEEP says, refreshed about once a second. */
static void publishSleep() {
  if (!g_sleep) return;
  uint8_t b[SIZE_SLEEP_STATE];
  SleepAuto.pack(b);
  g_sleep->setValue(b, SIZE_SLEEP_STATE);
}

bool Ble::bulkActive() const { return g_xfer.phase != BulkXfer::Phase::Idle; }

#if BB_WIFI
/* ---------------------------------------------------------------------- *
 * WiFi, 0.35.0 - wifi16 builds only (docs/PLAN_WIFI_UPLINK.md).
 *
 * ⚠️ REPACK ON EVERY READ, like RawState: setValue() caches, and CHR_WIFI's
 * state moves while nobody is notified (ages, the scan). WifiLink keeps the
 * published copy under its own spinlock, so packing here never races loopTask.
 * ---------------------------------------------------------------------- */
class WifiReadCallbacks : public BLECharacteristicCallbacks {
 public:
  explicit WifiReadCallbacks(bool scan) : scan_(scan) {}
  void onRead(BLECharacteristic *chr) override {
    crash::BleScope scope(crash::BP_WifiRead);
    if (scan_) {
      uint8_t b[SIZE_WIFI_SCAN];
      wifi::packScan(b);
      chr->setValue(b, SIZE_WIFI_SCAN);
    } else {
      uint8_t b[SIZE_WIFI_LINK];
      wifi::packLink(b);
      chr->setValue(b, SIZE_WIFI_LINK);
    }
  }
 private:
  bool scan_;
};

/**
 * The three frames the uplink posts. ⚠️ THE TELEMETRY PACKING MIRRORS
 * notifyTelemetry ON PURPOSE AND CALLS THE SAME PURE HELPERS (telemetryFlags,
 * packTelemetry, cachedCelsius) - only the volts/amps source differs: with no
 * phone connected nobody drains Sampler::intervalMean, so WifiLink keeps a
 * one-second mean and passes it in. notifyTelemetry itself is untouched.
 */
bool Ble::uplinkFrames(UplinkFrames *out, float idleVolts, float idleAmps) const {
  if (!out) return false;
  live::RawState snap;
  if (!live::snapshotRaw(&snap)) return false;
  packRawState(snap, out->raw);
  out->reboots = snap.reboots;

  const bool fromPhone = g_connected && g_telemetry && g_telemetry->getLength() == SIZE_TELEMETRY;
  if (fromPhone) {
    memcpy(out->tel, g_telemetry->getData(), SIZE_TELEMETRY);   // loopTask wrote it; loopTask reads it
  } else {
    const Aggregates a = Sampler.snapshot();
    const float mv = isfinite(idleVolts) ? idleVolts : a.volts;
    const float ma = isfinite(idleAmps)  ? idleAmps  : a.amps;
    const live::Estimates& est = live::get();
    TelemetryInputs in = {};
    in.flags      = telemetryFlags(est.carState, mv, a.cranking,
                                   isfinite(est.socPct), isfinite(est.sohPct),
                                   clk::secondsSinceSync() != UINT32_MAX,
                                   BLE.commissioned());
    in.uptimeMs   = millis();
    in.volts      = mv;
    in.amps       = ma;
    in.tempC      = TempSense.cachedCelsius();
    in.socPct     = est.socPct;
    in.sohPct     = est.sohPct;
    in.netAs      = a.net_as;
    in.crankCount = Sampler.crankCount();
    packTelemetry(in, out->tel);
  }

  StatusInputs st = {};
  st.resetReason = (uint16_t)esp_reset_reason();
  st.uptimeMs    = millis();
  st.freeHeap    = (uint32_t)esp_get_free_heap_size();
  packStatus(st, out->st);
  return true;
}
#endif

uint16_t Ble::ratedCca()  const { return g_comm.rated_cca; }
uint16_t Ble::ratedAh()   const { return g_comm.rated_ah; }
uint32_t Ble::installedAt() const { return g_comm.installed_at; }
uint8_t  Ble::chemistry() const { return g_comm.chemistry; }
bool     Ble::commissioned() const { return g_comm.rated_cca > 0; }

/**
 * The GAP events that say what the controller really did with a start or a
 * stop. Chained after BLEDevice's own handler (setCustomGapHandler), on the
 * Bluedroid BTC task: it only records, under the spinlock, and returns.
 */
static void onGap(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
  uint8_t kind = 0;
  if (event == ESP_GAP_BLE_ADV_START_COMPLETE_EVT)
    kind = (param && param->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS) ? 1 : 2;
  else if (event == ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT)
    kind = 3;
  if (!kind) return;
  const uint32_t now = millis();
  portENTER_CRITICAL(&g_adv_mux);
  g_adv_ev_kind = kind;
  ++g_adv_ev_seq;
  if (kind == 1) g_adv_on_ms = now;
  portEXIT_CRITICAL(&g_adv_mux);
}

// ---- 0.48.0, the sleep cycle: what the scan response says ------------------------
static void applyScanResponse(const char *name) {
  if (!g_adv_ready || (g_sleep_mfr_n == 0 && !g_scan_rsp_custom)) return;
  BLEAdvertisementData d;
  d.setName(name);                         // the app's fallback scan filter reads it
  if (g_sleep_mfr_n) d.setManufacturerData(std::string((const char *)g_sleep_mfr, g_sleep_mfr_n));
  BLEDevice::getAdvertising()->setScanResponseData(d);
  g_scan_rsp_custom = true;
}

void Ble::setSleepAdvert(bool window, const uint8_t *mfr, size_t n) {
  g_sleep_window = window;
  g_sleep_stale  = true;   // called on every change of state or settings
  if (n > sizeof g_sleep_mfr || mfr == nullptr) n = 0;
  if (n == g_sleep_mfr_n && (n == 0 || memcmp(mfr, g_sleep_mfr, n) == 0)) return;
  if (n) memcpy(g_sleep_mfr, mfr, n);
  g_sleep_mfr_n = n;
  applyScanResponse(name_);
}
uint32_t Ble::advertisingForMs() const {
  if (!g_adv.running()) return 0;
  portENTER_CRITICAL(&g_adv_mux);
  const uint32_t on = g_adv_on_ms;
  portEXIT_CRITICAL(&g_adv_mux);
  return millis() - on;
}
bool Ble::linkedThisBoot() const { return g_linked; }
bool Ble::lastCall() {
  BLEDevice::getAdvertising()->stop();
  g_need_adv = true;
  for (uint8_t i = 0; i < 6 && !g_connected; ++i) delay(10);
  return g_connected;
}

/**
 * Once, from begin(): what the advertisement says. Restarts go through
 * applyAdvertisingRate() and never come back here.
 *
 * ⚠️ addServiceUUID APPENDS, IT DOES NOT SET. Before 0.47.0 this ran after
 * EVERY disconnect, so the UUID list grew by 16 bytes per session: from the
 * second session the advertisement (31 bytes) could no longer hold the list,
 * and every start() allocated 16 x sessions bytes. What Bluedroid did with the
 * oversized list was never observed; the app's name-prefix fallback would
 * have hidden a missing UUID. Once is the fix.
 */
void Ble::startAdvertising() {
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  // ⚠️ THE SERVICE UUID MUST BE IN THE ADVERTISEMENT. bleTransport.ts calls
  // startDeviceScan([GATT.SERVICE], ...) - a scan filtered on this exact UUID.
  // Without it the app never sees the board, however healthy it is.
  adv->addServiceUUID(SVC_UUID);
  adv->setScanResponse(true);
  adv->setMinPreferred(0x06);
  adv->setMaxPreferred(0x12);
  BLEDevice::setCustomGapHandler(onGap);
  g_adv_ready = true;
  applyScanResponse(name_);
  applyAdvertisingRate();
}

void Ble::setParkPolicy(uint8_t tier, bool watch) {
  g_park_tier  = tier <= (uint8_t)park::Tier::Silent ? (park::Tier)tier : park::Tier::Awake;
  g_park_watch = watch;
}

bool Ble::advertisingOff() const { return g_adv.applied().off() && !g_connected; }
bool Ble::advertiserFaulted() const { return g_adv.everFailed(); }
void Ble::clearAdvertiserFault() { g_adv.clearEverFailed(); }

uint32_t Ble::secondsSinceLink() const { return (millis() - g_link_ms) / 1000u; }

park::Adv Ble::currentAdv() const {
  if (g_sleep_window) return park::advFast();   // up for seconds: be found in them (0.48.0)
  return park::advFor((car::State)live::get().carState, g_park_tier, g_park_watch);
}

/**
 * Advertise fast when the phone is plausibly nearby, slowly when it is not -
 * and, in park sleep's Silent tier ONLY (0.47.0, src/ParkSleep.h), not at all
 * outside the 30 s beacon every 30 min.
 *
 * ⚠️ SLOWLY, AND OFF ONLY WHILE THE CLASSIFIER CAN STILL TURN IT BACK ON.
 * Turning advertising off is the obvious saving and on its own it is a trap:
 * this board has no second radio, no button routed to a GPIO and no other wake
 * path, so a board that stops advertising cannot be asked to start again. It
 * would be unreachable until the next power cycle - on a device bolted to a
 * battery terminal. Park sleep's Silent tier stops it anyway, on Chris's
 * request (2026-12-28), and it is safe ONLY because the wake path is the
 * car::Classifier, which keeps running on every continuous ADC conversion in
 * every tier: no MCU sleep, no ADC duty in Silent (park::duty), and Silent is
 * refused outright while the ADC is not measuring. A door-open load, a key, a
 * crank, a charge, a fault or a falling SOC calls this function in the same
 * loop pass and advertising restarts. That is the whole argument; anything that
 * stops the classifier seeing conversions while advertising is off breaks it.
 * The failsafes behind it (beacon, 14-day cap, advertiser-fault latch, reboot)
 * are listed in ParkSleep.h.
 *
 * ⚠️ AND THE SAVING IS REAL, WHICH IS WHY IT IS WORTH THE COMPLEXITY. An ESP32
 * advertising on three channels burns roughly 130 mA for ~1.5 ms per event:
 *   100 ms interval -> ~4.5% duty -> about 7 mA
 *   2000 ms         -> ~0.2% duty -> about 1.1 mA
 * Against a 13 mA parked budget, fast advertising alone costs about as much as
 * the entire ADC. A car that sits for a week is not being looked at, and 2 s
 * costs a few seconds of connect latency when somebody finally walks up to it.
 * (Those two lines do not agree with each other - 130 mA x 1.5 ms every 2 s is
 * 0.1 mA, not 1.1 - so docs/PLAN_PARK_SLEEP.md quotes a range, not a number.)
 *
 * ⚠️ THE INTERVAL ONLY TAKES EFFECT WHEN ADVERTISING (RE)STARTS, AND start()
 * REPORTS NOTHING. Arduino's setMinInterval/setMaxInterval write a struct that
 * BLEAdvertising::start() reads; before 0.47.0 this function only wrote the
 * struct, so a state edge changed nothing until the next disconnect - a board
 * whose phone dropped mid-drive advertised at 100-150 ms for the rest of the
 * park. And start() returns void: the outcome arrives later as a GAP event.
 * So the decision is park::AdvGate's (pure, tested through every interleaving
 * with connects, failures and timeouts), fed the GAP events by onGap(), and
 * this runs on EVERY loop pass (Ble::poll) as well as on each state edge.
 *
 * The intervals are in 0.625 ms units, which is the BLE spec's own unit and the
 * reason these numbers look arbitrary. The table is park::advFor.
 */
void Ble::applyAdvertisingRate() {
  const uint32_t now = millis();
  // What the controller did since the last pass. Only the newest event counts.
  uint32_t seq; uint8_t kind;
  portENTER_CRITICAL(&g_adv_mux);
  seq = g_adv_ev_seq; kind = g_adv_ev_kind;
  portEXIT_CRITICAL(&g_adv_mux);
  if (seq != g_adv_ev_seen) {
    g_adv_ev_seen = seq;
    const uint8_t failsBefore = g_adv.failStreak();
    if (kind == 1)      g_adv.onStartComplete(true, now);
    else if (kind == 2) g_adv.onStartComplete(false, now);
    else                g_adv.onStopped();
    if (kind == 2 && failsBefore == 0) LOG("BLE: advertising start FAILED - retrying (the controller refused it)");
    if (kind == 1 && failsBefore > 0)  LOG("BLE: advertising recovered after", failsBefore, "failed starts");
  }
  if (g_need_adv) { g_need_adv = false; g_adv.onDisconnect(now); }

  const park::Adv want = currentAdv();
  const bool wasOff = g_adv.applied().off();
  const uint8_t act = g_adv.step(want, g_connected, now);
  if (!act) return;
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  if (act & park::AdvGate::kStop) adv->stop();
  if (act & park::AdvGate::kStart) {
    adv->setMinInterval(want.minU);
    adv->setMaxInterval(want.maxU);
    adv->start();
    if (wasOff && !want.off()) LOG("BLE: advertising again");
  } else if (want.off() && !wasOff) {
    LOG("BLE: advertising OFF (park silent) - the ADC/classifier keeps running and wakes it");
  }
}

void Ble::formatName(char *out, size_t n) {
  // ⚠️ THE NAME MUST START WITH "BBUD-". It is the app's fallback scan filter
  // (ADV_NAME_PREFIX) for when iOS serves a cached advertisement with the
  // service UUID missing - which iOS does, aggressively.
  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_BT);
  snprintf(out, n, "BBUD-%02X%02X", mac[4], mac[5]);
}

void Ble::begin() {
  formatName(name_, sizeof(name_));
  // The same BT MAC, kept for DeviceInfo's deviceId bytes below.
  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_BT);

#if BB_WIFI
  // ⚠️ THE CONTROLLER IN BLE-ONLY MODE, CLASSIC BLUETOOTH'S MEMORY RELEASED
  // (wifi16 builds, 0.35.0). Arduino's btStart() brings the controller up in
  // BTDM (dual) mode and never releases the BR/EDR controller's reserved
  // DRAM, which this board has never used. WiFi plus one TLS session is the
  // tightest heap this firmware has ever asked for (WifiPolicy.h kMinFreeHeap),
  // so on the build that needs it the controller is started here, BLE-only,
  // the way ESP-IDF's own GATT-server example does; btStart() inside
  // BLEDevice::init then finds it ENABLED and returns. The heap it gives back
  // is printed below, so the first boot measures it.
  {
    const uint32_t before = (uint32_t)esp_get_free_heap_size();
    bool bleOnly = false;
    if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_IDLE
        && esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT) == ESP_OK) {
      esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
      cfg.mode = ESP_BT_MODE_BLE;
      bleOnly = esp_bt_controller_init(&cfg) == ESP_OK && esp_bt_controller_enable(ESP_BT_MODE_BLE) == ESP_OK;
    }
    LOG.field("controller", bleOnly ? "BLE only - classic BT memory released" : "BLE-only start FAILED (dual mode)",
              "| heap", before, "->", (uint32_t)esp_get_free_heap_size(), "B before the host starts");
  }
#endif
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
  g_telemetry->setCallbacks(new NotifyStatusCallbacks("telemetry"));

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
  g_bulk->setCallbacks(new NotifyStatusCallbacks("bulk data"));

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
  g_ota_status->setCallbacks(new NotifyStatusCallbacks("OTA status"));

  g_raw_state = svc->createCharacteristic(
      CHR_RAW_STATE, BLECharacteristic::PROPERTY_READ);
  g_raw_state->setCallbacks(new RawStateCallbacks());
  publishRawState();

#if BB_WIFI
  // Declared LAST, after the OTA pair and RawState, so that a handle budget
  // ever running short loses the WiFi characteristics - which read to the app
  // as "this firmware has no WiFi", the safe answer - rather than OTA. 12
  // characteristics and 5 descriptors are 12*2 + 5 + 1 = 30 handles of 48.
  g_wifi = svc->createCharacteristic(
      CHR_WIFI, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  g_wifi->addDescriptor(new BLE2902());
  g_wifi->setCallbacks(new WifiReadCallbacks(false));
  {
    uint8_t b[SIZE_WIFI_LINK];
    wifi::packLink(b);
    g_wifi->setValue(b, SIZE_WIFI_LINK);
  }
  g_wifi_scan = svc->createCharacteristic(CHR_WIFI_SCAN, BLECharacteristic::PROPERTY_READ);
  g_wifi_scan->setCallbacks(new WifiReadCallbacks(true));
  {
    uint8_t b[SIZE_WIFI_SCAN];
    wifi::packScan(b);
    g_wifi_scan->setValue(b, SIZE_WIFI_SCAN);
  }
#endif

  // 0.36.0: the remote console's reply. Declared LAST of all, so a handle
  // budget running short loses the Developer Mode terminal, not OTA or WiFi.
  // 13 characteristics and 6 descriptors are 13*2 + 6 + 1 = 33 handles of 48.
  g_console_out = svc->createCharacteristic(CHR_CONSOLE_OUT, BLECharacteristic::PROPERTY_NOTIFY);
  g_console_out->addDescriptor(new BLE2902());
  g_console_out->setCallbacks(new NotifyStatusCallbacks("console out"));

  // 0.48.0: the sleep cycle's state. Now the last, so a handle budget running
  // short loses it first. 14 characteristics and 6 descriptors are 35 handles of 48.
  // No callback: poll() refreshes the value, so a read runs nothing of ours.
  g_sleep = svc->createCharacteristic(CHR_SLEEP, BLECharacteristic::PROPERTY_READ);
  publishSleep();
  // 0.50.0: the starter, engine and charging diagnostics. 16 characteristics now:
  // 32 handles, their descriptors and the service fit the 48 asked for above.
  g_diag = svc->createCharacteristic(CHR_DIAG, BLECharacteristic::PROPERTY_READ);
  publishDiag();

  // ---- DeviceInfo, static for the life of a boot (codec.ts offsets) --------
  {
    DeviceInfoInputs in = {};
    // ⚠️ FROM Version.h, NOT LITERALS. These were three hardcoded bytes that
    // nobody ever incremented, so every build since the first reported 0.3.0
    // and the app dutifully showed it - asserting that two different binaries
    // were the same one.
    in.fwMajor = fwver::kMajor; in.fwMinor = fwver::kMinor; in.fwPatch = fwver::kPatch;
    // Byte 5: which module is actually plugged in (4/8/16 MB) - see BleWire.h.
    in.flashMb = (uint8_t)(ESP.getFlashChipSize() / (1024u * 1024u));
    memcpy(in.mac, mac, 6);                // deviceId, 6 bytes
    in.sampleRateHz  = 3906;
    in.crankCapacity = kCrankCapacity;
    // Bytes 16-29: why the board last reset - the task the watchdog found
    // starved, the phases, the core-dump PC, the time since the connect and
    // the bulk request. Taken by crash::bootReport() in setup() BEFORE this
    // runs; static for the boot, like the rest of the packet (CrashReport.h).
    crash::packDeathReport(in.death, crash::report());
    uint8_t b[SIZE_DEVICE_INFO];
    packDeviceInfo(in, b);
    svc->getCharacteristic(CHR_DEVICE_INFO)->setValue(b, SIZE_DEVICE_INFO);
  }

  // ---- Config. Reports the real shunt so the app is not guessing, and the
  // commissioning fields the app itself set. ------------------------------
  loadCommissioning();
  publishConfig();

  // ---- Status. Declared but never populated in the first build, and an
  // empty read throws "Empty read from ..." in bleTransport.readChar(). ------
  publishStatus();

  svc->start();
  startAdvertising();
  Fault.set(FaultId::Ble, false);
  LOG.field("advertising", name_, "on service b0a70001-...");
  LOG.field("", "(the app finds the board by that UUID, or by the BBUD- name prefix)");
}

void Ble::notifyTelemetry() {
  if (!g_telemetry) return;

  const Aggregates a = Sampler.snapshot();
  // ⚠️ The MEAN since the last push, not a.volts/a.amps - those are the single
  // most recent conversion and carry the ADC's whole 35 mA peak-to-peak noise
  // through a 100 uOhm shunt. See Sampler::intervalMean.
  float mv = a.volts, ma = a.amps; uint32_t mn = 0;
  Sampler.intervalMean(&mv, &ma, &mn);
  // The one published value (0.34.0): poll()'s median - no bus traffic, and the
  // same number the log row and the crank record carry.
  const float t = TempSense.cachedCelsius();

  // ⚠️ THE FLAGS COME FROM THE CAR CLASSIFIER, NOT FROM `volts > 13.2`. Both
  // ENGINE_RUNNING and CHARGING used to be derived from that one threshold, so
  // they were always set together and the wire could never say "running, not
  // charging" - a dead alternator at 12.3 V and -35 A was flagged AT_REST and
  // the app blamed the current sensor (W2-080). wire::telemetryFlags maps
  // car::State (pollEstimators writes it every pass) through
  // car::telemetryFlags, keeps the voltage fallback ONLY for Unknown (the
  // first seconds after boot), ORs in the Sampler's live crank bit so the wire
  // is identical to 0.27 during a crank, and never sets AT_REST while cranking.
  // The table is pinned on the host (wire_vectors, carstate_vectors).
  //
  // SOC_VALID / SOH_VALID are the app's permission to show a number at all, so
  // they follow the estimate rather than being set optimistically: NaN is the
  // normal state of a freshly powered board. TIME_SYNCED is "a phone synced
  // THIS boot", not clk::synced(), which is true after an NVS floor restore
  // with no sync (B04). From 0.50.0 the wake from a deep sleep keeps the sync
  // it went to sleep with (ClockMath.h, SyncCarry): the RTC counted through it,
  // so the bit then means "set by a phone, and running without a break since".
  // CONFIG_VALID: the battery has been commissioned
  // (FW-13) - the bit existed in the contract and was never set.
  const live::Estimates& est = live::get();
  const uint8_t flags = telemetryFlags(est.carState, mv, a.cranking,
                                       isfinite(est.socPct), isfinite(est.sohPct),
                                       clk::secondsSinceSync() != UINT32_MAX,
                                       BLE.commissioned());

  // The sentinels (INT32_MIN volts/amps, INT16_MIN temperature) and the
  // units are packTelemetry's; see BleWire.h for why a missing sensor is not 0.
  TelemetryInputs in = {};
  in.flags      = flags;
  in.uptimeMs   = millis();
  in.volts      = mv;
  in.amps       = ma;
  in.tempC      = t;
  in.socPct     = est.socPct;
  in.sohPct     = est.sohPct;
  in.netAs      = a.net_as;
  in.crankCount = Sampler.crankCount();
  uint8_t b[SIZE_TELEMETRY];
  packTelemetry(in, b);

  g_telemetry->setValue(b, SIZE_TELEMETRY);
  if (g_connected) {
    // ⚠️ loopTask INSIDE notify(). esp_ble_gatts_send_indicate posts to the BTC
    // queue with an infinite timeout; if the host task is stalled the post
    // blocks loopTask and the watchdog fires on it. The crumb names this site.
    crash::LoopNotifyScope scope(crash::BP_NotifyTelemetry);
    g_telemetry->notify();
  }
}

// One bulk frame out. Layout from codec.ts encodeBulkFrame:
//   [type u8][xferId u16][chunk u16][total u16][len u8][payload][crc16 u16]
static void sendBulkFrame(uint8_t type, uint16_t chunk, uint16_t total,
                          const uint8_t *payload, uint8_t len) {
  if (!g_bulk || !g_connected) return;
  uint8_t f[SIZE_BULK_FRAME_MAX];
  const size_t n = packBulkFrame(type, g_xfer_id, chunk, total, payload, len, f);
  g_bulk->setValue(f, n);
  {
    crash::LoopNotifyScope scope(crash::BP_NotifyBulk);   // the notify, not the pacing delay below
    g_bulk->notify();
  }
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
  g_xfer.kind    = BulkXfer::Kind::Flat;
  g_xfer.data    = data;
  g_xfer.len     = n;
  g_xfer.chunks  = chunksFor(n);
  g_xfer.chunk   = 0;
  g_xfer.phase   = BulkXfer::Phase::Header;
}

/** Refuse a request: one FRAME_ERROR with a BULK_ERR_* code, on a fresh xferId. */
static void sendBulkError(uint8_t code) {
  ++g_xfer_id;
  sendBulkFrame(FRAME_ERROR, 0, 0, &code, 1);
  crash::bulkReq(0);   // the request is answered; nothing is in flight
}

/**
 * readLogFrom() returned 0 at `row`. Was that the end of the log, or has a
 * row at or past `row` been overwritten since the latch (W1-004)?
 *
 * ⚠️ REFUSE, DO NOT RE-DERIVE. A row the cursor has not yet consumed has been
 * overwritten, so "row k" now means a different row: continuing would serve a
 * newer row under an old index with every CRC valid. Overwrites BEHIND the
 * cursor no longer reach here (store::logRowsIntactFrom). The app retries once from a fresh
 * latch (bleTransport.ts). Sent on the CURRENT xferId so the app ties the
 * error to the transfer it is assembling, then the transfer ends.
 */
/** A 64-row read, or fewer when fewer latched rows remain (0.30.1). */
static inline size_t batchUpTo(uint32_t remaining) { return remaining < 64u ? (size_t)remaining : 64u; }

static bool logStillAt(uint32_t row) {
  if (row >= g_xfer.rows_total) return true;           // simply the end
  LOG("BLE: bulk samples - the log ring moved under the transfer at row", row,
      "of", g_xfer.rows_total, "- refused, the app retries from a fresh latch");
  const uint8_t code = BULK_ERR_LOG_MOVED;
  sendBulkFrame(FRAME_ERROR, 0, 0, &code, 1);
  endTransfer();
  return false;
}

/**
 * Entry `i` (newest first) of whichever ring the listing is walking.
 *
 * In summary mode a record whose waveform has since left the twelve slots has
 * kCflagWaveformStored CLEARED on the way out: the app uses that bit to decide
 * whether to ask for the trace, and asking for one the device no longer holds
 * costs a round trip and a "recorded before the app connected" message about
 * a cause it never observed. Presence is judged against the seqs latched at
 * arm; a crank DURING the listing is caught by metaRingStillAt().
 */
static bool loadListEntry(uint16_t i, CrankMeta *m) {
  BulkXfer &x = g_xfer;
  if (x.from_summary) {
    if (!Store.loadMeta(i, m)) return false;        // refused: torn or erased summary
    bool present = false;
    for (uint8_t k = 0; k < x.n_wave; ++k) if (x.wave_seqs[k] == m->seq) { present = true; break; }
    if (!present) m->flags &= (uint16_t)~kCflagWaveformStored;
    return true;
  }
  if (x.n_order) return Store.loadCrankMetaBySlot(x.order[i], m);   // the waveform ring, by slot
  const CrankMeta *r = Sampler.crank((uint8_t)i);                    // nothing mounted: the RAM ring
  if (!r) return false;
  *m = *r;
  return true;
}

/**
 * Has a crank been appended since the listing was armed? loadMeta(i) is
 * newest-first, so one append shifts every index by one: the walk would serve
 * one summary twice and announce a chunk count the Send phase cannot meet.
 * Same rule as the log ring (W1-004): refuse with FRAME_ERROR 4 and the app
 * retries once from a fresh latch. One 96-byte read per pass.
 */
static bool metaRingStillAt() {
  BulkXfer &x = g_xfer;
  if (x.kind != BulkXfer::Kind::Metas || !x.from_summary || !x.newest_seq) return true;
  CrankMeta m;
  if (Store.loadMeta(0, &m) && m.seq == x.newest_seq) return true;
  LOG("BLE: bulk ListCranks - a crank was recorded during the listing - refused, the app retries");
  const uint8_t code = BULK_ERR_LOG_MOVED;
  sendBulkFrame(FRAME_ERROR, 0, 0, &code, 1);
  endTransfer();
  return false;
}

/**
 * Send phase, Metas: pack qualifying summaries into the stage until it is a
 * frame short of full or the ring is walked. Returns false when this pass's
 * read budget is spent - the caller yields to loop() and continues next pass.
 */
static bool appendMetas() {
  BulkXfer &x = g_xfer;
  while (x.idx < x.n_entries && x.st.room() >= SIZE_CRANK_RECORD) {
    if (x.reads_this_pass >= kMetasPerPass) return false;
    ++x.reads_this_pass;
    const uint16_t i = (uint16_t)(x.n_entries - 1 - x.idx);   // oldest first
    ++x.idx;
    CrankMeta m;
    if (!loadListEntry(i, &m)) continue;
    if (m.seq <= x.since) continue;                 // the app already has this one
    uint8_t rec[SIZE_CRANK_RECORD];
    packCrank(m, rec);
    x.st.appendBytes(rec, sizeof rec);              // room checked above
  }
  return true;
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
    endTransfer();
    return false;
  }
  if (g_xfer.phase == BulkXfer::Phase::Idle) return false;
  // A disconnect mid-transfer: drop the cursor rather than notifying into a
  // closed link for the rest of the log - and let go of the scratch.
  if (!g_connected) { endTransfer(); return false; }
  g_xfer.reads_this_pass = 0;
  if (!metaRingStillAt()) return false;

  const uint32_t started = millis();
  // Unsigned subtraction, so the 49.7-day millis() wrap needs no special case.
  const auto spent = [&]() { return (uint32_t)(millis() - started) >= kBulkBudgetMs; };

  while (!spent()) {
    switch (g_xfer.phase) {

      case BulkXfer::Phase::Probe: {
        // Count what falls inside the window before announcing the chunk total:
        // the app sizes its progress and its end-of-transfer check on it.
        if (g_xfer.kind == BulkXfer::Kind::Metas) {
          if (g_xfer.idx >= g_xfer.n_entries) {
            g_xfer.chunks = chunksFor((size_t)g_xfer.in_window * SIZE_CRANK_RECORD);
            // From the first in-window entry, not 0: see BulkXfer::first_in_window.
            // seq only increases oldest -> newest in this ring (seeded from the
            // highest seq on flash, never dropping below the clear floor - see
            // Sampler.cpp), so every entry the Probe counted sits at or past it -
            // the ListCranks twin of Samples' first_in_window. Without this, Send
            // re-walked every entry from 0 only to discard everything <= since,
            // a second full ring walk with no BLE frames going out, silent long
            // enough past ~100 summaries to trip the app's inter-frame timeout.
            // metaRingStillAt() is a separate guard - it catches a crank landing
            // mid-listing, not ordering.
            g_xfer.idx    = g_xfer.in_window ? (uint16_t)g_xfer.first_in_window : g_xfer.n_entries;
            g_xfer.chunk  = 0;
            g_xfer.phase  = BulkXfer::Phase::Header;
            LOG("BLE: bulk ListCranks ->", g_xfer.in_window, "records (oldest first, newer than seq",
                g_xfer.since, ", of", g_xfer.n_entries, g_xfer.from_summary ? "summaries )" : "waveform-ring records )");
            break;
          }
          if (g_xfer.reads_this_pass >= kMetasPerPass) return true;   // budget: next pass
          ++g_xfer.reads_this_pass;
          const uint16_t cur = g_xfer.idx;
          const uint16_t i = (uint16_t)(g_xfer.n_entries - 1 - cur);
          ++g_xfer.idx;
          CrankMeta m;
          if (loadListEntry(i, &m) && m.seq > g_xfer.since) {
            if (!g_xfer.in_window) g_xfer.first_in_window = cur;
            ++g_xfer.in_window;
          }
          break;
        }
        if (g_xfer.row < g_xfer.rows_total) {
          // 0.30.1: a run whose segment's epoch bounds already answer is counted
          // without being read (Store::logRunDecided). Before this the Probe read
          // every row of the log - 157 reads, ~all of the first-frame budget on
          // 0.30's segmented log, for a phone that wanted the last minute.
          bool all = false;
          const uint32_t run = Store.logRunDecided(g_xfer.base, g_xfer.row,
                                                   g_xfer.rows_total - g_xfer.row,
                                                   g_xfer.since, g_xfer.until, &all);
          if (run) {
            if (all) {
              if (!g_xfer.in_window) g_xfer.first_in_window = g_xfer.row;
              g_xfer.in_window += run;
            }
            g_xfer.row += run;
            break;
          }
        }
        LogSample probe[64];
        if (g_xfer.row >= g_xfer.rows_total) {
          g_xfer.chunks = chunksFor((size_t)g_xfer.in_window * sizeof(LogSample));
          // From the first in-window row, not 0: see BulkXfer::first_in_window.
          // Every row the Probe counted is at or past it, so the Send pass
          // reads exactly the rows the header was sized from.
          g_xfer.row    = g_xfer.first_in_window;
          g_xfer.chunk  = 0;
          g_xfer.phase  = BulkXfer::Phase::Header;
          break;
        }
        // Never past the latched count: the decided runs above stop exactly at
        // rows_total, and the Send pass must cover the very rows this counted.
        const size_t got = Store.readLogFrom(g_xfer.base, g_xfer.row, probe,
                                             batchUpTo(g_xfer.rows_total - g_xfer.row));
        if (!got) {
          if (!logStillAt(g_xfer.row)) return false;   // the ring moved: refused, transfer over
          g_xfer.row = g_xfer.rows_total;              // the end of the log
          break;
        }
        for (size_t i = 0; i < got; ++i)
          if (probe[i].epoch_s >= g_xfer.since && probe[i].epoch_s <= g_xfer.until) {
            if (!g_xfer.in_window) g_xfer.first_in_window = g_xfer.row + (uint32_t)i;
            ++g_xfer.in_window;
          }
        g_xfer.row += (uint32_t)got;
        break;
      }

      case BulkXfer::Phase::Header:
        sendBulkFrame(FRAME_HEADER, 0, g_xfer.chunks, nullptr, 0);
        g_xfer.phase = BulkXfer::Phase::Send;
        break;

      case BulkXfer::Phase::Send: {
        if (g_xfer.kind == BulkXfer::Kind::Flat) {
          if (g_xfer.chunk >= g_xfer.chunks) { g_xfer.phase = BulkXfer::Phase::End; break; }
          const size_t off = (size_t)g_xfer.chunk * kBulkPayload;
          const uint8_t len = (uint8_t)((g_xfer.len - off > kBulkPayload)
                                        ? kBulkPayload : (g_xfer.len - off));
          sendBulkFrame(FRAME_CHUNK, g_xfer.chunk, g_xfer.chunks, g_xfer.data + off, len);
          ++g_xfer.chunk;
          break;
        }
        // Streamed (Samples or Metas). Emit only FULL frames while more input
        // remains; the remainder is carried forward so frames never restart at
        // a batch boundary. Once the source is drained, flush whatever is left.
        // The three predicates are the Stager's (BulkStage.h) and partition
        // every state.
        {
          wire::Stager &st = g_xfer.st;
          const bool metas   = g_xfer.kind == BulkXfer::Kind::Metas;
          const bool drained = metas ? g_xfer.idx >= g_xfer.n_entries
                                     : g_xfer.row >= g_xfer.rows_total;

          if (g_xfer.chunk >= g_xfer.chunks || st.done(drained)) {
            g_xfer.phase = BulkXfer::Phase::End;
            break;
          }
          if (st.canEmit(drained)) {
            uint8_t out[kBulkPayload];
            const uint8_t len = st.emit(out);
            sendBulkFrame(FRAME_CHUNK, g_xfer.chunk, g_xfer.chunks, out, len);
            ++g_xfer.chunk;
            break;
          }
          // wantRows: compact the carried remainder to the front, then append a batch.
          st.compact();
          if (metas) {
            if (!appendMetas()) return true;        // read budget spent: next pass
            break;
          }
          if (g_xfer.row < g_xfer.rows_total) {
            // 0.30.1: rows the bounds say are all outside the window are skipped
            // unread - the same rows the Probe counted as none - so a stretch of
            // out-of-window rows cannot hold the stream silent until it stalls.
            bool all = false;
            const uint32_t run = Store.logRunDecided(g_xfer.base, g_xfer.row,
                                                     g_xfer.rows_total - g_xfer.row,
                                                     g_xfer.since, g_xfer.until, &all);
            if (run && !all) { g_xfer.row += run; break; }
          }
          LogSample rows[64];
          const size_t got = Store.readLogFrom(g_xfer.base, g_xfer.row, rows,
                                               batchUpTo(g_xfer.rows_total - g_xfer.row));
          if (!got) {
            if (!logStillAt(g_xfer.row)) return false;
            g_xfer.row = g_xfer.rows_total;
            break;
          }
          uint16_t kept = 0;
          for (size_t i = 0; i < got; ++i)
            if (rows[i].epoch_s >= g_xfer.since && rows[i].epoch_s <= g_xfer.until)
              rows[kept++] = rows[i];
          g_xfer.row += (uint32_t)got;
          if (kept) st.append(rows, kept);   // always fits: one batch after compact()
        }
        break;
      }

      case BulkXfer::Phase::End:
        sendBulkFrame(FRAME_END, g_xfer.chunks, g_xfer.chunks, nullptr, 0);
        LOG("BLE: bulk transfer done -", (uint32_t)g_xfer.chunks, "chunks");
        endTransfer();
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
    // ⚠️ OLDEST FIRST, AND FROM THE SUMMARY RING. The app syncs with `since =
    // max(seq it already has)`; emitting newest-first once advanced that
    // watermark straight past every older record it had not seen. And the
    // twelve-slot waveform ring is days of memory where the 512-entry summary
    // ring is months (Store.h) - see BulkXfer's Metas note (W1-043). The
    // listing is a streamed transfer: Probe counts, Header announces, Send
    // packs through the Stager, each pass bounded by kMetasPerPass reads.
    g_xfer.reset();
    g_xfer.kind      = BulkXfer::Kind::Metas;
    g_xfer.since     = g_bulk_a0;
    g_xfer.in_window = 0;
    g_xfer.idx       = 0;
    const uint16_t summaries = Store.metaCount();
    if (summaries) {
      g_xfer.from_summary = true;
      g_xfer.n_entries    = summaries;
      CrankMeta m;
      g_xfer.newest_seq = Store.loadMeta(0, &m) ? m.seq : 0;   // 0: cannot watch for a mid-listing crank
      // Which seqs still have a waveform, latched once: twelve metas, so the
      // listing can clear kCflagWaveformStored on the ones that have gone.
      uint32_t slots[kMaxCranksOnDisk];
      const uint8_t n = Store.slotOrder(slots);
      for (uint8_t k = 0; k < n; ++k)
        if (Store.loadCrankMetaBySlot(slots[k], &m)) g_xfer.wave_seqs[g_xfer.n_wave++] = m.seq;
    } else {
      // A ring that was never written: list the waveform ring by slot order
      // taken once, or the RAM ring when LittleFS did not mount.
      g_xfer.from_summary = false;
      g_xfer.n_order      = Store.slotOrder(g_xfer.order);
      g_xfer.n_entries    = g_xfer.n_order ? g_xfer.n_order : Sampler.cranksStored();
    }
    // Nothing in the window leaves the Send pass already drained (same
    // sentinel convention as BULK_SAMPLES below).
    g_xfer.first_in_window = g_xfer.n_entries;
    g_xfer.phase = BulkXfer::Phase::Probe;
    ++g_xfer_id;
    return;
  }

  if (op == BULK_CRANK_WAVEFORM) {
    // ⚠️ ONE ORDERING PASS AND ONE RECORD, NOT TWELVE OF EACH. This used to loop
    // loadCrank(i) over the whole ring comparing seq - each call re-sorting the
    // twelve slots and reading a 32.9 KB record - so a seq no longer on the
    // device (the normal case once the phone's history is deeper than twelve)
    // cost 156 file opens and 394 KB of flash reads inside one loop() pass
    // (W1-019). findSlotBySeq reads the twelve 96-byte metas and names the
    // slot; loadCrankBySlot reads that one record.
    const int slot = Store.findSlotBySeq(g_bulk_a0);
    if (slot < 0) {
      // ⚠️ NO RAM FALLBACK HERE. The ring holds CrankMeta, which has no
      // waveform at all, so serving one from it would send an empty trace and
      // the app would draw a flat line rather than reporting a failure.
      LOG("BLE: bulk waveform - no crank with seq", g_bulk_a0);
      sendBulkError(BULK_ERR_NO_CRANK);
      return;
    }
    // The shared heap scratch: 32.9 KB fits neither this task's stack nor a
    // third static record in dram0_0_seg. nullptr while another transfer holds
    // it (cannot happen here - pumpBulk returned idle) or the heap refused it.
    CrankRecord *cp = Store.scratch();
    if (!cp) {
      LOG("BLE: no scratch buffer for the waveform");
      sendBulkError(BULK_ERR_NO_SCRATCH);
      return;
    }
    if (!Store.loadCrankBySlot((uint32_t)slot, cp)) {
      // ⚠️ FOUND BUT REFUSED. The meta named the seq, the full read failed
      // crankMetaSane() (a `points` past kWaveformPoints, a torn slot) or the
      // file read itself. A clamped count would stream part record, part
      // neighbouring heap, as a measurement (W1-018); the app says "the device
      // refused a corrupt record" instead and does not retry.
      LOG("BLE: bulk waveform - slot", slot, "holds seq", g_bulk_a0, "but the record failed validation");
      sendBulkError(BULK_ERR_RECORD_INVALID);
      return;
    }
    const CrankRecord &c = *cp;
    LOG("BLE: bulk waveform for crank #", c.seq, "-", c.points, "points");
    sendBulkBuffer((const uint8_t *)c.wave, (size_t)c.points * sizeof(WaveformPoint));
    // ⚠️ AFTER sendBulkBuffer, WHICH reset()s THE TRANSFER FIRST. Set before
    // it, the hold would be cleared by the very call that arms the stream it
    // protects. Not on the error returns above either: nothing streams there.
    Store.holdScratch();
    g_xfer.holds_scratch = true;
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
    g_xfer.kind       = BulkXfer::Kind::Samples;
    g_xfer.since      = g_bulk_a0;
    g_xfer.until      = g_bulk_a1 ? g_bulk_a1 : 0xFFFFFFFFu;
    g_xfer.rows_total = Store.logRows();
    g_xfer.base       = Store.logOldestRow();   // latched once; see BulkXfer::base
    g_xfer.row        = 0;
    g_xfer.in_window  = 0;
    // Nothing in the window leaves the Send pass already drained.
    g_xfer.first_in_window = g_xfer.rows_total;
    g_xfer.phase      = BulkXfer::Phase::Probe;
    ++g_xfer_id;
    return;
  }

  LOG("BLE: unhandled bulk op", op);
  crash::bulkReq(0);
}

/** Take one queued calibration request; false if that slot is empty. */
static bool takeCal(uint8_t op, float *value, bool *flag) {
  const uint8_t i = op - CMD_CAL_VOLTS;
  if (!g_cal_request[i]) return false;
  g_cal_request[i] = false;            // cleared first: a rewrite during the work is kept
  *value = g_cal_value[i];
  *flag  = g_cal_flag[i];
  return true;
}

/**
 * The calibration commands (0x13-0x17), each exactly as the console runs it
 * (Console.cpp `cal`): the one that reads ADC frames - cal volts - stops the
 * sampler around the read, because the sampler owns the ADC while it runs;
 * the four Calib setters do not, as the console's do not.
 * RESET FIRST, so a reset and a value queued in the same pass leave the value
 * standing (the app cannot order them more finely than one poll anyway).
 * Each prints what the console prints; the app learns the outcome from Config.
 */
static void serviceCalibration() {
  float v; bool f;
  if (takeCal(CMD_CAL_RESET, &v, &f)) {
    const bool ok = Calib.reset();
    LOG("BLE: cal reset ->", ok ? "defaults saved" : "NOT SAVED (see the Calib line above)");
  }
  if (takeCal(CMD_CAL_VOLTS, &v, &f)) {
    const bool was = Sampler.running(); if (was) Sampler.stop();
    const bool ok = AdcSense.calibrateVolts(v);
    if (was) Sampler.start();
    LOG("BLE: cal volts", v, "->", ok ? "stored" : "REFUSED (reason in the cal lines above)");
  }
  if (takeCal(CMD_CAL_SHUNT, &v, &f)) {
    const bool ok = Calib.setShuntOhms(v, f);
    LOG("BLE: cal shunt", f ? "--ref ->" : "->", ok ? "stored" : "REFUSED / not saved");
  }
  if (takeCal(CMD_CAL_SELF, &v, &f)) {
    const bool ok = Calib.setSelfCurrent(v / 1000.0f, f);
    LOG("BLE: cal self", v, f ? "mA --bypass ->" : "mA ->", ok ? "stored" : "REFUSED / not saved");
  }
  if (takeCal(CMD_CAL_ITC, &v, &f)) {
    const bool ok = Calib.setCurrentTcCountsPerC(v);
    LOG("BLE: cal itc ->", ok ? "stored" : "REFUSED / not saved");
  }
  // CalTemp 0x1C: its own slot (not takeCal - see g_cal_temp_request). An I2C
  // read, not the ADC, so the sampler is left running, as the console does.
  if (g_cal_temp_request) {
    g_cal_temp_request = false;          // cleared first: a rewrite during the work is kept
    const float t = g_cal_temp_value;
    const bool ok = TempSense.calibrateTemp(t);
    LOG("BLE: cal temp ", t, "->", ok ? "stored" : "REFUSED (reason in the cal lines above)");   // cal volts' LOG types
  }
}

/** Arm a reply of g_con_out[0..len) for pumpConsoleOut. loopTask only. */
static void startConsoleReply(size_t len, uint8_t flags) {
  g_con_out_len    = len;
  g_con_out_off    = 0;
  g_con_out_seq    = 0;
  g_con_out_flags  = flags;
  g_con_out_active = true;
}
static void startConsoleRefusal(const char *text) {
  const size_t n = strlen(text);
  memcpy(g_con_out, text, n);              // every refusal text is far under kOutBytes
  startConsoleReply(n, rcon::kFlagRefused);
}
static void endConsoleReply() {
  g_con_out_active = false;
  g_con_out_len = g_con_out_off = 0;
}

/**
 * The remote console's line, if one waits and no reply is still going out.
 * Order: a too-long refusal (written before any waiting line), the waiting
 * line, then the busy answer for a line dropped behind it. One per pass.
 */
static void serviceConsole() {
  if (g_con_reset) { g_con_reset = false; endConsoleReply(); }
  if (g_con_out_active) return;            // its reply first; the line keeps

  char    line[rcon::kMaxLine + 1];
  uint8_t n = 0;
  bool tooLong = false, have = false, busy = false;
  portENTER_CRITICAL(&g_con_mux);
  if (g_con_too_long) {
    g_con_too_long = false; tooLong = true;
  } else if (g_con_pending) {
    n = g_con_line_len;
    memcpy(line, g_con_line, n);
    rcon::wipe(g_con_line, sizeof g_con_line);
    g_con_pending = false; have = true;
  } else if (g_con_busy) {
    g_con_busy = false; busy = true;
  }
  portEXIT_CRITICAL(&g_con_mux);

  if (tooLong) {
    LOG("BLE console: refused - longer than", rcon::kMaxLine, "bytes");
    startConsoleRefusal(rcon::refusalText(rcon::Verdict::TooLong));
    return;
  }
  if (busy) {
    LOG("BLE console: a line was dropped - another was still queued");
    startConsoleRefusal(rcon::kBusyText);
    return;
  }
  if (!have) return;

  line[n] = '\0';
  char who[32];
  rcon::auditPrefix(line, n, who, sizeof who);
  const rcon::Verdict v = rcon::check(reinterpret_cast<const uint8_t *>(line), n);
  if (v != rcon::Verdict::Run) {
    LOG("BLE console: refused:", who, "-", rcon::verdictName(v));
    startConsoleRefusal(rcon::refusalText(v));
  } else {
    LOG("BLE console: running:", who);
    bool truncated = false;
    crash::loopPhase(crash::LP_Console);   // a death inside a command names the console, as at the serial prompt
    const size_t len = Console.runRemote(line, g_con_out, sizeof g_con_out, &truncated);
    crash::loopPhase(crash::LP_BlePending);
    startConsoleReply(len, truncated ? rcon::kFlagTruncated : 0);
  }
  rcon::wipe(line, sizeof line);           // it may have been `wifi psk <password>`
}

/**
 * Send up to kFramesPerPass frames of the reply, paced like the bulk pump
 * (delay(12) per frame, sendBulkFrame): at most ~100 ms of one loop() pass, a
 * 4 KB reply over four passes. Never the whole reply in one go.
 */
static void pumpConsoleOut() {
  if (!g_con_out_active) return;
  if (!g_console_out) { endConsoleReply(); return; }
  for (uint8_t i = 0; i < rcon::kFramesPerPass; ++i) {
    const size_t left = g_con_out_len - g_con_out_off;
    const size_t k    = left > rcon::kChunk ? rcon::kChunk : left;
    const bool   last = g_con_out_off + k >= g_con_out_len;   // an empty reply is one empty LAST frame
    uint8_t f[rcon::kFrameMax];
    const size_t fn = rcon::packFrame(g_con_out_seq, (uint8_t)(g_con_out_flags | (last ? rcon::kFlagLast : 0)),
                                      g_con_out + g_con_out_off, k, f);
    g_console_out->setValue(f, fn);
    {
      crash::LoopNotifyScope scope(crash::BP_NotifyConsole);   // the notify, not the pacing delay below
      g_console_out->notify();
    }
    delay(12);
    g_con_out_off += k;
    ++g_con_out_seq;
    if (last) { endConsoleReply(); return; }
  }
}

/**
 * Perform what the callbacks only requested. loopTask, from Ble::poll, BEFORE
 * the connected check: a command written just before a disconnect is still
 * applied. Each flag is cleared before its work so a request that arrives
 * during the work is kept for the next pass, not lost. Order: the clock first
 * (everything else stamps with it), the reboot last (everything else must
 * have landed).
 */
static void servicePending() {
  if (g_time_request) {
    g_time_request = false;
    const uint32_t epoch = g_time_epoch;
    Store.syncClock(epoch);          // the phone's NOW, unchanged - see CMD_SET_TIME
    LOG("BLE: time synced, epoch", epoch);
  }
  if (g_acked_request) {
    g_acked_request = false;
    Store.setAckedSeq(g_acked_val);
  }
  if (g_durable_request) {
    g_durable_request = false;
    Store.setDurableSeq(g_durable_val);
  }
  if (g_comm_dirty) {
    g_comm_dirty = false;
    saveCommissioning();
  }
  if (g_clear_cranks_request) {
    g_clear_cranks_request = false;
    Sampler.clearCranks();           // a request: the sampler task clears its ring between cranks
    Store.clearCranks();             // waits, bounded, for a crank in progress; refuses otherwise
  }
  // The queued zero, done where the sampler can be stopped first. Before the
  // bulk pump, because it is short and the app is waiting on a Config re-read.
  // Three opcodes, one zero: ZeroCurrent is Strict, ZeroCurrentNoTemp
  // AllowNoTemp, ZeroCurrentBenchOverride (0.38.0) BenchOverride. Several
  // written before one pass run ONCE, as the LAST one sent - queueZero
  // overwrites the slot through calpol::latestQueuedZero. Chris's
  // decision of 2026-10-26, replacing the widest-wins order PR #39 first had:
  // a guarded zero sent after a bench override is never widened to unchecked.
  // ⚠️ NEVER the Force mode here: `zero force` is console-only and unchanged
  // (0.36.0 retired its BLE opcode 0x18: a phone cannot see the bench the way
  // an operator at a serial cable can). BenchOverride is a NEW mode, wider
  // than Force - band, ceiling and temperature all waived - that Chris chose
  // on 2026-10-26, knowing that history, for a board with no shunt installed.
  calpol::ZeroMode mode;
  if (takeZero(&mode)) {                               // taken first: a rewrite during the work is kept
    const bool was = Sampler.running();
    if (was) Sampler.stop();
    // 256 frames, as the console's `zero` (0.34.0, B3.6; it was 64): 65 ms at
    // 3906 SPS, 0.33 mA rms of noise left in the zero instead of 0.67 mA.
    const bool ok = AdcSense.zeroCurrent(256, mode);
    if (was) Sampler.start();
    LOG("BLE: zero current", mode == calpol::ZeroMode::BenchOverride ? "(BENCH OVERRIDE, nothing checked) ->"
                             : mode == calpol::ZeroMode::AllowNoTemp   ? "(no temperature needed) ->" : "->",
        ok ? "stored" : "REFUSED (reason in the AdcSense / Calib lines above; none = ADC offline)");
  }
  serviceCalibration();
  serviceConsole();
  if (g_reboot_request) {
    g_reboot_request = false;
    LOG("BLE: rebooting");
    delay(100);                      // let the log line and any pending notify leave
    esp_restart();
  }
}

void Ble::poll() {
  // loop() sets LP_BlePoll before calling this; the sub-steps are named here
  // so a death inside the bulk pump reads BleBulk, not "somewhere in BLE".
  // EVERY PASS (0.47.0): the advertiser converges on what this pass wants - a
  // disconnect, a failed or timed-out start, a late start beside a connection -
  // without waiting for a state edge. A cheap compare when nothing changed.
  crash::loopPhase(crash::LP_BleAdvertise);
  applyAdvertisingRate();
  // The last resort (park::AdvGate::shouldReboot): starts keep failing and the
  // board has been up 10 minutes. Every boot advertises; a board that cannot is
  // unreachable, and there is no re-flash path. Never while a crank is plausible.
  {
    const car::State cs = (car::State)live::get().carState;
    if (g_adv.shouldReboot(millis()) && !g_connected
        && (cs == car::State::Resting || cs == car::State::ParkedActive || cs == car::State::Unknown)) {
      LOG("BLE: advertising failed", g_adv.failStreak(), "times in a row - rebooting so the board can be found");
      delay(100);
      esp_restart();
    }
  }
  crash::loopPhase(crash::LP_BlePending);
  servicePending();                  // BEFORE the connected check - see the pending block
  {
    static uint32_t lastSleepMs = 0;
    const uint32_t t = millis();
    if (g_sleep_stale || t - lastSleepMs >= 1000u) { g_sleep_stale = false; lastSleepMs = t; publishSleep(); publishDiag(); }
  }
  if (!g_connected) {
    // ⚠️ F3: A DISCONNECT ENDS THE TRANSFER. pumpBulk drops its cursor on
    // !g_connected, but pumpBulk is not reached while disconnected - so the
    // old cursor survived, resumed on its old xferId after a reconnect, and the
    // phone could take its Header as the answer to a NEW request (seen in the
    // field 2026-10-01: a ListCranks in flight in a session that sent none).
    if (g_xfer.phase != BulkXfer::Phase::Idle) endTransfer();
    if (g_con_out_active) endConsoleReply();   // the console's reply dies with the link too
    return;
  }

  crash::loopPhase(crash::LP_BleBulk);
  serviceBulk();
  // The remote console's reply. Under LP_BleTelemetry, the step that owns the
  // notifies; BP_NotifyConsole names the call.
  crash::loopPhase(crash::LP_BleTelemetry);
  pumpConsoleOut();
#if BB_WIFI
  // CHR_WIFI changed (a result, a state, a scan): push it, so the setup
  // screen follows a test without polling. Under LP_BleTelemetry, the step
  // that owns the other notifies; its own crumb names the call.
  if (g_wifi && wifi::takeLinkChanged()) {
    crash::loopPhase(crash::LP_BleTelemetry);
    uint8_t b[SIZE_WIFI_LINK];
    wifi::packLink(b);
    g_wifi->setValue(b, SIZE_WIFI_LINK);
    crash::LoopNotifyScope scope(crash::BP_NotifyWifi);
    g_wifi->notify();
  }
#endif
  if (stream_ms_ == 0) return;

  const uint32_t now = millis();
  if (now - last_push_ms_ < stream_ms_) return;
  last_push_ms_ = now;
  crash::loopPhase(crash::LP_BleTelemetry);
  notifyTelemetry();

  // The same reset reason as the boot-time copy. Without repacking here the
  // value would survive exactly one telemetry push and then read 0 for ever,
  // which is indistinguishable from a clean power-on. Notified, not only set
  // (cross:X-06): the app subscribes to STATUS and a value it has to poll for
  // is a value it reads once at connect and never again.
  publishStatus();
  if (g_status) {
    crash::LoopNotifyScope scope(crash::BP_NotifyStatus);
    g_status->notify();
  }
  // Config carries the ADC's CRC counters and reinit count in bytes 30-37
  // (FW-08); they change while the board runs, and a 40-byte repack at this
  // cadence is what keeps the app's diagnostics reading the same numbers as
  // `crc` on the console.
  publishConfig();
}

void Ble::setStreamRateMs(uint16_t ms) {
  stream_ms_ = ms;
  LOG("BLE: telemetry rate", ms ? ms : 0, ms ? "ms" : "ms (streaming stopped)");
}

bool Ble::isConnected() const { return g_connected; }

void Ble::dropLinkForSleep() {
  if (g_server) {
    // The disconnect is asynchronous: onDisconnect() clears g_connected when
    // the stack gets to it. SleepMode waits for that before sleeping.
    for (auto &peer : g_server->getPeerDevices(false)) g_server->disconnect(peer.first);
  }
  BLEDevice::getAdvertising()->stop();
  g_need_adv = true;   // poll() would restart it if the sleep never began
  LOG("BLE: link dropped and advertising stopped for the sleep");
}

void Ble::printStatus() const {
  LOG("----------------------------------------");
  LOG("BLE:", g_connected ? "connected" : "advertising", " as", name_);
  LOG("  service   b0a70001-9e1f-4b3a-8c2d-1f4e5a6b7c8d");
  LOG("  telemetry b0a70003-... notify, 28 bytes, every", stream_ms_, "ms");
  LOG("  notifies refused by the stack this connection:", (uint32_t)g_notify_fail_count);
  LOG("  free heap", (uint32_t)esp_get_free_heap_size());
  LOG("----------------------------------------");
}
