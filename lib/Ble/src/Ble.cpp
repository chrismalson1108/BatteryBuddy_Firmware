#include "Ble.h"

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <esp_bt_device.h>
#include <esp_system.h>
#include <math.h>
#include <string.h>
#include <Log.h>
#include <Fault.h>

#include "../../../src/Sampler.h"
#include "../../../src/TempSense.h"
#include "../../../src/Calib.h"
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

static constexpr uint8_t  CONTRACT_VERSION = 1;
static constexpr uint16_t SIZE_DEVICE_INFO = 32;
static constexpr uint16_t SIZE_TELEMETRY   = 28;
static constexpr uint16_t SIZE_CONFIG      = 40;
static constexpr uint16_t SIZE_STATUS      = 40;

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
};

static BLEServer         *g_server     = nullptr;
static BLECharacteristic *g_telemetry  = nullptr;
static BLECharacteristic *g_status     = nullptr;
static volatile bool      g_connected  = false;
static volatile bool      g_need_adv   = false;
static BLECharacteristic *g_bulk        = nullptr;
static uint32_t           g_epoch_at_boot = 0;   // 0 = never synced

// A bulk request is PARKED here and serviced from poll(), never run inside the
// write callback. A transfer is dozens of notifies; doing that on the BLE
// stack's own callback thread starves the very connection it is sending over.
static volatile uint8_t  g_bulk_op   = 0;
static volatile uint32_t g_bulk_a0   = 0;
static volatile uint16_t g_xfer_id   = 0;

enum : uint8_t { BULK_LIST_CRANKS = 0x01, BULK_CRANK_WAVEFORM = 0x02,
                 BULK_SAMPLES = 0x03, BULK_ACK = 0x10, BULK_ABORT = 0x1f };
enum : uint8_t { FRAME_HEADER = 0x01, FRAME_CHUNK = 0x02, FRAME_END = 0x03,
                 FRAME_ERROR = 0xff };

// 128 fits inside the 182-byte ATT payload iOS negotiates at MTU 185, with the
// 8-byte header and 2-byte CRC on top. Going wider would work on Android's 247
// and silently truncate on an iPhone.
constexpr uint8_t kBulkPayload = 128;

Ble BLE;

// ---- little-endian writers. The ESP32 is LE, so these are just stores, but
// writing them out keeps the wire format visible at every call site. ---------
static inline void put_u8 (uint8_t *b, size_t o, uint8_t v)  { b[o] = v; }
static inline void put_u16(uint8_t *b, size_t o, uint16_t v) { memcpy(b + o, &v, 2); }
static inline void put_i16(uint8_t *b, size_t o, int16_t v)  { memcpy(b + o, &v, 2); }
static inline void put_u32(uint8_t *b, size_t o, uint32_t v) { memcpy(b + o, &v, 4); }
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
  return (int32_t)u;
}

// Packs a CrankRecord into the app's 44-byte wire form (codec.ts
// decodeCrankEvent). Native floats become the contract's micro-units here and
// nowhere else.
static void packCrank(const CrankRecord &c, uint8_t *b) {
  memset(b, 0, 44);
  put_u32(b, 0,  c.seq);
  put_u32(b, 4,  c.uptime_ms);
  put_u32(b, 8,  Store.epochNow());
  put_i32(b, 12, micros_of(c.v_rest));
  put_i32(b, 16, micros_of(c.v_min));
  put_i32(b, 20, micros_of(c.i_peak));
  put_u32(b, 24, c.duration_ms);
  put_u32(b, 28, isfinite(c.r_int) ? (uint32_t)(c.r_int * 1e6) : 0);
  put_u16(b, 32, c.cca_est);
  put_i16(b, 34, (c.flags & kCflagTempValid) ? (int16_t)lroundf(c.temp_c * 100.0f) : 0);
  put_u16(b, 36, c.sample_count);
  put_u16(b, 38, c.flags);
  seal(b, 44);
}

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
    if (op == BULK_ABORT) { g_bulk_op = 0; return; }
    uint32_t a0 = 0;
    if (v.size() >= 5) memcpy(&a0, p + 1, 4);
    g_bulk_a0 = a0;
    g_bulk_op = op;                      // poll() picks it up
  }
};

class CommandCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *chr) override {
    std::string v = chr->getValue();
    if (v.empty()) return;
    const uint8_t *p = reinterpret_cast<const uint8_t *>(v.data());
    const uint8_t op = p[0];
    const size_t  n  = v.size();
    switch (op) {
      case CMD_SET_TIME:
        if (n >= 5) {
          uint32_t epoch; memcpy(&epoch, p + 1, 4);
          g_epoch_at_boot = epoch - (millis() / 1000u);
          Store.setEpochAtBoot(g_epoch_at_boot);
          LOG("BLE: time synced, epoch", epoch);
        }
        break;
      case CMD_ZERO_COULOMB:
        Sampler.anchorCoulomb(0.0);
        LOG("BLE: coulomb counter anchored");
        break;
      case CMD_CLEAR_CRANKS:
        Sampler.clearCranks();
        Store.clearCranks();
        break;
      case CMD_SET_STREAM_RATE:
        if (n >= 3) { uint16_t ms; memcpy(&ms, p + 1, 2); BLE.setStreamRateMs(ms); }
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

void Ble::startAdvertising() {
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  // ⚠️ THE SERVICE UUID MUST BE IN THE ADVERTISEMENT. bleTransport.ts calls
  // startDeviceScan([GATT.SERVICE], ...) - a scan filtered on this exact UUID.
  // Without it the app never sees the board, however healthy it is.
  adv->addServiceUUID(SVC_UUID);
  adv->setScanResponse(true);
  adv->setMinPreferred(0x06);
  adv->setMaxPreferred(0x12);
  BLEDevice::startAdvertising();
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

  // numHandles must cover 7 characteristics + their descriptors. The default
  // of 15 is not enough and the later createCharacteristic calls fail SILENTLY,
  // leaving the app connected to a service with missing characteristics.
  BLEService *svc = g_server->createService(BLEUUID(SVC_UUID), 40, 0);

  svc->createCharacteristic(CHR_DEVICE_INFO, BLECharacteristic::PROPERTY_READ);

  g_telemetry = svc->createCharacteristic(
      CHR_TELEMETRY, BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
  g_telemetry->addDescriptor(new BLE2902());

  svc->createCharacteristic(
      CHR_CONFIG, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE);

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

  // ---- DeviceInfo, static for the life of a boot (codec.ts offsets) --------
  {
    uint8_t b[SIZE_DEVICE_INFO] = {0};
    put_u8 (b, 0, CONTRACT_VERSION);
    put_u8 (b, 1, 1);                      // hardware "V1"
    put_u8 (b, 2, 0); put_u8(b, 3, 3); put_u8(b, 4, 0);   // firmware 0.3.0
    memcpy(b + 6, mac, 6);                 // deviceId, 6 bytes
    put_u16(b, 12, 3906);                  // sampleRateHz
    put_u16(b, 14, kCrankCapacity);        // crankCapacity
    seal(b, SIZE_DEVICE_INFO);             // CRC at 30..31
    svc->getCharacteristic(CHR_DEVICE_INFO)->setValue(b, SIZE_DEVICE_INFO);
  }

  // ---- Config. Reports the real shunt so the app is not guessing. ---------
  {
    uint8_t b[SIZE_CONFIG] = {0};
    put_u8 (b, 0, CONTRACT_VERSION);
    put_u8 (b, 1, 0);                      // chemistry: Flooded until commissioned
    put_u16(b, 2, 0);                      // ratedCca - unknown until the app sets it
    put_u16(b, 4, 0);                      // ratedAh
    put_u16(b, 6, 0);                      // reserveCapacityMin
    put_u32(b, 8, 0);                      // installedAt: 0 = uncommissioned
    put_u32(b, 12, (uint32_t)lroundf(Calib.shuntOhms() * 1e6f));   // shuntMicroOhm
    put_i32(b, 16, (int32_t)lroundf((Calib.voltGain() - 1.0f) * 1e6f));  // vGainPpm
    put_i32(b, 20, (int32_t)lroundf(Calib.voltOffset() * 1e6f));         // vOffsetUv
    put_i32(b, 24, 0);                     // iGainPpm
    put_i32(b, 28, 0);                     // iOffsetUa
    put_u16(b, 32, 0);                     // flags
    seal(b, SIZE_CONFIG);                  // CRC at 38..39
    svc->getCharacteristic(CHR_CONFIG)->setValue(b, SIZE_CONFIG);
  }

  // ---- Status. Declared but never populated in the first build, and an
  // empty read throws "Empty read from ..." in bleTransport.readChar(). ------
  {
    uint8_t b[SIZE_STATUS] = {0};
    put_u8 (b, 0, CONTRACT_VERSION);
    put_u8 (b, 1, 0);                      // WifiState::Disabled - no WiFi yet
    put_u8 (b, 3, 0);                      // ssidLen
    put_u16(b, 28, 0);                     // lastErrorCode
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
  else if (isfinite(ma) && fabsf(ma) < 0.5f) flags |= TF_AT_REST;
  if (g_epoch_at_boot)                  flags |= TF_TIME_SYNCED;
  // SOC and SOH are deliberately NOT flagged valid. Nothing computes them yet,
  // and the contract makes those bits the app's signal to show a number at all.
  // Setting them would put an invented state of charge in front of a user.

  uint8_t b[SIZE_TELEMETRY] = {0};
  put_u8 (b, 0, CONTRACT_VERSION);
  put_u8 (b, 1, flags);
  put_u32(b, 2, millis());
  put_i32(b, 6,  micros_of(mv));
  put_i32(b, 10, micros_of(ma));
  put_i16(b, 14, isfinite(t) ? (int16_t)lroundf(t * 100.0f) : 0);
  put_u16(b, 16, 0);                                   // soc, not valid
  put_u16(b, 18, 0);                                   // soh, not valid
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

static void sendBulkBuffer(const uint8_t *data, size_t n) {
  const uint16_t total = (uint16_t)((n + kBulkPayload - 1) / kBulkPayload);
  ++g_xfer_id;
  sendBulkFrame(FRAME_HEADER, 0, total, nullptr, 0);
  for (uint16_t i = 0; i < total; ++i) {
    const size_t off = (size_t)i * kBulkPayload;
    const uint8_t len = (uint8_t)((n - off > kBulkPayload) ? kBulkPayload : (n - off));
    sendBulkFrame(FRAME_CHUNK, i, total, data + off, len);
  }
  sendBulkFrame(FRAME_END, total, total, nullptr, 0);
}

static void serviceBulk() {
  const uint8_t op = g_bulk_op;
  if (!op) return;
  g_bulk_op = 0;

  if (op == BULK_LIST_CRANKS) {
    static uint8_t buf[44 * 16];
    size_t n = 0;
    for (uint8_t i = 0; i < 16 && n + 44 <= sizeof(buf); ++i) {
      CrankRecord c;
      if (!Store.loadCrank(i, &c)) {
        const CrankRecord *r = Sampler.crank(i);
        if (!r) break;
        c = *r;
      }
      if (c.seq <= g_bulk_a0) continue;
      packCrank(c, buf + n);
      n += 44;
    }
    LOG("BLE: bulk ListCranks ->", (uint32_t)(n / 44), "records");
    sendBulkBuffer(buf, n);
    return;
  }

  if (op == BULK_CRANK_WAVEFORM) {
    CrankRecord c;
    bool found = false;
    for (uint8_t i = 0; i < kCrankCapacity; ++i) {
      if (Store.loadCrank(i, &c) && c.seq == g_bulk_a0) { found = true; break; }
      const CrankRecord *r = Sampler.crank(i);
      if (r && r->seq == g_bulk_a0) { c = *r; found = true; break; }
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
    static LogSample rows[64];
    static uint8_t   buf[sizeof(rows)];
    const uint32_t total = Store.logRows();
    size_t n = 0;
    uint32_t row = 0;
    ++g_xfer_id;
    const uint16_t chunks = (uint16_t)((total * sizeof(LogSample) + kBulkPayload - 1) / kBulkPayload);
    sendBulkFrame(FRAME_HEADER, 0, chunks, nullptr, 0);
    uint16_t chunk = 0;
    while (row < total) {
      const uint16_t got = Store.readLog(row, rows, 64);
      if (!got) break;
      memcpy(buf, rows, got * sizeof(LogSample));
      size_t off = 0;
      const size_t have = got * sizeof(LogSample);
      while (off < have && chunk < chunks) {
        const uint8_t len = (uint8_t)((have - off > kBulkPayload) ? kBulkPayload : (have - off));
        sendBulkFrame(FRAME_CHUNK, chunk++, chunks, buf + off, len);
        off += len;
      }
      row += got;
      n += have;
    }
    sendBulkFrame(FRAME_END, chunks, chunks, nullptr, 0);
    LOG("BLE: bulk Samples ->", (uint32_t)(n / sizeof(LogSample)), "rows");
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
