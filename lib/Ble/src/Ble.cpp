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
static uint32_t           g_epoch_at_boot = 0;   // 0 = never synced

Ble BLE;

// ---- little-endian writers. The ESP32 is LE, so these are just stores, but
// writing them out keeps the wire format visible at every call site. ---------
static inline void put_u8 (uint8_t *b, size_t o, uint8_t v)  { b[o] = v; }
static inline void put_u16(uint8_t *b, size_t o, uint16_t v) { memcpy(b + o, &v, 2); }
static inline void put_i16(uint8_t *b, size_t o, int16_t v)  { memcpy(b + o, &v, 2); }
static inline void put_u32(uint8_t *b, size_t o, uint32_t v) { memcpy(b + o, &v, 4); }
static inline void put_i32(uint8_t *b, size_t o, int32_t v)  { memcpy(b + o, &v, 4); }

// Saturating conversion to the contract's micro-units. A NaN reading must not
// become a large negative integer that the app renders as a real measurement.
static int32_t micros_of(float v) {
  if (!isfinite(v)) return 0;
  const double u = (double)v * 1e6;
  if (u >  2147483000.0) return  2147483000;
  if (u < -2147483000.0) return -2147483000;
  return (int32_t)u;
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
          LOG("BLE: time synced, epoch", epoch);
        }
        break;
      case CMD_ZERO_COULOMB:
        Sampler.anchorCoulomb(0.0);
        LOG("BLE: coulomb counter anchored");
        break;
      case CMD_CLEAR_CRANKS:
        Sampler.clearCranks();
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

  svc->createCharacteristic(CHR_BULK_CTRL, BLECharacteristic::PROPERTY_WRITE);
  BLECharacteristic *bulk = svc->createCharacteristic(
      CHR_BULK_DATA, BLECharacteristic::PROPERTY_NOTIFY);
  bulk->addDescriptor(new BLE2902());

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
    svc->getCharacteristic(CHR_CONFIG)->setValue(b, SIZE_CONFIG);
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
  const float t = TempSense.readCelsius();

  uint8_t flags = 0;
  if (a.cranking)                       flags |= TF_CRANK_IN_PROGRESS;
  if (isfinite(a.volts) && a.volts > 13.2f) flags |= TF_CHARGING | TF_ENGINE_RUNNING;
  else if (isfinite(a.amps) && fabsf(a.amps) < 0.5f) flags |= TF_AT_REST;
  if (g_epoch_at_boot)                  flags |= TF_TIME_SYNCED;
  // SOC and SOH are deliberately NOT flagged valid. Nothing computes them yet,
  // and the contract makes those bits the app's signal to show a number at all.
  // Setting them would put an invented state of charge in front of a user.

  uint8_t b[SIZE_TELEMETRY] = {0};
  put_u8 (b, 0, CONTRACT_VERSION);
  put_u8 (b, 1, flags);
  put_u32(b, 2, millis());
  put_i32(b, 6,  micros_of(a.volts));
  put_i32(b, 10, micros_of(a.amps));
  put_i16(b, 14, isfinite(t) ? (int16_t)lroundf(t * 100.0f) : 0);
  put_u16(b, 16, 0);                                   // soc, not valid
  put_u16(b, 18, 0);                                   // soh, not valid
  put_i32(b, 20, (int32_t)lround(a.net_as / 3.6));     // netAh in milli-Ah
  put_u16(b, 24, Sampler.crankCount());
  put_u16(b, 26, 0);                                   // reserved

  g_telemetry->setValue(b, SIZE_TELEMETRY);
  if (g_connected) g_telemetry->notify();
}

void Ble::poll() {
  if (g_need_adv) {
    g_need_adv = false;
    startAdvertising();
    LOG("BLE: advertising again");
  }
  if (!g_connected || stream_ms_ == 0) return;

  const uint32_t now = millis();
  if (now - last_push_ms_ < stream_ms_) return;
  last_push_ms_ = now;
  notifyTelemetry();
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
