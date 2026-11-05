#include "Ble.h"

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Log.h>
#include <Fault.h>
#include <string>

// Standard Bluetooth SIG Battery Service
static constexpr const char *BATTERY_SERVICE_UUID = "180F";
static constexpr const char *BATTERY_LEVEL_UUID   = "2A19";

// Custom service so a phone can write a test payload (UTF-8) from a BLE scanner app.
static constexpr const char *BB_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
static constexpr const char *BB_RX_UUID      = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";  // write
static constexpr const char *BB_TX_UUID      = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";  // notify

static BLEServer         *g_server      = nullptr;
static BLECharacteristic *g_battery     = nullptr;
static BLECharacteristic *g_tx          = nullptr;
static volatile bool      g_connected   = false;
static volatile bool      g_need_adv    = false;
static uint8_t            g_battery_pct = 100;

// placeholder SoC ramp - see poll(). Delete once the ADC drives setBatteryLevel().
static uint32_t           g_fake_ms     = 0;
static uint8_t            g_fake_soc    = 100;

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) override {
    g_connected = true;
    LOG("BLE connected");
  }

  void onDisconnect(BLEServer *) override {
    g_connected = false;
    g_need_adv = true;
    LOG("BLE disconnected");
  }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *chr) override {
    std::string value = chr->getValue();
    if (value.empty()) return;
    LOG("BLE rx", value.c_str());
    if (g_tx != nullptr && g_connected) {
      g_tx->setValue(value);
      g_tx->notify();
    }
  }
};

void Ble::startAdvertising() {
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(BATTERY_SERVICE_UUID);
  adv->addServiceUUID(BB_SERVICE_UUID);
  adv->setScanResponse(true);
  // iOS prefers advertising interval ~100–500 ms; 32 = 20 ms is aggressive / more discoverable.
  adv->setMinPreferred(0x06);
  adv->setMaxPreferred(0x12);
  BLEDevice::startAdvertising();
}

void Ble::begin(const char *device_name) {
  BLEDevice::init(device_name);

  g_server = BLEDevice::createServer();
  if (g_server == nullptr) {                 // stack didn't come up - flag it red
    Fault.set(FaultId::Ble, true);
    LOG("BLE: createServer() failed");
    return;
  }
  g_server->setCallbacks(new ServerCallbacks());

  BLEService *battery_svc = g_server->createService(BATTERY_SERVICE_UUID);
  g_battery = battery_svc->createCharacteristic(
      BATTERY_LEVEL_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  g_battery->addDescriptor(new BLE2902());
  g_battery->setValue(&g_battery_pct, 1);
  battery_svc->start();

  BLEService *bb_svc = g_server->createService(BB_SERVICE_UUID);
  BLECharacteristic *rx = bb_svc->createCharacteristic(
      BB_RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCallbacks());
  g_tx = bb_svc->createCharacteristic(
      BB_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
  g_tx->addDescriptor(new BLE2902());
  bb_svc->start();

  startAdvertising();
  Fault.set(FaultId::Ble, false);
  LOG("BLE advertising as", device_name);
}

void Ble::poll() {
  if (g_need_adv) {
    g_need_adv = false;
    startAdvertising();
    LOG("BLE advertising");
  }

  // Placeholder SoC ramp so a BLE scanner shows a moving Battery Level until the
  // ADC / fuel gauge is wired. Delete this block when real data drives it.
  const uint32_t now = millis();
  if (now - g_fake_ms >= 2000) {
    g_fake_ms = now;
    setBatteryLevel(g_fake_soc);
    g_fake_soc = (g_fake_soc == 0) ? 100 : static_cast<uint8_t>(g_fake_soc - 1);
  }
}

bool Ble::isConnected() const {
  return g_connected;
}

void Ble::setBatteryLevel(uint8_t percent) {
  if (percent > 100) percent = 100;
  if (percent == g_battery_pct) return;
  g_battery_pct = percent;
  if (g_battery == nullptr) return;
  g_battery->setValue(&g_battery_pct, 1);
  if (g_connected) g_battery->notify();
}

Ble BLE;
