// Ble.h - ESP32 BLE GATT server for Battery Buddy.
//
// Advertises as BLE_DEVICE_NAME, accepts one phone connection, and exposes:
//   * standard Battery Service (0x180F) / Battery Level (0x2A19) — notify
//   * a custom writable characteristic so nRF Connect / LightBlue can send a test string
//
//   BLE.begin(name);
//   BLE.isConnected();
//   BLE.setBatteryLevel(percent);   // 0–100, notifies subscribers

#pragma once
#include <Arduino.h>

class Ble {
 public:
  void begin(const char *device_name);
  bool isConnected() const;
  // percent is clamped to 0–100. Notifies connected clients if the value changed.
  void setBatteryLevel(uint8_t percent);
  // Call from loop() so advertising restarts after a disconnect (not from the BLE callback).
  void poll();

 private:
  void startAdvertising();
};

extern Ble BLE;   // single shared instance (defined in Ble.cpp)
